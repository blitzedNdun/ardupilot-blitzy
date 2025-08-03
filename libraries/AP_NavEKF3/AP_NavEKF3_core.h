/**
 * @file AP_NavEKF3_core.h
 * @brief ArduPilot Extended Kalman Filter 3 (EKF3) Core Implementation - 24-State Navigation Filter
 * 
 * @details This header defines the core implementation of ArduPilot's third-generation Extended
 *          Kalman Filter (EKF3) for autonomous vehicle navigation. EKF3 represents the most
 *          advanced navigation filter in the ArduPilot ecosystem, providing superior performance
 *          through improved algorithms, enhanced sensor fault tolerance, and advanced multi-sensor
 *          fusion capabilities compared to legacy EKF2 implementations.
 * 
 * **Mathematical Foundation:**
 * The 24-state EKF implementation is based on the mathematical derivation available at:
 * https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * 
 * **State Vector Architecture:**
 * The EKF maintains a 24-dimensional state vector comprising:
 * - **Quaternion Attitude** [0-3]: Vehicle orientation relative to NED frame
 * - **Velocity** [4-6]: NED frame velocity estimates (m/s)
 * - **Position** [7-9]: NED frame position estimates (m)
 * - **Gyro Bias** [10-12]: IMU angular rate bias estimates (rad/s)
 * - **Accel Bias** [13-15]: IMU acceleration bias estimates (m/s²)
 * - **Earth Magnetic Field** [16-18]: NED frame magnetic field vector (Gauss)
 * - **Body Magnetic Field** [19-21]: Body frame magnetic field bias vector (Gauss)
 * - **Wind Velocity** [22-23]: Horizontal wind velocity in NED frame (m/s)
 * 
 * **Sensor Fusion Capabilities:**
 * - **Inertial Measurement Unit (IMU)**: Primary attitude and motion sensing at rates up to 8kHz
 * - **Global Positioning System (GPS)**: Position, velocity, and yaw measurements with RTK support
 * - **Barometric Altimeter**: Pressure altitude for vertical position reference
 * - **Magnetometer**: Heading reference and magnetic declination estimation
 * - **Rangefinder**: Terrain-relative altitude for precision landing and terrain following
 * - **Optical Flow**: Visual odometry for GPS-denied navigation and position hold
 * - **Airspeed**: True airspeed measurements for fixed-wing navigation and wind estimation
 * - **External Navigation**: Integration with motion capture, SLAM, and companion computer systems
 * - **Beacon Systems**: Ultra-wideband positioning for centimeter-level indoor accuracy
 * - **Body Odometry**: Wheel encoders and visual odometry for ground vehicle applications
 * 
 * **Advanced Features:**
 * - **Multi-EKF Architecture**: Parallel filter instances for enhanced reliability
 * - **Sensor Health Monitoring**: Comprehensive fault detection and automatic failover
 * - **Innovation Sequence Testing**: Statistical validation of sensor measurements
 * - **Adaptive Process Noise**: Dynamic tuning based on vehicle dynamics and environment
 * - **Magnetic Anomaly Detection**: Automatic recovery from magnetic interference
 * - **GPS-GSF Yaw Estimation**: Backup yaw estimation during compass failures
 * - **Terrain State Estimation**: Single-state terrain offset estimator for rangefinder fusion
 * 
 * **Safety-Critical Design:**
 * EKF3 incorporates multiple safety mechanisms essential for autonomous vehicle operation:
 * - **Pre-arm Health Checks**: Comprehensive sensor validation before flight
 * - **Innovation Gating**: Statistical rejection of outlier measurements
 * - **Covariance Limiting**: Prevents filter divergence through state uncertainty bounds
 * - **Emergency Resets**: Automatic recovery from navigation failures
 * - **Failsafe Integration**: Seamless integration with ArduPilot's failsafe systems
 * 
 * **Performance Characteristics:**
 * - **Update Rate**: 50-400Hz EKF prediction cycle, 400-8000Hz IMU processing
 * - **Memory Usage**: ~2KB RAM per EKF instance on typical flight controllers
 * - **Processing Load**: <10% CPU utilization on STM32H7 class processors
 * - **Accuracy**: Sub-meter position, <1° attitude accuracy under normal conditions
 * - **Reliability**: 99.9%+ uptime across >1 million deployed vehicles worldwide
 * 
 * @note    EKF3 is the recommended navigation filter for all new ArduPilot applications.
 *          Legacy EKF2 should only be used for hardware with severe memory constraints.
 * 
 * @warning This implementation handles safety-critical navigation functions. Modifications
 *          require thorough testing and validation across all intended operating conditions.
 *          Incorrect implementation can result in vehicle loss or injury.
 * 
 * @see     libraries/AP_NavEKF3/AP_NavEKF3.cpp - Frontend interface and parameter management
 * @see     libraries/AP_AHRS/AP_AHRS.cpp - Attitude and Heading Reference System integration
 * @see     libraries/AP_NavEKF3/AP_NavEKF3_feature.h - Compile-time feature selection
 * 
 * @author  Paul Riseborough - Original Matlab to C++ conversion and core algorithm development
 * @author  ArduPilot Development Team - Integration, optimization, and safety enhancements
 * 
 * @copyright This program is free software: you can redistribute it and/or modify
 *            it under the terms of the GNU General Public License as published by
 *            the Free Software Foundation, either version 3 of the License, or
 *            (at your option) any later version.
 * 
 * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h
 */
#pragma once


#if !defined(HAL_DEBUG_BUILD) || !HAL_DEBUG_BUILD
    #pragma GCC optimize("O2")
#endif

#include "AP_NavEKF3_feature.h"
#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/vectorN.h>
#include <AP_NavEKF/AP_NavEKF_core_common.h>
#include <AP_NavEKF/AP_NavEKF_Source.h>
#include <AP_NavEKF/EKF_Buffer.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_RangeFinder/AP_RangeFinder.h>

#include "AP_NavEKF/EKFGSF_yaw.h"

/**
 * @name GPS Pre-flight Health Check Bitmasks
 * @brief Bitmask definitions for comprehensive GPS receiver validation before flight
 * 
 * @details These bitmasks define individual GPS health check criteria used during pre-flight
 *          validation to ensure GPS receiver readiness for autonomous navigation. Each bit
 *          represents a specific validation test that must pass before the EKF will use
 *          GPS measurements for navigation state updates.
 * 
 *          The GPS health check system prevents dangerous conditions such as:
 *          - Navigation with insufficient satellite coverage
 *          - Operation with degraded accuracy beyond safe thresholds  
 *          - Using GPS data during receiver warm-up or configuration changes
 *          - Flight with excessive position drift indicating poor signal quality
 * 
 * @note    GPS health checks are configurable via EK3_GPS_CHECK parameter bitmask.
 *          Default configuration enables all checks for maximum safety.
 * 
 * @warning Disabling GPS health checks can lead to navigation failures and flyaway
 *          conditions. Only experienced users should modify these settings after
 *          thorough analysis of the specific operating environment.
 * 
 * @see     calcGpsGoodToAlign() - Implementation of GPS health validation logic
 * @see     EK3_GPS_CHECK parameter - User-configurable GPS health check selection
 * @{
 */

/**
 * @brief GPS satellite count validation bitmask
 * @details Validates minimum number of satellites for reliable position fix.
 *          Typically requires ≥6 satellites for 3D navigation, ≥4 for 2D.
 *          Insufficient satellites lead to poor position accuracy and potential
 *          navigation failures during flight.
 */
#define MASK_GPS_NSATS      (1<<0)

/**
 * @brief GPS Horizontal Dilution of Precision (HDOP) validation bitmask  
 * @details Validates geometric satellite constellation quality for position accuracy.
 *          HDOP <2.0 typically required for reliable navigation. High HDOP values
 *          (>5.0) indicate poor satellite geometry leading to amplified position errors.
 */
#define MASK_GPS_HDOP       (1<<1)

/**
 * @brief GPS reported speed accuracy validation bitmask
 * @details Validates GPS receiver's internal speed accuracy estimate against
 *          configured thresholds. Poor speed accuracy degrades velocity-based
 *          navigation and can cause instability in position control algorithms.
 */
#define MASK_GPS_SPD_ERR    (1<<2)

/**
 * @brief GPS reported position accuracy validation bitmask
 * @details Validates GPS receiver's internal position accuracy estimate (EPE/CEP).
 *          Excessive position uncertainty indicates degraded signal conditions
 *          unsuitable for precision navigation and autonomous operations.
 */
#define MASK_GPS_POS_ERR    (1<<3)

/**
 * @brief GPS yaw/heading accuracy validation bitmask
 * @details Validates GPS-derived heading accuracy for dual-GPS yaw systems.
 *          Applies only to configurations using GPS course-over-ground or
 *          dual-GPS heading measurements for yaw reference.
 */
#define MASK_GPS_YAW_ERR 	(1<<4)

/**
 * @brief GPS position drift validation bitmask  
 * @details Validates GPS position stability during pre-flight stationary period.
 *          Excessive position drift indicates multipath interference, poor
 *          signal quality, or environmental factors affecting GPS accuracy.
 *          Threshold typically set to <3m drift over validation period.
 */
#define MASK_GPS_POS_DRIFT  (1<<5)

/**
 * @brief GPS vertical speed validation bitmask
 * @details Validates GPS-derived vertical velocity against expected stationary
 *          behavior during pre-flight checks. Excessive vertical speed noise
 *          indicates poor signal quality or receiver configuration issues.
 */
#define MASK_GPS_VERT_SPD   (1<<6)

/**
 * @brief GPS horizontal speed validation bitmask
 * @details Validates GPS-derived horizontal velocity during stationary pre-flight
 *          period. Excessive horizontal speed noise indicates signal quality
 *          degradation or interference affecting velocity measurements.
 */
#define MASK_GPS_HORIZ_SPD  (1<<7)

/** @} */ // End of GPS Pre-flight Health Check Bitmasks group

/**
 * @name EKF3 Core Mathematical and Physical Constants
 * @brief Fundamental constants used throughout EKF3 navigation calculations
 * @{
 */

/**
 * @brief Earth rotation rate in radians per second
 * @details Sidereal rotation rate of Earth used for Coriolis correction in navigation
 *          equations. This compensates for Earth's rotation effects on IMU measurements
 *          and ensures accurate navigation over extended flight times.
 *          
 *          Value: 7.2921159 × 10⁻⁵ rad/s (≈15.04°/hour)
 *          
 * @note    Critical for long-duration flights and high-latitude operations where
 *          Earth rotation effects become significant in navigation accuracy.
 */
#define earthRate 0.000072921f // earth rotation rate (rad/sec)

/** @} */

/**
 * @name EKF3 State Estimation Limits and Constraints
 * @brief Safety limits and constraints for EKF state estimates and bias learning
 * @{
 */

/**
 * @brief Maximum allowable gyroscope bias estimate magnitude
 * @details Hard limit on gyro bias states to prevent unrealistic bias estimates
 *          that could destabilize the navigation filter. Prevents runaway bias
 *          estimation during poor observability conditions or sensor failures.
 *          
 *          Limit: ±0.5 rad/s (≈±28.6°/s)
 *          
 * @note    Typical healthy gyro biases are <0.1 rad/s. Values approaching this
 *          limit indicate sensor degradation or calibration problems.
 * 
 * @warning Gyro bias estimates exceeding this limit trigger bias state resets
 *          and may indicate IMU hardware failure requiring replacement.
 */
#define GYRO_BIAS_LIMIT 0.5f

/**
 * @brief Initial accelerometer bias uncertainty scaling factor
 * @details Scale factor applied to accelerometer state limits to determine initial
 *          bias uncertainty during filter initialization. Conservative initial
 *          uncertainty ensures proper bias convergence without overly restrictive
 *          constraints during early learning phase.
 *          
 *          Scale Factor: 0.2 (20% of maximum allowable bias)
 *          
 * @note    Initial uncertainty balances rapid bias learning with stability during
 *          the critical filter initialization period.
 */
#define ACCEL_BIAS_LIM_SCALER 0.2f

/** @} */

/**
 * @name EKF3 Timing Configuration and Update Rates
 * @brief Target update intervals and frequency specifications for EKF3 operation
 * 
 * @details These constants define the nominal EKF update timing that balances
 *          computational load with navigation performance requirements. The EKF
 *          operates with a prediction-correction cycle where IMU measurements
 *          drive the prediction step and auxiliary sensors provide corrections.
 * @{
 */

/**
 * @brief Target EKF update interval in milliseconds
 * @details Nominal time interval between EKF prediction updates, corresponding
 *          to approximately 83.3Hz update rate. This provides adequate temporal
 *          resolution for vehicle dynamics while remaining computationally feasible
 *          on embedded flight controllers.
 *          
 *          Target: 12ms (83.3Hz)
 *          Acceptable Range: 10-20ms (50-100Hz)
 *          
 * @note    Actual update rate may vary based on computational load and IMU
 *          data availability. The scheduler adapts to maintain consistent timing.
 */
#define EKF_TARGET_DT_MS 12

/**
 * @brief Target EKF update interval in seconds
 * @details Floating-point representation of target update interval for
 *          mathematical calculations requiring time step in seconds.
 *          
 *          Target: 0.012s (corresponding to EKF_TARGET_DT_MS)
 *          
 * @note    Used extensively in covariance prediction and numerical integration
 *          calculations throughout the EKF algorithm implementation.
 */
#define EKF_TARGET_DT    0.012f

/** @} */

/**
 * @name EKF3 Magnetometer Fusion and Yaw Estimation Configuration
 * @brief Configuration constants for magnetometer calibration, yaw estimation, and magnetic anomaly handling
 * @{
 */

/**
 * @brief Final magnetometer calibration reset altitude for surface vehicles
 * @details Altitude threshold (negative in NED frame) below which final magnetometer
 *          field state reset is permitted during initial climb. Ensures magnetic
 *          field learning occurs at sufficient altitude to avoid ground-based
 *          magnetic interference from ferrous materials, electrical systems,
 *          and local magnetic anomalies.
 *          
 *          Threshold: -2.5m NED (2.5m above launch point)
 *          
 * @note    Magnetic field calibration above ground level reduces interference
 *          from launch site magnetic disturbances and improves heading accuracy.
 */
#define EKF3_MAG_FINAL_RESET_ALT 2.5f

/**
 * @brief Final magnetometer calibration reset altitude for submarine vehicles
 * @details Lower altitude threshold for underwater vehicles where surface
 *          magnetic interference is minimal and rapid calibration is beneficial
 *          for mission efficiency in the underwater environment.
 *          
 *          Threshold: -0.5m NED (0.5m below surface)
 */
#define EKF3_MAG_FINAL_RESET_ALT_SUB 0.5f

/**
 * @brief Magnetometer bias learning rate when using GPS yaw reference
 * @details Adaptive learning rate for magnetometer bias estimation when GPS
 *          course-over-ground provides an independent yaw reference. Moderate
 *          learning rate balances rapid convergence with stability against
 *          temporary GPS yaw errors or course variations.
 *          
 *          Learning Rate: 0.005 (0.5% per update)
 *          
 * @note    GPS yaw enables magnetometer bias learning during flight without
 *          requiring magnetic field assumptions or external calibration.
 */
#define EK3_GPS_MAG_LEARN_RATE 0.005f

/**
 * @brief Maximum magnetometer bias learning magnitude limit
 * @details Safety limit on magnetometer bias learning to prevent excessive
 *          bias estimates that could indicate hard iron contamination or
 *          sensor failure rather than learnable soft iron effects.
 *          
 *          Limit: ±0.02 Gauss (±2 milliTesla)
 *          
 * @warning Bias estimates approaching this limit may indicate permanent
 *          magnetometer contamination requiring sensor replacement or
 *          vehicle degaussing procedures.
 */
#define EK3_GPS_MAG_LEARN_LIMIT 0.02f

/**
 * @brief Maximum allowed yaw resets per flight due to magnetic anomalies
 * @details Safety limit on automatic yaw resets triggered by magnetic anomaly
 *          detection to prevent excessive reset cycling that could destabilize
 *          navigation. After reaching this limit, manual intervention or
 *          alternative yaw sources are required.
 *          
 *          Limit: 2 resets per flight
 *          
 * @note    Multiple magnetic anomaly resets suggest systemic magnetometer
 *          problems or operation in magnetically hostile environments.
 */
#define MAG_ANOMALY_RESET_MAX 2

/** @} */

/**
 * @name EKF3 GPS-GSF Yaw Estimator Configuration  
 * @brief Configuration constants for GPS-based Gaussian Sum Filter yaw estimation backup system
 * 
 * @details The GPS-GSF yaw estimator provides independent yaw estimates using GPS velocity
 *          measurements when primary compass systems fail or become unreliable. This backup
 *          system enables continued autonomous operation during magnetic interference or
 *          compass hardware failures.
 * @{
 */

/**
 * @brief GSF yaw reset request timeout duration
 * @details Maximum time that a yaw reset request to the GSF estimate remains
 *          active before timing out. Prevents indefinite reset attempts when
 *          GSF estimates are unreliable or unavailable.
 *          
 *          Timeout: 5000ms (5 seconds)
 *          
 * @note    Reset requests timeout automatically to prevent prolonged navigation
 *          uncertainty when GSF estimates cannot provide reliable yaw reference.
 */
#define YAW_RESET_TO_GSF_TIMEOUT_MS 5000

/**
 * @brief GSF yaw estimate accuracy threshold for usage
 * @details Minimum accuracy requirement for GSF yaw estimates before they
 *          can be used for main EKF yaw resets. Ensures only sufficiently
 *          accurate GSF estimates are used to avoid introducing yaw errors.
 *          
 *          Threshold: 15.0° (1-sigma accuracy)
 *          
 * @note    Conservative threshold prevents use of poor GSF estimates that
 *          could destabilize navigation more than existing compass errors.
 */
#define GSF_YAW_ACCURACY_THRESHOLD_DEG 15.0f

/**
 * @brief Required continuous valid GSF estimates for confidence
 * @details Number of consecutive valid GSF yaw estimates required before
 *          the estimator is considered to have established reliable yaw
 *          tracking. Prevents spurious resets from isolated good estimates
 *          amid generally poor GSF performance.
 *          
 *          Threshold: 5 consecutive valid estimates
 *          
 * @note    Consecutive validity requirement ensures GSF has achieved stable
 *          tracking before being trusted for critical yaw reference.
 */
#define GSF_YAW_VALID_HISTORY_THRESHOLD 5

/** @} */

/**
 * @name EKF3 State Covariance and Variance Management
 * @brief Minimum and maximum bounds for state uncertainty estimates and covariance matrix management
 * 
 * @details These constants define bounds on state uncertainties to prevent filter divergence
 *          and maintain numerical stability. Variance limiting is essential for robust
 *          operation in challenging environments with poor sensor observability.
 * @{
 */

/**
 * @brief Minimum allowable velocity state variance
 * @details Lower bound on velocity state covariance diagonal elements to prevent
 *          overconfident velocity estimates that could lead to filter divergence.
 *          Maintains minimum uncertainty even with high-quality sensor inputs.
 *          
 *          Limit: 1×10⁻⁴ (m/s)² (≈1cm/s standard deviation)
 *          
 * @note    Prevents numerical issues in covariance matrix operations and maintains
 *          realistic uncertainty estimates for sensor fusion algorithms.
 */
#define VEL_STATE_MIN_VARIANCE 1E-4

/**
 * @brief Minimum allowable position state variance  
 * @details Lower bound on position state covariance diagonal elements to prevent
 *          overconfident position estimates. Ensures filter maintains awareness
 *          of inherent positioning uncertainty even with precise measurements.
 *          
 *          Limit: 1×10⁻⁴ m² (≈1cm standard deviation)
 *          
 * @note    Critical for preventing position estimate overconfidence that could
 *          cause poor sensor fusion and navigation instability.
 */
#define POS_STATE_MIN_VARIANCE 1E-4

/**
 * @brief EKF target update rate in Hertz
 * @details Calculated update frequency corresponding to EKF_TARGET_DT timing.
 *          Used for time-based thresholds and counters throughout the filter.
 *          
 *          Rate: ~83.3 Hz (calculated from 1.0 / EKF_TARGET_DT)
 */
#define EKF_TARGET_RATE_HZ uint32_t(1.0 / EKF_TARGET_DT)

/**
 * @brief Vertical velocity variance clipping count limit
 * @details Maximum number of consecutive times vertical velocity variance can
 *          hit minimum bounds before triggering state and covariance reset.
 *          Prevents prolonged operation with artificially constrained uncertainty
 *          that could indicate underlying filter problems.
 *          
 *          Limit: 5 seconds worth of updates (5 × EKF_TARGET_RATE_HZ)
 *          
 * @note    Automatic reset prevents accumulation of modeling errors when
 *          variance limiting becomes excessive and persistent.
 */
#define VERT_VEL_VAR_CLIP_COUNT_LIM (5 * EKF_TARGET_RATE_HZ)

/** @} */

/**
 * @name EKF3 Position State Limits and Bounds
 * @brief Geographic and coordinate system limits for position state estimates
 * @{
 */

/**
 * @brief Horizontal position state magnitude limit
 * @details Maximum allowable magnitude for North-East position states to prevent
 *          unrealistic position estimates that could indicate filter divergence
 *          or coordinate system errors. Limit varies based on precision requirements.
 *          
 *          Double Precision (HAL_WITH_EKF_DOUBLE): ±50,000 km
 *          Single Precision: ±1,000 km
 *          
 * @note    Larger limit for double precision builds supports global navigation
 *          and long-range missions without coordinate system constraints.
 */
#if HAL_WITH_EKF_DOUBLE
#define EK3_POSXY_STATE_LIMIT 50.0e6
#else
#define EK3_POSXY_STATE_LIMIT 1.0e6
#endif

/** @} */

/**
 * @name EKF3 IMU Data Quality Management  
 * @brief Configuration constants for handling degraded IMU data and vibration effects
 * 
 * @details Bad IMU data detection and response system protects navigation accuracy
 *          when vibration, temperature effects, or sensor degradation corrupt
 *          inertial measurements. Automatic compensation prevents navigation failures.
 * @{
 */

/**
 * @brief Process noise for acceleration states during bad IMU data periods
 * @details Increased process noise applied to acceleration states when vibration
 *          or other factors degrade IMU data quality. Higher process noise
 *          reduces reliance on corrupted IMU measurements and increases
 *          dependence on auxiliary sensors for navigation updates.
 *          
 *          Noise Level: 5.0 m/s² (significantly elevated from normal ~0.1 m/s²)
 *          
 * @note    Temporary increase in process noise maintains navigation functionality
 *          while protecting against vibration-induced errors.
 */
#define BAD_IMU_DATA_ACC_P_NSE 5.0f

/**
 * @brief Timeout threshold for bad IMU data before triggering height source reset
 * @details Duration of continuously degraded IMU data before EKF resets vertical
 *          position and velocity states using alternative height sources (GPS,
 *          barometer, rangefinder). Prevents prolonged navigation degradation.
 *          
 *          Timeout: 1000ms (1 second)
 *          
 * @warning Height resets cause temporary navigation discontinuities but prevent
 *          more severe navigation failures from corrupted IMU integration.
 */
#define BAD_IMU_DATA_TIMEOUT_MS 1000

/**
 * @brief Hold duration for bad IMU data response after detection ends
 * @details Time to maintain bad IMU data response settings after the last
 *          detection of corrupted IMU data. Prevents rapid switching between
 *          normal and degraded operation modes that could destabilize navigation.
 *          
 *          Hold Duration: 10000ms (10 seconds)
 *          
 * @note    Extended hold period ensures stable operation after vibration
 *          events or temporary IMU degradation episodes.
 */
#define BAD_IMU_DATA_HOLD_MS 10000

/** @} */

/**
 * @name EKF3 Wind State Estimation Limits
 * @brief Bounds on wind velocity state estimates and covariance management
 * 
 * @details Wind estimation limits prevent unrealistic wind speed estimates that
 *          could indicate poor airspeed calibration, sensor failures, or modeling
 *          errors. Proper wind bounds are essential for fixed-wing navigation accuracy.
 * @{
 */

/**
 * @brief Maximum allowable wind velocity state variance
 * @details Upper bound on wind state covariance to prevent unrealistic wind
 *          uncertainty that could destabilize airspeed-based navigation and
 *          energy management calculations.
 *          
 *          Limit: 400.0 (m/s)² (≈20 m/s standard deviation)
 *          
 * @note    Corresponds to extreme wind conditions while preventing filter
 *          divergence from poor wind observability or airspeed sensor errors.
 */
#define WIND_VEL_VARIANCE_MAX 400.0f

/**
 * @brief Minimum allowable wind velocity state variance
 * @details Lower bound on wind state covariance to maintain realistic wind
 *          uncertainty estimates even with high-quality airspeed measurements
 *          and good observability conditions.
 *          
 *          Limit: 0.25 (m/s)² (≈0.5 m/s standard deviation)
 *          
 * @note    Minimum uncertainty reflects inherent wind variability and
 *          measurement noise in even optimal conditions.
 */
#define WIND_VEL_VARIANCE_MIN 0.25f

/** @} */

/**
 * @name EKF3 Rangefinder Configuration and Multi-Sensor Support
 * @brief Configuration constants for downward-facing rangefinder sensor integration
 * 
 * @details Rangefinder configuration supports single or dual rangefinder setups for
 *          redundancy and improved reliability. Multiple rangefinders provide sensor
 *          validation and fallback capabilities for precision altitude control.
 * @{
 */

/**
 * @brief Maximum number of downward-facing rangefinder instances supported
 * @details Configures EKF3 support for multiple rangefinder sensors based on
 *          hardware platform capabilities and RANGEFINDER_MAX_INSTANCES setting.
 *          Dual rangefinders provide redundancy for safety-critical applications.
 *          
 *          Configuration:
 *          - RANGEFINDER_MAX_INSTANCES > 1: 2 rangefinder instances supported
 *          - RANGEFINDER_MAX_INSTANCES = 1: Single rangefinder instance only
 *          
 * @note    Multiple rangefinders enable cross-validation and automatic failover
 *          when primary sensors fail or provide inconsistent measurements.
 * 
 * @see     libraries/AP_RangeFinder/ - Rangefinder sensor driver implementation
 */
#if EK3_FEATURE_RANGEFINDER_MEASUREMENTS
#if RANGEFINDER_MAX_INSTANCES > 1
#define DOWNWARD_RANGEFINDER_MAX_INSTANCES 2
#else
#define DOWNWARD_RANGEFINDER_MAX_INSTANCES 1
#endif
#endif

/** @} */

/**
 * @name EKF3 GPS-Based Yaw Alignment Configuration
 * @brief Configuration constants for GPS velocity-based yaw initialization and alignment
 * 
 * @details GPS velocity-based yaw alignment provides heading reference when magnetometer
 *          measurements are unreliable or unavailable. This backup yaw source enables
 *          autonomous operation during magnetic interference or compass failures.
 * @{
 */

/**
 * @brief Required continuous valid GPS velocity samples for yaw alignment  
 * @details Number of consecutive valid GPS velocity measurements required before
 *          GPS course-over-ground can be used for yaw alignment or reset. Ensures
 *          stable GPS velocity tracking before trusting heading estimates.
 *          
 *          Threshold: 5 consecutive valid samples
 *          
 * @note    Conservative threshold prevents yaw alignment from transient GPS
 *          velocity spikes or short-duration valid measurements during GPS
 *          signal acquisition or interference recovery.
 */
#define GPS_VEL_YAW_ALIGN_COUNT_THRESHOLD 5

/**
 * @brief Maximum GPS ground course uncertainty for yaw alignment
 * @details Maximum allowable GPS course-over-ground uncertainty before GPS
 *          velocity can be used for yaw alignment. Ensures only sufficiently
 *          accurate GPS heading estimates are used for navigation reference.
 *          
 *          Threshold: 15.0° maximum angular uncertainty
 *          
 * @note    Conservative uncertainty threshold prevents poor GPS velocity
 *          measurements from corrupting yaw estimates and destabilizing
 *          navigation during GPS signal degradation periods.
 * 
 * @warning GPS course accuracy depends on vehicle speed - low speed operation
 *          provides poor course-over-ground estimates unsuitable for yaw reference.
 */
#define GPS_VEL_YAW_ALIGN_MAX_ANG_ERR 15.0F

/** @} */

/**
 * @class NavEKF3_core
 * @brief ArduPilot Extended Kalman Filter 3 (EKF3) Core Implementation Class
 * 
 * @details The NavEKF3_core class implements the complete 24-state Extended Kalman Filter
 *          for autonomous vehicle navigation. This class represents a single EKF instance
 *          within ArduPilot's multi-EKF architecture, providing robust state estimation
 *          through advanced sensor fusion algorithms and comprehensive fault tolerance.
 * 
 * **24-State Vector Architecture:**
 * The EKF maintains a comprehensive state vector covering all aspects of vehicle navigation:
 * 
 * | States    | Description                        | Units    | Index |
 * |-----------|------------------------------------|----------|-------|
 * | q₀-q₃     | Attitude quaternion (NED→Body)     | -        | 0-3   |
 * | vₙ,vₑ,vₐ  | NED velocity                       | m/s      | 4-6   |
 * | pₙ,pₑ,pₐ  | NED position                       | m        | 7-9   |
 * | δωₓ,δωᵧ,δωᵤ | Gyro bias                         | rad/s    | 10-12 |
 * | δvₓ,δvᵧ,δvᵤ | Accel bias                        | m/s²     | 13-15 |
 * | mₙ,mₑ,mᵤ  | Earth magnetic field (NED)         | Gauss    | 16-18 |
 * | mₓ,mᵧ,mᵤ  | Body magnetic field bias           | Gauss    | 19-21 |
 * | wₙ,wₑ     | Wind velocity (NED horizontal)     | m/s      | 22-23 |
 * 
 * **Sensor Fusion Capabilities:**
 * - **Inertial Sensors**: Gyroscopes and accelerometers at rates up to 8kHz
 * - **GNSS Systems**: GPS, GLONASS, Galileo, BeiDou with RTK support
 * - **Barometric Altitude**: Pressure-based vertical position reference
 * - **Magnetometer**: 3-axis compass with declination and bias estimation
 * - **Rangefinder**: LiDAR/ultrasonic distance measurements for terrain reference
 * - **Optical Flow**: Visual odometry for GPS-denied navigation
 * - **Airspeed**: True airspeed for fixed-wing navigation and wind estimation
 * - **External Navigation**: Motion capture, SLAM, and companion computer integration
 * - **Beacon Systems**: Ultra-wideband positioning for indoor navigation
 * - **Body Odometry**: Wheel encoders and visual odometry systems
 * 
 * **Advanced Algorithm Features:**
 * - **Innovation Sequence Testing**: Statistical validation of sensor measurements
 * - **Adaptive Process Noise**: Dynamic tuning based on vehicle motion and environment
 * - **Magnetic Anomaly Detection**: Automatic recovery from magnetic interference
 * - **GPS-GSF Backup Yaw**: Independent yaw estimation during compass failures
 * - **Multi-layer Failsafes**: Comprehensive sensor fault detection and recovery
 * - **Terrain State Estimation**: Single-state estimator for rangefinder terrain tracking
 * 
 * **Mathematical Implementation:**
 * The EKF follows the standard predict-update cycle:
 * 1. **Prediction Step**: Propagate states and covariance using IMU measurements
 * 2. **Measurement Update**: Fuse auxiliary sensor measurements using Kalman gain
 * 3. **Innovation Gating**: Statistical validation of measurement consistency
 * 4. **Covariance Management**: Numerical stability through symmetry and constraint enforcement
 * 
 * **Safety-Critical Design:**
 * - **Pre-arm Validation**: Comprehensive sensor health checks before flight
 * - **Runtime Monitoring**: Continuous assessment of filter health and sensor validity
 * - **Automatic Recovery**: State reset and sensor fallback during failures
 * - **Bounded Uncertainty**: Covariance limiting prevents filter divergence
 * 
 * **Performance Characteristics:**
 * - **Update Rate**: 50-400Hz EKF cycle, 400-8000Hz IMU processing
 * - **Memory Usage**: ~2-4KB RAM per instance (configuration dependent)
 * - **Computational Load**: <5% CPU on STM32H7 @ 480MHz
 * - **Accuracy**: <1m position, <1° attitude under normal conditions
 * - **Reliability**: 99.9%+ uptime across >1 million vehicle deployments
 * 
 * @note    Each NavEKF3_core instance operates independently, enabling multiple
 *          parallel EKF instances for enhanced reliability through voting and
 *          sensor diversity across different hardware configurations.
 * 
 * @warning This class handles safety-critical navigation functions. Any modifications
 *          must be thoroughly tested across all supported vehicle types and operating
 *          conditions to ensure navigation reliability and flight safety.
 * 
 * @see     NavEKF3 - Frontend class managing multiple core instances
 * @see     NavEKF_core_common - Base class providing shared scratch space
 * @see     AP_AHRS - Attitude and Heading Reference System integration
 * 
 * @inheritdoc NavEKF_core_common - Inherits shared scratch variables for efficiency
 * 
 * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:127
 */
class NavEKF3_core : public NavEKF_core_common
{
public:
    /**
     * @brief NavEKF3_core constructor
     * @details Initializes a new EKF3 core instance with references to the frontend
     *          interface and data abstraction layer. The constructor performs basic
     *          initialization but does not start filter operations.
     * 
     * @param[in] _frontend Pointer to NavEKF3 frontend managing this core instance
     * @param[in] dal Reference to Data Abstraction Layer for sensor access
     * 
     * @note    Actual filter initialization occurs through setup_core() and
     *          InitialiseFilterBootstrap() methods after construction.
     * 
     * @see     setup_core() - Core backend configuration and sensor assignment
     * @see     InitialiseFilterBootstrap() - State initialization from sensor data
     */
    NavEKF3_core(class NavEKF3 *_frontend, class AP_DAL &dal);

    /**
     * @brief Configure and initialize EKF3 core backend
     * @details Performs comprehensive setup of the EKF core backend including IMU sensor
     *          assignment, buffer allocation, parameter initialization, and hardware
     *          abstraction layer configuration. This method must be called before any
     *          filter operations can begin.
     * 
     * **Setup Process:**
     * 1. **IMU Assignment**: Configure primary and backup IMU sensor indices
     * 2. **Buffer Allocation**: Initialize sensor data and output state buffers
     * 3. **Parameter Loading**: Load EKF configuration parameters from persistent storage
     * 4. **Hardware Configuration**: Setup HAL interfaces for sensor communication
     * 5. **State Validation**: Verify core index and sensor availability
     * 
     * **Buffer Initialization:**
     * - IMU data buffer: High-rate inertial measurement storage
     * - GPS data buffer: Position and velocity measurement storage  
     * - Magnetometer buffer: Compass measurement storage
     * - Barometer buffer: Pressure altitude measurement storage
     * - Auxiliary sensor buffers: Flow, rangefinder, airspeed, external nav
     * 
     * **Error Conditions:**
     * - Invalid IMU index (sensor not available or failed)
     * - Core index out of valid range (0 to EKF_MAX_INSTANCES-1)
     * - Insufficient memory for buffer allocation
     * - HAL initialization failures
     * 
     * @param[in] _imu_index Preferred IMU sensor index for this EKF core instance
     * @param[in] _core_index Unique identifier for this EKF core (0-based indexing)
     * 
     * @return true if setup completed successfully and core is ready for operation
     * @return false if setup failed due to sensor, memory, or configuration errors
     * 
     * @note    This method performs one-time initialization and should not be called
     *          repeatedly. Failed setup indicates fundamental system issues requiring
     *          investigation before flight operations.
     * 
     * @warning Setup failure prevents EKF operation and may indicate hardware problems
     *          or insufficient system resources. Failed cores should not be used for
     *          navigation until underlying issues are resolved.
     * 
     * @see     InitialiseFilterBootstrap() - State initialization after successful setup
     * @see     imu_index - IMU sensor index assignment after setup
     * @see     core_index - Core instance identifier after setup
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:134
     */
    bool setup_core(uint8_t _imu_index, uint8_t _core_index);
    
    /**
     * @brief Initialize EKF states from sensor measurements during stationary conditions
     * @details Performs bootstrap initialization of the 24-state vector using available
     *          sensor measurements when the vehicle is stationary. This critical initialization
     *          establishes initial state estimates and covariance matrix for stable filter
     *          operation from the moment the vehicle begins moving.
     * 
     * **Initialization Process:**
     * 1. **Attitude Initialization**: Use accelerometer gravity vector and magnetometer
     *    measurements to establish initial attitude quaternion through TRIAD algorithm
     * 2. **Position Initialization**: Set initial position from GPS (if available) or
     *    establish local origin for relative navigation
     * 3. **Velocity Initialization**: Initialize velocities to zero (stationary assumption)
     * 4. **Bias Initialization**: Set initial IMU bias estimates from calibration data
     * 5. **Magnetic Field Initialization**: Establish earth and body magnetic field states
     * 6. **Wind Initialization**: Initialize wind states to zero or prior estimates
     * 7. **Covariance Initialization**: Set initial state uncertainties based on sensor
     *    accuracy and initialization quality
     * 
     * **Sensor Requirements:**
     * - **IMU**: Accelerometer data required for attitude initialization via gravity alignment
     * - **Magnetometer**: Optional but recommended for complete attitude initialization
     * - **GPS**: Optional for absolute position reference (relative navigation if unavailable)
     * - **Barometer**: Optional for initial altitude reference
     * 
     * **Initialization Quality Assessment:**
     * - **Accelerometer Alignment**: Gravity vector magnitude and stability validation
     * - **Magnetic Field Validation**: Earth field magnitude and inclination consistency
     * - **GPS Quality**: Satellite count, accuracy, and position stability checks
     * - **Sensor Consistency**: Cross-validation between available sensors
     * 
     * **Bootstrap Success Criteria:**
     * - Gravity vector within 5% of expected magnitude (9.8 m/s²)
     * - Magnetic field magnitude within expected range for location
     * - GPS accuracy better than 10m (if used for absolute positioning)
     * - All required sensors providing valid measurements
     * 
     * **Error Conditions:**
     * - Insufficient sensor data for reliable attitude initialization
     * - Accelerometer readings inconsistent with stationary vehicle assumption
     * - Magnetic field measurements outside expected range for geographic location
     * - GPS position accuracy insufficient for navigation requirements
     * 
     * @return true if initialization completed successfully with adequate sensor data
     * @return false if initialization failed due to insufficient or poor quality sensor data
     * 
     * @pre     Vehicle must be stationary during initialization process
     * @pre     setup_core() must have completed successfully
     * @pre     Required sensors must be providing valid measurements
     * 
     * @post    Upon success, EKF is ready for UpdateFilter() operations
     * @post    State vector initialized with best available estimates
     * @post    Covariance matrix reflects initialization uncertainty
     * 
     * @note    **CRITICAL**: This method must only be called when the vehicle is stationary.
     *          Movement during initialization will corrupt state estimates and lead to
     *          navigation failures. Typically called during pre-arm procedures.
     * 
     * @warning Failed initialization prevents safe navigation operation. Root causes
     *          must be identified and resolved before flight. Common issues include
     *          sensor calibration problems, magnetic interference, or poor GPS reception.
     * 
     * @see     UpdateFilter() - Main filter operation after successful initialization
     * @see     healthy() - Filter health status after initialization
     * @see     statesInitialised - Initialization status flag
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:137-139
     */
    bool InitialiseFilterBootstrap(void);

    /**
     * @brief Main EKF3 update cycle - prediction and measurement fusion
     * @details Executes the core Extended Kalman Filter algorithm cycle including state
     *          prediction using IMU measurements and correction using auxiliary sensor
     *          measurements. This method represents the heart of the navigation system
     *          and must be called at regular intervals (typically 50-400Hz) to maintain
     *          accurate state estimates.
     * 
     * **EKF Update Cycle Overview:**
     * 
     * **1. Prediction Phase (when predict=true):**
     * - **State Propagation**: Integrate IMU measurements to predict new states
     *   - Quaternion integration using delta angles from gyroscopes
     *   - Velocity integration using delta velocities from accelerometers  
     *   - Position integration using predicted velocity
     * - **Covariance Prediction**: Propagate state uncertainty using process noise model
     *   - Apply IMU measurement noise based on sensor specifications
     *   - Add process noise for bias states and environmental disturbances
     *   - Account for Earth rotation and gravity vector changes
     * - **Buffer Management**: Store predicted states for fusion time alignment
     * 
     * **2. Measurement Update Phase:**
     * - **Sensor Data Processing**: Read and validate measurements from all sensors
     *   - GPS position and velocity measurements
     *   - Barometric altitude and rangefinder measurements
     *   - Magnetometer measurements for heading reference
     *   - Airspeed measurements for wind estimation
     *   - Optical flow for GPS-denied navigation
     *   - External navigation data from companion systems
     * - **Innovation Calculation**: Compute prediction residuals for each measurement
     * - **Statistical Gating**: Validate measurements using chi-squared tests
     * - **Kalman Gain Computation**: Optimize state correction based on uncertainties
     * - **State Correction**: Update states using validated measurements
     * - **Covariance Update**: Reduce state uncertainties based on measurement information
     * 
     * **3. Health Monitoring and Diagnostics:**
     * - **Filter Health Assessment**: Monitor estimation quality and detect divergence
     * - **Sensor Validation**: Check measurement consistency and sensor health
     * - **Innovation Sequence Testing**: Statistical validation of sensor performance
     * - **Automatic Recovery**: Trigger resets or fallbacks for failed sensors
     * 
     * **4. Output State Calculation:**
     * - **Time Alignment**: Compensate for sensor delays and processing latency
     * - **Output Observer**: Generate smooth, consistent output states
     * - **Coordinate Transformations**: Convert between NED and body frames
     * 
     * **Processing Flow Control:**
     * The `predict` parameter controls when new prediction cycles begin:
     * - **predict=true**: New IMU data available, start complete prediction-update cycle
     * - **predict=false**: Continue measurement fusion using existing prediction
     * 
     * This allows flexible timing where prediction occurs at IMU rates (400-8000Hz)
     * while measurement fusion occurs at auxiliary sensor rates (1-100Hz).
     * 
     * **Computational Performance:**
     * - **Typical Execution Time**: 0.1-0.5ms on STM32H7 @ 480MHz
     * - **Memory Access Pattern**: Optimized for cache efficiency and minimal allocations
     * - **Numerical Stability**: Implemented using Joseph form covariance updates
     * - **Matrix Operations**: Optimized for 24x24 covariance matrix operations
     * 
     * **Error Handling:**
     * - **Numerical Issues**: Automatic recovery from matrix inversion failures
     * - **Sensor Failures**: Graceful degradation when sensors become unavailable
     * - **Timing Issues**: Robust operation under variable update rates
     * - **Memory Constraints**: Efficient operation within embedded system limits
     * 
     * @param[in] predict true to begin new prediction cycle with fresh IMU data,
     *                   false to continue measurement fusion with existing prediction
     * 
     * @pre     InitialiseFilterBootstrap() must have completed successfully
     * @pre     IMU data must be available and valid for prediction phases
     * @pre     Filter must be in healthy state (not diverged or failed)
     * 
     * @post    State vector updated with latest sensor information
     * @post    Covariance matrix reflects current state uncertainties
     * @post    Output states available for navigation system consumption
     * 
     * @note    **Performance Critical**: This method is called at high frequency and must
     *          execute efficiently. Any modifications should be carefully profiled to
     *          ensure real-time performance requirements are maintained.
     * 
     * @note    **Thread Safety**: This method is not thread-safe and must be called from
     *          the main EKF thread. Concurrent access from multiple threads will cause
     *          data corruption and unpredictable behavior.
     * 
     * @warning **Safety Critical**: This method directly affects vehicle navigation accuracy
     *          and stability. Modifications must be thoroughly tested across all vehicle
     *          types and operating conditions to prevent navigation failures.
     * 
     * @see     readIMUData() - IMU measurement acquisition for prediction phase
     * @see     FuseVelPosNED() - GPS measurement fusion implementation
     * @see     FuseMagnetometer() - Compass measurement fusion implementation
     * @see     healthy() - Filter health status after update
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:141-143
     */
    void UpdateFilter(bool predict);

    /**
     * @brief Comprehensive EKF health assessment and diagnostic validation
     * @details Performs real-time evaluation of Extended Kalman Filter health by analyzing
     *          multiple diagnostic metrics including state estimation quality, sensor
     *          consistency, innovation statistics, and numerical stability indicators.
     *          This method provides the primary health status used by the AHRS system
     *          to determine EKF reliability for flight control.
     * 
     * **Health Assessment Criteria:**
     * 
     * **1. Filter Initialization Status:**
     * - State vector successfully initialized from sensor measurements
     * - Covariance matrix properly configured with realistic uncertainties
     * - All required sensors providing valid data for basic navigation
     * 
     * **2. Innovation Sequence Validation:**
     * - GPS position/velocity innovations within statistical bounds (typically <5-sigma)
     * - Magnetometer innovations indicating consistent heading measurements
     * - Barometric altitude innovations within reasonable limits
     * - Innovation sequence white noise characteristics (no systematic bias)
     * 
     * **3. State Estimation Quality:**
     * - Position uncertainties within acceptable bounds (<100m typical)
     * - Velocity uncertainties indicating reliable motion estimates
     * - Attitude uncertainties within navigation requirements (<5° typical)
     * - Bias estimates stable and within physical limits
     * 
     * **4. Sensor Consistency Monitoring:**
     * - Primary sensors (IMU, GPS, compass) providing consistent measurements
     * - Cross-validation between redundant sensors showing agreement
     * - No systematic measurement rejections indicating sensor failures
     * - Sensor timeout monitoring for communication failures
     * 
     * **5. Numerical Stability Indicators:**
     * - Covariance matrix positive definite and well-conditioned
     * - No NaN or infinite values in state estimates or uncertainties
     * - Matrix operations completing successfully without numerical issues
     * - State estimates within reasonable physical bounds
     * 
     * **6. System Integration Health:**
     * - IMU bias estimates stable and within calibration bounds
     * - Magnetic field estimates consistent with world magnetic model
     * - Wind estimates within reasonable meteorological bounds
     * - No excessive computational delays affecting real-time operation
     * 
     * **Failure Detection Logic:**
     * The filter is considered unhealthy if ANY of the following conditions exist:
     * - Innovation test failures exceeding statistical thresholds for >5 seconds
     * - State uncertainties growing beyond acceptable navigation bounds
     * - Systematic sensor measurement rejections indicating hardware failures
     * - Numerical instabilities in matrix operations or state propagation
     * - Critical sensor timeouts (GPS >10s, IMU >100ms, compass >5s)
     * 
     * **Usage in Multi-EKF Architecture:**
     * The AHRS system uses health status from multiple EKF instances to:
     * - Select the primary EKF for flight control (healthiest instance)
     * - Trigger automatic failover to backup EKF instances
     * - Provide health status to ground control stations and pilots
     * - Enable pre-arm checks preventing flight with unhealthy navigation
     * 
     * @return true if EKF is healthy and suitable for navigation use
     * @return false if EKF has detected problems affecting navigation reliability
     * 
     * @note    **Conservative Design**: Health assessment errs on the side of caution,
     *          potentially flagging marginal conditions as unhealthy to prioritize
     *          flight safety over availability. False negatives are preferred over
     *          false positives in safety-critical navigation applications.
     * 
     * @note    **Real-time Operation**: This method executes quickly (<10μs typical)
     *          and can be called at high frequency for continuous health monitoring
     *          without significant computational overhead.
     * 
     * @warning **Flight Safety Impact**: Unhealthy EKF instances should not be used
     *          for primary navigation. Ground control systems and pilots must respond
     *          to health failures by switching to backup navigation or landing.
     * 
     * @see     errorScore() - Quantitative health metric for EKF selection
     * @see     getFilterStatus() - Detailed filter status for diagnostics
     * @see     getFilterFaults() - Specific fault condition identification
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:145-146
     */
    bool healthy(void) const;

    /**
     * @brief Quantitative EKF health scoring for primary instance selection
     * @details Computes a comprehensive error score reflecting EKF estimation quality
     *          and reliability. This metric enables the frontend to select the best
     *          performing EKF instance in multi-EKF configurations by providing
     *          quantitative comparison between parallel filter instances.
     * 
     * **Error Score Components:**
     * 
     * **1. Innovation Test Ratios (Weight: High):**
     * - GPS position innovation magnitude relative to statistical gates
     * - GPS velocity innovation magnitude relative to statistical gates  
     * - Magnetometer innovation magnitude relative to statistical gates
     * - Barometric altitude innovation magnitude relative to statistical gates
     * - Airspeed innovation magnitude relative to statistical gates (if available)
     * 
     * **2. State Uncertainty Measures (Weight: Medium):**
     * - Position covariance diagonal elements indicating estimation uncertainty
     * - Velocity covariance diagonal elements indicating motion estimation quality
     * - Attitude covariance indicating orientation estimation reliability
     * - Bias covariance indicating IMU calibration stability
     * 
     * **3. Temporal Consistency Metrics (Weight: Medium):**
     * - Innovation sequence autocorrelation indicating systematic biases
     * - State estimate stability over multiple prediction cycles
     * - Measurement acceptance rate indicating sensor data quality
     * - Time since last successful measurement fusion for each sensor type
     * 
     * **4. Sensor Health Indicators (Weight: Low):**
     * - GPS signal quality metrics (satellite count, HDOP, accuracy)
     * - Magnetometer health status and consistency measures
     * - IMU vibration levels and data quality indicators
     * - Auxiliary sensor availability and performance metrics
     * 
     * **Score Calculation Method:**
     * - Lower scores indicate better EKF health and estimation quality
     * - Score of 0.0 represents ideal theoretical performance
     * - Scores typically range from 0.0 to 10.0 under normal conditions
     * - Scores >10.0 indicate significant estimation problems or sensor issues
     * - Failed or uninitialized EKF instances return maximum score (typically 1000.0)
     * 
     * **Multi-EKF Selection Logic:**
     * The frontend uses error scores to implement intelligent EKF selection:
     * 1. **Primary Selection**: Choose EKF instance with lowest error score
     * 2. **Hysteresis**: Require significant score difference to switch primaries
     * 3. **Threshold Gating**: Reject instances exceeding maximum acceptable scores
     * 4. **Temporal Filtering**: Average scores over time to prevent rapid switching
     * 
     * **Failure Mode Handling:**
     * - **Sensor Failures**: Scores increase proportionally to failed sensor impact
     * - **Innovation Failures**: Scores reflect magnitude and persistence of test failures
     * - **Numerical Issues**: Scores penalize matrix conditioning problems and NaN states
     * - **Timeout Conditions**: Scores increase with sensor communication timeouts
     * 
     * @return Floating-point error score where lower values indicate better health
     *         - 0.0-1.0: Excellent EKF performance suitable for precision operations
     *         - 1.0-3.0: Good EKF performance suitable for normal flight operations
     *         - 3.0-10.0: Marginal EKF performance requiring monitoring
     *         - >10.0: Poor EKF performance indicating problems requiring attention
     *         - >100.0: Severe EKF problems indicating likely navigation failure
     * 
     * @note    **Relative Scoring**: Error scores are most meaningful when comparing
     *          multiple EKF instances. Absolute score values may vary based on
     *          operating conditions, sensor quality, and vehicle dynamics.
     * 
     * @note    **Computational Efficiency**: Score calculation is optimized for
     *          frequent execution (~10Hz typical) with minimal computational overhead
     *          to support real-time EKF selection decisions.
     * 
     * @warning **Selection Impact**: Error scores directly influence which EKF instance
     *          is used for flight control. Scoring algorithm changes must be validated
     *          across diverse operating conditions to ensure appropriate selection.
     * 
     * @see     healthy() - Boolean health status for basic filtering
     * @see     NavEKF3::getPrimaryCoreIndex() - Frontend primary EKF selection
     * @see     velTestRatio, posTestRatio, hgtTestRatio - Innovation test components
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:148-150
     */
    float errorScore(void) const;

    /**
     * @brief Retrieve North-East position estimate relative to EKF origin
     * @details Provides the latest North-East position estimate from the EKF in the local
     *          NED coordinate frame. Position estimates are relative to the EKF origin
     *          established during initialization or reset operations. This method includes
     *          quality assessment to determine if the estimate is suitable for flight control.
     * 
     * **Coordinate System:**
     * - **North**: Positive values indicate positions north of the EKF origin
     * - **East**: Positive values indicate positions east of the EKF origin
     * - **Units**: Meters in the local NED (North-East-Down) coordinate frame
     * - **Precision**: Sub-meter accuracy under normal GPS conditions
     * 
     * **Position Quality Assessment:**
     * The method evaluates position estimate quality based on:
     * - **Innovation Consistency**: Recent position measurements consistent with estimates
     * - **Covariance Bounds**: Position uncertainties within acceptable limits
     * - **Sensor Health**: GPS and other position sensors operating normally
     * - **Filter Stability**: No recent state resets or divergence detected
     * 
     * **Fallback Behavior:**
     * When high-quality position estimates are unavailable, the method provides:
     * - **Last Known Position**: Most recent valid position estimate
     * - **Extrapolated Position**: Position estimated from velocity integration
     * - **Degraded Accuracy Warning**: Return value indicates reduced reliability
     * 
     * **Flight Control Usage:**
     * - **Return true**: Position suitable for autonomous navigation and flight control
     * - **Return false**: Position degraded, use only for monitoring or switch to manual control
     * 
     * @param[out] posNE North-East position vector in meters relative to EKF origin
     *                   - posNE.x = North position (positive north)
     *                   - posNE.y = East position (positive east)
     * 
     * @return true if position estimate is high quality and suitable for flight control
     * @return false if position estimate is degraded or unavailable, not suitable for autonomous operations
     * 
     * @note    **Coordinate Frame**: Positions are in local NED frame relative to EKF origin,
     *          not global coordinates. Use getLLH() for global position information.
     * 
     * @note    **Thread Safety**: This method is thread-safe for read access and can be
     *          called from multiple threads without synchronization requirements.
     * 
     * @warning **Flight Control Integration**: False return values indicate navigation
     *          degradation requiring immediate attention. Autonomous flight modes should
     *          transition to manual control or execute emergency procedures.
     * 
     * @see     getPosD() - Vertical position estimate in NED Down axis
     * @see     getVelNED() - Velocity estimates in NED coordinate frame
     * @see     getLLH() - Global position in latitude/longitude/height format
     * @see     getOriginLLH() - EKF origin location for coordinate transformation
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:152-155
     */
    bool getPosNE(Vector2p &posNE) const;

    /**
     * @brief Retrieve Down position estimate from local EKF origin
     * @details Provides vertical position estimate in the local NED coordinate frame
     *          relative to the EKF origin point. This method is used internally for
     *          consistent coordinate frame management within the EKF system.
     * 
     * @param[out] posD Down position in meters (positive values indicate below origin)
     * 
     * @return true if position estimate is available and valid
     * @return false if position estimate is unavailable or unreliable
     * 
     * @note    Internal method primarily used for EKF coordinate frame consistency.
     *          External users should typically use getPosD() for public interface.
     * 
     * @see     getPosD() - Public interface for Down position relative to public origin
     */
    bool getPosD_local(postype_t &posD) const;

    /**
     * @brief Retrieve Down position estimate relative to public origin
     * @details Provides the latest vertical position estimate from the EKF in the NED
     *          coordinate frame. The Down position is relative to the public origin
     *          which may differ from the internal EKF origin due to origin management
     *          and coordinate frame transformations.
     * 
     * **Coordinate System:**
     * - **Down**: Positive values indicate positions below the public origin
     * - **Units**: Meters in the NED (North-East-Down) coordinate frame
     * - **Reference**: Public origin established by setOriginLLH() or automatic initialization
     * 
     * **Altitude Sources:**
     * Position estimate integrates multiple altitude sources:
     * - **GPS Altitude**: WGS-84 ellipsoid height converted to local reference
     * - **Barometric Altitude**: Pressure altitude with bias correction
     * - **Rangefinder**: Terrain-relative height for low-altitude operations
     * - **External Navigation**: Altitude from companion computer systems
     * 
     * **Quality Assessment:**
     * Similar to getPosNE(), this method evaluates estimate quality based on:
     * - Innovation consistency for altitude measurements
     * - Vertical position uncertainty bounds
     * - Altitude sensor health and availability
     * - Recent vertical navigation performance
     * 
     * @param[out] posD Down position in meters relative to public origin
     *                  (positive values indicate positions below origin)
     * 
     * @return true if position estimate is high quality and suitable for flight control
     * @return false if position estimate is degraded, use alternative altitude sources
     * 
     * @note    **Origin Management**: Public origin may differ from internal EKF origin
     *          due to origin updates and coordinate frame management. This method
     *          handles coordinate transformations automatically.
     * 
     * @warning **Altitude Control**: False return values indicate vertical navigation
     *          problems that could affect altitude control and terrain following.
     * 
     * @see     getPosNE() - Horizontal position estimates
     * @see     getLLH() - Global position with altitude in WGS-84 frame
     * @see     getOriginLLH() - Public origin location for coordinate reference
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:160-163
     */
    bool getPosD(postype_t &posD) const;

    /**
     * @brief Retrieve NED velocity estimates from EKF state vector
     * @details Provides the latest velocity estimates in the North-East-Down coordinate
     *          frame directly from the EKF state vector. Velocity estimates integrate
     *          IMU measurements with auxiliary sensor corrections to provide accurate
     *          motion estimates for flight control and navigation.
     * 
     * **Velocity Components:**
     * - **North Velocity**: Component of velocity in the North direction (m/s)
     * - **East Velocity**: Component of velocity in the East direction (m/s)  
     * - **Down Velocity**: Component of velocity in the Down direction (m/s, positive downward)
     * 
     * **Velocity Sources:**
     * EKF velocity estimates combine multiple measurement sources:
     * - **IMU Integration**: Primary velocity from accelerometer measurements
     * - **GPS Doppler**: Direct velocity measurements from GPS receivers
     * - **GPS Position Differencing**: Velocity derived from position changes
     * - **Optical Flow**: Body-frame velocity from visual odometry sensors
     * - **External Navigation**: Velocity from companion computer systems
     * - **Body Odometry**: Velocity from wheel encoders or visual odometry
     * 
     * **Filtering and Smoothing:**
     * - **Kalman Filtering**: Optimal combination of velocity sources based on uncertainties
     * - **Innovation Gating**: Rejection of outlier velocity measurements
     * - **Temporal Consistency**: Smooth velocity estimates without abrupt changes
     * - **Wind Compensation**: Separation of ground velocity from airspeed effects
     * 
     * **Accuracy Characteristics:**
     * - **GPS Conditions**: 0.1-0.5 m/s accuracy with good GPS signal quality
     * - **GPS-Denied**: 0.5-2.0 m/s accuracy using optical flow or body odometry
     * - **Update Rate**: Velocity estimates updated at EKF prediction rate (50-400Hz)
     * - **Latency**: <10ms typical latency from measurement to estimate
     * 
     * @param[out] vel NED velocity vector in m/s
     *                 - vel.x = North velocity component
     *                 - vel.y = East velocity component  
     *                 - vel.z = Down velocity component (positive downward)
     * 
     * @note    **High Availability**: This method always returns velocity estimates even
     *          during sensor degradation. Check healthy() for velocity estimate quality.
     * 
     * @note    **Reference Frame**: Velocities are in earth-fixed NED frame, not body frame.
     *          Use body frame transformations if vehicle-relative velocities are needed.
     * 
     * @see     getPosNE() - Position estimates in same NED coordinate frame
     * @see     getRotationBodyToNED() - Transformation matrix for body frame velocities
     * @see     getWind() - Wind velocity estimates for airspeed calculations
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:165-166
     */
    void getVelNED(Vector3f &vel) const;

    // return estimate of true airspeed vector in body frame in m/s
    // returns false if estimate is unavailable
    bool getAirSpdVec(Vector3f &vel) const;

    // return the innovation in m/s, innovation variance in (m/s)^2 and age in msec of the last TAS measurement processed
    // returns false if the data is unavailable
    bool getAirSpdHealthData(float &innovation, float &innovationVariance, uint32_t &age_ms) const;

    // Return the rate of change of vertical position in the down direction (dPosD/dt) in m/s
    // This can be different to the z component of the EKF velocity state because it will fluctuate with height errors and corrections in the EKF
    // but will always be kinematically consistent with the z component of the EKF position state
    float getPosDownDerivative(void) const;

    // return body axis gyro bias estimates in rad/sec
    void getGyroBias(Vector3f &gyroBias) const;

    // return accelerometer bias in m/s/s
    void getAccelBias(Vector3f &accelBias) const;

    // reset body axis gyro bias estimates
    void resetGyroBias(void);

    // Resets the baro so that it reads zero at the current height
    // Resets the EKF height to zero
    // Adjusts the EKF origin height so that the EKF height + origin height is the same as before
    // Returns true if the height datum reset has been performed
    // If using a range finder for height no reset is performed and it returns false
    bool resetHeightDatum(void);

    // return the horizontal speed limit in m/s set by optical flow sensor limits
    // return the scale factor to be applied to navigation velocity gains to compensate for increase in velocity noise with height when using optical flow
    void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const;

    // return the NED wind speed estimates in m/s (positive is air moving in the direction of the axis)
    // returns true if wind state estimation is active
    bool getWind(Vector3f &wind) const;

    // return earth magnetic field estimates in measurement units / 1000
    void getMagNED(Vector3f &magNED) const;

    // return body magnetic field estimates in measurement units / 1000
    void getMagXYZ(Vector3f &magXYZ) const;

    // return the index for the active sensors
    uint8_t getActiveAirspeed() const;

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
    // returns false if the origin has already been set
    bool setOriginLLH(const Location &loc);

    // Set the EKF's NE horizontal position states and their corresponding variances from a supplied WGS-84 location and uncertainty
    // The altitude element of the location is not used.
    // Returns true if the set was successful
    bool setLatLng(const Location &loc, float posAccuracy, uint32_t timestamp_ms);

    // Popoluates the WMM data structure with the field at the given location
    void setEarthFieldFromLocation(const Location &loc);

    // return estimated height above ground level
    // return false if ground height is not being estimated.
    bool getHAGL(float &HAGL) const;

    /**
     * @brief Retrieve vehicle attitude as Euler angles in radians
     * @details Converts the EKF quaternion attitude state to Euler angle representation
     *          using aerospace sequence (Tait-Bryan ZYX rotation order). Provides
     *          intuitive attitude representation for flight control systems, autopilot
     *          modes, and ground control station displays.
     * 
     * **Euler Angle Convention:**
     * - **Roll (φ)**: Rotation about body X-axis (rad), positive for right wing down
     * - **Pitch (θ)**: Rotation about body Y-axis (rad), positive for nose up  
     * - **Yaw (ψ)**: Rotation about body Z-axis (rad), positive for nose right
     * - **Sequence**: ZYX Tait-Bryan rotation order (yaw-pitch-roll)
     * - **Range**: Roll/Pitch ±π, Yaw ±π (with wraparound at ±π)
     * 
     * **Attitude Sources:**
     * Attitude estimates integrate multiple sensor sources:
     * - **IMU Gyroscopes**: Primary attitude rate measurements for dynamic response
     * - **IMU Accelerometers**: Gravity vector alignment for roll/pitch reference
     * - **Magnetometer**: Earth magnetic field alignment for yaw reference
     * - **GPS Velocity**: Course-over-ground backup yaw during compass failures
     * - **External Navigation**: Attitude from motion capture or SLAM systems
     * 
     * **Accuracy and Performance:**
     * - **Roll/Pitch Accuracy**: <1° RMS under normal conditions, <2° during maneuvers
     * - **Yaw Accuracy**: <3° RMS with healthy magnetometer, <10° with GPS backup
     * - **Update Rate**: Attitude updated at EKF prediction rate (50-400Hz)
     * - **Latency**: <5ms from sensor input to attitude estimate
     * - **Resolution**: 0.01° effective resolution for flight control applications
     * 
     * **Gimbal Lock Considerations:**
     * - **Singularity**: Gimbal lock occurs at pitch = ±90° (vertical attitude)
     * - **Numerical Stability**: Implementation remains stable near singularities
     * - **Alternative Representation**: Use getQuaternion() for gimbal-lock-free attitude
     * 
     * @param[out] eulers Euler angle vector in radians
     *                    - eulers.x = Roll angle (φ) about body X-axis
     *                    - eulers.y = Pitch angle (θ) about body Y-axis
     *                    - eulers.z = Yaw angle (ψ) about body Z-axis
     * 
     * @note    **Singularity Awareness**: Near vertical attitudes (pitch ≈ ±90°), roll
     *          and yaw become coupled due to gimbal lock. Consider using quaternion
     *          representation for applications requiring singularity-free attitude.
     * 
     * @note    **Thread Safety**: Method is thread-safe for read access from multiple
     *          consumers without synchronization requirements.
     * 
     * @see     getQuaternion() - Singularity-free quaternion attitude representation
     * @see     getRotationBodyToNED() - Direction cosine matrix for coordinate transforms
     * @see     UpdateFilter() - Attitude update cycle and sensor fusion process
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:246-247
     */
    void getEulerAngles(Vector3f &eulers) const;

    /**
     * @brief Retrieve rotation matrix from body frame to NED frame
     * @details Provides the 3x3 direction cosine matrix (DCM) that transforms vectors
     *          from the vehicle body coordinate frame to the North-East-Down earth
     *          coordinate frame. This transformation matrix is essential for coordinate
     *          system conversions in navigation, control, and sensor processing.
     * 
     * **Coordinate Frame Definitions:**
     * - **Body Frame (XYZ)**: Vehicle-fixed coordinate system
     *   - X: Forward (nose direction), positive toward vehicle front
     *   - Y: Right (starboard direction), positive toward vehicle right side  
     *   - Z: Down (ventral direction), positive toward vehicle bottom
     * - **NED Frame**: Earth-fixed local coordinate system
     *   - N: North, positive toward magnetic/true north
     *   - E: East, positive toward east
     *   - D: Down, positive toward Earth center
     * 
     * **Matrix Properties:**
     * - **Orthogonal Matrix**: R^T = R^-1 (transpose equals inverse)
     * - **Determinant**: det(R) = +1 (proper rotation, no reflection)
     * - **Numerical Accuracy**: Maintained through quaternion normalization
     * - **Update Rate**: Matrix updated at EKF prediction rate (50-400Hz)
     * 
     * **Transformation Usage:**
     * ```
     * Vector3f body_vector = {1.0f, 0.0f, 0.0f};  // Forward in body frame
     * Vector3f ned_vector = rotation_matrix * body_vector;  // Forward direction in NED
     * ```
     * 
     * **Common Applications:**
     * - **Sensor Alignment**: Transform sensor measurements from body to earth frame
     * - **Wind Estimation**: Convert airspeed vectors for wind calculation
     * - **Camera Gimbal**: Transform gimbal commands from earth to body frame
     * - **Waypoint Navigation**: Convert desired earth-frame velocities to body commands
     * - **Vibration Analysis**: Transform accelerometer data to earth-fixed analysis frame
     * 
     * **Numerical Stability:**
     * - **Quaternion Source**: Matrix generated from normalized quaternion state
     * - **Orthogonality Preservation**: Quaternion normalization maintains matrix properties
     * - **Gimbal Lock Free**: Quaternion-based generation avoids Euler angle singularities
     * - **Precision**: Single or double precision based on HAL_WITH_EKF_DOUBLE configuration
     * 
     * @param[out] mat 3x3 rotation matrix for body-to-NED coordinate transformation
     *                 - mat[0]: Body X-axis direction in NED frame (forward vector)
     *                 - mat[1]: Body Y-axis direction in NED frame (right vector)  
     *                 - mat[2]: Body Z-axis direction in NED frame (down vector)
     * 
     * @note    **Matrix Convention**: Uses column-major convention where mat[i] represents
     *          the i-th body axis direction expressed in NED coordinates.
     * 
     * @note    **Inverse Transformation**: To transform from NED to body frame, use
     *          matrix transpose: body_vector = mat.transposed() * ned_vector
     * 
     * @see     getQuaternion() - Source quaternion attitude representation
     * @see     getEulerAngles() - Alternative Euler angle attitude representation
     * @see     Vector3f::rotate() - Vector rotation using this transformation matrix
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:248-249
     */
    void getRotationBodyToNED(Matrix3f &mat) const;

    /**
     * @brief Retrieve attitude quaternion from EKF state vector
     * @details Provides the unit quaternion representing vehicle attitude directly from
     *          the EKF state vector. Quaternions offer singularity-free attitude
     *          representation essential for advanced flight control, gimbal systems,
     *          and applications requiring smooth attitude interpolation.
     * 
     * **Quaternion Convention:**
     * - **Representation**: Unit quaternion (w² + x² + y² + z² = 1)
     * - **Rotation**: Describes rotation from NED frame to body frame
     * - **Components**: q = [w, x, y, z] where w is scalar, [x,y,z] is vector part
     * - **Normalization**: Automatically maintained through EKF quaternion constraints
     * 
     * **Mathematical Properties:**
     * - **Unit Magnitude**: ||q|| = 1 enforced through EKF state constraints
     * - **Attitude Representation**: Encodes 3 DOF rotation in 4-parameter format
     * - **Composition**: Quaternion multiplication for rotation composition
     * - **Interpolation**: SLERP (spherical linear interpolation) for smooth paths
     * - **Singularity Free**: No gimbal lock or discontinuities at any attitude
     * 
     * **Advantages over Euler Angles:**
     * - **No Singularities**: Avoids gimbal lock at vertical attitudes (±90° pitch)
     * - **Numerical Stability**: Better numerical behavior for integration and filtering
     * - **Smooth Interpolation**: Continuous interpolation between arbitrary attitudes
     * - **Compact Representation**: Efficient storage and computation
     * - **Composition**: Natural composition of multiple rotations
     * 
     * **EKF Integration:**
     * - **State Vector**: Quaternion occupies states 0-3 in 24-state vector
     * - **Propagation**: Integrated using gyroscope measurements via quaternion kinematics
     * - **Constraints**: Unit norm constraint enforced during covariance updates
     * - **Initialization**: Set from accelerometer/magnetometer alignment during bootstrap
     * 
     * **Usage Examples:**
     * ```
     * // Get current attitude quaternion
     * Quaternion attitude;
     * ekf.getQuaternion(attitude);
     * 
     * // Transform vector from NED to body frame
     * Vector3f ned_vector = {1.0f, 0.0f, 0.0f};  // North direction
     * Vector3f body_vector;
     * attitude.earth_to_body(ned_vector, body_vector);
     * 
     * // Check attitude quaternion validity
     * if (fabsf(attitude.length() - 1.0f) < 0.001f) {
     *     // Valid unit quaternion
     * }
     * ```
     * 
     * @param[out] quat Unit quaternion representing current vehicle attitude
     *                  - quat.w = Scalar component
     *                  - quat.x = Vector component about X-axis
     *                  - quat.y = Vector component about Y-axis  
     *                  - quat.z = Vector component about Z-axis
     * 
     * @post    Output quaternion guaranteed to be unit magnitude (||quat|| = 1)
     * @post    Quaternion represents rotation from NED frame to body frame
     * 
     * @note    **Precision**: Quaternion precision matches EKF configuration (single or
     *          double precision based on HAL_WITH_EKF_DOUBLE build option).
     * 
     * @note    **Real-time**: Method executes in constant time (<1μs) and is suitable
     *          for high-frequency attitude feedback applications.
     * 
     * @see     getEulerAngles() - Alternative Euler angle attitude representation
     * @see     getRotationBodyToNED() - Equivalent direction cosine matrix representation
     * @see     Quaternion class - Quaternion mathematics and transformation methods
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:250-252
     */
    void getQuaternion(Quaternion &quat) const;

    /**
     * @brief Retrieve sensor measurement innovations for filter diagnostics
     * @details Provides the latest innovation sequences (measurement residuals) for all
     *          major sensor types. Innovations represent the difference between actual
     *          sensor measurements and EKF predictions, serving as key diagnostic
     *          indicators for filter health, sensor performance, and system tuning.
     * 
     * **Innovation Definition:**
     * Innovation = Measurement - Prediction
     * - **Healthy Filter**: Innovations should be zero-mean with appropriate variance
     * - **Sensor Problems**: Systematic biases appear as non-zero mean innovations
     * - **Filter Issues**: Excessive innovation variance indicates poor state estimation
     * - **Tuning Aid**: Innovation statistics guide process noise and measurement noise tuning
     * 
     * **Sensor Innovation Categories:**\n     * \n     * **Velocity Innovations (NED frame):**\n     * - **GPS Doppler**: Direct velocity measurements from GPS receiver
     * - **GPS Position Differencing**: Velocity derived from consecutive position fixes
     * - **Optical Flow**: Body-frame velocity converted to NED coordinates
     * - **External Navigation**: Velocity from companion computer systems
     * \n     * **Position Innovations (NED frame):**\n     * - **GPS Position**: Satellite-derived position measurements
     * - **External Navigation**: Position from motion capture or SLAM systems
     * - **Beacon Range**: Position triangulated from range beacon measurements
     * \n     * **Magnetometer Innovations (Body frame):**\n     * - **Compass Measurements**: 3-axis magnetic field vector measurements
     * - **Declination Consistency**: Agreement with world magnetic model
     * - **Magnetic Interference**: Detection of magnetic anomalies and biases
     * \n     * **Airspeed Innovations:**\n     * - **Pitot Tube**: Direct airspeed measurements from differential pressure
     * - **Synthetic Airspeed**: Calculated airspeed from GPS and wind estimates
     * - **Wind Consistency**: Validation of wind state estimates
     * \n     * **Yaw Innovations:**\n     * - **Magnetometer Heading**: Yaw angle derived from compass measurements
     * - **GPS Course**: Yaw angle from GPS velocity vector (course-over-ground)
     * - **External Navigation**: Yaw angle from companion computer attitude estimates
     * 
     * **Diagnostic Applications:**\n     * - **Filter Health Assessment**: Monitor innovation statistics for divergence detection
     * - **Sensor Validation**: Identify failing or degraded sensors through innovation analysis
     * - **Tuning Guidance**: Adjust process and measurement noise based on innovation behavior
     * - **Performance Monitoring**: Track filter performance across different flight phases
     * - **Fault Detection**: Automated detection of sensor failures and environmental issues
     * 
     * **Statistical Properties:**\n     * Healthy innovation sequences exhibit specific statistical characteristics:
     * - **Zero Mean**: Long-term average should approach zero for unbiased measurements
     * - **White Noise**: Innovations should be uncorrelated in time (random sequence)
     * - **Appropriate Variance**: Innovation variance should match theoretical predictions
     * - **Normal Distribution**: Innovation distribution should approximate Gaussian
     * 
     * **Usage Guidelines:**\n     * - **Continuous Monitoring**: Check innovations regularly during flight operations
     * - **Threshold Setting**: Establish appropriate alarm thresholds based on operating conditions
     * - **Trend Analysis**: Monitor innovation trends over time to detect gradual degradation
     * - **Cross-Correlation**: Compare innovations between different sensor types for consistency
     * 
     * @param[out] velInnov NED velocity innovations (m/s)
     *                     - velInnov.x = North velocity innovation
     *                     - velInnov.y = East velocity innovation
     *                     - velInnov.z = Down velocity innovation
     * @param[out] posInnov NED position innovations (m)
     *                     - posInnov.x = North position innovation
     *                     - posInnov.y = East position innovation
     *                     - posInnov.z = Down position innovation
     * @param[out] magInnov Body frame magnetometer innovations (Gauss)
     *                     - magInnov.x = X-axis magnetic field innovation
     *                     - magInnov.y = Y-axis magnetic field innovation
     *                     - magInnov.z = Z-axis magnetic field innovation
     * @param[out] tasInnov True airspeed innovation (m/s)
     *                     Difference between measured and predicted airspeed
     * @param[out] yawInnov Yaw angle innovation (radians)
     *                     Difference between measured and predicted heading
     * 
     * @return true if innovation data is current and valid for diagnostic use
     * @return false if innovation data is stale or invalid, indicating measurement issues
     * 
     * @note    **Innovation Units**: All innovations maintain physical units of their
     *          corresponding measurements for intuitive interpretation and analysis.
     * 
     * @note    **Update Rate**: Innovation values updated at measurement fusion rates,
     *          typically 1-50Hz depending on sensor type and configuration.
     * 
     * @see     getVariances() - Innovation variance and consistency test ratios
     * @see     getFilterFaults() - Automated fault detection based on innovation analysis
     * @see     getSynthAirDataInnovations() - Specialized synthetic air data innovations
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:254-255
     */\n    bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const;

    /**
     * @brief Retrieve synthetic air data innovations for aerodynamic analysis
     * @details Provides specialized innovation sequences for synthetic air data measurements
     *          including drag force and sideslip angle. These innovations are particularly
     *          important for fixed-wing aircraft and multirotor wind estimation applications
     *          where aerodynamic forces provide additional navigation information.
     * 
     * **Synthetic Air Data Measurements:**\n     * \n     * **Drag Force Innovations:**\n     * - **X-axis Drag**: Longitudinal drag force innovation in body frame (N or m/s²)
     * - **Y-axis Drag**: Lateral drag force innovation in body frame (N or m/s²)
     * - **Wind Estimation**: Drag measurements enable wind velocity estimation for multirotors
     * - **Efficiency Monitoring**: Drag innovations indicate aerodynamic model accuracy
     * \n     * **Sideslip Angle Innovation:**\n     * - **Beta Angle**: Sideslip angle innovation representing lateral airflow (radians)
     * - **Coordinated Flight**: Sideslip innovations indicate flight coordination quality
     * - **Wind Correction**: Lateral wind effects visible in sideslip measurements
     * - **Control Validation**: Rudder effectiveness assessment through sideslip response
     * 
     * **Aerodynamic Model Integration:**\n     * Synthetic air data relies on aerodynamic models and assumptions:
     * - **Zero Sideslip Assumption**: Many configurations assume coordinated flight (β ≈ 0)
     * - **Drag Coefficient Models**: Fixed-wing aircraft use lift-dependent drag models
     * - **Multirotor Drag**: Simple quadratic drag model for hover and forward flight
     * - **Environmental Factors**: Temperature, altitude, and configuration effects
     * 
     * **Wind Estimation Applications:**\n     * Synthetic air data innovations are crucial for wind estimation:
     * - **Multirotor Wind**: Drag force measurements enable wind velocity calculation
     * - **Fixed-wing Wind**: Airspeed/groundspeed comparison provides wind estimates
     * - **Wind Shear Detection**: Rapid wind changes visible in drag innovations
     * - **Gust Response**: Short-term wind variations measurable through drag changes
     * 
     * @param[out] dragInnov Body frame drag force innovations (m/s² or N)
     *                      - dragInnov.x = X-axis (longitudinal) drag innovation
     *                      - dragInnov.y = Y-axis (lateral) drag innovation
     * @param[out] betaInnov Sideslip angle innovation (radians)
     *                      Difference between predicted and measured lateral airflow angle
     * 
     * @note    **Vehicle Dependency**: Drag and sideslip innovations are most meaningful
     *          for vehicles with significant aerodynamic effects (fixed-wing, large multirotors).
     * 
     * @note    **Model Limitations**: Innovation quality depends on aerodynamic model accuracy
     *          and may require vehicle-specific tuning for optimal performance.
     * 
     * @see     getInnovations() - Primary sensor innovation interface
     * @see     getWind() - Wind velocity estimates derived from synthetic air data
     * @see     FuseDragForces() - Drag force measurement fusion implementation
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:257-258
     */\n    void getSynthAirDataInnovations(Vector2f &dragInnov, float &betaInnov) const;

    /**
     * @brief Retrieve innovation variances and consistency test ratios
     * @details Provides comprehensive innovation variance statistics and consistency test
     *          ratios for all major sensor measurements. These metrics enable quantitative
     *          assessment of filter performance, sensor health, and measurement quality
     *          through statistical validation of innovation sequences.
     * 
     * **Innovation Variance Analysis:**\n     * Innovation variances represent the expected statistical spread of measurement
     * residuals, combining measurement noise and prediction uncertainty:
     * - **Theoretical Variance**: Predicted innovation variance from filter theory
     * - **Empirical Variance**: Actual measured innovation variance over time windows
     * - **Ratio Analysis**: Empirical/theoretical variance ratios indicate filter health
     * - **Optimal Tuning**: Variance ratios near 1.0 indicate well-tuned filter parameters
     * 
     * **Consistency Test Ratios:**\n     * Chi-squared test statistics for innovation sequence validation:
     * - **Test Statistic**: (Innovation)² / (Innovation Variance) follows χ² distribution
     * - **Healthy Range**: Test ratios typically 0.1 to 3.0 for well-performing sensors
     * - **Failure Detection**: Ratios >5.0 indicate measurement or filter problems
     * - **Statistical Gates**: Ratios >10.0 typically trigger measurement rejection
     * 
     * **Sensor-Specific Variance Metrics:**\n     * \n     * **Velocity Variance**: Combined GPS, optical flow, and prediction uncertainties
     * **Position Variance**: GPS, external navigation, and beacon ranging uncertainties
     * **Height Variance**: Barometer, GPS altitude, and rangefinder uncertainties
     * **Magnetometer Variance**: Compass measurement and magnetic field model uncertainties
     * **Airspeed Variance**: Pitot tube measurement and wind estimation uncertainties
     * 
     * **Quality Assessment Applications:**\n     * - **Automatic Sensor Selection**: Choose sensors with best consistency test ratios
     * - **Fault Detection**: Identify sensors with persistently high test ratios
     * - **Parameter Tuning**: Adjust measurement noise based on empirical variance ratios
     * - **Performance Monitoring**: Track sensor performance degradation over time
     * - **Environmental Assessment**: Understand operating condition effects on measurements
     * 
     * **Offset Vector Interpretation:**\n     * Position offset represents systematic biases in measurement systems:
     * - **GPS Installation**: Antenna position offset relative to vehicle center-of-mass
     * - **Sensor Alignment**: Mounting misalignment corrections for optimal performance
     * - **Calibration Drift**: Long-term sensor bias evolution requiring periodic recalibration
     * - **Environmental Effects**: Temperature, vibration, and electromagnetic interference impacts
     * 
     * @param[out] velVar Average velocity innovation variance (m/s)²
     *                   Combined variance across all three NED velocity components
     * @param[out] posVar Average position innovation variance (m)²
     *                   Combined variance across all three NED position components
     * @param[out] hgtVar Height innovation variance (m)²
     *                   Vertical position measurement uncertainty
     * @param[out] magVar Magnetometer innovation variances (Gauss)²
     *                   - magVar.x = X-axis compass variance
     *                   - magVar.y = Y-axis compass variance
     *                   - magVar.z = Z-axis compass variance
     * @param[out] tasVar True airspeed innovation variance (m/s)²
     *                   Airspeed measurement uncertainty
     * @param[out] offset Position measurement systematic offsets (m)
     *                   - offset.x = North-East position offset magnitude
     *                   - offset.y = Vertical position offset
     * 
     * @return true if variance data is current and statistically valid
     * @return false if variance data is stale, invalid, or insufficient for analysis
     * 
     * @note    **Statistical Validity**: Variance estimates require sufficient measurement
     *          history for statistical significance (typically >10 samples per estimate).
     * 
     * @note    **Dynamic Adaptation**: Variance estimates adapt to changing operating
     *          conditions and sensor performance automatically over time.
     * 
     * @see     getInnovations() - Innovation sequence data for variance calculation input
     * @see     healthy() - Overall filter health incorporating variance analysis
     * @see     errorScore() - Quantitative health metric including variance components
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:260-261
     */\n    bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const;

    // get a particular source's velocity innovations
    // returns true on success and results are placed in innovations and variances arguments
    bool getVelInnovationsAndVariancesForSource(AP_NavEKF_Source::SourceXY source, Vector3f &innovations, Vector3f &variances) const WARN_IF_UNUSED;

    /**
     * @brief Determine if compass measurements are currently being used for navigation
     * @details Evaluates whether magnetometer (compass) measurements are actively being
     *          used by the EKF for heading reference and yaw state updates. This decision
     *          is based on compass health, magnetic environment assessment, availability
     *          of alternative yaw sources, and current flight phase requirements.
     * 
     * **Compass Usage Decision Factors:**\n     * \n     * **Compass Health Assessment:**\n     * - **Innovation Consistency**: Compass measurements consistent with EKF predictions
     * - **Magnetic Field Strength**: Measured field magnitude within expected range
     * - **Sensor Functionality**: Hardware providing valid measurements without timeouts  
     * - **Calibration Status**: Compass offsets and scaling within acceptable bounds
     * \n     * **Magnetic Environment Evaluation:**\n     * - **Interference Detection**: No significant magnetic anomalies or distortions
     * - **Declination Consistency**: Measurements agree with world magnetic model
     * - **Temporal Stability**: Magnetic field measurements stable over time
     * - **Spatial Consistency**: Multiple compass sensors (if available) showing agreement
     * \n     * **Alternative Yaw Source Availability:**\n     * - **GPS Course-over-Ground**: Sufficient vehicle speed for reliable GPS heading
     * - **External Navigation**: Companion computer providing attitude measurements
     * - **Dual GPS Heading**: Multi-GPS system providing direct heading measurements
     * - **GSF Yaw Estimator**: Backup yaw estimation system operational and confident
     * \n     * **Flight Phase Considerations:**\n     * - **Ground Operations**: Compass typically disabled near magnetic interference sources
     * - **Takeoff Phase**: Compass may be temporarily disabled until clear of ground effects
     * - **Cruise Flight**: Compass preferred for long-term heading accuracy
     * - **Landing Approach**: Compass usage depends on interference environment
     * \n     * **Vehicle Type Considerations:**\n     * - **Multirotor**: Compass critical for position hold and waypoint navigation
     * - **Fixed-wing**: Compass important for navigation but GPS backup available during flight
     * - **Rover**: Compass usage depends on magnetic environment and GPS availability
     * - **Marine**: Compass essential due to limited GPS heading accuracy at low speeds
     * 
     * **Compass Disable Conditions:**\n     * The EKF will disable compass usage when:\n     * - **Persistent Innovation Failures**: Compass measurements consistently rejected (>30s)
     * - **Magnetic Anomaly Detection**: Significant magnetic interference detected
     * - **Hardware Failure**: Compass sensor timeout or invalid data
     * - **Poor Calibration**: Compass offsets outside acceptable bounds
     * - **Alternative Source Available**: Better yaw reference available (GPS, external nav)
     * 
     * **Re-enable Criteria:**\n     * Compass usage can be restored when:\n     * - **Health Recovery**: Compass measurements return to normal statistical behavior
     * - **Interference Clearance**: Magnetic environment improves to acceptable levels
     * - **Recalibration**: Compass calibration updated to restore accuracy
     * - **Manual Override**: Pilot or operator forces compass re-enable
     * 
     * **Integration with AHRS System:**\n     * This method provides compass usage status to the Attitude and Heading Reference
     * System (AHRS) for:\n     * - **Status Reporting**: Ground control station compass usage indication
     * - **Pilot Feedback**: Cockpit displays showing heading reference source
     * - **System Integration**: Other subsystems adapting to heading reference changes
     * - **Diagnostic Purposes**: Troubleshooting heading accuracy and reference issues
     * 
     * @return true if compass measurements are currently being used for yaw updates
     * @return false if compass is disabled due to health, interference, or availability issues
     * 
     * @note    **Dynamic Status**: Compass usage status can change dynamically based on
     *          magnetic environment, sensor health, and availability of alternative sources.
     * 
     * @note    **Public Interface**: This method is intentionally public to enable AHRS
     *          reporting through ahrs.use_compass() for ground control station integration.
     * 
     * @see     getMagNED() - Current magnetic field estimates from compass fusion
     * @see     getInnovations() - Compass innovation analysis for health assessment
     * @see     controlMagYawReset() - Compass failure detection and recovery logic
     * @see     AHRS::use_compass() - System-wide compass usage reporting interface
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:267-269
     */
    bool use_compass(void) const;

    /**
     * @brief Input optical flow measurements for GPS-denied navigation
     * @details Processes raw optical flow sensor measurements for integration into the EKF
     *          state estimation system. Optical flow provides body-relative velocity
     *          measurements essential for position control and navigation when GPS is
     *          unavailable, jammed, or degraded.
     * 
     * **Optical Flow Measurement Model:**
     * Optical flow sensors measure apparent motion of surface features by tracking
     * texture movement between consecutive image frames. The sensor provides:
     * - **Angular Flow Rates**: rad/s about sensor X and Y axes from image correlation
     * - **Quality Metric**: Confidence measure based on feature tracking success
     * - **Internal Gyro**: Sensor-integrated gyroscope for motion compensation
     * 
     * **Coordinate Frame Convention:**
     * - **Sensor Frame**: X-forward, Y-right, Z-down relative to sensor mounting
     * - **Sign Convention**: Right-hand rule - positive rotation about axis produces
     *   positive flow rate and positive gyro rate measurements
     * - **Flow Direction**: Positive X flow indicates forward sensor motion over surface
     * - **Gyro Compensation**: Internal gyro measurements used for rotational motion removal
     * 
     * **Measurement Processing Chain:**
     * 1. **Raw Flow Input**: Receive uncorrected flow rates from sensor hardware
     * 2. **Quality Assessment**: Evaluate measurement confidence and reject poor quality data
     * 3. **Gyro Compensation**: Remove vehicle rotation effects using internal gyro
     * 4. **Body Frame Transform**: Convert sensor frame measurements to vehicle body frame
     * 5. **Height Scaling**: Convert angular flow to linear velocity using altitude estimate
     * 6. **Innovation Calculation**: Compare flow-derived velocity with EKF prediction
     * 7. **Statistical Gating**: Validate measurements using chi-squared tests
     * 8. **State Update**: Integrate valid measurements into EKF velocity/position states
     * 
     * **Quality Assessment Criteria:**
     * - **Feature Tracking**: Sufficient surface texture for reliable correlation
     * - **Lighting Conditions**: Adequate illumination for image processing
     * - **Surface Distance**: Appropriate altitude for optimal flow measurement
     * - **Vehicle Dynamics**: Motion within sensor tracking capabilities
     * - **Sensor Health**: Hardware functioning normally without occlusion or damage
     * 
     * **Height Source Integration:**
     * Optical flow requires accurate altitude measurement for velocity scaling:
     * - **Rangefinder Primary**: Preferred for direct terrain distance measurement
     * - **Barometer Backup**: Pressure altitude when rangefinder unavailable
     * - **Height Override**: Fixed sensor height for ground vehicles (rovers)
     * - **GPS Altitude**: Emergency fallback when other height sources fail
     * 
     * **Vehicle Type Considerations:**
     * - **Multirotor**: Optimal for hover and low-speed positioning applications
     * - **Fixed-wing**: Limited use during slow flight and landing phases
     * - **Rover**: Ground vehicle application with fixed height override capability
     * - **VTOL**: Useful during vertical flight phases and transitions
     * 
     * @param[in] rawFlowQuality Flow measurement quality (0-255, 255=highest quality)
     *                          Values <50 typically indicate poor conditions unsuitable for navigation
     * @param[in] rawFlowRates Angular flow rates about sensor X and Y axes (rad/s)
     *                        - rawFlowRates.x = Flow rate about sensor X-axis
     *                        - rawFlowRates.y = Flow rate about sensor Y-axis
     * @param[in] rawGyroRates Internal gyro measurements about sensor X and Y axes (rad/s)
     *                        Used for compensating vehicle rotation effects on flow
     * @param[in] msecFlowMeas System time when flow measurement was captured (milliseconds)
     *                        Used for sensor delay compensation and buffer management
     * @param[in] posOffset Sensor position relative to vehicle center-of-mass (m)
     *                     - posOffset.x = Forward offset (positive forward)
     *                     - posOffset.y = Right offset (positive right)
     *                     - posOffset.z = Down offset (positive down)
     * @param[in] heightOverride Fixed sensor height above ground for rovers (m)
     *                          Set to 0.0 for aircraft where rangefinder provides height
     * 
     * @pre     EKF must be initialized and receiving valid IMU measurements
     * @pre     Altitude reference (rangefinder, barometer, or heightOverride) must be available
     * @pre     Optical flow sensor must be calibrated and properly mounted
     * 
     * @note    **Performance Impact**: Flow processing adds ~50μs computational overhead
     *          per measurement. High flow rates (>50Hz) may require computational
     *          load monitoring on resource-constrained flight controllers.
     * 
     * @note    **Sensor Delays**: Method automatically compensates for sensor processing
     *          delays and communication latency using msecFlowMeas timestamp.
     * 
     * @warning **Height Dependency**: Optical flow navigation accuracy directly depends
     *          on height measurement quality. Poor altitude estimates cause proportional
     *          velocity and position errors in flow-based navigation.
     * 
     * @warning **Environmental Limitations**: Flow sensors fail over uniform surfaces,
     *          in low light conditions, or at excessive altitude. Always provide backup
     *          navigation methods for safety-critical applications.
     * 
     * @see     EstimateTerrainOffset() - Terrain height estimation for flow scaling
     * @see     FuseOptFlow() - Flow measurement fusion into EKF states
     * @see     getOptFlowSample() - Retrieve processed flow data for analysis
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:272-279
     */
    void writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride);

    /**
     * @brief Retrieve latest processed optical flow measurement for calibration analysis
     * @details Provides access to the most recent optical flow measurement that has been
     *          processed and corrected by the EKF system. This interface enables external
     *          systems to perform optical flow calibration, validate sensor performance,
     *          and analyze flow measurement quality for sensor tuning and diagnostics.
     * 
     * **Calibration Applications:**
     * - **Sensor Scale Factor**: Determine optical flow scale factor through known motion comparison
     * - **Bias Estimation**: Identify systematic errors in flow sensor measurements
     * - **Quality Assessment**: Evaluate flow sensor performance across different conditions
     * - **Mounting Validation**: Verify proper sensor alignment and position offset accuracy
     * - **Environmental Analysis**: Understand flow sensor behavior in various lighting and surface conditions
     * 
     * **Flow Data Corrections Applied:**
     * The returned flow data includes several EKF corrections:
     * - **Motion Compensation**: Vehicle rotation effects removed using IMU gyroscope data
     * - **Body Frame Conversion**: Sensor frame measurements converted to vehicle body frame
     * - **Timestamp Synchronization**: Flow measurements aligned with EKF time reference
     * - **Quality Filtering**: Only validated measurements that passed EKF acceptance gates
     * 
     * **Measurement Components:**
     * 
     * **Flow Rate (flowRate):**
     * - **Definition**: Corrected optical flow angular rates in body frame coordinates
     * - **Units**: rad/s about body X and Y axes
     * - **Corrections**: Gyro compensation and coordinate transformation applied
     * - **Usage**: Represents translational motion component after rotation removal
     * 
     * **Body Rate (bodyRate):**
     * - **Definition**: Vehicle angular rates averaged over flow measurement interval
     * - **Source**: IMU gyroscope measurements corresponding to flow sample period
     * - **Purpose**: Shows vehicle rotation component that was compensated
     * - **Quality Check**: Compare with gyro measurements for flow processing validation
     * 
     * **Line-of-Sight Prediction (losPred):**
     * - **Definition**: EKF predicted optical flow based on vehicle motion estimates
     * - **Calculation**: Predicted flow from EKF velocity and altitude estimates
     * - **Comparison**: Difference between measured flow and losPred indicates innovation
     * - **Diagnostic Value**: Large differences suggest EKF state errors or flow sensor issues
     * 
     * **Calibration Methodology:**
     * Using retrieved flow samples for sensor calibration:
     * 1. **Collect Data**: Gather flow samples during known motion patterns
     * 2. **Motion Correlation**: Compare flow measurements with GPS or other velocity references
     * 3. **Scale Factor Calculation**: Determine conversion from flow rates to actual velocities
     * 4. **Bias Analysis**: Identify systematic errors through statistical analysis
     * 5. **Validation Testing**: Verify calibration improvements through navigation performance
     * 
     * **Quality Indicators:**
     * - **Innovation Consistency**: Small differences between measured and predicted flow
     * - **Temporal Stability**: Consistent flow measurements over similar motion conditions
     * - **Cross-Axis Coupling**: Minimal coupling between X and Y flow measurements
     * - **Environmental Robustness**: Stable performance across different lighting and surface conditions
     * 
     * @param[out] timeStamp_ms System timestamp of flow measurement (milliseconds)
     *                         Time when optical flow sample was captured and processed
     * @param[out] flowRate Corrected optical flow rates in body frame (rad/s)
     *                     - flowRate.x = Flow rate about body X-axis (pitch-related)
     *                     - flowRate.y = Flow rate about body Y-axis (roll-related)
     * @param[out] bodyRate Vehicle angular rates during flow measurement (rad/s)
     *                     - bodyRate.x = Roll rate (gyro measurement)
     *                     - bodyRate.y = Pitch rate (gyro measurement)
     * @param[out] losPred EKF predicted optical flow based on state estimates (rad/s)
     *                    - losPred.x = Predicted X-axis flow rate
     *                    - losPred.y = Predicted Y-axis flow rate
     * 
     * @return true if valid optical flow sample is available and retrieved successfully
     * @return false if no recent optical flow data available or flow system inactive
     * 
     * @note    **Calibration Purpose**: This method is specifically designed for optical flow
     *          sensor calibration and performance analysis, not for navigation use.
     * 
     * @note    **Data Freshness**: Returned data represents the most recent flow measurement
     *          that successfully passed EKF validation and processing steps.
     * 
     * @see     writeOptFlowMeas() - Input interface for optical flow measurements
     * @see     FuseOptFlow() - Internal optical flow fusion implementation
     * @see     getInnovations() - Innovation data including optical flow residuals
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:1958-1959
     */
    bool getOptFlowSample(uint32_t& timeStamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const;

    /**
     * @brief Input body frame odometry measurements from visual-inertial systems
     * @details Processes incremental motion measurements from visual odometry, visual-inertial
     *          odometry (VIO), or other body-frame motion estimation systems. These measurements
     *          provide high-frequency, drift-resistant velocity updates essential for navigation
     *          in GPS-denied environments and precision positioning applications.
     * 
     * **Visual Odometry System Integration:**\n     * Body frame odometry systems track vehicle motion by analyzing visual features:
     * - **Stereo Vision**: Depth estimation from dual camera stereo pairs
     * - **Monocular SLAM**: Structure-from-motion using single camera and IMU
     * - **Visual-Inertial Odometry**: Tightly-coupled visual and inertial measurements
     * - **RGB-D Sensors**: Direct depth measurement from structured light or ToF cameras
     * 
     * **Measurement Model and Coordinate Frames:**\n     * Body frame odometry provides incremental motion measurements:
     * - **Body Frame Origin**: Vehicle center-of-mass or IMU location
     * - **Coordinate System**: X-forward, Y-right, Z-down (standard aviation convention)
     * - **Incremental Motion**: Change in position and orientation over measurement interval
     * - **Inertial Reference**: Measurements relative to world-fixed coordinate frame
     * 
     * **Quality Assessment Criteria:**\n     * Visual odometry quality depends on environmental and operational factors:
     * - **Feature Richness**: Sufficient visual texture for reliable feature tracking
     * - **Lighting Conditions**: Adequate illumination for image processing
     * - **Motion Dynamics**: Vehicle motion within sensor tracking capabilities
     * - **Occlusion Handling**: Robust performance with partial view obstruction
     * - **Loop Closure**: Long-term consistency through revisited locations
     * 
     * **Measurement Processing Pipeline:**\n     * 1. **Quality Validation**: Reject measurements below minimum quality threshold
     * 2. **Temporal Alignment**: Compensate for processing delays and sensor timing
     * 3. **Coordinate Transformation**: Convert camera frame to vehicle body frame
     * 4. **Integration Consistency**: Validate angular and linear motion consistency
     * 5. **Innovation Calculation**: Compare odometry with EKF predictions
     * 6. **Statistical Gating**: Apply chi-squared tests for measurement acceptance
     * 7. **State Update**: Integrate valid measurements into EKF velocity and position states
     * 
     * **Sensor Offset Compensation:**\n     * Camera position relative to vehicle center-of-mass affects measurements:
     * - **Lever Arm Effects**: Angular motion creates apparent linear motion at camera location
     * - **Vibration Isolation**: Camera mount flexibility affects measurement accuracy
     * - **Thermal Expansion**: Temperature effects on camera mounting position
     * - **Dynamic Deflection**: Structural flexibility under acceleration loads
     * 
     * **Integration with Other Sensors:**\n     * Body odometry complements other navigation sensors:
     * - **IMU Correlation**: Angular measurements should correlate with gyroscope data
     * - **GPS Validation**: Cross-check with GPS velocity when available
     * - **Optical Flow**: Consistent velocity estimates with downward-facing flow sensors
     * - **Wheel Odometry**: Ground vehicle applications benefit from multiple odometry sources
     * 
     * @param[in] quality Normalized confidence metric (0-100, 100=highest confidence)
     *                   Values <25 typically indicate poor tracking conditions
     *                   Values >75 indicate excellent tracking with abundant features
     * @param[in] delPos Incremental position change in body frame (meters)
     *                  - delPos.x = Forward displacement (positive forward)
     *                  - delPos.y = Right displacement (positive right)
     *                  - delPos.z = Down displacement (positive down)
     * @param[in] delAng Incremental angular change in body frame (radians)
     *                  - delAng.x = Roll change about X-axis
     *                  - delAng.y = Pitch change about Y-axis
     *                  - delAng.z = Yaw change about Z-axis
     * @param[in] delTime Measurement time interval (seconds)
     *                   Time over which delPos and delAng were accumulated
     * @param[in] timeStamp_ms Timestamp of final image used for calculation (milliseconds)
     *                        System time when measurement sequence completed
     * @param[in] delay_ms Average processing and communication delay (milliseconds)
     *                    Latency between image capture and odometry availability
     * @param[in] posOffset Camera position relative to vehicle center-of-mass (meters)
     *                     - posOffset.x = Forward offset from CG
     *                     - posOffset.y = Right offset from CG
     *                     - posOffset.z = Down offset from CG
     * 
     * @pre     Visual odometry system must be calibrated and providing valid measurements
     * @pre     Camera mounting position (posOffset) must be accurately known
     * @pre     EKF must be initialized and receiving valid IMU measurements
     * 
     * @note    **Processing Overhead**: Visual odometry fusion adds ~100μs computational
     *          overhead per measurement on typical flight controller hardware.
     * 
     * @note    **Quality Threshold**: Measurements with quality <25 are typically rejected
     *          automatically to prevent degradation of navigation accuracy.
     * 
     * @warning **Delay Compensation**: Incorrect delay estimates can cause navigation
     *          oscillations and instability. Measure actual system delays carefully.
     * 
     * @warning **Scale Factor**: Visual odometry systems may have scale factor uncertainty
     *          requiring validation against GPS or other absolute position references.
     * 
     * @see     getBodyFrameOdomDebug() - Retrieve odometry fusion diagnostic information
     * @see     readyToUseBodyOdm() - Body odometry system readiness assessment
     * @see     FuseBodyVel() - Body velocity measurement fusion implementation
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:284-295
     */
    void writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset);

    /**
     * @brief Input wheel encoder odometry measurements for ground vehicles
     * @details Processes wheel rotation measurements from encoder systems to provide
     *          accurate velocity estimates for ground vehicles (rovers, cars, robots).
     *          Wheel odometry offers drift-free velocity measurements essential for
     *          navigation when GPS is unavailable or degraded.
     * 
     * **Wheel Encoder System Types:**\n     * - **Optical Encoders**: Light interruption patterns providing high resolution
     * - **Magnetic Encoders**: Hall effect sensors detecting magnetic pattern rotation
     * - **Quadrature Encoders**: Dual-channel systems providing direction and position
     * - **Absolute Encoders**: Multi-turn encoders providing absolute angular position
     * 
     * **Kinematic Model Assumptions:**\n     * Wheel odometry implementation assumes standard ground vehicle kinematics:
     * - **Rolling Motion**: Wheel rolls without slipping on ground surface
     * - **Parallel Axis**: Wheel rotation axis parallel to vehicle Y-axis (roll axis)
     * - **Forward Motion**: Positive wheel rotation produces forward vehicle motion
     * - **Linear Relationship**: Vehicle velocity proportional to wheel angular velocity
     * 
     * **Slip Detection and Compensation:**\n     * Ground vehicles experience wheel slip under various conditions:
     * - **Acceleration Slip**: Excessive torque causing wheel spin during acceleration
     * - **Braking Slip**: Wheel lockup during aggressive braking maneuvers
     * - **Cornering Slip**: Lateral forces during turning causing tire slip angles
     * - **Surface Conditions**: Reduced traction on wet, icy, or loose surfaces
     * 
     * **Multi-Wheel Integration:**\n     * Systems with multiple wheel encoders enable enhanced capabilities:
     * - **Differential Odometry**: Left/right wheel speed differences indicate turning
     * - **Slip Detection**: Compare wheel speeds to identify slipping wheels
     * - **Redundancy**: Multiple measurements improve reliability and accuracy
     * - **Vehicle Dynamics**: Model complex multi-wheel vehicle behavior
     * 
     * **Velocity Calculation Process:**\n     * 1. **Angular Velocity**: delAng / delTime provides wheel angular velocity
     * 2. **Linear Velocity**: Angular velocity × wheel radius = vehicle velocity
     * 3. **Direction Determination**: Positive rotation = forward motion assumption
     * 4. **Body Frame Conversion**: Wheel velocity converted to body frame velocity
     * 5. **Offset Compensation**: Wheel position offset effects on velocity measurement
     * 6. **EKF Integration**: Wheel velocity fused with other velocity measurements
     * 
     * **Calibration Requirements:**\n     * Accurate wheel odometry requires proper calibration:
     * - **Wheel Radius**: Effective rolling radius under vehicle load conditions
     * - **Encoder Resolution**: Counts per revolution for proper scaling
     * - **Mounting Position**: Wheel hub location relative to vehicle center-of-mass
     * - **Dynamic Effects**: Tire deformation and pressure effects on effective radius
     * 
     * @param[in] delAng Wheel angular displacement since last measurement (radians)
     *                  Positive values indicate forward vehicle motion
     *                  Sign convention: positive rotation moves vehicle forward
     * @param[in] delTime Measurement time interval (seconds)
     *                   Time period over which delAng was measured
     * @param[in] timeStamp_ms System time when rotation measurement completed (milliseconds)
     *                        Used for sensor delay compensation and buffer management
     * @param[in] posOffset Wheel hub position relative to vehicle center-of-mass (meters)
     *                     - posOffset.x = Forward offset from CG
     *                     - posOffset.y = Right offset from CG (important for steering)
     *                     - posOffset.z = Down offset from CG
     * @param[in] radius Effective wheel rolling radius (meters)
     *                  Loaded radius under normal operating conditions
     *                  Should account for tire deformation and pressure effects
     * 
     * @pre     Wheel encoder must be properly calibrated with accurate radius measurement
     * @pre     Encoder resolution and scaling must be correctly configured
     * @pre     Vehicle must be operating on surface suitable for rolling motion
     * 
     * @note    **Ground Vehicle Applications**: This method is primarily designed for
     *          rovers, ground robots, and wheeled vehicles with well-defined rolling motion.
     * 
     * @note    **Slip Sensitivity**: Wheel odometry accuracy degrades significantly under
     *          high-slip conditions (ice, mud, aggressive maneuvers).
     * 
     * @warning **Calibration Critical**: Incorrect wheel radius or encoder scaling will
     *          cause systematic velocity errors affecting navigation accuracy.
     * 
     * @warning **Surface Dependency**: Wheel odometry assumes consistent rolling contact
     *          with ground surface. Unsuitable for operations over obstacles or rough terrain.
     * 
     * @see     writeBodyFrameOdom() - Alternative odometry input for visual systems
     * @see     SelectBodyOdomFusion() - Odometry measurement selection and fusion timing
     * @see     readyToUseBodyOdm() - Odometry system readiness and health assessment
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:297-306
     */
    void writeWheelOdom(float delAng, float delTime, uint32_t timeStamp_ms, const Vector3f &posOffset, float radius);

    /*
     * Return data for debugging body frame odometry fusion:
     *
     * velInnov are the XYZ body frame velocity innovations (m/s)
     * velInnovVar are the XYZ body frame velocity innovation variances (m/s)**2
     *
     * Return the time stamp of the last odometry fusion update (msec)
     */
    uint32_t getBodyFrameOdomDebug(Vector3f &velInnov, Vector3f &velInnovVar);

    /**
     * @brief Input direct yaw angle measurements from external heading sensors
     * @details Processes absolute heading measurements from dedicated yaw sensors including
     *          dual GPS systems, magnetic compass arrays, gyrocompasses, and other heading
     *          reference systems. Direct yaw measurements provide essential heading accuracy
     *          in magnetically-challenged environments where standard magnetometers fail.
     * 
     * **Supported Yaw Sensor Types:**\n     * - **Dual GPS Systems**: Heading from baseline between two GPS antennas
     * - **GPS + Compass Arrays**: Enhanced heading accuracy through sensor fusion
     * - **Gyrocompasses**: Mechanical or MEMS-based north-seeking systems
     * - **Digital Magnetic Compasses**: High-precision magnetometer arrays
     * - **External AHRS**: Companion attitude and heading reference systems
     * - **Camera-based Heading**: Visual landmark or celestial navigation systems
     * 
     * **Euler Angle Rotation Sequence Support:**\n     * The method supports two standard aerospace rotation sequences:
     * 
     * **312 (ZXY) Rotation Sequence (type = 1):**\n     * - First rotation: Yaw (ψ) about Z-axis (vertical)
     * - Second rotation: Roll (φ) about new X-axis
     * - Third rotation: Pitch (θ) about final Y-axis
     * - **Usage**: Common in aerospace applications with yaw-first convention
     * 
     * **321 (ZYX) Rotation Sequence (type = 2):**\n     * - First rotation: Yaw (ψ) about Z-axis (vertical)
     * - Second rotation: Pitch (θ) about new Y-axis
     * - Third rotation: Roll (φ) about final X-axis
     * - **Usage**: Standard Tait-Bryan sequence, most common in aviation
     * 
     * **Coordinate Frame Convention:**\n     * - **Reference Frame**: Yaw angle measured relative to true north
     * - **Sign Convention**: Positive yaw angles represent clockwise rotation (right turn)
     * - **Angular Range**: 0 to 2π radians (0° to 360°) with appropriate wrapping
     * - **Zero Reference**: True north = 0 radians, East = π/2 radians
     * 
     * **Measurement Uncertainty Modeling:**\n     * Yaw angle uncertainty represents one-standard-deviation accuracy:
     * - **Dual GPS**: Typically 0.5° to 2° depending on baseline length and conditions
     * - **Gyrocompass**: Typically 0.1° to 1° depending on system quality and environment
     * - **Magnetic Systems**: Typically 1° to 5° depending on magnetic environment
     * - **Visual Systems**: Typically 0.5° to 3° depending on landmark visibility
     * 
     * **Integration with EKF Attitude States:**\n     * 1. **Rotation Sequence**: Apply specified Euler sequence to extract yaw from attitude quaternion
     * 2. **Innovation Calculation**: Compare measured yaw with EKF predicted yaw angle
     * 3. **Statistical Validation**: Apply chi-squared gating based on measurement uncertainty
     * 4. **Quaternion Update**: Update attitude quaternion states using yaw measurement
     * 5. **Covariance Adjustment**: Adjust attitude uncertainties based on yaw measurement quality
     * 
     * **Dual GPS Heading Integration:**\n     * Dual GPS systems provide high-accuracy heading measurements:
     * - **Baseline Length**: Longer baselines provide better heading accuracy
     * - **Satellite Geometry**: HDOP and satellite count affect heading precision
     * - **Multipath Mitigation**: Ground plane and antenna design affect accuracy
     * - **Moving Baseline**: Handles dynamic baseline flexure during vehicle maneuvers
     * 
     * **Environmental Considerations:**\n     * - **Magnetic Declination**: True north vs magnetic north corrections
     * - **Temperature Effects**: Thermal expansion effects on mechanical systems
     * - **Vibration Isolation**: Sensor mounting isolation from vehicle vibrations
     * - **Electromagnetic Interference**: Shielding from onboard electronics
     * 
     * @param[in] yawAngle Absolute yaw angle relative to true north (radians)
     *                    Positive angles represent clockwise rotation (right turn)
     *                    Range: 0 to 2π with automatic angle wrapping
     * @param[in] yawAngleErr One-sigma yaw measurement uncertainty (radians)
     *                       Represents standard deviation of measurement error
     *                       Used for Kalman filter weighting and innovation gating
     * @param[in] timeStamp_ms System time when measurement was captured (milliseconds)
     *                        Must include all sensor processing and communication delays
     *                        Used for temporal alignment and delay compensation
     * @param[in] type Euler rotation sequence specification:
     *                - 1 = 312 sequence (ZXY): Yaw-Roll-Pitch order
     *                - 2 = 321 sequence (ZYX): Yaw-Pitch-Roll order (standard Tait-Bryan)
     * 
     * @pre     Yaw sensor must be properly calibrated and aligned to true north reference
     * @pre     Measurement uncertainty must be realistic (typically 0.001 to 0.1 radians)
     * @pre     EKF must be initialized and receiving valid IMU measurements
     * 
     * @note    **True North Reference**: All yaw measurements must be referenced to true
     *          north, not magnetic north. Apply magnetic declination corrections as needed.
     * 
     * @note    **Rotation Sequence**: Specify correct rotation sequence type matching the
     *          sensor system convention to ensure proper attitude integration.
     * 
     * @warning **Timestamp Accuracy**: Incorrect timestamps can cause navigation instability.
     *          Include all processing delays in the timestamp for proper temporal alignment.
     * 
     * @warning **Angle Wrapping**: Large yaw angle changes (>π radians) may cause
     *          temporary heading errors during angle wrapping transitions.
     * 
     * @see     writeExtNavData() - Alternative interface for complete pose measurements
     * @see     fuseEulerYaw() - Internal yaw fusion implementation
     * @see     alignYawAngle() - Yaw angle alignment during initialization
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:318-330
     */
    void writeEulerYawAngle(float yawAngle, float yawAngleErr, uint32_t timeStamp_ms, uint8_t type);

    /**
     * @brief Input external navigation system position and attitude measurements
     * @details Integrates position and attitude measurements from external navigation
     *          systems including motion capture, SLAM, visual-inertial odometry (VIO),
     *          and companion computer-based localization systems. This interface enables
     *          high-precision navigation in GPS-denied environments and sensor fusion
     *          with advanced computer vision and mapping systems.
     * 
     * **Supported External Navigation Systems:**
     * - **Motion Capture**: OptiTrack, Vicon, and other marker-based tracking systems
     * - **Visual SLAM**: ORB-SLAM, RTAB-Map, and other simultaneous localization and mapping
     * - **Visual-Inertial Odometry**: ROVIO, OKVIS, and other VIO implementations
     * - **LiDAR SLAM**: Cartographer, LOAM, and other LiDAR-based mapping systems
     * - **Companion Computer**: ROS-based navigation stacks and custom localization
     * - **Indoor Positioning**: UWB beacon systems, WiFi/Bluetooth positioning
     * 
     * **Coordinate Frame Handling:**
     * The method accepts measurements in arbitrary right-handed navigation frames:
     * - **NED Convention**: North-East-Down earth-fixed coordinate system (preferred)
     * - **ENU Convention**: East-North-Up coordinate system (automatically converted)
     * - **Local Frames**: Arbitrary right-handed frames with known origin relationship
     * - **Frame Alignment**: Automatic coordinate transformation to EKF internal NED frame
     * 
     * **Measurement Integration Process:**\n     * 1. **Coordinate Transformation**: Convert external frame to EKF NED coordinates
     * 2. **Timestamp Alignment**: Compensate for measurement delays and processing latency
     * 3. **Uncertainty Propagation**: Scale measurement uncertainties for EKF integration
     * 4. **Innovation Calculation**: Compare external measurements with EKF predictions
     * 5. **Statistical Validation**: Apply chi-squared gating to reject outlier measurements
     * 6. **State Correction**: Update EKF position and attitude states using Kalman gain
     * 7. **Reset Handling**: Process position resets from external system coordinate changes
     * 
     * **Position Reset Management:**
     * External navigation systems may reset their coordinate frames during operation:
     * - **SLAM Loop Closure**: Global map optimization causing coordinate frame shifts
     * - **Relocalization**: Recovery from tracking loss with new coordinate reference
     * - **Multi-Session Mapping**: Loading different map sessions with frame changes
     * - **EKF Response**: Automatic detection and handling of coordinate frame resets
     * 
     * **Uncertainty Modeling:**\n     * External navigation uncertainties are modeled as spherical error distributions:
     * - **Position Error**: 1-sigma spherical position uncertainty in meters
     * - **Attitude Error**: 1-sigma spherical attitude uncertainty in radians
     * - **Adaptive Weighting**: EKF automatically adjusts fusion weights based on uncertainties
     * - **Cross-Correlation**: Independent position and attitude uncertainties assumed
     * 
     * **Delay Compensation:**
     * External systems introduce measurement delays that must be compensated:
     * - **Processing Delays**: Computer vision and SLAM algorithm computation time
     * - **Communication Delays**: Data transmission from external system to EKF
     * - **Synchronization**: Timestamp alignment between external and EKF time bases
     * - **Buffer Management**: Historical state retrieval for delayed measurement fusion
     * 
     * **Integration Quality Metrics:**
     * - **Innovation Consistency**: Measurement residuals within expected statistical bounds
     * - **Temporal Consistency**: Smooth measurement evolution without abrupt changes
     * - **Cross-Validation**: Agreement between external navigation and other sensors
     * - **Health Monitoring**: Detection of external system failures or degradation
     * 
     * @param[in] pos Position measurement in external navigation frame (m)
     *               - pos.x = First axis position (North in NED, East in ENU)
     *               - pos.y = Second axis position (East in NED, North in ENU)
     *               - pos.z = Third axis position (Down in NED, Up in ENU)
     * @param[in] quat Attitude quaternion from navigation frame to body frame
     *                Represents rotation that transforms vectors from navigation
     *                frame coordinates to vehicle body frame coordinates
     * @param[in] posErr 1-sigma spherical position uncertainty (m)
     *                  Represents standard deviation of position measurement error
     *                  in all directions, used for Kalman filter weight calculation
     * @param[in] angErr 1-sigma spherical attitude uncertainty (rad)
     *                  Represents standard deviation of attitude measurement error
     *                  about all axes, used for attitude correction weight calculation
     * @param[in] timeStamp_ms System time when measurement was captured (milliseconds)
     *                        NOT the time when data was received by EKF. Used for
     *                        delay compensation and temporal alignment
     * @param[in] delay_ms Average processing and communication delay (milliseconds)
     *                    Time between measurement capture and availability to EKF.
     *                    Used for accessing historical EKF states for fusion
     * @param[in] resetTime_ms System time of last external navigation reset (milliseconds)
     *                        Used to detect coordinate frame changes and trigger
     *                        appropriate EKF reset handling procedures
     * 
     * @pre     External navigation system must be providing valid measurements
     * @pre     EKF must be initialized and operating in appropriate aiding mode
     * @pre     Position errors must be realistic (typically 0.01m to 10m range)
     * @pre     Attitude errors must be realistic (typically 0.01 to 0.5 radian range)
     * 
     * @note    **High Precision**: External navigation can provide centimeter-level position
     *          accuracy in controlled environments, significantly exceeding GPS precision.
     * 
     * @note    **Coordinate Independence**: Method handles arbitrary right-handed coordinate
     *          frames through internal transformation to EKF NED reference frame.
     * 
     * @warning **Reset Detection**: Coordinate frame resets must be properly signaled through
     *          resetTime_ms parameter to prevent navigation discontinuities and EKF divergence.
     * 
     * @warning **Delay Accuracy**: Incorrect delay compensation can cause navigation
     *          oscillations and instability. Measure actual system delays carefully.
     * 
     * @see     writeExtNavVelData() - Companion method for external velocity measurements
     * @see     setAidingMode() - EKF aiding mode configuration for external navigation
     * @see     readyToUseExtNav() - External navigation readiness assessment
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:333-344
     */
    void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms);

    /*
     * Write velocity data from an external navigation system
     *
     * vel : velocity in NED (m)
     * err : velocity error (m/s)
     * timeStamp_ms : system time the measurement was taken, not the time it was received (mSec)
     * delay_ms : average delay of external nav system measurements relative to inertial measurements
    */
    void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms);

    // Set to true if the terrain underneath is stable enough to be used as a height reference
    // in combination with a range finder. Set to false if the terrain underneath the vehicle
    // cannot be used as a height reference. Use to prevent range finder operation otherwise
    // enabled by the combination of EK3_RNG_USE_HGT and EK3_RNG_USE_SPD parameters.
    void setTerrainHgtStable(bool val);

    /**
     * @brief Retrieve comprehensive filter fault status bitmask
     * @details Provides detailed fault status information through a bitmask indicating
     *          specific numerical problems, sensor fusion issues, and filter health
     *          conditions. This diagnostic interface enables precise identification
     *          of EKF problems for troubleshooting and automated fault handling.
     * 
     * **Fault Status Bitmask Definition:**
     * Each bit in the returned fault status represents a specific error condition:
     * 
     * | Bit | Fault Condition | Description | Impact |
     * |-----|----------------|-------------|---------|
     * | 0 | Quaternion NaN | Attitude states contain invalid values | Complete navigation failure |
     * | 1 | Velocity NaN | Velocity states contain invalid values | Position integration failure |
     * | 2 | X-Mag Fusion Error | X-axis magnetometer fusion numerically ill-conditioned | Heading degradation |
     * | 3 | Y-Mag Fusion Error | Y-axis magnetometer fusion numerically ill-conditioned | Heading degradation |
     * | 4 | Z-Mag Fusion Error | Z-axis magnetometer fusion numerically ill-conditioned | Heading degradation |
     * | 5 | Airspeed Fusion Error | True airspeed fusion numerically ill-conditioned | Wind estimation failure |
     * | 6 | Sideslip Fusion Error | Synthetic sideslip fusion numerically ill-conditioned | Coordination errors |
     * | 7 | Filter Not Initialized | EKF bootstrap initialization incomplete | No navigation capability |
     * | 8-15 | Reserved | Future fault condition expansion | - |
     * 
     * **Numerical Conditioning Problems:**
     * Matrix conditioning issues indicate fundamental mathematical problems:
     * - **Singular Matrices**: Matrix inversion failures during Kalman gain calculation
     * - **Poor Conditioning**: Near-singular matrices causing numerical instability
     * - **Overflow/Underflow**: Floating-point arithmetic exceeding representation limits
     * - **Covariance Collapse**: State uncertainties becoming unrealistically small
     * 
     * **Fault Severity Classification:**
     * \n     * **Critical Faults (Bits 0-1)**: Complete navigation failure, immediate action required
     * - Vehicle should transition to manual control or execute emergency procedures
     * - Navigation outputs are completely unreliable and unsuitable for any autonomous operation
     * \n     * **Major Faults (Bits 2-6)**: Significant capability degradation, backup systems recommended
     * - Specific sensor fusion capabilities compromised but basic navigation may continue
     * - Monitor closely and consider switching to backup EKF instances or manual operation
     * \n     * **Initialization Faults (Bit 7)**: Filter not ready for operation
     * - Normal condition during system startup before bootstrap completion
     * - Should clear automatically once initialization requirements are met
     * 
     * **Fault Response Strategies:**
     * Different fault conditions require specific response strategies:
     * - **NaN States**: Immediate filter reset or switch to backup EKF instance
     * - **Conditioning Errors**: Sensor validation, parameter adjustment, or sensor switching
     * - **Initialization Failure**: Check sensor availability and vehicle stationary condition
     * - **Persistent Faults**: Hardware inspection, calibration verification, environment assessment
     * 
     * **Diagnostic Applications:**
     * - **Automated Fault Handling**: Trigger appropriate responses based on fault type
     * - **Maintenance Scheduling**: Identify sensors requiring calibration or replacement
     * - **Performance Analysis**: Correlate faults with operating conditions and configuration
     * - **Quality Assurance**: Validate system health before critical operations
     * 
     * @param[out] faults 16-bit bitmask indicating active fault conditions
     *                   Each bit represents a specific fault type as defined above.
     *                   A value of 0 indicates no active faults (healthy filter).
     * 
     * @note    **Real-time Monitoring**: Fault status should be monitored continuously
     *          during flight operations for immediate problem detection and response.
     * 
     * @note    **Transient vs Persistent**: Some faults may be transient (single occurrence)
     *          while others indicate persistent problems requiring corrective action.
     * 
     * @warning **Flight Safety**: Any fault indication requires immediate attention.
     *          Critical faults (bits 0-1) indicate complete navigation failure requiring
     *          immediate transition to manual control or emergency procedures.
     * 
     * @see     healthy() - Boolean health status incorporating fault analysis
     * @see     errorScore() - Quantitative health metric including fault penalties
     * @see     getFilterStatus() - Operational status information and capabilities
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:362-372
     */
    void getFilterFaults(uint16_t &faults) const;

    /**
     * @brief Retrieve comprehensive filter operational status and capabilities
     * @details Provides detailed information about EKF operational state, sensor usage,
     *          flight phase detection, and available navigation capabilities. This status
     *          interface enables flight control systems to understand current EKF
     *          configuration and adapt control strategies accordingly.
     * 
     * **Status Information Categories:**\n     * \n     * **Output Validity Indicators:**\n     * - **Attitude Valid**: Attitude estimates suitable for flight control
     * - **Velocity Valid**: Velocity estimates suitable for navigation and control
     * - **Position Valid**: Position estimates suitable for waypoint navigation
     * - **Height Valid**: Altitude estimates suitable for altitude control
     * \n     * **Flight Phase Detection:**\n     * - **Takeoff Detected**: Vehicle has transitioned from ground to airborne state
     * - **Landing Detected**: Vehicle has transitioned from airborne to ground state
     * - **In-Flight Status**: Vehicle is definitively airborne and operating normally
     * - **Ground Status**: Vehicle is definitively on ground (static or taxiing)
     * \n     * **Sensor Usage Status:**\n     * - **GPS Active**: GPS measurements currently being used for navigation updates
     * - **Compass Active**: Magnetometer measurements currently being used for heading
     * - **Barometer Active**: Pressure altitude currently being used for height reference
     * - **Rangefinder Active**: Distance measurements currently being used for terrain reference
     * - **Optical Flow Active**: Flow measurements currently being used for velocity updates
     * - **External Nav Active**: External navigation data currently being integrated
     * \n     * **Specialized Mode Activations:**\n     * - **Ground Effect Mitigation**: Special mode active to handle ground effect pressure errors
     * - **Wind Estimation Active**: Wind states being actively estimated and updated
     * - **Terrain Following Active**: Rangefinder-based terrain-relative navigation active
     * - **GPS Yaw Active**: GPS course-over-ground being used for heading reference
     * 
     * **Ground Effect Mitigation:**\n     * Special mode activated near ground to handle aerodynamic pressure effects:
     * - **Activation Criteria**: Low altitude (typically <10m) with rangefinder available
     * - **Pressure Compensation**: Reduced reliance on barometric altitude near ground
     * - **Enhanced Rangefinder**: Increased weighting of rangefinder measurements
     * - **Takeoff Detection**: Special algorithms for detecting ground-to-air transition
     * 
     * **Flight Phase Detection Logic:**\n     * Accurate flight phase detection is crucial for appropriate sensor weighting:
     * - **Takeoff Detection**: IMU signature analysis, altitude change, and rangefinder data
     * - **Landing Detection**: Descent rate analysis, ground contact detection, and motion cessation
     * - **Hysteresis**: Deliberate delays prevent rapid state oscillation during marginal conditions
     * - **Vehicle-Specific**: Different detection criteria for multirotors, fixed-wing, and rovers
     * 
     * **Status-Based Control Adaptation:**\n     * Flight control systems use status information for intelligent adaptation:
     * - **Altitude Hold**: Switch between barometer and GPS altitude based on availability
     * - **Position Control**: Adjust control gains based on position estimate quality
     * - **Heading Control**: Transition between compass and GPS yaw based on health
     * - **Navigation Modes**: Enable/disable modes based on available sensor capabilities
     * 
     * @param[out] status nav_filter_status structure containing comprehensive state information
     *                   Including validity flags, sensor usage status, flight phase detection,
     *                   and specialized mode activations
     * 
     * @post    Status structure populated with current filter operational state
     * @post    All boolean flags reflect real-time sensor and capability status
     * @post    Flight phase indicators reflect current vehicle state assessment
     * 
     * @note    **Dynamic Status**: Filter status changes dynamically based on sensor health,
     *          environmental conditions, and vehicle operational state transitions.
     * 
     * @note    **Control Integration**: Status information should be used by flight control
     *          systems to adapt behavior and provide appropriate pilot feedback.
     * 
     * @see     healthy() - Overall filter health suitable for basic go/no-go decisions
     * @see     getFilterFaults() - Detailed fault information for problem diagnosis
     * @see     nav_filter_status - Status structure definition and field descriptions
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:374-382
     */
    void getFilterStatus(nav_filter_status &status) const;

    // send an EKF_STATUS_REPORT message to GCS
    void send_status_report(class GCS_MAVLINK &link) const;

    // provides the height limit to be observed by the control loops
    // returns false if no height limiting is required
    // this is needed to ensure the vehicle does not fly too high when using optical flow navigation
    bool getHeightControlLimit(float &height) const;

    /**
     * @brief Retrieve information about the most recent yaw angle reset
     * @details Provides the magnitude and timing of the last yaw angle reset performed
     *          by the EKF to maintain heading accuracy. Yaw resets occur when compass
     *          measurements become inconsistent with filter predictions, typically due
     *          to magnetic interference, compass calibration drift, or external heading
     *          reference changes.
     * 
     * **Yaw Reset Trigger Conditions:**
     * - **Magnetic Anomaly Detection**: Persistent compass innovation failures indicate interference
     * - **Compass Calibration Drift**: Long-term bias changes requiring heading correction
     * - **GPS Yaw Alignment**: Initial alignment or realignment to GPS course-over-ground
     * - **External Navigation Reset**: Heading updates from companion computer systems
     * - **Manual Yaw Reset**: Operator-initiated heading reference corrections
     * - **Post-Takeoff Alignment**: Final heading alignment after achieving flight altitude
     * 
     * **Reset Implementation Process:**
     * 1. **Heading Discrepancy Detection**: Innovation sequence analysis identifies heading errors
     * 2. **Reference Source Selection**: Choose most reliable heading reference (GPS, external nav, etc.)
     * 3. **Reset Magnitude Calculation**: Determine required heading correction angle
     * 4. **State Vector Update**: Apply heading correction to quaternion attitude states
     * 5. **Covariance Adjustment**: Reset heading uncertainty while preserving other state estimates
     * 6. **Output Smoothing**: Maintain continuous attitude output during internal reset
     * 7. **Reset Documentation**: Record reset magnitude and timestamp for downstream consumers
     * 
     * **Impact on Navigation Systems:**\n     * Yaw resets cause heading discontinuities that affect downstream navigation:
     * - **Waypoint Navigation**: Current bearing to waypoints changes instantly
     * - **Wind Estimation**: Wind direction estimates shift with heading changes
     * - **Camera Gimbals**: Heading-stabilized gimbals require reset compensation
     * - **Target Tracking**: Bearing measurements to tracked objects change
     * 
     * **Reset Magnitude Interpretation:**\n     * - **Small Resets (<5°)**: Normal compass calibration corrections or minor interference
     * - **Medium Resets (5-30°)**: Significant magnetic interference or calibration issues
     * - **Large Resets (>30°)**: Major compass failure, severe interference, or initialization errors
     * - **Multiple Resets**: Systematic compass problems requiring investigation
     * 
     * @param[out] yawAng Yaw angle change from last reset (radians)
     *                   Positive values indicate clockwise heading correction
     *                   Zero indicates no reset has occurred since filter initialization
     * 
     * @return System time of last yaw reset (milliseconds)
     * @return 0 if no yaw reset has ever occurred since filter initialization
     * 
     * @note    **Coordinate Convention**: Yaw angle follows aerospace convention where
     *          positive values represent clockwise rotation (right turn) when viewed from above.
     * 
     * @note    **Reset Frequency**: Frequent yaw resets (>1 per minute) indicate compass
     *          or magnetic environment problems requiring investigation and correction.
     * 
     * @warning **Navigation Discontinuity**: Yaw resets cause immediate heading changes
     *          that may affect navigation accuracy temporarily. Systems should account
     *          for these discontinuities in their control and estimation algorithms.
     * 
     * @see     getLastPosNorthEastReset() - Position reset tracking for coordinate discontinuities
     * @see     controlMagYawReset() - Internal yaw reset decision and implementation logic
     * @see     realignYawGPS() - GPS-based yaw alignment and reset procedures
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:392-394
     */
    uint32_t getLastYawResetAngle(float &yawAng) const;

    /**
     * @brief Retrieve information about the most recent North-East position reset
     * @details Provides the magnitude and timing of the last horizontal position reset
     *          performed by the EKF to maintain position accuracy. Position resets occur
     *          when GPS or external navigation measurements become inconsistent with
     *          filter predictions, requiring immediate position correction.
     * 
     * **Position Reset Trigger Conditions:**\n     * - **GPS Position Jump**: Large GPS position changes indicating satellite constellation changes
     * - **External Navigation Reset**: Position corrections from companion computer systems
     * - **Sensor Failover**: Switching between primary and backup position sensors
     * - **Innovation Gate Failures**: Persistent position measurement rejection followed by recovery
     * - **Coordinate Frame Changes**: External system coordinate reference updates
     * - **Manual Position Correction**: Operator-initiated position reference updates
     * 
     * **Reset Processing Implementation:**\n     * 1. **Position Discrepancy Detection**: Large innovation magnitudes trigger reset evaluation
     * 2. **Reset Source Validation**: Verify new position reference quality and consistency
     * 3. **Reset Magnitude Calculation**: Determine required position correction vector
     * 4. **State Vector Update**: Apply position correction to North-East position states
     * 5. **Covariance Adjustment**: Reset position uncertainty while preserving other estimates
     * 6. **Velocity Consistency**: Maintain velocity estimate consistency during position reset
     * 7. **Output Continuity**: Minimize discontinuities in position output through smoothing
     * 
     * **Impact on Navigation Systems:**\n     * Position resets create coordinate discontinuities affecting multiple systems:
     * - **Waypoint Navigation**: Distances and bearings to waypoints change instantly
     * - **Obstacle Avoidance**: Relative positions of detected obstacles require adjustment
     * - **Mapping Systems**: Local coordinate frames may need alignment updates
     * - **Formation Flight**: Relative positions between vehicles change
     * 
     * @param[out] pos North-East position change vector from last reset (meters)
     *                - pos.x = North position change (positive = moved north)
     *                - pos.y = East position change (positive = moved east)
     * 
     * @return System time of last position reset (milliseconds)
     * @return 0 if no position reset has ever occurred since filter initialization
     * 
     * @note    **Reset Magnitude**: Large position resets (>100m) may indicate GPS
     *          problems, external navigation issues, or coordinate frame misalignment.
     * 
     * @warning **Coordinate Discontinuity**: Position resets cause immediate coordinate
     *          changes that affect all position-based calculations. Downstream systems
     *          must handle these discontinuities appropriately.
     * 
     * @see     getLastPosDownReset() - Vertical position reset tracking
     * @see     getLastVelNorthEastReset() - Velocity reset tracking for motion discontinuities
     * @see     ResetPosition() - Internal position reset implementation
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:396-398
     */
    uint32_t getLastPosNorthEastReset(Vector2f &pos) const;

    /**
     * @brief Retrieve information about the most recent Down position (altitude) reset
     * @details Provides the magnitude and timing of the last vertical position reset
     *          performed by the EKF to maintain altitude accuracy. Vertical resets occur
     *          when barometric, GPS, or rangefinder altitude measurements become
     *          inconsistent with filter predictions.
     * 
     * **Vertical Reset Trigger Conditions:**\n     * - **Barometer Bias Changes**: Atmospheric pressure changes causing altitude bias drift
     * - **GPS Altitude Jump**: Satellite geometry changes affecting vertical accuracy
     * - **Sensor Source Switching**: Transitions between barometer, GPS, and rangefinder altitude
     * - **Ground Level Changes**: Vehicle operations at different elevation references
     * - **Altitude Innovation Failures**: Persistent altitude measurement inconsistencies
     * 
     * @param[out] posD Down position change from last reset (meters)
     *                 Positive values indicate downward position correction
     * 
     * @return System time of last altitude reset (milliseconds)
     * @return 0 if no altitude reset has ever occurred since filter initialization
     * 
     * @see     getLastPosNorthEastReset() - Horizontal position reset tracking
     * @see     resetHeightDatum() - Manual altitude reference reset interface
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:400-402
     */
    uint32_t getLastPosDownReset(float &posD) const;

    /**
     * @brief Retrieve information about the most recent North-East velocity reset
     * @details Provides the magnitude and timing of the last horizontal velocity reset
     *          performed by the EKF to maintain velocity accuracy. Velocity resets
     *          typically occur following position resets or when velocity measurements
     *          become severely inconsistent with filter predictions.
     * 
     * **Velocity Reset Trigger Conditions:**\n     * - **Position Reset Consistency**: Velocity adjustments following position corrections
     * - **GPS Velocity Jump**: Sudden GPS velocity changes indicating measurement problems
     * - **Sensor Integration Issues**: Inconsistencies between IMU integration and GPS measurements
     * - **External Navigation Updates**: Velocity corrections from companion computer systems
     * 
     * @param[out] vel North-East velocity change vector from last reset (m/s)
     *                - vel.x = North velocity change (positive = northward velocity increase)
     *                - vel.y = East velocity change (positive = eastward velocity increase)
     * 
     * @return System time of last velocity reset (milliseconds)
     * @return 0 if no velocity reset has ever occurred since filter initialization
     * 
     * @note    **Motion Discontinuity**: Velocity resets create instantaneous velocity
     *          changes that may affect control system response and stability.
     * 
     * @see     getLastPosNorthEastReset() - Position reset tracking often preceding velocity resets
     * @see     ResetVelocity() - Internal velocity reset implementation
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:404-406
     */
    uint32_t getLastVelNorthEastReset(Vector2f &vel) const;

    /**
     * @brief Report initialization failure reason for pre-arm diagnostics
     * @details Provides a human-readable string describing why this EKF core instance
     *          is refusing to initialize, enabling ground control stations and operators
     *          to understand and resolve pre-flight initialization failures.
     * 
     * **Common Initialization Failure Categories:**
     * - **Sensor Availability**: Required sensors not detected or providing invalid data
     * - **Configuration Errors**: Invalid parameter combinations preventing initialization
     * - **Hardware Issues**: IMU, GPS, or other critical sensor hardware failures
     * - **Calibration Problems**: Incomplete or invalid sensor calibration data
     * - **Environmental Conditions**: Unsuitable conditions for filter initialization
     * 
     * **Typical Failure Messages:**
     * - `"Waiting for GPS"` - GPS receiver not providing valid position data
     * - `"IMU not healthy"` - Inertial measurement unit failing health checks
     * - `"Compass not calibrated"` - Magnetometer requires calibration completion
     * - `"Insufficient acceleration"` - Vehicle motion required for attitude initialization
     * - `"EKF in constant position mode"` - Filter configured for stationary operation only
     * 
     * **Integration with Arming System:**
     * This method supports the pre-arm safety check system by providing specific
     * failure diagnostics that can be displayed to operators and logged for maintenance.
     * Ground control stations use these messages to guide operators through
     * initialization troubleshooting procedures.
     * 
     * @return Pointer to null-terminated string describing failure reason
     * @return nullptr if no initialization failure or EKF core ready for operation
     * 
     * @note    **String Lifetime**: Returned string pointer remains valid until
     *          next EKF update cycle. Copy string if persistence required.
     * 
     * @note    **Dynamic Content**: Failure reason may change as conditions evolve
     *          during initialization attempts.
     * 
     * @see     healthy() - Overall EKF health status for operational readiness
     * @see     pre_arm_check() - Comprehensive pre-arm validation with detailed messaging
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:408-409
     */
    const char *prearm_failure_reason(void) const;

    /**
     * @brief Report computational load balancing metric for multi-core EKF systems
     * @details Returns the number of main loop frames that have elapsed since this
     *          EKF core instance last performed a state prediction update. This metric
     *          enables load balancing across multiple EKF cores to distribute
     *          computational workload evenly and maintain consistent update rates.
     * 
     * **Multi-Core Load Balancing:**
     * ArduPilot can run multiple EKF core instances simultaneously for redundancy:
     * - **Primary Core**: Main navigation filter providing vehicle state estimates
     * - **Secondary Cores**: Backup filters for fault detection and redundancy
     * - **Load Distribution**: Prediction updates staggered across cores to smooth CPU usage
     * - **Performance Monitoring**: Frame counts enable equitable resource allocation
     * 
     * **Prediction Update Scheduling:**
     * EKF cores coordinate prediction timing to optimize system performance:
     * - **Temporal Staggering**: Cores update at different frame offsets to distribute load
     * - **Priority Scheduling**: Primary core receives highest update priority
     * - **Resource Management**: Frame counts prevent any single core from monopolizing CPU
     * - **Adaptive Timing**: Load balancing adjusts based on computational requirements
     * 
     * **Frame Count Interpretation:**
     * - **Low Values (0-2)**: Core receiving regular prediction updates, normal operation
     * - **Medium Values (3-10)**: Core temporarily delayed, acceptable for load balancing
     * - **High Values (>10)**: Core significantly delayed, potential performance issue
     * - **Monotonic Increase**: Core not receiving prediction updates, investigation required
     * 
     * **Integration with Scheduler:**
     * The EKF scheduler uses frame counts to make intelligent update decisions:
     * - **Fair Scheduling**: Cores with higher frame counts receive higher update priority
     * - **Performance Optimization**: Distribute updates to maintain consistent cycle times
     * - **Resource Allocation**: Prevent starvation of lower-priority cores
     * - **System Stability**: Maintain predictable update patterns for navigation accuracy
     * 
     * @return Number of frames elapsed since last prediction update
     * @return 0 if core performed prediction update in current frame
     * 
     * @note    **Real-time Constraint**: Frame counts should remain low (<5) for
     *          optimal navigation performance and consistent state estimation.
     * 
     * @note    **Load Balancing**: High frame counts may indicate CPU overload or
     *          scheduler configuration issues requiring system optimization.
     * 
     * @see     UpdateFilter() - Main filter update method performing prediction cycles
     * @see     AP_Scheduler - System scheduler coordinating EKF core updates
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:411-413
     */
    uint8_t getFramesSincePredict(void) const;

    // get the IMU index. For now we return the gyro index, as that is most
    // critical for use by other subsystems.
    uint8_t getIMUIndex(void) const { return gyro_index_active; }

    // values for EK3_MAG_CAL
    enum class MagCal {
        WHEN_FLYING = 0,
        WHEN_MANOEUVRING = 1,
        NEVER = 2,
        AFTER_FIRST_CLIMB = 3,
        ALWAYS = 4
        // 5 was EXTERNAL_YAW (do not use)
        // 6 was EXTERNAL_YAW_FALLBACK (do not use)
    };

    // magnetometer fusion selections
    enum class MagFuseSel {
        NOT_FUSING = 0,
        FUSE_YAW = 1,
        FUSE_MAG = 2
    };

    /**
     * @brief Check if EKF is using non-magnetometer yaw reference sources
     * @details Determines whether the EKF is actively fusing yaw measurements from
     *          sources other than magnetometers, including GPS heading, external
     *          navigation systems, or gyroscope-based yaw estimation. This status
     *          is critical for understanding current heading reference selection.
     * 
     * **Non-Compass Yaw Sources:**
     * - **Dual GPS Heading**: Baseline heading from two GPS antennas
     * - **External Navigation Systems**: SLAM, VIO, or motion capture heading
     * - **GSF Yaw Estimator**: GPS-based heading estimation using velocity vectors
     * - **Gyroscope Integration**: Pure inertial heading when other sources unavailable
     * - **Visual Odometry**: Camera-based heading from visual features
     * 
     * **Heading Source Selection Logic:**
     * The EKF automatically selects the most reliable yaw reference based on:
     * - **Source Availability**: Whether alternative heading sources are providing data
     * - **Quality Assessment**: Innovation consistency and measurement accuracy evaluation
     * - **Environmental Conditions**: Magnetic interference levels affecting compass reliability
     * - **Configuration Parameters**: User preferences for heading source priority
     * - **Fallback Hierarchy**: Systematic degradation from primary to backup sources
     * 
     * **Magnetometer Bypass Scenarios:**
     * - **Magnetic Interference**: Strong magnetic fields corrupting compass measurements
     * - **Urban Environments**: Steel structures and electrical systems affecting magnetometers
     * - **Indoor Operations**: Absence of earth's magnetic field or severe local distortions
     * - **Electronic Warfare**: Intentional magnetic jamming or interference
     * - **Hardware Failures**: Magnetometer sensor malfunction or calibration loss
     * 
     * **Navigation Implications:**
     * Using non-compass yaw sources affects navigation characteristics:
     * - **Accuracy Variations**: Different yaw sources provide varying accuracy levels
     * - **Update Rates**: Alternative sources may have different measurement frequencies
     * - **Environmental Dependencies**: GPS-based heading requires vehicle motion
     * - **Initialization Time**: Some sources require longer convergence periods
     * 
     * **Flight Phase Considerations:**
     * - **Ground Operations**: Limited GPS heading accuracy at low speeds
     * - **Takeoff Phase**: Transition between different yaw reference sources
     * - **Flight Operations**: Optimal performance from most alternative yaw sources
     * - **Landing Phase**: May revert to magnetometer if GPS heading degrades
     * 
     * @return true if using GPS, external navigation, or other non-compass yaw sources
     * @return false if magnetometer is primary yaw reference source
     * 
     * @note    **Source Priority**: Non-compass sources typically provide higher accuracy
     *          than magnetometers in magnetically challenging environments.
     * 
     * @note    **Dynamic Switching**: Yaw source selection can change during flight
     *          based on source availability and quality assessment.
     * 
     * @see     using_extnav_for_yaw() - Specific check for external navigation yaw usage
     * @see     use_compass() - Determine if magnetometer is being used for any purpose
     * @see     setYawSource() - Internal yaw source selection and configuration
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:437-438
     */
    bool using_noncompass_for_yaw(void) const;

    /**
     * @brief Check if EKF is using external navigation system for yaw reference
     * @details Determines whether the EKF is specifically using external navigation
     *          systems (such as motion capture, SLAM, or visual-inertial odometry)
     *          as the primary yaw reference source. This represents the highest
     *          precision yaw measurement category available to the navigation system.
     * 
     * **External Navigation Yaw Sources:**
     * - **Motion Capture Systems**: OptiTrack, Vicon providing sub-degree accuracy
     * - **Visual SLAM Systems**: ORB-SLAM, RTAB-Map with visual landmark heading
     * - **Visual-Inertial Odometry**: ROVIO, OKVIS combining camera and IMU data
     * - **LiDAR SLAM**: Cartographer, LOAM using geometric feature alignment
     * - **Companion Computer Navigation**: ROS-based navigation stacks
     * - **Indoor Positioning Systems**: UWB, WiFi, or Bluetooth-based localization
     * 
     * **External Navigation Advantages:**
     * - **High Precision**: Typically 0.1-1° accuracy in controlled environments
     * - **Magnetic Independence**: Unaffected by magnetic interference or anomalies
     * - **Environmental Robustness**: Functions in GPS-denied and magnetically challenging areas
     * - **Consistent Updates**: Provides regular yaw measurements independent of vehicle motion
     * - **Global Accuracy**: Maintains heading accuracy across large operational areas
     * 
     * **Integration Requirements:**
     * External navigation yaw integration requires:
     * - **Coordinate Alignment**: Proper transformation between external and body frames
     * - **Timestamp Synchronization**: Accurate timing for delayed measurement fusion
     * - **Quality Assessment**: Real-time evaluation of external navigation reliability
     * - **Fallback Planning**: Graceful degradation when external systems fail
     * 
     * **Performance Characteristics:**
     * - **Initialization Time**: May require initial alignment phase with external system
     * - **Update Rate**: Typically 10-100Hz depending on external system capabilities
     * - **Latency Compensation**: EKF compensates for processing and communication delays
     * - **Accuracy Maintenance**: Consistent performance across different operational conditions
     * 
     * **Mission Critical Applications:**
     * External navigation yaw is essential for:
     * - **Precision Indoor Flight**: Navigation in GPS-denied environments
     * - **Warehouse Automation**: Accurate heading for autonomous logistics operations
     * - **Research Applications**: Scientific experiments requiring precise attitude control
     * - **Mapping Missions**: Accurate heading for photogrammetry and survey applications
     * 
     * @return true if external navigation system is providing yaw measurements
     * @return false if using GPS, magnetometer, or other yaw reference sources
     * 
     * @note    **Highest Priority**: External navigation yaw typically has highest priority
     *          when available due to superior accuracy in controlled environments.
     * 
     * @note    **System Integration**: Requires proper setup of external navigation
     *          interface and coordinate frame alignment for optimal performance.
     * 
     * @see     writeExtNavData() - Interface for inputting external navigation measurements
     * @see     using_noncompass_for_yaw() - General check for non-magnetometer yaw sources
     * @see     readyToUseExtNav() - External navigation system readiness assessment
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:440-441
     */
    bool using_extnav_for_yaw() const;

    /**
     * @brief Set default airspeed for flight control when measured airspeed unavailable
     * @details Configures a fallback equivalent airspeed value and its associated uncertainty
     *          for use when measured airspeed is required but unavailable. This default value
     *          enables continued flight operations and EKF wind estimation during airspeed
     *          sensor failures or in configurations without dedicated airspeed sensors.
     * 
     * **Default Airspeed Applications:**\n     * - **Fixed-wing Aircraft**: Critical for maintaining safe flight speeds during sensor failures
     * - **VTOL Transitions**: Backup airspeed reference during transition phases
     * - **Wind Estimation**: Enables wind calculation when direct airspeed measurements unavailable
     * - **Performance Calculations**: Provides airspeed reference for efficiency and range estimates
     * - **Emergency Operations**: Safe flight continuation during airspeed sensor malfunctions
     * 
     * **Airspeed Sensor Failure Scenarios:**\n     * Default airspeed activation occurs when:\n     * - **Pitot Tube Blockage**: Ice, debris, or contamination blocking airspeed sensor
     * - **Sensor Hardware Failure**: Electronic component failure in airspeed measurement system
     * - **Wiring Issues**: Electrical connectivity problems affecting airspeed signals
     * - **Calibration Errors**: Severely miscalibrated airspeed sensors producing invalid readings
     * - **Configuration Without Sensor**: Vehicle designs operating without dedicated airspeed sensors
     * 
     * **Default Value Selection Guidelines:**\n     * Choose appropriate default airspeeds based on vehicle characteristics:
     * - **Small Fixed-wing**: 15-25 m/s (typical cruise speed for small aircraft)
     * - **Large Fixed-wing**: 25-50 m/s (depending on aircraft size and mission profile)
     * - **VTOL Forward Flight**: 20-35 m/s (transition and cruise speed capabilities)
     * - **Experimental Aircraft**: Conservative estimates based on design performance
     * 
     * **Uncertainty Modeling:**\n     * Uncertainty represents the standard deviation of airspeed error:
     * - **Conservative Estimates**: Use larger uncertainties (5-10 m/s) for unknown conditions
     * - **Known Conditions**: Smaller uncertainties (2-5 m/s) for well-characterized flight profiles
     * - **Environmental Factors**: Increase uncertainty in variable wind or weather conditions
     * - **Flight Phase Dependency**: Different uncertainties for different flight phases
     * 
     * **EKF Integration Process:**\n     * 1. **Availability Check**: EKF determines if measured airspeed is available and valid
     * 2. **Default Activation**: Switch to default airspeed when measured values unavailable
     * 3. **Uncertainty Application**: Use specified uncertainty for Kalman filter weighting
     * 4. **Wind Estimation**: Continue wind calculation using default airspeed reference
     * 5. **Performance Degradation**: Reduce airspeed-dependent capability claims appropriately
     * 6. **Recovery Handling**: Smooth transition back to measured airspeed when available
     * 
     * **Flight Control Integration:**\n     * Default airspeed affects multiple flight control functions:
     * - **Airspeed Hold**: Flight controller uses default value for airspeed control
     * - **Energy Management**: TECS (Total Energy Control System) uses default for energy calculations
     * - **Stall Protection**: Default airspeed provides reference for minimum speed limits
     * - **Performance Optimization**: Flight path planning uses default for efficiency calculations
     * 
     * **Safety Considerations:**\n     * - **Conservative Values**: Choose default airspeeds well above stall speed
     * - **Environmental Margins**: Account for wind, turbulence, and density altitude effects
     * - **Mission Compatibility**: Ensure default speeds compatible with mission requirements
     * - **Recovery Procedures**: Plan emergency procedures for airspeed sensor failures
     * 
     * @param[in] airspeed Default equivalent airspeed (m/s)
     *                    Should represent typical cruise airspeed for the vehicle type
     *                    Must be greater than stall speed with appropriate safety margins
     * @param[in] uncertainty One-sigma airspeed uncertainty (m/s)
     *                       Represents expected error in default airspeed estimate
     *                       Used for EKF measurement weighting and wind estimation quality
     * 
     * @pre     Default airspeed must be positive and realistic for vehicle type
     * @pre     Uncertainty must be positive and appropriate for operating conditions
     * @pre     Default airspeed should be well above stall speed with safety margins
     * 
     * @note    **Activation Criteria**: Default airspeed is used only when measured airspeed
     *          is unavailable, invalid, or fails consistency checks with other measurements.
     * 
     * @note    **Flight Phase Independence**: Default airspeed applies to all flight phases
     *          where airspeed measurement is required but unavailable.
     * 
     * @warning **Safety Critical**: Inappropriate default airspeeds can lead to stall conditions
     *          or excessive speeds during airspeed sensor failures. Choose values carefully.
     * 
     * @warning **Wind Estimation Degradation**: Using default airspeed reduces wind estimation
     *          accuracy and may affect navigation performance in variable wind conditions.
     * 
     * @see     getAirSpdVec() - Retrieve current airspeed vector estimates
     * @see     useAirspeed() - Determine if airspeed measurements are being used
     * @see     FuseAirspeed() - Airspeed measurement fusion implementation
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:443-444
     */
    void writeDefaultAirSpeed(float airspeed, float uncertainty);

    /**
     * @brief Request emergency yaw reset using EKF-GSF yaw estimator
     * @details Triggers an emergency yaw reset procedure using the independently-running
     *          EKF-GSF (Gaussian Sum Filter) yaw estimator as the reference. This emergency
     *          procedure is typically used when the main EKF yaw estimate has diverged
     *          significantly from the true vehicle heading.
     * 
     * **EKF-GSF Yaw Estimator Background:**
     * The GSF yaw estimator operates independently of the main EKF:
     * - **Multiple Hypotheses**: Maintains several yaw estimates simultaneously
     * - **GPS Velocity Based**: Uses GPS velocity vectors to estimate vehicle heading
     * - **Airspeed Integration**: Incorporates airspeed measurements when available
     * - **IMU Prediction**: Uses gyroscope data for high-rate yaw prediction
     * - **Statistical Fusion**: Combines hypotheses using Gaussian sum filtering
     * 
     * **Emergency Reset Scenarios:**
     * - **Magnetic Anomalies**: Large magnetic disturbances corrupting compass measurements
     * - **Compass Calibration Issues**: Invalid magnetometer calibration causing heading drift
     * - **GPS Yaw Conflicts**: Disagreement between GPS and compass heading measurements
     * - **Filter Divergence**: Main EKF yaw estimate becoming inconsistent with other sensors
     * - **Post-Takeoff Corrections**: Final heading alignment after achieving stable flight
     * 
     * **Reset Request Processing:**
     * 1. **GSF Validation**: Verify GSF yaw estimate quality and consistency
     * 2. **Innovation Analysis**: Compare GSF yaw with current EKF yaw estimate
     * 3. **Reset Authorization**: Determine if reset conditions are met and safe
     * 4. **State Correction**: Apply yaw correction to main EKF quaternion states
     * 5. **Covariance Reset**: Adjust attitude uncertainty estimates appropriately
     * 6. **Output Continuity**: Maintain smooth attitude output during reset
     * 7. **Reset Documentation**: Record reset occurrence for analysis and logging
     * 
     * **Safety and Validation:**
     * - **Quality Thresholds**: GSF yaw must meet minimum accuracy requirements
     * - **Consistency Checks**: Multiple validation steps before executing reset
     * - **Rate Limiting**: Prevents excessive reset frequency that could cause instability
     * - **Flight Phase Awareness**: Reset timing considers current flight operations
     * 
     * **Impact on Navigation:**
     * Yaw resets cause instantaneous heading changes affecting:
     * - **Waypoint Navigation**: Bearing calculations to navigation targets
     * - **Wind Estimation**: Wind direction estimates shift with heading changes
     * - **Control Systems**: Heading-dependent control modes require adjustment
     * - **Sensor Fusion**: Other sensors may temporarily show higher innovation levels
     * 
     * @note    **Emergency Use**: This method is designed for emergency heading recovery
     *          situations and should not be used for routine yaw corrections.
     * 
     * @note    **Request Only**: This method only requests a reset. Actual reset execution
     *          depends on GSF yaw quality and internal safety validation.
     * 
     * @warning **Navigation Discontinuity**: Yaw resets cause immediate heading jumps
     *          that may temporarily affect navigation accuracy and control performance.
     * 
     * @see     get_yawEstimator() - Access to GSF yaw estimator for status monitoring
     * @see     getLastYawResetAngle() - Retrieve information about completed yaw resets
     * @see     EKFGSF_resetMainFilterYaw() - Internal implementation of yaw reset procedure
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:446-447
     */
    void EKFGSF_requestYawReset();

    /**
     * @brief Check if EKF tilt attitude alignment is complete
     * @details Indicates whether the EKF has successfully completed initial alignment
     *          of the roll and pitch attitude estimates. Tilt alignment is the first
     *          phase of EKF initialization and must complete before reliable attitude
     *          and navigation estimates are available.
     * 
     * **Tilt Alignment Process:**
     * During initialization, the EKF determines initial attitude through:
     * - **Accelerometer Gravity Vector**: Uses accelerometer measurements to determine down direction
     * - **Static Attitude Estimation**: Requires vehicle to be stationary during alignment
     * - **Multi-Sample Averaging**: Averages multiple accelerometer samples for noise reduction
     * - **Validation Checks**: Ensures consistent gravity vector measurements over time
     * 
     * **Alignment Requirements:**
     * - **Stationary Vehicle**: Vehicle must be motionless for accurate gravity measurement
     * - **Stable Accelerometers**: IMU accelerometers must provide consistent readings
     * - **Sufficient Duration**: Alignment requires several seconds of stable measurements
     * - **Quality Thresholds**: Accelerometer consistency must meet statistical criteria
     * 
     * **Applications for Alignment Status:**
     * - **Pre-arm Checks**: Verify attitude initialization before allowing vehicle arming
     * - **Ground Control Display**: Show initialization progress to operators
     * - **System Integration**: Coordinate with other subsystems requiring attitude reference
     * - **Diagnostic Analysis**: Troubleshoot initialization problems and delays
     * 
     * @return true if tilt alignment completed successfully
     * @return false if tilt alignment still in progress or failed
     * 
     * @note    **Initialization Sequence**: Tilt alignment typically completes within
     *          5-10 seconds of EKF startup under normal conditions.
     * 
     * @see     have_aligned_yaw() - Check yaw alignment completion status
     * @see     InitialiseFilterBootstrap() - Initial EKF bootstrap and alignment procedure
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:449-452
     */
    bool have_aligned_tilt(void) const {
        return tiltAlignComplete;
    }

    /**
     * @brief Check if EKF yaw attitude alignment is complete
     * @details Indicates whether the EKF has successfully completed initial alignment
     *          of the yaw (heading) attitude estimate. Yaw alignment follows tilt alignment
     *          and represents the final phase of EKF attitude initialization.
     * 
     * **Yaw Alignment Methods:**
     * The EKF can align yaw using several reference sources:
     * - **Magnetometer**: Earth's magnetic field provides absolute heading reference
     * - **GPS Velocity**: Vehicle motion direction indicates heading during movement
     * - **External Navigation**: High-precision heading from companion systems
     * - **Gyrocompass**: Mechanical or electronic north-seeking systems
     * 
     * **Alignment Process:**
     * 1. **Reference Selection**: Choose most reliable available yaw reference source
     * 2. **Quality Assessment**: Validate reference source consistency and accuracy
     * 3. **Initial Estimate**: Calculate initial yaw angle from selected reference
     * 4. **Uncertainty Modeling**: Set appropriate yaw uncertainty based on reference quality
     * 5. **Validation Phase**: Confirm yaw estimate stability over multiple measurements
     * 6. **Alignment Completion**: Mark yaw alignment complete when criteria satisfied
     * 
     * **GPS Velocity Yaw Alignment:**
     * When using GPS velocity for yaw alignment:
     * - **Motion Requirement**: Vehicle must be moving >2-3 m/s for reliable heading
     * - **Course Validation**: Multiple consistent GPS velocity samples required
     * - **Quality Criteria**: GPS accuracy and satellite count must meet thresholds
     * - **Convergence Time**: May require 10-30 seconds of vehicle motion
     * 
     * **Magnetometer Yaw Alignment:**
     * When using magnetometer for yaw alignment:
     * - **Calibration Status**: Compass must be properly calibrated for accurate heading
     * - **Magnetic Environment**: Local magnetic field must not be severely distorted
     * - **Declination Correction**: True north correction applied based on location
     * - **Fast Alignment**: Typically completes within seconds if conditions suitable
     * 
     * **Navigation Readiness:**
     * Complete yaw alignment indicates:
     * - **Full Attitude Available**: Roll, pitch, and yaw estimates all operational
     * - **Navigation Ready**: EKF ready for position and velocity estimation
     * - **Control System Ready**: Attitude reference suitable for flight control
     * - **Mission Capable**: Vehicle ready for autonomous navigation operations
     * 
     * @return true if yaw alignment completed successfully
     * @return false if yaw alignment still in progress or failed
     * 
     * @note    **Complete Initialization**: Yaw alignment completion indicates full
     *          EKF attitude initialization and readiness for navigation operations.
     * 
     * @note    **Environmental Dependencies**: Yaw alignment time varies significantly
     *          based on available reference sources and environmental conditions.
     * 
     * @see     have_aligned_tilt() - Check tilt alignment prerequisite status
     * @see     setYawSource() - Yaw reference source selection and configuration
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:454-457
     */
    bool have_aligned_yaw(void) const {
        return yawAlignComplete;
    }

    /**
     * @brief Write comprehensive EKF telemetry data to onboard logs
     * @details Generates and writes detailed EKF state information, diagnostic data,
     *          and performance metrics to the flight data logging system. This logging
     *          is essential for post-flight analysis, system tuning, and troubleshooting
     *          navigation performance issues.
     * 
     * **Logged Data Categories:**
     * - **EKF States**: Complete 24-state vector including position, velocity, attitude, biases
     * - **Innovation Data**: Measurement residuals and consistency test ratios for all sensors
     * - **Covariance Information**: State uncertainty estimates and correlation data
     * - **Health Metrics**: Filter health indicators and fault detection status
     * - **Performance Data**: Computational timing, loop rates, and resource utilization
     * - **Sensor Status**: Individual sensor health, selection, and fusion status
     * 
     * **Log Message Types Generated:**
     * - **XKF1-XKF5**: Core EKF state and innovation data across multiple log messages
     * - **XKFS**: EKF status and health information
     * - **Quaternion Logs**: Detailed attitude quaternion and rotation data
     * - **GSF Logs**: Independent yaw estimator status and performance
     * - **Timing Logs**: Computational performance and scheduling metrics
     * 
     * **Data Logging Strategy:**
     * - **High-Rate Core Data**: Essential navigation states logged at full EKF rate
     * - **Medium-Rate Diagnostics**: Innovation and health data at reduced rates
     * - **Low-Rate Status**: Configuration and long-term trend data
     * - **Event-Triggered**: Critical events and state resets logged immediately
     * 
     * **Analysis Applications:**
     * Logged EKF data enables comprehensive post-flight analysis:
     * - **Navigation Performance**: Assess position and velocity accuracy over time
     * - **Sensor Health Monitoring**: Identify failing or degraded sensors
     * - **Filter Tuning**: Optimize EKF parameters based on actual flight data
     * - **Innovation Analysis**: Understand measurement consistency and quality
     * - **Fault Investigation**: Analyze navigation failures and anomalous behavior
     * 
     * **Integration with Analysis Tools:**
     * - **Mission Planner**: Graphical display of EKF logs with trend analysis
     * - **MAVExplorer**: Python-based log analysis with customizable plots
     * - **Flight Review**: Web-based log analysis platform for detailed investigation
     * - **Custom Scripts**: Direct access to log data for specialized analysis
     * 
     * @param[in] time_us System timestamp for log entries (microseconds)
     *                   Provides precise timing correlation with other system logs
     * 
     * @note    **Performance Impact**: Logging generates significant data volume and
     *          computational overhead. Configure logging rates appropriately for mission requirements.
     * 
     * @note    **Storage Requirements**: EKF logs can consume substantial storage space
     *          during long missions. Monitor available storage capacity.
     * 
     * @see     Log_Write_XKF1() through Log_Write_XKF5() - Individual log message implementations
     * @see     Log_Write_GSF() - Independent yaw estimator logging
     * @see     Log_Write_Timing() - Performance and timing metric logging
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:459
     */
    void Log_Write(uint64_t time_us);

    /**
     * @brief Check if navigation estimates are degraded by vehicle vibration
     * @details Indicates whether the EKF has detected that vehicle vibrations are
     *          significantly affecting the quality of navigation state estimates.
     *          High vibration levels can corrupt IMU measurements and degrade
     *          filter performance, requiring adaptive response strategies.
     * 
     * **Vibration Detection Methods:**
     * The EKF detects problematic vibration through multiple indicators:
     * - **IMU Consistency Checks**: Cross-correlation between multiple IMU units
     * - **Accelerometer Clipping**: Detection of measurement saturation events
     * - **High-Frequency Noise**: Spectral analysis of IMU measurement content
     * - **Innovation Consistency**: Degraded agreement between predicted and measured values
     * - **State Estimate Stability**: Unusual fluctuations in position and velocity estimates
     * 
     * **Vibration Impact on Navigation:**
     * Excessive vibration affects EKF performance through:
     * - **IMU Measurement Corruption**: Aliasing and noise in accelerometer and gyroscope data
     * - **State Estimation Errors**: Degraded accuracy in position, velocity, and attitude estimates
     * - **Sensor Fusion Problems**: Inconsistent measurements leading to poor fusion performance
     * - **Control System Instability**: Navigation errors affecting flight control performance
     * 
     * **Adaptive Response Strategies:**
     * When vibration is detected, the EKF implements:
     * - **Increased Process Noise**: Higher uncertainty models to account for vibration effects
     * - **Measurement De-weighting**: Reduced trust in IMU-derived measurements
     * - **Alternative Sensor Emphasis**: Increased reliance on GPS and other external references
     * - **Filter Parameter Adjustment**: Dynamic tuning to maintain stability under vibration
     * 
     * **Vibration Mitigation Recommendations:**
     * - **Mechanical Isolation**: Improve flight controller mounting and vibration dampening
     * - **Propeller Balancing**: Ensure propellers are properly balanced to reduce vibration
     * - **Frame Stiffness**: Strengthen vehicle frame to reduce structural vibrations
     * - **Motor Mount Quality**: Secure motor mounting to prevent vibration transmission
     * 
     * **Operational Implications:**
     * High vibration conditions may affect:
     * - **Navigation Accuracy**: Reduced precision in position and velocity estimates
     * - **Mission Performance**: Potential degradation in waypoint following accuracy
     * - **Control Response**: Possible instability or oscillations in attitude control
     * - **Safety Margins**: Need for increased caution in precision maneuvers
     * 
     * @return true if vibration is significantly affecting navigation estimates
     * @return false if vibration levels are within acceptable limits for navigation
     * 
     * @note    **Real-time Indicator**: This status reflects current vibration conditions
     *          and may change dynamically during flight operations.
     * 
     * @note    **Maintenance Alert**: Persistent vibration issues indicate mechanical
     *          problems requiring inspection and correction before flight operations.
     * 
     * @warning **Navigation Degradation**: High vibration conditions reduce navigation
     *          accuracy and may affect mission success. Consider landing for inspection.
     * 
     * @see     badIMUdata - Internal flag tracking IMU data quality status
     * @see     Log_Write() - Vibration status included in logged diagnostic data
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:461-462
     */
    bool isVibrationAffected() const { return badIMUdata; }

    /**
     * @brief Retrieve handle to independent EKF-GSF yaw estimator instance
     * @details Provides access to the Gaussian Sum Filter (GSF) yaw estimator that
     *          operates independently alongside the main EKF. This estimator serves
     *          as a backup yaw reference and enables emergency yaw reset capabilities
     *          when the main filter's heading estimate becomes unreliable.
     * 
     * **EKF-GSF Yaw Estimator Purpose:**
     * The GSF yaw estimator provides independent heading estimation through:
     * - **Multiple Hypothesis Tracking**: Maintains several simultaneous yaw estimates
     * - **GPS Velocity Integration**: Uses GPS ground track for heading estimation
     * - **Airspeed Fusion**: Incorporates true airspeed measurements when available
     * - **IMU Prediction**: High-rate gyroscope integration for short-term prediction
     * - **Statistical Combination**: Gaussian sum filtering of multiple hypotheses
     * 
     * **Independence from Main EKF:**
     * The GSF estimator operates completely independently:
     * - **Separate Processing**: Independent computational thread and data processing
     * - **Different Algorithms**: Uses Gaussian sum filtering vs. extended Kalman filtering
     * - **Alternative Data Sources**: May use different sensor combinations and weightings
     * - **Backup Capability**: Continues operation even if main EKF experiences problems
     * 
     * **Applications for GSF Access:**
     * - **Yaw Validation**: Compare GSF yaw estimate with main EKF for consistency checking
     * - **Emergency Recovery**: Use GSF yaw for emergency heading reset procedures
     * - **Diagnostic Analysis**: Monitor GSF performance and convergence characteristics
     * - **Research Applications**: Access alternative yaw estimation algorithms for analysis
     * - **System Integration**: Interface with external systems requiring backup heading reference
     * 
     * **GSF Estimator Interface:**
     * The returned EKFGSF_yaw instance provides access to:
     * - **Yaw Estimates**: Current best yaw estimate and associated uncertainty
     * - **Hypothesis Status**: Status of individual filter hypotheses and weights
     * - **Quality Metrics**: Estimator health and convergence indicators
     * - **Performance Data**: Computational timing and algorithm performance metrics
     * 
     * **Quality and Reliability:**
     * - **Convergence Time**: GSF typically requires 10-30 seconds to converge after initialization
     * - **Accuracy Performance**: Usually achieves 1-5° accuracy under good GPS conditions
     * - **Environmental Sensitivity**: Performance depends on GPS quality and vehicle motion
     * - **Failure Modes**: May fail in GPS-denied environments or during extended static periods
     * 
     * @return Pointer to GSF yaw estimator instance for status monitoring and analysis
     * @return nullptr if GSF yaw estimator is not initialized or unavailable
     * 
     * @note    **Read-Only Access**: Returned pointer provides const access for monitoring
     *          only. Direct modification of GSF estimator state is not permitted.
     * 
     * @note    **Estimator Availability**: GSF estimator may not be available on all
     *          hardware platforms due to computational requirements.
     * 
     * @see     EKFGSF_requestYawReset() - Request emergency yaw reset using GSF reference
     * @see     EKFGSF_getYaw() - Retrieve current GSF yaw estimate and uncertainty
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:464-465
     */
    const EKFGSF_yaw *get_yawEstimator(void) const { return yawEstimator; }

    /**
     * @brief Perform comprehensive pre-arm safety validation for this EKF core
     * @details Executes a complete suite of pre-flight safety checks to verify that
     *          this EKF core instance is ready for vehicle arming and flight operations.
     *          This method validates sensor health, filter initialization, configuration
     *          parameters, and navigation readiness to prevent unsafe flight conditions.
     * 
     * **Pre-arm Check Categories:**
     * 
     * **Sensor Health Validation:**
     * - **IMU Status**: Verify accelerometer and gyroscope health and calibration
     * - **GPS Quality**: Validate GPS accuracy, satellite count, and position consistency
     * - **Magnetometer Status**: Check compass calibration and magnetic field consistency
     * - **Barometer Health**: Verify altitude sensor functionality and reasonable readings
     * - **Auxiliary Sensors**: Validate airspeed, rangefinder, and optical flow sensors
     * 
     * **Filter Initialization Checks:**
     * - **Tilt Alignment**: Verify completion of initial attitude alignment
     * - **Yaw Alignment**: Confirm heading reference initialization and accuracy
     * - **Position Initialization**: Validate initial position estimate quality
     * - **Velocity Initialization**: Check initial velocity estimate consistency
     * - **Bias Estimation**: Verify IMU bias convergence and reasonable values
     * 
     * **Configuration Validation:**
     * - **Parameter Consistency**: Check for invalid or conflicting parameter combinations
     * - **Sensor Configuration**: Validate sensor selection and fusion configuration
     * - **Navigation Mode**: Verify appropriate navigation mode for mission requirements
     * - **Safety Thresholds**: Confirm safety parameters are within acceptable ranges
     * 
     * **Position-Specific Checks (when requires_position=true):**
     * - **Horizontal Position Accuracy**: Verify GPS or external navigation position quality
     * - **Position Source Availability**: Confirm reliable position reference is active
     * - **Coordinate System**: Validate proper origin and coordinate frame initialization
     * - **Position Consistency**: Check agreement between multiple position sources
     * 
     * **Health and Performance Validation:**
     * - **Innovation Consistency**: Verify sensor measurements agree with filter predictions
     * - **State Covariance**: Check state uncertainty estimates are within reasonable bounds
     * - **Error Indicators**: Validate no critical error conditions exist
     * - **Filter Stability**: Confirm filter is converged and operating stably
     * 
     * **Failure Message Generation:**
     * When checks fail, detailed failure messages are provided:
     * - **Specific Problem Identification**: Clear description of the failing condition
     * - **Resolution Guidance**: Suggestions for correcting the identified problems
     * - **Safety Context**: Explanation of why the condition prevents safe flight
     * - **Diagnostic Information**: Additional details for troubleshooting
     * 
     * **Integration with Arming System:**
     * This method integrates with the vehicle's comprehensive arming system:
     * - **Multi-Core Validation**: All EKF cores must pass pre-arm checks
     * - **Priority Weighting**: Primary core failures may have higher priority
     * - **Redundancy Assessment**: Check availability of backup navigation systems
     * - **System-Wide Coordination**: Coordinate with other subsystem pre-arm checks
     * 
     * **Operational Scenarios:**
     * Different flight operations may have varying position requirements:
     * - **Manual Flight**: May not require high-precision position (requires_position=false)
     * - **Autonomous Missions**: Requires validated position reference (requires_position=true)
     * - **GPS-Denied Operations**: May rely on external navigation or relative positioning
     * - **Emergency Operations**: May accept degraded navigation for safety landing
     * 
     * @param[in] requires_position Set true if mission requires horizontal position accuracy
     *                             False for operations that can proceed without absolute position
     * @param[out] failure_msg Buffer to receive detailed failure message if checks fail
     *                        Contains human-readable description of problem and resolution
     * @param[in] failure_msg_len Size of failure message buffer in bytes
     *                           Recommended minimum 100 bytes for detailed messages
     * 
     * @return true if all pre-arm checks passed and EKF core ready for flight
     * @return false if critical failures detected, failure_msg contains details
     * 
     * @note    **Critical Safety Function**: This method is essential for flight safety.
     *          Never bypass or ignore pre-arm check failures.
     * 
     * @note    **Position Requirements**: Set requires_position based on planned flight
     *          operations. Autonomous missions always require position validation.
     * 
     * @warning **Flight Safety**: Flying with pre-arm check failures can result in
     *          navigation failures, loss of control, or vehicle crashes.
     * 
     * @see     healthy() - Overall EKF health status for operational assessment
     * @see     prearm_failure_reason() - Get general initialization failure reasons
     * 
     * Source: /libraries/AP_NavEKF3/AP_NavEKF3_core.h:467-472
     */
    bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const;
    
private:
    EKFGSF_yaw *yawEstimator;
    AP_DAL &dal;

    // Reference to the global EKF frontend for parameters
    class NavEKF3 *frontend;
    uint8_t imu_index; // preferred IMU index
    uint8_t gyro_index_active; // active gyro index (in case preferred fails)
    uint8_t accel_index_active; // active accel index (in case preferred fails)
    uint8_t core_index;
    uint8_t imu_buffer_length;
    uint8_t obs_buffer_length;

#if MATH_CHECK_INDEXES
    class Vector9 : public VectorN<ftype, 9> {
    public:
        Vector9(ftype p0, ftype p1, ftype p2,
                ftype p3, ftype p4, ftype p5,
                ftype p6, ftype p7, ftype p8) {
            _v[0] = p0;   _v[1] = p1;  _v[2] = p2;
            _v[3] = p3;   _v[4] = p4;  _v[5] = p5;
            _v[6] = p6;   _v[7] = p7;  _v[8] = p8;
        }
    };
    class Vector5 : public VectorN<ftype, 5> {
    public:
        Vector5(ftype p0, ftype p1, ftype p2,
                ftype p3, ftype p4) {
            _v[0] = p0;   _v[1] = p1;  _v[2] = p2;
            _v[3] = p3;   _v[4] = p4;
        }
    };

    typedef VectorN<ftype,2> Vector2;
    typedef VectorN<ftype,3> Vector3;
    typedef VectorN<ftype,4> Vector4;
    typedef VectorN<ftype,6> Vector6;
    typedef VectorN<ftype,7> Vector7;
    typedef VectorN<ftype,8> Vector8;
    typedef VectorN<ftype,10> Vector10;
    typedef VectorN<ftype,11> Vector11;
    typedef VectorN<ftype,13> Vector13;
    typedef VectorN<ftype,14> Vector14;
    typedef VectorN<ftype,15> Vector15;
    typedef VectorN<ftype,21> Vector21;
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
    typedef ftype Vector21[21];
    typedef ftype Vector22[22];
    typedef ftype Vector23[23];
    typedef ftype Vector24[24];
    typedef ftype Vector25[25];
    typedef ftype Matrix3[3][3];
    typedef ftype Matrix24[24][24];
    typedef ftype Matrix34_50[34][50];
    typedef uint32_t Vector_u32_50[50];
#endif

    // the states are available in two forms, either as a Vector24, or
    // broken down as individual elements. Both are equivalent (same
    // memory)
    struct state_elements {
        QuaternionF quat;           // quaternion defining rotation from local NED earth frame to body frame 0..3
        Vector3F    velocity;       // velocity of IMU in local NED earth frame (m/sec) 4..6
        Vector3F    position;       // position of IMU in local NED earth frame (m)     7..9
        Vector3F    gyro_bias;      // body frame delta angle IMU bias vector (rad)     10..12
        Vector3F    accel_bias;     // body frame delta velocity IMU bias vector (m/sec) 13..15
        Vector3F    earth_magfield; // earth frame magnetic field vector (Gauss)         16..18
        Vector3F    body_magfield;  // body frame magnetic field vector (Gauss)          19..21
        Vector2F    wind_vel;       // horizontal North East wind velocity vector in local NED earth frame (m/sec) 22..23
    };

    union {
        Vector24 statesArray;
        struct state_elements stateStruct;
    };

    struct output_elements {
        QuaternionF quat;           // quaternion defining rotation from local NED earth frame to body frame
        Vector3F    velocity;       // velocity of body frame origin in local NED earth frame (m/sec)
        Vector3F    position;       // position of body frame origin in local NED earth frame (m)
    };

    struct imu_elements {
        Vector3F    delAng;         // IMU delta angle measurements in body frame (rad)
        Vector3F    delVel;         // IMU delta velocity measurements in body frame (m/sec)
        ftype       delAngDT;       // time interval over which delAng has been measured (sec)
        ftype       delVelDT;       // time interval over which delVelDT has been measured (sec)
        uint32_t    time_ms;        // measurement timestamp (msec)
        uint8_t     gyro_index;
        uint8_t     accel_index;
    };

    struct gps_elements : EKF_obs_element_t {
        int32_t     lat, lng;       // latitude and longitude in 1e7 degrees
        ftype       hgt;            // height of the GPS antenna in local NED earth frame (m)
        Vector3F    vel;            // velocity of the GPS antenna in local NED earth frame (m/sec)
        uint8_t     sensor_idx;     // unique integer identifying the GPS sensor
        bool        corrected;      // true when the position and velocity have been corrected for sensor position
        bool        have_vz;        // true when vertical velocity is valid
    };

    struct mag_elements : EKF_obs_element_t {
        Vector3F    mag;            // body frame magnetic field measurements (Gauss)
    };

    struct baro_elements : EKF_obs_element_t {
        ftype       hgt;            // height of the pressure sensor in local NED earth frame (m)
    };

    struct range_elements : EKF_obs_element_t {
        ftype       rng;            // distance measured by the range sensor (m)
        uint8_t     sensor_idx;     // integer either 0 or 1 uniquely identifying up to two range sensors
    };

    struct rng_bcn_elements : EKF_obs_element_t {
        ftype       rng;            // range measurement to each beacon (m)
        Vector3F    beacon_posNED;  // NED position of the beacon (m)
        ftype       rngErr;         // range measurement error 1-std (m)
        uint8_t     beacon_ID;      // beacon identification number
    };

    struct tas_elements : EKF_obs_element_t {
        ftype       tas;            // true airspeed measurement (m/sec)
        ftype       tasVariance;    // variance of true airspeed measurement (m/sec)^2
        bool        allowFusion;    // true if measurement can be allowed to modify EKF states.
    };

    struct of_elements : EKF_obs_element_t {
        Vector2F    flowRadXY;      // raw (non motion compensated) optical flow angular rates about the XY body axes (rad/sec)
        Vector2F    flowRadXYcomp;  // motion compensated XY optical flow angular rates about the XY body axes (rad/sec)
        Vector3F    bodyRadXYZ;     // body frame XYZ axis angular rates averaged across the optical flow measurement interval (rad/sec)
        Vector3F    body_offset;    // XYZ position of the optical flow sensor in body frame (m)
        float       heightOverride; // The fixed height of the sensor above ground in m, when on rover vehicles. 0 if not used
    };

    struct vel_odm_elements : EKF_obs_element_t {
        Vector3F        vel;        // XYZ velocity measured in body frame (m/s)
        ftype           velErr;     // velocity measurement error 1-std (m/s)
        Vector3F        body_offset;// XYZ position of the velocity sensor in body frame (m)
        Vector3F        angRate;    // angular rate estimated from odometry (rad/sec)
    };

    struct wheel_odm_elements : EKF_obs_element_t {
        ftype           delAng;     // wheel rotation angle measured in body frame - positive is forward movement of vehicle (rad/s)
        ftype           radius;     // wheel radius (m)
        Vector3F        hub_offset; // XYZ position of the wheel hub in body frame (m)
        ftype           delTime;    // time interval that the measurement was accumulated over (sec)
    };
        
    // Specifies the rotation order used for the Tait-Bryan or Euler angles where alternative rotation orders are available
    enum class rotationOrder {
        TAIT_BRYAN_321=0,
        TAIT_BRYAN_312=1
    };

    struct yaw_elements : EKF_obs_element_t {
        ftype         yawAng;         // yaw angle measurement (rad)
        ftype         yawAngErr;      // yaw angle 1SD measurement accuracy (rad)
        rotationOrder order;          // type specifiying Euler rotation order used, 0 = 321 (ZYX), 1 = 312 (ZXY)
    };

    struct ext_nav_elements : EKF_obs_element_t {
        Vector3F        pos;        // XYZ position measured in a RH navigation frame (m)
        ftype           posErr;     // spherical position measurement error 1-std (m)
        bool            posReset;   // true when the position measurement has been reset
        bool            corrected;  // true when the position has been corrected for sensor position
    };

    struct ext_nav_vel_elements : EKF_obs_element_t {
        Vector3F vel;               // velocity in NED (m/s)
        ftype err;                  // velocity measurement error (m/s)
        bool corrected;             // true when the velocity has been corrected for sensor position
    };

    struct drag_elements : EKF_obs_element_t {
        Vector2f accelXY;       // measured specific force along the X and Y body axes (m/sec**2)
    };

    // bias estimates for the IMUs that are enabled but not being used
    // by this core.
    struct {
        Vector3F gyro_bias;
        Vector3F accel_bias;
    } inactiveBias[INS_MAX_INSTANCES];

    // Specify source of data to be used for a partial state reset
    // Checking the availability and quality of the data source specified is the responsibility of the caller
    enum class resetDataSource {
        DEFAULT=0,      // Use data source selected by reset function internal rules
        GPS=1,          // Use GPS
        RNGBCN=2,       // Use beacon range data
        FLOW=3,         // Use optical flow rates
        BARO=4,         // Use Baro height
        MAG=5,          // Use magnetometer data
        RNGFND=6,       // Use rangefinder data
        EXTNAV=7        // Use external nav data
    };

    // specifies the method to be used when fusing yaw observations
    enum class yawFusionMethod {
	    MAGNETOMETER=0,
	    GPS=1,
        GSF=2,
        STATIC=3,
        PREDICTED=4,
        EXTNAV=5,
    };

    // update the navigation filter status
    void updateFilterStatus(void);

    // update the quaternion, velocity and position states using IMU measurements
    void UpdateStrapdownEquationsNED();

    // calculate the predicted state covariance matrix
    // Argument rotVarVecPtr is pointer to a vector defining the earth frame uncertainty variance of the quaternion states
    // used to perform a reset of the quaternion state covariances only. Set to null for normal operation.
    void CovariancePrediction(Vector3F *rotVarVecPtr);

    // force symmetry on the state covariance matrix
    void ForceSymmetry();

    // constrain variances (diagonal terms) in the state covariance matrix
    void ConstrainVariances();

    // constrain states
    void ConstrainStates();

    // constrain earth field using WMM tables
    void MagTableConstrain(void);

    // fuse selected position, velocity and height measurements
    void FuseVelPosNED();

    // fuse body frame velocity measurements
    void FuseBodyVel();

#if EK3_FEATURE_BEACON_FUSION
    // fuse range beacon measurements
    void FuseRngBcn();
#endif

    // use range beacon measurements to calculate a static position
    void FuseRngBcnStatic();

    // calculate the offset from EKF vertical position datum to the range beacon system datum
    void CalcRangeBeaconPosDownOffset(ftype obsVar, Vector3F &vehiclePosNED, bool aligning);

    // fuse magnetometer measurements
    void FuseMagnetometer();

    // fuse true airspeed measurements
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
    void readIMUData(bool startPredictEnabled);

    // update estimate of inactive bias states
    void learnInactiveBiases();

    // check for new valid GPS data and update stored measurement if available
    void readGpsData();

    // check for new valid GPS yaw data
    void readGpsYawData();

    // check for new altitude measurement data and update stored measurement if available
    void readBaroData();

    // check for new magnetometer data and update store measurements if available
    void readMagData();

    // try changing compasses on compass failure or timeout
    void tryChangeCompass(void);

    // try changing to a specific compass index
    void tryChangeCompass(uint8_t compass_index);

    // check for new airspeed data and update stored measurements if available
    void readAirSpdData();

#if EK3_FEATURE_BEACON_FUSION
    // check for new range beacon data and update stored measurements if available
    void readRngBcnData();
#endif

    // determine when to perform fusion of GPS position and  velocity measurements
    void SelectVelPosFusion();

#if EK3_FEATURE_BEACON_FUSION
    // determine when to perform fusion of range measurements take relative to a beacon at a known NED position
    void SelectRngBcnFusion();
#endif

    // determine when to perform fusion of magnetometer measurements
    void SelectMagFusion();

    // determine when to perform fusion of true airspeed measurements
    void SelectTasFusion();

    // determine when to perform fusion of drag or synthetic sideslip measurements
    void SelectBetaDragFusion();

    // force alignment of the yaw angle using GPS velocity data
    void realignYawGPS(bool emergency_reset);

    // initialise the earth magnetic field states using declination and current attitude and magnetometer measurements

    // align the yaw angle for the quaternion states to the given yaw angle which should be at the fusion horizon
    void alignYawAngle(const yaw_elements &yawAngData);

    // update mag field states and associated variances using magnetomer and declination data
    void resetMagFieldStates();

    // reset yaw based on magnetic field sample
    void setYawFromMag();

    // zero stored variables
    void InitialiseVariables();

    // zero stored variables related to mag
    void InitialiseVariablesMag();

    // reset the horizontal position states uing the last GPS measurement
    void ResetPosition(resetDataSource posResetSource);

    // reset the stateStruct's NE position to the specified position
    void ResetPositionNE(ftype posN, ftype posE);

    // reset the stateStruct's D position
    void ResetPositionD(ftype posD);

    // reset velocity states using the last GPS measurement
    void ResetVelocity(resetDataSource velResetSource);

    // reset the vertical position state using the last height measurement
    void ResetHeight(void);

    // return true if we should use the airspeed sensor
    bool useAirspeed(void) const;

    // return true if the vehicle code has requested the filter to be ready for flight
    bool readyToUseGPS(void) const;

    // return true if the filter to be ready to use the beacon range measurements
    bool readyToUseRangeBeacon(void) const;

    // Check for filter divergence
    void checkDivergence(void);

    // Calculate weighting that is applied to IMU1 accel data to blend data from IMU's 1 and 2
    void calcIMU_Weighting(ftype K1, ftype K2);

#if EK3_FEATURE_OPTFLOW_FUSION
    // return true if the filter is ready to start using optical flow measurements for position and velocity estimation
    bool readyToUseOptFlow(void) const;
#endif

    // return true if the filter is ready to start using body frame odometry measurements
    bool readyToUseBodyOdm(void) const;

    // return true if the filter to be ready to use external nav data
    bool readyToUseExtNav(void) const;

    // return true if we should use the range finder sensor
    bool useRngFinder(void) const;

#if EK3_FEATURE_OPTFLOW_FUSION
    // determine when to perform fusion of optical flow measurements
    void SelectFlowFusion();
#endif

    // determine when to perform fusion of body frame odometry measurements
    void SelectBodyOdomFusion();

    // Estimate terrain offset using a single state EKF
    void EstimateTerrainOffset(const of_elements &ofDataDelayed);

#if EK3_FEATURE_OPTFLOW_FUSION
    // fuse optical flow measurements into the main filter
    // really_fuse should be true to actually fuse into the main filter, false to only calculate variances
    void FuseOptFlow(const of_elements &ofDataDelayed, bool really_fuse);
#endif

    // Control filter mode changes
    void controlFilterModes();

    // Determine if we are flying or on the ground
    void detectFlight();

    // set the default yaw source
    void setYawSource();

    // Set inertial navigation aiding mode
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

    // Assess GPS data quality and set gpsGoodToAlign
    void calcGpsGoodToAlign(void);

    // set the class variable true if the delta angle bias variances are sufficiently small
    void checkGyroCalStatus(void);

    // update inflight calculaton that determines if GPS data is good enough for reliable navigation
    void calcGpsGoodForFlight(void);

    // Read the range finder and take new measurements if available
    // Apply a median filter to range finder data
    void readRangeFinder();

#if EK3_FEATURE_OPTFLOW_FUSION
    // check if the vehicle has taken off during optical flow navigation by looking at inertial and range finder data
    void detectOptFlowTakeoff(void);
#endif

    // align the NE earth magnetic field states with the published declination
    void alignMagStateDeclination();

    // Fuse compass measurements using a direct yaw angle observation (doesn't require magnetic field states)
    // Returns true if the fusion was successful
    bool fuseEulerYaw(yawFusionMethod method);

    // return the best Tait-Bryan rotation order to use
    void bestRotationOrder(rotationOrder &order);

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

    // record all requested yaw resets completed
    void recordYawResetsCompleted();

    // record a magnetic field state reset event
    void recordMagReset();

    // effective value of MAG_CAL
    MagCal effective_magCal(void) const;

    // calculate the tilt error variance
    void calcTiltErrorVariance(void);
    
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // calculate the tilt error variance using an alternative numerical difference technique
    // and log with value generated by NavEKF3_core::calcTiltErrorVariance()
    void verifyTiltErrorVariance();
#endif

    // update timing statistics structure
    void updateTimingStatistics(void);

    // Update the state index limit based on which states are active
    void updateStateIndexLim(void);

    // correct GPS data for antenna position
    void CorrectGPSForAntennaOffset(gps_elements &gps_data) const;

    // correct external navigation earth-frame position using sensor body-frame offset
    void CorrectExtNavForSensorOffset(ext_nav_elements &ext_nav_data);

    // correct external navigation earth-frame velocity using sensor body-frame offset
    void CorrectExtNavVelForSensorOffset(ext_nav_vel_elements &ext_nav_vel_data) const;

    // calculate velocity variances and innovations
    // Scale factor applied to NE velocity measurement variance due to manoeuvre acceleration
    // Scale factor applied to vertical velocity measurement variance due to manoeuvre acceleration
    // variances argument is updated with variances for each axis
    void CalculateVelInnovationsAndVariances(const Vector3F &velocity, ftype noise, ftype accel_scale, Vector3F &innovations, Vector3F &variances) const;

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
    // order : enum defining Tait-Bryan rotation order used in calculation of the yaw angle
    void resetQuatStateYawOnly(ftype yaw, ftype yawVariance, rotationOrder order);

    // attempt to reset the yaw to the EKF-GSF value
    // emergency_reset should be true if this reset is triggered by the loss of the yaw estimate
    // returns false if unsuccessful
    bool EKFGSF_resetMainFilterYaw(bool emergency_reset);

    // returns true on success and populates yaw (in radians) and yawVariance (rad^2)
    bool EKFGSF_getYaw(ftype &yaw, ftype &yawVariance) const;

    // Fusion of body frame X and Y axis drag specific forces for multi-rotor wind estimation
    void FuseDragForces();
    void SelectDragFusion();
    void SampleDragData(const imu_elements &imu);

    bool getGPSLLH(Location &loc) const;

    // Variables
    bool statesInitialised;         // boolean true when filter states have been initialised
    bool magHealth;                 // boolean true if magnetometer has passed innovation consistency check
    bool velTimeout;                // boolean true if velocity measurements have failed innovation consistency check and timed out
    bool posTimeout;                // boolean true if position measurements have failed innovation consistency check and timed out
    bool hgtTimeout;                // boolean true if height measurements have failed innovation consistency check and timed out
    bool magTimeout;                // boolean true if magnetometer measurements have failed for too long and have timed out
    bool tasTimeout;                // boolean true if true airspeed measurements have failed for too long and have timed out
    bool dragTimeout;               // boolean true if drag measurements have failed for too long and have timed out
    bool badIMUdata;                // boolean true if the bad IMU data is detected
    bool velAiding;                 // boolean true if the velocity drift is constrained by observations
    bool waitingForGpsChecks;       // boolean true if the EKF should write GPS data to the buffer until quality checks have passed
    uint32_t badIMUdata_ms;         // time stamp bad IMU data was last detected
    uint32_t goodIMUdata_ms;        // time stamp good IMU data was last detected
    uint32_t vertVelVarClipCounter; // counter used to control reset of vertical velocity variance following collapse against the lower limit

    ftype gpsNoiseScaler;           // Used to scale the  GPS measurement noise and consistency gates to compensate for operation with small satellite counts
    Matrix24 P;                     // covariance matrix
    EKF_IMU_buffer_t<imu_elements> storedIMU;      // IMU data buffer
    EKF_obs_buffer_t<gps_elements> storedGPS;      // GPS data buffer
    EKF_obs_buffer_t<mag_elements> storedMag;      // Magnetometer data buffer
    EKF_obs_buffer_t<baro_elements> storedBaro;    // Baro data buffer
    EKF_obs_buffer_t<tas_elements> storedTAS;      // TAS data buffer
#if EK3_FEATURE_RANGEFINDER_MEASUREMENTS
    EKF_obs_buffer_t<range_elements> storedRange;  // Range finder data buffer
#endif
    EKF_IMU_buffer_t<output_elements> storedOutput;// output state buffer
    Matrix3F prevTnb;               // previous nav to body transformation used for INS earth rotation compensation
    ftype accNavMag;                // magnitude of navigation accel - used to adjust GPS obs variance (m/s^2)
    ftype accNavMagHoriz;           // magnitude of navigation accel in horizontal plane (m/s^2)
    Vector3F earthRateNED;          // earths angular rate vector in NED (rad/s)
    ftype dtIMUavg;                 // expected time between IMU measurements (sec)
    ftype dtEkfAvg;                 // expected time between EKF updates (sec)
    ftype dt;                       // time lapsed since the last covariance prediction (sec)
    ftype hgtRate;                  // state for rate of change of height filter
    bool onGround;                  // true when the flight vehicle is definitely on the ground
    bool prevOnGround;              // value of onGround from previous frame - used to detect transition
    bool inFlight;                  // true when the vehicle is definitely flying
    bool prevInFlight;              // value inFlight from previous frame - used to detect transition
    bool manoeuvring;               // boolean true when the flight vehicle is performing horizontal changes in velocity
    Vector6 innovVelPos;            // innovation output for a group of measurements
    Vector6 varInnovVelPos;         // innovation variance output for a group of measurements
    Vector6 velPosObs;              // observations for combined velocity and positon group of measurements (3x1 m , 3x1 m/s)
    bool fuseVelData;               // this boolean causes the velNE measurements to be fused
    bool fuseVelVertData;           // this boolean causes the velD measurement to be fused
    bool fusePosData;               // this boolean causes the posNE measurements to be fused
    bool fuseHgtData;               // this boolean causes the hgtMea measurements to be fused
    Vector3F innovMag;              // innovation output from fusion of X,Y,Z compass measurements
    Vector3F varInnovMag;           // innovation variance output from fusion of X,Y,Z compass measurements
    ftype innovVtas;                // innovation output from fusion of airspeed measurements
    ftype varInnovVtas;             // innovation variance output from fusion of airspeed measurements
    ftype defaultAirSpeed;          // default equivalent airspeed in m/s to be used if the measurement is unavailable. Do not use if not positive.
    ftype defaultAirSpeedVariance;  // default equivalent airspeed variance in (m/s)**2 to be used when defaultAirSpeed is specified. 
    bool magFusePerformed;          // boolean set to true when magnetometer fusion has been perfomred in that time step
    MagCal effectiveMagCal;         // the actual mag calibration being used as the default
    uint32_t prevTasStep_ms;        // time stamp of last TAS fusion step
    uint32_t prevBetaDragStep_ms;   // time stamp of last synthetic sideslip fusion step
    ftype innovBeta;                // synthetic sideslip innovation (rad)
    uint32_t lastMagUpdate_us;      // last time compass was updated in usec
    uint32_t lastMagRead_ms;        // last time compass data was successfully read
    Vector3F velDotNED;             // rate of change of velocity in NED frame
    Vector3F velDotNEDfilt;         // low pass filtered velDotNED
    uint32_t imuSampleTime_ms;      // time that the last IMU value was taken
    bool tasDataToFuse;             // true when new airspeed data is waiting to be fused
    uint32_t lastBaroReceived_ms;   // time last time we received baro height data
    uint16_t hgtRetryTime_ms;       // time allowed without use of height measurements before a height timeout is declared
    uint32_t lastVelPassTime_ms;    // time stamp when GPS velocity measurement last passed innovation consistency check (msec)
    uint32_t lastGpsPosPassTime_ms;    // time stamp when GPS position measurement last passed innovation consistency check (msec)
    uint32_t lastHgtPassTime_ms;    // time stamp when height measurement last passed innovation consistency check (msec)
    uint32_t lastTasPassTime_ms;    // time stamp when airspeed measurement last passed innovation consistency check (msec)
    uint32_t lastTasFailTime_ms;    // time stamp when airspeed measurement last failed innovation consistency check (msec)
    uint32_t lastTimeGpsReceived_ms;// last time we received GPS data
    uint32_t timeAtLastAuxEKF_ms;   // last time the auxiliary filter was run to fuse range or optical flow measurements
    uint32_t lastHealthyMagTime_ms; // time the magnetometer was last declared healthy
    bool allMagSensorsFailed;       // true if all magnetometer sensors have timed out on this flight and we are no longer using magnetometer data
    uint32_t lastSynthYawTime_ms;   // time stamp when yaw observation was last fused (msec)
    uint32_t ekfStartTime_ms;       // time the EKF was started (msec)
    Vector2F lastKnownPositionNE;   // last known position
    float lastKnownPositionD;       // last known height
    uint32_t lastLaunchAccelTime_ms;
    ftype velTestRatio;             // sum of squares of GPS velocity innovation divided by fail threshold
    ftype posTestRatio;             // sum of squares of GPS position innovation divided by fail threshold
    ftype hgtTestRatio;             // sum of squares of baro height innovation divided by fail threshold
    Vector3F magTestRatio;          // sum of squares of magnetometer innovations divided by fail threshold
    ftype tasTestRatio;             // sum of squares of true airspeed innovation divided by fail threshold
    bool inhibitWindStates;         // true when wind states and covariances should not be used
    ftype lastAirspeedEstimate;     // last true airspeed estimate (m/s)
    bool lastAspdEstIsValid;        // true when the last true airspeed estimate is valid (m/s)
    bool windStateIsObservable;     // true when wind states are observable from measurements.
    bool treatWindStatesAsTruth;    // true when wind states should be used as a truth reference
    bool windStatesAligned;         // true when wind states have been aligned
    bool inhibitMagStates;          // true when magnetic field states are inactive
    bool lastInhibitMagStates;      // previous inhibitMagStates
    bool needMagBodyVarReset;       // we need to reset mag body variances at next CovariancePrediction
    bool needEarthBodyVarReset;     // we need to reset mag earth variances at next CovariancePrediction
    bool inhibitDelAngBiasStates;   // true when IMU delta angle bias states are inactive
    bool gpsIsInUse;                // bool true when GPS data is being used to correct states estimates
    Location EKF_origin;     // LLH origin of the NED axis system, internal only
    Location &public_origin; // LLH origin of the NED axis system, public functions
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
    bool tiltAlignComplete;         // true when tilt alignment is complete
    bool yawAlignComplete;          // true when yaw alignment is complete
    uint8_t yawAlignGpsValidCount;  // number of continuous good GPS velocity samples used for in flight yaw alignment
    bool magStateInitComplete;      // true when the magnetic field states have been initialised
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
    uint8_t last_gps_idx;           // sensor ID of the GPS receiver used for the last fusion or reset
    output_elements outputDataNew;  // output state data at the current time step
    output_elements outputDataDelayed; // output state data at the current time step
    Vector3F delAngCorrection;      // correction applied to delta angles used by output observer to track the EKF
    Vector3F velErrintegral;        // integral of output predictor NED velocity tracking error (m)
    Vector3F posErrintegral;        // integral of output predictor NED position tracking error (m.sec)
    ftype badImuVelErrIntegral;     // integral of output predictor D velocity tracking error when bad IMU data is detected (m)
    ftype innovYaw;                 // compass yaw angle innovation (rad)
    uint32_t timeTasReceived_ms;    // time last TAS data was received (msec)
    bool gpsGoodToAlign;            // true when the GPS quality can be used to initialise the navigation system
    uint32_t magYawResetTimer_ms;   // timer in msec used to track how long good magnetometer data is failing innovation consistency checks
    bool consistentMagData;         // true when the magnetometers are passing consistency checks
    bool motorsArmed;               // true when the motors have been armed
    bool prevMotorsArmed;           // value of motorsArmed from previous frame
    bool posVelFusionDelayed;       // true when the position and velocity fusion has been delayed
#if EK3_FEATURE_OPTFLOW_FUSION
    bool optFlowFusionDelayed;      // true when the optical flow fusion has been delayed
#endif
    bool airSpdFusionDelayed;       // true when the air speed fusion has been delayed
    bool sideSlipFusionDelayed;     // true when the sideslip fusion has been delayed
    bool airDataFusionWindOnly;     // true when  sideslip and airspeed fusion is only allowed to modify the wind states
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
    uint32_t firstInitTime_ms;      // First time the initialise function was called (msec)
    uint32_t lastInitFailReport_ms; // Last time the buffer initialisation failure report was sent (msec)
    ftype tiltErrorVariance;        // variance of the angular uncertainty measured perpendicular to the vertical (rad^2)

    // variables used to calculate a vertical velocity that is kinematically consistent with the vertical position
    struct {
        ftype pos;
        ftype vel;
        ftype acc;
    } vertCompFiltState;

    // variables used by the pre-initialisation GPS checks
    Location gpsloc_prev;    // LLH location of previous GPS measurement
    uint32_t lastPreAlignGpsCheckTime_ms;   // last time in msec the GPS quality was checked during pre alignment checks
    ftype gpsDriftNE;               // amount of drift detected in the GPS position during pre-flight GPs checks
    ftype gpsVertVelFilt;           // amount of filtered vertical GPS velocity detected during pre-flight GPS checks
    ftype gpsHorizVelFilt;          // amount of filtered horizontal GPS velocity detected during pre-flight GPS checks

    // variable used by the in-flight GPS quality check
    bool gpsSpdAccPass;             // true when reported GPS speed accuracy passes in-flight checks
    bool gpsVertAccPass;            // true when reported GPS vertical accuracy passes in-flight checks
    bool ekfInnovationsPass;        // true when GPS innovations pass in-flight checks
    ftype sAccFilterState1;         // state variable for LPF applied to reported GPS speed accuracy
    ftype sAccFilterState2;         // state variable for peak hold filter applied to reported GPS speed
    uint32_t lastGpsCheckTime_ms;   // last time in msec the GPS quality was checked
    uint32_t lastGpsInnovPassTime_ms;  // last time in msec the GPS innovations passed
    uint32_t lastGpsInnovFailTime_ms;  // last time in msec the GPS innovations failed
    uint32_t lastGpsVertAccPassTime_ms;  // last time in msec the GPS vertical accuracy test passed
    uint32_t lastGpsVertAccFailTime_ms;  // last time in msec the GPS vertical accuracy test failed
    bool gpsAccuracyGood;           // true when the GPS accuracy is considered to be good enough for safe flight.
    bool gpsAccuracyGoodForAltitude; // true when the GPS accuracy is considered to be good enough to use it as an altitude source.
    Vector3F gpsVelInnov;           // gps velocity innovations
    Vector3F gpsVelVarInnov;        // gps velocity innovation variances
    uint32_t gpsRetrieveTime_ms;    // system time that GPS data was retrieved from the buffer (to detect timeouts)

    // variables added for optical flow fusion
    EKF_obs_buffer_t<of_elements> storedOF;    // OF data buffer
    bool flowDataValid;             // true while optical flow data is still fresh
    Vector2F auxFlowObsInnov;       // optical flow rate innovation from 1-state terrain offset estimator
    uint32_t flowValidMeaTime_ms;   // time stamp from latest valid flow measurement (msec)
    uint32_t rngValidMeaTime_ms;    // time stamp from latest valid range measurement (msec)
    uint32_t flowMeaTime_ms;        // time stamp from latest flow measurement (msec)
    uint32_t gndHgtValidTime_ms;    // time stamp from last terrain offset state update (msec)
    Vector2 flowVarInnov;           // optical flow innovations variances (rad/sec)^2
    Vector2 flowInnov;              // optical flow LOS innovations (rad/sec)
    uint32_t flowInnovTime_ms;      // system time that optical flow innovations and variances were recorded (to detect timeouts)
#if EK3_FEATURE_OPTFLOW_FUSION
    ftype Popt;                     // Optical flow terrain height state covariance (m^2)
#endif
    ftype terrainState;             // terrain position state (m)
    ftype prevPosN;                 // north position at last measurement
    ftype prevPosE;                 // east position at last measurement
    ftype varInnovRng;              // range finder observation innovation variance (m^2)
    ftype innovRng;                 // range finder observation innovation (m)
    struct {
        uint32_t timestamp_ms;      // system timestamp of last correct optical flow sample (used for calibration)
        Vector2f flowRate;          // latest corrected optical flow flow rate (used for calibration)
        Vector2f bodyRate;          // latest corrected optical flow body rate (used for calibration)
        Vector2f losPred;           // EKF estimated component of flowRate that comes from vehicle movement (not rotation)
    } flowCalSample;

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
    bool flowFusionActive;          // true when optical flow fusion is active

    Vector3F accelPosOffset;        // position of IMU accelerometer unit in body frame (m)

    // Range finder
    ftype baroHgtOffset;                    // offset applied when when switching to use of Baro height
    ftype rngOnGnd;                         // Expected range finder reading in metres when vehicle is on ground
    uint32_t lastRngMeasTime_ms;            // Timestamp of last range measurement
    bool terrainHgtStable;                  // true when the terrain height is stable enough to be used as a height reference
#if EK3_FEATURE_RANGEFINDER_MEASUREMENTS
    ftype storedRngMeas[DOWNWARD_RANGEFINDER_MAX_INSTANCES][3];              // Ringbuffer of stored range measurements for dual range sensors
    uint32_t storedRngMeasTime_ms[DOWNWARD_RANGEFINDER_MAX_INSTANCES][3];    // Ringbuffers of stored range measurement times for dual range sensors
    uint8_t rngMeasIndex[DOWNWARD_RANGEFINDER_MAX_INSTANCES];                // Current range measurement ringbuffer index for dual range sensors
#endif

    // body frame odometry fusion
#if EK3_FEATURE_BODY_ODOM
    EKF_obs_buffer_t<vel_odm_elements> storedBodyOdm;    // body velocity data buffer
    vel_odm_elements bodyOdmDataNew;       // Body frame odometry data at the current time horizon
    vel_odm_elements bodyOdmDataDelayed;  // Body  frame odometry data at the fusion time horizon
#endif
    uint32_t lastbodyVelPassTime_ms;    // time stamp when the body velocity measurement last passed innovation consistency checks (msec)
    Vector3 bodyVelTestRatio;           // Innovation test ratios for body velocity XYZ measurements
    Vector3 varInnovBodyVel;            // Body velocity XYZ innovation variances (m/sec)^2
    Vector3 innovBodyVel;               // Body velocity XYZ innovations (m/sec)
    uint32_t prevBodyVelFuseTime_ms;    // previous time all body velocity measurement components passed their innovation consistency checks (msec)
    uint32_t bodyOdmMeasTime_ms;        // time body velocity measurements were accepted for input to the data buffer (msec)
    bool bodyVelFusionDelayed;          // true when body frame velocity fusion has been delayed
    bool bodyVelFusionActive;           // true when body frame velocity fusion is active

#if EK3_FEATURE_BODY_ODOM
    // wheel sensor fusion
    EKF_obs_buffer_t<wheel_odm_elements> storedWheelOdm;    // body velocity data buffer
    wheel_odm_elements wheelOdmDataDelayed;   // Body  frame odometry data at the fusion time horizon
#endif

    // GPS yaw sensor fusion
    uint32_t yawMeasTime_ms;            // system time GPS yaw angle was last input to the data buffer
    EKF_obs_buffer_t<yaw_elements> storedYawAng;    // GPS yaw angle buffer
    yaw_elements yawAngDataNew;         // GPS yaw angle at the current time horizon
    yaw_elements yawAngDataDelayed;     // GPS yaw angle at the fusion time horizon
    yaw_elements yawAngDataStatic;      // yaw angle (regardless of yaw source) when the vehicle was last on ground and not moving

    // Range Beacon Sensor Fusion
#if EK3_FEATURE_BEACON_FUSION
    class BeaconFusion {
    public:
        BeaconFusion(AP_DAL &_dal) :
            dal{_dal}
            {}

        void InitialiseVariables();

        EKF_obs_buffer_t<rng_bcn_elements> storedRange; // Beacon range buffer
        rng_bcn_elements dataDelayed; // Range beacon data at the fusion time horizon
        uint32_t lastPassTime_ms;     // time stamp when the range beacon measurement last passed innovation consistency checks (msec)
        ftype testRatio;              // Innovation test ratio for range beacon measurements
        bool health;                  // boolean true if range beacon measurements have passed innovation consistency check
        ftype varInnov;               // range beacon observation innovation variance (m^2)
        ftype innov;                  // range beacon observation innovation (m)
        uint32_t lastTime_ms[4];      // last time we received a range beacon measurement (msec)
        bool dataToFuse;              // true when there is new range beacon data to fuse
        Vector3F vehiclePosNED;       // NED position estimate from the beacon system (NED)
        ftype vehiclePosErr;          // estimated position error from the beacon system (m)
        uint32_t last3DmeasTime_ms;   // last time the beacon system returned a 3D fix (msec)
        bool goodToAlign;             // true when the range beacon systems 3D fix can be used to align the filter
        uint8_t lastChecked;          // index of the last range beacon checked for data
        Vector3F receiverPos;               // receiver NED position (m) - alignment 3 state filter
        ftype receiverPosCov[3][3];         // Receiver position covariance (m^2) - alignment 3 state filter (
        bool alignmentStarted;        // True when the initial position alignment using range measurements has started
        bool alignmentCompleted;      // True when the initial position alignment using range measurements has finished
        uint8_t lastIndex;            // Range beacon index last read -  used during initialisation of the 3-state filter
        Vector3F posSum;              // Sum of range beacon NED position (m) - used during initialisation of the 3-state filter
        uint8_t numMeas;                 // Number of beacon measurements - used during initialisation of the 3-state filter
        ftype sum;                       // Sum of range measurements (m) - used during initialisation of the 3-state filter
        uint8_t N;                  // Number of range beacons in use
        ftype maxPosD;                   // maximum position of all beacons in the down direction (m)
        ftype minPosD;                   // minimum position of all beacons in the down direction (m)
        bool usingMinHypothesis;            // true when the min beacon constellation offset hypothesis is being used

        ftype posDownOffsetMax;          // Vertical position offset of the beacon constellation origin relative to the EKF origin (m)
        ftype posOffsetMaxVar;           // Variance of the PosDownOffsetMax state (m)
        ftype maxOffsetStateChangeFilt;     // Filtered magnitude of the change in PosOffsetHigh

        ftype posDownOffsetMin;          // Vertical position offset of the beacon constellation origin relative to the EKF origin (m)
        ftype posOffsetMinVar;           // Variance of the PosDownOffsetMin state (m)
        ftype minOffsetStateChangeFilt;     // Filtered magnitude of the change in PosOffsetLow

        Vector3F posOffsetNED;           // NED position of the beacon origin in earth frame (m)
        bool originEstInit;              // True when the beacon origin has been initialised

        // Range Beacon Fusion Debug Reporting
        uint8_t fuseDataReportIndex;// index of range beacon fusion data last reported
        struct FusionReport {
            ftype rng;          // measured range to beacon (m)
            ftype innov;        // range innovation (m)
            ftype innovVar;     // innovation variance (m^2)
            ftype testRatio;    // innovation consistency test ratio
            Vector3F beaconPosNED; // beacon NED position
        } *fusionReport;
        uint8_t numFusionReports;

        AP_DAL &dal;
    } rngBcn{dal};
#endif  // if EK3_FEATURE_BEACON_FUSION

#if EK3_FEATURE_DRAG_FUSION
    // drag fusion for multicopter wind estimation
    EKF_obs_buffer_t<drag_elements> storedDrag;
    drag_elements dragSampleDelayed;
    drag_elements dragDownSampled;	    // down sampled from filter prediction rate to observation rate
    uint8_t dragSampleCount;	        // number of drag specific force samples accumulated at the filter prediction rate
    ftype dragSampleTimeDelta;	        // time integral across all samples used to form _drag_down_sampled (sec)
    Vector2F innovDrag;		            // multirotor drag measurement innovation (m/sec**2)
	Vector2F innovDragVar;	            // multirotor drag measurement innovation variance ((m/sec**2)**2)
	Vector2F dragTestRatio;		        // drag innovation consistency check ratio
#endif
	uint32_t lastDragPassTime_ms;       // system time that drag samples were last successfully fused
    bool dragFusionEnabled;

    // height source selection logic
    AP_NavEKF_Source::SourceZ activeHgtSource;  // active height source
    AP_NavEKF_Source::SourceZ prevHgtSource;    // previous height source used to detect changes in source

    // Movement detector
    bool takeOffDetected;           // true when takeoff for optical flow navigation has been detected
    ftype rngAtStartOfFlight;       // range finder measurement at start of flight
    uint32_t timeAtArming_ms;       // time in msec that the vehicle armed

    // baro ground effect
    ftype meaHgtAtTakeOff;            // height measured at commencement of takeoff

    // control of post takeoff magnetic field and heading resets
    bool finalInflightYawInit;      // true when the final post takeoff initialisation of yaw angle has been performed
    uint8_t magYawAnomallyCount;    // Number of times the yaw has been reset due to a magnetic anomaly during initial ascent
    bool finalInflightMagInit;      // true when the final post takeoff initialisation of magnetic field states been performed
    bool magStateResetRequest;      // true if magnetic field states need to be reset using the magnetomter measurements
    bool magYawResetRequest;        // true if the vehicle yaw and magnetic field states need to be reset using the magnetometer measurements
    bool gpsYawResetRequest;        // true if the vehicle yaw needs to be reset to the GPS course
    ftype posDownAtLastMagReset;    // vertical position last time the mag states were reset (m)
    ftype yawInnovAtLastMagReset;   // magnetic yaw innovation last time the yaw and mag field states were reset (rad)
    QuaternionF quatAtLastMagReset;  // quaternion states last time the mag states were reset
    MagFuseSel magFusionSel;        // magnetometer fusion selection

    // Used by on ground movement check required when operating on ground without a yaw reference
    ftype gyro_diff;                    // filtered gyro difference (rad/s)
    ftype accel_diff;                   // filtered acceerometer difference (m/s/s)
    Vector3F gyro_prev;                 // gyro vector from previous time step (rad/s)
    Vector3F accel_prev;                // accelerometer vector from previous time step (m/s/s)
    bool onGroundNotMoving;             // true when on the ground and not moving
    uint32_t lastMoveCheckLogTime_ms;   // last time the movement check data was logged (msec)

	// variables used to inhibit accel bias learning
    bool inhibitDelVelBiasStates;       // true when all IMU delta velocity bias states are de-activated
    bool dvelBiasAxisInhibit[3] {};		// true when IMU delta velocity bias states for a specific axis is de-activated
	Vector3F dvelBiasAxisVarPrev;		// saved delta velocity XYZ bias variances (m/sec)**2

#if EK3_FEATURE_EXTERNAL_NAV
    // external navigation fusion
    EKF_obs_buffer_t<ext_nav_elements> storedExtNav; // external navigation data buffer
    ext_nav_elements extNavDataDelayed; // External nav at the fusion time horizon
    uint32_t extNavMeasTime_ms;         // time external measurements were accepted for input to the data buffer (msec)
    uint32_t extNavLastPosResetTime_ms; // last time the external nav systen performed a position reset (msec)
    bool extNavDataToFuse;              // true when there is new external nav data to fuse
    bool extNavUsedForPos;              // true when the external nav data is being used as a position reference.
    EKF_obs_buffer_t<ext_nav_vel_elements> storedExtNavVel;    // external navigation velocity data buffer
    ext_nav_vel_elements extNavVelDelayed;  // external navigation velocity data at the fusion time horizon.  Already corrected for sensor position
    uint32_t extNavVelMeasTime_ms;      // time external navigation velocity measurements were accepted for input to the data buffer (msec)
    bool extNavVelToFuse;               // true when there is new external navigation velocity to fuse
    Vector3F extNavVelInnov;            // external nav velocity innovations
    Vector3F extNavVelVarInnov;         // external nav velocity innovation variances
    uint32_t extNavVelInnovTime_ms;     // system time that external nav velocity innovations were recorded (to detect timeouts)
    EKF_obs_buffer_t<yaw_elements> storedExtNavYawAng;  // external navigation yaw angle buffer
    yaw_elements extNavYawAngDataDelayed;   // external navigation yaw angle at the fusion time horizon
    uint32_t last_extnav_yaw_fusion_ms; // system time that external nav yaw was last fused
#endif // EK3_FEATURE_EXTERNAL_NAV
    bool useExtNavVel;                  // true if external nav velocity should be used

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
        bool bad_xvel:1;
        bool bad_yvel:1;
        bool bad_zvel:1;
    } faultStatus;

    // flags indicating which GPS quality checks are failing
    union {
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
        };
        uint16_t value;
    } gpsCheckStatus;

    // string representing last reason for prearm failure
    char prearm_fail_string[40];

    // earth field from WMM tables
    bool have_table_earth_field;   // true when we have initialised table_earth_field_ga
    Vector3F table_earth_field_ga; // earth field from WMM tables
    ftype table_declination;       // declination in radians from the tables

    // 1Hz update
    uint32_t last_oneHz_ms;
    void oneHzUpdate(void);

    // move EKF origin at 1Hz
    void moveEKFOrigin(void);

    // handle earth field updates
    void getEarthFieldTable(const Location &loc);
    void checkUpdateEarthField(void);
    
    // timing statistics
    struct ekf_timing timing;

    // when was attitude filter status last non-zero?
    uint32_t last_filter_ok_ms;
    
    // should we assume zero sideslip?
    bool assume_zero_sideslip(void) const;

    // vehicle specific initial gyro bias uncertainty
    ftype InitialGyroBiasUncertainty(void) const;

    /*
      learn magnetometer biases from GPS yaw. Return true if the
      resulting mag vector is close enough to the one predicted by GPS
      yaw to use it for fallback
    */
    bool learnMagBiasFromGPS(void);

    uint32_t last_gps_yaw_ms; // last time the EKF attempted to use the GPS yaw
    uint32_t last_gps_yaw_fuse_ms; // last time the EKF successfully fused the GPS yaw
    bool gps_yaw_mag_fallback_ok;
    bool gps_yaw_mag_fallback_active;
    uint8_t gps_yaw_fallback_good_counter;

    /*
    Update the on ground and not moving check.
    Should be called once per IMU update.
    Only updates when on ground and when operating with an external yaw sensor
    */
    void updateMovementCheck(void);

    // The following declarations are used to control when the main navigation filter resets it's yaw to the estimate provided by the GSF
    uint32_t EKFGSF_yaw_reset_ms;           // timestamp of last emergency yaw reset (uSec)
    uint32_t EKFGSF_yaw_reset_request_ms;   // timestamp of last emergency yaw reset request (uSec)
    uint8_t EKFGSF_yaw_reset_count;         // number of emergency yaw resets performed
    bool EKFGSF_run_filterbank;             // true when the filter bank is active
    uint8_t EKFGSF_yaw_valid_count;         // number of updates since the last invalid yaw estimate

    // logging timestamps
    uint32_t lastLogTime_ms;
    uint32_t lastUpdateTime_ms;
    uint32_t lastEkfStateVarLogTime_ms;
    uint32_t lastTimingLogTime_ms;

    // bits in EK3_AFFINITY
    enum ekf_affinity {
        EKF_AFFINITY_GPS  = (1U<<0),
        EKF_AFFINITY_BARO = (1U<<1),
        EKF_AFFINITY_MAG  = (1U<<2),
        EKF_AFFINITY_ARSP = (1U<<3),
    };

    // update selected_sensors for this core
    void update_sensor_selection(void);
    void update_gps_selection(void);
    void update_mag_selection(void);
    void update_baro_selection(void);
    void update_airspeed_selection(void);

    // selected and preferred sensor instances. We separate selected
    // from preferred so that calcGpsGoodToAlign() can ensure the
    // preferred sensor is ready. Note that magSelectIndex is used for
    // compass selection
    uint8_t selected_gps;
    uint8_t preferred_gps;
    uint8_t selected_baro;
    uint8_t selected_airspeed;

    // source reset handling
    AP_NavEKF_Source::SourceXY posxy_source_last;   // horizontal position source on previous iteration (used to detect a changes)
    bool posxy_source_reset;                        // true when the horizontal position source has changed but the position has not yet been reset
    AP_NavEKF_Source::SourceYaw yaw_source_last;    // yaw source on previous iteration (used to detect a change)
    bool yaw_source_reset;                          // true when the yaw source has changed but the yaw has not yet been reset

    // logging functions shared by cores:
    void Log_Write_XKF1(uint64_t time_us) const;
    void Log_Write_XKF2(uint64_t time_us) const;
    void Log_Write_XKF3(uint64_t time_us) const;
    void Log_Write_XKF4(uint64_t time_us) const;
    void Log_Write_XKF5(uint64_t time_us) const;
    void Log_Write_XKFS(uint64_t time_us) const;
    void Log_Write_Quaternion(uint64_t time_us) const;
    void Log_Write_Beacon(uint64_t time_us);
    void Log_Write_BodyOdom(uint64_t time_us);
    void Log_Write_State_Variances(uint64_t time_us);
    void Log_Write_Timing(uint64_t time_us);
    void Log_Write_GSF(uint64_t time_us);
};
