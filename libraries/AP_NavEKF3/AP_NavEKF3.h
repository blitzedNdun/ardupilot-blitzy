/**
 * @file AP_NavEKF3.h
 * @brief ArduPilot Navigation Extended Kalman Filter (EKF3) Implementation
 * 
 * @details The NavEKF3 class provides advanced 24-state Extended Kalman Filter 
 * implementation for autonomous vehicle navigation and state estimation. This 
 * implementation supports multi-core operation with automatic lane switching,
 * comprehensive sensor fusion, and robust failsafe mechanisms for safety-critical
 * autonomous operations.
 * 
 * The filter estimates vehicle position, velocity, attitude, gyro/accel biases,
 * wind velocity, and magnetic field states using inputs from GPS, IMU, compass,
 * barometer, optical flow, visual odometry, and external navigation sensors.
 * 
 * @note This is a 24-state EKF based on the derivation in 
 * https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * 
 * Converted from Matlab to C++ by Paul Riseborough
 * 
 * @author Paul Riseborough
 * @author ArduPilot Development Team
 * @version 3.0
 * @since 2017
 * 
 * @see NavEKF3_core for core filter implementation
 * @see AP_AHRS for attitude and heading reference system integration
 * @see AP_NavEKF_Source for sensor source management
 * 
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_NavEKF/AP_Nav_Common.h>
#include <AP_NavEKF/AP_NavEKF_Source.h>

class NavEKF3_core;
class EKFGSF_yaw;

/**
 * @class NavEKF3
 * @brief Extended Kalman Filter for Navigation State Estimation
 * 
 * @details The NavEKF3 class implements a comprehensive 24-state Extended Kalman Filter
 * for autonomous vehicle navigation. It provides robust state estimation by fusing
 * data from multiple sensor sources including GPS, IMU, compass, barometer, optical flow,
 * visual odometry, and external navigation systems.
 * 
 * **Key Features:**
 * - 24-state estimation: position, velocity, attitude, biases, wind, magnetic field
 * - Multi-core operation with automatic lane switching for enhanced reliability
 * - Comprehensive sensor fusion with adaptive noise modeling
 * - Real-time health monitoring and diagnostic capabilities
 * - Support for multiple vehicle types (aircraft, rovers, submarines)
 * - Advanced failsafe mechanisms with graceful degradation
 * 
 * **State Vector (24 states):**
 * - Position (3): North, East, Down relative to EKF origin
 * - Velocity (3): North, East, Down velocity in NED frame
 * - Attitude (4): Quaternion representing body to NED rotation
 * - Gyro Bias (3): X, Y, Z axis gyroscope bias estimates
 * - Accel Bias (3): X, Y, Z axis accelerometer bias estimates
 * - Wind Velocity (3): North, East, Down wind velocity
 * - Earth Magnetic Field (3): North, East, Down magnetic field
 * - Body Magnetic Field (3): X, Y, Z body frame magnetic field
 * 
 * **Safety Considerations:**
 * - Filter health must be validated before using estimates for flight control
 * - Pre-arm checks ensure sensor calibration and system readiness
 * - Innovation monitoring detects sensor failures and GPS glitches
 * - Multiple independent cores provide redundancy for critical operations
 * 
 * @warning All state estimates must be validated using health checks before
 * use in flight control algorithms to ensure vehicle safety.
 * 
 * @note This class is not copyable due to internal state management and
 * hardware resource allocation requirements.
 * 
 * @see NavEKF3_core for individual filter core implementation
 * @see AP_NavEKF_Source for sensor source configuration
 * @see nav_filter_status for filter status definitions
 */
class NavEKF3 {
    friend class NavEKF3_core;

public:
    /**
     * @brief Default constructor for NavEKF3
     * 
     * @details Initializes the NavEKF3 system with default parameters and prepares
     * internal data structures for multi-core operation. The constructor does not
     * start filtering operations - call InitialiseFilter() to begin estimation.
     * 
     * **Initialization Steps:**
     * - Allocates memory for multiple filter cores (up to MAX_EKF_CORES)
     * - Sets default parameter values from parameter tables
     * - Initializes core selection and health monitoring systems
     * - Prepares sensor fusion and timing management structures
     * 
     * @note Filter cores are not allocated until InitialiseFilter() is called
     * @note Parameter values are loaded from EEPROM during AP_Param initialization
     * 
     * @see InitialiseFilter() for filter startup
     * @see MAX_EKF_CORES for maximum supported cores
     */
    NavEKF3();

    /* Do not allow copies */
    CLASS_NO_COPY(NavEKF3);

    /**
     * @brief Parameter information table for EKF3 configuration
     * 
     * @details Static parameter table defining all EKF3 tunable parameters with
     * their default values, valid ranges, and descriptions. Used by AP_Param
     * system for persistent parameter storage and ground control station
     * parameter management.
     * 
     * **Parameter Categories:**
     * - Sensor noise parameters (GPS, IMU, compass, barometer)
     * - Process noise parameters (gyro bias, accel bias, wind)
     * - Innovation gate thresholds for consistency checking
     * - Timing parameters (delays, update rates)
     * - Feature enable/disable flags
     * - Advanced tuning parameters for specific applications
     * 
     * @note Parameters are automatically loaded from EEPROM on system startup
     * @note Changes require system restart to take effect
     * 
     * @see AP_Param::GroupInfo for parameter structure definition
     * @see convert_parameters() for parameter version migration
     */
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Extended parameter information table for additional EKF3 parameters
     * 
     * @details Secondary parameter table for extended EKF3 configuration options
     * added in later firmware versions. Provides additional tuning parameters
     * for advanced features and specialized applications.
     * 
     * @note Used for parameter table expansion while maintaining compatibility
     * @see var_info for primary parameter table
     */
    static const struct AP_Param::GroupInfo var_info2[];

    /**
     * @brief Get the number of active filter cores
     * 
     * @details Returns the current number of active EKF3 cores that are running
     * estimation algorithms. The number of cores is determined by the _imuMask
     * parameter and available IMU sensors during initialization.
     * 
     * **Usage:**
     * - Logging systems use this to determine data logging requirements
     * - Diagnostic systems monitor core count for health assessment
     * - Ground control stations display multi-core status information
     * 
     * @return uint8_t Number of active cores (0 to MAX_EKF_CORES)
     * 
     * @note This value is set during InitialiseFilter() and remains constant
     * during operation unless cores are disabled due to failures
     * 
     * @see MAX_EKF_CORES for maximum supported cores
     * @see InitialiseFilter() for core initialization
     * @see _imuMask parameter for core selection configuration
     */
    uint8_t activeCores(void) const {
        return num_cores;
    }

    /**
     * @brief Initialize all EKF3 filter cores and sensor interfaces
     * 
     * @details Performs complete initialization of the EKF3 system including core
     * allocation, sensor interface setup, parameter validation, and initial state
     * preparation. This method must be called before any filtering operations.
     * 
     * **Initialization Process:**
     * 1. **Parameter Validation**: Checks all EKF3 parameters for valid ranges
     * 2. **Core Allocation**: Creates filter cores based on _imuMask parameter
     * 3. **Sensor Interface Setup**: Initializes GPS, compass, barometer interfaces
     * 4. **Memory Allocation**: Allocates buffers for sensor data and states
     * 5. **Initial State Setup**: Sets initial position, attitude, covariances
     * 6. **Health Monitoring**: Initializes diagnostic and health check systems
     * 
     * **Failure Conditions:**
     * - Invalid parameter values outside acceptable ranges
     * - Insufficient memory for core allocation
     * - No valid IMU sensors detected
     * - Critical sensor initialization failures
     * 
     * @return bool True if initialization successful, false on failure
     * 
     * @warning System will not provide valid navigation estimates until
     * initialization is complete and healthy() returns true
     * 
     * @note Call this method once during system startup after all sensors
     * are initialized and parameters are loaded
     * 
     * @see healthy() to verify successful initialization
     * @see _imuMask parameter to configure which IMU cores to use
     * @see pre_arm_check() for pre-flight validation
     */
    bool InitialiseFilter(void);

    /**
     * @brief Update all filter cores with new sensor data
     * 
     * @details Performs the main EKF3 estimation cycle including prediction step
     * with new IMU data and measurement updates from available sensors. This method
     * should be called at the IMU update rate (typically 400Hz) for optimal performance.
     * 
     * **Update Process:**
     * 1. **IMU Data Processing**: Processes new gyroscope and accelerometer data
     * 2. **State Prediction**: Propagates state estimates forward in time
     * 3. **Covariance Prediction**: Updates state uncertainty estimates
     * 4. **Measurement Updates**: Processes available sensor measurements (GPS, compass, etc.)
     * 5. **Innovation Testing**: Validates measurements against predicted values
     * 6. **State Correction**: Updates states with validated measurements
     * 7. **Health Assessment**: Updates filter health and diagnostic status
     * 8. **Core Selection**: Manages primary core selection and lane switching
     * 
     * **Timing Requirements:**
     * - Must be called synchronously with IMU data availability
     * - Typical call rate: 400Hz for standard applications
     * - Maximum supported rate: 8kHz for high-performance systems
     * - Irregular timing will degrade estimation performance
     * 
     * **Performance Considerations:**
     * - Execution time scales with number of active cores
     * - Sensor fusion complexity affects computational load
     * - Innovation testing may temporarily increase processing time
     * 
     * @warning This method must be called regularly (at IMU rate) to maintain
     * accurate navigation estimates. Irregular updates will cause filter divergence.
     * 
     * @note Sensor measurements are automatically processed when available.
     * No additional method calls are required for sensor data fusion.
     * 
     * @see healthy() to verify filter operation after updates
     * @see getFilterStatus() for detailed filter state information
     * @see getPrimaryCoreIndex() for current primary core identification
     */
    void UpdateFilter(void);

    /**
     * @brief Check overall filter health and readiness for flight control use
     * 
     * @details Performs comprehensive health assessment of all active filter cores
     * and returns a consolidated health status. This method evaluates multiple
     * criteria including filter initialization, sensor health, innovation consistency,
     * and numerical stability.
     * 
     * **Health Assessment Criteria:**
     * - **Filter Initialization**: All cores properly initialized and running
     * - **Sensor Health**: Critical sensors (IMU, GPS) providing valid data
     * - **Innovation Consistency**: Measurements consistent with predictions
     * - **Numerical Stability**: No NaN or infinite values in state estimates
     * - **Covariance Health**: State uncertainties within reasonable bounds
     * - **Primary Core Status**: At least one core suitable for primary selection
     * 
     * **Safety Implications:**
     * - Only use navigation estimates when this method returns true
     * - False return indicates potential navigation failure or degraded accuracy
     * - Continuous monitoring required during flight operations
     * - Failsafe systems should activate when health status becomes false
     * 
     * @return bool True if filter is healthy and estimates are reliable for flight control,
     *              false if estimates should not be used for vehicle control
     * 
     * @warning CRITICAL SAFETY FUNCTION - Navigation estimates must not be used
     * for flight control when this method returns false. Doing so may result in
     * vehicle loss of control, crash, or flyaway condition.
     * 
     * @note Health status can change rapidly during sensor failures or GPS glitches.
     * Check this status frequently (at least 10Hz) during autonomous operations.
     * 
     * @see pre_arm_check() for detailed pre-flight validation
     * @see getFilterStatus() for specific health status flags
     * @see getFilterFaults() for detailed fault information
     * @see getPrimaryCoreIndex() to identify the healthy primary core
     */
    bool healthy(void) const;

    /**
     * @brief Perform comprehensive pre-flight safety checks
     * 
     * @details Executes detailed pre-arm validation checks to ensure the EKF3 system
     * is properly configured and ready for autonomous flight operations. This method
     * validates sensor calibration, parameter settings, and system readiness.
     * 
     * **Pre-Arm Check Categories:**
     * 1. **Sensor Calibration**: IMU, compass, and barometer calibration status
     * 2. **GPS Readiness**: GPS lock quality, satellite count, position accuracy
     * 3. **Filter Initialization**: EKF cores properly initialized and converged
     * 4. **Parameter Validation**: Critical parameters within safe operating ranges
     * 5. **Position Source**: Horizontal position source configured if required
     * 6. **Innovation Health**: Recent sensor innovations within acceptable limits
     * 7. **Numerical Health**: No NaN or infinite values in critical estimates
     * 
     * **Position Requirement Validation:**
     * When requires_position is true, additional checks verify:
     * - Valid GPS position source or alternative position reference
     * - Position accuracy sufficient for intended flight operations
     * - Origin and reference frame properly established
     * - Position estimates stable and consistent across cores
     * 
     * **Failure Message Format:**
     * Failure messages follow the format: "EKF3: <specific_failure_description>"
     * Examples:
     * - "EKF3: GPS not healthy"
     * - "EKF3: Compass calibration required" 
     * - "EKF3: High GPS velocity error"
     * - "EKF3: Position source not configured"
     * 
     * @param[in] requires_position True if horizontal position estimation capability is required
     *                              (typically true for autonomous flight modes)
     * @param[out] failure_msg Buffer to store detailed failure message if check fails
     * @param[in] failure_msg_len Maximum length of failure message buffer (including null terminator)
     * 
     * @return bool True if all pre-arm checks pass and system is ready for flight,
     *              false if any check fails and vehicle should not be armed
     * 
     * @warning CRITICAL SAFETY FUNCTION - Vehicle must not be armed for autonomous
     * flight if this method returns false. Arming with failed pre-arm checks may
     * result in immediate flight failure, crash, or loss of vehicle control.
     * 
     * @note This method should be called immediately before arming the vehicle.
     * Conditions may change between pre-arm check and actual flight operations.
     * 
     * @see healthy() for continuous health monitoring during flight
     * @see getFilterStatus() for detailed status information
     * @see getGpsStatus() for GPS-specific health information
     * 
     * @example
     * @code
     * char failure_msg[100];
     * if (!ekf.pre_arm_check(true, failure_msg, sizeof(failure_msg))) {
     *     gcs().send_text(MAV_SEVERITY_CRITICAL, "%s", failure_msg);
     *     return false; // Do not arm vehicle
     * }
     * @endcode
     */
    bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const;

    /**
     * @brief Get the index of the currently selected primary core
     * 
     * @details Returns the zero-based index of the EKF3 core currently selected
     * as the primary source for navigation estimates. The primary core is
     * automatically selected based on health metrics, innovation consistency,
     * and error scoring algorithms.
     * 
     * **Primary Core Selection Criteria:**
     * - **Health Status**: Core must pass all health checks
     * - **Innovation Consistency**: Sensor measurements consistent with predictions
     * - **Error Scoring**: Lowest accumulated error score among healthy cores
     * - **Stability**: Consistent performance over time
     * - **Alignment**: Proper attitude and position alignment completion
     * 
     * **Core Selection Algorithm:**
     * 1. All cores are continuously scored based on innovation tests
     * 2. Relative error metrics are computed between cores
     * 3. Primary selection occurs when a core consistently outperforms others
     * 4. Lane switching includes hysteresis to prevent excessive switching
     * 5. Manual override possible through parameter configuration
     * 
     * **Usage Applications:**
     * - Navigation systems query primary core for state estimates
     * - Logging systems identify which core data to record
     * - Diagnostic systems track primary core switching events
     * - Ground control stations display current primary status
     * 
     * @return int8_t Zero-based index of primary core (0 to num_cores-1),
     *                or -1 if no primary core is currently selected
     * 
     * @note Primary core can change during flight based on performance assessment.
     * Applications should check this value regularly if core-specific operations
     * are required.
     * 
     * @see activeCores() for total number of available cores
     * @see checkLaneSwitch() for manual lane switching evaluation
     * @see switchLane() for explicit primary core selection
     * @see getPrimaryCoreIMUIndex() for associated IMU sensor identification
     * @see coreRelativeErrors for inter-core performance comparison
     */
    int8_t getPrimaryCoreIndex(void) const;

    /**
     * @brief Get the IMU index associated with the primary core
     * 
     * @details Returns the IMU sensor index that the current primary EKF3 core
     * is using for inertial measurements. Each core is typically associated with
     * a specific IMU to provide sensor diversity and redundancy.
     * 
     * **IMU-Core Association:**
     * - Each EKF3 core processes data from one designated IMU sensor
     * - IMU assignment is determined by _imuMask parameter during initialization
     * - Primary core IMU provides the inertial reference for navigation
     * - IMU health directly affects associated core performance
     * 
     * **Sensor Redundancy Benefits:**
     * - Multiple IMUs provide backup for sensor failures
     * - Different IMU mounting locations reduce common-mode failures
     * - Cross-core validation detects sensor-specific issues
     * - Automatic failover to backup IMU through core switching
     * 
     * **Applications:**
     * - Sensor health monitoring systems track IMU-specific issues
     * - Vibration analysis correlates with specific IMU mounting
     * - Calibration systems identify which IMU requires attention
     * - Diagnostic logging records IMU-core relationships
     * 
     * @return int8_t Zero-based IMU index used by primary core (0 to max_imus-1),
     *                or -1 if no primary core is currently selected
     * 
     * @note IMU index corresponds to the sensor ordering in the AP_InertialSensor
     * system. Index 0 is the first detected IMU, index 1 is the second, etc.
     * 
     * @see getPrimaryCoreIndex() for primary core identification
     * @see _imuMask parameter for IMU-core assignment configuration
     * @see AP_InertialSensor for IMU sensor management
     * @see activeCores() for total core count
     * 
     * @example
     * @code
     * int8_t primary_core = ekf.getPrimaryCoreIndex();
     * int8_t primary_imu = ekf.getPrimaryCoreIMUIndex();
     * if (primary_core >= 0 && primary_imu >= 0) {
     *     gcs().send_text(MAV_SEVERITY_INFO, "EKF3 Primary: Core %d, IMU %d", 
     *                     primary_core, primary_imu);
     * }
     * @endcode
     */
    int8_t getPrimaryCoreIMUIndex(void) const;

    /**
     * @brief Get North-East position estimate relative to EKF origin
     * 
     * @details Retrieves the latest horizontal position estimate from the primary
     * EKF3 core in the North-East plane. Position is expressed relative to the
     * EKF origin point established during initialization or set via setOriginLLH().
     * 
     * **Position Reference Frame:**
     * - **North**: Positive values indicate movement north of origin
     * - **East**: Positive values indicate movement east of origin  
     * - **Origin**: Reference point typically set to first GPS lock location
     * - **Accuracy**: Depends on GPS, optical flow, or external nav source quality
     * 
     * **Position Source Hierarchy:**
     * 1. **Primary**: Healthy primary core estimate (most accurate)
     * 2. **Secondary**: Best available alternate core if primary unhealthy
     * 3. **Fallback**: Last known good position if all cores degraded
     * 
     * **Quality Assessment:**
     * - Return value indicates estimate quality and usability
     * - True: High-quality estimate suitable for autonomous navigation
     * - False: Degraded estimate, use with caution or switch to manual control
     * 
     * @param[out] posNE Vector2p containing North-East position in meters
     *                   North component in posNE.x, East component in posNE.y
     * 
     * @return bool True if high-quality position estimate is available and safe for flight control,
     *              false if estimate quality is degraded and should not be used for autonomous navigation
     * 
     * @warning FLIGHT SAFETY CRITICAL - Only use returned position for autonomous
     * flight control when this method returns true. False return indicates degraded
     * accuracy that may cause navigation errors or vehicle loss.
     * 
     * @note Position accuracy depends on active sensor sources (GPS, optical flow,
     * external nav). GPS provides absolute accuracy, while optical flow provides
     * relative accuracy that may drift over time.
     * 
     * @see getOriginLLH() to get the reference origin point
     * @see setOriginLLH() to set a custom origin reference
     * @see getPosD() for vertical position component
     * @see getLLH() for absolute lat/lon/height position
     * @see healthy() to verify overall filter health before using estimates
     */
    bool getPosNE(Vector2p &posNE) const;

    /**
     * @brief Get Down position estimate relative to EKF origin
     * 
     * @details Retrieves the latest vertical position estimate from the primary
     * EKF3 core. Position is expressed in the Down direction relative to the
     * EKF origin altitude, following the NED (North-East-Down) convention.
     * 
     * **Vertical Reference Frame:**
     * - **Down Direction**: Positive values indicate movement below origin altitude
     * - **Origin Altitude**: Reference altitude set during initialization
     * - **Height Sources**: GPS altitude, barometer, rangefinder, external nav
     * - **Fusion**: Multiple sensors fused for optimal accuracy and redundancy
     * 
     * **Height Source Priority:**
     * 1. **GPS Altitude**: Absolute altitude reference (when available and healthy)
     * 2. **Barometric Altitude**: Relative altitude with good short-term accuracy
     * 3. **Rangefinder**: Above-ground height for low-altitude operations
     * 4. **External Navigation**: External system altitude estimates
     * 
     * **Accuracy Considerations:**
     * - Barometric altitude affected by weather pressure changes
     * - GPS altitude less accurate than horizontal GPS position
     * - Rangefinder provides ground-relative height, not absolute altitude
     * - Sensor fusion provides optimal accuracy by combining multiple sources
     * 
     * @param[out] posD postype_t containing Down position in meters
     *                  Positive values indicate distance below origin altitude
     * 
     * @return bool True if high-quality altitude estimate is available and safe for flight control,
     *              false if estimate quality is degraded and should not be used for autonomous navigation
     * 
     * @warning FLIGHT SAFETY CRITICAL - Only use returned altitude for autonomous
     * flight control when this method returns true. False return indicates degraded
     * accuracy that may cause altitude control errors or terrain collision.
     * 
     * @note Vertical position accuracy varies with sensor availability and environmental
     * conditions. Monitor innovation variances and filter health for quality assessment.
     * 
     * @see getPosNE() for horizontal position components
     * @see getOriginLLH() to understand altitude reference frame
     * @see getHAGL() for height above ground level
     * @see getPosDownDerivative() for vertical velocity component
     * @see healthy() to verify filter health before using estimates
     */
    bool getPosD(postype_t &posD) const;

    /**
     * @brief Get North-East-Down velocity estimate
     * 
     * @details Retrieves the latest three-dimensional velocity estimate from the
     * primary EKF3 core expressed in the NED (North-East-Down) coordinate frame.
     * Velocity estimates are derived from sensor fusion of IMU, GPS, optical flow,
     * and other available velocity sources.
     * 
     * **Velocity Components:**
     * - **North (vel.x)**: Velocity component in North direction (m/s)
     * - **East (vel.y)**: Velocity component in East direction (m/s)  
     * - **Down (vel.z)**: Velocity component in Down direction (m/s)
     * 
     * **Velocity Sources:**
     * - **IMU Integration**: High-rate velocity from accelerometer integration
     * - **GPS Velocity**: Direct GPS velocity measurements (when available)
     * - **Optical Flow**: Visual velocity estimation from ground features
     * - **External Navigation**: Velocity from external positioning systems
     * - **Sensor Fusion**: Optimal combination of all available sources
     * 
     * **Accuracy Characteristics:**
     * - Short-term accuracy primarily from IMU integration
     * - Long-term accuracy maintained by GPS or external nav corrections
     * - Optical flow provides velocity relative to ground surface
     * - Innovation monitoring ensures measurement consistency
     * 
     * **Applications:**
     * - Flight control velocity feedback loops
     * - Position hold and waypoint navigation
     * - Collision avoidance and obstacle detection
     * - Performance monitoring and flight envelope protection
     * 
     * @param[out] vel Vector3f containing NED velocity components in m/s
     *                 vel.x = North velocity, vel.y = East velocity, vel.z = Down velocity
     * 
     * @note This method always provides the best available velocity estimate.
     * Use healthy() to verify filter quality before relying on velocity for
     * critical flight control operations.
     * 
     * @note Positive Down velocity indicates downward motion (descent).
     * Negative Down velocity indicates upward motion (climb).
     * 
     * @see getAirSpdVec() for airspeed vector estimation
     * @see getPosDownDerivative() for kinematically consistent vertical rate
     * @see getWind() for wind velocity estimation
     * @see healthy() to verify estimate quality
     */
    void getVelNED(Vector3f &vel) const;

    /**
     * @brief Get true airspeed vector estimate in body frame
     * 
     * @details Retrieves the estimated three-dimensional airspeed vector expressed
     * in the vehicle body frame. This represents the velocity of the vehicle
     * relative to the surrounding air mass, accounting for wind effects.
     * 
     * **Airspeed Vector Components:**
     * - **X-axis (vel.x)**: Forward airspeed component (positive = forward)
     * - **Y-axis (vel.y)**: Side airspeed component (positive = right wing down)
     * - **Z-axis (vel.z)**: Vertical airspeed component (positive = nose down)
     * 
     * **Estimation Method:**
     * - Computed from ground velocity estimate minus wind velocity estimate
     * - Wind velocity obtained from EKF3 wind state estimation
     * - Requires valid wind estimation for accurate airspeed calculation
     * - Cross-validated with airspeed sensor measurements when available
     * 
     * **Applications:**
     * - Flight control systems for airspeed regulation
     * - Performance monitoring and flight envelope protection
     * - Stall warning and prevention systems
     * - Aerodynamic control law adaptation
     * 
     * **Availability Conditions:**
     * - Wind estimation must be active and converged
     * - Valid ground velocity estimates required
     * - Sufficient flight dynamics for wind estimation
     * - May be unavailable during initial flight phases
     * 
     * @param[out] vel Vector3f containing body-frame airspeed vector in m/s
     * 
     * @return bool True if airspeed vector estimate is available and reliable,
     *              false if estimate is unavailable or unreliable
     * 
     * @note Airspeed vector accuracy depends on wind estimation quality.
     * Poor wind estimates will result in inaccurate airspeed calculations.
     * 
     * @see getWind() for wind velocity estimate used in calculation
     * @see getVelNED() for ground velocity reference
     * @see getAirSpdHealthData() for airspeed sensor diagnostic information
     */
    bool getAirSpdVec(Vector3f &vel) const;

    /**
     * @brief Get airspeed sensor health and diagnostic data
     * 
     * @details Retrieves diagnostic information about the most recent true airspeed
     * (TAS) sensor measurement processing, including innovation residuals and
     * measurement age for sensor health assessment.
     * 
     * **Diagnostic Parameters:**
     * - **Innovation**: Difference between measured and predicted airspeed (m/s)
     * - **Innovation Variance**: Statistical uncertainty in innovation (m/s)²
     * - **Measurement Age**: Time elapsed since last sensor measurement (ms)
     * 
     * **Innovation Analysis:**
     * - Small innovations indicate consistent sensor measurements
     * - Large innovations suggest sensor errors or model deficiencies
     * - Innovation variance represents expected measurement uncertainty
     * - Normalized innovation (innovation/sqrt(variance)) should be < 5 for healthy sensors
     * 
     * **Health Assessment Guidelines:**
     * - Innovation magnitude should be less than 3-5 m/s for healthy sensor
     * - Measurement age should be less than 500ms for active sensor
     * - Consistent large innovations indicate sensor drift or failure
     * - Sudden innovation jumps may indicate sensor hardware issues
     * 
     * **Troubleshooting Applications:**
     * - Airspeed sensor calibration validation
     * - Fault detection and isolation systems
     * - Sensor replacement decision support
     * - Flight test data analysis
     * 
     * @param[out] innovation Airspeed innovation in m/s (measurement - prediction)
     * @param[out] innovationVariance Innovation variance in (m/s)²
     * @param[out] age_ms Age of last airspeed measurement in milliseconds
     * 
     * @return bool True if diagnostic data is available,
     *              false if no recent airspeed measurements processed
     * 
     * @note Large innovations may indicate airspeed sensor problems, pitot tube
     * blockage, or incorrect sensor calibration parameters.
     * 
     * @see getAirSpdVec() for computed airspeed vector
     * @see _tasInnovGate parameter for innovation acceptance threshold
     */
    bool getAirSpdHealthData(float &innovation, float &innovationVariance, uint32_t &age_ms) const;

    /**
     * @brief Get vertical position derivative (Down velocity)
     * 
     * @details Returns the time derivative of the Down position estimate, providing
     * a kinematically consistent vertical velocity that may differ from the EKF
     * velocity state due to position corrections and error compensation.
     * 
     * **Kinematic Consistency:**
     * - Always mathematically consistent with position estimates
     * - Incorporates position error corrections not reflected in velocity state
     * - Provides smooth vertical rate even during measurement updates
     * - Accounts for reference frame adjustments and origin changes
     * 
     * **Differences from Velocity State:**
     * - EKF velocity state: Direct estimate from sensor fusion
     * - Position derivative: Computed from position changes over time
     * - Position derivative includes effects of position corrections
     * - May show transient differences during measurement updates
     * 
     * **Applications:**
     * - Altitude control systems requiring smooth rate feedback
     * - Vertical speed indicators and flight displays
     * - Barometric altitude rate calculations
     * - Position-based control law implementations
     * 
     * **Sign Convention:**
     * - Positive values indicate downward motion (descent)
     * - Negative values indicate upward motion (climb)
     * - Units in meters per second (m/s)
     * 
     * @return float Vertical position derivative in m/s (positive = descent)
     * 
     * @note This value is always available when position estimates are valid.
     * No additional health checks are required beyond overall filter health.
     * 
     * @see getVelNED() for direct velocity state estimates
     * @see getPosD() for vertical position estimate
     * @see healthy() to verify overall filter health
     */
    float getPosDownDerivative() const;

    /**
     * @brief Get gyroscope bias estimates for specified core instance
     * 
     * @details Retrieves the current gyroscope bias estimates from the specified
     * EKF3 core instance. Gyro biases represent the systematic offset errors
     * in gyroscope measurements that are continuously estimated and compensated
     * by the filter.
     * 
     * **Gyroscope Bias Characteristics:**
     * - **X-axis bias**: Roll rate sensor offset (rad/s)
     * - **Y-axis bias**: Pitch rate sensor offset (rad/s)  
     * - **Z-axis bias**: Yaw rate sensor offset (rad/s)
     * - **Time Variation**: Biases change slowly with temperature and age
     * - **Estimation**: Continuously updated through Kalman filter process
     * 
     * **Bias Estimation Process:**
     * - Estimated through comparison with attitude and velocity changes
     * - Cross-validated with GPS velocity and compass heading changes
     * - Convergence time typically 30-60 seconds after initialization
     * - Quality improves with vehicle maneuvers and sensor diversity
     * 
     * **Applications:**
     * - IMU calibration and health monitoring
     * - Sensor replacement decision support
     * - Performance assessment and maintenance scheduling
     * - Advanced control system compensation
     * 
     * **Instance Selection:**
     * - Valid instance (0 to num_cores-1): Returns specified core bias estimates
     * - Invalid instance (-1 or out of range): Returns primary core estimates
     * - Different cores may have different bias estimates for same IMU
     * 
     * @param[in] instance EKF3 core instance index (0-based), or -1 for primary core
     * @param[out] gyroBias Vector3f containing XYZ gyro bias estimates in rad/s
     * 
     * @note Gyro bias estimates require time to converge after system startup.
     * Large bias values (>0.1 rad/s) may indicate IMU hardware issues requiring attention.
     * 
     * @see getAccelBias() for accelerometer bias estimates
     * @see getPrimaryCoreIndex() to identify primary core instance
     * @see resetGyroBias() to reset bias estimates to zero
     */
    void getGyroBias(int8_t instance, Vector3f &gyroBias) const;

    /**
     * @brief Get accelerometer bias estimates for specified core instance
     * 
     * @details Retrieves the current accelerometer bias estimates from the specified
     * EKF3 core instance. Accelerometer biases represent systematic offset errors
     * in acceleration measurements that are continuously estimated and compensated.
     * 
     * **Accelerometer Bias Characteristics:**
     * - **X-axis bias**: Forward acceleration sensor offset (m/s²)
     * - **Y-axis bias**: Right acceleration sensor offset (m/s²)
     * - **Z-axis bias**: Down acceleration sensor offset (m/s²)
     * - **Gravity Component**: Includes effects of IMU mounting misalignment
     * - **Temperature Effects**: Biases vary with sensor temperature changes
     * 
     * **Bias Estimation Process:**
     * - Estimated through comparison with GPS velocity changes and attitude
     * - Requires vehicle maneuvers for full observability
     * - Convergence time typically 60-120 seconds with adequate excitation
     * - Limited by _accBiasLim parameter to prevent unrealistic estimates
     * 
     * **Physical Interpretation:**
     * - True acceleration = Measured acceleration - Estimated bias
     * - Biases compensate for sensor manufacturing tolerances
     * - Include effects of mounting misalignments and calibration errors
     * - May indicate sensor drift or hardware degradation over time
     * 
     * **Quality Indicators:**
     * - Well-estimated biases improve position and velocity accuracy
     * - Large bias changes may indicate sensor issues or poor calibration
     * - Bias estimates near _accBiasLim may indicate parameter tuning needs
     * - Consistent bias values across cores indicate good estimation
     * 
     * @param[in] instance EKF3 core instance index (0-based), or -1 for primary core
     * @param[out] accelBias Vector3f containing XYZ accelerometer bias estimates in m/s²
     * 
     * @note Accelerometer bias estimation requires adequate vehicle maneuvers.
     * Static operation provides limited observability for bias estimation.
     * 
     * @see getGyroBias() for gyroscope bias estimates
     * @see _accBiasLim parameter for bias magnitude limits
     * @see getPrimaryCoreIndex() to identify primary core instance
     */
    void getAccelBias(int8_t instance, Vector3f &accelBias) const;

    /**
     * @brief Get the active sensor source set index
     * 
     * @details Returns the index of the currently active sensor source set being
     * used for position, velocity, and yaw estimation. Source sets allow switching
     * between different sensor configurations for various flight modes or conditions.
     * 
     * **Source Set Configuration:**
     * - **Set 0 (Primary)**: Default sensor configuration for normal operations
     * - **Set 1 (Secondary)**: Alternative sensor set for backup or special modes
     * - **Set 2 (Tertiary)**: Third sensor configuration for specialized applications
     * 
     * **Source Set Components:**
     * Each source set defines:
     * - Position source (GPS, Beacon, OptFlow, ExtNav, etc.)
     * - Velocity source (GPS, OptFlow, ExtNav, etc.)
     * - Altitude source (Baro, GPS, RangeFinder, ExtNav, etc.)
     * - Yaw source (Compass, GPS, ExtNav, GSF, etc.)
     * 
     * **Automatic Source Selection:**
     * - Source sets can switch automatically based on availability
     * - Failover occurs when primary sources become unavailable
     * - Manual selection possible through parameter or command interface
     * - Per-core source selection available with SRC_PER_CORE option
     * 
     * @return uint8_t Active source set index (0=Primary, 1=Secondary, 2=Tertiary)
     * 
     * @note Source set selection affects all cores unless SRC_PER_CORE option is enabled,
     * in which case each core may use a different source set.
     * 
     * @see setPosVelYawSourceSet() to manually select source set
     * @see AP_NavEKF_Source for detailed source configuration options
     * @see SourceOptions::SRC_PER_CORE for per-core source selection
     */
    uint8_t get_active_source_set() const;

    /**
     * @brief Reset gyroscope bias estimates to zero
     * 
     * @details Forces all gyroscope bias estimates in all active EKF3 cores to zero
     * and reinitializes the bias estimation process. This operation is typically
     * used when gyro bias estimates have become corrupted or when starting fresh
     * bias estimation after sensor replacement.
     * 
     * **Reset Process:**
     * 1. **Bias Clearing**: Sets X, Y, Z gyro bias states to zero in all cores
     * 2. **Covariance Reset**: Reinitializes bias state covariances to default values
     * 3. **Estimation Restart**: Restarts bias estimation process from clean state
     * 4. **Cross-Core Sync**: Ensures consistent bias reset across all cores
     * 
     * **When to Use:**
     * - After IMU sensor replacement or recalibration
     * - When bias estimates appear corrupted or unrealistic
     * - Following major vehicle configuration changes
     * - As part of factory reset or maintenance procedures
     * - When bias values exceed reasonable physical limits
     * 
     * **Post-Reset Behavior:**
     * - Bias estimation restarts with increased uncertainty
     * - Convergence time increases until new biases are learned
     * - Flight performance may be temporarily degraded
     * - Vehicle maneuvers help accelerate bias convergence
     * 
     * **Safety Considerations:**
     * - Avoid reset during critical flight phases
     * - Allow sufficient time for bias re-convergence before autonomous operations
     * - Monitor filter health and innovation consistency after reset
     * - Consider performing reset only when vehicle is on ground
     * 
     * @warning Resetting gyro biases will temporarily degrade attitude estimation
     * accuracy until new bias values are learned. Avoid during flight unless
     * absolutely necessary for filter recovery.
     * 
     * @note This operation affects all active EKF3 cores simultaneously.
     * Individual core bias reset is not supported through this interface.
     * 
     * @see getGyroBias() to monitor bias values after reset
     * @see _gyroBiasProcessNoise parameter controlling bias estimation rate
     */
    void resetGyroBias(void);

    /**
     * @brief Reset barometric height datum to current altitude
     * 
     * @details Resets the barometric altitude reference so that the current height
     * reads zero, while adjusting the EKF origin height to maintain consistent
     * absolute altitude references. This operation is commonly used for takeoff
     * altitude reset and altitude reference standardization.
     * 
     * **Reset Process:**
     * 1. **Current Height Capture**: Records current barometric and EKF height values
     * 2. **Baro Zero Reset**: Adjusts barometer to read zero at current altitude
     * 3. **EKF Height Reset**: Sets EKF Down position state to zero
     * 4. **Origin Adjustment**: Modifies EKF origin height to maintain absolute reference
     * 5. **Covariance Update**: Adjusts height state uncertainties appropriately
     * 
     * **Height Reference Consistency:**
     * - Absolute altitude = EKF height + Origin height (maintained constant)
     * - Local height reference reset to zero at current position
     * - GPS and other absolute height sources remain unaffected
     * - Relative altitude operations benefit from clean zero reference
     * 
     * **Operational Use Cases:**
     * - Takeoff altitude reset for relative altitude operations
     * - Landing site altitude reference establishment
     * - Altitude hold mode initialization at current height
     * - Barometric drift compensation after long ground operations
     * 
     * **Limitation Conditions:**
     * - Range finder primary height source: Reset not performed (returns false)
     * - GPS primary height source: May perform limited reset depending on configuration
     * - External navigation height: Reset behavior depends on source configuration
     * - Filter unhealthy state: Reset may be rejected for safety
     * 
     * **Applications:**
     * - Takeoff procedures requiring zero-altitude reference
     * - Relative altitude flight modes (follow-me, terrain following)
     * - Altitude hold initiation at arbitrary heights
     * - Barometric drift compensation procedures
     * 
     * @return bool True if height datum reset was successfully performed,
     *              false if reset was not performed due to configuration or safety constraints
     * 
     * @note Reset is not performed when using rangefinder as primary height source
     * to preserve ground-relative altitude reference integrity.
     * 
     * @see getOriginLLH() to check current origin altitude after reset
     * @see setOriginLLH() for manual origin altitude specification
     * @see getPosD() to verify height reset to zero
     * @see _useRngSwHgt parameter controlling rangefinder height usage
     */
    bool resetHeightDatum(void);

    /**
     * @brief Get EKF control limits imposed by optical flow sensor
     * 
     * @details Retrieves velocity and control gain limits that should be applied
     * when using optical flow for navigation to maintain measurement quality and
     * prevent optical flow sensor saturation or loss of tracking.
     * 
     * **Optical Flow Limitations:**
     * - **Speed Limitation**: Maximum ground speed for reliable flow measurement
     * - **Height Dependency**: Flow measurement quality decreases with altitude
     * - **Gain Scaling**: Navigation gains require adjustment for height-dependent noise
     * - **Feature Tracking**: Requires sufficient ground texture and lighting
     * 
     * **Control Limit Applications:**
     * - **Speed Limiting**: Constrains horizontal velocity commands to prevent flow saturation
     * - **Gain Adaptation**: Adjusts control loop gains based on measurement noise
     * - **Height Restrictions**: May limit maximum operating altitude for flow-based navigation
     * - **Performance Optimization**: Maintains optimal flow measurement conditions
     * 
     * **Height-Dependent Effects:**
     * - Higher altitude increases flow measurement noise
     * - Reduced effective resolution at greater heights
     * - Requires lower navigation gains to maintain stability
     * - May necessitate transition to GPS-based navigation above threshold
     * 
     * **Gain Scaler Usage:**
     * ```
     * adjusted_gain = nominal_gain * ekfNavVelGainScaler
     * ```
     * - Values < 1.0 indicate reduced gains required
     * - Values = 1.0 indicate no gain adjustment needed
     * - Compensates for increased velocity noise with height
     * 
     * @param[out] ekfGndSpdLimit Maximum recommended ground speed in m/s for optical flow operation
     * @param[out] ekfNavVelGainScaler Scaling factor for navigation velocity gains (0.0 to 1.0)
     * 
     * @note These limits are only relevant when optical flow is active as a navigation source.
     * GPS-based navigation does not require these limitations.
     * 
     * @see writeOptFlowMeas() for optical flow data input
     * @see _maxFlowRate parameter for flow rate limitations
     * @see _flowUse parameter for optical flow usage configuration
     */
    void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const;

    /**
     * @brief Get wind velocity estimate in NED frame
     * 
     * @details Retrieves the current wind velocity estimate expressed in the
     * North-East-Down coordinate frame. Wind estimation is performed when sufficient
     * vehicle dynamics and multiple velocity references are available for observability.
     * 
     * **Wind Estimation Process:**
     * - **Airspeed Integration**: Uses airspeed measurements when available
     * - **Ground Track Analysis**: Compares GPS velocity with expected airspeed vector
     * - **Maneuver Dependency**: Requires turns and speed changes for full observability
     * - **Convergence Time**: Typically 60-120 seconds with adequate flight dynamics
     * 
     * **Wind Vector Components:**
     * - **North (wind.x)**: Wind velocity in North direction (m/s)
     * - **East (wind.y)**: Wind velocity in East direction (m/s)
     * - **Down (wind.z)**: Vertical wind velocity (typically small, may be zero)
     * 
     * **Sign Convention:**
     * - Positive values indicate air moving in positive axis direction
     * - North wind (wind.x > 0): Air moving from south to north
     * - East wind (wind.y > 0): Air moving from west to east  
     * - Down wind (wind.z > 0): Air moving downward (downdraft)
     * 
     * **Applications:**
     * - True airspeed calculation for flight control
     * - Wind compensation in navigation algorithms
     * - Performance optimization and flight planning
     * - Weather monitoring and reporting systems
     * 
     * **Estimation Quality Factors:**
     * - Vehicle maneuvers improve wind estimation accuracy
     * - Airspeed sensor availability enhances observability
     * - GPS velocity quality affects wind estimation quality
     * - Static flight provides limited wind observability
     * 
     * @param[out] wind Vector3f containing NED wind velocity in m/s
     * 
     * @return bool True if wind state estimation is active and converged,
     *              false if wind estimation is not available or unreliable
     * 
     * @note Wind estimation requires adequate vehicle maneuvers and multiple
     * velocity sources (GPS + airspeed, or GPS + optical flow) for observability.
     * 
     * @see getAirSpdVec() for computed airspeed using wind estimates
     * @see _windVelProcessNoise parameter for wind estimation tuning
     */
    bool getWind(Vector3f &wind) const;

    /**
     * @brief Get Earth magnetic field estimate in NED frame
     * 
     * @details Retrieves the estimated Earth magnetic field vector expressed in
     * the North-East-Down coordinate frame. This represents the local magnetic
     * field at the vehicle's current location, including both main field and
     * local magnetic anomalies.
     * 
     * **Earth Magnetic Field Components:**
     * - **North (magNED.x)**: Magnetic field component pointing magnetic north
     * - **East (magNED.y)**: Magnetic field component pointing magnetic east
     * - **Down (magNED.z)**: Magnetic field component pointing down (magnetic inclination)
     * 
     * **Field Estimation Process:**
     * - Estimated through compass measurements and vehicle attitude changes
     * - Compared with World Magnetic Model (WMM) predictions when available
     * - Compensates for local magnetic anomalies and variations
     * - Continuously updated during flight operations
     * 
     * **Units and Scaling:**
     * - Values in "measurement units / 1000" (typically milligauss / 1000)  
     * - Total field magnitude typically 25-65 units depending on latitude
     * - Inclination varies from horizontal at equator to vertical at poles
     * - Declination represents difference between magnetic and true north
     * 
     * **Applications:**
     * - Compass calibration and validation
     * - Magnetic declination computation
     * - Navigation system magnetic reference
     * - Magnetic anomaly detection and mapping
     * 
     * **Quality Indicators:**
     * - Field magnitude should match expected values for location
     * - Stable estimates indicate good compass calibration
     * - Large variations may indicate magnetic interference
     * - Comparison with WMM model helps validate estimates
     * 
     * @param[out] magNED Vector3f containing NED magnetic field in measurement units / 1000
     * 
     * @note Magnetic field estimates require proper compass calibration and
     * sufficient vehicle maneuvers for accurate estimation.
     * 
     * @see getMagXYZ() for body-frame magnetic field estimates
     * @see _magEarthProcessNoise parameter for field estimation tuning
     * @see _mag_ef_limit parameter for field variation limits
     */
    void getMagNED(Vector3f &magNED) const;

    /**
     * @brief Get body magnetic field estimate in body frame
     * 
     * @details Retrieves the estimated magnetic field disturbance vector in the
     * vehicle body frame. This represents magnetic field offsets and distortions
     * caused by the vehicle's own magnetic field sources (motors, batteries, metal structure).
     * 
     * **Body Magnetic Field Sources:**
     * - **Hard Iron Effects**: Permanent magnetic disturbances from magnetized materials
     * - **Soft Iron Effects**: Induced magnetic fields from metal structures
     * - **Current-Dependent Fields**: Magnetic fields from power cables and motors
     * - **Dynamic Effects**: Field changes due to servo movements and system states
     * 
     * **Body Frame Components:**
     * - **X-axis (magXYZ.x)**: Forward body magnetic field component
     * - **Y-axis (magXYZ.y)**: Right body magnetic field component
     * - **Z-axis (magXYZ.z)**: Down body magnetic field component
     * 
     * **Estimation Process:**
     * - Estimated through compass measurements during vehicle maneuvers
     * - Separates vehicle-induced fields from Earth's magnetic field
     * - Continuously updated to track changing magnetic environment
     * - Validated against expected field magnitudes and patterns
     * 
     * **Applications:**
     * - Compass calibration assessment and validation
     * - Magnetic interference source identification  
     * - Vehicle magnetic signature characterization
     * - Compass compensation algorithm tuning
     * 
     * **Diagnostic Applications:**
     * - Large body field values indicate magnetic interference
     * - Changing body field values suggest magnetic environment changes
     * - Comparison between cores helps identify sensor-specific issues
     * - Trend analysis helps predict compass calibration needs
     * 
     * @param[out] magXYZ Vector3f containing body-frame magnetic field in measurement units / 1000
     * 
     * @note Body magnetic field estimates help identify magnetic interference
     * sources and assess compass calibration quality. Large values may indicate
     * need for compass recalibration or magnetic interference mitigation.
     * 
     * @see getMagNED() for Earth magnetic field estimates
     * @see _magBodyProcessNoise parameter for body field estimation tuning
     * @see getMagOffsets() for compass offset information
     */
    void getMagXYZ(Vector3f &magXYZ) const;

    /**
     * @brief Get the active airspeed sensor index
     * 
     * @details Returns the index of the airspeed sensor currently being used
     * by the EKF3 for true airspeed measurements. The active sensor is selected
     * based on health status, calibration quality, and availability.
     * 
     * **Airspeed Sensor Selection:**
     * - **Primary Selection**: Healthiest sensor with best calibration
     * - **Automatic Failover**: Switches to backup sensor on primary failure
     * - **Health Monitoring**: Continuous assessment of sensor performance
     * - **Innovation Testing**: Validates sensor measurements against predictions
     * 
     * **Sensor Health Criteria:**
     * - Measurement consistency with predicted airspeed
     * - Absence of stuck or erratic readings
     * - Proper sensor initialization and calibration
     * - Innovation residuals within acceptable limits
     * 
     * **Applications:**
     * - Sensor health monitoring and diagnostic systems
     * - Airspeed calibration and validation procedures
     * - Ground control station sensor status displays
     * - Maintenance planning and sensor replacement scheduling
     * 
     * @return uint8_t Zero-based index of active airspeed sensor,
     *                 or appropriate value if no airspeed sensor is active
     * 
     * @note Airspeed sensor index corresponds to the sensor ordering in the
     * AP_Airspeed sensor management system.
     * 
     * @see getAirSpdHealthData() for detailed sensor health information
     * @see AP_Airspeed for airspeed sensor management system
     */
    uint8_t getActiveAirspeed() const;

    /**
     * @brief Get estimated magnetometer offsets for specified compass
     * 
     * @details Retrieves the current hard-iron offset estimates for the specified
     * magnetometer sensor. These offsets represent the constant magnetic field
     * bias that must be subtracted from raw compass measurements to obtain
     * accurate magnetic field readings.
     * 
     * **Hard-Iron Offset Sources:**
     * - **Vehicle Magnetism**: Permanent magnetic fields from magnetized materials
     * - **Electronic Components**: Magnetic fields from motors, batteries, wiring
     * - **Structural Effects**: Magnetic disturbances from metal airframe components
     * - **Installation Effects**: Local magnetic environment at compass mounting location
     * 
     * **Offset Estimation Process:**
     * - Estimated during compass calibration procedures
     * - Continuously refined during flight operations  
     * - Validated through cross-core comparison and innovation testing
     * - Updated based on changing magnetic environment
     * 
     * **Offset Components:**
     * - **X-offset**: Hard-iron bias in compass X-axis direction
     * - **Y-offset**: Hard-iron bias in compass Y-axis direction
     * - **Z-offset**: Hard-iron bias in compass Z-axis direction
     * 
     * **Quality Assessment:**
     * - Valid offsets indicate successful compass calibration
     * - Large offset changes suggest magnetic environment changes
     * - Inconsistent offsets across cores may indicate calibration issues
     * - Offset stability indicates good magnetic environment control
     * 
     * **Diagnostic Applications:**
     * - Compass calibration quality assessment
     * - Magnetic interference source identification
     * - Compass replacement decision support
     * - Vehicle magnetic signature analysis
     * 
     * @param[in] mag_idx Magnetometer index (0-based sensor identifier)
     * @param[out] magOffsets Vector3f containing XYZ hard-iron offsets in measurement units / 1000
     * 
     * @return bool True if magnetometer offsets are available and valid for specified sensor,
     *              false if sensor index is invalid or offsets are not available
     * 
     * @note Offset validity depends on compass calibration completion and
     * sensor health status. Invalid offsets indicate calibration required.
     * 
     * @see getMagXYZ() for body-frame magnetic field estimates
     * @see getMagNED() for Earth magnetic field reference
     * @see _magCal parameter for compass calibration configuration
     */
    bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const;

    /**
     * @brief Get current position in WGS-84 coordinates
     * 
     * @details Retrieves the latest position estimate expressed as latitude,
     * longitude, and height in the WGS-84 geodetic coordinate system. This method
     * provides the absolute global position of the vehicle for navigation applications.
     * 
     * **Position Source Priority:**
     * 1. **EKF Estimate**: High-quality filtered position from sensor fusion
     * 2. **Raw GPS**: Direct GPS measurement when EKF estimate unavailable
     * 3. **Last Known**: Previous valid position if current estimates unreliable
     * 
     * **Coordinate System:**
     * - **Latitude**: North-south position in decimal degrees (positive = north)
     * - **Longitude**: East-west position in decimal degrees (positive = east)
     * - **Height**: Altitude above WGS-84 ellipsoid in centimeters
     * 
     * **Position Quality:**
     * - Return value indicates data availability only
     * - Use getFilterStatus() for detailed quality assessment
     * - healthy() method indicates flight control suitability
     * - Innovation monitoring provides accuracy validation
     * 
     * **Height Reference:**
     * - WGS-84 ellipsoid height (not mean sea level)
     * - May differ from barometric or GPS altitudes
     * - Consistent with EKF origin reference system
     * - Accounts for local geoid variations when available
     * 
     * **Applications:**
     * - Global navigation and waypoint following
     * - Position reporting to ground control stations
     * - Geofencing and boundary monitoring
     * - Mission planning and execution systems
     * 
     * @param[out] loc Location object containing WGS-84 latitude, longitude, and height
     * 
     * @return bool True if position data is available (either calculated or raw measurement),
     *              false if no position information is available
     * 
     * @warning Position availability does not guarantee accuracy or flight control suitability.
     * Always use getFilterStatus() and healthy() to assess position quality before using
     * for autonomous navigation or flight control.
     * 
     * @note Height values are in centimeters above WGS-84 ellipsoid. Convert to
     * meters by dividing by 100. Use Location methods for coordinate conversions.
     * 
     * @see getFilterStatus() for detailed position quality assessment
     * @see healthy() to verify suitability for flight control use
     * @see getPosNE() for local NED position relative to origin
     * @see getOriginLLH() for reference origin coordinates
     */
    bool getLLH(Location &loc) const;

    /**
     * @brief Get the EKF origin coordinates in WGS-84
     * 
     * @details Retrieves the latitude, longitude, and height of the NED coordinate
     * system origin used by the EKF3 for local navigation calculations. All NED
     * position estimates are expressed relative to this origin point.
     * 
     * **Origin Establishment:**
     * - **Automatic**: Typically set to first valid GPS position during initialization
     * - **Manual**: Can be set explicitly using setOriginLLH() when appropriate
     * - **Persistent**: Remains fixed during flight operations for navigation consistency
     * - **Shared**: Common origin used across all EKF3 cores for consistency
     * 
     * **Origin Applications:**
     * - **Local Navigation**: Reference point for NED position calculations
     * - **Coordinate Conversion**: Transform between global and local coordinates
     * - **Mission Planning**: Base reference for relative waypoint navigation
     * - **Display Systems**: Reference for local position displays and maps
     * 
     * **Origin Stability:**
     * - Fixed during armed/flight operations to prevent navigation discontinuities
     * - May be updated during ground operations with proper safeguards
     * - Consistent across system restarts when stored in parameters
     * - Validated against reasonable geographic coordinate ranges
     * 
     * **Coordinate System Relationship:**
     * ```
     * Global Position = Origin Position + NED Offset
     * NED Offset = Local Position from getPosNE(), getPosD()
     * ```
     * 
     * **Height Reference:**
     * - Origin height typically set to initial GPS altitude
     * - May be adjusted by resetHeightDatum() operations
     * - Provides consistent altitude reference for local navigation
     * - Accounts for takeoff location altitude in mission planning
     * 
     * @param[out] loc Location object containing origin WGS-84 coordinates
     * 
     * @return bool True if origin has been set and coordinates are available,
     *              false if origin has not been established
     * 
     * @note Origin coordinates are essential for converting between global
     * (lat/lon/alt) and local (NED) coordinate systems used in navigation.
     * 
     * @see setOriginLLH() to manually set origin coordinates
     * @see getPosNE() for NED position relative to this origin
     * @see getPosD() for vertical position relative to origin
     * @see resetHeightDatum() for origin height adjustments
     */
    bool getOriginLLH(Location &loc) const;

    /**
     * @brief Set the EKF origin coordinates in WGS-84
     * 
     * @details Establishes the latitude, longitude, and height of the NED coordinate
     * system origin for EKF3 local navigation calculations. This origin serves as
     * the reference point for all subsequent NED position estimates.
     * 
     * **Origin Setting Requirements:**
     * - **Ground Operations Only**: Cannot be set when vehicle is armed or in flight mode
     * - **Valid Coordinates**: Latitude/longitude must be within reasonable Earth bounds
     * - **Height Validation**: Altitude must be within acceptable range for location
     * - **Filter State**: EKF must be in appropriate state to accept origin changes
     * 
     * **Safety Restrictions:**
     * - Rejected during armed state to prevent navigation discontinuities
     * - Rejected during active flight operations for safety
     * - Requires filter reset or reinitialization after origin change
     * - May require sensor alignment restart after significant origin changes
     * 
     * **Use Cases:**
     * - **Predetermined Origins**: Setting known reference points for specific operations
     * - **Survey Operations**: Establishing consistent reference for mapping missions
     * - **Multi-Session Operations**: Restoring previous origin for mission continuity
     * - **Simulation Testing**: Setting specific test locations for validation
     * 
     * **Origin Change Effects:**
     * - All existing NED position estimates become invalid relative to new origin
     * - Position discontinuity occurs requiring navigation system adaptation
     * - May trigger filter reinitialization or alignment procedures
     * - Affects relationship between local and global coordinate systems
     * 
     * **Coordinate Validation:**
     * - Latitude: -90° to +90° (decimal degrees)
     * - Longitude: -180° to +180° (decimal degrees)  
     * - Height: Reasonable altitude for Earth surface operations
     * - Coordinate precision: Sufficient for navigation requirements
     * 
     * @param[in] loc Location object containing desired origin WGS-84 coordinates
     * 
     * @return bool True if origin was successfully set,
     *              false if request was rejected due to safety or validity constraints
     * 
     * @warning Setting origin during flight operations is prohibited for safety.
     * Origin changes create navigation discontinuities requiring careful handling.
     * 
     * @note Origin setting is typically performed once during system initialization.
     * Frequent origin changes are not recommended for normal operations.
     * 
     * @see getOriginLLH() to retrieve current origin coordinates
     * @see getPosNE() for position relative to origin after setting
     * @see resetHeightDatum() for altitude reference adjustments
     */
    bool setOriginLLH(const Location &loc);

    /**
     * @brief Set horizontal position states from WGS-84 coordinates
     * 
     * @details Directly sets the EKF3 North-East position states and their
     * associated uncertainties from a provided WGS-84 location. This method
     * is used for position initialization or position reset from external
     * position sources with known accuracy.
     * 
     * **Position Setting Process:**
     * 1. **Coordinate Conversion**: Converts WGS-84 lat/lon to NED relative to origin
     * 2. **State Update**: Directly sets North and East position states
     * 3. **Covariance Update**: Sets position uncertainties based on provided error
     * 4. **Timestamp Association**: Associates position with measurement time
     * 5. **Validation**: Verifies position is within reasonable bounds
     * 
     * **Use Cases:**
     * - **External Position Sources**: Integrating high-accuracy position from external systems
     * - **Position Reset**: Correcting position after GPS outages or errors
     * - **Initialization**: Setting initial position from known location
     * - **Survey Operations**: Positioning at precisely known survey points
     * 
     * **Position Error Specification:**
     * - Represents 1-sigma (68% confidence) position uncertainty
     * - Applied equally to North and East position components
     * - Used to set appropriate covariance matrix values
     * - Should reflect true position accuracy to maintain filter health
     * 
     * **Timing Considerations:**
     * - Timestamp should include all measurement delays and processing time
     * - Old measurements may be rejected based on maximum delay thresholds
     * - Future timestamps are invalid and will cause rejection
     * - Timestamp accuracy affects position-velocity correlation
     * 
     * **Altitude Handling:**
     * - Altitude component of location is ignored by this method
     * - Use separate altitude setting methods for vertical position updates
     * - Maintains independence between horizontal and vertical position sources
     * - Prevents unintended altitude jumps from horizontal position updates
     * 
     * @param[in] loc Location object containing WGS-84 latitude and longitude
     *                (altitude component is not used)
     * @param[in] posErr Position uncertainty in meters (1-sigma horizontal error)
     * @param[in] timestamp_ms System timestamp when position was measured (milliseconds)
     * 
     * @return bool True if position was successfully set,
     *              false if position was rejected due to validation failure
     * 
     * @warning Large position jumps may cause filter instability. Ensure
     * position accuracy is realistic and measurement timing is correct.
     * 
     * @note This method affects only horizontal position states. Use appropriate
     * altitude setting methods for complete 3D position updates.
     * 
     * @see setOriginLLH() to establish coordinate system origin
     * @see writeExtNavData() for complete 6DOF external navigation data
     * @see getPosNE() to retrieve current position estimates
     */
    bool setLatLng(const Location &loc, float posErr, uint32_t timestamp_ms);

    /**
     * @brief Get estimated height above ground level
     * 
     * @details Retrieves the current estimate of vehicle height above the local
     * ground surface. This measurement is derived from rangefinder sensors,
     * terrain databases, or ground height estimation algorithms.
     * 
     * **Height Above Ground Sources:**
     * - **Rangefinder/Lidar**: Direct measurement to ground surface below vehicle
     * - **Terrain Database**: Ground elevation from stored terrain maps
     * - **Ground Estimation**: Learned ground height from sensor measurements
     * - **Sensor Fusion**: Combination of multiple ground reference sources
     * 
     * **Ground Height Estimation:**
     * - Continuously updated based on rangefinder measurements
     * - Compensates for terrain variations and obstacles
     * - Filtered to remove noise and spurious readings
     * - Validated against other altitude sources for consistency
     * 
     * **Applications:**
     * - **Terrain Following**: Maintaining constant height above ground
     * - **Obstacle Avoidance**: Ground clearance monitoring and alerts
     * - **Landing Systems**: Precision approach and touchdown guidance
     * - **Agricultural Operations**: Consistent spray height maintenance
     * - **Survey Applications**: Ground-relative positioning for mapping
     * 
     * **Accuracy Factors:**
     * - Rangefinder sensor quality and calibration
     * - Ground surface characteristics (texture, slope, vegetation)
     * - Environmental conditions (dust, fog, lighting)
     * - Sensor mounting and beam pattern considerations
     * 
     * **Availability Conditions:**
     * - Requires active rangefinder or terrain database
     * - Ground height estimation must be enabled and converged
     * - Sensor measurements must be within valid range limits
     * - Filter health checks must pass for ground height reliability
     * 
     * @param[out] HAGL Height above ground level in meters
     *                  Positive values indicate height above estimated ground
     * 
     * @return bool True if height above ground estimate is available and reliable,
     *              false if ground height estimation is not active or unreliable
     * 
     * @note HAGL accuracy depends on rangefinder quality and ground surface
     * characteristics. Use return value to verify estimate availability.
     * 
     * @see _rngNoise parameter for rangefinder measurement noise configuration
     * @see _useRngSwHgt parameter for rangefinder altitude usage
     * @see getPosD() for height relative to EKF origin
     */
    bool getHAGL(float &HAGL) const;

    /**
     * @brief Get vehicle attitude in Euler angles
     * 
     * @details Retrieves the current vehicle attitude estimate expressed as
     * Euler angles in the standard aerospace sequence (roll, pitch, yaw).
     * Angles are provided in radians following right-hand rule conventions.
     * 
     * **Euler Angle Definitions:**
     * - **Roll (eulers.x)**: Rotation about body X-axis (right wing down positive)
     * - **Pitch (eulers.y)**: Rotation about body Y-axis (nose up positive)
     * - **Yaw (eulers.z)**: Rotation about body Z-axis (nose right positive)
     * 
     * **Angle Ranges and Conventions:**
     * - **Roll**: -π to +π radians (-180° to +180°)
     * - **Pitch**: -π/2 to +π/2 radians (-90° to +90°)
     * - **Yaw**: -π to +π radians (-180° to +180°, North = 0°)
     * - **Reference Frame**: NED (North-East-Down) inertial frame
     * 
     * **Singularity Considerations:**
     * - Gimbal lock occurs at pitch = ±90° (vertical attitude)
     * - Roll and yaw become undefined at extreme pitch angles
     * - Use quaternion representation for singularity-free attitude
     * - Euler angles suitable for most normal flight attitudes
     * 
     * **Applications:**
     * - **Flight Control**: Attitude feedback for stabilization loops
     * - **Navigation Display**: Pilot attitude reference and artificial horizon
     * - **Data Logging**: Human-readable attitude recording
     * - **Mission Planning**: Attitude constraints and requirements
     * 
     * **Accuracy and Health:**
     * - Attitude accuracy depends on IMU calibration and filter health
     * - Compass calibration affects yaw accuracy significantly
     * - GPS velocity aiding improves yaw observability in flight
     * - Use healthy() to verify attitude estimate reliability
     * 
     * @param[out] eulers Vector3f containing roll, pitch, yaw angles in radians
     *                    eulers.x = roll, eulers.y = pitch, eulers.z = yaw
     * 
     * @note For applications requiring singularity-free attitude representation,
     * use getQuaternion() or getQuaternionBodyToNED() instead.
     * 
     * @see getQuaternion() for quaternion attitude representation
     * @see getRotationBodyToNED() for direction cosine matrix
     * @see healthy() to verify attitude estimate quality
     */
    void getEulerAngles(Vector3f &eulers) const;

    /**
     * @brief Get rotation matrix from body to NED frame
     * 
     * @details Retrieves the direction cosine matrix (DCM) that transforms
     * vectors from the vehicle body frame to the North-East-Down inertial
     * frame. This 3x3 orthogonal matrix represents the vehicle's attitude.
     * 
     * **Matrix Structure:**
     * ```
     * [mat] = [R11  R12  R13]   Body to NED transformation
     *         [R21  R22  R23]   
     *         [R31  R32  R33]
     * ```
     * 
     * **Transformation Usage:**
     * ```
     * Vector_NED = mat * Vector_Body
     * ```
     * - Transforms body-frame vectors to NED-frame vectors
     * - Preserves vector magnitudes (orthogonal transformation)
     * - Suitable for sensor measurements and force/torque vectors
     * 
     * **Matrix Properties:**
     * - **Orthogonal**: mat^T * mat = Identity matrix
     * - **Determinant**: det(mat) = +1 (proper rotation)
     * - **Inverse**: mat^T = mat^-1 (transpose equals inverse)
     * - **Singularity-Free**: No gimbal lock issues unlike Euler angles
     * 
     * **Applications:**
     * - **Sensor Transformation**: Converting body-frame measurements to NED
     * - **Control Systems**: Attitude-dependent gain scheduling
     * - **Navigation Algorithms**: Vector rotations for sensor fusion
     * - **Simulation Systems**: Attitude representation for dynamics
     * 
     * **Accuracy Considerations:**
     * - Matrix orthogonality maintained by quaternion normalization
     * - Accuracy depends on underlying attitude estimation quality
     * - Numerical precision preserved through quaternion operations
     * - Suitable for high-accuracy transformation requirements
     * 
     * @param[out] mat Matrix3f containing 3x3 body-to-NED rotation matrix
     *                 Matrix transforms body vectors to NED vectors
     * 
     * @note Direction cosine matrix provides numerically stable and singularity-free
     * attitude representation suitable for computational applications.
     * 
     * @see getQuaternionBodyToNED() for quaternion representation
     * @see getEulerAngles() for Euler angle representation
     * @see Matrix3f class for matrix operations and methods
     */
    void getRotationBodyToNED(Matrix3f &mat) const;

    /**
     * @brief Get body-to-NED rotation quaternion for specified core
     * 
     * @details Retrieves the unit quaternion representing the rotation from
     * vehicle body frame to North-East-Down inertial frame from the specified
     * EKF3 core instance. Quaternions provide singularity-free attitude representation.
     * 
     * **Quaternion Representation:**
     * - **Scalar Part (quat.q1)**: Real component of quaternion
     * - **Vector Part (quat.q2, quat.q3, quat.q4)**: Imaginary components (i, j, k)
     * - **Unit Constraint**: |quat| = 1 (normalized quaternion)
     * - **Sign Convention**: Positive rotation about axis follows right-hand rule
     * 
     * **Rotation Properties:**
     * - **Singularity-Free**: No gimbal lock at any attitude
     * - **Efficient Computation**: Compact representation for rotations
     * - **Interpolation**: Smooth interpolation between attitudes (SLERP)
     * - **Composition**: Quaternion multiplication for rotation sequences
     * 
     * **Core Instance Selection:**
     * - **Valid Instance (0 to num_cores-1)**: Returns quaternion from specified core
     * - **Out of Range Instance**: Behavior depends on implementation (may return primary)
     * - **Core Comparison**: Different cores may have slightly different quaternions
     * - **Primary Core**: Use getPrimaryCoreIndex() to identify primary
     * 
     * **Applications:**
     * - **Attitude Control**: Quaternion-based control algorithms
     * - **Computer Graphics**: 3D visualization and animation
     * - **Sensor Fusion**: Attitude estimation without singularities
     * - **Path Planning**: Smooth attitude trajectory generation
     * 
     * **Mathematical Operations:**
     * ```cpp
     * // Rotate vector from body to NED frame
     * Vector3f ned_vector = quat.rotate(body_vector);
     * 
     * // Convert to Euler angles
     * Vector3f euler = quat.to_euler();
     * ```
     * 
     * @param[in] instance EKF3 core instance index (0-based)
     * @param[out] quat Quaternion representing body-to-NED rotation
     * 
     * @note Quaternions provide the most computationally efficient and
     * numerically stable attitude representation for most applications.
     * 
     * @see getQuaternion() for primary core quaternion
     * @see getRotationBodyToNED() for direction cosine matrix
     * @see Quaternion class for quaternion operations
     * @see getPrimaryCoreIndex() to identify primary core
     */
    void getQuaternionBodyToNED(int8_t instance, Quaternion &quat) const;

    /**
     * @brief Get primary core attitude quaternion (NED to body frame)
     * 
     * @details Retrieves the unit quaternion representing the rotation from
     * North-East-Down inertial frame to vehicle body frame from the primary
     * EKF3 core. This is the inverse rotation of getQuaternionBodyToNED().
     * 
     * **Quaternion Direction:**
     * - **NED to Body**: Transforms NED-frame vectors to body-frame vectors
     * - **Inverse Rotation**: Opposite direction from getQuaternionBodyToNED()
     * - **Unit Quaternion**: Normalized quaternion with |quat| = 1
     * - **Primary Core**: Automatically uses currently selected primary core
     * 
     * **Transformation Usage:**
     * ```cpp
     * Vector3f body_vector = quat.rotate(ned_vector);
     * ```
     * 
     * **Applications:**
     * - **Sensor Processing**: Converting NED measurements to body frame
     * - **Control Input**: Transforming commanded forces to body axes
     * - **Autopilot Interface**: Standard quaternion format for AP systems
     * - **Flight Dynamics**: Body-frame force and moment calculations
     * 
     * **Relationship to Other Methods:**
     * ```cpp
     * Quaternion body_to_ned = quat.inverse();  // Inverse of this quaternion
     * Matrix3f dcm = quat.rotation_matrix();    // Equivalent DCM
     * Vector3f euler = quat.to_euler();         // Equivalent Euler angles
     * ```
     * 
     * @param[out] quat Quaternion representing NED-to-body rotation from primary core
     * 
     * @note This is the standard quaternion interface used throughout the
     * ArduPilot system for attitude representation and control.
     * 
     * @see getQuaternionBodyToNED() for body-to-NED quaternion
     * @see getPrimaryCoreIndex() to identify which core is primary
     * @see Quaternion class for quaternion mathematics and operations
     */
    void getQuaternion(Quaternion &quat) const;

    /**
     * @brief Get measurement innovation residuals for filter health monitoring
     * 
     * @details Retrieves the latest innovation residuals from all measurement
     * types processed by the primary EKF3 core. Innovations represent the
     * difference between actual sensor measurements and filter predictions,
     * providing critical insight into filter health and sensor consistency.
     * 
     * **Innovation Definitions:**
     * - **Innovation = Measurement - Prediction**
     * - **Small Innovations**: Measurements consistent with filter estimates
     * - **Large Innovations**: Potential sensor errors or filter problems
     * - **Innovation Monitoring**: Essential for filter health assessment
     * 
     * **Innovation Components:**
     * - **Velocity Innovation (velInnov)**: NED velocity residuals in m/s
     * - **Position Innovation (posInnov)**: NED position residuals in meters
     * - **Magnetometer Innovation (magInnov)**: XYZ magnetic field residuals
     * - **True Airspeed Innovation (tasInnov)**: Airspeed residual in m/s
     * - **Yaw Innovation (yawInnov)**: Yaw angle residual in radians
     * 
     * **Health Assessment Guidelines:**
     * - **Velocity**: Innovations should be < 2-3 m/s for healthy operation
     * - **Position**: Innovations should be < 5-10 m depending on sensor accuracy
     * - **Magnetometer**: Innovations depend on local magnetic environment
     * - **Airspeed**: Innovations should be < 3-5 m/s for calibrated sensors
     * - **Yaw**: Innovations should be < 0.1-0.2 radians for good compass
     * 
     * **Diagnostic Applications:**
     * - **Sensor Fault Detection**: Large innovations indicate sensor problems
     * - **Filter Divergence**: Consistently large innovations suggest filter issues
     * - **Calibration Assessment**: Innovation patterns reveal calibration quality
     * - **Performance Monitoring**: Trends indicate system health degradation
     * 
     * **Troubleshooting Guidance:**
     * - **GPS Issues**: Large position/velocity innovations
     * - **Compass Problems**: Large magnetometer or yaw innovations
     * - **Airspeed Sensor**: Large true airspeed innovations
     * - **IMU Problems**: Affects all innovation types
     * 
     * @param[out] velInnov Vector3f containing NED velocity innovations in m/s
     * @param[out] posInnov Vector3f containing NED position innovations in meters
     * @param[out] magInnov Vector3f containing XYZ magnetometer innovations
     * @param[out] tasInnov float containing true airspeed innovation in m/s
     * @param[out] yawInnov float containing yaw innovation in radians
     * 
     * @return bool True if innovation data is available from primary core,
     *              false if innovation data is not available
     * 
     * @note Innovation magnitudes provide key insights into filter and sensor
     * health. Monitor these values regularly for proactive maintenance.
     * 
     * @see getVariances() for innovation variance information
     * @see getFilterFaults() for automated fault detection
     * @see healthy() for overall filter health assessment
     */
    bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const;

    /**
     * @brief Get innovation variances and test ratios for filter diagnostics
     * 
     * @details Retrieves innovation variances and normalized test ratios from
     * the primary EKF3 core for comprehensive filter health assessment. These
     * values provide statistical validation of measurement consistency and
     * filter performance.
     * 
     * **Innovation Variance Interpretation:**
     * - **Statistical Uncertainty**: Expected innovation magnitude squared
     * - **Sensor Noise**: Includes measurement noise and model uncertainty
     * - **Filter Confidence**: Lower variance indicates higher confidence
     * - **Normalized Test**: Innovation / sqrt(variance) should be < 5
     * 
     * **Variance Components:**
     * - **Velocity Variance (velVar)**: Velocity innovation variance (m/s)²
     * - **Position Variance (posVar)**: Position innovation variance (m)²
     * - **Height Variance (hgtVar)**: Altitude innovation variance (m)²
     * - **Magnetometer Variance (magVar)**: XYZ magnetic field variances
     * - **True Airspeed Variance (tasVar)**: Airspeed innovation variance (m/s)²
     * - **Offset Variance (offset)**: Additional diagnostic offset values
     * 
     * **Statistical Testing:**
     * ```cpp
     * float normalized_innovation = innovation / sqrt(variance);
     * bool healthy = (normalized_innovation < 5.0f);  // 5-sigma test
     * ```
     * 
     * **Diagnostic Applications:**
     * - **Sensor Quality Assessment**: Compare innovations with expected variances
     * - **Filter Tuning**: Adjust noise parameters based on variance analysis
     * - **Anomaly Detection**: Identify measurements exceeding statistical limits
     * - **Performance Optimization**: Balance measurement weights using variances
     * 
     * **Health Criteria:**
     * - **Velocity**: Normalized innovation < 3-5 for healthy GPS/flow
     * - **Position**: Normalized innovation < 3-5 for healthy position source
     * - **Height**: Normalized innovation < 3-5 for healthy altitude source
     * - **Magnetometer**: Depends on magnetic environment and calibration
     * - **Airspeed**: Normalized innovation < 3-5 for calibrated sensor
     * 
     * **Troubleshooting Applications:**
     * - **High Variances**: May indicate poor sensor calibration or environmental factors
     * - **Low Variances**: May indicate over-confident filter tuning
     * - **Variance Trends**: Monitor changes over time for predictive maintenance
     * - **Cross-Sensor Comparison**: Identify which sensors are performing poorly
     * 
     * @param[out] velVar Velocity innovation variance in (m/s)²
     * @param[out] posVar Position innovation variance in (m)²
     * @param[out] hgtVar Height innovation variance in (m)²
     * @param[out] magVar Vector3f containing XYZ magnetometer innovation variances
     * @param[out] tasVar True airspeed innovation variance in (m/s)²
     * @param[out] offset Vector2f containing additional diagnostic offset values
     * 
     * @return bool True if variance data is available from primary core,
     *              false if variance data is not available
     * 
     * @note Innovation variances provide statistical context for innovation
     * residuals. Use together with getInnovations() for complete health assessment.
     * 
     * @see getInnovations() for innovation residual values
     * @see getFilterFaults() for automated fault detection based on these ratios
     * @see _gpsVelInnovGate and similar parameters for innovation gate thresholds
     */
    bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const;

    // get a source's velocity innovations
    // returns true on success and results are placed in innovations and variances arguments
    bool getVelInnovationsAndVariancesForSource(AP_NavEKF_Source::SourceXY source, Vector3f &innovations, Vector3f &variances) const WARN_IF_UNUSED;

    // should we use the compass? This is public so it can be used for
    // reporting via ahrs.use_compass()
    bool use_compass(void) const;

    /**
     * @brief Write optical flow measurements to EKF3 for sensor fusion
     * 
     * @details Provides raw optical flow measurements from a visual sensor to all
     * active EKF3 cores for velocity estimation and position hold. Optical flow
     * enables position control when GPS is unavailable or unreliable.
     * 
     * **Optical Flow Principle:**
     * - Measures apparent motion of ground features relative to sensor
     * - Combined with height estimate to calculate ground velocity
     * - Provides relative velocity reference for position hold
     * - Requires textured surface and adequate lighting conditions
     * 
     * **Quality Assessment:**
     * - **rawFlowQuality**: 0-255 scale with 255 being highest quality
     * - Quality affects measurement weighting in sensor fusion
     * - Low quality measurements may be rejected or down-weighted
     * - Quality should reflect actual tracking performance
     * 
     * **Flow Rate Measurements:**
     * - **rawFlowRates**: Angular rates in rad/sec about sensor X and Y axes
     * - Positive values follow right-hand rule convention
     * - X-axis typically corresponds to sensor forward direction
     * - Y-axis typically corresponds to sensor right direction
     * 
     * **Gyro Compensation:**
     * - **rawGyroRates**: Sensor's own rotation rates in rad/sec
     * - Used to compensate flow measurements for sensor rotation
     * - Should use sensor's internal gyroscope when available
     * - Critical for accurate flow measurement during attitude changes
     * 
     * **Sensor Position Offset:**
     * - **posOffset**: 3D position of flow sensor in vehicle body frame (meters)
     * - X-axis: Forward offset from vehicle center of gravity
     * - Y-axis: Right offset from vehicle center of gravity
     * - Z-axis: Down offset from vehicle center of gravity
     * - Used to compensate flow measurements for sensor location
     * 
     * **Height Override for Ground Vehicles:**
     * - **heightOverride**: Fixed sensor height above ground for rovers (meters)
     * - Set to 0 if not used (automatic height estimation)
     * - Required for ground vehicles where height estimation is difficult
     * - Provides known height reference for flow-to-velocity conversion
     * 
     * **Timing Requirements:**
     * - **msecFlowMeas**: System time when flow data was captured (milliseconds)
     * - Should include all processing delays and transmission time
     * - Accurate timing critical for proper sensor fusion
     * - Old measurements may be rejected based on age thresholds
     * 
     * **Applications:**
     * - **Position Hold**: Maintaining position when GPS unavailable
     * - **Indoor Navigation**: Position control in GPS-denied environments
     * - **Precision Landing**: Visual guidance for landing accuracy
     * - **Terrain Following**: Ground-relative navigation over varying terrain
     * 
     * @param[in] rawFlowQuality Flow measurement quality (0=poor, 255=excellent)
     * @param[in] rawFlowRates Vector2f containing XY flow rates in rad/sec
     * @param[in] rawGyroRates Vector2f containing sensor gyro rates in rad/sec
     * @param[in] msecFlowMeas System time of measurement in milliseconds
     * @param[in] posOffset Vector3f sensor position offset in body frame (meters)
     * @param[in] heightOverride Fixed height above ground for rovers (meters, 0=disabled)
     * 
     * @warning Optical flow requires adequate lighting and textured surfaces.
     * Performance degrades significantly in low light or over uniform surfaces.
     * 
     * @note Flow measurements are processed by all active EKF3 cores. The
     * measurement timing and sensor offset are critical for accurate fusion.
     * 
     * @see getOptFlowSample() to retrieve corrected flow measurements
     * @see _flowNoise parameter for flow measurement noise tuning
     * @see _flowUse parameter for optical flow usage configuration
     * @see DCM33FlowMin constant for minimum tilt angle for flow fusion
     */
    void writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, float heightOverride);

    /**
     * @brief Retrieve latest corrected optical flow samples for calibration
     * 
     * @details Provides access to the most recent optical flow measurements
     * after EKF3 processing and correction. These corrected samples are
     * primarily used for sensor calibration, validation, and diagnostic purposes.
     * 
     * **Corrected Flow Data:**
     * - **Flow Rate**: Corrected angular flow rates after gyro compensation
     * - **Body Rate**: Vehicle rotation rates used for flow correction
     * - **Line-of-Sight Prediction**: Predicted flow based on vehicle motion
     * - **Timestamp**: Time reference for measurement correlation
     * 
     * **Calibration Applications:**
     * - **Sensor Validation**: Compare predicted vs. measured flow
     * - **Mounting Alignment**: Detect sensor misalignment from body rates
     * - **Scale Factor Calibration**: Adjust flow sensor scaling parameters
     * - **Offset Calibration**: Compensate for sensor position offsets
     * 
     * **Data Quality Assessment:**
     * - Compare flowRate with losPred for consistency checking
     * - Large differences indicate sensor issues or poor conditions
     * - Body rate validation ensures proper gyro compensation
     * - Timestamp validation ensures proper data synchronization
     * 
     * @param[out] timeStamp_ms System timestamp of flow measurement in milliseconds
     * @param[out] flowRate Vector2f corrected flow rates in rad/sec (X, Y sensor axes)
     * @param[out] bodyRate Vector2f vehicle body rates in rad/sec used for correction
     * @param[out] losPred Vector2f predicted line-of-sight flow rates in rad/sec
     * 
     * @return bool True if corrected flow sample is available,
     *              false if no recent flow data processed
     * 
     * @note This method is primarily intended for sensor calibration and
     * diagnostic applications rather than direct navigation use.
     * 
     * @see writeOptFlowMeas() for inputting raw optical flow measurements
     * @see _flowNoise parameter for flow measurement noise configuration
     */
    bool getOptFlowSample(uint32_t& timeStamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const;

    /**
     * @brief Write visual odometry measurements from body-frame sensor
     * 
     * @details Processes visual odometry data providing incremental position and
     * rotation measurements from stereo cameras, RGB-D sensors, or visual-inertial
     * odometry systems. This method enables high-accuracy position estimation
     * in GPS-denied environments.
     * 
     * **Visual Odometry Principle:**
     * - Tracks visual features between successive camera frames
     * - Estimates 3D motion from feature correspondence
     * - Provides relative position and attitude changes
     * - Accumulates motion estimates for position tracking
     * 
     * **Quality Assessment:**
     * - **quality**: Confidence measure from 0-100 (100 = highest confidence)
     * - Based on feature count, tracking quality, geometric consistency
     * - Low quality measurements may be rejected or down-weighted
     * - Quality affects measurement noise scaling in sensor fusion
     * 
     * **Delta Position Measurement:**
     * - **delPos**: 3D position change in body frame since last measurement (meters)
     * - X-axis: Forward motion relative to sensor
     * - Y-axis: Right motion relative to sensor  
     * - Z-axis: Down motion relative to sensor
     * - Referenced to inertial frame at measurement timestamp
     * 
     * **Delta Angle Measurement:**
     * - **delAng**: 3D angular rotation since last measurement (radians)
     * - X-axis: Roll rotation (right wing down positive)
     * - Y-axis: Pitch rotation (nose up positive)
     * - Z-axis: Yaw rotation (nose right positive)
     * - Small angle approximation suitable for typical frame intervals
     * 
     * **Timing Parameters:**
     * - **delTime**: Time interval for delta measurements (seconds)
     * - **timeStamp_ms**: Timestamp of last image in measurement (milliseconds)
     * - **delay_ms**: Average processing delay relative to IMU (milliseconds)
     * - Accurate timing critical for proper sensor fusion
     * 
     * **Sensor Position Offset:**
     * - **posOffset**: Camera focal point position in body frame (meters)
     * - Compensates for sensor position relative to vehicle center
     * - Critical for accurate motion compensation
     * - Should match physical sensor mounting location
     * 
     * **Applications:**
     * - **Indoor Navigation**: Position tracking without GPS
     * - **Warehouse Operations**: Autonomous navigation in structured environments
     * - **Precision Landing**: Visual approach guidance systems
     * - **Search and Rescue**: Navigation in GPS-denied areas
     * 
     * @param[in] quality Measurement confidence (0=poor, 100=excellent)
     * @param[in] delPos Vector3f position change in body frame (meters)
     * @param[in] delAng Vector3f angular change in body frame (radians)
     * @param[in] delTime Time interval for measurements (seconds)
     * @param[in] timeStamp_ms Timestamp of measurement (milliseconds)
     * @param[in] delay_ms Average processing delay (milliseconds)
     * @param[in] posOffset Vector3f sensor position in body frame (meters)
     * 
     * @warning Visual odometry accuracy degrades in environments with poor
     * visual features, rapid lighting changes, or excessive motion blur.
     * 
     * @note This method should be called at regular intervals (10-30 Hz typical)
     * with consistent delTime intervals for optimal performance.
     * 
     * @see _visOdmVelErrMax parameter for maximum velocity error assumption
     * @see _visOdmVelErrMin parameter for minimum velocity error assumption
     */
    void writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset);

    /**
     * @brief Write wheel odometry measurements for ground vehicle navigation
     * 
     * @details Processes wheel encoder data to provide velocity and position
     * estimates for ground vehicles. Wheel odometry provides precise dead-reckoning
     * navigation when GPS is unavailable and complements GPS-based navigation
     * for improved accuracy and reliability.
     * 
     * **Wheel Odometry Principle:**
     * - Measures wheel rotation to calculate vehicle motion
     * - Assumes no wheel slip for accurate distance measurement
     * - Converts angular wheel motion to linear vehicle displacement
     * - Provides continuous navigation during GPS outages
     * 
     * **Angular Measurement:**
     * - **delAng**: Change in wheel angular position since last measurement (radians)
     * - Positive values indicate forward motion (wheel rotating forward)
     * - Negative values indicate reverse motion (wheel rotating backward)
     * - Accumulated over measurement interval delTime
     * 
     * **Timing Requirements:**
     * - **delTime**: Time interval for angular measurement (seconds)
     * - **timeStamp_ms**: Time when rotation was measured (milliseconds)
     * - Should not exceed EKF update rate (typically 50-100 Hz maximum)
     * - Consistent timing intervals improve integration accuracy
     * 
     * **Wheel Parameters:**
     * - **radius**: Effective rolling radius of wheel (meters)
     * - Accounts for tire compression and wear effects
     * - Critical for accurate distance calculation: distance = radius × delAng
     * - Should be calibrated for actual operating conditions
     * 
     * **Sensor Position:**
     * - **posOffset**: Wheel hub position in vehicle body frame (meters)
     * - X-axis: Forward offset from vehicle center of gravity
     * - Y-axis: Right offset from vehicle center of gravity
     * - Z-axis: Down offset from vehicle center of gravity
     * - Used for angular velocity compensation when vehicle turns
     * 
     * **Applications:**
     * - **Ground Vehicles**: Primary navigation for rovers and ground robots
     * - **GPS Backup**: Maintains navigation during GPS outages
     * - **Precision Tracking**: High-accuracy position estimation
     * - **Indoor Navigation**: Position tracking in GPS-denied environments
     * 
     * **Accuracy Considerations:**
     * - Wheel slip reduces accuracy on loose or slippery surfaces
     * - Tire pressure affects effective wheel radius
     * - Wheel wear changes effective radius over time
     * - Surface conditions impact measurement reliability
     * 
     * **Error Sources:**
     * - **Slip**: Wheel rotation without corresponding ground motion
     * - **Radius Uncertainty**: Inaccurate wheel radius calibration
     * - **Mounting Errors**: Incorrect sensor position offset
     * - **Timing Errors**: Inaccurate measurement timestamps
     * 
     * @param[in] delAng Angular change in wheel position (radians, positive = forward)
     * @param[in] delTime Time interval for measurement (seconds)
     * @param[in] timeStamp_ms Measurement timestamp (milliseconds)
     * @param[in] posOffset Vector3f wheel hub position in body frame (meters)
     * @param[in] radius Effective wheel rolling radius (meters)
     * 
     * @warning Wheel odometry accuracy depends on proper wheel radius calibration
     * and absence of wheel slip. Performance degrades on loose or slippery surfaces.
     * 
     * @note Call rate should not exceed EKF update rate (typically 50-100 Hz).
     * Higher rates do not improve accuracy and may degrade performance.
     * 
     * @see _wencOdmVelErr parameter for wheel odometry velocity error assumption
     */
    void writeWheelOdom(float delAng, float delTime, uint32_t timeStamp_ms, const Vector3f &posOffset, float radius);

    /**
     * @brief Write yaw angle measurement from external sensor
     * 
     * @details Processes absolute yaw angle measurements from external sensors
     * such as GPS heading, external compass, or heading reference systems.
     * This provides an absolute heading reference to prevent yaw drift and
     * improve navigation accuracy.
     * 
     * **Yaw Angle Definition:**
     * - **yawAngle**: Vehicle yaw relative to true north (radians)
     * - Positive angles follow right-hand rule (nose turning right)
     * - Zero angle points to true north
     * - Range: -π to +π radians (-180° to +180°)
     * 
     * **Rotation Sequence Types:**
     * - **Type 1 (312 ZXY)**: Yaw-Roll-Pitch rotation sequence
     *   - Yaw applied first, then roll, then pitch
     *   - Suitable for sensors measuring yaw in local-level frame
     * - **Type 2 (321 ZYX)**: Yaw-Pitch-Roll rotation sequence  
     *   - Yaw applied first, then pitch, then roll
     *   - Standard aerospace sequence, most common for aircraft
     * 
     * **Measurement Uncertainty:**
     * - **yawAngleErr**: 1-sigma accuracy of yaw measurement (radians)
     * - Represents statistical uncertainty in angle measurement
     * - Used for proper weighting in sensor fusion
     * - Should reflect actual sensor accuracy under operating conditions
     * 
     * **Timing Requirements:**
     * - **timeStamp_ms**: System time when measurement was taken (milliseconds)
     * - Must include all processing delays and transmission time
     * - Accurate timing critical for proper sensor fusion
     * - Old measurements may be rejected based on age
     * 
     * **Yaw Sources:**
     * - **GPS Heading**: Course over ground from GPS velocity
     * - **External Compass**: Magnetic heading from external magnetometer
     * - **RTK GPS**: High-accuracy heading from dual GPS antennas
     * - **External INS**: Heading from external inertial navigation system
     * 
     * **Applications:**
     * - **Compass Backup**: Alternative heading source when compass fails
     * - **Magnetic Interference**: Heading reference in magnetically noisy environments
     * - **Precision Operations**: High-accuracy heading for surveying applications
     * - **Initialization**: Rapid heading initialization during startup
     * 
     * **Integration Considerations:**
     * - Measurement should be consistent with other navigation sensors
     * - Large disagreements with compass may indicate calibration issues
     * - Innovation monitoring helps detect sensor faults
     * - Complementary to magnetometer-based heading estimation
     * 
     * @param[in] yawAngle Yaw angle relative to true north (radians)
     * @param[in] yawAngleErr 1-sigma measurement accuracy (radians)
     * @param[in] timeStamp_ms System timestamp including all delays (milliseconds)
     * @param[in] type Euler rotation sequence (1=312 ZXY, 2=321 ZYX)
     * 
     * @warning Yaw measurements must be referenced to true north, not magnetic
     * north, unless appropriate declination corrections are applied.
     * 
     * @note External yaw measurements complement internal compass-based heading
     * estimation and provide redundancy for safety-critical applications.
     * 
     * @see _yawNoise parameter for yaw measurement noise tuning
     * @see _yawInnovGate parameter for yaw innovation acceptance threshold
     */
    void writeEulerYawAngle(float yawAngle, float yawAngleErr, uint32_t timeStamp_ms, uint8_t type);

    /**
     * @brief Write 6DOF position and attitude data from external navigation system
     * 
     * @details Processes complete position and attitude measurements from external
     * navigation systems such as motion capture systems, external INS, RTK GPS
     * with heading, or visual-inertial navigation systems. This provides high-accuracy
     * absolute position and attitude reference.
     * 
     * **External Navigation Sources:**
     * - **Motion Capture**: Optical tracking systems (OptiTrack, Vicon)
     * - **RTK GPS + Compass**: High-precision GPS with heading reference
     * - **Visual-Inertial Systems**: Camera-IMU navigation systems
     * - **External INS**: High-grade inertial navigation systems
     * - **UWB Positioning**: Ultra-wideband indoor positioning systems
     * 
     * **Position Data:**
     * - **pos**: 3D position in navigation frame (meters)
     * - Navigation frame assumed to be NED (North-East-Down)
     * - High accuracy position reference for EKF3 correction
     * - Should be consistent with EKF3 origin reference frame
     * 
     * **Attitude Data:**
     * - **quat**: Quaternion representing rotation from navigation frame to body frame
     * - Unit quaternion (normalized) representing vehicle attitude
     * - Provides absolute attitude reference independent of magnetometer
     * - Critical for yaw angle accuracy in magnetically challenging environments
     * 
     * **Uncertainty Specification:**
     * - **posErr**: 1-sigma spherical position error (meters)
     * - **angErr**: 1-sigma spherical attitude error (radians)
     * - Used for proper measurement weighting in sensor fusion
     * - Should reflect actual system accuracy under operating conditions
     * 
     * **Timing Parameters:**
     * - **timeStamp_ms**: System time when measurement was taken (milliseconds)
     * - **delay_ms**: Average processing delay relative to IMU measurements (milliseconds)
     * - **resetTime_ms**: Time of last position reset request (milliseconds)
     * - Accurate timing critical for proper sensor fusion
     * 
     * **Position Reset Handling:**
     * - **resetTime_ms**: Indicates when external system reset its position reference
     * - Allows EKF3 to handle discontinuities in external navigation
     * - Set to 0 if no reset has occurred or reset time is unknown
     * - Helps maintain consistency during external system reinitialization
     * 
     * **Applications:**
     * - **Indoor Navigation**: Precise positioning in GPS-denied environments
     * - **Precision Landing**: High-accuracy approach and touchdown guidance
     * - **Formation Flying**: Relative positioning for multiple vehicles
     * - **Research Applications**: Ground truth reference for algorithm validation
     * 
     * **Integration Benefits:**
     * - Provides absolute position and attitude reference
     * - Reduces drift in GPS-denied environments
     * - Improves heading accuracy independent of compass
     * - Enables centimeter-level positioning accuracy
     * 
     * **Quality Requirements:**
     * - Position and attitude must be consistent with vehicle dynamics
     * - Large innovations may indicate system calibration issues
     * - Measurement timing should be accurate and consistent
     * - Coordinate frame alignment critical for proper fusion
     * 
     * @param[in] pos Vector3f position in NED navigation frame (meters)
     * @param[in] quat Quaternion rotation from navigation frame to body frame
     * @param[in] posErr 1-sigma spherical position error (meters)
     * @param[in] angErr 1-sigma spherical attitude error (radians) 
     * @param[in] timeStamp_ms Measurement timestamp (milliseconds)
     * @param[in] delay_ms Average processing delay (milliseconds)
     * @param[in] resetTime_ms Time of last position reset (milliseconds, 0=none)
     * 
     * @warning External navigation measurements must be properly time-stamped
     * and coordinate-frame aligned for accurate sensor fusion.
     * 
     * @note This method provides the most complete external navigation interface,
     * combining both position and attitude measurements in a single update.
     * 
     * @see writeExtNavVelData() for external velocity measurements
     * @see _extNavVelErrMax parameter for external navigation error scaling
     */
    void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms);

    /**
     * @brief Write velocity data from external navigation system
     * 
     * @details Processes velocity measurements from external navigation systems
     * to provide high-quality velocity reference for EKF3 sensor fusion. This
     * complements or supplements GPS velocity measurements with potentially
     * higher accuracy or availability.
     * 
     * **External Velocity Sources:**
     * - **Motion Capture**: Differentiated position measurements
     * - **Doppler Radar**: Direct velocity measurements
     * - **External INS**: High-grade inertial navigation velocity
     * - **Visual Odometry**: Camera-based velocity estimation
     * - **UWB Systems**: Ultra-wideband velocity measurements
     * 
     * **Velocity Specification:**
     * - **vel**: 3D velocity vector in NED frame (m/s)
     * - North component: Positive northward velocity
     * - East component: Positive eastward velocity  
     * - Down component: Positive downward velocity (descent)
     * - Should be consistent with position measurements if both provided
     * 
     * **Error Specification:**
     * - **err**: 1-sigma velocity measurement error (m/s)
     * - Represents statistical uncertainty in velocity measurement
     * - Used for proper weighting in sensor fusion algorithms
     * - Should reflect actual measurement accuracy under operating conditions
     * 
     * **Timing Parameters:**
     * - **timeStamp_ms**: System time when velocity was measured (milliseconds)
     * - **delay_ms**: Average processing delay relative to IMU (milliseconds)
     * - Must include all computation and transmission delays
     * - Accurate timing critical for velocity-position consistency
     * 
     * **Integration with Position Data:**
     * - Can be used independently or with writeExtNavData()
     * - Velocity-position consistency checked by innovation monitoring
     * - Provides additional constraint for improved navigation accuracy
     * - Helps detect and reject inconsistent measurements
     * 
     * **Applications:**
     * - **Velocity Aiding**: High-accuracy velocity reference during GPS outages
     * - **Dynamic Operations**: Velocity feedback for agile maneuvering
     * - **Precision Control**: High-rate velocity feedback for control systems
     * - **Sensor Validation**: Cross-check against GPS and optical flow velocity
     * 
     * **Quality Considerations:**
     * - Velocity should be smooth and consistent with vehicle dynamics
     * - Large velocity innovations may indicate measurement errors
     * - Consistency with integrated position changes validates measurements
     * - Proper error specification critical for optimal sensor fusion
     * 
     * @param[in] vel Vector3f velocity in NED frame (m/s)
     * @param[in] err 1-sigma velocity measurement error (m/s)
     * @param[in] timeStamp_ms Measurement timestamp (milliseconds)
     * @param[in] delay_ms Average processing delay (milliseconds)
     * 
     * @warning Velocity measurements must be properly time-stamped and expressed
     * in the correct coordinate frame for accurate sensor fusion.
     * 
     * @note External velocity can significantly improve navigation performance
     * during GPS outages or in GPS-denied environments.
     * 
     * @see writeExtNavData() for complete 6DOF external navigation data
     * @see extNavVelVarAccScale constant for velocity variance scaling
     */
    void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms);

    /**
     * @brief Set terrain height stability flag for range finder operation
     * 
     * @details Controls whether the range finder can be used as a height reference
     * based on terrain stability conditions. This setting affects range finder
     * height usage when enabled by EK3_RNG_USE_HGT and EK3_RNG_USE_SPD parameters.
     * 
     * **Terrain Stability Assessment:**
     * - **Stable Terrain**: Solid ground with minimal height variation
     * - **Unstable Terrain**: Vegetation, water, moving objects below vehicle
     * - **Mixed Terrain**: Variable surface conditions requiring dynamic assessment
     * 
     * **Usage Scenarios:**
     * - **val = true**: Terrain stable, range finder height reference enabled
     *   - Solid ground with consistent surface height
     *   - Prepared landing areas or runways
     *   - Rocky or paved surfaces with minimal variation
     * 
     * - **val = false**: Terrain unstable, range finder height reference disabled
     *   - Tall grass or vegetation that may compress
     *   - Water surfaces with wave action
     *   - Loose sand or snow that may compact
     *   - Moving objects or people below vehicle
     * 
     * **Parameter Interaction:**
     * - Works in conjunction with EK3_RNG_USE_HGT parameter setting
     * - Combined with EK3_RNG_USE_SPD for speed-dependent range finder usage
     * - Provides dynamic control over static parameter configuration
     * - Allows real-time adaptation to changing terrain conditions
     * 
     * **Applications:**
     * - **Precision Landing**: Disable over moving landing platforms
     * - **Terrain Following**: Enable over stable ground surfaces
     * - **Search Operations**: Adapt to varying terrain types
     * - **Safety Systems**: Prevent range finder use over hazardous terrain
     * 
     * **Height Reference Priority:**
     * When terrain is marked unstable:
     * - Barometer becomes primary height reference
     * - GPS altitude may be used if available and accurate
     * - Range finder data excluded from height estimation
     * - Prevents height estimate corruption from unstable returns
     * 
     * @param[in] val Terrain stability flag (true=stable, false=unstable)
     * 
     * @note This setting should be updated based on real-time assessment of
     * terrain conditions below the vehicle for optimal height estimation performance.
     * 
     * @see EK3_RNG_USE_HGT parameter for range finder height usage enable
     * @see EK3_RNG_USE_SPD parameter for speed-dependent range finder usage
     * @see _useRngSwHgt parameter for range finder height switching threshold
     */
    void setTerrainHgtStable(bool val);

    /**
     * @brief Get filter fault status as bitmask
     * 
     * @details Returns detailed fault status information for diagnostic purposes.
     * Each bit in the returned value represents a specific fault condition
     * detected by the EKF3 filter health monitoring systems.
     * 
     * **Fault Status Bits:**
     * - **Bit 0**: Quaternions are NaN (attitude estimation failure)
     * - **Bit 1**: Velocities are NaN (velocity estimation failure)
     * - **Bit 2**: Badly conditioned X magnetometer fusion
     * - **Bit 3**: Badly conditioned Y magnetometer fusion
     * - **Bit 4**: Badly conditioned Z magnetometer fusion
     * - **Bit 5**: Badly conditioned airspeed fusion
     * - **Bit 6**: Badly conditioned synthetic sideslip fusion
     * - **Bit 7**: Filter is not initialized
     * 
     * **Critical Faults (Bits 0-1):**
     * - NaN values indicate mathematical instability in core states
     * - Immediate attention required - filter estimates invalid
     * - May indicate sensor failures or extreme operating conditions
     * - Should trigger failsafe actions in flight control system
     * 
     * **Magnetometer Faults (Bits 2-4):**
     * - Indicate magnetic field measurement or fusion problems
     * - May result from magnetic interference or magnetometer failure
     * - Affects heading accuracy but position/velocity may remain valid
     * - Consider switching to non-compass heading sources
     * 
     * **Airspeed/Sideslip Faults (Bits 5-6):**
     * - Indicate problems with airspeed sensor or synthetic sideslip estimation
     * - Affects wind estimation and airspeed-dependent operations
     * - May impact fixed-wing flight performance optimization
     * - Position and attitude estimates typically remain valid
     * 
     * **Initialization Fault (Bit 7):**
     * - Filter has not completed initialization sequence
     * - State estimates should not be used for flight control
     * - Normal condition during system startup
     * - Cleared once initialization criteria are met
     * 
     * **Fault Interpretation:**
     * ```cpp
     * uint16_t faults;
     * ekf.getFilterFaults(faults);
     * 
     * if (faults & (1<<0)) // Check quaternion NaN
     *     // Handle attitude estimation failure
     * if (faults & (1<<7)) // Check initialization
     *     // Wait for filter initialization
     * ```
     * 
     * @param[out] faults Reference to store fault bitmask
     * 
     * @warning Non-zero fault status indicates potential problems with filter
     * estimates. Critical faults (bits 0-1) require immediate attention.
     * 
     * @note This method provides low-level diagnostic information for
     * troubleshooting and system health monitoring.
     * 
     * @see getFilterStatus() for higher-level filter status information
     * @see healthy() for overall filter health assessment
     */
    void getFilterFaults(uint16_t &faults) const;

    /**
     * @brief Get comprehensive filter status information
     * 
     * @details Returns detailed filter status through nav_filter_status structure
     * containing flags and information about all major filter subsystems.
     * This provides the most comprehensive view of filter health and capabilities.
     * 
     * **Status Information Categories:**
     * - **Attitude**: Attitude estimation status and accuracy
     * - **Horizontal Position**: Position estimation and GPS status
     * - **Vertical Position**: Height estimation and reference sources
     * - **Velocity**: Velocity estimation quality and sources
     * - **Sensor Health**: Individual sensor status and availability
     * - **Initialization**: Filter startup and alignment status
     * 
     * **Key Status Flags:**
     * - **attitude**: True if attitude estimate is valid and stable
     * - **horiz_vel**: True if horizontal velocity estimate is valid
     * - **vert_vel**: True if vertical velocity estimate is valid
     * - **horiz_pos_rel**: True if relative horizontal position is valid
     * - **horiz_pos_abs**: True if absolute horizontal position is valid
     * - **vert_pos**: True if vertical position estimate is valid
     * - **terrain_alt**: True if terrain height estimation is active
     * - **const_pos_mode**: True if operating in constant position mode
     * 
     * **Usage Example:**
     * ```cpp
     * nav_filter_status status;
     * ekf.getFilterStatus(status);
     * 
     * if (status.flags.attitude && status.flags.horiz_pos_abs) {
     *     // Safe to use for autonomous navigation
     * } else {
     *     // Degraded mode - limit autonomous operations
     * }
     * ```
     * 
     * **Flight Control Integration:**
     * This status information is critical for flight control system decisions:
     * - Determines which flight modes are available
     * - Influences failsafe behavior and recovery actions
     * - Affects navigation accuracy expectations
     * - Guides sensor fusion source selection
     * 
     * **Diagnostic Applications:**
     * - Ground control station health displays
     * - Pre-flight readiness assessment
     * - Post-flight performance analysis
     * - Automated system health monitoring
     * 
     * @param[out] status Reference to nav_filter_status structure to populate
     * 
     * @note The status structure provides detailed information beyond simple
     * health checks for comprehensive system monitoring and decision making.
     * 
     * @see nav_filter_status for complete status structure definition
     * @see healthy() for simplified overall health assessment
     * @see getFilterFaults() for low-level fault diagnostics
     */
    void getFilterStatus(nav_filter_status &status) const;

    /**
     * @brief Send EKF status report to ground control station
     * 
     * @details Transmits comprehensive EKF3 status information to ground control
     * station via MAVLink EKF_STATUS_REPORT message. This provides real-time
     * monitoring of filter health, performance, and diagnostic information.
     * 
     * **Report Contents:**
     * - Filter health and status flags
     * - Innovation test ratios for all sensor types
     * - Primary core selection and lane switching information
     * - Velocity and position accuracy estimates
     * - Sensor timeout and failure indicators
     * - Performance metrics and computational load
     * 
     * **Ground Station Integration:**
     * - Enables real-time EKF3 health monitoring
     * - Provides diagnostic information for troubleshooting
     * - Supports automated health alerting systems
     * - Facilitates flight performance analysis
     * 
     * **Transmission Frequency:**
     * - Typically sent at 1-5 Hz depending on telemetry configuration
     * - Higher rates during critical phases or when problems detected
     * - Automatic rate limiting prevents telemetry bandwidth saturation
     * - May be disabled to conserve bandwidth when not needed
     * 
     * @param[in] link Reference to GCS_MAVLINK connection for message transmission
     * 
     * @note This method is typically called by the telemetry scheduling system
     * rather than directly by user code.
     * 
     * @see GCS_MAVLINK for MAVLink communication framework
     */
    void send_status_report(class GCS_MAVLINK &link) const;

    /**
     * @brief Get height limit for optical flow navigation
     * 
     * @details Returns height control limit that should be observed by flight
     * control systems when using optical flow for position estimation. This
     * prevents the vehicle from flying too high where optical flow becomes
     * ineffective or unreliable.
     * 
     * **Optical Flow Height Limitations:**
     * - **Field of View**: Higher altitude reduces ground feature visibility
     * - **Resolution**: Ground pixel size increases with altitude
     * - **Signal Quality**: Optical flow quality degrades with height
     * - **Computational Load**: Processing becomes more difficult at high altitude
     * 
     * **Height Limit Factors:**
     * - Maximum effective optical flow range from sensor specifications
     * - Terrain texture and feature density requirements
     * - Expected vehicle dynamics and maneuvering requirements
     * - Safety margins for altitude control precision
     * 
     * **Flight Control Integration:**
     * When height limit is active:
     * - Altitude control should enforce maximum height constraint
     * - Climb rate should be reduced near height limit
     * - Mode transitions may be restricted above limit
     * - Warning systems should alert pilot of limitation
     * 
     * **Applications:**
     * - **Indoor Flight**: Ceiling height limitations
     * - **Optical Flow Navigation**: Sensor effectiveness boundaries
     * - **GPS-Denied Operations**: Height constraints for reliable operation
     * - **Safety Systems**: Prevent loss of position reference at high altitude
     * 
     * **Return Values:**
     * - **true**: Height limiting required, limit stored in height parameter
     * - **false**: No height limiting required, normal altitude control
     * 
     * @param[out] height Maximum allowed height (meters AGL) when limiting active
     * @return true if height limiting required, false otherwise
     * 
     * @warning Exceeding optical flow height limits may result in loss of
     * position control and potential flyaway conditions.
     * 
     * @note Height limit is typically based on optical flow sensor capabilities
     * and current terrain characteristics.
     * 
     * @see _maxFlowRate parameter for optical flow rate limitations
     * @see getEkfControlLimits() for velocity and gain scaling limits
     */
    bool getHeightControlLimit(float &height) const;

    /**
     * @brief Get last yaw angle reset information
     * 
     * @details Returns information about the most recent yaw angle reset or
     * core selection switch, including the magnitude of the yaw change and
     * the time when it occurred. This is crucial for flight control systems
     * to handle attitude discontinuities properly.
     * 
     * **Yaw Reset Causes:**
     * - **Compass Calibration**: Magnetometer recalibration events
     * - **GPS Heading Initialization**: Initial heading alignment from GPS
     * - **Lane Switching**: Primary core change with different yaw estimate
     * - **Innovation Failures**: Yaw reset due to measurement inconsistencies
     * - **External Yaw Updates**: Heading correction from external sensors
     * 
     * **Reset Information:**
     * - **yawAngDelta**: Magnitude of yaw angle change (radians)
     * - **Return Value**: Timestamp of last reset (milliseconds system time)
     * - Positive/negative delta indicates direction of correction
     * - Zero timestamp indicates no reset has ever occurred
     * 
     * **Flight Control Integration:**
     * Flight control systems should:
     * - Monitor for yaw resets and handle attitude discontinuities
     * - Update heading references and navigation waypoints
     * - Compensate control integrators for attitude changes
     * - Log reset events for post-flight analysis
     * 
     * **Usage Pattern:**
     * ```cpp
     * static uint32_t last_reset_time = 0;
     * float yaw_delta;
     * uint32_t reset_time = ekf.getLastYawResetAngle(yaw_delta);
     * 
     * if (reset_time != last_reset_time && reset_time != 0) {
     *     // Handle yaw reset event
     *     last_reset_time = reset_time;
     * }
     * ```
     * 
     * **Reset Magnitude:**
     * - Small resets (<10°): Normal calibration adjustments
     * - Medium resets (10-90°): Significant compass or GPS corrections
     * - Large resets (>90°): Major heading corrections or compass failures
     * 
     * @param[out] yawAngDelta Yaw angle change in radians (positive = clockwise)
     * @return Timestamp of last yaw reset in milliseconds (0 = no reset occurred)
     * 
     * @warning Large yaw resets may indicate compass problems or GPS heading
     * issues that require attention.
     * 
     * @note This method implements a consumption pattern - the reset flag is
     * cleared after the first call following a reset event.
     * 
     * @see checkLaneSwitch() for triggering lane switches
     * @see requestYawReset() for requesting yaw resets
     */
    uint32_t getLastYawResetAngle(float &yawAngDelta);

    /**
     * @brief Get last horizontal position reset information
     * 
     * @details Returns information about the most recent North-East position
     * reset, including the magnitude of position change and timing. This is
     * essential for flight control systems to handle position discontinuities
     * and maintain navigation accuracy.
     * 
     * **Position Reset Causes:**
     * - **GPS Glitch Recovery**: Correction after GPS interference clears
     * - **Lane Switching**: Primary core change with different position estimate
     * - **External Navigation**: Position correction from external sensors
     * - **Origin Changes**: EKF origin relocation events
     * - **Sensor Recalibration**: Position adjustment after sensor updates
     * 
     * **Reset Information:**
     * - **posDelta**: North-East position change vector (meters)
     * - **Return Value**: Timestamp of last reset (milliseconds system time)
     * - Vector components indicate direction and magnitude of correction
     * - Zero timestamp indicates no reset has ever occurred
     * 
     * **Flight Control Integration:**
     * Control systems should:
     * - Update waypoint references with position reset delta
     * - Adjust navigation integrators and position controllers
     * - Compensate mission waypoints for position jumps
     * - Log reset events for performance analysis
     * 
     * **Reset Vector Interpretation:**
     * - **North Component**: Positive = northward position correction
     * - **East Component**: Positive = eastward position correction
     * - **Magnitude**: Vector length indicates total position change
     * - Large resets may indicate GPS or positioning system problems
     * 
     * **Usage Pattern:**
     * ```cpp
     * static uint32_t last_reset_time = 0;
     * Vector2f pos_delta;
     * uint32_t reset_time = ekf.getLastPosNorthEastReset(pos_delta);
     * 
     * if (reset_time != last_reset_time && reset_time != 0) {
     *     // Adjust waypoints and navigation references
     *     adjust_waypoints(pos_delta);
     *     last_reset_time = reset_time;
     * }
     * ```
     * 
     * **Reset Magnitude Assessment:**
     * - Small resets (<1m): Normal GPS accuracy variations
     * - Medium resets (1-10m): GPS glitch recovery or lane switching
     * - Large resets (>10m): Significant positioning problems requiring attention
     * 
     * @param[out] posDelta Vector2f position change in NE frame (meters)
     * @return Timestamp of last position reset in milliseconds (0 = no reset occurred)
     * 
     * @warning Large position resets may indicate GPS problems or positioning
     * system failures that require investigation.
     * 
     * @note This method implements a consumption pattern - the reset flag is
     * cleared after the first call following a reset event.
     * 
     * @see getLastVelNorthEastReset() for corresponding velocity reset information
     * @see switchLane() for manual lane switching operations
     */
    uint32_t getLastPosNorthEastReset(Vector2f &posDelta);

    /**
     * @brief Get last horizontal velocity reset information
     * 
     * @details Returns information about the most recent North-East velocity 
     * reset, including the velocity change magnitude and timing. This helps
     * flight control systems handle velocity discontinuities and maintain
     * stable control during EKF corrections.
     * 
     * **Velocity Reset Causes:**
     * - **Position Reset Coupling**: Velocity adjustment following position reset
     * - **GPS Velocity Glitch**: Correction after GPS velocity interference
     * - **Lane Switching**: Primary core change with different velocity estimate
     * - **Sensor Fusion Changes**: Velocity update from new sensor measurements
     * - **Filter Reinitialization**: Velocity reset during filter restart
     * 
     * **Reset Information:**
     * - **vel**: North-East velocity change vector (m/s)
     * - **Return Value**: Timestamp of last reset (milliseconds system time)
     * - Vector components indicate direction and magnitude of velocity correction
     * - Zero timestamp indicates no reset has ever occurred
     * 
     * **Flight Control Integration:**
     * Velocity control systems should:
     * - Update velocity references and feedforward terms
     * - Reset velocity integrators to prevent control transients
     * - Adjust velocity-based navigation algorithms
     * - Monitor for excessive velocity discontinuities
     * 
     * **Reset Vector Interpretation:**
     * - **North Component**: Positive = northward velocity correction
     * - **East Component**: Positive = eastward velocity correction  
     * - **Magnitude**: Vector length indicates total velocity change
     * - Correlates with position resets but may have different timing
     * 
     * **Control System Implications:**
     * - Large velocity resets can cause control system transients
     * - PID integrators should be reset or adjusted appropriately
     * - Velocity feedforward terms may need recalibration
     * - Acceleration limits may be violated during reset events
     * 
     * **Usage Pattern:**
     * ```cpp
     * static uint32_t last_reset_time = 0;
     * Vector2f vel_delta;
     * uint32_t reset_time = ekf.getLastVelNorthEastReset(vel_delta);
     * 
     * if (reset_time != last_reset_time && reset_time != 0) {
     *     // Reset velocity controllers and integrators
     *     reset_velocity_integrators();
     *     last_reset_time = reset_time;
     * }
     * ```
     * 
     * @param[out] vel Vector2f velocity change in NE frame (m/s)
     * @return Timestamp of last velocity reset in milliseconds (0 = no reset occurred)
     * 
     * @warning Large velocity resets may cause control system instability
     * and should trigger appropriate controller resets.
     * 
     * @note Velocity resets often accompany position resets but may occur
     * independently during sensor fusion updates.
     * 
     * @see getLastPosNorthEastReset() for corresponding position reset information
     */
    uint32_t getLastVelNorthEastReset(Vector2f &vel) const;

    /**
     * @brief Get last vertical position reset information
     * 
     * @details Returns information about the most recent vertical (Down) position
     * reset, including the altitude change magnitude and timing. This is critical
     * for altitude control systems to handle height discontinuities safely.
     * 
     * **Vertical Position Reset Causes:**
     * - **Barometer Calibration**: Altitude reference adjustment
     * - **GPS Altitude Changes**: Correction from GPS height measurements
     * - **Range Finder Integration**: Height correction from ground distance
     * - **Lane Switching**: Primary core change with different altitude estimate
     * - **Terrain Database Updates**: Correction from terrain height data
     * 
     * **Reset Information:**
     * - **posDelta**: Vertical position change (meters, positive = downward)
     * - **Return Value**: Timestamp of last reset (milliseconds system time)
     * - Positive values indicate downward correction (altitude decrease)
     * - Negative values indicate upward correction (altitude increase)
     * 
     * **Altitude Control Integration:**
     * Altitude control systems should:
     * - Adjust altitude references and setpoints
     * - Reset altitude hold integrators to prevent transients
     * - Update terrain-following altitude references
     * - Compensate landing approach paths for height changes
     * 
     * **Safety Considerations:**
     * - Large downward resets may indicate ground proximity issues
     * - Upward resets during landing approach require careful handling  
     * - Altitude resets near terrain require immediate attention
     * - Flight envelope protection may need adjustment
     * 
     * **Reset Magnitude Assessment:**
     * - Small resets (<0.5m): Normal barometer/GPS altitude variations
     * - Medium resets (0.5-5m): Barometer drift correction or pressure changes
     * - Large resets (>5m): Significant altitude reference problems
     * 
     * **Applications:**
     * - **Landing Systems**: Altitude reference maintenance during approach
     * - **Terrain Following**: Height-above-ground reference adjustment
     * - **Altitude Hold**: Maintaining stable altitude reference
     * - **Safety Systems**: Ground proximity and obstacle avoidance
     * 
     * **Usage Pattern:**
     * ```cpp
     * static uint32_t last_reset_time = 0;
     * float alt_delta;
     * uint32_t reset_time = ekf.getLastPosDownReset(alt_delta);
     * 
     * if (reset_time != last_reset_time && reset_time != 0) {
     *     // Adjust altitude references and controllers
     *     adjust_altitude_reference(alt_delta);
     *     last_reset_time = reset_time;
     * }
     * ```
     * 
     * @param[out] posDelta Vertical position change in meters (positive = down)
     * @return Timestamp of last vertical position reset in milliseconds (0 = no reset occurred)
     * 
     * @warning Large vertical position resets during low-altitude operations
     * may indicate dangerous height reference problems.
     * 
     * @note Vertical position resets are often caused by barometric pressure
     * changes or transitions between altitude reference sources.
     * 
     * @see resetHeightDatum() for manual height datum reset operations
     * @see getHAGL() for height-above-ground-level information
     */
    uint32_t getLastPosDownReset(float &posDelta);

    /**
     * @brief Set and save barometric altitude noise parameter
     * 
     * @details Updates the barometric altitude measurement noise parameter
     * (_baroAltNoise) and saves it to persistent storage. This parameter
     * controls how much the EKF3 trusts barometric altitude measurements
     * relative to other height sources.
     * 
     * **Barometric Noise Considerations:**
     * - **Weather Conditions**: Higher noise during unstable weather
     * - **Altitude Range**: Accuracy may vary with altitude
     * - **Sensor Quality**: Different barometers have different noise characteristics
     * - **Environmental Factors**: Temperature and pressure variations affect accuracy
     * 
     * **Noise Parameter Effects:**
     * - **Lower Values**: EKF trusts barometer more, reduces other height source influence
     * - **Higher Values**: EKF trusts barometer less, increases GPS/rangefinder weight
     * - **Typical Range**: 0.1 to 2.0 meters depending on sensor and conditions
     * - **Default Value**: Usually around 0.5 meters for standard barometers
     * 
     * **Applications:**
     * - **Dynamic Tuning**: Adjust based on flight conditions or sensor performance
     * - **Sensor Characterization**: Set based on measured sensor performance
     * - **Environmental Adaptation**: Increase during poor weather conditions
     * - **Mission-Specific Tuning**: Optimize for specific flight profiles
     * 
     * @param[in] noise Barometric altitude measurement noise in meters (RMS)
     * 
     * @note This is an inline method that immediately saves the parameter to
     * persistent storage for use across power cycles.
     * 
     * @see _baroAltNoise parameter for detailed noise model information
     */
    void set_baro_alt_noise(float noise) { _baroAltNoise.set_and_save(noise); };

    /**
     * @brief Set EKF3 enable flag (for Replay tool)
     * 
     * @details Allows the Replay tool to control EKF3 enable state for log
     * analysis and performance evaluation. This method bypasses normal parameter
     * validation and is intended for offline analysis tools only.
     * 
     * **Replay Tool Integration:**
     * - Enables/disables EKF3 during log replay analysis
     * - Allows comparison of different EKF configurations
     * - Supports automated parameter tuning and optimization
     * - Enables performance regression testing
     * 
     * **Usage Restrictions:**
     * - Intended for Replay tool use only, not for flight operations
     * - Should not be used in flight control code
     * - Parameter change may not take effect until filter restart
     * - May have different behavior than normal parameter setting
     * 
     * @param[in] enable EKF3 enable state (true=enabled, false=disabled)
     * 
     * @warning This method is intended for offline analysis tools only.
     * Do not use in flight control applications.
     * 
     * @note This method provides direct parameter access for analysis tools
     * that need to modify EKF configuration dynamically.
     * 
     * @see get_enable() for reading current enable state
     * @see _enable parameter for normal parameter-based control
     */
    void set_enable(bool enable) { _enable.set_enable(enable); }

    /**
     * @brief Get EKF3 enable parameter state
     * 
     * @details Returns the current state of the EKF3 enable parameter, indicating
     * whether EKF3 is configured to run. This does not indicate whether EKF3
     * is currently running or healthy, only whether it is enabled in configuration.
     * 
     * **Enable State Interpretation:**
     * - **true**: EKF3 is enabled and should be running if conditions allow
     * - **false**: EKF3 is disabled and will not start or provide estimates
     * 
     * **Usage Applications:**
     * - **System Status**: Check if EKF3 is configured to run
     * - **Diagnostic Tools**: Verify EKF3 configuration during troubleshooting
     * - **Parameter Validation**: Confirm enable state matches expectations
     * - **Ground Control**: Display EKF3 configuration status
     * 
     * **Related Status Checks:**
     * - Use healthy() to check if EKF3 is running and providing valid estimates
     * - Use getFilterStatus() for detailed operational status
     * - Use activeCores() to determine how many cores are actually running
     * 
     * @return true if EKF3 is enabled, false if disabled
     * 
     * @note This only indicates configuration state, not operational status.
     * A disabled EKF3 will not provide any state estimates.
     * 
     * @see set_enable() for setting enable state (Replay tool use)
     * @see healthy() for operational health status
     * @see _enable parameter for configuration details
     */
    bool get_enable(void) const { return bool(_enable.get()); }
    
    /**
     * @brief Check if lane switching would improve filter performance
     * 
     * @details Evaluates whether switching to a different EKF core (lane) would
     * reduce normalized innovations and improve overall filter performance. This
     * method is called when the vehicle code is about to trigger an EKF failsafe
     * to determine if switching lanes could avoid the failsafe condition.
     * 
     * **Lane Switching Logic:**
     * - Compares innovation test ratios across all available cores
     * - Calculates relative error scores for each core
     * - Identifies cores with better performance than current primary
     * - Considers core alignment and stability requirements
     * 
     * **Performance Metrics:**
     * - **Innovation Ratios**: Measurement consistency across sensor types
     * - **Error Scores**: Combined health metrics for each core
     * - **Stability Indicators**: Core performance over time
     * - **Alignment Status**: Filter initialization and convergence state
     * 
     * **Switching Criteria:**
     * - Alternative core must have significantly better error score
     * - New core must be properly initialized and aligned
     * - Performance improvement must exceed threshold for switching
     * - Core must be stable over minimum time period
     * 
     * **Failsafe Avoidance:**
     * If a better lane is identified:
     * - Automatic lane switch may be performed
     * - EKF failsafe trigger may be delayed or avoided
     * - System continues with improved filter performance
     * - Reduces flight disruption from filter problems
     * 
     * **Applications:**
     * - **Failsafe Mitigation**: Avoid EKF failsafes through lane switching
     * - **Performance Optimization**: Use best available filter core
     * - **Fault Tolerance**: Recover from temporary core performance issues
     * - **System Reliability**: Maintain navigation accuracy during sensor problems
     * 
     * **Lane Switch Process:**
     * 1. Calculate error scores for all cores
     * 2. Compare relative performance metrics
     * 3. Verify switching criteria are met
     * 4. Perform lane switch if beneficial
     * 5. Update primary core selection
     * 6. Log lane switch event for analysis
     * 
     * @warning Lane switching should only be performed when it provides clear
     * performance improvement to avoid unnecessary navigation discontinuities.
     * 
     * @note This method implements intelligent lane switching to maintain
     * navigation performance during challenging conditions.
     * 
     * @see switchLane() for manual lane switching
     * @see getPrimaryCoreIndex() for current primary core information
     * @see _err_thresh parameter for lane switching threshold
     */
    void checkLaneSwitch(void);

    /**
     * @brief Switch to specified EKF core lane
     * 
     * @details Manually switches the primary EKF core to the specified lane index.
     * This provides direct control over core selection and is used both for
     * automatic lane switching algorithms and manual override operations.
     * 
     * **Lane Switch Process:**
     * 1. **Validation**: Verify new lane index is valid and core is available
     * 2. **State Capture**: Record current primary core state for reset tracking
     * 3. **Reset Data Update**: Calculate state differences between cores
     * 4. **Primary Update**: Change primary core to new lane
     * 5. **Event Logging**: Record lane switch event with timing and reason
     * 6. **Status Update**: Update core selection tracking variables
     * 
     * **State Discontinuities:**
     * Lane switching may cause discontinuities in:
     * - Position estimates (tracked by reset data)
     * - Velocity estimates (tracked by reset data)
     * - Yaw angle estimates (tracked by reset data)
     * - Innovation statistics and health metrics
     * 
     * **Reset Data Management:**
     * The system tracks state changes due to lane switching:
     * - Position resets: Available via getLastPosNorthEastReset()
     * - Velocity resets: Available via getLastVelNorthEastReset()
     * - Yaw resets: Available via getLastYawResetAngle()
     * - Timing information: Reset timestamps for consumer tracking
     * 
     * **Safety Considerations:**
     * - Only switch to properly initialized and aligned cores
     * - Verify new core has reasonable state estimates
     * - Monitor for excessive state discontinuities
     * - Log all lane switches for post-flight analysis
     * 
     * **Applications:**
     * - **Automatic Switching**: Called by checkLaneSwitch() for performance optimization
     * - **Manual Override**: Operator-commanded lane selection
     * - **Failsafe Recovery**: Switch away from failing core
     * - **Testing**: Evaluate different core performance characteristics
     * 
     * **Validation Requirements:**
     * - new_lane_index must be < num_cores
     * - Target core must be allocated and running
     * - Target core should be initialized and healthy
     * - Switch should provide performance benefit
     * 
     * @param[in] new_lane_index Index of EKF core to switch to (0 to num_cores-1)
     * 
     * @warning Lane switching creates navigation discontinuities that must be
     * handled appropriately by flight control systems.
     * 
     * @note Lane switching is automatically rate-limited to prevent excessive
     * switching that could degrade navigation performance.
     * 
     * @see checkLaneSwitch() for automatic lane switching logic
     * @see getPrimaryCoreIndex() for current primary core
     * @see updateLaneSwitchYawResetData() for yaw reset tracking
     */
    void switchLane(uint8_t new_lane_index);

    /**
     * @brief Request EKF yaw angle reset
     * 
     * @details Initiates a yaw angle reset operation to correct heading estimation
     * problems. This method is called when the vehicle code is about to trigger
     * an EKF failsafe due to yaw-related issues and attempts to recover by
     * resetting the yaw reference.
     * 
     * **Yaw Reset Triggers:**
     * - **Innovation Failures**: Persistent yaw measurement inconsistencies
     * - **Compass Problems**: Magnetometer failures or interference
     * - **GPS Heading Issues**: GPS course-over-ground problems  
     * - **External Yaw Faults**: External heading sensor failures
     * - **Filter Divergence**: Yaw estimate drift beyond acceptable limits
     * 
     * **Reset Methods:**
     * - **Compass Reset**: Re-initialize heading from magnetometer
     * - **GPS Heading**: Use GPS course-over-ground for heading reference
     * - **EKF-GSF**: Use EKF-GPS-Sensor-Fusion yaw estimator if available
     * - **External Sources**: Reset from external navigation systems
     * - **Default Heading**: Use predetermined heading if other sources fail
     * 
     * **Reset Process:**
     * 1. **Source Selection**: Choose best available yaw reference
     * 2. **Validation**: Verify new yaw reference is reasonable
     * 3. **State Update**: Apply yaw correction to filter states
     * 4. **Covariance Reset**: Reset yaw-related covariance terms
     * 5. **Innovation Reset**: Clear yaw innovation accumulators
     * 6. **Event Logging**: Record reset event for analysis
     * 
     * **Failsafe Avoidance:**
     * Successful yaw reset may:
     * - Restore yaw measurement consistency
     * - Prevent EKF failsafe activation
     * - Maintain autonomous navigation capability
     * - Avoid flight mode degradation
     * 
     * **Safety Considerations:**
     * - Large yaw resets may indicate serious compass problems
     * - Frequent yaw resets suggest underlying sensor issues
     * - Reset magnitude should be logged and monitored
     * - May require operator attention for persistent problems
     * 
     * **Applications:**
     * - **Compass Failure Recovery**: Restore heading after compass problems
     * - **Magnetic Interference**: Reset heading in magnetically noisy environments
     * - **GPS Heading Loss**: Recover from GPS heading reference problems
     * - **Filter Recovery**: Restore normal operation after divergence
     * 
     * **Reset Limitations:**
     * - Cannot correct for systematic sensor errors
     * - May not resolve underlying hardware problems
     * - Limited effectiveness without valid yaw reference sources
     * - Repeated resets may indicate unresolvable issues
     * 
     * @warning Frequent yaw resets indicate serious heading estimation problems
     * that may require hardware inspection or replacement.
     * 
     * @note Yaw reset effectiveness depends on availability of reliable heading
     * reference sources such as GPS or magnetometer.
     * 
     * @see getLastYawResetAngle() for yaw reset tracking
     * @see _gsfResetMaxCount parameter for reset limit configuration
     * @see using_noncompass_for_yaw() for yaw source information
     */
    void requestYawReset(void);

    /**
     * @brief Set sensor source configuration
     * 
     * @details Configures which sensor source set to use for position, velocity,
     * and yaw measurements. This allows dynamic switching between different
     * sensor configurations for enhanced redundancy and flexibility.
     * 
     * **Source Set Configuration:**
     * - **0 = Primary**: Main sensor configuration (typically GPS + compass)
     * - **1 = Secondary**: Backup sensor configuration (alternate GPS + compass)  
     * - **2 = Tertiary**: Third sensor configuration (external nav systems)
     * 
     * **Sensor Categories:**
     * - **Position Sources**: GPS receivers, external navigation systems
     * - **Velocity Sources**: GPS velocity, external velocity measurements
     * - **Yaw Sources**: Compass, GPS heading, external yaw sensors
     * 
     * **Dynamic Source Switching:**
     * - Enables runtime switching between sensor configurations
     * - Supports automatic failover to backup sensors
     * - Allows mission-specific sensor selection
     * - Provides redundancy for safety-critical operations
     * 
     * **Applications:**
     * - **Sensor Redundancy**: Switch to backup sensors during failures
     * - **Mission Phases**: Different sensors for different flight phases
     * - **Environmental Adaptation**: Adapt to GPS-denied or magnetically noisy areas
     * - **Testing**: Evaluate different sensor combinations
     * 
     * **Source Set Management:**
     * Source sets are defined by:
     * - AP_NavEKF_Source configuration parameters
     * - Individual sensor priorities and assignments
     * - Automatic source selection algorithms
     * - Manual operator overrides
     * 
     * @param[in] source_set_idx Source set index (0=primary, 1=secondary, 2=tertiary)
     * 
     * @note Source switching may cause temporary navigation discontinuities
     * during the transition period.
     * 
     * @see AP_NavEKF_Source for source configuration management
     * @see get_active_source_set() for current active source information
     */
    void setPosVelYawSourceSet(uint8_t source_set_idx);

    /**
     * @brief Write EKF3 information to onboard data logs
     * 
     * @details Outputs comprehensive EKF3 state information, performance metrics,
     * and diagnostic data to the flight data logging system. This provides
     * detailed information for post-flight analysis and performance evaluation.
     * 
     * **Logged Information Categories:**
     * - **State Estimates**: Position, velocity, attitude, biases
     * - **Innovation Data**: Measurement residuals and consistency tests
     * - **Health Metrics**: Filter performance and sensor status
     * - **Core Information**: Multi-core status and lane switching events
     * - **Timing Data**: Processing performance and loop timing
     * - **Sensor Data**: Raw measurements and fusion status  
     * 
     * **Log Message Types:**
     * - **XKF0**: Filter status and health indicators
     * - **XKF1**: Position and velocity estimates
     * - **XKF2**: Attitude and angular rates
     * - **XKF3**: Innovation test ratios and sensor health
     * - **XKF4**: Detailed core information and diagnostics
     * - **XKFS**: EKF-GSF yaw estimator data (when enabled)
     * 
     * **Logging Configuration:**
     * Controlled by _log_level parameter:
     * - **ALL**: Complete logging of all EKF3 data
     * - **XKF4**: Basic logging plus detailed core data
     * - **XKF4_GSF**: XKF4 plus EKF-GSF data
     * - **NONE**: Minimal logging for bandwidth conservation
     * 
     * **Performance Considerations:**
     * - High-rate logging may impact system performance
     * - Selective logging reduces storage and bandwidth requirements
     * - Log compression available for efficient storage
     * - Rate limiting prevents log overflow conditions
     * 
     * **Analysis Applications:**
     * - **Performance Tuning**: Optimize filter parameters
     * - **Failure Analysis**: Investigate navigation problems
     * - **Sensor Validation**: Verify sensor performance
     * - **Algorithm Development**: Support research and development
     * 
     * @note This method is typically called by the logging scheduler system
     * rather than directly by user code.
     * 
     * @see _log_level parameter for logging verbosity control
     * @see AP_Logger for flight data logging system
     */
    void Log_Write();

    /**
     * @brief Check if using non-compass yaw source
     * 
     * @details Determines whether the EKF3 is currently using (fusing) a yaw
     * source other than the magnetometer compass for heading estimation.
     * This indicates reliance on alternative heading references.
     * 
     * **Non-Compass Yaw Sources:**
     * - **GPS Heading**: Course-over-ground from GPS velocity
     * - **External Yaw**: Yaw measurements from external sensors
     * - **Visual Odometry**: Heading from visual-inertial systems
     * - **Wheel Odometry**: Heading from ground vehicle kinematics
     * - **EKF-GSF**: Heading from EKF-GPS-Sensor-Fusion estimator
     * 
     * **Usage Scenarios:**
     * - **Compass Failure**: Magnetometer malfunction or interference
     * - **Magnetic Environment**: Areas with strong magnetic disturbances
     * - **Indoor Flight**: GPS-based heading in GPS-available indoor spaces
     * - **Precision Operations**: Higher-accuracy heading sources available
     * 
     * **System Implications:**
     * - May affect compass calibration procedures
     * - Influences pre-arm check requirements
     * - Affects backup navigation system selection
     * - Impacts failsafe behavior and recovery actions
     * 
     * **Applications:**
     * - **System Status**: Determine active heading source for displays
     * - **Navigation Planning**: Assess heading accuracy for mission planning
     * - **Failure Detection**: Monitor for compass-related problems
     * - **Mode Selection**: Enable/disable compass-dependent flight modes
     * 
     * @return true if using non-compass yaw source, false if using compass
     * 
     * @note Non-compass yaw sources may have different accuracy characteristics
     * and operational limitations compared to magnetometer-based heading.
     * 
     * @see using_extnav_for_yaw() for external navigation yaw usage
     * @see use_compass() for compass usage status
     */
    bool using_noncompass_for_yaw() const;

    /**
     * @brief Check if using external navigation for yaw
     * 
     * @details Determines whether the EKF3 is currently using (fusing) external
     * navigation system measurements for yaw angle estimation. This indicates
     * integration with external positioning and heading systems.
     * 
     * **External Navigation Yaw Sources:**
     * - **Motion Capture**: Optical tracking system heading
     * - **RTK GPS**: Dual-antenna GPS heading measurements
     * - **External INS**: High-grade inertial navigation system
     * - **UWB Systems**: Ultra-wideband positioning with heading
     * - **LIDAR SLAM**: Simultaneous localization and mapping heading
     * 
     * **External Yaw Characteristics:**
     * - **High Accuracy**: Often more accurate than compass-based heading
     * - **Absolute Reference**: True heading rather than magnetic heading
     * - **Environment Independence**: Not affected by magnetic interference
     * - **Limited Availability**: May not be available in all environments
     * 
     * **Integration Benefits:**
     * - **Precision Operations**: Centimeter-level heading accuracy
     * - **Magnetic Immunity**: Operation in magnetically challenging environments
     * - **Rapid Initialization**: Fast heading acquisition during startup
     * - **Absolute Reference**: True north reference independent of declination
     * 
     * **Applications:**
     * - **Precision Landing**: High-accuracy approach and touchdown
     * - **Formation Flight**: Accurate relative positioning and heading
     * - **Indoor Navigation**: Heading reference in GPS/compass-denied areas
     * - **Research Platforms**: Ground truth heading for algorithm validation
     * 
     * **System Configuration:**
     * External navigation yaw usage depends on:
     * - External navigation system availability and health
     * - EKF3 source configuration parameters
     * - External measurement quality and consistency
     * - Fallback behavior when external source fails
     * 
     * @return true if using external navigation for yaw, false otherwise
     * 
     * @note External navigation yaw provides high accuracy but may have
     * limited availability depending on the external system.
     * 
     * @see using_noncompass_for_yaw() for all non-compass yaw sources
     * @see writeExtNavData() for external navigation data input
     */
    bool using_extnav_for_yaw() const;

    /**
     * @brief Check if configured to use GPS for horizontal position
     * 
     * @details Determines whether the EKF3 is configured to use GPS measurements
     * for horizontal (X-Y) position estimation. This indicates the primary
     * position reference source for navigation.
     * 
     * **GPS Position Configuration:**
     * - Determined by source selection parameters
     * - May be dynamically switchable between sources
     * - Affects navigation accuracy and availability
     * - Influences failsafe and backup behavior
     * 
     * **Alternative Position Sources:**
     * When GPS is not configured for position:
     * - **External Navigation**: Motion capture, UWB, etc.
     * - **Visual Odometry**: Camera-based position estimation
     * - **Wheel Odometry**: Ground vehicle dead-reckoning
     * - **Optical Flow**: Relative position estimation
     * 
     * **Configuration Implications:**
     * - **Pre-arm Checks**: GPS health requirements for arming
     * - **Flight Modes**: GPS-dependent mode availability
     * - **Failsafe Behavior**: Actions when GPS position fails
     * - **Navigation Accuracy**: Expected position accuracy levels
     * 
     * **System Planning:**
     * GPS position configuration affects:
     * - Mission planning requirements and constraints
     * - Backup navigation system selection
     * - Operational environment limitations
     * - Safety system design and thresholds
     * 
     * **Applications:**
     * - **System Status**: Display primary position source
     * - **Mode Selection**: Enable/disable GPS-dependent modes
     * - **Performance Assessment**: Set position accuracy expectations
     * - **Failure Planning**: Determine backup position sources
     * 
     * @return true if configured to use GPS for horizontal position, false otherwise
     * 
     * @note This indicates configuration, not current operational status.
     * GPS may be configured but not currently available or healthy.
     * 
     * @see AP_NavEKF_Source for position source configuration
     * @see getPosNE() for current position estimates and validity
     */
    bool configuredToUseGPSForPosXY(void) const;
    
    /**
     * @brief Set default airspeed for synthetic airspeed estimation
     * 
     * @details Provides default equivalent airspeed and uncertainty values to be
     * used when measured airspeed is required but not available. This enables
     * airspeed-dependent operations when no physical airspeed sensor is present.
     * 
     * **Synthetic Airspeed Applications:**
     * - **Fixed-Wing Aircraft**: Enable airspeed-dependent flight modes
     * - **Wind Estimation**: Provide airspeed reference for wind calculation
     * - **Performance Optimization**: Enable airspeed-based control algorithms
     * - **Sensor Backup**: Replace failed airspeed sensor measurements
     * 
     * **Default Airspeed Considerations:**
     * - **airspeed**: Typical airspeed for vehicle type and mission (m/s)
     * - **uncertainty**: 1-sigma airspeed uncertainty reflecting accuracy (m/s)
     * - Should represent expected airspeed during normal operations
     * - Uncertainty should account for airspeed variation and estimation errors
     * 
     * **Airspeed Estimation Method:**
     * - Uses GPS ground speed and estimated wind velocity
     * - Applies vehicle attitude to estimate true airspeed
     * - Incorporates default airspeed as prior knowledge
     * - Accounts for measurement and estimation uncertainties
     * 
     * **Parameter Selection Guidelines:**
     * - **Light Aircraft**: 15-25 m/s airspeed, 3-5 m/s uncertainty
     * - **Commercial UAV**: 20-30 m/s airspeed, 2-4 m/s uncertainty
     * - **Racing Drone**: 10-40 m/s airspeed, 5-10 m/s uncertainty
     * - **Slow Flight**: 5-15 m/s airspeed, 2-3 m/s uncertainty
     * 
     * **Integration with Wind Estimation:**
     * Default airspeed helps constrain wind estimation:
     * - Provides airspeed prior for wind calculation algorithms
     * - Improves wind estimation convergence and accuracy  
     * - Enables wind estimation during flight without airspeed sensor
     * - Reduces wind estimation uncertainty in GPS-only configurations
     * 
     * **Usage Scenarios:**
     * - **Airspeed Sensor Failure**: Automatic fallback to synthetic airspeed
     * - **Cost Reduction**: Eliminate airspeed sensor for simple applications
     * - **Redundancy**: Backup airspeed when sensor readings are questionable
     * - **Research**: Evaluate airspeed-independent flight algorithms
     * 
     * @param[in] airspeed Default equivalent airspeed in m/s
     * @param[in] uncertainty 1-sigma airspeed uncertainty in m/s
     * 
     * @note Synthetic airspeed is less accurate than measured airspeed and
     * should be used with appropriate uncertainty margins.
     * 
     * @see getAirSpdVec() for airspeed vector estimation
     * @see getWind() for wind velocity estimation
     */
    void writeDefaultAirSpeed(float airspeed, float uncertainty);

    /**
     * @brief Convert parameters from previous versions
     * 
     * @details Handles parameter format changes and migrations when upgrading
     * between different EKF3 firmware versions. This ensures backward
     * compatibility and proper parameter conversion during system updates.
     * 
     * **Parameter Conversion Types:**
     * - **Format Changes**: Data type or range modifications
     * - **Parameter Renaming**: Updates to parameter naming conventions
     * - **Default Value Updates**: Changes to recommended default values
     * - **Parameter Reorganization**: Structural changes to parameter groups
     * 
     * **Conversion Process:**
     * 1. **Version Detection**: Identify current parameter schema version
     * 2. **Migration Path**: Determine required conversion steps
     * 3. **Value Translation**: Convert parameter values to new format
     * 4. **Validation**: Verify converted parameters are within valid ranges
     * 5. **Storage Update**: Save converted parameters to persistent storage
     * 6. **Version Update**: Mark parameters as current version
     * 
     * **Supported Conversions:**
     * - **EKF2 to EKF3**: Migration from NavEKF2 parameter format
     * - **Version Updates**: Parameter changes within EKF3 versions
     * - **Unit Changes**: Conversion between different measurement units
     * - **Range Updates**: Scaling for changed parameter ranges
     * 
     * **Safety Considerations:**
     * - Maintains flight safety during parameter migration
     * - Preserves user tuning when possible  
     * - Uses safe defaults when direct conversion not possible
     * - Logs conversion events for verification
     * 
     * **Applications:**
     * - **Firmware Updates**: Automatic parameter migration during upgrades
     * - **System Migration**: Moving from EKF2 to EKF3 systems
     * - **Parameter Import**: Loading parameters from different versions
     * - **Development**: Support for parameter schema evolution
     * 
     * @note This method is typically called automatically during system
     * initialization and should not require manual invocation.
     * 
     * @warning Parameter conversion is a one-way process and cannot be undone.
     * Backup original parameters before firmware updates if rollback is needed.
     * 
     * @see AP_Param for parameter system architecture
     * @see var_info for current parameter schema definition
     */
    void convert_parameters();

    /**
     * @brief Check if yaw alignment is complete
     * 
     * @details Determines whether the EKF3 has successfully completed yaw angle
     * alignment during the initialization process. Yaw alignment is critical
     * for accurate heading estimation and navigation performance.
     * 
     * **Yaw Alignment Process:**
     * - **Compass Alignment**: Magnetometer-based heading initialization
     * - **GPS Heading**: Course-over-ground heading from GPS velocity
     * - **External Sources**: Heading from external navigation systems
     * - **EKF-GSF**: Heading from GPS-Sensor-Fusion yaw estimator
     * 
     * **Alignment Requirements:**
     * - Sufficient sensor data for heading determination
     * - Consistent measurements across multiple sensor types
     * - Vehicle motion for GPS-based heading (if used)
     * - Stable sensor readings without excessive noise
     * 
     * **Completion Criteria:**
     * - Yaw angle estimate has converged to stable value
     * - Yaw uncertainty has decreased below threshold
     * - Compass calibration is valid (if using compass)
     * - GPS heading is consistent (if using GPS)
     * 
     * **System Implications:**
     * When yaw alignment is NOT complete:
     * - Position accuracy may be degraded
     * - Some flight modes may be restricted
     * - Navigation performance may be suboptimal
     * - Pre-arm checks may prevent vehicle arming
     * 
     * **Applications:**
     * - **Pre-arm Checks**: Verify system readiness before flight
     * - **Flight Mode Selection**: Enable heading-dependent modes
     * - **Navigation Initialization**: Confirm heading reference validity
     * - **System Status**: Display initialization progress
     * 
     * **Troubleshooting:**
     * If yaw alignment fails to complete:
     * - Check compass calibration and mounting
     * - Verify GPS reception and velocity availability
     * - Ensure vehicle motion for GPS heading
     * - Check for magnetic interference sources
     * 
     * @return true if yaw alignment is complete, false if still in progress
     * 
     * @note Yaw alignment typically occurs during the first few seconds to
     * minutes after system startup, depending on sensor availability.
     * 
     * @see pre_arm_check() for comprehensive pre-flight validation
     * @see using_noncompass_for_yaw() for yaw source information
     */
    bool yawAlignmentComplete(void) const;

    /**
     * @brief Check if state estimates are degraded by vibration
     * 
     * @details Determines whether excessive vehicle vibration is significantly
     * degrading EKF3 state estimation performance. High vibration levels can
     * corrupt sensor measurements and reduce navigation accuracy.
     * 
     * **Vibration Effects on EKF3:**
     * - **IMU Sensor Noise**: Increased accelerometer and gyroscope noise
     * - **State Estimation**: Degraded position and velocity accuracy
     * - **Innovation Variance**: Increased measurement-prediction mismatches
     * - **Filter Stability**: Potential filter divergence in extreme cases
     * 
     * **Vibration Detection Methods:**
     * - **Accelerometer Clipping**: Detection of sensor saturation events
     * - **IMU Consistency**: Cross-sensor correlation analysis
     * - **Innovation Monitoring**: Increased innovation test ratios
     * - **Frequency Analysis**: High-frequency vibration content detection
     * 
     * **Vibration Sources:**
     * - **Propellers**: Unbalanced or damaged propellers
     * - **Motors**: Worn bearings or unbalanced rotors
     * - **Airframe**: Loose components or structural resonance
     * - **External**: Wind gusts or turbulence effects
     * 
     * **Performance Impact:**
     * When vibration-affected:
     * - Position hold accuracy decreases
     * - Altitude control becomes less precise
     * - Navigation waypoint tracking degrades
     * - Landing approach accuracy reduces
     * 
     * **Mitigation Strategies:**
     * - **Hardware**: Improve vibration isolation and mounting
     * - **Software**: Increase process noise to accommodate vibration
     * - **Operational**: Reduce aggressive maneuvers during vibration
     * - **Maintenance**: Address mechanical vibration sources
     * 
     * **Applications:**
     * - **Health Monitoring**: Alert operators to vibration problems
     * - **Performance Assessment**: Explain navigation degradation
     * - **Maintenance Planning**: Schedule vibration isolation improvements
     * - **Flight Planning**: Avoid aggressive maneuvers when vibration-affected
     * 
     * **System Response:**
     * EKF3 may automatically:
     * - Increase process noise parameters
     * - Reduce trust in IMU measurements
     * - Switch to more conservative estimation modes
     * - Generate health warnings for operators
     * 
     * @return true if state estimates are significantly degraded by vibration
     * 
     * @warning High vibration levels can lead to navigation failures and
     * should be addressed through mechanical improvements.
     * 
     * @note Vibration assessment is based on real-time sensor analysis and
     * may vary with flight conditions and vehicle configuration.
     * 
     * @see healthy() for overall filter health assessment
     * @see getFilterStatus() for detailed performance metrics
     */
    bool isVibrationAffected() const;

    /**
     * @brief Get EKF-GSF yaw estimator instance
     * 
     * @details Returns a constant pointer to the EKF-GPS-Sensor-Fusion (EKF-GSF)
     * yaw estimator instance used for independent yaw angle estimation. This
     * estimator provides backup yaw estimates and supports yaw reset operations.
     * 
     * **EKF-GSF Yaw Estimator:**
     * - **Independent Estimation**: Separate from main EKF3 yaw estimation
     * - **GPS-Based**: Uses GPS velocity and sensor fusion for yaw
     * - **Backup Reference**: Provides alternative yaw source during problems
     * - **Reset Support**: Enables yaw reset operations when main filter fails
     * 
     * **Estimator Features:**
     * - Multiple hypothesis tracking for robust yaw estimation
     * - GPS velocity-based heading calculation
     * - Gyroscope integration for short-term accuracy
     * - Innovation-based quality assessment
     * 
     * **Applications:**
     * - **Yaw Reset Operations**: Provide reference for yaw angle resets
     * - **Compass Validation**: Cross-check compass-based yaw estimates
     * - **Diagnostic Analysis**: Evaluate yaw estimation performance
     * - **Research**: Advanced yaw estimation algorithm development
     * 
     * **Usage Example:**
     * ```cpp
     * const EKFGSF_yaw *gsf = ekf.get_yawEstimator();
     * if (gsf != nullptr) {
     *     float gsf_yaw, gsf_variance;
     *     if (gsf->getYawData(gsf_yaw, gsf_variance)) {
     *         // Use EKF-GSF yaw estimate
     *     }
     * }
     * ```
     * 
     * **Availability:**
     * - EKF-GSF may not be available on all cores
     * - Depends on _gsfRunMask parameter configuration
     * - Requires sufficient GPS velocity for operation
     * - May be disabled to conserve computational resources
     * 
     * **Integration with Main EKF:**
     * - Operates independently of main EKF3 estimation
     * - Used for yaw reset decisions and validation
     * - May influence primary yaw source selection
     * - Provides fallback during compass or yaw sensor failures
     * 
     * @return Constant pointer to EKFGSF_yaw instance, or nullptr if not available
     * 
     * @note The returned pointer may be nullptr if EKF-GSF is not configured
     * or not available for the current core configuration.
     * 
     * @see EKFGSF_yaw class for detailed estimator interface
     * @see _gsfRunMask parameter for EKF-GSF enable configuration
     * @see requestYawReset() for yaw reset operations using EKF-GSF
     */
    const EKFGSF_yaw *get_yawEstimator(void) const;

private:
    class AP_DAL &dal;

    uint8_t num_cores; // number of allocated cores
    uint8_t primary;   // current primary core
    NavEKF3_core *core = nullptr;

    uint32_t _frameTimeUsec;        // time per IMU frame
    uint8_t  _framesPerPrediction;  // expected number of IMU frames per prediction
  
    // values for EK3_LOG_LEVEL
    enum class LogLevel {
        ALL = 0,
        XKF4 = 1,
        XKF4_GSF = 2,
        NONE = 3
    };

    // EKF Mavlink Tuneable Parameters
    AP_Int8  _enable;               // zero to disable EKF3
    AP_Float _gpsHorizVelNoise;     // GPS horizontal velocity measurement noise : m/s
    AP_Float _gpsVertVelNoise;      // GPS vertical velocity measurement noise : m/s
    AP_Float _gpsHorizPosNoise;     // GPS horizontal position measurement noise m
    AP_Float _baroAltNoise;         // Baro height measurement noise : m
    AP_Float _magNoise;             // magnetometer measurement noise : gauss
    AP_Float _easNoise;             // equivalent airspeed measurement noise : m/s
    AP_Float _windVelProcessNoise;  // wind velocity state process noise : m/s^2
    AP_Float _wndVarHgtRateScale;   // scale factor applied to wind process noise due to height rate
    AP_Float _magEarthProcessNoise; // Earth magnetic field process noise : gauss/sec
    AP_Float _magBodyProcessNoise;  // Body magnetic field process noise : gauss/sec
    AP_Float _gyrNoise;             // gyro process noise : rad/s
    AP_Float _accNoise;             // accelerometer process noise : m/s^2
    AP_Float _gyroBiasProcessNoise; // gyro bias state process noise : rad/s
    AP_Float _accelBiasProcessNoise;// accel bias state process noise : m/s^2
    AP_Int16 _hgtDelay_ms;          // effective average delay of Height measurements relative to inertial measurements (msec)
    AP_Int16  _gpsVelInnovGate;     // Percentage number of standard deviations applied to GPS velocity innovation consistency check
    AP_Int16  _gpsPosInnovGate;     // Percentage number of standard deviations applied to GPS position innovation consistency check
    AP_Int16  _hgtInnovGate;        // Percentage number of standard deviations applied to height innovation consistency check
    AP_Int16  _magInnovGate;        // Percentage number of standard deviations applied to magnetometer innovation consistency check
    AP_Int16  _tasInnovGate;        // Percentage number of standard deviations applied to true airspeed innovation consistency check
    AP_Int8  _magCal;               // Sets activation condition for in-flight magnetometer calibration
    AP_Int8 _gpsGlitchRadiusMax;    // Maximum allowed discrepancy between inertial and GPS Horizontal position before GPS glitch is declared : m
    AP_Float _flowNoise;            // optical flow rate measurement noise
    AP_Int16  _flowInnovGate;       // Percentage number of standard deviations applied to optical flow innovation consistency check
    AP_Int8  _flowDelay_ms;         // effective average delay of optical flow measurements rel to IMU (msec)
    AP_Int16  _rngInnovGate;        // Percentage number of standard deviations applied to range finder innovation consistency check
    AP_Float _maxFlowRate;          // Maximum flow rate magnitude that will be accepted by the filter
    AP_Float _rngNoise;             // Range finder noise : m
    AP_Int8 _gpsCheck;              // Bitmask controlling which preflight GPS checks are bypassed
    AP_Int8 _imuMask;               // Bitmask of IMUs to instantiate EKF3 for
    AP_Int16 _gpsCheckScaler;       // Percentage increase to be applied to GPS pre-flight accuracy and drift thresholds
    AP_Float _noaidHorizNoise;      // horizontal position measurement noise assumed when synthesised zero position measurements are used to constrain attitude drift : m
    AP_Float _yawNoise;             // magnetic yaw measurement noise : rad
    AP_Int16 _yawInnovGate;         // Percentage number of standard deviations applied to magnetic yaw innovation consistency check
    AP_Int8 _tauVelPosOutput;       // Time constant of output complementary filter : csec (centi-seconds)
    AP_Int8 _useRngSwHgt;           // Maximum valid range of the range finder as a percentage of the maximum range specified by the sensor driver
    AP_Float _terrGradMax;          // Maximum terrain gradient below the vehicle
    AP_Float _rngBcnNoise;          // Range beacon measurement noise (m)
    AP_Int16 _rngBcnInnovGate;      // Percentage number of standard deviations applied to range beacon innovation consistency check
    AP_Int8  _rngBcnDelay_ms;       // effective average delay of range beacon measurements rel to IMU (msec)
    AP_Float _useRngSwSpd;          // Maximum horizontal ground speed to use range finder as the primary height source (m/s)
    AP_Float _accBiasLim;           // Accelerometer bias limit (m/s/s)
    AP_Int8 _magMask;               // Bitmask forcing specific EKF core instances to use simple heading magnetometer fusion.
    AP_Int8 _originHgtMode;         // Bitmask controlling post alignment correction and reporting of the EKF origin height.
    AP_Float _visOdmVelErrMax;      // Observation 1-STD velocity error assumed for visual odometry sensor at lowest reported quality (m/s)
    AP_Float _visOdmVelErrMin;      // Observation 1-STD velocity error assumed for visual odometry sensor at highest reported quality (m/s)
    AP_Float _wencOdmVelErr;        // Observation 1-STD velocity error assumed for wheel odometry sensor (m/s)
    AP_Int8  _flowUse;              // Controls if the optical flow data is fused into the main navigation estimator and/or the terrain estimator.
    AP_Float _hrt_filt_freq;        // frequency of output observer height rate complementary filter in Hz
    AP_Int16 _mag_ef_limit;         // limit on difference between WMM tables and learned earth field.
    AP_Int8 _gsfRunMask;            // mask controlling which EKF3 instances run a separate EKF-GSF yaw estimator
    AP_Int8 _gsfUseMask;            // mask controlling which EKF3 instances will use EKF-GSF yaw estimator data to assit with yaw resets
    AP_Int8 _gsfResetMaxCount;      // maximum number of times the EKF3 is allowed to reset it's yaw to the EKF-GSF estimate
    AP_Float _err_thresh;           // lanes have to be consistently better than the primary by at least this threshold to reduce their overall relativeCoreError
    AP_Int32 _affinity;             // bitmask of sensor affinity options
    AP_Float _dragObsNoise;         // drag specific force observatoin noise (m/s/s)**2
    AP_Float _ballisticCoef_x;      // ballistic coefficient measured for flow in X body frame directions
    AP_Float _ballisticCoef_y;      // ballistic coefficient measured for flow in Y body frame directions
    AP_Float _momentumDragCoef;     // lift rotor momentum drag coefficient
    AP_Int8 _betaMask;              // Bitmask controlling when sideslip angle fusion is used to estimate non wind states
    AP_Float _ognmTestScaleFactor;  // Scale factor applied to the thresholds used by the on ground not moving test
    AP_Float _baroGndEffectDeadZone;// Dead zone applied to positive baro height innovations when in ground effect (m)
    AP_Int8 _primary_core;          // initial core number
    AP_Enum<LogLevel> _log_level;   // log verbosity level
    AP_Float _gpsVAccThreshold;     // vertical accuracy threshold to use GPS as an altitude source
    AP_Int32 _options;              // bit mask of processing options

    // enum for processing options
    enum class Option {
        JammingExpected     = (1<<0),
        ManualLaneSwitch   = (1<<1),
    };
    bool option_is_enabled(Option option) const {
        return (_options & (uint32_t)option) != 0;
    }

// Possible values for _flowUse
#define FLOW_USE_NONE    0
#define FLOW_USE_NAV     1
#define FLOW_USE_TERRAIN 2

    // Tuning parameters
    const float gpsNEVelVarAccScale = 0.05f;       // Scale factor applied to NE velocity measurement variance due to manoeuvre acceleration
    const float gpsDVelVarAccScale = 0.07f;        // Scale factor applied to vertical velocity measurement variance due to manoeuvre acceleration
    const float gpsPosVarAccScale = 0.05f;         // Scale factor applied to horizontal position measurement variance due to manoeuvre acceleration
    const float extNavVelVarAccScale = 0.05f;      // Scale factor applied to ext nav velocity measurement variance due to manoeuvre acceleration
    const uint16_t magDelay_ms = 60;               // Magnetometer measurement delay (msec)
    const uint16_t tasDelay_ms = 100;              // Airspeed measurement delay (msec)
    const uint16_t tiltDriftTimeMax_ms = 15000;    // Maximum number of ms allowed without any form of tilt aiding (GPS, flow, TAS, etc)
    const uint16_t posRetryTimeUseVel_ms = 10000;  // Position aiding retry time with velocity measurements (msec)
    const uint16_t posRetryTimeNoVel_ms = 7000;    // Position aiding retry time without velocity measurements (msec)
    const uint16_t hgtRetryTimeMode0_ms = 10000;   // Height retry time with vertical velocity measurement (msec)
    const uint16_t hgtRetryTimeMode12_ms = 5000;   // Height retry time without vertical velocity measurement (msec)
    const uint16_t tasRetryTime_ms = 5000;         // True airspeed timeout and retry interval (msec)
    const uint16_t dragFailTimeLimit_ms = 5000;    // Drag timeout (msec)
    const uint32_t magFailTimeLimit_ms = 10000;    // number of msec before a magnetometer failing innovation consistency checks is declared failed (msec)
    const float magVarRateScale = 0.005f;          // scale factor applied to magnetometer variance due to angular rate
    const float gyroBiasNoiseScaler = 2.0f;        // scale factor applied to gyro bias state process noise when on ground
    const uint16_t hgtAvg_ms = 100;                // average number of msec between height measurements
    const uint16_t betaAvg_ms = 100;               // average number of msec between synthetic sideslip measurements
    const float covTimeStepMax = 0.1f;             // maximum time (sec) between covariance prediction updates
    const float covDelAngMax = 0.05f;              // maximum delta angle between covariance prediction updates
    const float DCM33FlowMin = 0.71f;              // If Tbn(3,3) is less than this number, optical flow measurements will not be fused as tilt is too high.
    const float fScaleFactorPnoise = 1e-10f;       // Process noise added to focal length scale factor state variance at each time step
    const uint8_t flowTimeDeltaAvg_ms = 100;       // average interval between optical flow measurements (msec)
    const uint32_t flowIntervalMax_ms = 100;       // maximum allowable time between flow fusion events
    const float gndEffectBaroScaler = 4.0f;        // scaler applied to the barometer observation variance when ground effect mode is active
    const uint8_t gndGradientSigma = 50;           // RMS terrain gradient percentage assumed by the terrain height estimation
    const uint16_t fusionTimeStep_ms = 10;         // The minimum time interval between covariance predictions and measurement fusions in msec
    const uint8_t sensorIntervalMin_ms = 50;       // The minimum allowed time between measurements from any non-IMU sensor (msec)
    const uint8_t flowIntervalMin_ms = 20;         // The minimum allowed time between measurements from optical flow sensors (msec)
    const uint8_t extNavIntervalMin_ms = 20;       // The minimum allowed time between measurements from external navigation sensors (msec)
    const float maxYawEstVelInnov = 2.0f;          // Maximum acceptable length of the velocity innovation returned by the EKF-GSF yaw estimator (m/s)
    const uint16_t deadReckonDeclare_ms = 1000;    // Time without equivalent position or velocity observation to constrain drift before dead reckoning is declared (msec)
    const uint16_t gpsNoFixTimeout_ms = 2000;      // Time without a fix required to reset GPS alignment checks when EK3_OPTIONS bit 0 is set (msec)

    // time at start of current filter update
    uint64_t imuSampleTime_us;

    // time of last lane switch
    uint32_t lastLaneSwitch_ms;

    // last time of Log_Write
    uint64_t lastLogWrite_us;

    struct {
        uint32_t last_function_call;  // last time getLastYawResetAngle was called
        bool core_changed;            // true when a core change happened and hasn't been consumed, false otherwise
        uint32_t last_primary_change; // last time a primary has changed
        float core_delta;             // the amount of yaw change between cores when a change happened
    } yaw_reset_data;

    struct {
        uint32_t last_function_call;  // last time getLastPosNorthEastReset was called
        bool core_changed;            // true when a core change happened and hasn't been consumed, false otherwise
        uint32_t last_primary_change; // last time a primary has changed
        Vector2f core_delta;          // the amount of NE position change between cores when a change happened
    } pos_reset_data;

    struct {
        uint32_t last_function_call;  // last time getLastPosDownReset was called
        bool core_changed;            // true when a core change happened and hasn't been consumed, false otherwise
        uint32_t last_primary_change; // last time a primary has changed
        float core_delta;             // the amount of D position change between cores when a change happened
    } pos_down_reset_data;

#define CORE_ERR_LIM      1 // -LIM to LIM relative error range for a core
#define BETTER_THRESH   0.5 // a lane should have this much relative error difference to be considered for overriding a healthy primary core
    
    bool runCoreSelection;                          // true when the primary core has stabilised and the core selection logic can be started
    bool coreSetupRequired[MAX_EKF_CORES];          // true when this core index needs to be setup
    uint8_t coreImuIndex[MAX_EKF_CORES];            // IMU index used by this core
    float coreRelativeErrors[MAX_EKF_CORES];        // relative errors of cores with respect to primary
    float coreErrorScores[MAX_EKF_CORES];           // the instance error values used to update relative core error
    uint64_t coreLastTimePrimary_us[MAX_EKF_CORES]; // last time we were using this core as primary

    // origin set by one of the cores
    Location common_EKF_origin;
    bool common_origin_valid;
    
    // update the yaw reset data to capture changes due to a lane switch
    // new_primary - index of the ekf instance that we are about to switch to as the primary
    // old_primary - index of the ekf instance that we are currently using as the primary
    void updateLaneSwitchYawResetData(uint8_t new_primary, uint8_t old_primary);

    // update the position reset data to capture changes due to a lane switch
    // new_primary - index of the ekf instance that we are about to switch to as the primary
    // old_primary - index of the ekf instance that we are currently using as the primary
    void updateLaneSwitchPosResetData(uint8_t new_primary, uint8_t old_primary);

    // update the position down reset data to capture changes due to a lane switch
    // new_primary - index of the ekf instance that we are about to switch to as the primary
    // old_primary - index of the ekf instance that we are currently using as the primary
    void updateLaneSwitchPosDownResetData(uint8_t new_primary, uint8_t old_primary);

    // Update instance error scores for all available cores 
    float updateCoreErrorScores(void);

    // Update relative error scores for all alternate available cores
    void updateCoreRelativeErrors(void);

    // Reset error scores for all available cores
    void resetCoreErrors(void);

    // return true if a new core has a better score than an existing core, including
    // checks for alignment
    bool coreBetterScore(uint8_t new_core, uint8_t current_core) const;

    // position, velocity and yaw source control
    AP_NavEKF_Source sources;
};
