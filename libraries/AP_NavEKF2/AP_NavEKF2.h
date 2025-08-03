/**
 * @file AP_NavEKF2.h
 * @brief 24-state Extended Kalman Filter (EKF) for ArduPilot navigation
 * 
 * @details This file implements a comprehensive Extended Kalman Filter for autonomous
 *          vehicle navigation, providing accurate state estimation through fusion of
 *          multiple sensor inputs including IMU, GPS, barometer, magnetometer, and
 *          auxiliary sensors.
 * 
 * Based on the derivation in https://github.com/priseborough/
 * InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/
 * GenerateNavFilterEquations.m
 *
 * Originally converted from Matlab to C++ by Paul Riseborough
 * EKF Tuning parameters refactored by Tom Cauchois
 *
 * @author Paul Riseborough
 * @author Tom Cauchois  
 * @version 2.0
 * @date 2024
 * 
 * @copyright This program is free software: you can redistribute it and/or modify
 *            it under the terms of the GNU General Public License as published by
 *            the Free Software Foundation, either version 3 of the License, or
 *            (at your option) any later version.
 *
 *            This program is distributed in the hope that it will be useful,
 *            but WITHOUT ANY WARRANTY; without even the implied warranty of
 *            MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *            GNU General Public License for more details.
 *
 *            You should have received a copy of the GNU General Public License
 *            along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_NavEKF/AP_Nav_Common.h>

class NavEKF2_core;
class EKFGSF_yaw;

/**
 * @class NavEKF2
 * @brief Extended Kalman Filter navigation system for ArduPilot vehicles
 * 
 * @details The NavEKF2 class provides comprehensive navigation state estimation for
 *          autonomous vehicles through fusion of inertial, GPS, barometric, magnetic,
 *          and auxiliary sensor measurements. The filter operates as a multi-core
 *          system with automatic core selection and failover capabilities.
 * 
 * ## Key Features:
 * - 24-state Extended Kalman Filter with position, velocity, attitude estimation
 * - Multi-core architecture supporting up to 3 independent EKF instances
 * - Automatic sensor failover and health monitoring
 * - Support for GPS, barometer, magnetometer, optical flow, and range finder sensors
 * - Real-time performance with deterministic execution timing
 * - Comprehensive parameter system for tuning and configuration
 * 
 * ## Multi-Core Architecture:
 * The EKF2 system can run multiple independent filter instances simultaneously,
 * with automatic selection of the best-performing core based on innovation
 * consistency and sensor health. This provides redundancy and improves reliability
 * in challenging environments.
 * 
 * ## Integration Example:
 * @code{.cpp}
 * // Initialize EKF2 system
 * NavEKF2 ekf2;
 * 
 * // Setup and initialize
 * if (!ekf2.InitialiseFilter()) {
 *     // Handle initialization failure
 *     gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 initialization failed");
 * }
 * 
 * // Main update loop (typically called at 400Hz)
 * void update_navigation() {
 *     ekf2.UpdateFilter();
 *     
 *     // Check filter health
 *     if (ekf2.healthy()) {
 *         Vector3f position, velocity;
 *         ekf2.getPosD(position.z);
 *         ekf2.getVelNED(velocity);
 *         // Use navigation data for control
 *     }
 * }
 * @endcode
 * 
 * ## Safety Considerations:
 * - Always check healthy() status before using navigation data for flight control
 * - Monitor filter innovations and variances for sensor health assessment
 * - Use pre_arm_check() for comprehensive system validation before arming
 * - Implement appropriate failsafe actions for EKF failures
 * 
 * @warning This is a safety-critical component. Improper configuration or
 *          monitoring can result in vehicle loss or crashes. Thoroughly
 *          validate all parameter changes in simulation before flight testing.
 * 
 * @see NavEKF2_core for implementation details of individual EKF instances
 * @see AP_AHRS for integration with ArduPilot's attitude and heading system
 * @see AP_InertialSensor for IMU data source integration
 * 
 * @since ArduPilot 3.2
 */
class NavEKF2 {
    friend class NavEKF2_core;

public:
    /**
     * @brief Constructor for NavEKF2 navigation filter
     * 
     * @details Initializes the NavEKF2 navigation system with default parameters.
     *          The constructor sets up the parameter table but does not initialize
     *          the actual filter cores - call InitialiseFilter() for full setup.
     * 
     * @note After construction, the filter is not ready for use until
     *       InitialiseFilter() is called successfully.
     * 
     * @see InitialiseFilter() for filter initialization
     */
    NavEKF2();

    /* Do not allow copies */
    CLASS_NO_COPY(NavEKF2);

    /**
     * @brief Parameter table for configurable EKF2 settings
     * 
     * @details Static parameter group table containing all tunable EKF2 parameters.
     *          This table is used by the AP_Param system for parameter persistence,
     *          validation, and ground control station interface.
     * 
     * @warning Modifying parameters during flight can cause navigation failures.
     *          Parameter changes should be validated in simulation before flight use.
     * 
     * @see AP_Param for parameter system documentation
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Get the number of active EKF cores
     * 
     * @details Returns the number of currently active EKF2 cores. This is primarily
     *          used by the logging system to determine how many cores to log, and
     *          by ground control stations for system status reporting.
     * 
     * @return Number of active EKF cores (0-3)
     * 
     * @note The number of cores is determined at initialization based on the
     *       EK2_IMU_MASK parameter and available IMU sensors. Cores may be
     *       deactivated during operation due to sensor failures.
     * 
     * @see InitialiseFilter() for core allocation logic
     */
    uint8_t activeCores(void) const {
        return num_cores;
    }

    /**
     * @brief Initialize the EKF2 navigation filter system
     * 
     * @details Performs complete initialization of the EKF2 system including:
     *          - Core allocation based on available IMU sensors and EK2_IMU_MASK parameter
     *          - Parameter validation and range checking
     *          - Sensor health verification and initial calibration checks
     *          - Memory allocation for filter states and covariance matrices
     *          - Initial state estimation from available sensors
     * 
     * @return true if initialization successful, false if initialization failed
     * 
     * @retval true  All cores initialized successfully, filter ready for use
     * @retval false Initialization failed (insufficient memory, no valid IMUs, 
     *               parameter errors, or sensor failures)
     * 
     * @note This function must be called before using any other EKF2 methods.
     *       The function can be called multiple times - subsequent calls will
     *       reinitialize the system, resetting all state estimates.
     * 
     * @warning If initialization fails, the vehicle should not be armed as
     *          navigation data will be unreliable or unavailable. Check system
     *          logs for specific failure reasons.
     * 
     * @pre EK2_ENABLE parameter must be set to 1
     * @pre At least one IMU must be available and healthy
     * @pre Sufficient memory must be available for core allocation
     * 
     * @post On success: Filter cores allocated and running, ready for UpdateFilter() calls
     * @post On failure: System in safe state, no cores active
     * 
     * Example usage:
     * @code{.cpp}
     * NavEKF2 ekf2;
     * if (!ekf2.InitialiseFilter()) {
     *     gcs().send_text(MAV_SEVERITY_ERROR, "EKF2 init failed - check parameters");
     *     // Prevent arming or implement fallback navigation
     * }
     * @endcode
     * 
     * @see get_enable() to check if EKF2 is enabled
     * @see activeCores() to verify core allocation
     */
    bool InitialiseFilter(void);

    /**
     * @brief Update EKF2 filter states with new sensor data
     * 
     * @details Performs one complete EKF2 update cycle including:
     *          - Processing new IMU measurements (gyroscope and accelerometer data)
     *          - Running prediction step using inertial measurements
     *          - Processing available sensor updates (GPS, barometer, magnetometer)
     *          - Updating state estimates and covariance matrices
     *          - Performing core health monitoring and selection
     *          - Managing sensor timeouts and failover logic
     * 
     * @note This function should be called at regular intervals, typically at the
     *       IMU update rate (400Hz-8kHz). The function is designed to be called
     *       from the main vehicle loop whenever new IMU data is available.
     * 
     * @warning Irregular calling intervals or long delays between calls can
     *          degrade navigation accuracy and may cause filter divergence.
     *          For best performance, maintain consistent timing.
     * 
     * @attention This is a computationally intensive function that must complete
     *            within the vehicle's main loop timing constraints. Monitor CPU
     *            load and adjust EK2_IMU_MASK if performance issues occur.
     * 
     * @pre InitialiseFilter() must have been called successfully
     * @pre IMU data must be available and updated
     * 
     * @post State estimates updated with latest sensor data
     * @post Filter health status updated
     * @post Primary core selection updated if necessary
     * 
     * Typical integration:
     * @code{.cpp}
     * void Vehicle::update_EKF() {
     *     // Called at IMU rate (e.g., 400Hz)
     *     ekf2.UpdateFilter();
     *     
     *     // Check for filter health issues
     *     if (!ekf2.healthy()) {
     *         // Implement appropriate failsafe actions
     *         handle_ekf_failure();
     *     }
     * }
     * @endcode
     * 
     * @see healthy() to check filter status after update
     * @see getPrimaryCoreIndex() for active core information
     */
    void UpdateFilter(void);

    /**
     * @brief Check comprehensive EKF2 system health status
     * 
     * @details Evaluates the overall health of the EKF2 navigation system by
     *          checking multiple criteria across all active cores:
     *          - Filter initialization status and convergence
     *          - Innovation consistency for all sensor measurements
     *          - State estimate validity and numerical stability
     *          - Primary core availability and selection logic
     *          - Sensor timeout monitoring and failover status
     * 
     * @return true if EKF2 system is healthy and suitable for navigation
     * 
     * @retval true  All active cores healthy, navigation data reliable for flight control
     * @retval false One or more critical health checks failed, navigation unreliable
     * 
     * @note This function provides a consolidated health status across all cores.
     *       Individual core health can be assessed through getFilterStatus() for
     *       detailed diagnostics.
     * 
     * @warning Flight control systems should not use EKF2 navigation data when
     *          this function returns false. Implement appropriate failsafe actions
     *          including mode changes or emergency landing procedures.
     * 
     * @attention The healthy status can change rapidly during sensor failures or
     *            challenging flight conditions. Monitor continuously during flight.
     * 
     * Health check criteria include:
     * - At least one core must be initialized and running
     * - Primary core must have valid state estimates
     * - Innovation sequences must be within acceptable bounds
     * - No critical sensor timeouts or hardware failures
     * - Numerical stability of covariance matrices
     * 
     * Example usage:
     * @code{.cpp}
     * void flight_controller_update() {
     *     ekf2.UpdateFilter();
     *     
     *     if (ekf2.healthy()) {
     *         // Safe to use navigation data
     *         Vector3f velocity;
     *         ekf2.getVelNED(velocity);
     *         // Use velocity for control calculations
     *     } else {
     *         // Implement failsafe - switch to manual mode or emergency landing
     *         trigger_ekf_failsafe();
     *     }
     * }
     * @endcode
     * 
     * @see getFilterStatus() for detailed health diagnostics
     * @see getFilterFaults() for specific fault conditions
     * @see pre_arm_check() for pre-flight validation
     */
    bool healthy(void) const;

    /**
     * @brief Perform comprehensive pre-arm safety checks
     * 
     * @details Validates EKF2 system readiness before vehicle arming by checking:
     *          - Filter initialization and convergence status
     *          - Sensor availability and calibration quality
     *          - GPS position accuracy and satellite count
     *          - Magnetometer calibration and interference levels
     *          - IMU bias estimation and stability
     *          - Parameter configuration validation
     *          - System memory allocation and resource availability
     * 
     * @param[out] failure_msg    Buffer to receive detailed failure description
     * @param[in]  failure_msg_len Maximum length of failure message buffer
     * 
     * @return true if all pre-arm checks pass, false if any check fails
     * 
     * @retval true  All checks passed, EKF2 ready for armed operation
     * @retval false One or more checks failed, detailed message in failure_msg
     * 
     * @note This function performs more extensive checks than healthy() and is
     *       designed for pre-flight validation rather than real-time monitoring.
     *       Some checks may require several seconds to complete.
     * 
     * @warning Vehicle should not be armed if this function returns false.
     *          The failure message provides specific guidance for resolving
     *          issues before attempting to arm again.
     * 
     * @attention Pre-arm checks may pass initially but fail during extended
     *           ground operations due to GPS drift or sensor warming effects.
     *           Re-check before takeoff if significant time has passed.
     * 
     * Typical pre-arm check failures:
     * - "EKF2 not initialised" - Call InitialiseFilter() first
     * - "GPS accuracy too poor" - Wait for better GPS fix or check antenna
     * - "Compass not calibrated" - Perform compass calibration procedure
     * - "IMU bias still learning" - Wait for bias convergence (30-60 seconds)
     * - "Height estimate diverging" - Check barometer for blockage/damage
     * 
     * Integration example:
     * @code{.cpp}
     * bool vehicle_ready_to_arm() {
     *     char failure_msg[50];
     *     if (!ekf2.pre_arm_check(failure_msg, sizeof(failure_msg))) {
     *         gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF2 Pre-arm: %s", failure_msg);
     *         return false;
     *     }
     *     return true;
     * }
     * @endcode
     * 
     * @see healthy() for real-time health monitoring
     * @see getFilterStatus() for detailed status information
     */
    bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const;

    /**
     * @brief Get the index of the currently active primary EKF core
     * 
     * @details Returns the zero-based index of the EKF core currently selected
     *          as the primary source for navigation data. The primary core is
     *          automatically selected based on innovation consistency, sensor
     *          health, and estimation accuracy across all active cores.
     * 
     * @return Index of primary core, or -1 if no valid primary core
     * 
     * @retval 0-2  Valid primary core index (depending on active cores)
     * @retval -1   No primary core selected (initialization failure or all cores unhealthy)
     * 
     * @note The primary core can change during flight based on relative
     *       performance of different cores. Core switching is performed
     *       automatically but generates reset events for position and heading.
     * 
     * @warning A return value of -1 indicates a critical navigation system
     *          failure. The vehicle should implement emergency procedures
     *          including immediate landing or return-to-launch.
     * 
     * Core selection criteria:
     * - Innovation consistency (lower is better)
     * - Sensor health and availability
     * - Estimation accuracy and stability
     * - Time since last reset event
     * - Alignment with other navigation systems
     * 
     * Example usage:
     * @code{.cpp}
     * void log_navigation_status() {
     *     int8_t primary = ekf2.getPrimaryCoreIndex();
     *     if (primary >= 0) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "EKF2 primary core: %d", primary);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF2 no primary core!");
     *         trigger_navigation_failure();
     *     }
     * }
     * @endcode
     * 
     * @see getPrimaryCoreIMUIndex() for associated IMU information
     * @see activeCores() for total number of active cores
     * @see checkLaneSwitch() for manual core switching logic
     */
    int8_t getPrimaryCoreIndex(void) const;

    /**
     * @brief Get the IMU index used by the primary EKF core
     * 
     * @details Returns the zero-based index of the IMU sensor being used by
     *          the currently active primary EKF core. This information is
     *          useful for diagnosing sensor-specific issues and understanding
     *          which physical IMU is driving the navigation solution.
     * 
     * @return IMU index of primary core, or -1 if no valid primary core
     * 
     * @retval 0-2  Valid IMU index used by primary core
     * @retval -1   No primary core selected or primary core not using an IMU
     * 
     * @note Each EKF core is typically associated with a specific IMU sensor
     *       for inertial measurements. The IMU assignment is determined at
     *       initialization based on the EK2_IMU_MASK parameter.
     * 
     * @warning If this returns -1 while getPrimaryCoreIndex() returns a valid
     *          core, it may indicate a configuration error or hardware failure.
     * 
     * @attention IMU sensor failures can cause automatic core switching.
     *           Monitor this value to detect IMU-related navigation changes.
     * 
     * Usage for diagnostics:
     * @code{.cpp}
     * void diagnose_navigation_sensors() {
     *     int8_t core = ekf2.getPrimaryCoreIndex();
     *     int8_t imu = ekf2.getPrimaryCoreIMUIndex();
     *     
     *     if (core >= 0 && imu >= 0) {
     *         gcs().send_text(MAV_SEVERITY_INFO, 
     *                        "EKF2 using core %d with IMU %d", core, imu);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_ERROR, 
     *                        "EKF2 primary core/IMU unavailable");
     *     }
     * }
     * @endcode
     * 
     * @see getPrimaryCoreIndex() for primary core selection
     * @see AP_InertialSensor for IMU sensor management
     */
    int8_t getPrimaryCoreIMUIndex(void) const;
    
    /**
     * @brief Get North-East position estimate relative to EKF origin
     * 
     * @details Retrieves the current North-East position estimate from the primary
     *          EKF core, expressed in meters relative to the filter's NED origin.
     *          The origin is typically set at the first GPS lock or can be manually
     *          configured using setOriginLLH().
     * 
     * @param[out] posNE  North-East position vector in meters (North positive, East positive)
     * 
     * @return true if position estimate is valid for flight control use
     * 
     * @retval true  Position estimate is valid, accurate, and suitable for navigation
     * @retval false Position estimate is degraded, use alternative navigation or failsafe
     * 
     * @note Even when returning false, the function provides the best available
     *       position estimate. However, this estimate should not be used for
     *       autonomous flight control due to accuracy concerns.
     * 
     * @warning When this function returns false, the vehicle should switch to
     *          manual control, initiate return-to-launch, or perform emergency
     *          landing procedures depending on flight phase and safety margins.
     * 
     * @attention Position accuracy depends on GPS availability, sensor health,
     *           and environmental conditions. Monitor innovation sequences and
     *           position variances for quality assessment.
     * 
     * Estimate quality indicators:
     * - Return value: Overall validity for flight control
     * - Innovation consistency: getVariances() for position accuracy metrics
     * - Filter health: healthy() for general system status
     * - GPS status: getFilterGpsStatus() for GPS-specific health
     * 
     * Example usage:
     * @code{.cpp}
     * void update_position_control() {
     *     Vector2p current_pos_ne;
     *     if (ekf2.getPosNE(current_pos_ne)) {
     *         // Position is valid - use for waypoint navigation
     *         Vector2p target_pos_ne = get_next_waypoint();
     *         Vector2p pos_error = target_pos_ne - current_pos_ne;
     *         apply_position_correction(pos_error);
     *     } else {
     *         // Position degraded - switch to velocity control or manual mode
     *         switch_to_velocity_mode();
     *     }
     * }
     * @endcode
     * 
     * @see getPosD() for vertical position (Down component)
     * @see getOriginLLH() for EKF origin reference point
     * @see getVariances() for position accuracy metrics
     */
    bool getPosNE(Vector2p &posNE) const;

    /**
     * @brief Get Down position estimate relative to EKF origin
     * 
     * @details Retrieves the current Down position estimate from the primary EKF
     *          core, expressed in meters relative to the filter's NED origin altitude.
     *          Positive values indicate positions below the origin (increased altitude
     *          relative to origin results in negative Down values).
     * 
     * @param[out] posD  Down position in meters (positive = below origin)
     * 
     * @return true if position estimate is valid for flight control use
     * 
     * @retval true  Altitude estimate is valid, accurate, and suitable for navigation
     * @retval false Altitude estimate is degraded, use alternative navigation or failsafe
     * 
     * @note The Down position is typically fused from barometer, GPS altitude,
     *       and range finder measurements depending on configuration and sensor
     *       availability. Accuracy varies significantly with sensor selection.
     * 
     * @warning Altitude control is critical for vehicle safety. When this function
     *          returns false, implement conservative altitude management including
     *          reduced climb rates and increased safety margins.
     * 
     * @attention Barometric altitude can drift due to weather changes, while GPS
     *           altitude may have large errors. Range finder data provides ground-
     *           relative altitude when available and configured.
     * 
     * Altitude source priority (configurable via EK2_ALT_SOURCE):
     * - Barometer: Best for relative altitude, affected by weather
     * - Range finder: Ground-relative, limited by sensor range
     * - GPS: Absolute altitude, subject to atmospheric delays
     * - Beacon: High accuracy when beacon network available
     * 
     * Example implementation:
     * @code{.cpp}
     * void update_altitude_control() {
     *     postype_t current_alt_d;
     *     if (ekf2.getPosD(current_alt_d)) {
     *         // Convert Down to altitude above origin (negative Down = higher altitude)
     *         float altitude_above_origin = -current_alt_d;
     *         
     *         // Apply altitude control logic
     *         float target_altitude = get_target_altitude();
     *         float alt_error = target_altitude - altitude_above_origin;
     *         apply_altitude_correction(alt_error);
     *     } else {
     *         // Altitude estimate degraded - conservative flight mode
     *         limit_climb_rate();
     *         increase_altitude_margins();
     *     }
     * }
     * @endcode
     * 
     * @see getPosNE() for horizontal position components
     * @see getHAGL() for height above ground level
     * @see resetHeightDatum() for altitude reference management
     */
    bool getPosD(postype_t &posD) const;

    /**
     * @brief Get North-East-Down velocity estimate
     * 
     * @details Retrieves the current 3D velocity estimate from the primary EKF core
     *          in the North-East-Down coordinate frame. Velocity estimates are fused
     *          from IMU integration, GPS velocity measurements, and optical flow data
     *          when available.
     * 
     * @param[out] vel  3D velocity vector in m/s (North, East, Down components)
     * 
     * @note This function always provides the best available velocity estimate
     *       from the primary core. Unlike position methods, it does not return
     *       a validity flag - use healthy() to assess overall filter status.
     * 
     * @attention Velocity accuracy is generally higher than position accuracy,
     *           especially during GPS outages where IMU integration can maintain
     *           good short-term velocity estimates.
     * 
     * Velocity coordinate system:
     * - North component (vel.x): Positive = moving North
     * - East component (vel.y): Positive = moving East  
     * - Down component (vel.z): Positive = moving Down (descending)
     * 
     * @warning For multirotor vehicles in GPS-denied environments, velocity
     *          estimates may drift over time without external velocity references
     *          such as optical flow or beacon systems.
     * 
     * Velocity source fusion:
     * - IMU integration: High-rate, short-term accuracy
     * - GPS velocity: Medium-rate, long-term accuracy
     * - Optical flow: Ground-relative velocity when available
     * - Airspeed: Forward velocity for fixed-wing aircraft
     * 
     * Usage example:
     * @code{.cpp}
     * void update_velocity_control() {
     *     Vector3f current_vel_ned;
     *     ekf2.getVelNED(current_vel_ned);
     *     
     *     // Extract horizontal velocity for speed limiting
     *     float horizontal_speed = current_vel_ned.xy().length();
     *     if (horizontal_speed > max_speed) {
     *         apply_speed_limit(current_vel_ned);
     *     }
     *     
     *     // Use vertical velocity for climb rate control
     *     float climb_rate = -current_vel_ned.z; // Negative Down = climbing
     *     apply_climb_rate_control(climb_rate);
     * }
     * @endcode
     * 
     * @see getAirSpdVec() for body-frame airspeed vector
     * @see getPosDownDerivative() for alternative vertical velocity
     * @see getVariances() for velocity accuracy assessment
     */
    void getVelNED(Vector3f &vel) const;

    /**
     * @brief Get true airspeed vector estimate in body frame
     * 
     * @details Retrieves the estimated true airspeed vector expressed in the vehicle's
     *          body coordinate frame. This estimate combines airspeed sensor measurements
     *          with wind velocity estimates to provide the velocity of the vehicle
     *          relative to the air mass.
     * 
     * @param[out] vel  Airspeed vector in body frame (m/s) - Forward, Right, Down
     * 
     * @return true if airspeed estimate is available and valid
     * 
     * @retval true  Airspeed estimate available, suitable for aerodynamic calculations
     * @retval false Airspeed estimate unavailable (no sensor or invalid measurements)
     * 
     * @note This function is primarily useful for fixed-wing aircraft where airspeed
     *       is critical for flight envelope management and aerodynamic control.
     *       Multirotor vehicles typically do not require airspeed measurements.
     * 
     * @attention Airspeed estimates require a functioning airspeed sensor (pitot tube)
     *           and valid wind velocity estimates. False readings can occur due to
     *           sensor blockage, icing, or calibration errors.
     * 
     * Body frame coordinate system:
     * - X (vel.x): Forward airspeed (positive = forward motion through air)
     * - Y (vel.y): Lateral airspeed (positive = right sideslip)
     * - Z (vel.z): Vertical airspeed (positive = descending through air)
     * 
     * @warning Invalid airspeed estimates can lead to aerodynamic stalls or
     *          structural damage in fixed-wing aircraft. Implement appropriate
     *          sanity checks and failsafe procedures.
     * 
     * Applications:
     * - Flight envelope protection (stall prevention)
     * - Aerodynamic control surface scaling
     * - Energy management in autonomous flight
     * - Wind estimation and compensation
     * 
     * Example usage for fixed-wing control:
     * @code{.cpp}
     * void update_aerodynamic_control() {
     *     Vector3f airspeed_body;
     *     if (ekf2.getAirSpdVec(airspeed_body)) {
     *         float forward_airspeed = airspeed_body.x;
     *         
     *         // Check for stall conditions
     *         if (forward_airspeed < stall_speed) {
     *             trigger_stall_recovery();
     *         }
     *         
     *         // Scale control surfaces based on airspeed
     *         float control_scale = constrain_float(airspeed_body.x / cruise_speed, 0.5f, 2.0f);
     *         apply_control_scaling(control_scale);
     *     } else {
     *         // No airspeed - use conservative flight parameters
     *         use_default_control_scaling();
     *     }
     * }
     * @endcode
     * 
     * @see getWind() for wind velocity estimates
     * @see getVelNED() for ground-relative velocity
     * @see writeDefaultAirSpeed() for backup airspeed configuration
     */
    bool getAirSpdVec(Vector3f &vel) const;

    /**
     * @brief Get instantaneous vertical position rate of change
     * 
     * @details Returns the current rate of change of the Down position estimate,
     *          representing the instantaneous vertical velocity as derived from
     *          the position state rather than the velocity state. This value
     *          includes corrections and adjustments from the EKF estimation process.
     * 
     * @return Vertical position derivative in m/s (positive = descending)
     * 
     * @note This value may differ from the Down component of the velocity state
     *       (getVelNED().z) because it reflects the actual rate of change of the
     *       position estimate, including corrections from sensor updates and
     *       filter adjustments.
     * 
     * @attention This derivative is kinematically consistent with the position
     *           estimate and may be more stable than velocity estimates during
     *           rapid altitude changes or sensor transitions.
     * 
     * Key differences from velocity state:
     * - Position derivative: Reflects actual position state changes
     * - Velocity state: EKF-estimated velocity including sensor fusion
     * - Position derivative may show corrections and filtering effects
     * - Velocity state represents physical vehicle motion estimate
     * 
     * @warning Rapid changes in this value may indicate altitude estimation
     *          problems, sensor failures, or challenging flight conditions.
     *          Monitor for consistency with expected vehicle behavior.
     * 
     * Applications:
     * - Altitude control loop feedback with minimal lag
     * - Detection of rapid altitude changes or corrections
     * - Monitoring EKF position estimation stability
     * - Backup vertical velocity reference
     * 
     * Usage example:
     * @code{.cpp}
     * void monitor_altitude_stability() {
     *     float pos_down_rate = ekf2.getPosDownDerivative();
     *     Vector3f vel_ned;
     *     ekf2.getVelNED(vel_ned);
     *     
     *     // Compare position derivative with velocity estimate
     *     float velocity_difference = fabsf(pos_down_rate - vel_ned.z);
     *     
     *     if (velocity_difference > 2.0f) {
     *         // Large discrepancy may indicate EKF correction or sensor issue
     *         gcs().send_text(MAV_SEVERITY_WARNING, 
     *                        "EKF altitude estimation divergence detected");
     *         monitor_altitude_sensors();
     *     }
     * }
     * @endcode
     * 
     * @see getVelNED() for complete velocity state estimate
     * @see getPosD() for position estimate source
     * @see getHAGL() for ground-relative altitude rate
     */
    float getPosDownDerivative() const;

    /**
     * @brief Get current gyroscope bias estimates
     * 
     * @details Retrieves the estimated gyroscope bias corrections from the primary
     *          EKF core, expressed in body-frame coordinates. These biases represent
     *          systematic errors in the gyroscope measurements that are continuously
     *          estimated and compensated by the EKF.
     * 
     * @param[out] gyroBias  Gyro bias vector in rad/s (Roll, Pitch, Yaw body axes)
     * 
     * @note Gyro bias estimation is essential for accurate attitude estimation,
     *       especially during extended operation when sensor temperatures change
     *       or when high-precision navigation is required.
     * 
     * @attention Large gyro bias values (>0.1 rad/s) may indicate IMU hardware
     *          problems, temperature effects, or insufficient warm-up time.
     *          Monitor bias stability for sensor health assessment.
     * 
     * Bias estimation characteristics:
     * - Converges during stationary periods and steady flight
     * - Temperature-dependent variations are automatically tracked
     * - Requires several minutes for full convergence from cold start
     * - Accuracy improves with IMU calibration and thermal stability
     * 
     * @warning Rapid changes in gyro bias during flight may indicate sensor
     *          failure or extreme environmental conditions. Consider implementing
     *          bias change monitoring for fault detection.
     * 
     * Typical bias ranges:
     * - High-quality IMUs: <0.01 rad/s (0.6 deg/s)
     * - Consumer IMUs: 0.01-0.05 rad/s (0.6-3 deg/s)
     * - Problem indicators: >0.1 rad/s (6 deg/s)
     * 
     * Example usage for sensor monitoring:
     * @code{.cpp}
     * void monitor_gyro_health() {
     *     Vector3f gyro_bias;
     *     ekf2.getGyroBias(gyro_bias);
     *     
     *     // Check for excessive bias values
     *     float max_bias = gyro_bias.length();
     *     if (max_bias > 0.1f) { // 6 degrees/second
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                        "High gyro bias detected: %.2f deg/s", 
     *                        degrees(max_bias));
     *         recommend_imu_calibration();
     *     }
     *     
     *     // Log bias values for trend analysis
     *     logger.Write("GBIAS", "TimeUS,X,Y,Z", "Qfff",
     *                  AP_HAL::micros64(),
     *                  degrees(gyro_bias.x),
     *                  degrees(gyro_bias.y), 
     *                  degrees(gyro_bias.z));
     * }
     * @endcode
     * 
     * @see resetGyroBias() for bias reset procedures
     * @see AP_InertialSensor for IMU calibration methods
     */
    void getGyroBias(Vector3f &gyroBias) const;

    /**
     * @brief Reset gyroscope bias estimates to zero
     * 
     * @details Forces all EKF cores to reset their gyroscope bias estimates to zero,
     *          effectively restarting the bias learning process. This is typically
     *          used after IMU calibration or when bias estimates have become corrupted.
     * 
     * @note After calling this function, the EKF will require time to re-learn
     *       the actual gyro biases. Attitude accuracy may be reduced until the
     *       biases converge again (typically 30-60 seconds in stable conditions).
     * 
     * @warning Only reset gyro biases when the vehicle is stationary and the
     *          gyroscopes have been properly calibrated. Resetting biases during
     *          flight can cause temporary attitude estimation errors.
     * 
     * @attention This operation affects all active EKF cores simultaneously.
     *           Monitor bias convergence after reset to ensure stable operation
     *           before proceeding with critical flight operations.
     * 
     * Appropriate use cases:
     * - After completing IMU calibration procedures
     * - When bias estimates appear corrupted or unstable  
     * - During ground testing and system validation
     * - Recovery from detected IMU sensor failures
     * 
     * Post-reset expectations:
     * - Bias estimates return to near zero initially
     * - Gradual convergence to actual bias values over 30-60 seconds
     * - Possible temporary reduction in attitude accuracy
     * - Normal operation once convergence is achieved
     * 
     * Example implementation:
     * @code{.cpp}
     * void perform_imu_calibration() {
     *     // Ensure vehicle is stationary
     *     if (!vehicle_is_stationary()) {
     *         gcs().send_text(MAV_SEVERITY_ERROR, "Vehicle must be stationary for calibration");
     *         return;
     *     }
     *     
     *     // Perform hardware calibration
     *     ins.calibrate_accel();
     *     
     *     // Reset EKF bias learning
     *     ekf2.resetGyroBias();
     *     gcs().send_text(MAV_SEVERITY_INFO, "Gyro bias reset - allow 60s for convergence");
     *     
     *     // Monitor convergence
     *     bias_reset_time = AP_HAL::millis();
     *     monitor_bias_convergence = true;
     * }
     * @endcode
     * 
     * @see getGyroBias() for bias monitoring
     * @see AP_InertialSensor::calibrate_accel() for hardware calibration
     */
    void resetGyroBias(void);

    /**
     * @brief Reset barometric height datum to current altitude
     * 
     * @details Resets the barometric altitude reference so that the current position
     *          becomes the new zero altitude reference. This adjusts the EKF origin
     *          height while maintaining consistent absolute altitude estimates.
     * 
     * @return true if height datum reset was performed successfully
     * 
     * @retval true  Height datum reset completed, barometer now reads zero at current altitude
     * @retval false Reset not performed (range finder primary altitude source or other constraints)
     * 
     * @note This function only operates when the barometer is the primary altitude
     *       source. When using range finder for height, no reset is performed to
     *       avoid conflicts with ground-relative altitude measurements.
     * 
     * @warning Use this function carefully as it changes the altitude reference
     *          frame. Ensure all altitude-dependent systems (waypoints, terrain
     *          following, geofencing) are updated appropriately.
     * 
     * @attention The reset maintains consistency by adjusting the EKF origin height
     *           such that the absolute altitude (EKF height + origin height) remains
     *           unchanged, but the EKF-relative height becomes zero.
     * 
     * Operation details:
     * - Current barometric reading becomes new zero reference
     * - EKF Down position estimate reset to zero
     * - EKF origin altitude adjusted to maintain absolute altitude consistency
     * - All active cores are reset simultaneously
     * - Range finder altitude sources are unaffected
     * 
     * Common use cases:
     * - Takeoff altitude reference setting
     * - Compensation for weather-induced barometric pressure changes
     * - Initialization after long ground operations
     * - Recovery from barometric altitude drift
     * 
     * Example usage for takeoff preparation:
     * @code{.cpp}
     * void prepare_for_takeoff() {
     *     // Reset height datum to set current position as takeoff reference
     *     if (ekf2.resetHeightDatum()) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Height datum reset for takeoff");
     *         
     *         // Update mission altitude references if needed
     *         mission.adjust_altitude_references();
     *         
     *         // Reset any altitude-based geofence limits
     *         geofence.reset_altitude_limits();
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Height datum reset not available (rangefinder mode)");
     *     }
     * }
     * @endcode
     * 
     * @see getOriginLLH() for current altitude origin
     * @see setOriginLLH() for manual origin configuration
     * @see getPosD() for current altitude estimate
     */
    bool resetHeightDatum(void);

    /**
     * @brief Get EKF control limits for optical flow navigation
     * 
     * @details Retrieves control system limits and scaling factors that should be
     *          applied when using optical flow for navigation. These limits prevent
     *          excessive speeds that could cause optical flow sensor saturation or
     *          measurement degradation.
     * 
     * @param[out] ekfGndSpdLimit      Maximum horizontal ground speed in m/s
     * @param[out] ekfNavVelGainScaler Velocity gain scaling factor (dimensionless)
     * 
     * @note The ground speed limit is derived from optical flow sensor characteristics
     *       and current flight altitude. Higher altitudes typically require lower
     *       speed limits due to reduced optical flow measurement accuracy.
     * 
     * @attention These limits are critical for maintaining optical flow measurement
     *           quality in GPS-denied environments. Exceeding speed limits can cause
     *           navigation failure and potential vehicle loss.
     * 
     * Control limit applications:
     * - ekfGndSpdLimit: Maximum allowable horizontal velocity for flow navigation
     * - ekfNavVelGainScaler: Gain reduction factor to compensate for increased measurement noise
     * 
     * @warning Ignoring these limits during optical flow navigation can result in:
     *          - Flow sensor saturation and measurement loss
     *          - Increased velocity estimation noise and instability
     *          - Navigation divergence and potential vehicle crash
     * 
     * Scaling factor interpretation:
     * - Value < 1.0: Reduce navigation gains (higher altitude, more noise)
     * - Value = 1.0: Use nominal navigation gains
     * - Value > 1.0: Increase navigation gains (lower altitude, better measurements)
     * 
     * Example implementation in flight controller:
     * @code{.cpp}
     * void update_optical_flow_limits() {
     *     float speed_limit, gain_scaler;
     *     ekf2.getEkfControlLimits(speed_limit, gain_scaler);
     *     
     *     // Apply speed limiting in position controller
     *     pos_control.set_max_speed_xy(speed_limit);
     *     
     *     // Scale navigation gains based on measurement quality
     *     float base_xy_p = g.p_pos_xy.get();
     *     pos_control.set_xy_p(base_xy_p * gain_scaler);
     *     
     *     // Log limits for tuning analysis
     *     logger.Write("EFLM", "TimeUS,SpdLim,GainScl", "Qff",
     *                  AP_HAL::micros64(), speed_limit, gain_scaler);
     * }
     * @endcode
     * 
     * @see writeOptFlowMeas() for optical flow data input
     * @see use_compass() for navigation sensor status
     */
    void getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const;

    /**
     * @brief Get Z-axis accelerometer bias estimate
     * 
     * @details Retrieves the estimated bias correction for the Z-axis accelerometer
     *          from the primary EKF core. This bias represents systematic errors in
     *          the vertical accelerometer measurements that affect altitude and
     *          vertical velocity estimation.
     * 
     * @param[out] zbias  Z-accelerometer bias estimate in m/s²
     * 
     * @note Z-axis accelerometer bias is particularly important for accurate vertical
     *       navigation as it directly affects altitude hold performance and can cause
     *       long-term altitude drift if not properly estimated.
     * 
     * @attention Large Z-accelerometer bias values (>0.5 m/s²) may indicate:
     *           - IMU mounting orientation errors
     *           - Accelerometer calibration problems  
     *           - Temperature-dependent sensor drift
     *           - Mechanical vibration or mounting issues
     * 
     * Bias characteristics:
     * - Positive bias: Accelerometer reads high (false acceleration upward)
     * - Negative bias: Accelerometer reads low (false acceleration downward)  
     * - Typical values: -0.2 to +0.2 m/s² for well-calibrated systems
     * - Convergence time: 1-2 minutes for stable bias estimation
     * 
     * @warning Persistent large bias values can cause altitude control problems
     *          including altitude drift, poor altitude hold, and inappropriate
     *          climb/descent rates. Monitor bias stability for system health.
     * 
     * Example monitoring for system health:
     * @code{.cpp}
     * void monitor_accel_z_bias() {
     *     float z_bias;
     *     ekf2.getAccelZBias(z_bias);
     *     
     *     // Check for excessive bias indicating calibration issues
     *     if (fabsf(z_bias) > 0.5f) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                        "High Z-accel bias: %.2f m/s² - check IMU calibration",
     *                        z_bias);
     *     }
     *     
     *     // Monitor bias stability over time
     *     static float prev_bias = 0;
     *     float bias_change = fabsf(z_bias - prev_bias);
     *     if (bias_change > 0.1f) {
     *         // Rapid bias change may indicate temperature effects or sensor issues
     *         check_imu_temperature_stability();
     *     }
     *     prev_bias = z_bias;
     * }
     * @endcode
     * 
     * @see getGyroBias() for gyroscope bias monitoring
     * @see AP_InertialSensor for accelerometer calibration
     */
    void getAccelZBias(float &zbias) const;

    /**
     * @brief Get estimated wind velocity in NED frame
     * 
     * @details Retrieves the current wind velocity estimate from the primary EKF core,
     *          expressed in North-East-Down coordinates. Wind estimation is performed
     *          by comparing ground velocity (from GPS) with airspeed measurements
     *          and inertial navigation estimates.
     * 
     * @param[out] wind  Wind velocity vector in m/s (North, East, Down components)
     * 
     * @note Wind estimation requires either airspeed sensor measurements or sufficient
     *       vehicle motion to distinguish between ground speed and air speed through
     *       pattern recognition algorithms.
     * 
     * @attention Wind estimates are most accurate during steady flight with good
     *           GPS and airspeed sensor data. Accuracy degrades during aggressive
     *           maneuvers, hover flight, or with poor sensor inputs.
     * 
     * Wind vector interpretation:
     * - North component (wind.x): Positive = wind blowing toward North
     * - East component (wind.y): Positive = wind blowing toward East
     * - Down component (wind.z): Positive = downward air movement (typically near zero)
     * 
     * @warning Large or rapidly changing wind estimates may indicate:
     *          - Airspeed sensor calibration errors
     *          - GPS velocity measurement problems
     *          - Actual severe weather conditions requiring flight plan adjustments
     * 
     * Estimation accuracy factors:
     * - Airspeed sensor quality and calibration
     * - GPS velocity measurement accuracy
     * - Vehicle motion patterns (straight flight vs. maneuvering)
     * - Flight duration (longer flights improve estimation)
     * 
     * Example usage for flight planning:
     * @code{.cpp}
     * void update_wind_compensation() {
     *     Vector3f wind_ned;
     *     ekf2.getWind(wind_ned);
     *     
     *     // Calculate horizontal wind speed and direction
     *     float wind_speed = wind_ned.xy().length();
     *     float wind_direction = degrees(atan2f(wind_ned.y, wind_ned.x));
     *     
     *     // Adjust flight planning for wind conditions
     *     if (wind_speed > max_wind_speed) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                        "High wind detected: %.1f m/s from %.0f degrees",
     *                        wind_speed, wind_direction);
     *         consider_return_to_launch();
     *     }
     *     
     *     // Use wind estimate for airspeed control
     *     adjust_airspeed_target_for_wind(wind_ned);
     *     
     *     // Apply wind compensation to waypoint navigation
     *     apply_wind_compensation_to_navigation(wind_ned);
     * }
     * @endcode
     * 
     * @see getAirSpdVec() for airspeed measurements used in wind estimation
     * @see writeDefaultAirSpeed() for airspeed sensor configuration
     */
    void getWind(Vector3f &wind) const;

    /**
     * @brief Get estimated Earth magnetic field in NED frame
     * 
     * @details Retrieves the estimated Earth magnetic field vector from the primary
     *          EKF core, expressed in North-East-Down coordinates. This represents
     *          the expected magnetic field at the current location based on world
     *          magnetic model and EKF learning algorithms.
     * 
     * @param[out] magNED  Earth magnetic field vector in measurement units/1000
     * 
     * @note The magnetic field estimate combines World Magnetic Model (WMM) data
     *       with learned corrections based on actual magnetometer measurements.
     *       This provides more accurate heading references than WMM alone.
     * 
     * @attention Earth magnetic field estimates are used for compass calibration
     *           validation and magnetic declination calculations. Large deviations
     *           from expected values may indicate magnetic interference or
     *           calibration problems.
     * 
     * Coordinate system interpretation:
     * - North component (magNED.x): Magnetic field strength toward magnetic North
     * - East component (magNED.y): Magnetic field strength toward magnetic East  
     * - Down component (magNED.z): Magnetic field strength toward magnetic Down
     * 
     * @warning Significant differences between estimated and expected magnetic
     *          field values may indicate:
     *          - Large local magnetic anomalies or interference
     *          - Magnetometer calibration errors
     *          - Vehicle-mounted ferromagnetic materials affecting sensors
     * 
     * Expected field characteristics:
     * - Total field strength: ~25,000-65,000 nT depending on latitude
     * - Inclination varies from 90° (magnetic poles) to 0° (magnetic equator)
     * - Declination varies globally and changes over time
     * 
     * Example usage for magnetic field validation:
     * @code{.cpp}
     * void validate_magnetic_environment() {
     *     Vector3f earth_mag_ned;
     *     ekf2.getMagNED(earth_mag_ned);
     *     
     *     // Calculate total field strength (multiply by 1000 for nanoTesla)
     *     float total_field = earth_mag_ned.length() * 1000.0f;
     *     
     *     // Compare with expected WMM value
     *     float expected_field = compass.get_expected_mag_field_strength();
     *     float field_error = fabsf(total_field - expected_field);
     *     
     *     if (field_error > 5000.0f) { // 5000 nT threshold
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                        "Magnetic field anomaly: %.0f nT (expected %.0f nT)",
     *                        total_field, expected_field);
     *         recommend_compass_calibration();
     *     }
     * }
     * @endcode
     * 
     * @see getMagXYZ() for body-frame magnetic field measurements
     * @see getMagOffsets() for magnetometer calibration offsets
     * @see AP_Compass for magnetometer management and calibration
     */
    void getMagNED(Vector3f &magNED) const;

    /**
     * @brief Get estimated body magnetic field measurements
     * 
     * @details Retrieves the estimated magnetic field vector from the primary EKF
     *          core, expressed in body-frame coordinates. This represents the
     *          magnetic field as measured by the vehicle's magnetometers after
     *          EKF processing and bias correction.
     * 
     * @param[out] magXYZ  Body magnetic field vector in measurement units/1000
     * 
     * @note Body-frame magnetic measurements are useful for magnetometer health
     *       monitoring, calibration validation, and magnetic interference detection.
     *       The values should be consistent with vehicle attitude and Earth field.
     * 
     * @attention These measurements include both Earth magnetic field (rotated to
     *           body frame) and any vehicle-generated magnetic fields or interference.
     *           Calibration procedures attempt to separate these components.
     * 
     * Body frame coordinate system:
     * - X component (magXYZ.x): Magnetic field along vehicle forward axis
     * - Y component (magXYZ.y): Magnetic field along vehicle right axis
     * - Z component (magXYZ.z): Magnetic field along vehicle down axis
     * 
     * @warning Large or inconsistent body magnetic field measurements may indicate:
     *          - Magnetometer sensor failures or noise
     *          - Magnetic interference from vehicle electronics or structure
     *          - Inadequate magnetometer calibration
     *          - Nearby ferromagnetic objects or electromagnetic sources
     * 
     * Diagnostic applications:
     * - Magnetometer health monitoring and fault detection
     * - Calibration quality assessment
     * - Magnetic interference identification
     * - Heading estimation validation
     * 
     * Example usage for interference detection:
     * @code{.cpp}
     * void monitor_magnetic_interference() {
     *     Vector3f body_mag;
     *     ekf2.getMagXYZ(body_mag);
     *     
     *     // Calculate field strength in body frame
     *     float body_field_strength = body_mag.length() * 1000.0f;
     *     
     *     // Monitor for field strength variations indicating interference
     *     static float baseline_field = 0;
     *     if (baseline_field == 0) {
     *         baseline_field = body_field_strength;
     *     }
     *     
     *     float field_variation = fabsf(body_field_strength - baseline_field);
     *     if (field_variation > 3000.0f) { // 3000 nT threshold
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                        "Magnetic interference detected: %.0f nT variation",
     *                        field_variation);
     *         monitor_nearby_electronics();
     *     }
     *     
     *     // Update baseline with exponential filter
     *     baseline_field = baseline_field * 0.99f + body_field_strength * 0.01f;
     * }
     * @endcode
     * 
     * @see getMagNED() for Earth-frame magnetic field estimates
     * @see getMagOffsets() for calibration offset information
     * @see use_compass() for magnetometer usage status
     */
    void getMagXYZ(Vector3f &magXYZ) const;

    /**
     * @brief Get estimated magnetometer calibration offsets
     * 
     * @details Retrieves the calibration offset corrections estimated by the EKF
     *          for a specific magnetometer sensor. These offsets compensate for
     *          hard-iron magnetic interference effects caused by permanent magnets
     *          or ferromagnetic materials in the vehicle.
     * 
     * @param[in]  mag_idx     Magnetometer index (0-2)
     * @param[out] magOffsets  Offset vector in measurement units/1000
     * 
     * @return true if offset estimates are valid and converged
     * 
     * @retval true  Offset estimates are valid and suitable for calibration use
     * @retval false Offsets invalid (sensor not available, insufficient data, or estimation failed)
     * 
     * @note Magnetometer offsets are learned continuously during flight through
     *       the EKF estimation process. The learning requires vehicle motion and
     *       attitude changes to separate Earth field from vehicle-generated fields.
     * 
     * @attention Offset values should be relatively stable once converged. Large
     *           or rapidly changing offsets may indicate magnetic interference
     *           changes, sensor mounting issues, or electromagnetic system faults.
     * 
     * Offset interpretation:
     * - X offset: Correction for forward-axis magnetic bias
     * - Y offset: Correction for right-axis magnetic bias  
     * - Z offset: Correction for down-axis magnetic bias
     * - Typical values: -1000 to +1000 measurement units for well-designed vehicles
     * 
     * @warning Excessive offset values (>2000 units) indicate significant magnetic
     *          interference that may compromise heading accuracy. Consider vehicle
     *          magnetic shielding improvements or sensor relocation.
     * 
     * Calibration quality indicators:
     * - Offset magnitude: Lower values generally indicate cleaner magnetic environment
     * - Offset stability: Converged offsets should change slowly over time
     * - Return value: Must be true for reliable heading estimation
     * 
     * Example usage for calibration monitoring:
     * @code{.cpp}
     * void monitor_compass_calibration() {
     *     for (uint8_t i = 0; i < compass.get_count(); i++) {
     *         Vector3f offsets;
     *         if (ekf2.getMagOffsets(i, offsets)) {
     *             // Convert to measurement units
     *             Vector3f offsets_scaled = offsets * 1000.0f;
     *             float offset_magnitude = offsets_scaled.length();
     *             
     *             if (offset_magnitude > 2000.0f) {
     *                 gcs().send_text(MAV_SEVERITY_WARNING,
     *                                "Compass %d high offsets: %.0f units",
     *                                i, offset_magnitude);
     *             }
     *             
     *             // Log offset values for trend analysis
     *             logger.Write("COFF", "TimeUS,I,OX,OY,OZ,Mag", "QBffff",
     *                         AP_HAL::micros64(), i,
     *                         offsets_scaled.x, offsets_scaled.y, offsets_scaled.z,
     *                         offset_magnitude);
     *         } else {
     *             // Offsets not valid - calibration may be required
     *             gcs().send_text(MAV_SEVERITY_INFO,
     *                            "Compass %d offsets not converged", i);
     *         }
     *     }
     * }
     * @endcode
     * 
     * @see getMagNED() for Earth magnetic field reference
     * @see getMagXYZ() for current body-frame measurements  
     * @see AP_Compass::calibrate() for manual calibration procedures
     */
    bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const;

    /**
     * @brief Get current vehicle location in WGS-84 coordinates
     * 
     * @details Retrieves the estimated vehicle position from the primary EKF core,
     *          expressed as latitude, longitude, and altitude in the WGS-84 geodetic
     *          coordinate system. If EKF position is unavailable, returns the best
     *          available raw GPS measurement.
     * 
     * @param[out] loc  Location structure containing lat/lon/alt in WGS-84 format
     * 
     * @return true if location data is available (either EKF estimate or raw GPS)
     * 
     * @retval true  Location data available (may be EKF estimate or raw GPS fallback)
     * @retval false No location data available (GPS failure, no initialization)
     * 
     * @note This function provides the best available position estimate, but the
     *       quality varies significantly. Use getFilterStatus() to assess data
     *       reliability before using for flight control decisions.
     * 
     * @warning The return value only indicates data availability, not quality.
     *          Always check filter health status before using location data for
     *          autonomous navigation or critical flight control functions.
     * 
     * @attention When EKF estimates are unavailable, raw GPS data may have
     *           significant errors, especially during GPS signal acquisition
     *           or in challenging reception environments.
     * 
     * Data source priority:
     * 1. Primary EKF core position estimate (highest quality)
     * 2. Alternative EKF core estimates (if primary unavailable)
     * 3. Raw GPS measurements (fallback, lower quality)
     * 4. No data available (return false)
     * 
     * Location structure components:
     * - Latitude: Degrees * 1e7 (WGS-84 geodetic)
     * - Longitude: Degrees * 1e7 (WGS-84 geodetic)  
     * - Altitude: Millimeters above WGS-84 ellipsoid
     * 
     * Example usage with quality checking:
     * @code{.cpp}
     * void update_global_position() {
     *     Location current_location;
     *     if (ekf2.getLLH(current_location)) {
     *         // Check data quality before use
     *         nav_filter_status filter_status;
     *         ekf2.getFilterStatus(filter_status);
     *         
     *         if (filter_status.flags.horiz_pos_abs && ekf2.healthy()) {
     *             // High-quality EKF position - safe for navigation
     *             update_waypoint_navigation(current_location);
     *             log_position_estimate(current_location, "EKF");
     *         } else {
     *             // Lower quality data - use with caution
     *             log_position_estimate(current_location, "GPS_RAW");
     *             limit_autonomous_functions();
     *         }
     *     } else {
     *         // No position data - implement failsafe
     *         gcs().send_text(MAV_SEVERITY_CRITICAL, "No position data available");
     *         trigger_position_lost_failsafe();
     *     }
     * }
     * @endcode
     * 
     * @see getFilterStatus() for detailed data quality assessment
     * @see getPosNE() for relative position in NED frame
     * @see getOriginLLH() for EKF coordinate system origin
     */
    bool getLLH(Location &loc) const;

    /**
     * @brief Get EKF coordinate system origin in WGS-84 coordinates
     * 
     * @details Retrieves the latitude, longitude, and altitude of the NED coordinate
     *          system origin used by the EKF for relative position calculations.
     *          All NED positions from getPosNE() and getPosD() are relative to
     *          this reference point.
     * 
     * @param[out] loc  Origin location in WGS-84 coordinates
     * 
     * @return true if origin has been established and is valid
     * 
     * @retval true  Origin is set and coordinate transformations are valid
     * @retval false Origin not established (initialization incomplete, GPS unavailable)
     * 
     * @note The origin is typically established automatically during EKF initialization
     *       when sufficient GPS data becomes available. It can also be set manually
     *       using setOriginLLH() before initialization.
     * 
     * @attention All relative position calculations depend on this origin. If the
     *           origin changes (due to reinitialization), all stored waypoints
     *           and position references must be updated accordingly.
     * 
     * @warning A return value of false indicates that NED position estimates
     *          may be unreliable or unavailable. Avoid using relative position
     *          data until a valid origin is established.
     * 
     * Origin establishment:
     * - Automatic: Set to first good GPS position during initialization
     * - Manual: Can be pre-configured using setOriginLLH()
     * - Persistence: Maintained across EKF resets when possible
     * - Updates: Origin typically remains fixed during flight
     * 
     * Usage for coordinate transformations:
     * @code{.cpp}
     * void transform_waypoint_to_ned(const Location &global_waypoint, Vector2f &ned_waypoint) {
     *     Location ekf_origin;
     *     if (ekf2.getOriginLLH(ekf_origin)) {
     *         // Calculate NED offset from origin to waypoint
     *         ned_waypoint = location_diff(ekf_origin, global_waypoint);
     *         
     *         gcs().send_text(MAV_SEVERITY_INFO,
     *                        "Waypoint: %.1fm N, %.1fm E from origin",
     *                        ned_waypoint.x, ned_waypoint.y);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_ERROR, "EKF origin not available");
     *         // Cannot perform coordinate transformation
     *         waypoint_transformation_failed();
     *     }
     * }
     * 
     * void log_coordinate_system_info() {
     *     Location origin;
     *     if (ekf2.getOriginLLH(origin)) {
     *         logger.Write("ORGN", "TimeUS,Lat,Lng,Alt", "QiBi",
     *                     AP_HAL::micros64(),
     *                     origin.lat, origin.lng, origin.alt);
     *     }
     * }
     * @endcode
     * 
     * @see setOriginLLH() for manual origin configuration
     * @see getPosNE() for relative position measurements
     * @see Location::diff() for coordinate transformation utilities
     */
    bool getOriginLLH(Location &loc) const;

    /**
     * @brief Set EKF coordinate system origin manually
     * 
     * @details Configures the latitude, longitude, and altitude reference point
     *          for the EKF's NED coordinate system. All subsequent relative position
     *          calculations will be performed relative to this origin point.
     * 
     * @param[in] loc  Desired origin location in WGS-84 coordinates
     * 
     * @return true if origin was set successfully
     * 
     * @retval true  Origin updated successfully, NED coordinate system reconfigured
     * @retval false Origin setting rejected (vehicle armed, invalid location, or EKF constraints)
     * 
     * @note This function allows manual configuration of the coordinate system
     *       origin before automatic initialization, or reset of the origin during
     *       ground operations when precise reference positioning is required.
     * 
     * @warning Setting the origin during flight or while armed is prohibited for
     *          safety reasons as it would cause sudden position reference changes
     *          that could disrupt flight control systems.
     * 
     * @attention Changing the origin invalidates all previously calculated relative
     *           positions, waypoints, and geofence boundaries. Update all position-
     *           dependent systems after origin changes.
     * 
     * Setting restrictions:
     * - Vehicle must be disarmed (safety requirement)
     * - EKF must not be in active flight mode
     * - Location must be valid (reasonable lat/lon/alt values)
     * - GPS reception should be available for validation
     * 
     * Common use cases:
     * - Pre-flight setup with known survey coordinates
     * - Mission planning with specific reference points
     * - Multi-vehicle operations requiring common coordinate systems
     * - Ground testing with simulated positions
     * 
     * Example usage for survey operations:
     * @code{.cpp}
     * void setup_survey_origin() {
     *     // Check vehicle is safe for origin change
     *     if (hal.util->get_soft_armed()) {
     *         gcs().send_text(MAV_SEVERITY_ERROR, "Cannot set origin while armed");
     *         return;
     *     }
     *     
     *     // Configure known survey reference point
     *     Location survey_origin;
     *     survey_origin.lat = 123456789;  // 12.3456789 degrees * 1e7
     *     survey_origin.lng = -987654321; // -98.7654321 degrees * 1e7  
     *     survey_origin.alt = 152400;     // 152.4 meters * 1000
     *     
     *     if (ekf2.setOriginLLH(survey_origin)) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Survey origin set successfully");
     *         
     *         // Update mission waypoints relative to new origin
     *         mission.update_origin_reference(survey_origin);
     *         
     *         // Reset geofence boundaries
     *         geofence.update_origin(survey_origin);
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_ERROR, "Failed to set survey origin");
     *     }
     * }
     * @endcode
     * 
     * @see getOriginLLH() for retrieving current origin
     * @see resetHeightDatum() for altitude reference management
     * @see AP_Mission::update_origin() for waypoint coordinate updates
     */
    bool setOriginLLH(const Location &loc);

    /**
     * @brief Get estimated height above ground level
     * 
     * @details Retrieves the current height estimate above the local ground surface
     *          from the primary EKF core. This measurement is derived from range
     *          finder sensors and/or terrain database information when available.
     * 
     * @param[out] HAGL  Height above ground level in meters
     * 
     * @return true if ground height estimation is active and valid
     * 
     * @retval true  HAGL estimate is available and reliable for terrain following
     * @retval false Ground height not estimated (no rangefinder, terrain data unavailable)
     * 
     * @note HAGL estimation requires either range finder sensors or terrain database
     *       information. Without these sources, the function returns false and
     *       altitude control must rely on barometric or GPS altitude references.
     * 
     * @attention HAGL accuracy depends on terrain characteristics and sensor
     *           limitations. Steep terrain, vegetation, or sensor range limits
     *           can affect measurement quality.
     * 
     * @warning Use HAGL data carefully for low-altitude operations. Verify sensor
     *          health and consider terrain characteristics when relying on HAGL
     *          for obstacle avoidance or terrain following.
     * 
     * Data sources for HAGL estimation:
     * - Range finder sensors: Direct ground distance measurement
     * - Terrain database: Global elevation data with GPS position
     * - Synthetic aperture radar: Advanced terrain mapping (if available)
     * - Optical flow: Indirect height estimation from flow scaling
     * 
     * Typical applications:
     * - Terrain following for mapping missions
     * - Automatic landing altitude control
     * - Obstacle avoidance in low-altitude flight
     * - Ground proximity warning systems
     * 
     * Example usage for terrain following:
     * @code{.cpp}
     * void update_terrain_following() {
     *     float height_agl;
     *     if (ekf2.getHAGL(height_agl)) {
     *         // HAGL available - use for terrain following
     *         float target_agl = 50.0f; // 50 meter target height
     *         float height_error = target_agl - height_agl;
     *         
     *         // Apply altitude correction to maintain terrain clearance
     *         if (fabsf(height_error) > 5.0f) {
     *             adjust_altitude_for_terrain(height_error);
     *         }
     *         
     *         // Check for proximity warnings
     *         if (height_agl < 20.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "Low altitude: %.1fm AGL", height_agl);
     *         }
     *         
     *         logger.Write("HAGL", "TimeUS,Alt", "Qf",
     *                     AP_HAL::micros64(), height_agl);
     *     } else {
     *         // No HAGL - use barometric altitude with caution
     *         gcs().send_text(MAV_SEVERITY_INFO, "HAGL not available - using barometric alt");
     *         use_barometric_altitude_control();
     *     }
     * }
     * @endcode
     * 
     * @see getPosD() for barometric altitude reference
     * @see AP_RangeFinder for range sensor configuration
     * @see AP_Terrain for terrain database integration
     */
    bool getHAGL(float &HAGL) const;

    /**
     * @brief Get vehicle attitude as Euler angles
     * 
     * @details Retrieves the current vehicle attitude estimate from the primary
     *          EKF core, expressed as Euler angles (roll, pitch, yaw) in radians.
     *          These angles represent the vehicle's orientation relative to the
     *          NED coordinate frame.
     * 
     * @param[out] eulers  Euler angle vector in radians (roll, pitch, yaw)
     * 
     * @note Euler angles provide an intuitive representation of vehicle attitude
     *       but suffer from gimbal lock at ±90° pitch. For control algorithms,
     *       consider using quaternion representations when possible.
     * 
     * @attention Euler angle representation has singularities at pitch = ±π/2
     *           radians (±90°). Near these conditions, yaw angle may become
     *           undefined or exhibit rapid changes.
     * 
     * Angle definitions:
     * - Roll (eulers.x): Rotation about forward axis (positive = right wing down)
     * - Pitch (eulers.y): Rotation about right axis (positive = nose up)  
     * - Yaw (eulers.z): Rotation about down axis (positive = nose right, clockwise from above)
     * 
     * @warning Attitude estimates are only valid when the EKF is healthy and
     *          properly initialized. Always check filter health before using
     *          attitude data for flight control.
     * 
     * Coordinate system convention:
     * - Roll: -π to +π radians (-180° to +180°)
     * - Pitch: -π/2 to +π/2 radians (-90° to +90°)  
     * - Yaw: -π to +π radians (-180° to +180°)
     * 
     * Example usage for attitude control:
     * @code{.cpp}
     * void update_attitude_control() {
     *     Vector3f current_attitude;
     *     ekf2.getEulerAngles(current_attitude);
     *     
     *     // Convert to degrees for logging and display
     *     float roll_deg = degrees(current_attitude.x);
     *     float pitch_deg = degrees(current_attitude.y);
     *     float yaw_deg = degrees(current_attitude.z);
     *     
     *     // Check for unusual attitudes
     *     if (fabsf(roll_deg) > 45.0f || fabsf(pitch_deg) > 30.0f) {
     *         gcs().send_text(MAV_SEVERITY_WARNING,
     *                        "Extreme attitude: R=%.1f P=%.1f Y=%.1f",
     *                        roll_deg, pitch_deg, yaw_deg);
     *     }
     *     
     *     // Apply attitude corrections
     *     Vector3f target_attitude = get_target_attitude();
     *     Vector3f attitude_error = target_attitude - current_attitude;
     *     apply_attitude_correction(attitude_error);
     *     
     *     // Log attitude data
     *     logger.Write("ATT", "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw", 
     *                 "Qffffff",
     *                 AP_HAL::micros64(),
     *                 degrees(target_attitude.x), roll_deg,
     *                 degrees(target_attitude.y), pitch_deg,
     *                 degrees(target_attitude.z), yaw_deg);
     * }
     * @endcode
     * 
     * @see getQuaternion() for gimbal-lock-free attitude representation
     * @see getRotationBodyToNED() for direction cosine matrix
     * @see AP_AHRS for attitude and heading reference system integration
     */
    void getEulerAngles(Vector3f &eulers) const;

    /**
     * @brief Get rotation matrix from body frame to NED frame
     * 
     * @details Retrieves the direction cosine matrix (DCM) that transforms vectors
     *          from the vehicle's body coordinate frame to the North-East-Down
     *          navigation frame. This matrix represents the vehicle's complete
     *          3D orientation.
     * 
     * @param[out] mat  3x3 rotation matrix (body to NED transformation)
     * 
     * @note The rotation matrix provides a singularity-free attitude representation
     *       that is ideal for vector transformations and control calculations.
     *       Unlike Euler angles, DCM remains well-conditioned at all attitudes.
     * 
     * @attention The returned matrix is orthonormal (orthogonal with unit determinant)
     *           and represents a pure rotation without scaling or reflection.
     *           Numerical errors may cause slight deviations from perfect orthogonality.
     * 
     * Matrix interpretation:
     * - mat transforms body-frame vectors to NED-frame vectors
     * - mat.transposed() transforms NED-frame vectors to body-frame vectors
     * - Matrix elements represent direction cosines between coordinate axes
     * 
     * Body to NED transformation usage:
     * @code
     * Vector3f body_vector = Vector3f(1, 0, 0);  // Forward direction in body frame
     * Vector3f ned_vector = mat * body_vector;   // Forward direction in NED frame
     * @endcode
     * 
     * @warning Ensure EKF health before using the rotation matrix for flight
     *          control. Invalid attitude estimates will result in incorrect
     *          coordinate transformations.
     * 
     * Applications:
     * - Coordinate frame transformations for sensor data
     * - Control vector rotation for autopilot commands
     * - Wind vector transformation for airspeed calculations
     * - Gravity compensation in accelerometer processing
     * 
     * Example usage for sensor data transformation:
     * @code{.cpp}
     * void transform_sensor_data() {
     *     Matrix3f body_to_ned;
     *     ekf2.getRotationBodyToNED(body_to_ned);
     *     
     *     // Transform accelerometer data from body to NED frame
     *     Vector3f accel_body = ins.get_accel();
     *     Vector3f accel_ned = body_to_ned * accel_body;
     *     
     *     // Extract gravity-compensated horizontal acceleration
     *     Vector2f horizontal_accel = Vector2f(accel_ned.x, accel_ned.y);
     *     
     *     // Transform wind vector from NED to body frame for airspeed calculation
     *     Vector3f wind_ned;
     *     ekf2.getWind(wind_ned);
     *     Vector3f wind_body = body_to_ned.transposed() * wind_ned;
     *     
     *     // Log transformation data
     *     logger.Write("XFRM", "TimeUS,AccN,AccE,WndX,WndY", "Qffff",
     *                 AP_HAL::micros64(),
     *                 accel_ned.x, accel_ned.y,
     *                 wind_body.x, wind_body.y);
     * }
     * @endcode
     * 
     * @see getQuaternion() for quaternion attitude representation
     * @see getEulerAngles() for Euler angle attitude representation
     * @see Matrix3f class documentation for matrix operations
     */
    void getRotationBodyToNED(Matrix3f &mat) const;

    /**
     * @brief Get quaternion rotation from body frame to NED frame for specific core
     * 
     * @details Retrieves the quaternion representation of vehicle attitude from
     *          a specified EKF core instance, representing the rotation from
     *          body-fixed coordinates to North-East-Down navigation frame.
     * 
     * @param[in]  instance  EKF core instance index (0-2, or -1 for primary)
     * @param[out] quat      Quaternion representing body-to-NED rotation
     * 
     * @note Quaternions provide a compact, singularity-free representation of
     *       3D rotations that is computationally efficient and numerically
     *       stable for all possible vehicle attitudes.
     * 
     * @attention When instance is -1 or out of range, data from the primary
     *           core is returned. This provides a consistent interface for
     *           accessing the best available attitude estimate.
     * 
     * Quaternion properties:
     * - Unit quaternion: |q| = 1 (normalized magnitude)
     * - Conjugate q* provides NED-to-body transformation
     * - Hamilton convention: q = w + xi + yj + zk
     * - Rotation of vector v: v' = q * v * q*
     * 
     * @warning Quaternion accuracy depends on EKF health and sensor quality.
     *          Always validate filter status before using quaternion data
     *          for critical flight control operations.
     * 
     * Example usage for multi-core attitude monitoring:
     * @code{.cpp}
     * void monitor_attitude_consistency() {
     *     uint8_t num_cores = ekf2.activeCores();
     *     
     *     for (uint8_t i = 0; i < num_cores; i++) {
     *         Quaternion core_quat;
     *         ekf2.getQuaternionBodyToNED(i, core_quat);
     *         
     *         // Convert to Euler for comparison
     *         Vector3f euler;
     *         core_quat.to_euler(euler.x, euler.y, euler.z);
     *         
     *         logger.Write("QUAT", "TimeUS,Core,Q1,Q2,Q3,Q4,Roll,Pitch,Yaw", "QBffffff",
     *                     AP_HAL::micros64(), i,
     *                     core_quat.q1, core_quat.q2, core_quat.q3, core_quat.q4,
     *                     degrees(euler.x), degrees(euler.y), degrees(euler.z));
     *     }
     * }
     * @endcode
     * 
     * @see getQuaternion() for primary core quaternion access
     * @see getRotationBodyToNED() for matrix representation
     * @see Quaternion class for mathematical operations
     */
    void getQuaternionBodyToNED(int8_t instance, Quaternion &quat) const;

    /**
     * @brief Get quaternion rotation from NED frame to autopilot axes
     * 
     * @details Retrieves the quaternion representing the rotation from the
     *          North-East-Down navigation frame to the autopilot's coordinate
     *          system. This accounts for any AHRS trim corrections applied
     *          to align the IMU frame with the vehicle's true orientation.
     * 
     * @param[out] quat  Quaternion representing NED-to-autopilot rotation
     * 
     * @note This quaternion includes AHRS trim corrections that compensate for
     *       IMU mounting misalignment relative to the vehicle's reference axes.
     *       It provides the final attitude estimate used by the autopilot.
     * 
     * @attention The difference between this quaternion and getQuaternionBodyToNED()
     *           reflects AHRS trim corrections. Large differences may indicate
     *           IMU mounting errors or excessive trim requirements.
     * 
     * Autopilot coordinate system:
     * - Corrected for IMU mounting misalignment
     * - Includes AHRS trim adjustments (AHRS_TRIM_X, AHRS_TRIM_Y)
     * - Represents the vehicle's true orientation for flight control
     * - Used for autopilot control calculations and display
     * 
     * @warning Excessive AHRS trim values (>5°) may indicate mechanical
     *          mounting problems or IMU calibration issues that should be
     *          addressed through proper installation rather than trim.
     * 
     * Example usage for attitude control:
     * @code{.cpp}
     * void update_stabilization_control() {
     *     Quaternion current_attitude;
     *     ekf2.getQuaternion(current_attitude);
     *     
     *     // Get target attitude from pilot input or navigation system
     *     Quaternion target_attitude = get_target_attitude_quaternion();
     *     
     *     // Calculate attitude error quaternion
     *     Quaternion error_quat = target_attitude * current_attitude.inverse();
     *     
     *     // Extract rotation vector for control
     *     Vector3f rotation_error;
     *     float error_angle;
     *     error_quat.to_axis_angle(rotation_error, error_angle);
     *     
     *     // Apply attitude control
     *     Vector3f control_output = attitude_controller.update(rotation_error * error_angle);
     *     
     *     // Log attitude control data
     *     logger.Write("ATTC", "TimeUS,TarQ1,TarQ2,TarQ3,TarQ4,CurQ1,CurQ2,CurQ3,CurQ4", 
     *                 "Qffffffff",
     *                 AP_HAL::micros64(),
     *                 target_attitude.q1, target_attitude.q2, target_attitude.q3, target_attitude.q4,
     *                 current_attitude.q1, current_attitude.q2, current_attitude.q3, current_attitude.q4);
     * }
     * @endcode
     * 
     * @see getQuaternionBodyToNED() for specific core quaternion access
     * @see AP_AHRS::get_trim() for AHRS trim configuration
     * @see Quaternion::inverse() for coordinate frame transformations
     */
    void getQuaternion(Quaternion &quat) const;

    /**
     * @brief Get EKF innovation sequences for filter monitoring
     * 
     * @details Retrieves the current innovation values from the primary EKF core
     *          for all major sensor types. Innovations represent the difference
     *          between predicted and measured sensor values, providing insight
     *          into filter performance and sensor health.
     * 
     * @param[out] velInnov  Velocity innovations in m/s (North, East, Down)
     * @param[out] posInnov  Position innovations in m (North, East, Down)
     * @param[out] magInnov  Magnetometer innovations in measurement units (X, Y, Z)
     * @param[out] tasInnov  True airspeed innovation in m/s
     * @param[out] yawInnov  Yaw angle innovation in radians
     * 
     * @return true if innovation data is available from primary core
     * 
     * @retval true  Innovation data available and valid for analysis
     * @retval false Primary core unavailable or innovation data not ready
     * 
     * @note Small innovations indicate good agreement between sensor measurements
     *       and EKF predictions, while large innovations suggest sensor problems,
     *       modeling errors, or challenging flight conditions.
     * 
     * @attention Persistent large innovations may indicate sensor failures,
     *           calibration errors, or inadequate filter tuning. Monitor
     *           innovation trends for early fault detection.
     * 
     * Innovation interpretation:
     * - Small values: Good sensor-model agreement, healthy operation
     * - Large values: Poor agreement, possible sensor/model problems
     * - Persistent bias: Systematic errors requiring investigation
     * - Random variations: Normal measurement noise
     * 
     * @warning Innovation monitoring is essential for detecting sensor failures
     *          before they cause navigation divergence. Implement innovation-based
     *          health checks for reliable autonomous operation.
     * 
     * Typical innovation ranges (well-tuned system):
     * - Velocity: <1 m/s for GPS, <0.5 m/s for flow
     * - Position: <5 m for GPS, <2 m for precision systems
     * - Magnetometer: <50 units for calibrated compass
     * - Airspeed: <2 m/s for calibrated pitot system
     * - Yaw: <0.1 rad (6°) for good magnetic/GPS heading
     * 
     * Example usage for sensor health monitoring:
     * @code{.cpp}
     * void monitor_ekf_innovations() {
     *     Vector3f vel_innov, pos_innov, mag_innov;
     *     float tas_innov, yaw_innov;
     *     
     *     if (ekf2.getInnovations(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov)) {
     *         // Check for excessive innovations indicating sensor problems
     *         float vel_innov_mag = vel_innov.length();
     *         float pos_innov_mag = pos_innov.length();
     *         float mag_innov_mag = mag_innov.length();
     *         
     *         // Alert on high innovation values
     *         if (vel_innov_mag > 2.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "High velocity innovation: %.2f m/s", vel_innov_mag);
     *         }
     *         
     *         if (pos_innov_mag > 10.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "High position innovation: %.2f m", pos_innov_mag);
     *         }
     *         
     *         if (fabsf(yaw_innov) > 0.2f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "High yaw innovation: %.1f degrees", degrees(yaw_innov));
     *         }
     *         
     *         // Log innovations for analysis
     *         logger.Write("INNV", "TimeUS,VN,VE,VD,PN,PE,PD,MX,MY,MZ,TAS,Yaw", "Qfffffffffff",
     *                     AP_HAL::micros64(),
     *                     vel_innov.x, vel_innov.y, vel_innov.z,
     *                     pos_innov.x, pos_innov.y, pos_innov.z,
     *                     mag_innov.x, mag_innov.y, mag_innov.z,
     *                     tas_innov, degrees(yaw_innov));
     *     }
     * }
     * @endcode
     * 
     * @see getVariances() for innovation consistency test ratios
     * @see getFilterFaults() for automatic fault detection results
     * @see healthy() for overall filter health assessment
     */
    bool getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const;

    /**
     * @brief Get EKF innovation consistency test ratios and variances
     * 
     * @details Retrieves normalized innovation variances and consistency metrics
     *          from the primary EKF core. These values indicate how well sensor
     *          measurements agree with filter predictions relative to expected
     *          noise levels.
     * 
     * @param[out] velVar  Velocity innovation variance ratio (dimensionless)
     * @param[out] posVar  Position innovation variance ratio (dimensionless)  
     * @param[out] hgtVar  Height innovation variance ratio (dimensionless)
     * @param[out] magVar  Magnetometer innovation variance ratios (X, Y, Z axes)
     * @param[out] tasVar  True airspeed innovation variance ratio (dimensionless)
     * @param[out] offset  Innovation test offset values (implementation specific)
     * 
     * @return true if variance data is available from primary core
     * 
     * @retval true  Variance data available and valid for analysis
     * @retval false Primary core unavailable or variance data not ready
     * 
     * @note Innovation variance ratios are normalized by expected measurement
     *       noise, providing dimensionless metrics for sensor health assessment.
     *       Values near 1.0 indicate optimal sensor-filter agreement.
     * 
     * @attention Variance ratios significantly greater than 1.0 indicate either
     *           sensor problems (high noise, bias, failure) or filter tuning
     *           issues (incorrect noise parameters, inadequate modeling).
     * 
     * Variance ratio interpretation:
     * - ~1.0: Optimal agreement, well-tuned system
     * - >2.0: Sensor noise higher than expected, possible problems
     * - >5.0: Significant sensor issues or severe filter mis-tuning
     * - <0.5: Sensor noise lower than expected, possibly over-conservative tuning
     * 
     * @warning High variance ratios (>5.0) indicate unreliable measurements
     *          that may cause navigation errors. Consider sensor recalibration,
     *          replacement, or filter parameter adjustment.
     * 
     * Applications:
     * - Sensor health monitoring and fault detection
     * - Filter tuning validation and optimization
     * - Quality assessment for navigation accuracy estimation
     * - Automatic sensor switching and failover logic
     * 
     * Example usage for adaptive sensor management:
     * @code{.cpp}
     * void assess_sensor_quality() {
     *     float vel_var, pos_var, hgt_var, tas_var;
     *     Vector3f mag_var;
     *     Vector2f offset;
     *     
     *     if (ekf2.getVariances(vel_var, pos_var, hgt_var, mag_var, tas_var, offset)) {
     *         // Assess GPS quality based on position variance
     *         if (pos_var > 5.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "GPS quality degraded: variance ratio %.1f", pos_var);
     *             consider_gps_switch();
     *         }
     *         
     *         // Monitor magnetometer health
     *         float mag_var_max = MAX(MAX(mag_var.x, mag_var.y), mag_var.z);
     *         if (mag_var_max > 3.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "Compass variance high: %.1f", mag_var_max);
     *             check_compass_calibration();
     *         }
     *         
     *         // Validate airspeed sensor
     *         if (tas_var > 4.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "Airspeed sensor issues: variance %.1f", tas_var);
     *             consider_airspeed_sensor_disable();
     *         }
     *         
     *         // Log variance ratios for tuning analysis
     *         logger.Write("VARR", "TimeUS,Vel,Pos,Hgt,MagX,MagY,MagZ,TAS", "Qfffffff",
     *                     AP_HAL::micros64(),
     *                     vel_var, pos_var, hgt_var,
     *                     mag_var.x, mag_var.y, mag_var.z, tas_var);
     *     }
     * }
     * @endcode
     * 
     * @see getInnovations() for raw innovation sequences
     * @see getFilterFaults() for automated fault detection
     * @see AP_NavEKF2_Tuning for parameter adjustment guidance
     */
    bool getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const;

    /**
     * @brief Check if compass/magnetometer is being used for heading estimation
     * 
     * @details Determines whether the EKF2 system is currently using magnetometer
     *          measurements for heading estimation and yaw angle updates. This
     *          status can change dynamically based on sensor health, interference
     *          levels, and flight conditions.
     * 
     * @return true if compass is active and being used for heading estimation
     * 
     * @retval true  Magnetometer measurements are being used for yaw estimation
     * @retval false Compass disabled, failed, or replaced by alternative heading source
     * 
     * @note This function is public to enable reporting through the AHRS system
     *       and to provide visibility into the heading estimation source for
     *       ground control station displays and logging systems.
     * 
     * @attention Compass usage can be disabled automatically due to magnetic
     *           interference, calibration problems, or explicit parameter
     *           configuration. GPS course-over-ground may be used as alternative.
     * 
     * Factors affecting compass usage:
     * - EK2_MAG_CAL parameter settings (magnetometer calibration mode)
     * - Magnetic interference detection and mitigation
     * - Sensor health and calibration quality
     * - Flight phase (e.g., disabled during ground operations)
     * - Manual override through EK2_MAG_MASK parameter
     * 
     * Alternative heading sources when compass disabled:
     * - GPS course-over-ground (requires vehicle motion)
     * - External navigation systems (visual-inertial odometry)
     * - Gyroscope integration (short-term only)
     * - Dual GPS heading (requires GPS separation)
     * 
     * @warning When compass is not being used, heading accuracy depends on
     *          alternative sources. GPS course requires vehicle motion and
     *          may be unreliable during hover or slow flight.
     * 
     * Example usage for system monitoring:
     * @code{.cpp}
     * void report_navigation_sources() {
     *     bool using_compass = ekf2.use_compass();
     *     bool using_gps = ekf2.configuredToUseGPSForPosXY();
     *     
     *     // Report heading source to ground control station
     *     if (using_compass) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "EKF2 using compass for heading");
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_INFO, "EKF2 compass disabled - using GPS course");
     *         
     *         // Check if vehicle has sufficient motion for GPS heading
     *         Vector3f velocity;
     *         ekf2.getVelNED(velocity);
     *         float ground_speed = velocity.xy().length();
     *         
     *         if (ground_speed < 2.0f) {
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                            "Low speed (%.1f m/s) - GPS heading unreliable", ground_speed);
     *         }
     *     }
     *     
     *     // Log navigation source configuration
     *     logger.Write("NSRC", "TimeUS,Compass,GPS,Speed", "Qccf",
     *                 AP_HAL::micros64(),
     *                 using_compass ? 1 : 0,
     *                 using_gps ? 1 : 0,
     *                 ground_speed);
     * }
     * @endcode
     * 
     * @see getMagNED() for compass field measurements
     * @see getMagOffsets() for compass calibration status
     * @see AP_Compass::use() for compass hardware configuration
     */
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

    // Set to true if the terrain underneath is stable enough to be used as a height reference
    // in combination with a range finder. Set to false if the terrain underneath the vehicle
    // cannot be used as a height reference. Use to prevent range finder operation otherwise
    // enabled by the combination of EK2_RNG_AID_HGT and EK2_RNG_USE_SPD parameters.
    void setTerrainHgtStable(bool val);

    /*
    return the filter fault status as a bitmasked integer for the specified instance
    An out of range instance (eg -1) returns data for the primary instance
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
    return filter gps quality check status for the specified instance
    An out of range instance (eg -1) returns data for the primary instance
    */
    void  getFilterGpsStatus(nav_gps_status &faults) const;

    /*
    return filter status flags for the specified instance
    An out of range instance (eg -1) returns data for the primary instance
    */
    void  getFilterStatus(nav_filter_status &status) const;

    // send an EKF_STATUS_REPORT message to GCS
    void send_status_report(class GCS_MAVLINK &link) const;

    // provides the height limit to be observed by the control loops
    // returns false if no height limiting is required
    // this is needed to ensure the vehicle does not fly too high when using optical flow navigation
    bool getHeightControlLimit(float &height) const;

    // return the amount of yaw angle change (in radians) due to the last yaw angle reset or core selection switch
    // returns the time of the last yaw angle reset or 0 if no reset has ever occurred
    uint32_t getLastYawResetAngle(float &yawAngDelta);

    // return the amount of NE position change due to the last position reset in metres
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastPosNorthEastReset(Vector2f &posDelta);

    // return the amount of NE velocity change due to the last velocity reset in metres/sec
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastVelNorthEastReset(Vector2f &vel) const;

    // return the amount of vertical position change due to the last reset in metres
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastPosDownReset(float &posDelta);

    // set and save the _baroAltNoise parameter
    void set_baro_alt_noise(float noise) { _baroAltNoise.set_and_save(noise); };

    // allow the enable flag to be set by Replay
    void set_enable(bool enable) { _enable.set_enable(enable); }

    // get the enable parameter
    bool get_enable(void) const { return bool(_enable.get()); }
    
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

    /*
      check if switching lanes will reduce the normalised
      innovations. This is called when the vehicle code is about to
      trigger an EKF failsafe, and it would like to avoid that by
      using a different EKF lane
     */
    void checkLaneSwitch(void);

    /*
      Request a reset of the EKF yaw. This is called when the vehicle code is about to
      trigger an EKF failsafe, and it would like to avoid that.
     */
    void requestYawReset(void);

    // write EKF information to on-board logs
    void Log_Write();

    // check if external navigation is being used for yaw observation
    bool isExtNavUsedForYaw(void) const;

    // check if configured to use GPS for horizontal position estimation
    bool configuredToUseGPSForPosXY(void) const;

    // Writes the default equivalent airspeed in m/s to be used in forward flight if a measured airspeed is required and not available.
    void writeDefaultAirSpeed(float airspeed);

    // get a yaw estimator instance
    const EKFGSF_yaw *get_yawEstimator(void) const;
    
private:
    /**
     * @name Core Management and Timing Variables
     * @brief Internal variables for multi-core EKF management and timing control
     * @{
     */

    /**
     * @brief Number of allocated EKF cores
     * 
     * @details Tracks the number of currently allocated and active EKF2 core
     *          instances. Determined during initialization based on available
     *          IMU sensors and the EK2_IMU_MASK parameter setting.
     * 
     * @note Valid range: 0-3 cores depending on system configuration
     * @see activeCores() for public access to this information
     */
    uint8_t num_cores;

    /**
     * @brief Index of current primary core
     * 
     * @details Identifies which EKF core is currently selected as the primary
     *          source for navigation data. The primary core selection is based
     *          on innovation consistency and overall health metrics.
     * 
     * @note Valid range: 0 to (num_cores-1), or -1 if no primary selected
     * @see getPrimaryCoreIndex() for public access to this information
     */
    uint8_t primary;

    /**
     * @brief Pointer to array of EKF core instances
     * 
     * @details Dynamically allocated array of NavEKF2_core objects, one for
     *          each active IMU sensor. Each core runs an independent EKF
     *          instance for redundancy and reliability.
     * 
     * @warning Memory allocation failure during initialization will leave
     *          this pointer as nullptr, preventing EKF operation.
     * 
     * @see NavEKF2_core for individual core implementation details
     */
    NavEKF2_core *core = nullptr;

    /**
     * @brief Core memory allocation failure flag
     * 
     * @details Set to true if memory allocation for EKF cores failed during
     *          initialization. Used to prevent attempts to use unallocated
     *          core instances.
     * 
     * @warning When true, the EKF system is non-functional and the vehicle
     *          should not be armed for flight operations.
     */
    bool core_malloc_failed;

    /**
     * @brief IMU frame time in microseconds
     * 
     * @details Time duration of a single IMU measurement frame, calculated
     *          from the configured IMU sample rate. Used for timing
     *          calculations and prediction step sizing.
     * 
     * @note Typical values: 1250μs (800Hz), 2500μs (400Hz), 10000μs (100Hz)
     */
    uint32_t _frameTimeUsec;

    /**
     * @brief Expected IMU frames per EKF prediction step
     * 
     * @details Number of IMU frames expected between EKF prediction updates.
     *          Controls the prediction step size and computational load
     *          distribution.
     * 
     * @note Higher values reduce computational load but may reduce accuracy
     * @note Typical values: 1-4 frames per prediction
     */
    uint8_t  _framesPerPrediction;

    /** @} */ // End of Core Management and Timing Variables group

    /**
     * @name EKF2 Configurable Parameters
     * @brief Core tuning parameters for Extended Kalman Filter operation
     * 
     * @details These parameters control the fundamental behavior of the EKF2 navigation
     *          system including sensor noise models, process noise characteristics,
     *          and fusion gate thresholds. Proper tuning is essential for optimal
     *          navigation performance and reliability.
     * 
     * @warning Modifying these parameters during flight can cause navigation failures
     *          and vehicle loss. All parameter changes should be thoroughly tested
     *          in simulation and ground testing before flight operations.
     * 
     * @attention Parameter values are vehicle-specific and depend on sensor quality,
     *           vehicle dynamics, and operating environment. Use conservative values
     *           and validate performance through flight testing.
     * @{
     */

    /**
     * @brief EKF2 system enable/disable control
     * 
     * @details Master enable switch for the EKF2 navigation system. When disabled,
     *          the system will not initialize cores or provide navigation estimates.
     * 
     * @param _enable  0=Disabled, 1=Enabled
     * 
     * @warning Setting to 0 during flight will cause immediate navigation failure.
     *          Only disable for ground testing or when using alternative navigation.
     * 
     * @note Default: 1 (Enabled)
     * @note Range: 0-1
     */
    AP_Int8  _enable;

    /**
     * @brief GPS horizontal velocity measurement noise standard deviation
     * 
     * @details Represents the expected 1-sigma accuracy of GPS horizontal velocity
     *          measurements. This parameter affects how much the EKF trusts GPS
     *          velocity data relative to IMU integration.
     * 
     * @param _gpsHorizVelNoise  GPS horizontal velocity noise in m/s
     * 
     * @warning Too low values can cause GPS velocity to dominate, leading to jerky
     *          navigation. Too high values reduce GPS velocity correction effectiveness.
     * 
     * @note Typical values: 0.1-0.5 m/s for quality GPS receivers
     * @note Higher values for challenging environments or poor GPS quality
     * @note Default: 0.3 m/s
     * @note Range: 0.05-5.0 m/s
     */
    AP_Float _gpsHorizVelNoise;

    /**
     * @brief GPS vertical velocity measurement noise standard deviation
     * 
     * @details Represents the expected 1-sigma accuracy of GPS vertical velocity
     *          measurements. GPS vertical velocity is typically less accurate than
     *          horizontal velocity due to satellite geometry effects.
     * 
     * @param _gpsVertVelNoise  GPS vertical velocity noise in m/s
     * 
     * @warning Vertical velocity accuracy is critical for altitude control.
     *          Conservative (higher) values recommended for safety.
     * 
     * @note Typical values: 0.2-0.7 m/s (higher than horizontal velocity noise)
     * @note Default: 0.5 m/s
     * @note Range: 0.05-5.0 m/s
     */
    AP_Float _gpsVertVelNoise;

    /**
     * @brief GPS horizontal position measurement noise standard deviation
     * 
     * @details Represents the expected 1-sigma accuracy of GPS horizontal position
     *          measurements. This directly affects position hold accuracy and
     *          waypoint navigation precision.
     * 
     * @param _gpsHorizPosNoise  GPS horizontal position noise in meters
     * 
     * @warning Too low values can cause GPS position jumps to severely disturb
     *          navigation. Too high values reduce position correction effectiveness.
     * 
     * @note Typical values: 1.0-3.0m for consumer GPS, 0.3-1.0m for RTK systems
     * @note Consider HDOP variations and multipath environments
     * @note Default: 2.5 m
     * @note Range: 0.1-10.0 m
     */
    AP_Float _gpsHorizPosNoise;

    /**
     * @brief Barometric altitude measurement noise standard deviation
     * 
     * @details Represents the expected 1-sigma accuracy of barometric altitude
     *          measurements. Affects altitude hold performance and vertical
     *          navigation precision.
     * 
     * @param _baroAltNoise  Barometric altitude noise in meters
     * 
     * @warning Lower values provide tighter altitude control but may cause
     *          sensitivity to weather pressure changes and vibration effects.
     * 
     * @note Typical values: 0.5-2.0m depending on barometer quality and vehicle vibration
     * @note Higher values for noisy environments or poor sensor mounting
     * @note Default: 1.0 m
     * @note Range: 0.1-10.0 m
     */
    AP_Float _baroAltNoise;

    /**
     * @brief Magnetometer measurement noise standard deviation
     * 
     * @details Represents the expected 1-sigma accuracy of magnetometer measurements.
     *          Affects compass heading accuracy and magnetic declination estimation.
     * 
     * @param _magNoise  Magnetometer noise in Gauss
     * 
     * @warning Too low values make the system sensitive to magnetic interference.
     *          Too high values reduce heading accuracy and increase drift.
     * 
     * @note Typical values: 0.02-0.05 Gauss for quality magnetometers
     * @note Higher values for magnetically noisy environments
     * @note Default: 0.03 Gauss
     * @note Range: 0.01-0.5 Gauss
     */
    AP_Float _magNoise;

    /**
     * @brief Equivalent airspeed measurement noise standard deviation
     * 
     * @details Represents the expected 1-sigma accuracy of airspeed sensor
     *          measurements. Only affects vehicles equipped with airspeed sensors.
     * 
     * @param _easNoise  Airspeed measurement noise in m/s
     * 
     * @warning Airspeed accuracy is critical for fixed-wing flight envelope
     *          protection. Conservative values recommended for safety.
     * 
     * @note Typical values: 0.5-2.0 m/s depending on sensor quality and installation
     * @note Higher values for poor sensor installations or extreme conditions
     * @note Default: 1.4 m/s
     * @note Range: 0.5-5.0 m/s
     */
    AP_Float _easNoise;

    /**
     * @brief Wind velocity state process noise
     * 
     * @details Controls the rate at which the EKF adapts wind velocity estimates
     *          to changing atmospheric conditions. Higher values allow faster
     *          adaptation but may introduce instability.
     * 
     * @param _windVelProcessNoise  Wind velocity process noise in m/s²
     * 
     * @warning Too high values can cause wind estimate oscillations affecting
     *          airspeed control. Too low values prevent adaptation to changing winds.
     * 
     * @note Typical values: 0.1-0.5 m/s² depending on expected wind variability
     * @note Higher values for gusty conditions, lower for steady winds
     * @note Default: 0.25 m/s²
     * @note Range: 0.01-1.0 m/s²
     */
    AP_Float _windVelProcessNoise;

    /**
     * @brief Wind process noise height rate scaling factor
     * 
     * @details Scale factor applied to wind process noise based on vehicle vertical
     *          velocity. Accounts for increased wind variability during climb/descent.
     * 
     * @param _wndVarHgtRateScale  Dimensionless scaling factor
     * 
     * @note Higher values increase wind adaptation during vertical maneuvers
     * @note Default: 0.5
     * @note Range: 0.0-2.0
     */
    AP_Float _wndVarHgtRateScale;

    /**
     * @brief Earth magnetic field process noise
     * 
     * @details Controls the rate at which the EKF adapts Earth magnetic field
     *          estimates to account for magnetic declination changes and
     *          local magnetic anomalies.
     * 
     * @param _magEarthProcessNoise  Earth magnetic field process noise in Gauss/sec
     * 
     * @warning Too high values can cause magnetic field estimate instability.
     *          Too low values prevent adaptation to magnetic environment changes.
     * 
     * @note Typical values: 0.0001-0.001 Gauss/sec for most environments
     * @note Higher values for areas with significant magnetic anomalies
     * @note Default: 0.0003 Gauss/sec
     * @note Range: 0.0001-0.01 Gauss/sec
     */
    AP_Float _magEarthProcessNoise;

    /**
     * @brief Body magnetic field process noise
     * 
     * @details Controls the rate at which the EKF adapts body-fixed magnetic field
     *          estimates to account for changes in vehicle magnetic signature.
     * 
     * @param _magBodyProcessNoise  Body magnetic field process noise in Gauss/sec
     * 
     * @note Body magnetic field represents vehicle-generated magnetic interference
     * @note Default: 0.0003 Gauss/sec
     * @note Range: 0.0001-0.01 Gauss/sec
     */
    AP_Float _magBodyProcessNoise;

    /**
     * @brief Gyroscope measurement process noise
     * 
     * @details Represents the expected random walk noise of gyroscope measurements.
     *          Affects attitude estimation accuracy and angular rate control performance.
     * 
     * @param _gyrNoise  Gyroscope process noise in rad/s
     * 
     * @warning Lower values provide better attitude control but may cause
     *          sensitivity to vibration. Higher values reduce precision.
     * 
     * @note Typical values: 0.01-0.05 rad/s depending on IMU quality and vibration
     * @note Default: 0.025 rad/s
     * @note Range: 0.001-0.5 rad/s
     */
    AP_Float _gyrNoise;

    /**
     * @brief Accelerometer measurement process noise
     * 
     * @details Represents the expected random walk noise of accelerometer measurements.
     *          Affects velocity and position estimation accuracy.
     * 
     * @param _accNoise  Accelerometer process noise in m/s²
     * 
     * @warning Accelerometer noise directly affects navigation accuracy.
     *          Balance between responsiveness and stability.
     * 
     * @note Typical values: 0.2-0.5 m/s² depending on IMU quality and vibration
     * @note Default: 0.35 m/s²
     * @note Range: 0.01-1.0 m/s²
     */
    AP_Float _accNoise;

    /**
     * @brief Gyroscope bias process noise
     * 
     * @details Controls the rate at which gyroscope bias estimates can change
     *          over time. Allows adaptation to temperature effects and aging.
     * 
     * @param _gyroBiasProcessNoise  Gyro bias process noise in rad/s per second
     * 
     * @warning Too high values can cause bias estimate instability.
     *          Too low values prevent adaptation to bias changes.
     * 
     * @note Typical values: 1e-6 to 1e-5 rad/s/s for temperature-stable IMUs
     * @note Default: 1e-6 rad/s/s
     * @note Range: 1e-7 to 1e-4 rad/s/s
     */
    AP_Float _gyroBiasProcessNoise;

    /**
     * @brief Accelerometer bias process noise
     * 
     * @details Controls the rate at which accelerometer bias estimates can change
     *          over time. Allows adaptation to temperature effects and aging.
     * 
     * @param _accelBiasProcessNoise  Accelerometer bias process noise in m/s² per second
     * 
     * @note Accelerometer bias affects long-term velocity and position accuracy
     * @note Default: 1e-4 m/s²/s
     * @note Range: 1e-5 to 1e-3 m/s²/s
     */
    AP_Float _accelBiasProcessNoise;

    /** @} */ // End of EKF2 Configurable Parameters group
    /**
     * @name Sensor Timing and Fusion Parameters
     * @brief Parameters controlling sensor timing delays and fusion gate thresholds
     * 
     * @details These parameters manage sensor measurement delays and innovation
     *          consistency checks. Proper configuration ensures optimal sensor
     *          fusion timing and robust fault detection.
     * @{
     */

    /**
     * @brief Height measurement delay compensation
     * 
     * @details Effective average delay of barometric height measurements relative
     *          to IMU measurements. Compensates for sensor processing delays and
     *          improves fusion timing accuracy.
     * 
     * @param _hgtDelay_ms  Height measurement delay in milliseconds
     * 
     * @note Typical values: 50-200ms depending on barometer type and filtering
     * @note Higher values for heavily filtered barometer outputs
     * @note Default: 60 ms
     * @note Range: 0-500 ms
     */
    AP_Int16 _hgtDelay_ms;

    /**
     * @brief GPS fusion mode selection
     * 
     * @details Controls which GPS measurements are used for EKF fusion:
     *          - 0: Use 3D velocity (default, best performance)
     *          - 1: Use 2D velocity only (ignore vertical GPS velocity)
     *          - 2: Use position only (no GPS velocity fusion)
     *          - 3: Do not use GPS (GPS-denied operation)
     * 
     * @param _fusionModeGPS  GPS fusion mode (0-3)
     * 
     * @warning Mode 3 disables GPS entirely - ensure alternative navigation
     *          sensors are available and validated before use.
     * 
     * @note Mode 1 useful when GPS vertical velocity is unreliable
     * @note Mode 2 for situations with poor GPS velocity but good position
     * @note Default: 0 (3D velocity)
     * @note Range: 0-3
     */
    AP_Int8  _fusionModeGPS;

    /**
     * @brief GPS velocity innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to GPS
     *          velocity innovation consistency checks. Higher values are more
     *          tolerant of GPS velocity errors but may allow bad data through.
     * 
     * @param _gpsVelInnovGate  GPS velocity gate threshold as percentage
     * 
     * @warning Too low values cause frequent GPS velocity rejection.
     *          Too high values allow bad GPS data to corrupt navigation.
     * 
     * @note Typical values: 300-500% for most GPS receivers
     * @note Higher values for poor GPS installations or challenging environments
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16  _gpsVelInnovGate;

    /**
     * @brief GPS position innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to GPS
     *          position innovation consistency checks. Controls GPS position
     *          data acceptance and rejection.
     * 
     * @param _gpsPosInnovGate  GPS position gate threshold as percentage
     * 
     * @warning Conservative values recommended for safety-critical operations.
     *          Poor GPS can cause dangerous navigation errors if gates too high.
     * 
     * @note Typical values: 300-500% for most GPS receivers
     * @note Higher values for environments with GPS multipath or interference
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16  _gpsPosInnovGate;

    /**
     * @brief Height innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          barometric height innovation consistency checks. Affects
     *          altitude hold stability and barometer fault detection.
     * 
     * @param _hgtInnovGate  Height gate threshold as percentage
     * 
     * @warning Height control is critical for safety. Conservative values
     *          recommended to prevent altitude excursions from bad barometer data.
     * 
     * @note Typical values: 400-600% to account for weather pressure changes
     * @note Default: 400%
     * @note Range: 100-1000%
     */
    AP_Int16  _hgtInnovGate;

    /**
     * @brief Magnetometer innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          magnetometer innovation consistency checks. Controls compass
     *          data acceptance and heading accuracy.
     * 
     * @param _magInnovGate  Magnetometer gate threshold as percentage
     * 
     * @note Magnetometer gates need to be tolerant of magnetic interference
     * @note Typical values: 300-500% for most environments
     * @note Higher values for magnetically noisy environments
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16  _magInnovGate;

    /**
     * @brief True airspeed innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          airspeed innovation consistency checks. Only affects vehicles
     *          with airspeed sensors.
     * 
     * @param _tasInnovGate  Airspeed gate threshold as percentage
     * 
     * @warning Airspeed accuracy is critical for fixed-wing flight safety.
     *          Conservative gates recommended to prevent dangerous airspeed errors.
     * 
     * @note Typical values: 400-600% to account for airspeed sensor limitations
     * @note Default: 400%
     * @note Range: 100-1000%
     */
    AP_Int16  _tasInnovGate;

    /** @} */ // End of Sensor Timing and Fusion Parameters group
    /**
     * @name Calibration and Advanced Configuration Parameters
     * @brief Parameters for system calibration, optical flow, and advanced features
     * 
     * @details These parameters control advanced EKF2 features including in-flight
     *          calibration, optical flow navigation, range finder integration,
     *          and GPS validation settings.
     * @{
     */

    /**
     * @brief In-flight magnetometer calibration activation condition
     * 
     * @details Controls when in-flight magnetometer calibration is allowed:
     *          - 0: Disabled (no in-flight calibration)
     *          - 1: Enable when initial calibration is poor
     *          - 2: Enable when initial calibration is average
     *          - 3: Enable when initial calibration is good (not recommended)
     * 
     * @param _magCal  Calibration activation level (0-3)
     * 
     * @warning In-flight calibration can cause heading errors if interrupted.
     *          Only enable when necessary and ensure adequate flight time.
     * 
     * @note Requires minimum flight time and maneuver diversity for accuracy
     * @note Default: 1 (poor initial calibration only)
     * @note Range: 0-3
     */
    AP_Int8  _magCal;

    /**
     * @brief GPS glitch detection threshold
     * 
     * @details Maximum allowed horizontal discrepancy between inertial navigation
     *          and GPS position before a GPS glitch is declared and GPS data
     *          is temporarily rejected.
     * 
     * @param _gpsGlitchRadiusMax  GPS glitch threshold in meters
     * 
     * @warning Too low values cause false GPS glitch detection during high
     *          acceleration maneuvers. Too high values allow corrupted GPS
     *          through the filter.
     * 
     * @note Typical values: 10-25m depending on expected GPS accuracy
     * @note Higher values for challenging GPS environments
     * @note Default: 15 m
     * @note Range: 5-100 m
     */
    AP_Int8 _gpsGlitchRadiusMax;

    /**
     * @brief Optical flow rate measurement noise
     * 
     * @details Standard deviation of optical flow rate measurements in rad/s.
     *          Controls trust level for optical flow navigation and terrain
     *          following applications.
     * 
     * @param _flowNoise  Optical flow noise in rad/s
     * 
     * @note Only affects vehicles equipped with optical flow sensors
     * @note Typical values: 0.1-0.5 rad/s depending on sensor quality
     * @note Higher values for poor lighting or high altitude operation
     * @note Default: 0.25 rad/s
     * @note Range: 0.05-2.0 rad/s
     */
    AP_Float _flowNoise;

    /**
     * @brief Optical flow innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          optical flow innovation consistency checks. Controls flow
     *          data acceptance for navigation.
     * 
     * @param _flowInnovGate  Flow gate threshold as percentage
     * 
     * @note Optical flow is sensitive to lighting and surface texture
     * @note Typical values: 300-500% for most environments
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16  _flowInnovGate;

    /**
     * @brief Optical flow measurement delay compensation
     * 
     * @details Effective average delay of optical flow measurements relative
     *          to IMU measurements. Compensates for sensor processing delays.
     * 
     * @param _flowDelay_ms  Flow measurement delay in milliseconds
     * 
     * @note Typical values: 5-50ms depending on flow sensor processing
     * @note Default: 10 ms
     * @note Range: 0-250 ms
     */
    AP_Int8  _flowDelay_ms;

    /**
     * @brief Range finder innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          range finder innovation consistency checks. Controls range
     *          data acceptance for terrain following.
     * 
     * @param _rngInnovGate  Range finder gate threshold as percentage
     * 
     * @note Range finders can have varying accuracy over different surfaces
     * @note Typical values: 300-500% for most sensors
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16  _rngInnovGate;

    /**
     * @brief Maximum acceptable optical flow rate
     * 
     * @details Maximum flow rate magnitude that will be accepted by the filter.
     *          Higher rates are rejected as potentially invalid. Prevents
     *          corruption from excessive angular rates or sensor errors.
     * 
     * @param _maxFlowRate  Maximum flow rate in rad/s
     * 
     * @note Depends on vehicle flight envelope and sensor capabilities
     * @note Typical values: 2.0-10.0 rad/s for multirotor vehicles
     * @note Default: 2.5 rad/s
     * @note Range: 1.0-10.0 rad/s
     */
    AP_Float _maxFlowRate;

    /**
     * @brief Primary altitude source during optical flow navigation
     * 
     * @details Selects the primary altitude reference when optical flow
     *          navigation is active:
     *          - 0: Use barometer (default)
     *          - 1: Use range finder
     *          - 2: Use GPS altitude
     *          - 3: Use range beacon
     * 
     * @param _altSource  Altitude source selection (0-3)
     * 
     * @warning Range finder altitude source requires adequate sensor range
     *          and reliable terrain following conditions.
     * 
     * @note Choice depends on environment and available sensors
     * @note Default: 0 (barometer)
     * @note Range: 0-3
     */
    AP_Int8 _altSource;

    /**
     * @brief Gyroscope scale factor process noise
     * 
     * @details Process noise for gyroscope scale factor states, allowing
     *          adaptation to gyro scaling errors over time.
     * 
     * @param _gyroScaleProcessNoise  Gyro scale factor noise in 1/s
     * 
     * @note Scale factor errors affect attitude accuracy and control
     * @note Default: 1e-4 1/s
     * @note Range: 1e-6 to 1e-3 1/s
     */
    AP_Float _gyroScaleProcessNoise;

    /**
     * @brief Range finder measurement noise
     * 
     * @details Standard deviation of range finder measurements. Affects
     *          terrain following accuracy and altitude control when using
     *          range finder as primary altitude source.
     * 
     * @param _rngNoise  Range finder noise in meters
     * 
     * @note Depends on range finder technology and surface characteristics
     * @note Typical values: 0.1-1.0m for most sensors
     * @note Default: 0.5 m
     * @note Range: 0.1-5.0 m
     */
    AP_Float _rngNoise;

    /**
     * @brief GPS pre-flight check bypass control
     * 
     * @details Bitmask controlling which GPS pre-flight checks are bypassed:
     *          - Bit 0: Bypass GPS accuracy check
     *          - Bit 1: Bypass GPS position drift check
     *          - Bit 2: Bypass GPS velocity consistency check
     *          - Bit 3: Bypass GPS satellite count check
     * 
     * @param _gpsCheck  GPS check bypass bitmask
     * 
     * @warning Bypassing GPS checks can allow arming with poor GPS quality,
     *          potentially causing navigation failures. Use only when necessary
     *          and with extreme caution.
     * 
     * @note Default: 0 (no bypasses)
     * @note Range: 0-15
     */
    AP_Int8 _gpsCheck;

    /**
     * @brief IMU instance selection mask
     * 
     * @details Bitmask specifying which IMU instances to use for EKF2 cores:
     *          - Bit 0: Use IMU 0
     *          - Bit 1: Use IMU 1  
     *          - Bit 2: Use IMU 2
     *          Each set bit creates an independent EKF2 core for that IMU.
     * 
     * @param _imuMask  IMU selection bitmask
     * 
     * @warning Each active core consumes significant CPU and memory resources.
     *          Ensure adequate system performance before enabling multiple cores.
     * 
     * @note Multiple cores provide redundancy and improve reliability
     * @note Default: 3 (use IMU 0 and IMU 1)
     * @note Range: 1-7
     */
    AP_Int8 _imuMask;

    /**
     * @brief GPS pre-flight check threshold scaler
     * 
     * @details Percentage increase applied to GPS pre-flight accuracy and
     *          drift thresholds. Higher values make GPS checks more tolerant
     *          of GPS errors.
     * 
     * @param _gpsCheckScaler  GPS check threshold scaler as percentage
     * 
     * @warning Relaxed GPS checks can allow arming with marginal GPS quality.
     *          Ensure adequate GPS performance monitoring during flight.
     * 
     * @note Useful for challenging GPS environments or when flying in areas
     *       with expected GPS degradation
     * @note Default: 100% (no scaling)
     * @note Range: 50-200%
     */
    AP_Int16 _gpsCheckScaler;

    /** @} */ // End of Calibration and Advanced Configuration Parameters group
    /**
     * @name Advanced Navigation and Output Parameters
     * @brief Parameters for advanced navigation modes and output filtering
     * 
     * @details These parameters control specialized navigation features including
     *          GPS-denied operation, terrain following, range beacon navigation,
     *          and output filtering characteristics.
     * @{
     */

    /**
     * @brief GPS-denied horizontal position noise assumption
     * 
     * @details Horizontal position measurement noise assumed when synthesized
     *          zero position measurements are used to constrain attitude drift
     *          during GPS-denied operation.
     * 
     * @param _noaidHorizNoise  No-aid horizontal noise in meters
     * 
     * @warning GPS-denied operation has limited accuracy and should only be
     *          used for short durations with appropriate flight restrictions.
     * 
     * @note Higher values allow more attitude drift but reduce position constraint
     * @note Default: 10.0 m
     * @note Range: 1.0-50.0 m
     */
    AP_Float _noaidHorizNoise;

    /**
     * @brief Magnetic yaw measurement noise
     * 
     * @details Standard deviation of magnetic yaw measurements used for
     *          compass-based heading estimation and yaw angle corrections.
     * 
     * @param _yawNoise  Magnetic yaw noise in radians
     * 
     * @note Affects heading accuracy and yaw drift characteristics
     * @note Typical values: 0.05-0.2 rad depending on magnetic environment
     * @note Default: 0.1 rad
     * @note Range: 0.01-1.0 rad
     */
    AP_Float _yawNoise;

    /**
     * @brief Magnetic yaw innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          magnetic yaw innovation consistency checks. Controls compass
     *          heading data acceptance.
     * 
     * @param _yawInnovGate  Yaw gate threshold as percentage
     * 
     * @note Yaw measurements can be affected by magnetic interference
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16 _yawInnovGate;

    /**
     * @brief Output complementary filter time constant
     * 
     * @details Time constant of the output complementary filter that blends
     *          EKF state estimates with direct sensor measurements for
     *          improved output characteristics.
     * 
     * @param _tauVelPosOutput  Filter time constant in centiseconds (1/100 s)
     * 
     * @note Lower values provide faster response but may introduce noise
     * @note Higher values provide smoother output but slower response
     * @note Default: 25 centiseconds (0.25 seconds)
     * @note Range: 10-50 centiseconds
     */
    AP_Int8 _tauVelPosOutput;

    /**
     * @brief Range finder maximum valid range percentage
     * 
     * @details Maximum valid range of the range finder expressed as a
     *          percentage of the maximum range specified by the sensor driver.
     *          Ranges beyond this threshold are rejected.
     * 
     * @param _useRngSwHgt  Maximum valid range as percentage
     * 
     * @note Prevents use of inaccurate long-range measurements
     * @note Default: 70%
     * @note Range: 50-100%
     */
    AP_Int8 _useRngSwHgt;

    /**
     * @brief Maximum acceptable terrain gradient
     * 
     * @details Maximum terrain gradient (slope) below the vehicle that is
     *          considered acceptable for terrain following operations.
     *          Steeper terrain may cause range finder navigation issues.
     * 
     * @param _terrGradMax  Maximum terrain gradient as ratio (rise/run)
     * 
     * @warning Steep terrain can cause range finder beam scattering and
     *          inaccurate distance measurements, affecting altitude control.
     * 
     * @note Typical values: 0.1-0.5 for most terrain following applications
     * @note Default: 0.1 (10% grade)
     * @note Range: 0.0-1.0
     */
    AP_Float _terrGradMax;

    /**
     * @brief Range beacon measurement noise
     * 
     * @details Standard deviation of range beacon distance measurements.
     *          Affects positioning accuracy when using range beacon
     *          navigation systems.
     * 
     * @param _rngBcnNoise  Range beacon noise in meters
     * 
     * @note Range beacon systems provide GPS-independent positioning
     * @note Typical values: 0.1-2.0m depending on beacon technology
     * @note Default: 1.0 m
     * @note Range: 0.1-10.0 m
     */
    AP_Float _rngBcnNoise;

    /**
     * @brief Range beacon innovation consistency gate threshold
     * 
     * @details Percentage multiplier for standard deviations applied to
     *          range beacon innovation consistency checks.
     * 
     * @param _rngBcnInnovGate  Range beacon gate threshold as percentage
     * 
     * @note Default: 300%
     * @note Range: 100-1000%
     */
    AP_Int16 _rngBcnInnovGate;

    /**
     * @brief Range beacon measurement delay compensation
     * 
     * @details Effective average delay of range beacon measurements
     *          relative to IMU measurements.
     * 
     * @param _rngBcnDelay_ms  Range beacon delay in milliseconds
     * 
     * @note Default: 50 ms
     * @note Range: 0-250 ms
     */
    AP_Int8  _rngBcnDelay_ms;

    /**
     * @brief Maximum ground speed for range finder height source
     * 
     * @details Maximum horizontal ground speed at which the range finder
     *          can be used as the primary height source. Higher speeds
     *          may cause range finder accuracy issues.
     * 
     * @param _useRngSwSpd  Maximum ground speed in m/s
     * 
     * @warning High-speed flight can cause range finder beam angle effects
     *          and reduced accuracy, potentially affecting altitude control.
     * 
     * @note Typical values: 5-15 m/s depending on range finder characteristics
     * @note Default: 8.0 m/s
     * @note Range: 2.0-25.0 m/s
     */
    AP_Float _useRngSwSpd;

    /**
     * @brief Magnetometer fusion mode selection mask
     * 
     * @details Bitmask forcing specific EKF core instances to use simple
     *          heading magnetometer fusion instead of full 3D magnetic
     *          field fusion.
     * 
     * @param _magMask  Magnetometer mode bitmask
     * 
     * @note Simple fusion mode is more robust in magnetically noisy environments
     * @note Default: 0 (use full 3D fusion)
     * @note Range: 0-7
     */
    AP_Int8 _magMask;

    /**
     * @brief EKF origin height mode control
     * 
     * @details Bitmask controlling post-alignment correction and reporting
     *          of the EKF origin height:
     *          - Bit 0: Correct origin height after alignment
     *          - Bit 1: Report corrected origin height
     * 
     * @param _originHgtMode  Origin height mode bitmask
     * 
     * @note Affects how the EKF origin height is established and reported
     * @note Default: 0
     * @note Range: 0-3
     */
    AP_Int8 _originHgtMode;

    /**
     * @brief Optical flow data usage control
     * 
     * @details Controls how optical flow data is used:
     *          - 0: No optical flow
     *          - 1: Use for navigation only
     *          - 2: Use for terrain estimation only
     *          - 3: Use for both navigation and terrain
     * 
     * @param _flowUse  Flow usage mode
     * 
     * @note Navigation use requires adequate optical flow sensor performance
     * @note Default: 1 (navigation only)
     * @note Range: 0-3
     */
    AP_Int8 _flowUse;

    /**
     * @brief Earth magnetic field learning limit
     * 
     * @details Limit on the difference between World Magnetic Model (WMM)
     *          tables and learned earth field values. Prevents excessive
     *          deviation from expected magnetic field values.
     * 
     * @param _mag_ef_limit  Earth field limit in milliGauss
     * 
     * @note Protects against magnetic anomalies corrupting navigation
     * @note Default: 50 milliGauss
     * @note Range: 20-500 milliGauss
     */
    AP_Int16 _mag_ef_limit;

    /**
     * @brief Height rate output filter frequency
     * 
     * @details Frequency of the output observer height rate complementary
     *          filter. Controls the bandwidth of vertical velocity output
     *          smoothing.
     * 
     * @param _hrt_filt_freq  Filter frequency in Hz
     * 
     * @note Higher frequencies preserve more dynamic response
     * @note Lower frequencies provide smoother output
     * @note Default: 2.0 Hz
     * @note Range: 0.1-10.0 Hz
     */
    AP_Float _hrt_filt_freq;

    /**
     * @brief EKF-GSF yaw estimator run mask
     * 
     * @details Mask controlling which EKF2 instances run a separate
     *          EKF-GSF (Gaussian Sum Filter) yaw estimator for improved
     *          yaw angle estimation.
     * 
     * @param _gsfRunMask  GSF run control bitmask
     * 
     * @note GSF provides backup yaw estimation for challenging conditions
     * @note Default: 1 (run on primary core)
     * @note Range: 0-7
     */
    AP_Int8 _gsfRunMask;

    /**
     * @brief EKF-GSF yaw estimator use mask
     * 
     * @details Mask controlling which EKF2 instances will use EKF-GSF
     *          yaw estimator data to assist with yaw resets and corrections.
     * 
     * @param _gsfUseMask  GSF use control bitmask
     * 
     * @note Enables GSF-assisted yaw recovery from magnetic interference
     * @note Default: 1 (use on primary core)
     * @note Range: 0-7
     */
    AP_Int8 _gsfUseMask;

    /**
     * @brief Maximum EKF-GSF yaw reset count
     * 
     * @details Maximum number of times the EKF2 is allowed to reset its
     *          yaw angle to the EKF-GSF estimate during a single flight.
     * 
     * @param _gsfResetMaxCount  Maximum reset count
     * 
     * @warning Excessive yaw resets may indicate fundamental navigation
     *          problems requiring investigation and resolution.
     * 
     * @note Default: 2
     * @note Range: 1-10
     */
    AP_Int8 _gsfResetMaxCount;

    /**
     * @brief Optional behavior control bitmask
     * 
     * @details Bitmask controlling optional EKF2 behaviors and features:
     *          - Bit 0: Disable external navigation sensor fusion
     * 
     * @param _options  Optional behavior bitmask
     * 
     * @note Used to enable/disable experimental or specialized features
     * @note Default: 0 (all options disabled)
     * @note Range: 0-2^32-1
     */
    AP_Int32 _options;

    /** @} */ // End of Advanced Navigation and Output Parameters group

    // enum for processing options
    enum class Option {
        DisableExternalNav     = (1U<<0),
    };

    // return true if an option is set
    bool option_is_set(Option option) const {
        return (uint32_t(option) & uint32_t(_options)) != 0;
    }
    
// Possible values for _flowUse
#define FLOW_USE_NONE    0
#define FLOW_USE_NAV     1
#define FLOW_USE_TERRAIN 2

    // Tuning parameters
    const float gpsNEVelVarAccScale = 0.05f;       // Scale factor applied to NE velocity measurement variance due to manoeuvre acceleration
    const float gpsDVelVarAccScale = 0.07f;        // Scale factor applied to vertical velocity measurement variance due to manoeuvre acceleration
    const float extNavVelVarAccScale = 0.05f;      // Scale factor applied to ext nav velocity measurement variance due to manoeuvre acceleration
    const float gpsPosVarAccScale = 0.05f;         // Scale factor applied to horizontal position measurement variance due to manoeuvre acceleration
    const uint8_t magDelay_ms = 60;               // Magnetometer measurement delay (msec)
    const uint8_t tasDelay_ms = 240;              // Airspeed measurement delay (msec)
    const uint16_t tiltDriftTimeMax_ms = 15000;    // Maximum number of ms allowed without any form of tilt aiding (GPS, flow, TAS, etc)
    const uint16_t posRetryTimeUseVel_ms = 10000;  // Position aiding retry time with velocity measurements (msec)
    const uint16_t posRetryTimeNoVel_ms = 7000;    // Position aiding retry time without velocity measurements (msec)
    const uint16_t hgtRetryTimeMode0_ms = 10000;   // Height retry time with vertical velocity measurement (msec)
    const uint16_t hgtRetryTimeMode12_ms = 5000;   // Height retry time without vertical velocity measurement (msec)
    const uint16_t tasRetryTime_ms = 5000;         // True airspeed timeout and retry interval (msec)
    const uint16_t magFailTimeLimit_ms = 10000;    // number of msec before a magnetometer failing innovation consistency checks is declared failed (msec)
    const float magVarRateScale = 0.005f;          // scale factor applied to magnetometer variance due to angular rate
    const float gyroBiasNoiseScaler = 2.0f;        // scale factor applied to gyro bias state process noise when on ground
    const uint8_t hgtAvg_ms = 100;                // average number of msec between height measurements
    const uint8_t betaAvg_ms = 100;               // average number of msec between synthetic sideslip measurements
    const float covTimeStepMax = 0.1f;             // maximum time (sec) between covariance prediction updates
    const float covDelAngMax = 0.05f;              // maximum delta angle between covariance prediction updates
    const float DCM33FlowMin = 0.71f;              // If Tbn(3,3) is less than this number, optical flow measurements will not be fused as tilt is too high.
    const float fScaleFactorPnoise = 1e-10f;       // Process noise added to focal length scale factor state variance at each time step
    const uint8_t flowTimeDeltaAvg_ms = 100;       // average interval between optical flow measurements (msec)
    const uint8_t flowIntervalMax_ms = 100;       // maximum allowable time between flow fusion events
    const float gndEffectBaroScaler = 4.0f;        // scaler applied to the barometer observation variance when ground effect mode is active
    const uint8_t fusionTimeStep_ms = 10;          // The minimum time interval between covariance predictions and measurement fusions in msec
    const float maxYawEstVelInnov = 2.0f;          // Maximum acceptable length of the velocity innovation returned by the EKF-GSF yaw estimator (m/s)

    /**
     * @name EKF Origin and Timing Management
     * @brief Variables for coordinate system origin and timing synchronization
     * @{
     */

    /**
     * @brief Common EKF coordinate system origin
     * 
     * @details Geographic location (latitude, longitude, altitude) used as the
     *          origin for the North-East-Down (NED) coordinate system shared
     *          by all EKF cores. All position estimates are relative to this origin.
     * 
     * @note Once set, the origin should remain fixed for the duration of the flight
     * @note Origin is typically set from the first valid GPS position
     * @see getOriginLLH() and setOriginLLH() for public origin access
     */
    Location common_EKF_origin;

    /**
     * @brief EKF origin validity flag
     * 
     * @details Indicates whether the common EKF origin has been successfully
     *          established and is valid for use by navigation calculations.
     * 
     * @retval true  Origin is valid and can be used for navigation
     * @retval false Origin has not been set or is invalid
     * 
     * @warning Navigation estimates are invalid until a valid origin is established
     */
    bool common_origin_valid;

    /**
     * @brief Current IMU sample timestamp
     * 
     * @details Timestamp in microseconds of the current IMU sample being
     *          processed by the EKF update cycle. Used for timing calculations
     *          and sensor fusion synchronization.
     * 
     * @note Based on system microsecond counter for high-precision timing
     * @note Updated at the start of each UpdateFilter() call
     */
    uint64_t imuSampleTime_us;

    /**
     * @brief Last logging timestamp
     * 
     * @details Timestamp in microseconds of the last time EKF data was written
     *          to the onboard logging system. Used to control logging rate
     *          and prevent excessive log data generation.
     * 
     * @note Logging rate is typically much lower than EKF update rate
     * @see Log_Write() for logging implementation
     */
    uint64_t lastLogWrite_us;

    /** @} */ // End of EKF Origin and Timing Management group
    
    /**
     * @name Reset Data Tracking Structures
     * @brief Data structures for tracking and reporting navigation estimate resets
     * 
     * @details These structures maintain information about discontinuities in
     *          navigation estimates caused by core switches, sensor resets,
     *          or filter reinitialization. Essential for flight control systems
     *          to properly handle navigation estimate jumps.
     * @{
     */

    /**
     * @brief Yaw angle reset tracking data
     * 
     * @details Tracks yaw angle discontinuities caused by core switches or
     *          magnetometer resets, allowing flight control systems to
     *          compensate for heading estimate jumps.
     */
    struct {
        /**
         * @brief Timestamp of last getLastYawResetAngle() call
         * 
         * @details Used to determine if reset data has been consumed by
         *          the calling system, preventing duplicate reporting
         *          of the same reset event.
         */
        uint32_t last_function_call;

        /**
         * @brief Core change consumption flag
         * 
         * @details Set true when a core change occurs with yaw discontinuity.
         *          Reset to false when the reset data is consumed by a call
         *          to getLastYawResetAngle().
         */
        bool core_changed;

        /**
         * @brief Timestamp of last primary core change
         * 
         * @details System timestamp when the primary core was last changed,
         *          used to correlate reset events with core switching activity.
         */
        uint32_t last_primary_change;

        /**
         * @brief Yaw angle change magnitude
         * 
         * @details Amount of yaw angle change in radians that occurred during
         *          the last core switch or reset event. Positive values
         *          indicate clockwise rotation.
         */
        float core_delta;
    } yaw_reset_data;

    /**
     * @brief North-East position reset tracking data
     * 
     * @details Tracks horizontal position discontinuities caused by core
     *          switches, GPS resets, or coordinate system changes.
     */
    struct {
        /**
         * @brief Timestamp of last getLastPosNorthEastReset() call
         * 
         * @details Used to determine if reset data has been consumed by
         *          the calling system.
         */
        uint32_t last_function_call;

        /**
         * @brief Core change consumption flag
         * 
         * @details Set true when a core change occurs with position discontinuity.
         *          Reset to false when consumed.
         */
        bool core_changed;

        /**
         * @brief Timestamp of last primary core change
         * 
         * @details System timestamp when the primary core was last changed.
         */
        uint32_t last_primary_change;

        /**
         * @brief North-East position change vector
         * 
         * @details Vector representing the change in North-East position
         *          coordinates (in meters) that occurred during the last
         *          reset event. North is positive Y, East is positive X.
         */
        Vector2f core_delta;
    } pos_reset_data;

    /**
     * @brief Down position reset tracking data
     * 
     * @details Tracks vertical position discontinuities caused by core
     *          switches, barometer resets, or altitude reference changes.
     */
    struct {
        /**
         * @brief Timestamp of last getLastPosDownReset() call
         * 
         * @details Used to determine if reset data has been consumed by
         *          the calling system.
         */
        uint32_t last_function_call;

        /**
         * @brief Core change consumption flag
         * 
         * @details Set true when a core change occurs with altitude discontinuity.
         *          Reset to false when consumed.
         */
        bool core_changed;

        /**
         * @brief Timestamp of last primary core change
         * 
         * @details System timestamp when the primary core was last changed.
         */
        uint32_t last_primary_change;

        /**
         * @brief Down position change magnitude
         * 
         * @details Amount of Down position change in meters that occurred
         *          during the last reset event. Positive values indicate
         *          movement downward (away from Earth surface).
         */
        float core_delta;
    } pos_down_reset_data;

    /** @} */ // End of Reset Data Tracking Structures group

    /**
     * @name Core Selection and Initialization Management
     * @brief Variables for managing core selection logic and initialization status
     * @{
     */

    /**
     * @brief Core selection logic enable flag
     * 
     * @details Set to true when the primary core has stabilized sufficiently
     *          for the core selection logic to begin operation. Prevents
     *          premature core switching during initial filter convergence.
     * 
     * @note Core selection is delayed until primary core achieves basic stability
     * @note Helps prevent instability during filter initialization phase
     */
    bool runCoreSelection;

    /**
     * @brief Timestamp of last core switch event
     * 
     * @details System timestamp in milliseconds of the last time the primary
     *          core was switched to a different core instance. Used to
     *          implement minimum time delays between core switches.
     * 
     * @note Prevents rapid core switching that could cause navigation instability
     * @note Typical minimum switch interval is several seconds
     */
    uint32_t lastLaneSwitch_ms;

    /**
     * @brief EKF initialization failure enumeration
     * 
     * @details Categorizes different types of initialization failures that
     *          can prevent successful EKF2 startup, enabling specific error
     *          reporting and troubleshooting guidance.
     */
    enum class InitFailures {
        UNKNOWN,        ///< Unspecified initialization failure
        NO_ENABLE,      ///< EKF2 disabled via EK2_ENABLE parameter
        NO_IMUS,        ///< No IMU sensors available for EKF operation
        NO_MASK,        ///< EK2_IMU_MASK parameter excludes all available IMUs
        NO_MEM,         ///< Insufficient memory for core allocation
        NO_SETUP,       ///< Core setup and configuration failed
        NUM_INIT_FAILURES ///< Total number of failure types (sentinel value)
    };

    /**
     * @brief Current initialization failure status
     * 
     * @details Records the specific type of initialization failure encountered
     *          during the last InitialiseFilter() attempt. Used for error
     *          reporting and diagnostic information.
     * 
     * @note Set to UNKNOWN on successful initialization
     * @see InitialiseFilter() for initialization logic
     */
    InitFailures initFailure;

    /** @} */ // End of Core Selection and Initialization Management group

    /**
     * @name Private Helper Methods
     * @brief Internal utility methods for core management and reset data handling
     * @{
     */

    /**
     * @brief Update yaw reset data for core switching
     * 
     * @details Calculates and records the yaw angle discontinuity that occurs
     *          when switching between EKF cores. This information is essential
     *          for flight control systems to compensate for heading estimate jumps.
     * 
     * @param[in] new_primary  Index of the EKF core being switched to as primary
     * @param[in] old_primary  Index of the current primary EKF core
     * 
     * @note Called internally during core selection process
     * @note Results are made available through getLastYawResetAngle()
     * 
     * @pre Both core indices must be valid and within allocated core range
     * @post yaw_reset_data structure updated with discontinuity information
     * 
     * @see getLastYawResetAngle() for accessing reset data
     */
    void updateLaneSwitchYawResetData(uint8_t new_primary, uint8_t old_primary);

    /**
     * @brief Update North-East position reset data for core switching
     * 
     * @details Calculates and records the horizontal position discontinuity
     *          that occurs when switching between EKF cores. Essential for
     *          maintaining position control stability during core transitions.
     * 
     * @param[in] new_primary  Index of the EKF core being switched to as primary
     * @param[in] old_primary  Index of the current primary EKF core
     * 
     * @note Called internally during core selection process
     * @note Results are made available through getLastPosNorthEastReset()
     * 
     * @pre Both core indices must be valid and within allocated core range
     * @post pos_reset_data structure updated with discontinuity information
     * 
     * @see getLastPosNorthEastReset() for accessing reset data
     */
    void updateLaneSwitchPosResetData(uint8_t new_primary, uint8_t old_primary);

    /**
     * @brief Update Down position reset data for core switching
     * 
     * @details Calculates and records the vertical position discontinuity
     *          that occurs when switching between EKF cores. Critical for
     *          altitude control stability during core transitions.
     * 
     * @param[in] new_primary  Index of the EKF core being switched to as primary
     * @param[in] old_primary  Index of the current primary EKF core
     * 
     * @note Called internally during core selection process
     * @note Results are made available through getLastPosDownReset()
     * 
     * @pre Both core indices must be valid and within allocated core range
     * @post pos_down_reset_data structure updated with discontinuity information
     * 
     * @see getLastPosDownReset() for accessing reset data
     */
    void updateLaneSwitchPosDownResetData(uint8_t new_primary, uint8_t old_primary);

    /**
     * @brief Evaluate if a candidate core has better performance than current core
     * 
     * @details Compares the performance metrics of two EKF cores to determine
     *          if a core switch would improve navigation accuracy and reliability.
     *          Considers innovation consistency, alignment status, and overall
     *          filter health metrics.
     * 
     * @param[in] new_core      Index of candidate core being evaluated
     * @param[in] current_core  Index of current primary core for comparison
     * 
     * @return true if new_core has better performance metrics than current_core
     * 
     * @retval true  Candidate core shows better performance, switch recommended
     * @retval false Current core is equal or better, no switch recommended
     * 
     * @note Used internally by core selection logic to determine optimal primary core
     * @note Includes alignment checks to prevent switching to poorly initialized cores
     * 
     * @pre Both core indices must be valid and allocated
     * @pre Cores must be running and producing valid estimates
     * 
     * Performance evaluation criteria:
     * - Innovation test ratios (lower is better)
     * - Filter initialization and alignment status
     * - Sensor health and availability
     * - Historical performance metrics
     * - State estimate consistency and stability
     * 
     * @warning Core switching can cause navigation discontinuities. The scoring
     *          algorithm includes hysteresis to prevent excessive switching.
     * 
     * @see updateLaneSwitchYawResetData() for reset data management
     * @see updateLaneSwitchPosResetData() for position reset handling
     */
    bool coreBetterScore(uint8_t new_core, uint8_t current_core) const;

    /** @} */ // End of Private Helper Methods group
};
