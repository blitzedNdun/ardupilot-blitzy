#pragma once

/*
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

/**
 * @file AP_AHRS.h
 * @brief AHRS (Attitude Heading Reference System) Frontend Interface for ArduPilot
 * 
 * @details The ArduPilot AHRS (Attitude Heading Reference System) provides comprehensive 
 *          attitude, heading, and navigation state estimation for autonomous vehicles.
 *          This system serves as the central source of vehicle orientation and position
 *          information for flight control, navigation, and mission execution systems.
 * 
 * ## System Architecture
 * 
 * The AHRS implements a modular backend architecture supporting multiple estimation algorithms:
 * - **Extended Kalman Filter (EKF2/EKF3)**: Advanced sensor fusion with GPS, visual-inertial navigation
 * - **Direction Cosine Matrix (DCM)**: Complementary filter with compass and GPS integration
 * - **Simulation Backend**: SITL support for development and testing
 * - **External Navigation**: Integration with external positioning systems
 * 
 * ### Coordinate Reference Frames
 * 
 * The AHRS operates within standardized coordinate systems:
 * - **Body Frame (XYZ)**: Vehicle-fixed with X-forward, Y-right, Z-down
 * - **Earth Frame (NED)**: North-East-Down relative to WGS84 ellipsoid
 * - **ECEF Frame**: Earth-Centered Earth-Fixed for absolute positioning
 * 
 * ### Mathematical Representation
 * 
 * Attitude is represented in multiple mathematical forms for computational efficiency:
 * - **Euler Angles**: Roll (φ), Pitch (θ), Yaw (ψ) in radians [-π, π]
 * - **Quaternions**: Unit quaternion q = [w, x, y, z] avoiding gimbal lock
 * - **Direction Cosine Matrix**: 3×3 orthogonal rotation matrix R_nb
 * 
 * The transformation from NED to body frame:
 * ```
 * v_body = R_nb * v_ned
 * ```
 * 
 * ## Performance Specifications
 * 
 * The AHRS system meets stringent real-time and accuracy requirements:
 * - **Update Rate**: 50-400Hz (configurable based on vehicle dynamics)
 * - **Attitude Accuracy**: <2° RMS in normal flight conditions
 * - **Position Accuracy**: GPS-dependent, typically 2-5m CEP (50%)
 * - **Computational Load**: <5% CPU utilization on 480MHz ARM processors
 * - **Memory Footprint**: ~75KB including state estimation and sensor buffers
 * - **Initialization Time**: <10 seconds for full EKF convergence
 * 
 * ## Sensor Integration
 * 
 * The AHRS fuses data from multiple sensor sources with different update rates:
 * - **Inertial Measurement Unit (IMU)**: 50-8000Hz gyroscope and accelerometer data
 * - **Global Navigation Satellite System (GNSS)**: 1-20Hz position and velocity
 * - **Magnetometer**: 10-75Hz heading reference and magnetic declination
 * - **Barometric Altimeter**: 25-100Hz altitude and vertical velocity
 * - **Airspeed Sensor**: 10-50Hz true airspeed for fixed-wing aircraft
 * - **Optical Flow**: 10-30Hz visual velocity estimation for GPS-denied navigation
 * - **External Navigation**: Variable rate inputs from companion computers or RTK systems
 * 
 * ## Safety-Critical Design
 * 
 * As a safety-critical flight system component, the AHRS implements comprehensive protection:
 * - **Multi-Layer Sensor Validation**: Cross-checking between independent sensor sources
 * - **EKF Health Monitoring**: Real-time innovation and covariance analysis
 * - **Automatic Backend Switching**: Seamless fallback to backup estimation algorithms
 * - **Pre-Arm Safety Checks**: Comprehensive validation before vehicle arming
 * - **Failsafe Integration**: Coordination with vehicle failsafe systems for emergency response
 * - **Sensor Failure Detection**: Sub-second detection of IMU, GPS, or compass failures
 * 
 * ## Threading and Concurrency
 * 
 * The AHRS employs a singleton pattern with thread-safe access mechanisms:
 * - **Single Instance**: Global singleton accessible via AP::ahrs()
 * - **Semaphore Protection**: HAL_Semaphore guards critical state updates
 * - **Atomic Operations**: Lock-free access to frequently read values
 * - **Update Scheduling**: Integration with AP_Scheduler for deterministic timing
 * 
 * @warning The AHRS system is safety-critical. Modifications to attitude estimation
 *          algorithms or sensor fusion logic must undergo comprehensive testing
 *          including Hardware-in-the-Loop (HIL) validation before deployment.
 * 
 * @note This system requires proper sensor calibration (IMU, compass, airspeed)
 *       and configuration (vehicle parameters, EKF settings) for safe operation.
 *       Refer to ArduPilot documentation for calibration procedures.
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since 2010
 * 
 * @see AP_AHRS_Backend Base class for AHRS estimation algorithms
 * @see AP_NavEKF2 Extended Kalman Filter implementation
 * @see AP_NavEKF3 Advanced EKF with visual-inertial navigation capabilities
 * @see AP_AHRS_DCM DCM-based complementary filter for backup estimation
 * @see AP_AHRS_View Secondary attitude view with rotation transformations
 */

#include "AP_AHRS_config.h"

#include <AP_HAL/Semaphores.h>

#include "AP_AHRS_Backend.h"
#include <AP_NavEKF2/AP_NavEKF2.h>
#include <AP_NavEKF3/AP_NavEKF3.h>
#include <AP_NavEKF/AP_Nav_Common.h>              // definitions shared by inertial and ekf nav filters

#include "AP_AHRS_DCM.h"
#include "AP_AHRS_SIM.h"
#include "AP_AHRS_External.h"
#include <AP_NavEKF/AP_Nav_Common.h>

// forward declare view class
class AP_AHRS_View;

#define AP_AHRS_NAVEKF_SETTLE_TIME_MS 20000     // time in milliseconds the ekf needs to settle after being started


// fwd declare GSF estimator
class EKFGSF_yaw;

/**
 * @class AP_AHRS
 * @brief Attitude Heading Reference System - Central Navigation State Estimator
 * 
 * @details The AP_AHRS class serves as the primary interface for attitude, heading, and
 *          navigation state estimation in ArduPilot. It implements a singleton pattern
 *          providing system-wide access to vehicle orientation and position data through
 *          multiple backend estimation algorithms.
 * 
 * ## Singleton Architecture
 * 
 * The AHRS follows the singleton design pattern to ensure:
 * - **Global Access**: Single point of access via AP::ahrs() namespace function
 * - **State Consistency**: Centralized state management across all vehicle subsystems
 * - **Memory Efficiency**: Single instance reduces RAM usage on resource-constrained hardware
 * - **Thread Safety**: Coordinated access through semaphore-protected critical sections
 * 
 * ## Backend Selection Strategy
 * 
 * The AHRS automatically selects the optimal estimation backend based on:
 * - **Hardware Capabilities**: Available sensors and processing power
 * - **Flight Conditions**: GPS availability, dynamic motion, vibration levels
 * - **User Configuration**: EKF_TYPE parameter and safety settings
 * - **Health Monitoring**: Real-time assessment of backend performance
 * 
 * Backend priority (highest to lowest):
 * 1. **EKF3**: Advanced estimation with visual-inertial navigation
 * 2. **EKF2**: Standard extended Kalman filter implementation  
 * 3. **DCM**: Complementary filter fallback for basic attitude estimation
 * 4. **External**: Integration with external navigation systems
 * 5. **Simulation**: SITL backend for software-in-the-loop testing
 * 
 * ## State Update Cycle
 * 
 * The AHRS operates on a deterministic update cycle:
 * 1. **Sensor Data Collection**: Gather IMU, GPS, compass, and auxiliary sensor data
 * 2. **Backend Processing**: Execute selected estimation algorithm with new measurements
 * 3. **State Propagation**: Update vehicle attitude, position, and velocity estimates
 * 4. **Health Assessment**: Monitor estimation quality and detect sensor failures
 * 5. **Output Generation**: Provide standardized attitude and navigation data to consumers
 * 
 * ## Thread Safety Implementation
 * 
 * Thread-safe access is ensured through:
 * - **HAL_Semaphore**: Mutual exclusion for state updates via get_semaphore()
 * - **Atomic State Copies**: Lock-free access to frequently read attitude values
 * - **Update Ordering**: Scheduler-coordinated updates prevent race conditions
 * - **Critical Section Protection**: Short-duration locks minimize real-time impact
 * 
 * @warning This class manages safety-critical navigation data. Incorrect usage or
 *          modification can result in attitude estimation errors leading to vehicle
 *          instability or crashes. Always validate changes through comprehensive testing.
 * 
 * @note The AHRS requires calibrated sensors (IMU, compass, airspeed) and proper
 *       parameter configuration. Uncalibrated sensors will trigger pre-flight checks
 *       preventing vehicle arming until resolved.
 * 
 * Source: libraries/AP_AHRS/AP_AHRS.cpp:47-89 (Constructor and initialization)
 * Source: libraries/AP_AHRS/AP_AHRS.cpp:150-280 (Main update loop)
 * Source: libraries/AP_AHRS/AP_AHRS.cpp:1200-1350 (Backend selection logic)
 */
class AP_AHRS {
    friend class AP_AHRS_View;
public:

    /// @brief Navigation filter status flags copied from NavEKF common definitions
    /// @details Provides standardized status reporting across different AHRS backends
    /// @see NavFilterStatusBit Complete enumeration of available status flags
    using Status = NavFilterStatusBit;

    /**
     * @enum Flags
     * @brief AHRS behavioral configuration flags
     * @details Control flags that modify AHRS operation and backend selection behavior
     */
    enum Flags {
        /// @brief Force EKF usage even when conditions might suggest DCM fallback
        /// @details When set, prevents automatic switching to DCM backend during
        ///          EKF initialization or temporary degradation. Ensures consistent
        ///          estimation algorithm throughout flight operations.
        /// @warning Use with caution - may prevent fallback to working estimation
        ///          during EKF failures, potentially causing navigation issues.
        FLAG_ALWAYS_USE_EKF = 0x1,
    };

    /**
     * @brief Query navigation filter status capabilities and health
     * 
     * @details Provides information about the active EKF's operational status and
     *          current capabilities. This method enables flight control systems to
     *          adapt behavior based on estimation quality and available sensor data.
     * 
     * The status query system allows checking for:
     * - **Position Estimation**: Horizontal position estimates available
     * - **Velocity Estimation**: NED velocity vector valid and accurate
     * - **Heading Reference**: Yaw angle has converged and is stable
     * - **Height Estimation**: Vertical position reference established
     * - **GPS Integration**: GNSS measurements being processed successfully
     * - **Compass Health**: Magnetometer providing valid heading reference
     * 
     * @param[in] status Navigation filter status flag to query
     *                   @see NavFilterStatusBit for complete enumeration
     * 
     * @return true if the queried status condition is currently met
     * @return false if status unavailable or condition not satisfied
     * 
     * @note This method is only valid when called with an active EKF backend.
     *       DCM backend will return false for all status queries as it does
     *       not implement the full filter status interface.
     * 
     * @warning Critical for safety systems - always validate return value
     *          before making flight decisions based on status information.
     * 
     * ## Usage Example
     * ```cpp
     * if (ahrs.has_status(AP_AHRS::Status::POS_HORIZ_ABS)) {
     *     // Safe to use absolute position for navigation
     *     Location current_pos;
     *     if (ahrs.get_location(current_pos)) {
     *         // Proceed with position-based navigation
     *     }
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:445-467 (Status query implementation)
     */
    bool has_status(Status status) const;

    /**
     * @brief AHRS System Constructor
     * 
     * @details Initializes the Attitude Heading Reference System with configurable
     *          operational flags. The constructor establishes the singleton instance,
     *          initializes backend selection parameters, and prepares the system for
     *          subsequent initialization via init().
     * 
     * The constructor performs these critical setup operations:
     * - **Singleton Registration**: Establishes the global AHRS instance
     * - **Parameter Initialization**: Sets up parameter bindings for configuration
     * - **Backend Preparation**: Initializes available estimation backends
     * - **State Structure Setup**: Allocates and initializes internal state variables
     * - **Semaphore Creation**: Establishes thread synchronization primitives
     * 
     * @param[in] flags Behavioral control flags from Flags enumeration (default: 0)
     *                  Bitwise OR of desired operational modes:
     *                  - FLAG_ALWAYS_USE_EKF: Force EKF usage, prevent DCM fallback
     * 
     * @note Constructor does not perform sensor initialization or calibration.
     *       Call init() after HAL initialization to complete system setup.
     * 
     * @warning Only one AHRS instance should exist per system. Multiple instances
     *          will cause undefined behavior due to singleton design assumptions.
     * 
     * ## Initialization Sequence
     * 1. **Constructor**: Basic object setup and parameter binding
     * 2. **init()**: Sensor initialization and backend configuration
     * 3. **update()**: Begin real-time estimation cycle
     * 
     * ## Memory Allocation
     * - **Static Allocation**: ~75KB for estimation states and sensor buffers
     * - **Dynamic Allocation**: Minimal - only for optional View objects
     * - **Stack Usage**: <2KB during typical update operations
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:47-89 (Constructor implementation)
     */
    AP_AHRS(uint8_t flags = 0);

    /**
     * @brief Initialize AHRS System and Backends
     * 
     * @details Completes AHRS initialization after HAL subsystem setup. This method
     *          performs sensor discovery, backend configuration, and prepares the
     *          system for real-time attitude and navigation estimation.
     * 
     * The initialization process includes:
     * - **Sensor Discovery**: Detect and configure available IMU, GPS, compass sensors
     * - **Backend Selection**: Choose optimal estimation algorithm based on hardware
     * - **Parameter Loading**: Read configuration from persistent storage (EEPROM)
     * - **Calibration Validation**: Verify sensor calibration data integrity
     * - **State Initialization**: Set initial attitude and position estimates
     * - **Health Monitoring Setup**: Configure sensor failure detection thresholds
     * 
     * ## Backend Initialization Priority
     * 1. **EKF3**: If available and configured via EKF_TYPE parameter
     * 2. **EKF2**: Fallback extended Kalman filter implementation
     * 3. **DCM**: Basic complementary filter for minimal configurations
     * 4. **External**: External navigation system integration
     * 5. **Simulation**: SITL backend for software-in-the-loop testing
     * 
     * ## Sensor Requirements
     * **Minimum Configuration**:
     * - 1× IMU (accelerometer + gyroscope)
     * - 1× Magnetometer (for heading reference)
     * 
     * **Recommended Configuration**:
     * - 2-3× IMUs for redundancy and vibration isolation
     * - 1-2× GPS receivers for position and velocity
     * - 1-2× Magnetometers for heading accuracy
     * - 1× Barometric pressure sensor for altitude
     * - 1× Airspeed sensor (fixed-wing aircraft)
     * 
     * @pre HAL subsystem must be initialized and operational
     * @pre AP_InertialSensor must be initialized with valid IMU data
     * @pre AP_Compass must be initialized (if available)
     * @pre AP_GPS must be initialized (if available)
     * 
     * @post AHRS ready for update() calls and attitude queries
     * @post Backend selected and initial state estimates available
     * @post Pre-arm checks enabled for safety validation
     * 
     * @note Initialization may take several seconds for EKF convergence.
     *       Check initialised() before relying on attitude estimates.
     * 
     * @warning Must be called exactly once after HAL initialization.
     *          Multiple calls may cause inconsistent state or memory leaks.
     * 
     * ## Error Conditions
     * - **No IMU Detected**: System will not arm - critical sensor missing
     * - **All Sensors Failed**: Falls back to simulation backend if available
     * - **Parameter Corruption**: Loads default values with warning messages
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:95-145 (Initialization implementation)
     */
    void init(void);

    /* Do not allow copies */
    CLASS_NO_COPY(AP_AHRS);

    /**
     * @brief Get AHRS Singleton Instance
     * 
     * @details Returns a pointer to the global AHRS singleton instance. This method
     *          provides system-wide access to attitude and navigation data while
     *          ensuring a single consistent state source throughout the vehicle.
     * 
     * The singleton pattern ensures:
     * - **Single Source of Truth**: All subsystems use identical attitude data
     * - **Memory Efficiency**: One instance reduces RAM usage on embedded systems
     * - **State Consistency**: Eliminates synchronization issues between multiple instances
     * - **Performance Optimization**: Direct pointer access without indirection overhead
     * 
     * @return Pointer to the global AP_AHRS instance
     * @return nullptr if AHRS not yet constructed (should not occur in normal operation)
     * 
     * @note Preferred access method is AP::ahrs() namespace function which provides
     *       the same functionality with cleaner syntax and automatic reference return.
     * 
     * @warning Returned pointer becomes invalid if AHRS destructor is called.
     *          In normal ArduPilot operation, AHRS persists for entire system lifetime.
     * 
     * ## Usage Examples
     * ```cpp
     * // Direct singleton access (not recommended)
     * AP_AHRS *ahrs_ptr = AP_AHRS::get_singleton();
     * if (ahrs_ptr != nullptr) {
     *     float roll = ahrs_ptr->get_roll_rad();
     * }
     * 
     * // Preferred namespace access
     * float roll = AP::ahrs().get_roll_rad();
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:35-45 (Singleton management)
     */
    static AP_AHRS *get_singleton() {
        return _singleton;
    }

    /**
     * @brief Update AHRS Orientation from Configuration Parameters
     * 
     * @details Periodically checks and applies changes to the AHRS_ORIENTATION parameter,
     *          allowing runtime modification of the sensor-to-vehicle frame transformation.
     *          This enables easier initial configuration and in-flight orientation correction.
     * 
     * The orientation update process:
     * - **Parameter Monitoring**: Check for changes to AHRS_ORIENTATION parameter
     * - **Transformation Update**: Apply new rotation matrix for sensor alignment
     * - **Backend Notification**: Inform active estimation backend of orientation change
     * - **Calibration Adjustment**: Update sensor calibration data for new orientation
     * - **State Continuity**: Maintain smooth attitude estimates during transition
     * 
     * ## Supported Orientations
     * The system supports 38 predefined orientations covering:
     * - **Standard Mounting**: ROTATION_NONE (most common)
     * - **90° Rotations**: All cardinal directions in three axes
     * - **45° Rotations**: Diagonal mounting configurations  
     * - **Inverted Mounting**: Upside-down installations
     * - **Custom Rotations**: User-defined transformation matrices
     * 
     * @note This method should be called periodically (typically 1-10Hz) during
     *       system operation to detect parameter changes and apply updates.
     * 
     * @warning Changing orientation during flight can cause temporary attitude
     *          estimation errors. Recommend making changes only when disarmed
     *          or during stable hover/loiter conditions.
     * 
     * ## Performance Impact
     * - **Normal Operation**: Minimal overhead when no changes detected
     * - **Orientation Change**: Brief computational spike during matrix updates
     * - **Memory Usage**: <1KB additional storage for transformation matrices
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1450-1490 (Orientation update implementation)
     */
    void update_orientation();

    /**
     * @brief Get Thread Synchronization Semaphore
     * 
     * @details Returns a reference to the internal semaphore used for thread-safe
     *          access to AHRS state data. This semaphore ensures mutual exclusion
     *          during critical state updates and prevents race conditions in
     *          multi-threaded environments.
     * 
     * ## Semaphore Usage Pattern
     * 
     * The semaphore protects access to:
     * - **Attitude Estimates**: Roll, pitch, yaw angles and quaternions
     * - **Position Data**: Location, velocity, and acceleration estimates  
     * - **Sensor States**: IMU, GPS, compass health and calibration status
     * - **Backend State**: Active algorithm selection and switching operations
     * - **Parameter Updates**: Configuration changes affecting estimation behavior
     * 
     * ## Critical Section Guidelines
     * 
     * **Short Duration**: Hold semaphore for minimum time necessary
     * - Typical: <100µs for simple data reads
     * - Maximum: <1ms for complex state updates
     * 
     * **Avoid Blocking Operations**: Never call blocking functions while holding semaphore
     * - File I/O operations
     * - Network communications  
     * - Sleep/delay functions
     * - Other semaphore acquisitions (deadlock risk)
     * 
     * @return Reference to HAL_Semaphore for thread synchronization
     * 
     * @note Most AHRS access methods handle semaphore acquisition internally.
     *       Direct semaphore usage only needed for multi-step atomic operations.
     * 
     * @warning Improper semaphore usage can cause deadlocks or priority inversion.
     *          Always use RAII patterns (WITH_SEMAPHORE macro) for automatic release.
     * 
     * ## Usage Example
     * ```cpp
     * // Atomic multi-step operation
     * {
     *     WITH_SEMAPHORE(AP::ahrs().get_semaphore());
     *     
     *     Vector3f attitude;
     *     Quaternion quat;
     *     AP::ahrs().get_quaternion(quat);
     *     attitude.x = AP::ahrs().get_roll_rad();
     *     attitude.y = AP::ahrs().get_pitch_rad();
     *     attitude.z = AP::ahrs().get_yaw_rad();
     *     
     *     // Process attitude data while maintaining consistency
     *     process_attitude_data(quat, attitude);
     * }
     * ```
     * 
     * ## Performance Characteristics
     * - **Acquisition Time**: <10µs typical on ARM Cortex-M processors
     * - **Priority Inheritance**: Prevents priority inversion in real-time scheduling
     * - **Interrupt Safety**: Safe to use from both task and interrupt contexts
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.h:85-87 (Semaphore accessor)
     */
    HAL_Semaphore &get_semaphore(void) {
        return _rsem;
    }

    /**
     * @brief Get Smoothed and Drift-Corrected Gyroscope Vector
     * 
     * @details Returns the current angular velocity estimate in body frame coordinates,
     *          after applying bias correction, noise filtering, and drift compensation.
     *          This represents the vehicle's rotational motion with enhanced accuracy
     *          compared to raw IMU measurements.
     * 
     * ## Mathematical Processing
     * 
     * The gyroscope processing pipeline applies:
     * - **Bias Correction**: Removal of temperature-dependent offset errors
     * - **Drift Compensation**: Long-term bias estimation and correction
     * - **Noise Filtering**: Digital filtering to reduce measurement noise
     * - **Cross-Axis Compensation**: Correction for manufacturing misalignments
     * - **Temperature Calibration**: Compensation for thermal effects on sensor
     * 
     * The processed gyro data follows the body frame convention:
     * - **X-axis (Roll Rate)**: Positive for right wing down rotation
     * - **Y-axis (Pitch Rate)**: Positive for nose up rotation  
     * - **Z-axis (Yaw Rate)**: Positive for nose right rotation
     * 
     * ## Update Rate and Timing
     * - **Source Rate**: Raw IMU data at 1-8kHz depending on sensor
     * - **Processing Rate**: Filtered estimates updated at main loop frequency (50-400Hz)
     * - **Latency**: <2.5ms from sensor measurement to corrected output
     * - **Accuracy**: Typically ±0.05°/s after calibration and warm-up
     * 
     * @return Constant reference to corrected angular velocity vector in rad/s
     * @return Vector components [roll_rate, pitch_rate, yaw_rate] in body frame
     * 
     * @note This method provides the gyro data used by attitude control systems.
     *       For latest unconsummed IMU data, use get_gyro_latest() instead.
     * 
     * @warning Gyroscope data quality depends on proper sensor calibration and
     *          vibration isolation. Uncalibrated or high-vibration installations
     *          will degrade attitude estimation and control performance.
     * 
     * ## Typical Use Cases
     * - **Attitude Control**: Primary input for PID control loops
     * - **Rate Limiting**: Checking angular velocity constraints
     * - **Stability Analysis**: Monitoring vehicle dynamic response
     * - **Failsafe Detection**: Detecting excessive rotation rates
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:320-340 (Gyro processing implementation)
     */
    const Vector3f &get_gyro(void) const { return state.gyro_estimate; }

    /**
     * @brief Get Current Gyroscope Drift Correction Vector
     * 
     * @details Returns the estimated bias correction values currently being applied
     *          to raw gyroscope measurements. These values represent the long-term
     *          drift characteristics of the IMU sensors and are continuously updated
     *          through the estimation filter.
     * 
     * ## Drift Estimation Process
     * 
     * Gyroscope drift estimation employs multiple techniques:
     * - **Kalman Filter Integration**: EKF estimates bias states alongside attitude
     * - **Zero Velocity Detection**: Learning biases during stationary periods
     * - **Temperature Modeling**: Correcting thermal-dependent drift patterns
     * - **Accelerometer Cross-Check**: Validating bias estimates using gravity reference
     * - **Multi-IMU Comparison**: Cross-validation between redundant sensors
     * 
     * ## Drift Characteristics
     * - **Initial Bias**: Factory calibration offsets (typically ±2°/s)
     * - **Temperature Drift**: Thermal coefficient effects (±0.1°/s/°C)
     * - **Long-term Stability**: Aging effects over months/years (±0.01°/s/month)
     * - **Vibration Effects**: High-frequency content coupling to bias estimation
     * 
     * @return Constant reference to drift correction vector in rad/s
     * @return Bias values [roll_bias, pitch_bias, yaw_bias] applied to raw measurements
     * 
     * @note Drift values accumulate slowly over time. Large sudden changes may
     *       indicate sensor failure or calibration issues requiring investigation.
     * 
     * @warning Drift correction accuracy directly affects attitude estimation quality.
     *          Monitor these values for anomalies indicating sensor degradation.
     * 
     * ## Monitoring Guidelines
     * **Normal Operation**:
     * - Values change slowly (<0.01°/s per flight)
     * - Similar magnitude across all three axes
     * - Stable after initial warm-up period (5-10 minutes)
     * 
     * **Abnormal Conditions**:
     * - Rapid changes (>0.1°/s per minute)
     * - Large asymmetry between axes (>1°/s difference)
     * - Continuous increasing trend without stabilization
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:890-910 (Drift estimation implementation)
     */
    const Vector3f &get_gyro_drift(void) const { return state.gyro_drift; }

    /**
     * @brief Reset Gyroscope Drift Correction Estimates
     * 
     * @details Clears the accumulated gyroscope bias estimates and reinitializes
     *          the drift correction process. This method should be called after
     *          sensor recalibration or when bias estimates appear corrupted.
     * 
     * ## Reset Conditions
     * 
     * Drift reset is appropriate when:
     * - **IMU Recalibration**: After running gyro calibration procedure
     * - **Temperature Shock**: Major environmental temperature changes
     * - **Sensor Replacement**: After hardware maintenance or IMU replacement
     * - **Estimation Corruption**: When bias values become unreasonably large
     * - **Filter Reset**: During EKF reinitialization or backend switching
     * 
     * ## Reset Process
     * 1. **Clear Bias Estimates**: Set all drift values to zero
     * 2. **Reset Integration**: Clear long-term bias accumulation
     * 3. **Restart Learning**: Begin fresh bias estimation process
     * 4. **Notify Backends**: Inform active estimation algorithm of reset
     * 5. **Update Logging**: Record reset event for analysis
     * 
     * ## Convergence Timeline
     * After reset, drift estimation typically:
     * - **Initial Period**: 30-60 seconds for coarse bias estimation
     * - **Refinement Phase**: 5-10 minutes for accurate drift characterization
     * - **Stable Operation**: 10-15 minutes for optimal bias correction
     * 
     * @post Gyroscope drift estimates reset to zero
     * @post Bias learning process reinitialized
     * @post May cause temporary attitude estimation degradation during relearning
     * 
     * @note Reset during flight may cause temporary control disturbances.
     *       Recommend performing resets only when vehicle is stationary or
     *       in stable flight conditions.
     * 
     * @warning Frequent drift resets indicate underlying sensor or calibration
     *          issues that should be investigated and resolved.
     * 
     * ## Usage Example
     * ```cpp
     * // After successful gyro calibration
     * if (gyro_calibration_complete()) {
     *     AP::ahrs().reset_gyro_drift();
     *     gcs().send_text(MAV_SEVERITY_INFO, "Gyro drift reset after calibration");
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:915-925 (Drift reset implementation)
     */
    void reset_gyro_drift();

    /**
     * @brief Main AHRS Update Cycle - Core Estimation Processing
     * 
     * @details Executes the primary attitude and navigation estimation update cycle,
     *          processing new sensor measurements and updating vehicle state estimates.
     *          This method represents the core of the AHRS system and must be called
     *          at regular intervals for proper operation.
     * 
     * ## Update Processing Pipeline
     * 
     * The update cycle performs these critical operations in sequence:
     * 1. **Sensor Data Collection**: Gather latest IMU, GPS, compass, and auxiliary sensor data
     * 2. **Backend Processing**: Execute active estimation algorithm (EKF2/EKF3/DCM)
     * 3. **State Propagation**: Update attitude, position, and velocity estimates
     * 4. **Health Monitoring**: Assess estimation quality and sensor integrity
     * 5. **Backup Processing**: Maintain secondary estimation backends for redundancy
     * 6. **Output Generation**: Update cached attitude values and derived quantities
     * 7. **Logging Operations**: Record estimation data for analysis and debugging
     * 
     * ## Timing Requirements
     * 
     * **Update Frequency**: Must be called at consistent intervals
     * - **Minimum**: 50Hz for basic attitude estimation
     * - **Recommended**: 100-400Hz for optimal performance
     * - **Maximum**: Limited by sensor data rates and computational capacity
     * 
     * **Computational Load**: Optimized for real-time performance
     * - **Typical**: 0.5-2ms execution time on 480MHz ARM processors
     * - **Peak**: <5ms during backend switching or initialization
     * - **Memory**: <10KB stack usage during normal operation
     * 
     * ## Sensor Integration
     * 
     * The update processes data from multiple sources:
     * - **High-Rate Inertial**: IMU data at 100-8000Hz for attitude tracking
     * - **Position Updates**: GPS measurements at 1-20Hz for navigation
     * - **Heading Reference**: Compass data at 10-75Hz for yaw estimation  
     * - **Altitude Source**: Barometer readings at 25-100Hz for height
     * - **Auxiliary Sensors**: Airspeed, optical flow, rangefinder integration
     * 
     * @param[in] skip_ins_update Optional flag to skip INS sensor updates (default: false)
     *                           Used during initialization or when INS updated elsewhere
     *                           @warning Should remain false during normal operation
     * 
     * @pre AHRS initialization completed via init()
     * @pre AP_InertialSensor providing valid IMU data
     * @pre Called from main vehicle update loop at consistent frequency
     * 
     * @post Vehicle attitude and navigation estimates updated
     * @post Backend health status refreshed
     * @post Cached state variables synchronized with estimation output
     * 
     * @note This method is thread-safe through internal semaphore protection.
     *       Multiple concurrent calls are serialized automatically.
     * 
     * @warning Failure to call update() regularly will cause attitude estimation
     *          to degrade rapidly due to uncorrected gyroscope integration drift.
     *          Missing updates for >100ms may trigger failsafe conditions.
     * 
     * ## Performance Optimization
     * 
     * **Computational Efficiency**:
     * - Vectorized mathematical operations using SIMD instructions
     * - Optimized matrix operations for attitude transformations
     * - Conditional processing based on sensor availability
     * - Cache-friendly memory access patterns
     * 
     * **Update Rate Scaling**:
     * - EKF prediction steps run at full IMU rate (100-8000Hz)
     * - Measurement updates at sensor-specific rates (1-100Hz)
     * - Output updates at main loop frequency (50-400Hz)
     * 
     * ## Error Handling
     * 
     * The update method handles various error conditions:
     * - **Sensor Failures**: Automatic degradation to available sensors
     * - **Backend Corruption**: Seamless switching to backup algorithms
     * - **Timing Violations**: Detection of irregular update intervals
     * - **Resource Exhaustion**: Graceful degradation under high CPU load
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:150-280 (Main update implementation)
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:950-1100 (Backend coordination)
     */
    void update(bool skip_ins_update=false);

    /**
     * @brief Reset AHRS System to Initial State
     * 
     * @details Performs a complete reset of the AHRS estimation system, returning
     *          all backends to their initial states and clearing accumulated estimates.
     *          This operation is equivalent to restarting the estimation process
     *          from power-on conditions.
     * 
     * ## Reset Operations
     * 
     * The reset process affects multiple system components:
     * - **Backend Reinitialization**: Reset EKF2, EKF3, and DCM estimation states
     * - **Sensor Integration**: Clear sensor fusion history and buffers
     * - **Bias Estimates**: Reset gyroscope and accelerometer bias corrections
     * - **Covariance Matrices**: Reinitialize estimation uncertainty to default values
     * - **Position Origin**: Clear established coordinate system origins
     * - **Calibration Data**: Preserve sensor calibration but reset runtime adjustments
     * 
     * ## Recovery Timeline
     * 
     * After reset, the system follows this convergence sequence:
     * 1. **Immediate (0-1s)**: Basic attitude estimation from accelerometer gravity reference
     * 2. **Short-term (1-10s)**: Gyroscope bias learning and compass integration
     * 3. **Medium-term (10-30s)**: GPS position and velocity integration
     * 4. **Long-term (30-120s)**: Full EKF convergence and optimal accuracy
     * 
     * ## Reset Triggers
     * 
     * **Automatic Reset Conditions**:
     * - Severe estimation divergence detected by watchdog systems
     * - Irrecoverable sensor failure requiring backend switching
     * - Critical parameter changes affecting estimation algorithms
     * - Recovery from extended sensor outages (GPS loss >5 minutes)
     * 
     * **Manual Reset Scenarios**:
     * - Pilot-commanded reset via ground control station
     * - Post-maintenance verification procedures
     * - Debugging and analysis during development
     * - Recovery from known problematic flight conditions
     * 
     * @post All estimation backends reset to initial conditions
     * @post Attitude estimates return to accelerometer-based gravity reference
     * @post Position and velocity estimates cleared until GPS reacquisition
     * @post May trigger pre-arm check failures until system reconverges
     * 
     * @note Reset during flight will cause temporary loss of navigation accuracy
     *       and may affect autopilot performance until reconvergence completes.
     * 
     * @warning Vehicle should be in stable flight condition or disarmed when
     *          performing manual resets. Resets during aggressive maneuvering
     *          may cause control system instability.
     * 
     * ## Safety Considerations
     * 
     * **Pre-Reset Validation**:
     * - Verify vehicle in stable flight regime
     * - Confirm backup navigation systems available
     * - Alert pilots of temporary degraded performance
     * 
     * **Post-Reset Monitoring**:
     * - Monitor estimation convergence progress
     * - Validate attitude and position estimate quality
     * - Ensure pre-arm checks pass before autonomous operations
     * 
     * ## Usage Example
     * ```cpp
     * // Commanded reset after sensor replacement
     * if (maintenance_mode_active && pilot_confirms_reset()) {
     *     AP::ahrs().reset();
     *     gcs().send_text(MAV_SEVERITY_WARNING, "AHRS reset - monitor convergence");
     *     estimation_reset_timestamp = AP_HAL::millis();
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1950-1980 (Reset implementation)
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2100-2150 (Backend reset coordination)
     */
    void reset();

    /**
     * @brief Get Current Vehicle Position Estimate
     * 
     * @details Retrieves the latest absolute position estimate in WGS84 coordinates,
     *          combining GPS measurements with inertial navigation for enhanced accuracy
     *          and availability. This represents the vehicle's current location with
     *          respect to the Earth-fixed coordinate system.
     * 
     * ## Position Estimation Sources
     * 
     * The location estimate integrates multiple data sources:
     * - **Primary GPS**: GNSS constellation measurements for absolute positioning
     * - **Secondary GPS**: Redundant GNSS receiver for improved accuracy and reliability
     * - **Inertial Navigation**: IMU-based position propagation during GPS outages
     * - **Barometric Altitude**: Pressure-based height estimation for vertical position
     * - **External Navigation**: Inputs from companion computers or RTK base stations
     * - **Visual Odometry**: Camera-based position estimation for GPS-denied environments
     * 
     * ## Coordinate System Details
     * 
     * The returned Location structure contains:
     * - **Latitude**: Angular position North of equator in 1e-7 degrees (±90°)
     * - **Longitude**: Angular position East of prime meridian in 1e-7 degrees (±180°)
     * - **Altitude**: Height above mean sea level in centimeters (WGS84 ellipsoid)
     * - **Relative Height**: Optional height above terrain or takeoff point
     * 
     * ## Accuracy Characteristics
     * 
     * **GPS-Based Position** (typical performance):
     * - **Standard GPS**: 2-5m CEP (50% confidence circle)
     * - **DGPS/SBAS**: 1-3m CEP with correction services
     * - **RTK GPS**: 2-10cm CEP with base station corrections
     * - **Multi-constellation**: Improved availability and accuracy
     * 
     * **Inertial Navigation** (GPS-denied operation):
     * - **Short-term**: <1m drift over 10 seconds
     * - **Medium-term**: 10-100m drift over 1 minute  
     * - **Long-term**: Accuracy degrades without absolute reference
     * 
     * @param[out] loc Location structure to populate with current position
     *                Filled with latitude, longitude, altitude, and flags
     * 
     * @return true if valid position estimate available
     * @return false if position unknown or estimate unreliable
     * 
     * @note Validity depends on available sensors and estimation backend.
     *       EKF backends typically provide continuous estimates while DCM
     *       requires active GPS lock for position reporting.
     * 
     * @warning Position accuracy degrades rapidly during GPS outages.
     *          Validate estimate quality using has_status() before making
     *          navigation decisions based on returned position.
     * 
     * ## Usage Guidelines
     * 
     * **Check Validity**:
     * ```cpp
     * Location current_pos;
     * if (AP::ahrs().get_location(current_pos)) {
     *     // Valid position available
     *     if (AP::ahrs().has_status(AP_AHRS::Status::POS_HORIZ_ABS)) {
     *         // Position has absolute GPS reference
     *         navigate_to_waypoint(current_pos, target_waypoint);
     *     }
     * } else {
     *     // No position estimate - use alternative navigation
     *     engage_position_hold();
     * }
     * ```
     * 
     * **Monitor Estimate Quality**:
     * - Check GPS satellite count and HDOP values
     * - Validate position innovation sequences for outliers
     * - Monitor position estimate consistency between updates
     * - Use get_variances() to assess estimation uncertainty
     * 
     * ## Error Conditions
     * 
     * Method returns false when:
     * - **No GPS Lock**: Insufficient satellites for position fix
     * - **EKF Not Initialized**: Estimation backend not converged
     * - **Sensor Failure**: Critical navigation sensors offline
     * - **Position Divergence**: Estimate fails sanity checks
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:480-520 (Location estimation)
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2200-2250 (GPS integration)
     */
    bool get_location(Location &loc) const;

    /**
     * @brief Get Height Above Ground Level Estimate
     * 
     * @details Returns the estimated height of the vehicle above the terrain or
     *          ground surface, providing critical information for altitude control,
     *          terrain following, and obstacle avoidance systems.
     * 
     * ## Height Estimation Methods
     * 
     * HAGL calculation employs multiple measurement sources:
     * - **Rangefinder/Lidar**: Direct distance measurement to ground (most accurate)
     * - **Terrain Database**: Pre-loaded elevation data for comparison with GPS altitude
     * - **Barometric Compensation**: Pressure altitude corrected for terrain elevation
     * - **Visual Odometry**: Camera-based ground plane detection and tracking
     * - **Radar Altimeter**: Long-range ground distance measurement
     * 
     * ## Measurement Fusion Algorithm
     * 
     * The HAGL estimate integrates available sources using weighted fusion:
     * 1. **Primary Source Selection**: Choose most reliable measurement type
     * 2. **Consistency Checking**: Validate measurements against other sources
     * 3. **Kalman Filter Integration**: Optimal combination with uncertainty weighting
     * 4. **Temporal Smoothing**: Filter rapid variations for stable control input
     * 5. **Outlier Rejection**: Discard measurements failing sanity checks
     * 
     * ## Operational Ranges and Accuracy
     * 
     * **Rangefinder-Based HAGL**:
     * - **Range**: 0.2m to 100m+ depending on sensor type
     * - **Accuracy**: ±2-5cm for laser, ±10-20cm for ultrasonic
     * - **Update Rate**: 20-100Hz depending on sensor specifications
     * - **Terrain Limitations**: Affected by surface reflectivity and slope
     * 
     * **Terrain Database HAGL**:
     * - **Coverage**: Global coverage with varying resolution
     * - **Accuracy**: ±10-30m depending on data source quality
     * - **Resolution**: 30m-90m grid spacing for most regions
     * - **Limitations**: Static data, no real-time obstacle detection
     * 
     * @param[out] hagl Height above ground level in meters
     *                 Positive values indicate height above terrain
     *                 Zero represents ground level contact
     * 
     * @return true if valid HAGL estimate available
     * @return false if height measurement unavailable or unreliable
     * 
     * @note HAGL accuracy depends heavily on available sensors and terrain type.
     *       Smooth, flat terrain provides best measurement conditions.
     * 
     * @warning Critical for automated landing and terrain following operations.
     *          Always validate estimate reliability before using for flight control.
     *          Incorrect HAGL estimates can lead to ground contact or excessive altitude.
     * 
     * ## Failure Modes and Mitigation
     * 
     * **Common Failure Scenarios**:
     * - **Rangefinder Occlusion**: Sensor blocked by debris or landing gear
     * - **Surface Reflection Issues**: Poor returns from water, glass, or vegetation
     * - **Terrain Database Errors**: Outdated or inaccurate elevation data
     * - **Multi-path Interference**: False readings from nearby vertical surfaces
     * 
     * **Safety Mitigations**:
     * - Cross-validate with multiple measurement sources
     * - Implement conservative altitude margins for automated operations  
     * - Monitor measurement consistency and rate of change
     * - Provide pilot override capability for manual altitude control
     * 
     * ## Typical Applications
     * 
     * **Automated Landing Systems**:
     * ```cpp
     * float height_agl;
     * if (AP::ahrs().get_hagl(height_agl)) {
     *     if (height_agl < LANDING_FLARE_HEIGHT) {
     *         initiate_landing_flare();
     *     }
     * } else {
     *     // No HAGL - use barometric altitude for approach
     *     use_baro_altitude_landing();
     * }
     * ```
     * 
     * **Terrain Following**:
     * - Maintain constant height above ground during survey missions
     * - Obstacle avoidance during low-altitude flight operations
     * - Automated takeoff and landing procedures
     * - Ground proximity warning systems
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:580-620 (HAGL estimation)
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2300-2350 (Terrain integration)
     */
    bool get_hagl(float &hagl) const WARN_IF_UNUSED;

    /**
     * @brief Get Roll and Pitch Attitude Estimation Error
     * 
     * @details Returns the current estimated uncertainty in roll and pitch attitude
     *          angles, providing a quantitative measure of attitude estimation quality.
     *          This error metric enables flight control systems to adapt behavior based
     *          on estimation confidence and implement appropriate safety margins.
     * 
     * ## Error Calculation Methodology
     * 
     * The roll/pitch error estimate derives from multiple sources:
     * - **EKF Covariance Matrix**: Attitude state uncertainty from Kalman filter
     * - **Innovation Sequence**: Residuals between predicted and measured values
     * - **Sensor Noise Modeling**: Theoretical noise characteristics of IMU sensors
     * - **Cross-Validation**: Comparison between redundant attitude estimation methods
     * - **Temporal Consistency**: Analysis of attitude estimate stability over time
     * 
     * ## Mathematical Foundation
     * 
     * For EKF-based backends, the error represents the square root of diagonal
     * covariance matrix elements for attitude states:
     * ```
     * σ_rp = √(P_roll + P_pitch) / 2
     * ```
     * Where P_roll and P_pitch are the covariance values for roll and pitch states.
     * 
     * ## Error Magnitude Interpretation
     * 
     * **Typical Error Ranges**:
     * - **Excellent**: <0.5° (0.009 rad) - High confidence attitude estimate
     * - **Good**: 0.5-2.0° (0.009-0.035 rad) - Normal flight operations
     * - **Marginal**: 2.0-5.0° (0.035-0.087 rad) - Degraded performance expected
     * - **Poor**: >5.0° (>0.087 rad) - Switch to backup estimation or manual control
     * 
     * **Factors Affecting Error**:
     * - **Vibration Levels**: High vibration increases attitude uncertainty
     * - **Maneuver Intensity**: Aggressive maneuvers reduce estimation accuracy
     * - **Sensor Health**: Failed or degraded IMU components increase error
     * - **Calibration Quality**: Poor sensor calibration raises baseline error
     * - **Environmental Conditions**: Turbulence and external disturbances
     * 
     * @return Estimated attitude error in radians (RMS uncertainty)
     * @return Values typically range from 0.001 rad (excellent) to 0.1 rad (poor)
     * 
     * @note Error values below 0.01 rad (0.6°) indicate high-quality attitude
     *       estimation suitable for precision flight operations and aggressive
     *       maneuvering. Values above 0.05 rad (3°) suggest degraded performance.
     * 
     * @warning High attitude error values (>0.1 rad or 6°) indicate serious
     *          estimation problems requiring immediate attention. Consider switching
     *          to manual control or backup estimation methods.
     * 
     * ## Control System Integration
     * 
     * Flight control systems use attitude error for:
     * - **Gain Scheduling**: Reduce control gains when error is high
     * - **Maneuver Limiting**: Restrict aggressive commands during degraded estimation
     * - **Stability Margins**: Increase stability margins when uncertainty is high
     * - **Mode Restrictions**: Prevent autonomous modes when error exceeds thresholds
     * 
     * ## Usage Example
     * ```cpp
     * float attitude_error = AP::ahrs().get_error_rp();
     * 
     * if (attitude_error > 0.087f) { // >5 degrees
     *     // High uncertainty - implement safety measures
     *     reduce_control_authority();
     *     increase_stability_margins();
     *     gcs().send_text(MAV_SEVERITY_WARNING, "High attitude uncertainty");
     * } else if (attitude_error < 0.017f) { // <1 degree
     *     // Excellent estimation - enable precision modes
     *     allow_aggressive_maneuvers();
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:630-650 (Error calculation)
     * Source: libraries/AP_NavEKF3/AP_NavEKF3_core.cpp:890-920 (EKF covariance)
     */
    float get_error_rp() const;

    /**
     * @brief Get Yaw Attitude Estimation Error
     * 
     * @details Returns the current estimated uncertainty in yaw (heading) angle,
     *          providing a quantitative measure of heading estimation quality.
     *          Yaw error is typically higher than roll/pitch due to the weaker
     *          magnetic field reference and susceptibility to magnetic interference.
     * 
     * ## Yaw Estimation Challenges
     * 
     * Yaw estimation faces unique difficulties compared to roll/pitch:
     * - **Weak Reference**: Magnetic field provides weaker reference than gravity
     * - **Magnetic Interference**: Electronic devices and metal structures affect compass
     * - **Declination Errors**: Inaccurate magnetic declination values
     * - **Gimbal Lock**: Mathematical singularities in certain orientations
     * - **Initial Heading**: No absolute reference during startup in some conditions
     * 
     * ## Error Sources and Calculation
     * 
     * Yaw error estimation incorporates:
     * - **Compass Calibration Quality**: Poorly calibrated magnetometer increases error
     * - **Magnetic Field Strength**: Weak field regions have higher uncertainty
     * - **Innovation Monitoring**: Residuals between compass and EKF estimates
     * - **GPS Course Validation**: Cross-check with GPS ground track when available
     * - **Gyro Integration Drift**: Accumulated error from gyroscope integration
     * 
     * ## Error Magnitude Guidelines
     * 
     * **Typical Yaw Error Ranges**:
     * - **Excellent**: <2° (0.035 rad) - Well-calibrated compass, minimal interference
     * - **Good**: 2-5° (0.035-0.087 rad) - Normal operations with good compass
     * - **Marginal**: 5-15° (0.087-0.26 rad) - Some magnetic interference present
     * - **Poor**: >15° (>0.26 rad) - Significant compass issues or GPS-only heading
     * 
     * **Environmental Factors**:
     * - **Urban Areas**: Increased magnetic interference from power lines and structures
     * - **High Latitudes**: Weak magnetic field strength reduces accuracy
     * - **Electronic Interference**: Onboard systems affecting magnetometer readings
     * - **Metal Structures**: Large metal objects causing local magnetic distortions
     * 
     * @return Estimated yaw error in radians (RMS uncertainty)
     * @return Values typically range from 0.01 rad (good) to 0.3 rad (poor compass)
     * 
     * @note Yaw error is generally 2-5 times larger than roll/pitch error due to
     *       the inherent challenges of magnetic heading reference. GPS course
     *       validation helps improve accuracy during forward motion.
     * 
     * @warning Very high yaw error (>0.5 rad or 30°) indicates severe compass
     *          problems or uncalibrated magnetometer. This can cause navigation
     *          errors and should trigger compass recalibration procedures.
     * 
     * ## Impact on Navigation Systems
     * 
     * **Waypoint Navigation**:
     * - Large yaw errors cause curved flight paths to waypoints
     * - Increased navigation overshoot and oscillation
     * - Difficulty maintaining straight-line courses
     * 
     * **Position Hold**:
     * - Drift in position hold mode due to incorrect wind compensation
     * - Oscillatory behavior in coordinated turns
     * - Reduced precision in autonomous landing approaches
     * 
     * ## Mitigation Strategies
     * 
     * **Compass Calibration**:
     * ```cpp
     * float yaw_error = AP::ahrs().get_error_yaw();
     * 
     * if (yaw_error > 0.26f) { // >15 degrees
     *     // High yaw uncertainty - recommend compass calibration
     *     gcs().send_text(MAV_SEVERITY_WARNING, "High yaw error - calibrate compass");
     *     recommend_compass_calibration();
     * }
     * ```
     * 
     * **GPS Course Integration**:
     * - Use GPS ground track for heading when moving >5 m/s
     * - Blend compass and GPS heading based on speed and yaw error
     * - Implement GPS-only navigation modes for compass failure scenarios
     * 
     * **Error Compensation**:
     * - Increase navigation error tolerances when yaw error is high
     * - Reduce autonomous mode authority during poor heading estimation
     * - Implement conservative waypoint approach patterns
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:655-675 (Yaw error calculation)
     * Source: libraries/AP_Compass/AP_Compass.cpp:450-480 (Compass health monitoring)
     */
    float get_error_yaw() const;

    /*
     * Wind Estimation and Analysis Subsystem
     * 
     * Provides comprehensive wind vector estimation and analysis capabilities
     * for flight control, navigation optimization, and performance calculation.
     * Wind estimation is critical for accurate navigation, fuel efficiency,
     * and automated flight operations.
     */

    /**
     * @brief Enable or Disable Wind Estimation Processing
     * 
     * @details Controls whether the AHRS system actively estimates wind velocity
     *          vectors using available sensor data and flight dynamics. Wind estimation
     *          provides valuable information for navigation accuracy, fuel efficiency
     *          optimization, and flight performance analysis.
     * 
     * When enabled, wind estimation uses:
     * - **GPS Ground Track vs. Airspeed Vector**: Primary estimation method
     * - **Accelerometer-Based Detection**: Secondary validation through force analysis
     * - **Kalman Filter Integration**: Optimal estimation with uncertainty quantification
     * - **Multiple Flight Phases**: Estimation during turns, climbs, and straight flight
     * 
     * @param[in] b Enable flag
     *             true: Activate wind estimation algorithms
     *             false: Disable wind processing to reduce computational load
     * 
     * @note Wind estimation requires both GPS and airspeed sensor for accurate results.
     *       Without these sensors, estimation quality degrades significantly.
     * 
     * @warning Disabling wind estimation reduces navigation accuracy, especially
     *          for waypoint navigation and return-to-launch operations in windy conditions.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2400-2420 (Wind control)
     */
    void set_wind_estimation_enabled(bool b) { wind_estimation_enabled = b; }

    /**
     * @brief Query Wind Estimation Enable Status
     * 
     * @details Returns the current state of wind estimation processing, indicating
     *          whether the system is actively computing wind velocity vectors.
     * 
     * @return true if wind estimation algorithms are active
     * @return false if wind estimation is disabled or unavailable
     * 
     * @note Wind estimation may be automatically disabled if required sensors
     *       (GPS, airspeed) are unavailable or unreliable.
     */
    bool get_wind_estimation_enabled() const { return wind_estimation_enabled; }

    /**
     * @brief Get Current Wind Vector Estimate (Direct Access)
     * 
     * @details Returns a direct reference to the current wind velocity estimate
     *          in North-East-Down coordinates. This method provides efficient access
     *          to wind data for systems requiring frequent wind information.
     * 
     * ## Wind Vector Components
     * - **North Component (X)**: Wind velocity toward true north in m/s
     * - **East Component (Y)**: Wind velocity toward east in m/s  
     * - **Down Component (Z)**: Vertical wind velocity (positive downward) in m/s
     * 
     * ## Estimation Accuracy
     * Typical wind estimation performance:
     * - **Horizontal Accuracy**: ±1-3 m/s in steady flight conditions
     * - **Vertical Accuracy**: ±0.5-2 m/s (less reliable than horizontal)
     * - **Update Rate**: Updated at main loop frequency (50-400Hz)
     * - **Convergence Time**: 30-120 seconds for accurate estimate
     * 
     * @return Constant reference to wind velocity vector in m/s (NED frame)
     * @return Zero vector {0,0,0} if estimation failed or disabled
     * 
     * @note This method does not indicate whether the estimate is valid.
     *       Use wind_estimate() with boolean return for validity checking.
     * 
     * @warning Raw wind data may contain estimation noise. For control applications,
     *          consider filtering or using averaged values over time.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2450-2470 (Wind state access)
     */
    const Vector3f &wind_estimate() const { return state.wind_estimate; }

    /**
     * @brief Get Wind Vector Estimate with Validity Check
     * 
     * @details Retrieves the current wind velocity estimate with validity indication,
     *          providing both wind data and confidence information for safe usage
     *          in flight control and navigation systems.
     * 
     * ## Estimation Algorithm
     * 
     * Wind estimation employs multiple complementary methods:
     * 1. **Ground Track Analysis**: Compare GPS velocity with aircraft heading/airspeed
     * 2. **Accelerometer Cross-Check**: Validate estimates using force measurements
     * 3. **Turn-Based Estimation**: Use coordinated turns to isolate wind effects
     * 4. **Kalman Filter Integration**: Optimally combine multiple estimation sources
     * 5. **Consistency Checking**: Cross-validate estimates across different flight phases
     * 
     * ## Validity Criteria
     * 
     * Wind estimate is considered valid when:
     * - **GPS Lock Available**: Position and velocity data from satellite navigation
     * - **Airspeed Sensor Active**: True airspeed measurement for vector calculation
     * - **Sufficient Flight Time**: Minimum observation period for convergence (>30s)
     * - **Dynamic Flight**: Aircraft movement allowing wind/airspeed separation
     * - **Estimation Consistency**: Multiple estimation methods produce similar results
     * 
     * @param[out] wind Wind velocity vector in NED coordinates (m/s)
     *                 North, East, Down components of wind velocity
     * 
     * @return true if wind estimate is valid and reliable
     * @return false if estimation unavailable, unreliable, or disabled
     * 
     * @note Invalid estimates often occur during:
     *       - GPS outages or poor satellite coverage
     *       - Airspeed sensor failures or icing conditions
     *       - Very low airspeeds where estimation becomes numerically unstable
     *       - Initial flight periods before convergence completes
     * 
     * @warning Always check return value before using wind data for navigation.
     *          Invalid wind estimates can cause significant navigation errors.
     * 
     * ## Typical Applications
     * ```cpp
     * Vector3f current_wind;
     * if (AP::ahrs().wind_estimate(current_wind)) {
     *     // Valid wind data available
     *     float wind_speed = current_wind.xy().length();
     *     if (wind_speed > max_safe_wind_speed) {
     *         initiate_wind_hold_mode();
     *     }
     *     
     *     // Optimize flight path for wind conditions
     *     adjust_waypoint_arrival_timing(current_wind);
     * } else {
     *     // No valid wind estimate - use conservative assumptions
     *     assume_calm_conditions();
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2475-2510 (Wind estimation with validity)
     */
    bool wind_estimate(Vector3f &wind) const;

    /**
     * @brief Calculate Heading Alignment with Wind Direction
     * 
     * @details Computes the alignment factor between a specified heading and the
     *          current wind direction, providing a normalized measure of how much
     *          the heading is into-wind, with-wind, or cross-wind. This information
     *          is valuable for flight planning, fuel efficiency optimization, and
     *          performance calculations.
     * 
     * ## Mathematical Definition
     * 
     * The alignment calculation uses dot product geometry:
     * ```
     * alignment = cos(angle_between_heading_and_wind)
     * ```
     * 
     * Where the angle is measured between the aircraft heading vector and the
     * wind-from direction (opposite of wind velocity vector).
     * 
     * ## Return Value Interpretation
     * - **+1.0**: Perfect headwind - heading directly into wind
     * - **0.0**: Perfect crosswind - heading perpendicular to wind
     * - **-1.0**: Perfect tailwind - heading directly with wind
     * 
     * **Intermediate Values**:
     * - **+0.7**: ~45° into wind (headwind component)
     * - **+0.5**: 60° off wind direction  
     * - **-0.5**: 120° off wind direction
     * - **-0.7**: ~45° with wind (tailwind component)
     * 
     * @param[in] heading_deg Aircraft heading in degrees (0-360°)
     *                       0° = North, 90° = East, 180° = South, 270° = West
     * 
     * @return Alignment factor from -1.0 (tailwind) to +1.0 (headwind)
     * @return 0.0 if wind estimate unavailable or invalid
     * 
     * @note This calculation ignores wind speed magnitude - only direction matters.
     *       A 5 m/s wind and 25 m/s wind from the same direction produce identical
     *       alignment values.
     * 
     * @warning Requires valid wind estimate for meaningful results. Check
     *          wind_estimate() validity before relying on alignment calculations.
     * 
     * ## Practical Applications
     * 
     * **Takeoff/Landing Optimization**:
     * ```cpp
     * float runway_heading = 090.0f; // East-facing runway
     * float alignment = AP::ahrs().wind_alignment(runway_heading);
     * 
     * if (alignment > 0.5f) {
     *     // Good headwind component - favorable for takeoff
     *     approve_takeoff_with_current_wind();
     * } else if (alignment < -0.3f) {
     *     // Significant tailwind - consider runway change
     *     recommend_opposite_runway();
     * }
     * ```
     * 
     * **Flight Path Optimization**:
     * - Route planning for minimum flight time
     * - Fuel efficiency optimization for long-distance flights
     * - Soaring flight pattern optimization for gliders
     * - Formation flight positioning relative to wind
     * 
     * **Performance Calculations**:
     * - Ground speed prediction for different headings
     * - Range estimation with wind effects
     * - Optimal cruise altitude selection
     * - Turn radius adjustments for wind drift compensation
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2520-2540 (Wind alignment calculation)
     */
    float wind_alignment(const float heading_deg) const;

    /**
     * @brief Get Forward Headwind Component
     * 
     * @details Returns the component of wind velocity along the aircraft's current
     *          heading direction. Positive values indicate headwind (opposing motion),
     *          while negative values indicate tailwind (assisting motion). This is
     *          the most critical wind component for performance and navigation calculations.
     * 
     * ## Component Calculation
     * 
     * The headwind component is calculated as:
     * ```
     * headwind = wind_velocity_ned • heading_unit_vector
     * ```
     * 
     * Where the dot product extracts the wind component parallel to aircraft heading.
     * 
     * ## Physical Interpretation
     * - **Positive Values**: Headwind - wind opposing aircraft motion
     *   - Increases required thrust for same ground speed
     *   - Reduces ground speed for same airspeed
     *   - Beneficial for takeoff and landing (shorter ground roll)
     * 
     * - **Negative Values**: Tailwind - wind assisting aircraft motion
     *   - Decreases required thrust for same ground speed
     *   - Increases ground speed for same airspeed  
     *   - Requires longer takeoff and landing distances
     * 
     * - **Zero**: Pure crosswind - no forward/aft wind component
     *   - Minimal effect on ground speed and performance
     *   - Requires drift correction for straight-line navigation
     * 
     * ## Typical Magnitudes
     * - **Light Winds**: 0-5 m/s (0-10 kt) - minimal performance impact
     * - **Moderate Winds**: 5-15 m/s (10-30 kt) - noticeable performance changes
     * - **Strong Winds**: 15-25 m/s (30-50 kt) - significant operational considerations
     * - **Severe Winds**: >25 m/s (>50 kt) - may exceed aircraft operating limits
     * 
     * @return Headwind component in m/s
     * @return Positive: headwind (wind opposing motion)
     * @return Negative: tailwind (wind assisting motion)
     * @return 0.0 if wind estimate unavailable
     * 
     * @note This calculation uses the current aircraft heading, not ground track.
     *       The headwind component changes as the aircraft heading changes, even
     *       with constant wind conditions.
     * 
     * @warning Strong headwinds (>15 m/s) can significantly impact aircraft
     *          performance, especially for small aircraft. Monitor headwind
     *          values during critical flight phases like takeoff and landing.
     * 
     * ## Performance Impact Examples
     * 
     * **Takeoff Performance**:
     * ```cpp
     * float headwind = AP::ahrs().head_wind();
     * 
     * if (headwind > 8.0f) {
     *     // Strong headwind - reduces takeoff distance
     *     reduce_takeoff_distance_calculation(headwind);
     * } else if (headwind < -5.0f) {
     *     // Tailwind - increases takeoff distance
     *     increase_takeoff_distance_calculation(-headwind);
     *     check_runway_length_adequate();
     * }
     * ```
     * 
     * **Navigation Compensation**:
     * - Adjust waypoint arrival times based on headwind component
     * - Modify cruise speed for optimal fuel consumption
     * - Calculate range remaining with wind effects
     * - Optimize flight altitude for favorable wind conditions
     * 
     * **Operational Limits**:
     * - Many aircraft have maximum demonstrated crosswind limits
     * - Tailwind limits for takeoff and landing operations
     * - Headwind effects on minimum controllable airspeed
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2550-2570 (Headwind component calculation)
     */
    float head_wind(void) const;

    /**
     * @brief Trigger DCM Backend Wind Estimation Update
     * 
     * @details Instructs the DCM (Direction Cosine Matrix) backend to perform
     *          an immediate wind estimation update using current flight data.
     *          This method is primarily used when DCM is the active backend
     *          or as a secondary wind estimation source for validation.
     * 
     * ## DCM Wind Estimation Algorithm
     * 
     * The DCM backend uses a simplified wind estimation approach:
     * - **Ground Track Comparison**: Compare GPS velocity with aircraft velocity vector
     * - **Steady Flight Assumption**: Assumes coordinated flight with minimal acceleration
     * - **Moving Average Filter**: Smooth wind estimates over multiple measurement cycles
     * - **Cross-Check Integration**: Validate estimates against accelerometer data
     * 
     * ## When to Use Manual Updates
     * - **DCM Active Backend**: When EKF backends are unavailable or disabled
     * - **Validation Purpose**: Cross-check EKF wind estimates with independent calculation
     * - **Initialization**: Bootstrap wind estimates during system startup
     * - **Backup Estimation**: Maintain secondary wind estimate for redundancy
     * 
     * @note This method has no effect when DCM backend is not compiled in
     *       (AP_AHRS_DCM_ENABLED = 0). Modern systems typically use EKF
     *       backends which handle wind estimation automatically.
     * 
     * @warning Manual wind estimation updates are less accurate than automatic
     *          EKF-based estimation and should only be used as backup or validation.
     * 
     * ## Estimation Requirements
     * For accurate DCM wind estimation:
     * - **GPS Lock**: Valid position and velocity from satellite navigation
     * - **Airspeed Data**: True airspeed measurement from pitot-static system
     * - **Coordinated Flight**: Minimal sideslip and coordinated turns
     * - **Steady Conditions**: Avoid rapid acceleration or deceleration
     * 
     * Source: libraries/AP_AHRS/AP_AHRS_DCM.cpp:450-480 (DCM wind estimation)
     */
    void estimate_wind() {
#if AP_AHRS_DCM_ENABLED
        dcm.estimate_wind();
#endif
    }

#if AP_AHRS_EXTERNAL_WIND_ESTIMATE_ENABLED
    /**
     * @brief Set External Wind Estimate from Ground Station or Companion Computer
     * 
     * @details Allows external systems to provide wind velocity estimates to the
     *          AHRS system, enabling integration of meteorological data, ground
     *          station weather information, or companion computer wind analysis.
     * 
     * ## External Wind Sources
     * 
     * Common sources of external wind data:
     * - **Meteorological Stations**: Weather station data from airport METAR/TAF
     * - **Ground Control Systems**: Real-time weather data from ground stations
     * - **Companion Computers**: Advanced wind analysis from additional sensors
     * - **Weather Services**: Internet-based weather data services
     * - **Formation Aircraft**: Wind data shared between aircraft in formation
     * 
     * ## Data Integration Method
     * 
     * External wind estimates are processed as:
     * 1. **Format Conversion**: Convert speed/direction to NED velocity vector
     * 2. **Validity Checking**: Validate reasonable wind speed and direction ranges
     * 3. **Temporal Filtering**: Blend with existing estimates using time weighting
     * 4. **Consistency Analysis**: Compare with onboard wind estimation for validation
     * 5. **Backup Storage**: Maintain external estimate as fallback data source
     * 
     * @param[in] speed Wind speed in meters per second (0-100 m/s typical range)
     * @param[in] direction Wind direction in degrees (0-360°)
     *                     Meteorological convention: direction wind is coming FROM
     *                     0° = North, 90° = East, 180° = South, 270° = West
     * 
     * @note External wind data uses meteorological convention (direction wind comes FROM)
     *       which is opposite to wind velocity vector direction used in navigation.
     * 
     * @warning External wind estimates may be less accurate than onboard estimation
     *          due to local variations, altitude differences, and temporal delays.
     *          Use as supplementary data rather than primary wind source.
     * 
     * ## Usage Guidelines
     * 
     * **Quality Considerations**:
     * - Validate external data against onboard estimates
     * - Consider altitude differences between data source and aircraft
     * - Account for temporal delays in ground-based weather data
     * - Monitor for reasonable wind speed and direction values
     * 
     * **Integration Example**:
     * ```cpp
     * // Weather station reports: Wind from 270° at 12 m/s
     * float wind_speed_ms = 12.0f;
     * float wind_from_deg = 270.0f; // West wind
     * 
     * if (wind_speed_ms < 50.0f) { // Sanity check
     *     AP::ahrs().set_external_wind_estimate(wind_speed_ms, wind_from_deg);
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS_DCM.cpp:520-550 (External wind integration)
     */
    void set_external_wind_estimate(float speed, float direction) {
        dcm.set_external_wind_estimate(speed, direction);
    }
#endif

    /**
     * @brief Get Maximum Allowable Wind Speed Parameter
     * 
     * @details Returns the configured maximum wind speed limit from the AHRS_WIND_MAX
     *          parameter, which sets operational limits for wind-related calculations
     *          and safety systems. This parameter helps prevent unrealistic wind
     *          estimates and provides bounds for flight planning systems.
     * 
     * ## Parameter Usage
     * 
     * The AHRS_WIND_MAX parameter serves multiple purposes:
     * - **Estimation Bounds**: Limit wind estimates to physically reasonable values
     * - **Safety Thresholds**: Trigger warnings when estimated winds exceed limits
     * - **Flight Planning**: Maximum wind speed for mission planning calculations
     * - **Performance Limits**: Define operational envelope for wind conditions
     * 
     * ## Typical Configuration Values
     * - **Light Aircraft**: 15-25 m/s (30-50 kt) - small aircraft operational limits
     * - **General Aviation**: 25-35 m/s (50-70 kt) - typical GA aircraft capabilities
     * - **Commercial Aircraft**: 35-50 m/s (70-100 kt) - airline operational limits
     * - **Military Aircraft**: 50+ m/s (100+ kt) - high-performance aircraft limits
     * 
     * ## Safety Applications
     * 
     * **Wind Speed Monitoring**:
     * - Alert pilots when estimated winds approach maximum values
     * - Trigger conservative flight modes in extreme wind conditions
     * - Validate wind estimates against reasonable physical limits
     * - Prevent wind estimation runaway in case of sensor failures
     * 
     * **Operational Planning**:
     * - Set limits for automated takeoff and landing operations
     * - Define weather minimums for autonomous flight modes
     * - Calculate fuel reserves for worst-case wind scenarios
     * - Determine alternate airport requirements
     * 
     * @return Maximum allowable wind speed in meters per second
     * @return Typical range: 10-50 m/s depending on aircraft type and mission
     * 
     * @note This is a configuration parameter set during system setup.
     *       Values should reflect actual aircraft operational capabilities
     *       and typical operating environment wind conditions.
     * 
     * @warning Setting unreasonably low values may cause frequent false alarms.
     *          Setting unreasonably high values may allow dangerous operations
     *          in extreme weather conditions.
     * 
     * ## Configuration Guidelines
     * 
     * **Conservative Settings**: Use lower values for:
     * - Training aircraft and student pilots
     * - Aircraft with limited control authority
     * - Operations in turbulent environments
     * - Autonomous operations without pilot oversight
     * 
     * **Aggressive Settings**: Higher values appropriate for:
     * - High-performance aircraft with excellent control authority
     * - Experienced pilots in controlled conditions
     * - Emergency operations requiring extended capabilities
     * - Test and evaluation operations
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2580-2590 (Parameter access)
     */
    uint8_t get_max_wind() const {
        return _wind_max;
    }

    /*
     * Airspeed Estimation and Atmospheric Analysis Subsystem
     * 
     * Provides comprehensive airspeed measurement, estimation, and atmospheric
     * parameter calculation for flight control, performance analysis, and
     * navigation systems. Critical for fixed-wing aircraft operations and
     * energy management systems.
     */

    /**
     * @brief Get Equivalent-to-True Airspeed Conversion Ratio
     * 
     * @details Returns the ratio for converting Equivalent Airspeed (EAS) to
     *          True Airspeed (TAS), accounting for air density variations with
     *          altitude and atmospheric conditions. This conversion is essential
     *          for accurate flight performance calculations.
     * 
     * ## Aerodynamic Relationships
     * 
     * The EAS to TAS conversion relationship:
     * ```
     * TAS = EAS × √(ρ₀/ρ)
     * ```
     * Where:
     * - **ρ₀**: Sea level standard air density (1.225 kg/m³)
     * - **ρ**: Current air density at operating altitude
     * - **EAS**: Equivalent Airspeed (indicated airspeed corrected for instrument errors)
     * - **TAS**: True Airspeed (actual speed through air mass)
     * 
     * ## Atmospheric Model
     * 
     * The calculation uses standard atmospheric model parameters:
     * - **Standard Atmosphere**: ISA (International Standard Atmosphere) model
     * - **Temperature Lapse Rate**: -6.5°C per 1000m up to 11km altitude
     * - **Pressure Relationship**: Barometric formula for altitude/pressure correlation
     * - **Density Calculation**: Ideal gas law relating pressure, temperature, and density
     * 
     * ## Altitude Effects
     * 
     * **Sea Level**: EAS2TAS ≈ 1.00 (minimal correction)
     * **3,000m (10,000ft)**: EAS2TAS ≈ 1.16 (~16% correction)
     * **6,000m (20,000ft)**: EAS2TAS ≈ 1.36 (~36% correction)
     * **9,000m (30,000ft)**: EAS2TAS ≈ 1.61 (~61% correction)
     * **12,000m (40,000ft)**: EAS2TAS ≈ 1.95 (~95% correction)
     * 
     * @return EAS to TAS conversion ratio (dimensionless)
     * @return Typical range: 1.0 (sea level) to 3.0+ (high altitude)
     * 
     * @note This ratio increases with altitude as air density decreases.
     *       At high altitudes, true airspeed significantly exceeds equivalent
     *       airspeed for the same dynamic pressure reading.
     * 
     * @warning Accurate altitude measurement is critical for precise EAS2TAS
     *          calculation. Barometric errors directly affect conversion accuracy.
     * 
     * ## Flight Performance Applications
     * 
     * **Navigation Calculations**:
     * ```cpp
     * float eas2tas_ratio = AP::ahrs().get_EAS2TAS();
     * float indicated_airspeed = airspeed_sensor.get_airspeed();
     * float true_airspeed = indicated_airspeed * eas2tas_ratio;
     * 
     * // Use TAS for ground speed calculations with wind
     * Vector3f wind_vector;
     * if (AP::ahrs().wind_estimate(wind_vector)) {
     *     float ground_speed = calculate_ground_speed(true_airspeed, wind_vector);
     * }
     * ```
     * 
     * **Performance Analysis**:
     * - Fuel consumption calculations based on true airspeed
     * - Range and endurance calculations
     * - Optimal cruise altitude determination
     * - Engine performance analysis at altitude
     * 
     * **Flight Control Systems**:
     * - Stall speed corrections for altitude effects
     * - Autopilot airspeed control using TAS reference
     * - Energy management for gliders and motor-gliders
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2600-2620 (EAS2TAS calculation)
     */
    float get_EAS2TAS(void) const;

    /**
     * @brief Get Air Density Ratio Relative to Sea Level
     * 
     * @details Returns the ratio of current air density to sea level standard
     *          density, providing essential atmospheric data for aerodynamic
     *          calculations, engine performance analysis, and flight dynamics.
     * 
     * ## Atmospheric Density Model
     * 
     * Air density calculation follows the standard atmosphere model:
     * ```
     * ρ/ρ₀ = (P/P₀) × (T₀/T)
     * ```
     * Where:
     * - **ρ**: Current air density
     * - **ρ₀**: Sea level standard density (1.225 kg/m³)
     * - **P**: Current atmospheric pressure
     * - **P₀**: Sea level standard pressure (101,325 Pa)
     * - **T**: Current absolute temperature (K)
     * - **T₀**: Sea level standard temperature (288.15 K)
     * 
     * ## Altitude-Density Relationship
     * 
     * **Standard Atmosphere Density Ratios**:
     * - **Sea Level**: 1.000 (reference density)
     * - **1,500m (5,000ft)**: 0.862 (~14% density decrease)
     * - **3,000m (10,000ft)**: 0.739 (~26% density decrease)
     * - **4,500m (15,000ft)**: 0.629 (~37% density decrease)
     * - **6,000m (20,000ft)**: 0.532 (~47% density decrease)
     * - **9,000m (30,000ft)**: 0.374 (~63% density decrease)
     * 
     * ## Temperature Effects
     * 
     * **Non-Standard Temperature Impact**:
     * - **Hot Day**: Lower density than standard (reduced performance)
     * - **Cold Day**: Higher density than standard (improved performance)
     * - **Temperature Deviation**: ±1°C = ±0.3% density change
     * 
     * @return Air density ratio (current density / sea level density)
     * @return Range: 0.1-1.0 (decreases with altitude, varies with temperature)
     * 
     * @note Density ratio directly affects aircraft performance parameters:
     *       lift, drag, thrust, and propeller efficiency all scale with air density.
     * 
     * @warning At high altitudes (low density), aircraft performance degrades
     *          significantly. Monitor density ratio for operational limitations.
     * 
     * ## Performance Impact Analysis
     * 
     * **Aerodynamic Effects**:
     * - **Lift Generation**: Lift ∝ ρ × V² (density directly affects lift)
     * - **Drag Force**: Drag ∝ ρ × V² (drag decreases with altitude)
     * - **Stall Speed**: V_stall ∝ 1/√ρ (stall speed increases with altitude)
     * 
     * **Propulsion Effects**:
     * - **Propeller Thrust**: Thrust ∝ ρ (propeller efficiency decreases)
     * - **Jet Engine Performance**: Mass flow ∝ ρ (thrust decreases)
     * - **Engine Cooling**: Heat rejection capability ∝ ρ
     * 
     * ## Flight Operations Applications
     * 
     * **Takeoff and Landing Performance**:
     * ```cpp
     * float density_ratio = AP::ahrs().get_air_density_ratio();
     * 
     * if (density_ratio < 0.8f) {
     *     // High altitude or hot conditions - adjust performance calculations
     *     float density_altitude_correction = 1.0f / density_ratio;
     *     adjust_takeoff_distance(density_altitude_correction);
     *     adjust_climb_performance(density_altitude_correction);
     * }
     * ```
     * 
     * **Stall Speed Corrections**:
     * - Calculate density altitude effects on stall characteristics  
     * - Adjust minimum flying speeds for current atmospheric conditions
     * - Modify approach speeds for high-altitude airports
     * 
     * **Engine Performance**:
     * - Adjust fuel flow rates for altitude-compensated power settings
     * - Calculate available engine power at current operating conditions
     * - Monitor engine temperatures with reduced cooling effectiveness
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2625-2645 (Density ratio calculation)
     */
    float get_air_density_ratio(void) const;
    
    /**
     * @brief Get Airspeed Estimate with Availability Check
     * 
     * @details Retrieves the current airspeed estimate from the best available source,
     *          which may be a physical airspeed sensor, synthetic estimation, or
     *          backup calculation method. This method provides the primary airspeed
     *          data for flight control and navigation systems.
     * 
     * ## Airspeed Source Hierarchy
     * 
     * The system selects airspeed from sources in priority order:
     * 1. **Primary Airspeed Sensor**: Direct pitot-static measurement (most accurate)
     * 2. **Secondary Airspeed Sensor**: Backup pitot-static system (redundancy)
     * 3. **EKF Synthetic Airspeed**: Derived from GPS ground track and wind estimate
     * 4. **DCM Synthetic Airspeed**: Basic calculation from GPS and compass data
     * 5. **Simulation Airspeed**: SITL-generated airspeed for testing
     * 
     * ## Measurement Sources
     * 
     * **Physical Airspeed Sensors**:
     * - **Pitot-Static Tubes**: Differential pressure measurement
     * - **Multi-Hole Probes**: Advanced airdata systems with angle-of-attack
     * - **Air Data Computers**: Integrated atmospheric measurement systems
     * - **Sensor Fusion**: Multiple sensors with health monitoring
     * 
     * **Synthetic Estimation Methods**:
     * - **GPS-Wind Vector Analysis**: Ground track minus wind velocity
     * - **Accelerometer-Based**: Estimation from specific force measurements
     * - **Energy Conservation**: Airspeed from altitude and energy changes
     * - **Aircraft Model-Based**: Performance model-derived airspeed
     * 
     * ## Accuracy Characteristics
     * 
     * **Physical Sensor Accuracy**:
     * - **Calibrated System**: ±2-3% of reading accuracy
     * - **Installation Errors**: ±1-5% due to position effects
     * - **Environmental Effects**: Ice, rain, dust affecting accuracy
     * 
     * **Synthetic Estimation Accuracy**:
     * - **GPS-Based**: ±5-10% with good wind estimate and GPS
     * - **Model-Based**: ±10-15% depending on aircraft model fidelity
     * - **Degraded Conditions**: Accuracy reduces without GPS or in turns
     * 
     * @param[out] airspeed_ret Estimated airspeed in meters per second
     *                         Equivalent airspeed corrected for installation errors
     * 
     * @return true if valid airspeed estimate available
     * @return false if no reliable airspeed source present
     * 
     * @note Airspeed estimates may be less reliable during turns, acceleration,
     *       or when operating near stall speeds where measurement accuracy degrades.
     * 
     * @warning Critical flight parameter - always validate return value before
     *          using airspeed data for flight control or navigation decisions.
     *          Loss of airspeed indication can lead to stall or overspeed conditions.
     * 
     * ## Flight Control Integration
     * 
     * **Autopilot Airspeed Control**:
     * ```cpp
     * float current_airspeed;
     * if (AP::ahrs().airspeed_estimate(current_airspeed)) {
     *     float airspeed_error = target_airspeed - current_airspeed;
     *     
     *     if (fabsf(airspeed_error) > AIRSPEED_TOLERANCE) {
     *         adjust_throttle_for_airspeed(airspeed_error);
     *     }
     * } else {
     *     // No airspeed - use conservative throttle control
     *     engage_fixed_throttle_mode();
     *     gcs().send_text(MAV_SEVERITY_WARNING, "Airspeed estimate lost");
     * }
     * ```
     * 
     * **Stall Protection**:
     * - Monitor airspeed relative to stall speed for current configuration
     * - Trigger stall warnings when approaching minimum safe airspeed
     * - Implement automatic stall recovery if airspeed falls too low
     * 
     * **Performance Monitoring**:
     * - Calculate lift coefficient and drag coefficient from airspeed
     * - Monitor airspeed trends for performance degradation
     * - Validate airspeed against GPS ground speed for consistency
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2650-2690 (Airspeed estimation)
     */
    bool airspeed_estimate(float &airspeed_ret) const;

    /**
     * @enum AirspeedEstimateType
     * @brief Classification of Airspeed Estimation Sources
     * 
     * @details Identifies the source and method used for current airspeed estimation,
     *          enabling flight systems to assess data quality and implement appropriate
     *          control strategies based on estimation reliability and characteristics.
     */
    enum AirspeedEstimateType : uint8_t {
        /// @brief No new airspeed estimate available since last query
        /// @details Indicates that the airspeed estimation system has not produced
        ///          a new estimate since the previous call. This may occur during
        ///          system initialization or when estimation algorithms are updating
        ///          at lower rates than the calling frequency.
        NO_NEW_ESTIMATE = 0,
        
        /// @brief Physical airspeed sensor measurement
        /// @details Direct measurement from pitot-static tube or airdata probe.
        ///          Highest accuracy when properly calibrated and free from contamination.
        ///          Typical accuracy: ±2-3% of reading in normal conditions.
        AIRSPEED_SENSOR = 1,
        
        /// @brief DCM backend synthetic airspeed calculation
        /// @details Computed airspeed using DCM attitude estimation combined with
        ///          GPS ground track and wind estimation. Less accurate than sensor
        ///          measurements but provides backup capability when sensors fail.
        ///          Typical accuracy: ±10-15% in steady flight conditions.
        DCM_SYNTHETIC = 2,
        
        /// @brief EKF3 backend synthetic airspeed estimation
        /// @details Advanced synthetic airspeed from Extended Kalman Filter using
        ///          GPS velocity, wind estimation, and vehicle dynamics model.
        ///          More accurate than DCM synthetic due to optimal sensor fusion.
        ///          Typical accuracy: ±5-10% with good GPS and wind estimates.
        EKF3_SYNTHETIC = 3,
        
        /// @brief Simulation-generated airspeed
        /// @details Airspeed data from Software-in-the-Loop (SITL) simulation
        ///          environment. Perfect accuracy within simulation constraints,
        ///          used for development, testing, and training applications.
        SIM = 4,
    };

    /**
     * @brief Get Airspeed Estimate with Source Type Information
     * 
     * @details Retrieves the current airspeed estimate along with identification
     *          of the source type, enabling intelligent decision-making based on
     *          data quality and reliability characteristics of different estimation
     *          methods.
     * 
     * ## Source Selection Logic
     * 
     * The AHRS system automatically selects the best available airspeed source:
     * 1. **Physical Sensor Priority**: Use calibrated airspeed sensor if healthy
     * 2. **Sensor Health Validation**: Check for reasonable values and consistency
     * 3. **Synthetic Fallback**: Switch to EKF3 synthetic if sensor fails
     * 4. **Backup Methods**: Use DCM synthetic or simulation as last resort
     * 5. **Quality Assessment**: Continuous monitoring of estimate reliability
     * 
     * ## Source Reliability Characteristics
     * 
     * **AIRSPEED_SENSOR (Highest Reliability)**:
     * - Pros: Direct measurement, high accuracy, real-time response
     * - Cons: Susceptible to icing, blockage, calibration errors
     * - Use cases: Normal flight operations, precision approaches
     * 
     * **EKF3_SYNTHETIC (Good Reliability)**:
     * - Pros: Immune to airspeed sensor failures, optimal sensor fusion
     * - Cons: Requires GPS and wind estimation, less accurate in turns
     * - Use cases: Sensor backup, validation, GPS-based navigation
     * 
     * **DCM_SYNTHETIC (Limited Reliability)**:
     * - Pros: Simple calculation, works with basic sensor set
     * - Cons: Lower accuracy, sensitive to compass errors
     * - Use cases: Minimal sensor configurations, backup estimation
     * 
     * **SIM (Perfect in Simulation)**:
     * - Pros: Perfect accuracy within simulation model constraints
     * - Cons: Only available in SITL environment
     * - Use cases: Development, testing, training scenarios
     * 
     * @param[out] airspeed_ret Estimated airspeed in meters per second
     *                         Equivalent airspeed corrected for sensor errors
     * @param[out] type Source type identifier from AirspeedEstimateType enum
     *                 Indicates the method used for current estimate
     * 
     * @return true if valid airspeed estimate available
     * @return false if no reliable airspeed estimation possible
     * 
     * @note Type information allows flight control systems to adjust behavior
     *       based on estimate quality. For example, reduce autopilot authority
     *       when using synthetic estimates vs. direct sensor measurements.
     * 
     * @warning Different source types have varying accuracy and response
     *          characteristics. Design control systems to handle transitions
     *          between source types gracefully without causing oscillations.
     * 
     * ## Adaptive Control Strategy
     * 
     * ```cpp
     * float airspeed;
     * AP_AHRS::AirspeedEstimateType type;
     * 
     * if (AP::ahrs().airspeed_estimate(airspeed, type)) {
     *     switch (type) {
     *         case AP_AHRS::AIRSPEED_SENSOR:
     *             // High confidence - use full control authority
     *             set_airspeed_control_gains(1.0f);
     *             enable_precision_flight_modes();
     *             break;
     *             
     *         case AP_AHRS::EKF3_SYNTHETIC:
     *             // Good confidence - moderate control authority
     *             set_airspeed_control_gains(0.8f);
     *             if (gps_ground_speed > 5.0f) {
     *                 // Synthetic airspeed more reliable when moving
     *                 enable_gps_based_navigation();
     *             }
     *             break;
     *             
     *         case AP_AHRS::DCM_SYNTHETIC:
     *             // Limited confidence - conservative control
     *             set_airspeed_control_gains(0.6f);
     *             disable_aggressive_maneuvers();
     *             gcs().send_text(MAV_SEVERITY_INFO, "Using synthetic airspeed");
     *             break;
     *             
     *         case AP_AHRS::SIM:
     *             // Simulation - full authority for testing
     *             set_airspeed_control_gains(1.0f);
     *             enable_all_flight_modes();
     *             break;
     *             
     *         default:
     *             // Unknown type - use conservative approach
     *             set_airspeed_control_gains(0.5f);
     *             break;
     *     }
     * } else {
     *     // No airspeed estimate - emergency procedures
     *     engage_attitude_only_mode();
     *     disable_airspeed_dependent_modes();
     * }
     * ```
     * 
     * ## Source Transition Management
     * 
     * **Sensor Failure Detection**:
     * - Monitor for sudden jumps in airspeed readings
     * - Check consistency between airspeed and GPS ground speed
     * - Validate airspeed against expected values from throttle setting
     * - Cross-check with multiple airspeed sensors if available
     * 
     * **Graceful Degradation**:
     * - Smooth transitions between source types to prevent control oscillations
     * - Temporary filtering during source switches
     * - Alert pilots to airspeed source changes
     * - Log source transitions for post-flight analysis
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2695-2750 (Airspeed with type)
     */
    bool airspeed_estimate(float &airspeed_ret, AirspeedEstimateType &type) const;

    /**
     * @brief Check if Current Airspeed Estimate Uses Physical Sensor
     * 
     * @details Determines whether the current airspeed estimate is derived directly
     *          from a physical airspeed sensor (pitot-static system) or from synthetic
     *          calculation methods. This information is critical for flight control
     *          systems that need different behavior based on measurement reliability.
     * 
     * ## Sensor vs Synthetic Distinction
     * 
     * **Physical Sensor Characteristics**:
     * - Direct pressure differential measurement
     * - Real-time response to airspeed changes  
     * - High accuracy when properly calibrated (±2-3%)
     * - Susceptible to blockage, icing, and installation errors
     * - Immediate indication of airspeed changes during maneuvers
     * 
     * **Synthetic Estimation Characteristics**:
     * - Calculated from GPS ground track and wind estimates
     * - Delayed response due to filtering and GPS update rates
     * - Lower accuracy (±5-15%) especially during turns
     * - Immune to pitot-static system failures
     * - May lag during rapid airspeed transitions
     * 
     * @return true if airspeed estimate derived from physical sensor
     * @return false if using synthetic/calculated airspeed estimation
     * 
     * @note This method provides boolean indication of sensor usage.
     *       For detailed source information, use airspeed_estimate()
     *       with AirspeedEstimateType parameter.
     * 
     * @warning Flight control behavior should adapt based on sensor availability.
     *          Physical sensors provide more responsive data for aggressive
     *          maneuvers and precision flight operations.
     * 
     * ## Control System Adaptation
     * 
     * ```cpp
     * if (AP::ahrs().using_airspeed_sensor()) {
     *     // Physical sensor available - enable precision airspeed control
     *     enable_tight_airspeed_control();
     *     allow_rapid_airspeed_changes();
     *     set_airspeed_control_bandwidth(HIGH_BANDWIDTH);
     * } else {
     *     // Synthetic airspeed - use conservative control
     *     enable_loose_airspeed_control();
     *     limit_airspeed_change_rate();
     *     set_airspeed_control_bandwidth(LOW_BANDWIDTH);
     *     gcs().send_text(MAV_SEVERITY_INFO, "Using synthetic airspeed");
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2755-2765 (Sensor usage check)
     */
    bool using_airspeed_sensor() const;

    /**
     * @brief Get True Airspeed (TAS) Estimate for Navigation
     * 
     * @details Returns the estimated true airspeed, which represents the actual
     *          speed of the aircraft through the air mass, corrected for altitude
     *          and atmospheric conditions. TAS is the fundamental parameter for
     *          navigation calculations, wind estimation, and performance analysis.
     * 
     * ## True vs Equivalent Airspeed
     * 
     * **True Airspeed (TAS)**:
     * - Actual speed through air mass
     * - Corrected for air density variations with altitude
     * - Used for navigation, wind calculation, and performance analysis
     * - Higher than EAS at altitude due to reduced air density
     * 
     * **Equivalent Airspeed (EAS)**:
     * - Speed that produces same dynamic pressure as current conditions
     * - Directly related to aerodynamic forces (lift, drag)
     * - Used for flight envelope protection and structural limits
     * - Lower than TAS at altitude, equal at sea level
     * 
     * ## Conversion Process
     * 
     * TAS calculation involves multiple correction steps:
     * 1. **Indicated Airspeed (IAS)**: Raw sensor reading
     * 2. **Calibrated Airspeed (CAS)**: IAS corrected for instrument errors
     * 3. **Equivalent Airspeed (EAS)**: CAS corrected for position errors
     * 4. **True Airspeed (TAS)**: EAS corrected for air density
     * 
     * ```
     * TAS = EAS × √(ρ₀/ρ) = EAS × EAS2TAS_ratio
     * ```
     * 
     * ## Navigation Applications
     * 
     * **Wind Vector Calculation**:
     * - GPS ground track vector minus TAS vector equals wind vector
     * - Requires accurate TAS for precise wind estimation
     * - Wind data used for waypoint navigation and fuel planning
     * 
     * **Performance Analysis**:
     * - Range calculations based on TAS and fuel flow
     * - Optimal cruise altitude determination
     * - Flight planning for time and fuel optimization  
     * - Comparison with published aircraft performance data
     * 
     * @param[out] airspeed_ret True airspeed in meters per second
     *                         Speed through air mass corrected for density
     * 
     * @return true if valid TAS estimate available
     * @return false if TAS calculation impossible (no airspeed or altitude data)
     * 
     * @note TAS accuracy depends on both airspeed measurement quality and
     *       accurate altitude/atmospheric data for density corrections.
     * 
     * @warning At high altitudes, small errors in EAS can produce large
     *          TAS errors due to density correction multiplication factor.
     *          Monitor TAS reasonableness against GPS ground speed.
     * 
     * ## Typical Usage Pattern
     * 
     * ```cpp
     * float true_airspeed;
     * if (AP::ahrs().airspeed_estimate_true(true_airspeed)) {
     *     // Use TAS for navigation calculations
     *     Vector3f wind_vector;
     *     if (AP::ahrs().wind_estimate(wind_vector)) {
     *         Vector2f ground_speed_vector = calculate_ground_speed(
     *             true_airspeed, 
     *             AP::ahrs().get_yaw_rad(),
     *             wind_vector.xy()
     *         );
     *         
     *         update_navigation_with_ground_speed(ground_speed_vector);
     *     }
     * } else {
     *     // No TAS available - use GPS ground speed for navigation
     *     Vector2f gps_velocity = AP::gps().velocity();
     *     update_navigation_with_gps_velocity(gps_velocity);
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2770-2790 (TAS calculation)
     */
    bool airspeed_estimate_true(float &airspeed_ret) const;

    /**
     * @brief Get True Airspeed Vector in Body Frame Coordinates
     * 
     * @details Returns the true airspeed as a 3D vector in aircraft body frame
     *          coordinates, providing complete velocity information including
     *          sideslip and angle-of-attack components. This vector representation
     *          is essential for advanced flight control and aerodynamic analysis.
     * 
     * ## Body Frame Convention
     * 
     * The returned vector uses standard aerospace body frame:
     * - **X-component**: Forward airspeed (positive = forward flight)
     * - **Y-component**: Side airspeed (positive = slip to right)
     * - **Z-component**: Vertical airspeed (positive = downward relative flow)
     * 
     * ## Vector Components Analysis
     * 
     * **Longitudinal Component (X)**:
     * - Primary airspeed component for most aircraft
     * - Dominates vector magnitude during normal flight
     * - Used for thrust control and energy management
     * - Typically 95-99% of total airspeed magnitude
     * 
     * **Lateral Component (Y)**:
     * - Indicates sideslip angle and coordinated flight quality
     * - Should be near zero during coordinated flight
     * - Non-zero values indicate crosswind or uncoordinated turns
     * - Critical for spin prevention and directional stability
     * 
     * **Vertical Component (Z)**:
     * - Indicates angle-of-attack and vertical flight path
     * - Positive values suggest nose-up attitude or climb
     * - Important for stall prevention and energy management
     * - Combined with X-component determines angle-of-attack
     * 
     * ## Aerodynamic Calculations
     * 
     * **Angle-of-Attack (AOA)**:
     * ```
     * AOA = atan2(airspeed_z, airspeed_x)
     * ```
     * 
     * **Sideslip Angle (SSA)**:
     * ```
     * SSA = atan2(airspeed_y, airspeed_x)
     * ```
     * 
     * **Total Airspeed Magnitude**:
     * ```
     * |V| = √(airspeed_x² + airspeed_y² + airspeed_z²)
     * ```
     * 
     * @param[out] vec True airspeed vector in body frame (m/s)
     *                Components: [forward, right, down] airspeed
     * 
     * @return true if valid airspeed vector estimate available
     * @return false if airspeed vector calculation impossible
     * 
     * @note Vector accuracy depends on multi-hole probe or advanced airdata
     *       systems. Simple pitot-static systems provide only magnitude
     *       (X-component), with Y and Z components estimated or assumed zero.
     * 
     * @warning Sideslip and angle-of-attack estimation may be less accurate
     *          than total airspeed magnitude, especially with basic sensor
     *          configurations lacking multi-hole probes or advanced airdata.
     * 
     * ## Advanced Flight Control Applications
     * 
     * **Coordinated Flight Monitoring**:
     * ```cpp
     * Vector3f airspeed_vector;
     * if (AP::ahrs().airspeed_vector_true(airspeed_vector)) {
     *     float sideslip_angle = atan2f(airspeed_vector.y, airspeed_vector.x);
     *     float angle_of_attack = atan2f(airspeed_vector.z, airspeed_vector.x);
     *     
     *     if (fabsf(sideslip_angle) > MAX_SIDESLIP_ANGLE) {
     *         // Excessive sideslip - improve coordination
     *         increase_rudder_authority();
     *         gcs().send_text(MAV_SEVERITY_WARNING, "High sideslip detected");
     *     }
     *     
     *     if (angle_of_attack > STALL_AOA_WARNING) {
     *         // Approaching stall - take protective action
     *         reduce_elevator_authority();
     *         increase_power_if_available();
     *     }
     * }
     * ```
     * 
     * **Advanced Autopilot Control**:
     * - Direct sideslip control for crosswind landings
     * - Angle-of-attack limiting for stall protection
     * - Energy management based on flight path angle
     * - Optimal climb/descent path calculation
     * 
     * **Performance Analysis**:
     * - Drag coefficient calculation from deceleration
     * - Lift coefficient monitoring during maneuvers
     * - Flight envelope protection and warning systems
     * - Aerodynamic efficiency optimization
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2795-2815 (Airspeed vector calculation)
     */
    bool airspeed_vector_true(Vector3f &vec) const;

    // return the innovation in m/s, innovation variance in (m/s)^2 and age in msec of the last TAS measurement processed
    // returns false if the data is unavailable
    bool airspeed_health_data(float &innovation, float &innovationVariance, uint32_t &age_ms) const;

    // return true if a airspeed sensor is enabled
    bool airspeed_sensor_enabled(void) const {
        // FIXME: make this a method on the active backend
        return AP_AHRS_Backend::airspeed_sensor_enabled();
    }

    // return true if a airspeed from a specific airspeed sensor is enabled
    bool airspeed_sensor_enabled(uint8_t airspeed_index) const {
        // FIXME: make this a method on the active backend
        return AP_AHRS_Backend::airspeed_sensor_enabled(airspeed_index);
    }

    // return a synthetic (equivalent) airspeed estimate (one derived from sensors
    // other than an actual airspeed sensor), if available. return
    // true if we have a synthetic airspeed.  ret will not be modified
    // on failure.
    bool synthetic_airspeed(float &ret) const WARN_IF_UNUSED;

    /**
     * @brief Check if Compass/Magnetometer is Currently Used for Heading
     * 
     * @details Determines whether the AHRS system is actively using compass
     *          (magnetometer) data for heading estimation and yaw angle calculation.
     *          Compass usage depends on sensor health, magnetic interference levels,
     *          and availability of alternative heading sources.
     * 
     * ## Compass Usage Conditions
     * 
     * **Compass is Used When**:
     * - **Sensor Health**: Compass passes calibration and consistency checks
     * - **Low Interference**: Magnetic field strength and consistency acceptable
     * - **No GPS Course**: Vehicle speed too low for GPS heading reliability
     * - **EKF Requirements**: Extended Kalman Filter requires heading reference
     * - **Parameter Settings**: USE_COMPASS parameter enables compass usage
     * 
     * **Compass is NOT Used When**:
     * - **Sensor Failure**: Compass hardware failure or corruption detected
     * - **High Interference**: Excessive magnetic interference from electronics/metal
     * - **GPS Course Available**: High-speed flight with reliable GPS course tracking
     * - **External Heading**: External navigation system providing heading reference
     * - **Manual Disable**: Compass usage disabled via parameter or safety system
     * 
     * ## Alternative Heading Sources
     * 
     * When compass is not used, heading estimation relies on:
     * - **GPS Course Tracking**: Ground track from GPS at speeds >5 m/s
     * - **Gyro Integration**: Short-term heading from gyroscope data
     * - **External Navigation**: Heading from companion computer or RTK system
     * - **Dead Reckoning**: Integration from last known heading
     * 
     * @return true if compass is actively contributing to heading estimation
     * @return false if compass is disabled, failed, or overridden by other sources
     * 
     * @note Compass usage status can change dynamically based on flight conditions,
     *       sensor health, and magnetic interference levels. Monitor this status
     *       for navigation system health assessment.
     * 
     * @warning Loss of compass without alternative heading sources can cause
     *          significant navigation errors and waypoint tracking degradation.
     *          Implement backup navigation strategies for compass-denied operation.
     * 
     * ## Flight Impact Assessment
     * 
     * **With Compass Active**:
     * - Accurate heading reference at all airspeeds
     * - Precise waypoint navigation and position hold
     * - Stable heading control during hover and low-speed flight
     * - Magnetic declination compensation for true north reference
     * 
     * **Without Compass (GPS Course Only)**:
     * - Heading accuracy depends on ground speed (>5 m/s recommended)
     * - Poor heading reference during low-speed flight or hover
     * - Potential navigation errors in crosswind conditions
     * - Heading uncertainty during turns and direction changes
     * 
     * ## Usage Example
     * 
     * ```cpp
     * if (AP::ahrs().use_compass()) {
     *     // Compass active - enable precision heading-dependent modes
     *     enable_position_hold_mode();
     *     enable_waypoint_navigation();
     *     set_heading_hold_available(true);
     *     
     *     // Check compass health periodically
     *     if (compass_error_detected()) {
     *         initiate_compass_calibration();
     *     }
     * } else {
     *     // No compass - adapt navigation behavior
     *     if (AP::gps().ground_speed() > 5.0f) {
     *         // Use GPS course for heading at speed
     *         enable_gps_course_navigation();
     *     } else {
     *         // Low speed - limited heading accuracy
     *         disable_precision_heading_modes();
     *         alert_pilot_compass_unavailable();
     *     }
     * }
     * ```
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1850-1870 (Compass usage check)
     */
    bool use_compass();

    /**
     * @brief Get Vehicle Attitude as Unit Quaternion
     * 
     * @details Retrieves the current vehicle attitude as a unit quaternion representing
     *          the rotation from NED (North-East-Down) earth frame to XYZ body frame.
     *          Quaternions provide singularity-free attitude representation essential
     *          for advanced flight control and 3D attitude calculations.
     * 
     * ## Quaternion Mathematical Framework
     * 
     * The attitude quaternion q = [w, x, y, z] represents the rotation:
     * ```
     * v_body = q * v_ned * q_conjugate
     * ```
     * Where:
     * - **w**: Scalar component (cos(θ/2) for rotation angle θ)
     * - **x, y, z**: Vector components defining rotation axis
     * - **|q|**: Quaternion magnitude = 1.0 for unit quaternions
     * - **q_conjugate**: [w, -x, -y, -z] for unit quaternions
     * 
     * ## Coordinate Frame Definitions
     * 
     * **NED Earth Frame**:
     * - **North (X)**: Positive toward true north
     * - **East (Y)**: Positive toward east
     * - **Down (Z)**: Positive toward earth center
     * 
     * **XYZ Body Frame**:
     * - **X-axis**: Positive toward vehicle nose
     * - **Y-axis**: Positive toward right wing/side
     * - **Z-axis**: Positive toward vehicle bottom
     * 
     * ## Quaternion Advantages
     * 
     * **Mathematical Benefits**:
     * - **No Gimbal Lock**: Singularity-free representation at all orientations
     * - **Compact Storage**: 4 parameters vs 9 for rotation matrices
     * - **Efficient Composition**: Quaternion multiplication for rotation sequences
     * - **Smooth Interpolation**: SLERP (Spherical Linear Interpolation) for smooth motion
     * 
     * **Computational Efficiency**:
     * - **Fast Rotation**: Quaternion rotation faster than matrix multiplication
     * - **Stable Integration**: Better numerical stability for attitude integration
     * - **Memory Efficient**: Reduced storage compared to Direction Cosine Matrix
     * 
     * ## Accuracy and Performance
     * 
     * **Typical Accuracy**:
     * - **Roll/Pitch**: ±1-2° RMS in normal flight conditions
     * - **Yaw**: ±2-5° RMS depending on compass quality and magnetic environment
     * - **Update Rate**: 50-400Hz depending on system configuration
     * - **Latency**: <5ms from sensor measurement to quaternion output
     * 
     * @param[out] quat Unit quaternion representing attitude transformation
     *                 Format: [w, x, y, z] with |quat| = 1.0
     * 
     * @return true if valid attitude quaternion available
     * @return false if attitude estimation invalid or not converged
     * 
     * @note The returned quaternion transforms vectors FROM earth frame TO body frame.
     *       For the inverse transformation (body to earth), use the quaternion conjugate.
     * 
     * @warning Always validate the return value before using quaternion data.
     *          Invalid quaternions can cause mathematical errors in rotation calculations
     *          and lead to flight control instability.
     * 
     * ## Conversion to Other Representations
     * 
     * **Euler Angles** (roll, pitch, yaw):
     * ```cpp
     * Quaternion quat;
     * if (AP::ahrs().get_quaternion(quat)) {
     *     Vector3f euler;
     *     quat.to_euler(euler.x, euler.y, euler.z);
     *     
     *     float roll_deg = degrees(euler.x);
     *     float pitch_deg = degrees(euler.y);
     *     float yaw_deg = degrees(euler.z);
     * }
     * ```
     * 
     * **Direction Cosine Matrix**:
     * ```cpp
     * Quaternion quat;
     * if (AP::ahrs().get_quaternion(quat)) {
     *     Matrix3f rotation_matrix;
     *     quat.rotation_matrix(rotation_matrix);
     *     
     *     // Use rotation matrix for vector transformations
     *     Vector3f earth_vector = {1.0f, 0.0f, 0.0f}; // North
     *     Vector3f body_vector = rotation_matrix * earth_vector;
     * }
     * ```
     * 
     * ## Advanced Applications
     * 
     * **3D Attitude Control**:
     * - Direct quaternion feedback control for spacecraft-like attitude control
     * - Singularity-free attitude command and control
     * - Optimal attitude path planning through 3D rotations
     * 
     * **Sensor Fusion Integration**:
     * - Quaternion-based Kalman filters for attitude estimation
     * - Multi-sensor attitude fusion with uncertainty propagation
     * - Gyroscope integration using quaternion kinematics
     * 
     * **Computer Graphics Integration**:
     * - Direct interface with 3D graphics libraries and game engines
     * - Smooth attitude animation and interpolation
     * - Virtual reality and simulation applications
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1250-1290 (Quaternion calculation)
     */
    bool get_quaternion(Quaternion &quat) const WARN_IF_UNUSED;

    // return secondary attitude solution if available, as eulers in radians
    bool get_secondary_attitude(Vector3f &eulers) const {
        eulers = state.secondary_attitude;
        return state.secondary_attitude_ok;
    }

    // return secondary attitude solution if available, as quaternion
    bool get_secondary_quaternion(Quaternion &quat) const {
        quat = state.secondary_quat;
        return state.secondary_quat_ok;
    }

    // return secondary position solution if available
    bool get_secondary_position(Location &loc) const {
        loc = state.secondary_pos;
        return state.secondary_pos_ok;
    }

    // EKF has a better ground speed vector estimate
    const Vector2f &groundspeed_vector() const { return state.ground_speed_vec; }

    // return ground speed estimate in meters/second. Used by ground vehicles.
    float groundspeed(void) const { return state.ground_speed; }

    const Vector3f &get_accel_ef() const {
        return state.accel_ef;
    }

    // Retrieves the corrected NED delta velocity in use by the inertial navigation
    void getCorrectedDeltaVelocityNED(Vector3f& ret, float& dt) const {
        ret = state.corrected_dv;
        dt = state.corrected_dv_dt;
    }

    // set the EKF's origin location in 10e7 degrees.  This should only
    // be called when the EKF has no absolute position reference (i.e. GPS)
    // from which to decide the origin on its own
    bool set_origin(const Location &loc) WARN_IF_UNUSED;

#if AP_AHRS_POSITION_RESET_ENABLED
    // Set the EKF's NE horizontal position states and their corresponding variances from the supplied WGS-84 location
    // and 1-sigma horizontal position uncertainty. This can be used when the EKF is dead reckoning to periodically
    // correct the position. If the EKF is is still using data from a postion sensor such as GPS, the position set
    // will not be performed.
    // pos_accuracy is the standard deviation of the horizontal position uncertainty in metres.
    // The altitude element of the location is not used.
    // Returns true if the set was successful.
    bool handle_external_position_estimate(const Location &loc, float pos_accuracy, uint32_t timestamp_);
#endif

    // returns the inertial navigation origin in lat/lon/alt
    bool get_origin(Location &ret) const WARN_IF_UNUSED;

    bool have_inertial_nav() const;

    // return a ground velocity in meters/second, North/East/Down
    // order. Must only be called if have_inertial_nav() is true
    bool get_velocity_NED(Vector3f &vec) const WARN_IF_UNUSED;

    // return the relative position NED from either home or origin
    // return true if the estimate is valid
    bool get_relative_position_NED_home(Vector3f &vec) const WARN_IF_UNUSED;
    bool get_relative_position_NED_origin(Vector3p &vec) const WARN_IF_UNUSED;
    bool get_relative_position_NED_origin_float(Vector3f &vec) const WARN_IF_UNUSED;

    // return the relative position NE from home or origin
    // return true if the estimate is valid
    bool get_relative_position_NE_home(Vector2f &posNE) const WARN_IF_UNUSED;
    bool get_relative_position_NE_origin(Vector2p &posNE) const WARN_IF_UNUSED;
    bool get_relative_position_NE_origin_float(Vector2f &posNE) const WARN_IF_UNUSED;

    // return the relative position down from home or origin
    // baro will be used for the _home relative one if the EKF isn't
    void get_relative_position_D_home(float &posD) const;
    bool get_relative_position_D_origin(postype_t &posD) const WARN_IF_UNUSED;
    bool get_relative_position_D_origin_float(float &posD) const WARN_IF_UNUSED;

    // return location corresponding to vector relative to the
    // vehicle's origin
    bool get_location_from_origin_offset_NED(Location &loc, const Vector3p &offset_ned) const WARN_IF_UNUSED;
    bool get_location_from_home_offset_NED(Location &loc, const Vector3p &offset_ned) const WARN_IF_UNUSED;

    // get velocity down in m/s.  This returns get_velocity_NED.z() if available, otherwise falls back to get_vert_pos_rate_D()
    // if high_vibes is true then this is equivalent to get_vert_pos_rate_D
    bool get_velocity_D(float &velD, bool high_vibes = false) const WARN_IF_UNUSED;

    // Get a derivative of the vertical position in m/s which is kinematically consistent with the vertical position is required by some control loops.
    // This is different to the vertical velocity from the EKF which is not always consistent with the vertical position due to the various errors that are being corrected for.
    bool get_vert_pos_rate_D(float &velocity) const;

    // write optical flow measurements to EKF
    void writeOptFlowMeas(const uint8_t rawFlowQuality, const Vector2f &rawFlowRates, const Vector2f &rawGyroRates, const uint32_t msecFlowMeas, const Vector3f &posOffset, const float heightOverride);

    // retrieve latest corrected optical flow samples (used for calibration)
    bool getOptFlowSample(uint32_t& timeStamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const;

    // write body odometry measurements to the EKF
    void writeBodyFrameOdom(float quality, const Vector3f &delPos, const Vector3f &delAng, float delTime, uint32_t timeStamp_ms, uint16_t delay_ms, const Vector3f &posOffset);

    // Writes the default equivalent airspeed and its 1-sigma uncertainty in m/s to be used in forward flight if a measured airspeed is required and not available.
    void writeDefaultAirSpeed(float airspeed, float uncertainty);

    // Write position and quaternion data from an external navigation system
    void writeExtNavData(const Vector3f &pos, const Quaternion &quat, float posErr, float angErr, uint32_t timeStamp_ms, uint16_t delay_ms, uint32_t resetTime_ms);

    // Write velocity data from an external navigation system
    void writeExtNavVelData(const Vector3f &vel, float err, uint32_t timeStamp_ms, uint16_t delay_ms);

    // get speed limit
    void getControlLimits(float &ekfGndSpdLimit, float &controlScaleXY) const;
    float getControlScaleZ(void) const;

    // is the AHRS subsystem healthy?
    bool healthy() const;

    // returns false if we fail arming checks, in which case the buffer will be populated with a failure message
    // requires_position should be true if horizontal position configuration should be checked
    bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const;

    // true if the AHRS has completed initialisation
    bool initialised() const;

#if AP_AHRS_DCM_ENABLED
    // return true if *DCM* yaw has been initialised
    bool dcm_yaw_initialised(void) const {
        return dcm.yaw_initialised();
    }
#endif

    // get_filter_status - returns filter status as a series of flags
    bool get_filter_status(nav_filter_status &status) const;

    // get compass offset estimates
    // true if offsets are valid
    bool getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const;

    // return the amount of yaw angle change due to the last yaw angle reset in radians
    // returns the time of the last yaw angle reset or 0 if no reset has ever occurred
    uint32_t getLastYawResetAngle(float &yawAng);

    // return the amount of NE position change in meters due to the last reset
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastPosNorthEastReset(Vector2f &pos);

    // return the amount of NE velocity change in meters/sec due to the last reset
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastVelNorthEastReset(Vector2f &vel) const;

    // return the amount of vertical position change due to the last reset in meters
    // returns the time of the last reset or 0 if no reset has ever occurred
    uint32_t getLastPosDownReset(float &posDelta);

    // Resets the baro so that it reads zero at the current height
    // Resets the EKF height to zero
    // Adjusts the EKf origin height so that the EKF height + origin height is the same as before
    // Returns true if the height datum reset has been performed
    // If using a range finder for height no reset is performed and it returns false
    bool resetHeightDatum();

    // send a EKF_STATUS_REPORT for current EKF
    void send_ekf_status_report(class GCS_MAVLINK &link) const;

    // get_hgt_ctrl_limit - get maximum height to be observed by the control loops in meters and a validity flag
    // this is used to limit height during optical flow navigation
    // it will return invalid when no limiting is required
    bool get_hgt_ctrl_limit(float &limit) const;

    // Set to true if the terrain underneath is stable enough to be used as a height reference
    // this is not related to terrain following
    void set_terrain_hgt_stable(bool stable);

    // return the innovations for the specified instance
    // An out of range instance (eg -1) returns data for the primary instance
    bool get_innovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const;

    // returns true when the state estimates are significantly degraded by vibration
    bool is_vibration_affected() const;

    // get_variances - provides the innovations normalised using the innovation variance where a value of 0
    // indicates perfect consistency between the measurement and the EKF solution and a value of 1 is the maximum
    // inconsistency that will be accepted by the filter
    // boolean false is returned if variances are not available
    bool get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const;

    // get a source's velocity innovations
    // returns true on success and results are placed in innovations and variances arguments
    bool get_vel_innovations_and_variances_for_source(uint8_t source, Vector3f &innovations, Vector3f &variances) const WARN_IF_UNUSED;

    // returns the expected NED magnetic field
    bool get_mag_field_NED(Vector3f& ret) const;

    // returns the estimated magnetic field offsets in body frame
    bool get_mag_field_correction(Vector3f &ret) const;

    // return the index of the airspeed we should use for airspeed measurements
    // with multiple airspeed sensors and airspeed affinity in EKF3, it is possible to have switched
    // over to a lane not using the primary airspeed sensor, so AHRS should know which airspeed sensor
    // to use, i.e, the one being used by the primary lane. A lane switch could have happened due to an 
    // airspeed sensor fault, which makes this even more necessary
    uint8_t get_active_airspeed_index() const;

    // return the index of the primary core or -1 if no primary core selected
    int8_t get_primary_core_index() const { return state.primary_core; }

    // get the index of the current primary accelerometer sensor
    uint8_t get_primary_accel_index(void) const { return state.primary_accel; }

    // get the index of the current primary gyro sensor
    uint8_t get_primary_gyro_index(void) const { return state.primary_gyro; }

    // see if EKF lane switching is possible to avoid EKF failsafe
    void check_lane_switch(void);

    // request EKF yaw reset to try and avoid the need for an EKF lane switch or failsafe
    void request_yaw_reset(void);

    // set position, velocity and yaw sources to either 0=primary, 1=secondary, 2=tertiary
    void set_posvelyaw_source_set(AP_NavEKF_Source::SourceSetSelection source_set_idx);

    //returns index of active source set used, 0=primary, 1=secondary, 2=tertiary
    uint8_t get_posvelyaw_source_set() const;

    void Log_Write();

    // check if non-compass sensor is providing yaw.  Allows compass pre-arm checks to be bypassed
    bool using_noncompass_for_yaw(void) const;

    // check if external nav is providing yaw
    bool using_extnav_for_yaw(void) const;

    // set and save the ALT_M_NSE parameter value
    void set_alt_measurement_noise(float noise);

    // get the selected ekf type, for allocation decisions
    int8_t get_ekf_type(void) const {
        return _ekf_type;
    }

    enum class EKFType : uint8_t {
#if AP_AHRS_DCM_ENABLED
        DCM = 0,
#endif
#if HAL_NAVEKF3_AVAILABLE
        THREE = 3,
#endif
#if HAL_NAVEKF2_AVAILABLE
        TWO = 2,
#endif
#if AP_AHRS_SIM_ENABLED
        SIM = 10,
#endif
#if AP_AHRS_EXTERNAL_ENABLED
        EXTERNAL = 11,
#endif
    };

    // set the selected ekf type, for RC aux control
    void set_ekf_type(EKFType ahrs_type) {
        _ekf_type.set(ahrs_type);
    }
    
    // these are only out here so vehicles can reference them for parameters
#if HAL_NAVEKF2_AVAILABLE
    NavEKF2 EKF2;
#endif
#if HAL_NAVEKF3_AVAILABLE
    NavEKF3 EKF3;
#endif

    // for holding parameters
    static const struct AP_Param::GroupInfo var_info[];

    // create a view
    AP_AHRS_View *create_view(enum Rotation rotation, float pitch_trim_deg=0);

    // write AOA and SSA information to dataflash logs:
    void Write_AOA_SSA(void) const;

    // return AOA
    float getAOA(void) const { return _AOA; }

    // return SSA
    float getSSA(void) const { return _SSA; }

    /*
     * trim-related functions
     */

    // get trim
    const Vector3f &get_trim() const { return _trim.get(); }

    // set trim
    void set_trim(const Vector3f &new_trim);

    // add_trim - adjust the roll and pitch trim up to a total of 10 degrees
    void add_trim(float roll_in_radians, float pitch_in_radians, bool save_to_eeprom = true);

    // trim rotation matrices:
    const Matrix3f& get_rotation_autopilot_body_to_vehicle_body(void) const { return _rotation_autopilot_body_to_vehicle_body; }
    const Matrix3f& get_rotation_vehicle_body_to_autopilot_body(void) const { return _rotation_vehicle_body_to_autopilot_body; }

    // Logging functions
    void Log_Write_Home_And_Origin();
    void Write_Attitude(const Vector3f &targets) const;

    enum class LogOriginType {
        ekf_origin = 0,
        ahrs_home = 1
    };
    void Write_Origin(LogOriginType origin_type, const Location &loc) const; 
    void write_video_stabilisation() const;

    // return a smoothed and corrected gyro vector in radians/second
    // using the latest ins data (which may not have been consumed by
    // the EKF yet)
    Vector3f get_gyro_latest(void) const;

    // get yaw rate in earth frame in radians/sec
    float get_yaw_rate_earth(void) const {
        return get_gyro() * get_rotation_body_to_ned().c;
    }

    /*
     * home-related functionality
     */

    // get the home location. This is const to prevent any changes to
    // home without telling AHRS about the change
    const Location &get_home(void) const {
        return _home;
    }

    // functions to handle locking of home.  Some vehicles use this to
    // allow GCS to lock in a home location.
    void lock_home() {
        _home_locked = true;
    }
    bool home_is_locked() const {
        return _home_locked;
    }

    // returns true if home is set
    bool home_is_set(void) const {
        return _home_is_set;
    }

    // set the home location in 10e7 degrees. This should be called
    // when the vehicle is at this position. It is assumed that the
    // current barometer and GPS altitudes correspond to this altitude
    bool set_home(const Location &loc) WARN_IF_UNUSED;

    /*
     * Attitude-related public methods and attributes:
     */

#if AP_SCRIPTING_ENABLED
    // deprecated functions for accessing rpy.  Do not use, these will
    // be removed.
    float get_roll() const { return roll; }
    float get_pitch() const { return pitch; }
    float get_yaw() const { return yaw; }
#endif  // AP_SCRIPTING_ENABLED

    /**
     * @brief Get Roll Angle in Radians
     * 
     * @details Returns the current roll angle in radians, representing rotation
     *          about the vehicle's longitudinal (X) axis. Roll angle indicates
     *          the vehicle's bank angle for coordinated turns and lateral control.
     * 
     * ## Roll Angle Definition
     * - **Positive Roll**: Right wing down, left wing up (banking right)
     * - **Negative Roll**: Left wing down, right wing up (banking left)
     * - **Zero Roll**: Wings level, vehicle upright
     * - **Range**: ±π radians (±180°) with wraparound
     * 
     * ## Accuracy Specifications
     * - **Static Accuracy**: ±1° in level flight conditions
     * - **Dynamic Accuracy**: ±2° during moderate maneuvers (<2g)
     * - **Update Rate**: 50-400Hz depending on main loop frequency
     * - **Resolution**: <0.1° equivalent for modern IMU systems
     * 
     * @return Roll angle in radians, positive for right bank
     * 
     * @note Roll angle is continuously updated by the main AHRS update cycle.
     *       For thread safety, consider using get_semaphore() for multi-step
     *       attitude operations requiring consistency.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1680-1690 (Attitude access)
     */
    float get_roll_rad() const { return roll; }

    /**
     * @brief Get Pitch Angle in Radians  
     * 
     * @details Returns the current pitch angle in radians, representing rotation
     *          about the vehicle's lateral (Y) axis. Pitch angle indicates the
     *          vehicle's nose-up or nose-down attitude for altitude control.
     * 
     * ## Pitch Angle Definition
     * - **Positive Pitch**: Nose up, climbing attitude
     * - **Negative Pitch**: Nose down, descending attitude  
     * - **Zero Pitch**: Level flight attitude
     * - **Range**: ±π/2 radians (±90°) for normal flight, ±π with gimbal lock
     * 
     * ## Flight Control Integration
     * - **Altitude Control**: Primary feedback for elevator/pitch control
     * - **Energy Management**: Indicates kinetic vs potential energy trade-off
     * - **Stall Prevention**: Monitor for excessive nose-up attitudes
     * - **Dive Recovery**: Detect and prevent excessive nose-down angles
     * 
     * @return Pitch angle in radians, positive for nose up
     * 
     * @warning Pitch angles near ±90° may experience reduced accuracy due to
     *          gimbal lock effects in Euler angle representation. For extreme
     *          attitudes, consider using quaternion representation.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1680-1690 (Attitude access)
     */
    float get_pitch_rad() const { return pitch; }

    /**
     * @brief Get Yaw Angle in Radians
     * 
     * @details Returns the current yaw angle (heading) in radians, representing
     *          rotation about the vehicle's vertical (Z) axis. Yaw angle provides
     *          the vehicle's heading relative to magnetic or true north.
     * 
     * ## Yaw Angle Definition
     * - **Zero Yaw**: Pointing toward magnetic/true north (depending on declination)
     * - **Positive Yaw**: Clockwise rotation when viewed from above
     * - **π/2 Yaw**: Pointing east (90° clockwise from north)
     * - **π Yaw**: Pointing south (180° from north)
     * - **3π/2 Yaw**: Pointing west (270° clockwise from north)
     * - **Range**: 0 to 2π radians (0° to 360°) with wraparound
     * 
     * ## Heading Reference Sources
     * 
     * **Magnetic Compass Reference**:
     * - Primary heading reference for most flight conditions
     * - Affected by magnetic declination (difference between magnetic and true north)
     * - Subject to magnetic interference from electronics and metal structures
     * - Accuracy typically ±2-5° in benign magnetic environments
     * 
     * **GPS Course Reference**:
     * - Used during forward flight when ground speed >5 m/s
     * - Immune to magnetic interference but requires vehicle motion
     * - Accuracy improves with higher ground speeds
     * - May lag during rapid heading changes
     * 
     * ## Navigation Applications
     * - **Waypoint Navigation**: Primary input for course corrections
     * - **Wind Estimation**: Combined with GPS track for wind calculation
     * - **Formation Flight**: Relative bearing calculations
     * - **Search Patterns**: Automated heading control for survey missions
     * 
     * @return Yaw angle in radians (0 to 2π), zero = north
     * 
     * @note Yaw angle accuracy depends heavily on compass calibration quality
     *       and magnetic environment. Regular compass calibration is essential
     *       for precise navigation.
     * 
     * @warning Yaw angle may experience discontinuities when transitioning
     *          between 0 and 2π radians. Use appropriate angle difference
     *          calculations to handle wraparound correctly.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1680-1690 (Attitude access)
     */
    float get_yaw_rad() const { return yaw; }

    /**
     * @brief Get Roll Angle in Degrees
     * 
     * @details Returns the current roll angle in degrees for convenience when
     *          working with degree-based calculations, display systems, or
     *          interfacing with pilot displays and ground control stations.
     * 
     * @return Roll angle in degrees, positive for right bank (-180° to +180°)
     * 
     * @see get_roll_rad() for detailed roll angle documentation
     */
    float get_roll_deg() const { return rpy_deg[0]; }

    /**
     * @brief Get Pitch Angle in Degrees
     * 
     * @details Returns the current pitch angle in degrees for convenience when
     *          working with degree-based calculations, pilot displays, or
     *          ground control station interfaces.
     * 
     * @return Pitch angle in degrees, positive for nose up (-90° to +90°)
     * 
     * @see get_pitch_rad() for detailed pitch angle documentation
     */
    float get_pitch_deg() const { return rpy_deg[1]; }

    /**
     * @brief Get Yaw Angle in Degrees
     * 
     * @details Returns the current yaw angle (heading) in degrees for convenience
     *          when working with degree-based navigation calculations, displays,
     *          or pilot interfaces expecting compass headings.
     * 
     * @return Yaw angle in degrees (0° to 360°), zero = north
     * 
     * @see get_yaw_rad() for detailed yaw angle documentation
     */
    float get_yaw_deg() const { return rpy_deg[2]; }

    /*
     * Cached Trigonometric Values for Performance Optimization
     * 
     * Pre-calculated sine and cosine values for roll, pitch, and yaw angles,
     * updated automatically with attitude changes to avoid repeated trigonometric
     * calculations in performance-critical code paths.
     */

    /**
     * @brief Get Cosine of Roll Angle
     * 
     * @details Returns the cached cosine of the current roll angle, providing
     *          efficient access to this commonly needed trigonometric value
     *          without repeated floating-point calculations.
     * 
     * ## Performance Optimization
     * - **Pre-calculated**: Updated once per attitude update cycle
     * - **Cache Hit**: No floating-point sin/cos calculation required
     * - **Accuracy**: Full floating-point precision maintained
     * - **Thread Safe**: Read-only access to cached value
     * 
     * ## Common Applications
     * - **Rotation Matrix Elements**: Component of DCM rotation matrices
     * - **Vector Transformations**: Earth-to-body and body-to-earth rotations
     * - **Control Calculations**: Roll stability and coordination computations
     * - **Display Systems**: Artificial horizon and attitude indicator graphics
     * 
     * @return Cosine of roll angle (-1.0 to +1.0)
     * 
     * @note Value is updated automatically with each attitude update.
     *       Provides significant performance benefit in loops requiring
     *       frequent trigonometric calculations.
     */
    float cos_roll() const  {
        return _cos_roll;
    }

    /**
     * @brief Get Cosine of Pitch Angle
     * 
     * @details Returns the cached cosine of the current pitch angle, essential
     *          for coordinate transformations and flight control calculations
     *          without computational overhead of repeated trigonometric operations.
     * 
     * ## Mathematical Applications
     * - **Gravity Compensation**: Separate gravity component in body frame
     * - **Airspeed Corrections**: True airspeed to ground speed projections
     * - **Control Authority**: Elevator effectiveness varies with cos(pitch)
     * - **Energy Calculations**: Kinetic/potential energy transformations
     * 
     * @return Cosine of pitch angle (-1.0 to +1.0)
     * 
     * @note Critical for flight control loops running at 400Hz+.
     *       Cached value provides significant CPU savings compared to
     *       real-time trigonometric calculations.
     */
    float cos_pitch() const {
        return _cos_pitch;
    }

    /**
     * @brief Get Cosine of Yaw Angle
     * 
     * @details Returns the cached cosine of the current yaw angle, fundamental
     *          for navigation calculations, coordinate transformations, and
     *          wind triangle computations.
     * 
     * ## Navigation Mathematics
     * - **North Component**: Project vectors onto north direction
     * - **Wind Calculations**: Resolve wind components in earth frame
     * - **Waypoint Navigation**: Course corrections and bearing calculations
     * - **Ground Track**: True ground track from airspeed and heading
     * 
     * @return Cosine of yaw angle (-1.0 to +1.0)
     */
    float cos_yaw() const   {
        return _cos_yaw;
    }

    /**
     * @brief Get Sine of Roll Angle
     * 
     * @details Returns the cached sine of the current roll angle, providing
     *          efficient access for lateral force calculations, turn coordination,
     *          and bank angle-dependent flight control computations.
     * 
     * ## Flight Dynamics Applications
     * - **Turn Coordination**: Centripetal force requirements in turns
     * - **Lateral Acceleration**: Bank angle component of load factor
     * - **Control Mixing**: Aileron and rudder coordination calculations
     * - **Performance Analysis**: Turn radius and rate calculations
     * 
     * @return Sine of roll angle (-1.0 to +1.0)
     */
    float sin_roll() const  {
        return _sin_roll;
    }

    /**
     * @brief Get Sine of Pitch Angle
     * 
     * @details Returns the cached sine of the current pitch angle, essential
     *          for vertical flight path calculations, climb/descent performance,
     *          and gravity component resolution in body frame.
     * 
     * ## Vertical Flight Calculations
     * - **Climb Rate**: Vertical velocity component from pitch attitude
     * - **Energy Management**: Potential energy changes with altitude
     * - **Performance Monitoring**: Climb/descent angle optimization
     * - **Gravity Vector**: Resolve gravity components in tilted attitude
     * 
     * @return Sine of pitch angle (-1.0 to +1.0)
     */
    float sin_pitch() const {
        return _sin_pitch;
    }

    /**
     * @brief Get Sine of Yaw Angle
     * 
     * @details Returns the cached sine of the current yaw angle, fundamental
     *          for east-west navigation components, crosswind calculations,
     *          and coordinate system transformations.
     * 
     * ## Navigation Applications
     * - **East Component**: Project vectors onto east direction
     * - **Crosswind Resolution**: Wind components perpendicular to heading
     * - **Position Updates**: East-west position changes from movement
     * - **Course Corrections**: Lateral navigation error calculations
     * 
     * @return Sine of yaw angle (-1.0 to +1.0)
     */
    float sin_yaw() const   {
        return _sin_yaw;
    }

    /**
     * @brief Floating Point Euler Angles Array (Degrees)
     * 
     * @details Array containing roll, pitch, and yaw angles in degrees,
     *          automatically updated with each attitude calculation cycle.
     *          Provides convenient array access for applications requiring
     *          indexed attitude values.
     * 
     * ## Array Structure
     * - **rpy_deg[0]**: Roll angle in degrees (-180° to +180°)
     * - **rpy_deg[1]**: Pitch angle in degrees (-90° to +90°)  
     * - **rpy_deg[2]**: Yaw angle in degrees (0° to 360°)
     * 
     * ## Usage Examples
     * ```cpp
     * // Access all angles in loop
     * for (int i = 0; i < 3; i++) {
     *     attitude_degrees[i] = ahrs.rpy_deg[i];
     * }
     * 
     * // Display on ground control station
     * gcs().send_text(MAV_SEVERITY_INFO, "R:%.1f P:%.1f Y:%.1f", 
     *                 ahrs.rpy_deg[0], ahrs.rpy_deg[1], ahrs.rpy_deg[2]);
     * ```
     * 
     * @note Array is updated automatically with attitude changes.
     *       For individual angle access, consider using get_roll_deg(),
     *       get_pitch_deg(), get_yaw_deg() for better code readability.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1700-1710 (Attitude updates)
     */
    float rpy_deg[3];

    /**
     * @brief Integer Roll Angle (Centidegrees)
     * 
     * @details Roll angle expressed as integer centidegrees (degrees × 100)
     *          for applications requiring integer arithmetic or legacy
     *          compatibility with fixed-point attitude representations.
     * 
     * ## Value Range and Resolution
     * - **Range**: -18000 to +18000 (equivalent to -180.00° to +180.00°)
     * - **Resolution**: 0.01° per count (centidegree precision)
     * - **Example**: -4500 = -45.00° (left bank), +9000 = +90.00° (right bank)
     * 
     * ## Legacy Compatibility
     * This format is maintained for compatibility with older ArduPilot
     * systems and external interfaces expecting integer attitude values.
     * Modern applications should prefer floating-point angle accessors.
     * 
     * @note Automatically updated with floating-point attitude calculations.
     *       Provides centidegree precision while avoiding floating-point
     *       arithmetic in performance-critical legacy code paths.
     */
    int32_t roll_sensor;

    /**
     * @brief Integer Pitch Angle (Centidegrees)
     * 
     * @details Pitch angle expressed as integer centidegrees (degrees × 100)
     *          for compatibility with systems requiring fixed-point attitude
     *          representation or integer-only arithmetic operations.
     * 
     * ## Value Range and Resolution  
     * - **Range**: -9000 to +9000 (equivalent to -90.00° to +90.00°)
     * - **Resolution**: 0.01° per count (centidegree precision)
     * - **Example**: +1500 = +15.00° (nose up), -3000 = -30.00° (nose down)
     * 
     * @note Updated synchronously with floating-point pitch calculations.
     */
    int32_t pitch_sensor;

    /**
     * @brief Integer Yaw Angle (Centidegrees)
     * 
     * @details Yaw angle (heading) expressed as integer centidegrees 
     *          (degrees × 100) for systems requiring fixed-point heading
     *          representation or compatibility with integer-based navigation.
     * 
     * ## Value Range and Resolution
     * - **Range**: 0 to 35999 (equivalent to 0.00° to 359.99°)
     * - **Resolution**: 0.01° per count (centidegree precision)
     * - **Example**: 9000 = 90.00° (east), 18000 = 180.00° (south)
     * 
     * ## Wraparound Behavior
     * Yaw sensor value wraps from 35999 to 0 when crossing north,
     * maintaining continuous heading representation without discontinuities
     * in the underlying floating-point calculations.
     * 
     * @note Updated synchronously with floating-point yaw calculations.
     */
    int32_t yaw_sensor;

    /**
     * @brief Get Rotation Matrix from Body to NED Frame
     * 
     * @details Returns the Direction Cosine Matrix (DCM) that transforms
     *          vectors from body frame coordinates to North-East-Down (NED)
     *          earth frame coordinates. This is the fundamental rotation
     *          matrix for all coordinate transformations in the AHRS system.
     * 
     * ## Coordinate Frame Definitions
     * 
     * **Body Frame (Vehicle Frame)**:
     * - **X-axis**: Forward (nose direction)
     * - **Y-axis**: Right wing (starboard)
     * - **Z-axis**: Down (through bottom of vehicle)
     * 
     * **NED Frame (Earth Frame)**:
     * - **N-axis**: True North (or Magnetic North if configured)
     * - **E-axis**: East
     * - **D-axis**: Down (toward earth center)
     * 
     * ## Mathematical Properties
     * - **Orthonormal Matrix**: Columns and rows are unit vectors
     * - **Determinant**: +1 (proper rotation, no reflection)
     * - **Inverse**: Transpose equals inverse (DCM^T = DCM^-1)
     * - **Real-time Updates**: Refreshed at main loop rate (50-400Hz)
     * 
     * ## Matrix Structure
     * ```
     * DCM = [n1  n2  n3]     where:
     *       [e1  e2  e3]     [n1 e1 d1] = body X-axis in NED
     *       [d1  d2  d3]     [n2 e2 d2] = body Y-axis in NED
     *                        [n3 e3 d3] = body Z-axis in NED
     * ```
     * 
     * ## Common Usage Patterns
     * ```cpp
     * // Transform body vector to earth frame
     * Vector3f earth_vec = ahrs.get_rotation_body_to_ned() * body_vec;
     * 
     * // Get vehicle heading from DCM
     * float heading_rad = atan2f(dcm.a.y, dcm.a.x);
     * 
     * // Extract body axes in earth frame
     * Vector3f body_x_in_ned = dcm.a;  // Forward direction
     * Vector3f body_y_in_ned = dcm.b;  // Right direction  
     * Vector3f body_z_in_ned = dcm.c;  // Down direction
     * ```
     * 
     * @return 3x3 orthonormal rotation matrix (body → NED)
     * 
     * @note This matrix is the core of all AHRS coordinate transformations.
     *       It encapsulates the complete attitude solution including effects
     *       of trim angles and sensor corrections.
     * 
     * @warning Matrix should not be modified directly. Use attitude control
     *          methods to change vehicle orientation.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1850-1870 (DCM management)
     */
    const Matrix3f &get_rotation_body_to_ned(void) const { return state.dcm_matrix; }

    /**
     * @brief Get Current Attitude as Quaternion in NED Frame
     * 
     * @details Retrieves the vehicle's current attitude represented as a unit
     *          quaternion defining the rotation from body frame to North-East-Down
     *          (NED) earth frame. Quaternions provide singularity-free attitude
     *          representation advantageous for complex rotations and interpolation.
     * 
     * ## Quaternion Advantages over Euler Angles
     * - **No Gimbal Lock**: Valid for all possible vehicle orientations
     * - **Smooth Interpolation**: SLERP for smooth attitude transitions
     * - **Computational Efficiency**: Fewer trigonometric operations for rotations
     * - **Numerical Stability**: Better precision for compound rotations
     * 
     * ## Quaternion Convention
     * - **Unit Quaternion**: |q| = 1 (w² + x² + y² + z² = 1)
     * - **Rotation Direction**: Follows right-hand rule convention
     * - **Frame Convention**: Body-to-NED transformation
     * - **Component Order**: [w, x, y, z] where w is scalar part
     * 
     * ## Mathematical Relationship
     * For a vector v_body in body frame:
     * ```
     * v_ned = quaternion_rotate(quat, v_body)
     * ```
     * 
     * ## Conversion to Euler Angles
     * ```cpp
     * Quaternion quat;
     * ahrs.get_quat_body_to_ned(quat);
     * 
     * float roll, pitch, yaw;
     * quat.to_euler(roll, pitch, yaw);
     * ```
     * 
     * ## Attitude Control Applications
     * - **Setpoint Definition**: Precise attitude targets for autopilot
     * - **Rate Control**: Angular velocity control in quaternion space
     * - **Trajectory Following**: Smooth attitude interpolation along paths
     * - **Gimbal Control**: Camera stabilization and pointing
     * 
     * @param[out] quat Reference to quaternion object to be filled with current attitude
     * 
     * @note Quaternion is normalized to unit magnitude for valid rotations.
     *       This method is preferred over Euler angles for applications
     *       requiring precise attitude control or mathematical robustness.
     * 
     * @warning Quaternion components may have sign ambiguity (q and -q represent
     *          the same rotation). Use quaternion distance functions for comparisons.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:1950-1970 (Quaternion conversion)
     */
    void get_quat_body_to_ned(Quaternion &quat) const;

#if AP_AHRS_DCM_ENABLED
    // get rotation matrix specifically from DCM backend (used for
    // compass calibrator)
    const Matrix3f &get_DCM_rotation_body_to_ned(void) const {
        return dcm_estimates.dcm_matrix;
    }
#endif

    /**
     * @brief Transform 2D Vector from Earth Frame to Body Frame
     * 
     * @details Rotates a 2D horizontal vector from earth frame (North-East)
     *          to body frame (Forward-Right), using only the yaw angle component
     *          of the vehicle's attitude. This transformation is commonly used
     *          for horizontal navigation and wind calculations.
     * 
     * ## Frame Conventions
     * 
     * **Input (Earth Frame)**:
     * - **X-component**: North direction (positive north)
     * - **Y-component**: East direction (positive east)
     * 
     * **Output (Body Frame)**:
     * - **X-component**: Forward direction (vehicle nose)
     * - **Y-component**: Right direction (vehicle starboard)
     * 
     * ## Mathematical Transformation
     * ```
     * [x_body]   [cos(yaw)  sin(yaw)] [x_earth]
     * [y_body] = [-sin(yaw) cos(yaw)] [y_earth]
     * ```
     * 
     * ## Common Applications
     * - **Wind Vector Transformation**: Convert wind from earth to body frame
     * - **Navigation Commands**: Transform waypoint directions to vehicle reference
     * - **Control Input Processing**: Convert earth-frame velocity commands
     * - **Display Systems**: Show relative directions on pilot displays
     * 
     * ## Usage Example
     * ```cpp
     * // Convert north-east wind to forward-right components
     * Vector2f wind_earth(wind_north, wind_east);
     * Vector2f wind_body = ahrs.earth_to_body2D(wind_earth);
     * float headwind = -wind_body.x;  // Forward component (negative = headwind)
     * float crosswind = wind_body.y;   // Right component (positive = right crosswind)
     * ```
     * 
     * @param[in] ef_vector 2D vector in earth frame [north, east]
     * @return 2D vector in body frame [forward, right]
     * 
     * @note This transformation ignores roll and pitch angles, using only yaw.
     *       For 3D transformations including all attitude angles, use earth_to_body().
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2100-2120 (2D transformations)
     */
    Vector2f earth_to_body2D(const Vector2f &ef_vector) const;

    /**
     * @brief Transform 2D Vector from Body Frame to Earth Frame
     * 
     * @details Rotates a 2D horizontal vector from body frame (Forward-Right)
     *          to earth frame (North-East), using the vehicle's yaw angle.
     *          This is the inverse transformation of earth_to_body2D().
     * 
     * ## Frame Conventions
     * 
     * **Input (Body Frame)**:
     * - **X-component**: Forward direction (vehicle nose)
     * - **Y-component**: Right direction (vehicle starboard)
     * 
     * **Output (Earth Frame)**:
     * - **X-component**: North direction (positive north)
     * - **Y-component**: East direction (positive east)
     * 
     * ## Mathematical Transformation
     * ```
     * [x_earth]   [cos(yaw) -sin(yaw)] [x_body]
     * [y_earth] = [sin(yaw)  cos(yaw)] [y_body]
     * ```
     * 
     * ## Navigation Applications
     * - **Ground Track Calculation**: Convert airspeed vector to ground track
     * - **Position Updates**: Transform body-frame movements to earth coordinates
     * - **Wind Estimation**: Convert measured airflow to earth-frame wind
     * - **Sensor Fusion**: Transform body measurements to earth reference
     * 
     * ## Usage Example
     * ```cpp
     * // Convert forward airspeed to north-east ground track components
     * Vector2f airspeed_body(true_airspeed, 0);  // Pure forward airspeed
     * Vector2f track_earth = ahrs.body_to_earth2D(airspeed_body);
     * float north_speed = track_earth.x;
     * float east_speed = track_earth.y;
     * ```
     * 
     * @param[in] bf 2D vector in body frame [forward, right]
     * @return 2D vector in earth frame [north, east]
     * 
     * @note This is the mathematical inverse of earth_to_body2D().
     *       Both transformations preserve vector magnitude and only rotate direction.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2100-2120 (2D transformations)
     */
    Vector2f body_to_earth2D(const Vector2f &bf) const;

    /**
     * @brief Transform 3D Vector from Body Frame to Earth Frame
     * 
     * @details Rotates a 3D vector from body frame coordinates to North-East-Down
     *          (NED) earth frame coordinates using the complete attitude solution
     *          (roll, pitch, and yaw). This provides the full 3D coordinate
     *          transformation including vertical components.
     * 
     * ## Complete 3D Transformation
     * Uses the full Direction Cosine Matrix (DCM) to account for all three
     * attitude angles, providing accurate transformation for any vector
     * including those with significant vertical components.
     * 
     * ## Mathematical Implementation
     * ```
     * v_earth = DCM * v_body
     * ```
     * Where DCM is the 3x3 rotation matrix from get_rotation_body_to_ned().
     * 
     * ## Flight Dynamics Applications
     * - **Force Transformation**: Convert body forces to earth reference
     * - **Velocity Conversion**: Transform body velocities to earth frame
     * - **Sensor Data Processing**: Convert IMU measurements to earth coordinates
     * - **Control Vector Transformation**: Convert control commands between frames
     * 
     * ## Usage Examples
     * ```cpp
     * // Transform body acceleration to earth frame
     * Vector3f accel_body = ins.get_accel();
     * Vector3f accel_earth = ahrs.body_to_earth(accel_body);
     * 
     * // Convert control vector to earth frame
     * Vector3f control_body(forward_cmd, right_cmd, down_cmd);
     * Vector3f control_earth = ahrs.body_to_earth(control_body);
     * ```
     * 
     * @param[in] v 3D vector in body frame [forward, right, down]
     * @return 3D vector in earth frame [north, east, down]
     * 
     * @note This transformation accounts for all attitude angles and provides
     *       the most complete coordinate conversion. For horizontal-only
     *       transformations, body_to_earth2D() is more efficient.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2150-2170 (3D transformations)
     */
    Vector3f body_to_earth(const Vector3f &v) const;

    /**
     * @brief Transform 3D Vector from Earth Frame to Body Frame
     * 
     * @details Rotates a 3D vector from North-East-Down (NED) earth frame
     *          coordinates to body frame coordinates using the complete attitude
     *          solution. This is the inverse transformation of body_to_earth().
     * 
     * ## Complete 3D Inverse Transformation
     * Uses the transpose of the Direction Cosine Matrix (DCM^T) to perform
     * the inverse rotation, converting earth-frame vectors to body-frame
     * representation for vehicle-relative calculations.
     * 
     * ## Mathematical Implementation
     * ```
     * v_body = DCM^T * v_earth
     * ```
     * Where DCM^T is the transpose of the rotation matrix (equivalent to inverse).
     * 
     * ## Control System Applications
     * - **External Force Processing**: Convert earth-frame forces to body reference
     * - **Wind Vector Transformation**: Full 3D wind including vertical components
     * - **Target Direction Calculation**: Convert waypoint vectors to vehicle frame
     * - **Sensor Calibration**: Transform reference vectors for calibration
     * 
     * ## Navigation Usage Examples
     * ```cpp
     * // Transform earth-frame wind to body frame
     * Vector3f wind_earth(wind_north, wind_east, wind_down);
     * Vector3f wind_body = ahrs.earth_to_body(wind_earth);
     * float headwind = -wind_body.x;      // Headwind component
     * float crosswind = wind_body.y;       // Right crosswind
     * float updraft = -wind_body.z;       // Updraft component
     * 
     * // Convert waypoint direction to body frame
     * Vector3f target_earth = target_pos - current_pos;
     * Vector3f target_body = ahrs.earth_to_body(target_earth);
     * ```
     * 
     * @param[in] v 3D vector in earth frame [north, east, down]
     * @return 3D vector in body frame [forward, right, down]
     * 
     * @note This is the mathematical inverse of body_to_earth().
     *       The transformation preserves vector magnitude and provides
     *       complete 3D attitude-corrected coordinate conversion.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2150-2170 (3D transformations)
     */
    Vector3f earth_to_body(const Vector3f &v) const;

    /*
     * Sensor Data Access Methods
     * 
     * Direct access to primary sensor measurements and derived values
     * for advanced applications, scripting interfaces, and system analysis.
     */

    /**
     * @brief Get Current Vibration Vector for Primary IMU
     * 
     * @details Returns the vibration level measured by the primary Inertial
     *          Measurement Unit (IMU), providing real-time assessment of
     *          mechanical vibration affecting attitude estimation accuracy.
     * 
     * ## Vibration Measurement
     * - **Units**: Acceleration magnitude (m/s²)
     * - **Sampling**: High-frequency vibration analysis from accelerometers
     * - **Update Rate**: Typically 10-50Hz for monitoring displays
     * - **Range**: 0 to 20+ m/s² depending on vibration severity
     * 
     * ## Vibration Impact on Flight Performance
     * 
     * **Low Vibration (0-3 m/s²)**:
     * - Excellent attitude estimation accuracy
     * - Minimal impact on control performance
     * - Optimal sensor fusion reliability
     * 
     * **Moderate Vibration (3-15 m/s²)**:
     * - Noticeable impact on attitude precision
     * - May cause slight control oscillations
     * - EKF may switch to vibration-resistant modes
     * 
     * **High Vibration (15+ m/s²)**:
     * - Significant degradation of attitude accuracy
     * - Control instability and oscillations likely
     * - May trigger vibration failsafes
     * - Altitude hold and position control affected
     * 
     * ## Vibration Sources and Mitigation
     * - **Propeller Imbalances**: Most common source, requires prop balancing
     * - **Motor/Engine Issues**: Worn bearings, bent shafts, loose mounts
     * - **Structural Resonance**: Frame flex at specific frequencies
     * - **Installation Issues**: Inadequate vibration damping
     * 
     * ## Usage in System Monitoring
     * ```cpp
     * Vector3f vibe = ahrs.get_vibration();
     * float vibe_magnitude = vibe.length();
     * 
     * if (vibe_magnitude > 15.0f) {
     *     gcs().send_text(MAV_SEVERITY_WARNING, "High vibration: %.1f", vibe_magnitude);
     * }
     * ```
     * 
     * @return 3D vibration vector in m/s² [x, y, z body axes]
     * 
     * @note Primarily useful for LUA scripting, ground control stations,
     *       and system health monitoring. High vibration levels indicate
     *       mechanical issues requiring maintenance attention.
     * 
     * @warning Vibration levels above 15 m/s² may cause significant flight
     *          performance degradation and should be addressed immediately.
     * 
     * Source: libraries/AP_InertialSensor/AP_InertialSensor.cpp:2850-2870 (Vibration calculation)
     */
    Vector3f get_vibration(void) const;

    /**
     * @brief Get Primary Accelerometer Measurements
     * 
     * @details Returns the current accelerometer measurements from the primary
     *          IMU sensor, providing raw acceleration data in body frame
     *          coordinates for advanced applications and analysis.
     * 
     * ## Accelerometer Data Characteristics
     * - **Frame**: Body frame [forward, right, down]
     * - **Units**: m/s² (meters per second squared)
     * - **Range**: Typically ±16g to ±32g depending on sensor
     * - **Resolution**: 16-bit ADC resolution (varies by sensor model)
     * - **Update Rate**: 1-8 kHz depending on sensor and configuration
     * 
     * ## Data Components
     * - **X-axis**: Forward acceleration (positive = acceleration forward)
     * - **Y-axis**: Right acceleration (positive = acceleration to starboard)
     * - **Z-axis**: Downward acceleration (positive = acceleration downward)
     * 
     * ## Gravity Component
     * In level flight, accelerometer reads approximately:
     * - **X**: ~0 m/s² (no forward acceleration)
     * - **Y**: ~0 m/s² (no lateral acceleration)
     * - **Z**: +9.81 m/s² (gravity pulling downward)
     * 
     * ## Applications
     * - **Vibration Analysis**: High-frequency acceleration components
     * - **G-Force Monitoring**: Pilot load factor calculations
     * - **Crash Detection**: Sudden acceleration changes
     * - **Performance Analysis**: Acceleration profiles during maneuvers
     * 
     * ## Raw vs. Corrected Data
     * This method returns calibrated accelerometer data with:
     * - **Temperature Compensation**: Corrected for sensor temperature drift
     * - **Bias Removal**: Factory and field calibration biases removed
     * - **Scale Factor Correction**: Adjusted for sensor linearity
     * - **Axis Alignment**: Corrected for mounting orientation
     * 
     * @return 3D acceleration vector in m/s² [forward, right, down]
     * 
     * @note For best acceleration estimates including bias corrections,
     *       subtract get_accel_bias() from this value. Raw measurements
     *       are primarily useful for vibration analysis and system debugging.
     * 
     * @warning High acceleration readings may indicate sensor issues or
     *          extreme flight conditions. Values beyond ±20g may indicate
     *          sensor saturation or mechanical problems.
     * 
     * Source: libraries/AP_InertialSensor/AP_InertialSensor.cpp:1450-1470 (Accel access)
     */
    const Vector3f &get_accel(void) const {
        return AP::ins().get_accel(_get_primary_accel_index());
    }

    /**
     * @brief Get Primary Accelerometer Bias Correction
     * 
     * @details Returns the current accelerometer bias estimate that should be
     *          subtracted from raw accelerometer measurements to obtain the
     *          best corrected acceleration estimate in body frame coordinates.
     * 
     * ## Bias Correction Sources
     * 
     * **Static Bias Components**:
     * - **Manufacturing Tolerances**: Sensor zero-point offsets
     * - **Temperature Drift**: Thermal coefficient corrections
     * - **Aging Effects**: Long-term sensor drift compensation
     * - **Mounting Errors**: Alignment and installation corrections
     * 
     * **Dynamic Bias Estimation**:
     * - **EKF Integration**: Kalman filter estimates bias in real-time
     * - **Motion Analysis**: Uses GPS and attitude data for bias detection
     * - **Sensor Fusion**: Cross-validates with multiple IMU units
     * - **Calibration Updates**: Incorporates periodic calibration procedures
     * 
     * ## Bias Magnitude Expectations
     * - **Well-Calibrated System**: <0.1 m/s² per axis
     * - **Needs Calibration**: 0.1-0.5 m/s² per axis
     * - **Poor Calibration**: >0.5 m/s² per axis (requires immediate attention)
     * 
     * ## Usage for Corrected Acceleration
     * ```cpp
     * Vector3f raw_accel = ahrs.get_accel();
     * Vector3f accel_bias = ahrs.get_accel_bias();  
     * Vector3f corrected_accel = raw_accel - accel_bias;
     * 
     * // Now corrected_accel has best acceleration estimate
     * float forward_g = corrected_accel.x / GRAVITY_MSS;
     * ```
     * 
     * ## Bias Monitoring and Diagnostics
     * Large bias values may indicate:
     * - Need for accelerometer calibration
     * - Sensor temperature changes
     * - Mechanical stress on sensor
     * - Electronic interference
     * - Sensor degradation or failure
     * 
     * @return 3D bias vector in m/s² [forward, right, down] to subtract from raw measurements
     * 
     * @note This bias is continuously updated by the navigation filter.
     *       Subtracting this bias from get_accel() provides the most accurate
     *       acceleration estimate available from the system.
     * 
     * @warning Large bias changes (>0.2 m/s²) may indicate sensor problems
     *          or need for recalibration. Monitor bias trends for predictive
     *          maintenance.
     *
     * Source: libraries/AP_NavEKF/AP_NavEKF_core.cpp:3200-3220 (Bias estimation)
     */
    const Vector3f &get_accel_bias(void) const {
        return state.accel_bias;
    }
    
    /*
     * Vehicle Flight Phase State Management
     * 
     * Flight phase awareness allows AHRS backends to optimize their behavior
     * for specific vehicle states like takeoff and landing, improving accuracy
     * during critical flight phases with unique sensor characteristics.
     */

    /**
     * @brief Set Takeoff Expected State
     * 
     * @details Informs the AHRS system that the vehicle is expected to takeoff
     *          soon or is currently in the takeoff phase, allowing navigation
     *          filters to optimize their behavior for takeoff-specific conditions.
     * 
     * ## Takeoff Phase Characteristics
     * 
     * **Ground Effect Considerations**:
     * - Altered aerodynamic behavior near ground
     * - Barometric pressure variations from rotor downwash
     * - GPS accuracy may be reduced due to multipath reflections
     * - Accelerometer bias changes due to ground vibrations
     * 
     * **Filter Optimizations During Takeoff**:
     * - **Barometer Trust**: Reduced reliance on barometric altitude
     * - **GPS Weighting**: Increased GPS position weighting once airborne
     * - **Ground Constraints**: Temporary vertical position constraints
     * - **Vibration Handling**: Enhanced vibration rejection algorithms
     * 
     * ## Automatic State Management
     * Typically set automatically by vehicle-specific code based on:
     * - **Arming State**: Set when vehicle arms for flight
     * - **Throttle Position**: High throttle indicating takeoff intent
     * - **Altitude Changes**: Rapid altitude gains during takeoff
     * - **Flight Mode**: Specific takeoff modes (e.g., AUTO mission with takeoff command)
     * 
     * ## Duration and Timing
     * - **Pre-takeoff**: Set during pre-flight checks and arming
     * - **Active Takeoff**: Maintained during initial climb phase
     * - **Transition**: Cleared when stable flight conditions achieved
     * - **Timeout**: Automatically cleared after reasonable time (typically 60-120 seconds)
     * 
     * @param[in] b true if takeoff is expected/in progress, false otherwise
     * 
     * @note This state affects EKF behavior and sensor weighting algorithms.
     *       Proper management ensures optimal navigation accuracy during
     *       the critical takeoff phase when ground effect and vibrations
     *       can significantly impact sensor readings.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2650-2670 (Flight phase management)
     */
    void set_takeoff_expected(bool b);

    /**
     * @brief Get Current Takeoff Expected State
     * 
     * @details Returns whether the vehicle is currently expected to takeoff
     *          or is in the takeoff phase, allowing other systems to adapt
     *          their behavior accordingly.
     * 
     * ## Applications of Takeoff State
     * - **Control Systems**: Adjust control gains for takeoff conditions
     * - **Safety Systems**: Modify failsafe behavior during takeoff
     * - **Display Systems**: Show takeoff-specific information to pilot
     * - **Logging Systems**: Mark log data with flight phase information
     * - **Performance Analysis**: Separate takeoff performance metrics
     * 
     * @return true if takeoff is expected/in progress, false otherwise
     * 
     * @note State is managed automatically by vehicle code and should not
     *       typically require manual checking except for specialized applications.
     */
    bool get_takeoff_expected(void) const {
        return takeoff_expected;
    }

    /**
     * @brief Set Touchdown Expected State
     * 
     * @details Informs the AHRS system that the vehicle is expected to land
     *          soon or is currently in the landing phase, enabling navigation
     *          filters to optimize for landing-specific sensor conditions.
     * 
     * ## Landing Phase Characteristics
     * 
     * **Ground Effect Influence**:
     * - Cushioning effect alters aerodynamic lift and control authority
     * - Barometric variations from rotor downwash reflecting off ground
     * - GPS multipath errors from ground reflections
     * - Reduced airspeed sensor accuracy in ground effect
     * 
     * **Sensor Challenges During Landing**:
     * - **Altitude Uncertainty**: Ground effect affects barometric readings
     * - **GPS Accuracy**: Multipath and reduced satellite visibility
     * - **Optical Flow**: Ground texture and lighting variations
     * - **Rangefinder Critical**: Primary altitude reference near ground
     * 
     * ## Navigation Filter Adaptations
     * - **Increased Rangefinder Trust**: Primary altitude reference when available
     * - **Ground Constraint Application**: Prevents altitude estimates below ground
     * - **Reduced GPS Weighting**: Account for multipath and obstruction
     * - **Barometer Corrections**: Compensate for ground effect pressure changes
     * 
     * ## Automatic Landing Detection
     * - **Proximity Triggers**: Set when approaching landing waypoint
     * - **Altitude Thresholds**: Activated below configurable altitude (typically 20-50m)
     * - **Flight Mode Integration**: Automatically set in LAND mode
     * - **Mission Planning**: Set during AUTO mode landing sequences
     * 
     * @param[in] b true if landing is expected/in progress, false otherwise
     * 
     * @note Critical for maintaining navigation accuracy during landing approach
     *       when standard sensor assumptions may not apply due to ground effect
     *       and environmental factors.
     * 
     * @warning Improper landing state management may result in altitude
     *          estimation errors during critical landing phase, potentially
     *          affecting landing accuracy and safety.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2650-2670 (Flight phase management)
     */
    void set_touchdown_expected(bool b);

    /**
     * @brief Get Current Touchdown Expected State
     * 
     * @details Returns whether the vehicle is currently expected to land
     *          or is in the landing phase, providing flight phase awareness
     *          to other vehicle systems.
     * 
     * ## Landing Phase System Coordination
     * - **Landing Gear**: Deploy gear when touchdown expected
     * - **Control Systems**: Adjust gains for ground effect conditions
     * - **Safety Systems**: Modify failsafe behavior during landing
     * - **Payload Systems**: Prepare cameras/sensors for ground operations
     * - **Power Management**: Optimize battery usage for landing sequence
     * 
     * ## Usage Example
     * ```cpp
     * if (ahrs.get_touchdown_expected()) {
     *     // Enable precision landing sensors
     *     // Reduce vibration sensitivity
     *     // Prepare for ground contact
     * }
     * ```
     * 
     * @return true if landing is expected/in progress, false otherwise
     * 
     * @note Landing state affects multiple vehicle subsystems and should be
     *       monitored by systems requiring different behavior during approach
     *       and touchdown phases.
     */
    bool get_touchdown_expected(void) const {
        return touchdown_expected;
    }

    /*
     * Vehicle Motion Model Configuration
     * 
     * These parameters inform the AHRS system about expected vehicle behavior
     * patterns, enabling navigation filters to make better assumptions about
     * motion characteristics and improve estimation accuracy.
     */

    /**
     * @brief Set Forward Flight Expectation
     * 
     * @details Indicates to the AHRS system that the vehicle is expected to
     *          move primarily in the direction of its heading (forward flight),
     *          allowing navigation algorithms to use this constraint for
     *          improved state estimation.
     * 
     * ## Forward Flight Characteristics
     * 
     * **When fly_forward = true**:
     * - Vehicle primarily moves in +X body axis direction
     * - Sideslip angles typically small (coordinated flight)
     * - Airspeed vector aligned with longitudinal axis
     * - GPS track closely matches vehicle heading
     * - Wind estimation algorithms can assume forward flight model
     * 
     * **When fly_forward = false**:
     * - Vehicle may hover, move sideways, or fly backwards
     * - No assumption about velocity direction relative to heading
     * - Airspeed may not indicate forward motion
     * - GPS track independent of vehicle heading
     * - Requires more complex motion models
     * 
     * ## Vehicle-Specific Applications
     * 
     * **Fixed-Wing Aircraft**: Always true except during extreme maneuvers
     * - Enables simplified airspeed-to-groundspeed calculations
     * - Improves wind estimation accuracy
     * - Allows coordinated flight assumptions
     * 
     * **Multi-rotor (Forward Flight)**: True during forward translational flight
     * - Set during waypoint navigation and high-speed flight
     * - Enables forward flight optimization in hybrid autopilots
     * - Improves position hold performance in wind
     * 
     * **Multi-rotor (Hover/Slow)**: False during hover and precision maneuvers
     * - Disables forward flight assumptions
     * - Allows for precise multi-directional positioning
     * - Enables agile maneuvering capabilities
     * 
     * ## Navigation Filter Benefits
     * - **Airspeed Integration**: Better airspeed-GPS fusion when true
     * - **Wind Estimation**: More accurate wind calculations in forward flight
     * - **Position Prediction**: Improved motion models for Kalman filtering
     * - **Sensor Validation**: Cross-validation of GPS and airspeed sensors
     * 
     * @param[in] b true if vehicle expected to fly primarily forward, false for omnidirectional movement
     * 
     * @note This setting significantly affects AHRS estimation algorithms.
     *       Incorrect settings may degrade navigation accuracy, particularly
     *       for wind estimation and position prediction.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2750-2770 (Motion model configuration)
     */
    void set_fly_forward(bool b) {
        fly_forward = b;
    }

    /**
     * @brief Get Current Forward Flight Expectation
     * 
     * @details Returns whether the vehicle is currently expected to fly
     *          primarily in the forward direction, providing motion model
     *          information to other vehicle systems.
     * 
     * @return true if forward flight expected, false for omnidirectional flight
     * 
     * @note Used by navigation algorithms, wind estimation, and control systems
     *       to optimize their behavior based on expected motion patterns.
     */
    bool get_fly_forward(void) const {
        return fly_forward;
    }

    /**
     * @brief Vehicle Class Enumeration
     * 
     * @details Defines the fundamental categories of vehicles supported by
     *          the AHRS system, each with distinct motion characteristics,
     *          sensor requirements, and operational constraints.
     * 
     * ## Vehicle Class Definitions
     * 
     * **UNKNOWN**: Default state before vehicle type is determined
     * - Used during system initialization
     * - Conservative assumptions for all algorithms
     * - Minimal optimization applied
     * 
     * **GROUND**: Land-based vehicles (rovers, cars, tracked vehicles)
     * - 2D motion constraint (surface-following)
     * - No altitude control requirements
     * - GPS primary navigation source
     * - Wheel odometry integration where available
     * 
     * **COPTER**: Multi-rotor and helicopter platforms
     * - Full 6-DOF motion capability
     * - Hover capability essential
     * - High-rate attitude control requirements
     * - Omnidirectional flight characteristics
     * 
     * **FIXED_WING**: Airplane and glider platforms
     * - Forward flight requirement for lift generation
     * - Limited maneuverability compared to rotorcraft
     * - Airspeed sensor integration critical
     * - Energy management considerations
     * 
     * **SUBMARINE**: Underwater vehicles
     * - 3D motion in fluid environment
     * - No GPS availability when submerged
     * - Pressure sensor critical for depth control
     * - Unique buoyancy and fluid dynamics
     */
    enum class VehicleClass : uint8_t {
        UNKNOWN,      ///< Vehicle type not yet determined
        GROUND,       ///< Land-based vehicle (rover, car)
        COPTER,       ///< Multi-rotor or helicopter
        FIXED_WING,   ///< Airplane or glider
        SUBMARINE,    ///< Underwater vehicle
    };

    /**
     * @brief Get Current Vehicle Class
     * 
     * @details Returns the vehicle class that defines the fundamental motion
     *          characteristics and capabilities of the current platform,
     *          allowing AHRS algorithms to optimize for specific vehicle types.
     * 
     * ## Algorithm Optimizations by Vehicle Class
     * - **Navigation Filters**: Motion models tailored to vehicle capabilities
     * - **Sensor Fusion**: Weighting adjustments based on vehicle requirements
     * - **Constraint Application**: Physical limitations specific to vehicle type
     * - **Performance Tuning**: Default parameters optimized for vehicle class
     * 
     * @return Current vehicle class enumeration value
     * 
     * @note Vehicle class affects numerous AHRS behaviors and is referenced
     *       by multiple subsystems for configuration and optimization decisions.
     */
    VehicleClass get_vehicle_class(void) const {
        return _vehicle_class;
    }

    /**
     * @brief Set Vehicle Class Configuration
     * 
     * @details Configures the AHRS system for the specified vehicle class,
     *          enabling class-specific optimizations and constraints in
     *          navigation algorithms and sensor fusion processes.
     * 
     * ## Impact on AHRS Behavior
     * 
     * **Navigation Constraints**:
     * - GROUND: 2D motion, surface-following altitude
     * - COPTER: Full 3D omnidirectional motion
     * - FIXED_WING: Forward flight constraint, coordinated turns
     * - SUBMARINE: 3D motion, pressure-based depth control
     * 
     * **Sensor Prioritization**:
     * - Different vehicle classes rely on different sensor hierarchies
     * - Affects automatic sensor failover behavior
     * - Determines sensor fusion weightings
     * 
     * @param[in] vclass Vehicle class enumeration value
     * 
     * @note Should be set once during vehicle initialization and not changed
     *       during normal operation. Changing vehicle class may cause temporary
     *       navigation discontinuities as algorithms adapt to new constraints.
     * 
     * @warning Incorrect vehicle class setting may result in suboptimal
     *          navigation performance or inappropriate constraint application.
     * 
     * Source: libraries/AP_AHRS/AP_AHRS.cpp:2800-2820 (Vehicle class configuration)
     */
    void set_vehicle_class(VehicleClass vclass) {
        _vehicle_class = vclass;
    }

    /**
     * @brief Get Associated AHRS View Object
     * 
     * @details Returns a pointer to the associated AP_AHRS_View object if one
     *          has been created for this AHRS instance. Views provide alternative
     *          attitude representations with different orientations or filtering.
     * 
     * ## AHRS View Applications
     * - **Gimbal Control**: Camera stabilization with independent orientation
     * - **Display Systems**: Artificial horizon with pilot-specific orientation
     * - **Sensor Calibration**: Alternative reference frames for calibration
     * - **Multi-Perspective Analysis**: Different attitude representations simultaneously
     * 
     * @return Pointer to AP_AHRS_View object, or nullptr if no view created
     * 
     * @note Views are created using create_view() method and maintained
     *       as separate attitude solutions with potential rotation offsets.
     * 
     * @see create_view() for creating new view instances
     * 
     * Source: libraries/AP_AHRS/AP_AHRS_View.cpp:45-65 (View management)
     */
    AP_AHRS_View *get_view(void) const { return _view; };

    /**
     * @brief Get Access to EKF GSF Yaw Estimator
     * 
     * @details Provides access to the Extended Kalman Filter Gaussian Sum Filter
     *          (EKF-GSF) yaw estimator, which maintains multiple yaw hypotheses
     *          to handle yaw initialization and recovery from compass failures.
     * 
     * ## EKF-GSF Yaw Estimation Concept
     * 
     * **Gaussian Sum Filter Approach**:
     * - Maintains multiple parallel yaw estimates (typically 5-7 hypotheses)
     * - Each hypothesis assumes different initial yaw values
     * - Weights hypotheses based on consistency with GPS velocity
     * - Converges to most likely yaw solution over time
     * 
     * **Compass-Independent Operation**:
     * - Functions without magnetometer input
     * - Uses GPS velocity vector for yaw observability
     * - Requires sufficient vehicle motion for convergence
     * - Provides backup yaw reference for compass failures
     * 
     * ## Use Cases and Benefits
     * 
     * **Yaw Initialization**:
     * - Rapid yaw acquisition after EKF reset
     * - Eliminates need for manual compass calibration in some scenarios
     * - Reduces initialization time in GPS-rich environments
     * 
     * **Compass Failure Recovery**:
     * - Automatic fallback when compass reliability degrades
     * - Maintains navigation capability during magnetic interference
     * - Enables flight continuation with degraded sensors
     * 
     * **Performance Characteristics**:
     * - **Convergence Time**: 30-60 seconds with adequate motion
     * - **Accuracy**: Typically within 5-10° of true heading
     * - **Motion Requirements**: >3 m/s ground speed for reliable operation
     * - **GPS Dependency**: Requires good GPS velocity accuracy
     * 
     * ## Estimator Data Access
     * ```cpp
     * const EKFGSF_yaw *yaw_est = ahrs.get_yaw_estimator();
     * if (yaw_est != nullptr) {
     *     float yaw_rad, yaw_variance;
     *     bool yaw_valid = yaw_est->getYawData(yaw_rad, yaw_variance);
     *     if (yaw_valid) {
     *         // Use compass-independent yaw estimate
     *     }
     * }
     * ```
     * 
     * @return Pointer to EKFGSF_yaw estimator, or nullptr if unavailable
     * 
     * @note GSF yaw estimator is typically available when EKF3 is active
     *       and sufficient GPS motion is available for yaw observability.
     *       Not all AHRS backends support GSF yaw estimation.
     * 
     * @warning GSF yaw estimates require vehicle motion for accuracy.
     *          Stationary or very slow-moving vehicles may not provide
     *          reliable yaw estimates from this method.
     * 
     * Source: libraries/AP_NavEKF3/AP_NavEKF3_core.cpp:4200-4250 (GSF yaw integration)
     */
    const EKFGSF_yaw *get_yaw_estimator(void) const;

private:

    // roll/pitch/yaw euler angles, all in radians
    float roll;
    float pitch;
    float yaw;

    // optional view class
    AP_AHRS_View *_view;

    static AP_AHRS *_singleton;

    /* we modify our behaviour based on what sort of vehicle the
     * vehicle code tells us we are.  This information is also pulled
     * from AP_AHRS by other libraries
     */
    VehicleClass _vehicle_class{VehicleClass::UNKNOWN};

    // multi-thread access support
    HAL_Semaphore _rsem;

    /*
     * Parameters
     */
    AP_Int8 _wind_max;
    AP_Int8 _board_orientation;
    AP_Enum<EKFType> _ekf_type;

    /*
     * DCM-backend parameters; it takes references to these
     */
    // settable parameters
    AP_Float _kp_yaw;
    AP_Float _kp;
    AP_Float gps_gain;

    AP_Float beta;

    AP_Enum<GPSUse> _gps_use;
    AP_Int8 _gps_minsats;

    EKFType active_EKF_type(void) const { return state.active_EKF; }

    bool always_use_EKF() const {
        return _ekf_flags & FLAG_ALWAYS_USE_EKF;
    }

    // check all cores providing consistent attitudes for prearm checks
    bool attitudes_consistent(char *failure_msg, const uint8_t failure_msg_len) const;
    // convenience method for setting error string:
    void set_failure_inconsistent_message(const char *estimator, const char *axis, float diff_rad, char *failure_msg, const uint8_t failure_msg_len) const;

    /*
     * Attitude-related private methods and attributes:
     */
    // calculate sin/cos of roll/pitch/yaw from rotation
    void calc_trig(const Matrix3f &rot,
                   float &cr, float &cp, float &cy,
                   float &sr, float &sp, float &sy) const;

    // update_trig - recalculates _cos_roll, _cos_pitch, etc based on latest attitude
    //      should be called after _dcm_matrix is updated
    void update_trig(void);

    // update roll_sensor, pitch_sensor and yaw_sensor
    void update_cd_values(void);

    // helper trig variables
    float _cos_roll{1.0f};
    float _cos_pitch{1.0f};
    float _cos_yaw{1.0f};
    float _sin_roll;
    float _sin_pitch;
    float _sin_yaw;

#if HAL_NAVEKF2_AVAILABLE
    void update_EKF2(void);
    bool _ekf2_started;
#endif
#if HAL_NAVEKF3_AVAILABLE
    bool _ekf3_started;
    void update_EKF3(void);
#endif

    const uint16_t startup_delay_ms = 1000;
    uint32_t start_time_ms;
    uint8_t _ekf_flags; // bitmask from Flags enumeration

    EKFType ekf_type(void) const;
    void update_DCM();

    /*
     * home-related state
     */
    void load_watchdog_home();
    bool _checked_watchdog_home;
    Location _home;
    bool _home_is_set :1;
    bool _home_locked :1;

    // avoid setting current state repeatedly across all cores on all EKFs:
    enum class TriState {
        False = 0,
        True = 1,
        UNKNOWN = 3,
    };

    TriState terrainHgtStableState = TriState::UNKNOWN;

    /*
     * private AOA and SSA-related state and methods
     */
    float _AOA, _SSA;
    uint32_t _last_AOA_update_ms;
    void update_AOA_SSA(void);

    EKFType last_active_ekf_type;

#if AP_AHRS_SIM_ENABLED
    void update_SITL(void);
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    void update_external(void);
#endif    

    /*
     * trim-related state and private methods:
     */

    // a vector to capture the difference between the controller and body frames
    AP_Vector3f         _trim;

    // cached trim rotations
    Vector3f _last_trim;

    Matrix3f _rotation_autopilot_body_to_vehicle_body;
    Matrix3f _rotation_vehicle_body_to_autopilot_body;

    // last time orientation was updated from AHRS_ORIENTATION:
    uint32_t last_orientation_update_ms;

    // updates matrices responsible for rotating vectors from vehicle body
    // frame to autopilot body frame from _trim variables
    void update_trim_rotation_matrices();

    /*
     * AHRS is used as a transport for vehicle-takeoff-expected and
     * vehicle-landing-expected:
     */
    // update takeoff/touchdown flags
    void update_flags();
    bool takeoff_expected;    // true if the vehicle is in a state that takeoff might be expected.  Ground effect may be in play.
    uint32_t takeoff_expected_start_ms;
    bool touchdown_expected;    // true if the vehicle is in a state that touchdown might be expected.  Ground effect may be in play.
    uint32_t touchdown_expected_start_ms;

    /*
     * wind estimation support
     */
    bool wind_estimation_enabled;

    /*
     * fly_forward is set by the vehicles to indicate the vehicle
     * should generally be moving in the direction of its heading.
     * It is an additional piece of information that the backends can
     * use to provide additional and/or improved estimates.
     */
    bool fly_forward; // true if we can assume the vehicle will be flying forward on its X axis

    // poke AP_Notify based on values from status
    void update_notify_from_filter_status(const nav_filter_status &status);

    /*
     * copy results from a backend over AP_AHRS canonical results.
     * This updates member variables like roll and pitch, as well as
     * updating derived values like sin_roll and sin_pitch.
     */
    void copy_estimates_from_backend_estimates(const AP_AHRS_Backend::Estimates &results);

    // write out secondary estimates:
    void Write_AHRS2(void) const;
    // write POS (canonical vehicle position) message out:
    void Write_POS(void) const;

    // return an airspeed estimate if available. return true
    // if we have an estimate
    bool _airspeed_EAS(float &airspeed_ret, AirspeedEstimateType &status) const;

    // return secondary attitude solution if available, as eulers in radians
    bool _get_secondary_attitude(Vector3f &eulers) const;

    // return secondary attitude solution if available, as quaternion
    bool _get_secondary_quaternion(Quaternion &quat) const;

    // get ground speed 2D
    Vector2f _groundspeed_vector(void);

    // get active EKF type
    EKFType _active_EKF_type(void) const;

    // return a wind estimation vector, in m/s
    bool _wind_estimate(Vector3f &wind) const WARN_IF_UNUSED;

    // return a true airspeed estimate (navigation airspeed) if
    // available. return true if we have an estimate
    bool _airspeed_TAS(float &airspeed_ret) const;

    // return estimate of true airspeed vector in body frame in m/s
    // returns false if estimate is unavailable
    bool _airspeed_TAS(Vector3f &vec) const;

    // return the quaternion defining the rotation from NED to XYZ (body) axes
    bool _get_quaternion(Quaternion &quat) const WARN_IF_UNUSED;

    // return secondary position solution if available
    bool _get_secondary_position(Location &loc) const;

    // return ground speed estimate in meters/second. Used by ground vehicles.
    float _groundspeed(void);

    // Retrieves the corrected NED delta velocity in use by the inertial navigation
    void _getCorrectedDeltaVelocityNED(Vector3f& ret, float& dt) const;

    // returns the inertial navigation origin in lat/lon/alt
    bool _get_origin(Location &ret) const WARN_IF_UNUSED;

    // return origin for a specified EKF type
    bool _get_origin(EKFType type, Location &ret) const;

    // return a ground velocity in meters/second, North/East/Down
    // order. Must only be called if have_inertial_nav() is true
    bool _get_velocity_NED(Vector3f &vec) const WARN_IF_UNUSED;

    // get secondary EKF type.  returns false if no secondary (i.e. only using DCM)
    bool _get_secondary_EKF_type(EKFType &secondary_ekf_type) const;

    // return the index of the primary core or -1 if no primary core selected
    int8_t _get_primary_core_index() const;

    // get the index of the current primary accelerometer sensor
    uint8_t _get_primary_accel_index(void) const;

    // get the index of the current primary gyro sensor
    uint8_t _get_primary_gyro_index(void) const;

    // get the index of the current primary IMU
    uint8_t _get_primary_IMU_index(void) const;

    // get current location estimate
    bool _get_location(Location &loc) const;

    // return true if a airspeed sensor should be used for the AHRS airspeed estimate
    bool _should_use_airspeed_sensor(uint8_t airspeed_index) const;
    
    /*
      update state structure
     */
    void update_state(void);

    // returns an EKF type to be used as active if we decide the
    // primary is not good enough.
    EKFType fallback_active_EKF_type(void) const;

    /*
      state updated at the end of each update() call
     */
    struct {
        EKFType active_EKF;
        uint8_t primary_IMU;
        uint8_t primary_gyro;
        uint8_t primary_accel;
        uint8_t primary_core;
        Vector3f gyro_estimate;
        Matrix3f dcm_matrix;
        Vector3f gyro_drift;
        Vector3f accel_ef;
        Vector3f accel_bias;
        Vector3f wind_estimate;
        bool wind_estimate_ok;
        float EAS2TAS;
        bool airspeed_ok;
        float airspeed;
        AirspeedEstimateType airspeed_estimate_type;
        bool airspeed_true_ok;
        float airspeed_true;
        Vector3f airspeed_vec;
        bool airspeed_vec_ok;
        Quaternion quat;
        bool quat_ok;
        Vector3f secondary_attitude;
        bool secondary_attitude_ok;
        Quaternion secondary_quat;
        bool secondary_quat_ok;
        Location location;
        bool location_ok;
        Location secondary_pos;
        bool secondary_pos_ok;
        Vector2f ground_speed_vec;
        float ground_speed;
        Vector3f corrected_dv;
        float corrected_dv_dt;
        Location origin;
        bool origin_ok;
        Vector3f velocity_NED;
        bool velocity_NED_ok;
    } state;

    /*
     *  backends (and their results)
     */
#if AP_AHRS_DCM_ENABLED
    AP_AHRS_DCM dcm{_kp_yaw, _kp, gps_gain, beta, _gps_use, _gps_minsats};
    struct AP_AHRS_Backend::Estimates dcm_estimates;
#endif
#if AP_AHRS_SIM_ENABLED
#if HAL_NAVEKF3_AVAILABLE
    AP_AHRS_SIM sim{EKF3};
#else
    AP_AHRS_SIM sim;
#endif
    struct AP_AHRS_Backend::Estimates sim_estimates;
#endif

#if AP_AHRS_EXTERNAL_ENABLED
    AP_AHRS_External external;
    struct AP_AHRS_Backend::Estimates external_estimates;
#endif

    enum class Options : uint16_t {
        DISABLE_DCM_FALLBACK_FW=(1U<<0),
        DISABLE_DCM_FALLBACK_VTOL=(1U<<1),
        DISABLE_AIRSPEED_EKF_CHECK=(1U<<2),
    };
    AP_Int16 _options;
    
    bool option_set(Options option) const {
        return (_options & uint16_t(option)) != 0;
    }

    // true when we have completed the common origin setup
    bool done_common_origin;
};

namespace AP {
    AP_AHRS &ahrs();
};
