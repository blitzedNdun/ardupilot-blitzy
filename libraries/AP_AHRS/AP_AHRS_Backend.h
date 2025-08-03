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
 * @file AP_AHRS_Backend.h
 * @brief AHRS (Attitude Heading Reference System) Backend Interface for ArduPilot
 * 
 * @details This file defines the abstract base class interface for AHRS backend implementations
 *          in the ArduPilot autopilot system. The AHRS system provides critical attitude, heading,
 *          and navigation state estimates by fusing inertial sensor data (accelerometers, gyroscopes)
 *          with external reference sources (GPS, compass, airspeed sensors, external navigation).
 * 
 * ## Mathematical Framework
 * 
 * The AHRS backend operates within several coordinate reference frames:
 * - **Body Frame (XYZ)**: Fixed to vehicle with X-forward, Y-right, Z-down
 * - **Earth Frame (NED)**: North-East-Down with respect to WGS84 ellipsoid
 * - **ECEF Frame**: Earth-Centered Earth-Fixed for absolute positioning
 * 
 * ### Attitude Representation
 * 
 * Attitude is represented in multiple mathematical forms:
 * - **Euler Angles**: Roll (φ), Pitch (θ), Yaw (ψ) in radians
 * - **Quaternions**: q = [w, x, y, z] providing singularity-free representation
 * - **Direction Cosine Matrix (DCM)**: 3x3 orthogonal rotation matrix
 * 
 * The transformation from NED to body frame follows:
 * ```
 * [X_body]   [DCM] [N_earth]
 * [Y_body] =      [E_earth]
 * [Z_body]        [D_earth]
 * ```
 * 
 * ### Sensor Fusion Architecture
 * 
 * Backend implementations typically employ Extended Kalman Filters (EKF) or complementary
 * filters to optimally combine sensor measurements with different characteristics:
 * - **High-Rate Inertial**: IMU data at 100-8000Hz for attitude estimation
 * - **Low-Rate Position**: GPS updates at 1-20Hz for position and velocity
 * - **Heading Reference**: Compass/magnetometer at 10-75Hz for yaw estimation
 * - **Airspeed Integration**: Pitot-static sensors for velocity estimation
 * 
 * ## Performance Requirements
 * 
 * AHRS backends must meet stringent real-time performance criteria:
 * - **Update Rate**: Minimum 50Hz, typically 100-400Hz for flight control
 * - **Attitude Accuracy**: <2° RMS error in benign conditions
 * - **Position Accuracy**: GPS-dependent, typically 2-5m CEP (50%)
 * - **Computational Load**: <5% CPU utilization on target hardware
 * - **Memory Usage**: <50KB RAM for state and covariance storage
 * 
 * ## Safety-Critical Design
 * 
 * As a safety-critical component, AHRS backends implement multiple protection mechanisms:
 * - **Sensor Health Monitoring**: Continuous validation of input sensor data
 * - **Consistency Checking**: Cross-validation between multiple sensor sources
 * - **Graceful Degradation**: Automatic fallback to backup estimation methods
 * - **Innovation Monitoring**: Statistical validation of measurement updates
 * - **Watchdog Protection**: Timeout detection for sensor failures
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since 2010
 * 
 * @see AP_AHRS Main AHRS interface and backend management
 * @see AP_NavEKF2 Extended Kalman Filter implementation
 * @see AP_NavEKF3 Advanced EKF with visual-inertial navigation
 * @see AP_AHRS_DCM DCM-based complementary filter implementation
 */

#include <AP_Math/AP_Math.h>
#include <inttypes.h>
#include <AP_Airspeed/AP_Airspeed.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Common/Location.h>
#include <AP_NavEKF/AP_NavEKF_Source.h>

/// @defgroup AHRS_Configuration AHRS Configuration Constants
/// @{

/**
 * @brief Maximum allowable trim angle for AHRS attitude correction
 * @details Limits the maximum trim angle that can be applied to compensate for
 *          mechanical misalignment between the IMU and vehicle reference frame.
 *          Excessive trim angles indicate improper mounting or calibration.
 * @units degrees
 * @range [0, 10.0]
 * @warning Trim angles exceeding this limit may indicate hardware problems
 */
#define AP_AHRS_TRIM_LIMIT 10.0f        // maximum trim angle in degrees

/**
 * @brief Minimum proportional gain for roll/pitch attitude control
 * @details Sets the lower bound for AHRS_RP_P parameter to ensure adequate
 *          attitude correction response. Values below this threshold may result
 *          in sluggish attitude recovery and poor stability.
 * @units dimensionless
 * @range [0.05, 10.0]
 * @note Typical values range from 0.1 to 0.4 depending on vehicle dynamics
 */
#define AP_AHRS_RP_P_MIN   0.05f        // minimum value for AHRS_RP_P parameter

/**
 * @brief Minimum proportional gain for yaw attitude control
 * @details Sets the lower bound for AHRS_YAW_P parameter to ensure adequate
 *          yaw correction response. Lower values may be acceptable for vehicles
 *          with poor yaw authority (e.g., fixed-wing aircraft).
 * @units dimensionless
 * @range [0.05, 5.0]
 * @note May be set lower than roll/pitch gains due to different control authority
 */
#define AP_AHRS_YAW_P_MIN  0.05f        // minimum value for AHRS_YAW_P parameter

/// @}

/**
 * @brief GPS Integration Control Enumeration
 * @details Defines the level of GPS integration within AHRS backends, controlling
 *          how GPS position and velocity measurements are incorporated into the
 *          navigation state estimation process.
 * 
 * ## Operational Implications
 * 
 * The GPS usage setting affects multiple aspects of vehicle operation:
 * - **Navigation Accuracy**: Higher integration levels provide better position estimates
 * - **Sensor Fusion**: Determines GPS weighting in Kalman filter updates
 * - **Failsafe Behavior**: Influences recovery strategies during GPS degradation
 * - **Flight Modes**: Some autonomous modes require specific GPS integration levels
 * 
 * ## Integration Guidelines
 * 
 * ### Disable Mode (0)
 * - **Use Case**: Indoor flight, GPS-denied environments, manual flight only
 * - **Limitations**: No absolute position reference, dead-reckoning navigation only
 * - **Failsafes**: GPS failsafe disabled, reliance on other sensors for position hold
 * - **Performance**: Attitude-only estimation with potential drift over time
 * 
 * ### Enable Mode (1) 
 * - **Use Case**: Standard outdoor operations with horizontal positioning
 * - **Integration**: GPS horizontal position and velocity fully integrated
 * - **Altitude**: Barometric altitude used for vertical reference
 * - **Typical**: Most common setting for general aviation and multirotor operations
 * 
 * ### EnableWithHeight Mode (2)
 * - **Use Case**: Precision applications requiring GPS altitude integration
 * - **Integration**: Full 3D GPS position and velocity with altitude fusion
 * - **Accuracy**: Improved vertical positioning, especially with RTK GPS
 * - **Applications**: Survey, mapping, precision agriculture, search and rescue
 * 
 * @warning Changes to GPS integration settings require careful consideration of
 *          flight mode compatibility and safety implications
 * 
 * @see AP_GPS GPS driver interface and constellation management
 * @see AP_NavEKF_Source Navigation source selection and switching
 */
enum class GPSUse : uint8_t {
    /**
     * @brief GPS integration disabled
     * @details Disables GPS position and velocity updates in AHRS backends.
     *          Navigation relies solely on dead-reckoning from inertial sensors
     *          and other available references (compass, airspeed, rangefinder).
     * @warning Extended operation without GPS will result in position drift
     */
    Disable = 0,
    
    /**
     * @brief GPS horizontal positioning enabled  
     * @details Enables GPS horizontal position and velocity integration while
     *          using barometric altitude for vertical reference. Standard
     *          configuration for most outdoor operations.
     * @note Vertical position estimate may drift without GPS altitude fusion
     */
    Enable  = 1,
    
    /**
     * @brief GPS 3D positioning with altitude enabled
     * @details Enables full 3D GPS position and velocity integration including
     *          GPS altitude fusion. Provides best overall position accuracy
     *          especially with high-quality GPS receivers (RTK, PPK).
     * @note May increase sensitivity to GPS altitude noise in some conditions
     */
    EnableWithHeight = 2,
};

/**
 * @class AP_AHRS_Backend
 * @brief Abstract base class for AHRS (Attitude Heading Reference System) backend implementations
 * 
 * @details The AP_AHRS_Backend class defines the interface contract for all AHRS estimation
 *          algorithms in ArduPilot. Backend implementations provide attitude, heading, position,
 *          and velocity estimates by fusing inertial measurement unit (IMU) data with external
 *          navigation references such as GPS, compass, airspeed sensors, and visual odometry.
 * 
 * ## Backend Architecture
 * 
 * AHRS backends operate within a hierarchical estimation framework:
 * 
 * ```
 * AP_AHRS (Frontend) → AP_AHRS_Backend (Interface) → Concrete Implementation
 *                                                  ├─ AP_AHRS_DCM
 *                                                  ├─ AP_AHRS_NavEKF
 *                                                  └─ Future backends
 * ```
 * 
 * ## Backend Lifecycle
 * 
 * 1. **Initialization Phase** (`init()`):
 *    - Configure sensor interfaces and sampling rates
 *    - Initialize internal state variables and covariance matrices
 *    - Establish coordinate frame alignments and calibration parameters
 *    - Validate sensor connectivity and perform health checks
 * 
 * 2. **Runtime Phase** (`update()`):
 *    - Process high-rate inertial sensor measurements (100-8000 Hz)
 *    - Integrate low-rate position/velocity updates (1-20 Hz)
 *    - Perform measurement prediction and innovation analysis  
 *    - Update state estimates and uncertainty quantification
 *    - Execute sensor health monitoring and failure detection
 * 
 * 3. **State Access Phase** (`get_results()`):
 *    - Provide thread-safe access to current state estimates
 *    - Return measurement uncertainties and health status
 *    - Support interpolation for off-cycle state queries
 * 
 * ## Virtual Method Contracts
 * 
 * ### Pure Virtual Methods (Must Override)
 * - `update()`: Primary estimation update cycle
 * - `get_results()`: State estimate accessor with uncertainty
 * - `pre_arm_check()`: Safety validation before vehicle arming
 * - `reset_gyro_drift()`: Gyro bias estimate reset
 * - `reset()`: Complete state estimator reset
 * - `wind_estimate()`: Environmental wind estimation
 * - `groundspeed_vector()`: 2D ground velocity estimate
 * - `get_vert_pos_rate_D()`: Vertical velocity estimate
 * - `get_origin()`: Navigation coordinate origin
 * - `use_compass()`: Compass integration status
 * - `get_quaternion()`: Attitude quaternion accessor
 * - `healthy()`: Overall backend health status
 * - `send_ekf_status_report()`: Telemetry status reporting
 * - `get_control_limits()`: Vehicle control authority limits
 * 
 * ### Virtual Methods (May Override)
 * - `get_primary_gyro_index()`: Primary gyro sensor selection
 * - `attitudes_consistent()`: Multi-core attitude validation
 * - `check_lane_switch()`: EKF lane switching for fault tolerance
 * - `using_noncompass_for_yaw()`: Alternative yaw reference detection
 * - Backend-specific sensor integration and configuration methods
 * 
 * ## Thread Safety and Real-Time Constraints
 * 
 * Backend implementations must satisfy strict real-time requirements:
 * - **Deterministic Execution**: Update cycles must complete within deadline
 * - **Thread Safety**: State access must be atomic or properly synchronized
 * - **Memory Management**: No dynamic allocation during runtime operation
 * - **Interrupt Tolerance**: Handle sensor interrupt contexts safely
 * 
 * ## Safety-Critical Design Requirements
 * 
 * As flight-critical software, backends must implement robust failure handling:
 * 
 * ### Sensor Fault Tolerance
 * - **Redundancy Management**: Automatic switching between sensor instances
 * - **Degraded Mode Operation**: Graceful capability reduction during failures
 * - **Innovation Monitoring**: Statistical validation of measurement consistency
 * - **Watchdog Protection**: Recovery from backend computation failures
 * 
 * ### State Validation
 * - **Plausibility Checking**: Rejection of physically impossible estimates
 * - **Consistency Validation**: Cross-checking between estimation cores
 * - **Uncertainty Quantification**: Honest reporting of estimate confidence
 * - **Bias Monitoring**: Detection of systematic sensor errors
 * 
 * ### Failsafe Integration
 * - **Pre-arm Safety**: Comprehensive validation before flight operations
 * - **In-flight Monitoring**: Continuous health assessment and degradation detection
 * - **Emergency Fallback**: Maintain basic attitude estimation during compound failures
 * - **Recovery Procedures**: Systematic restoration after transient failures
 * 
 * ## Implementation Guidelines
 * 
 * When implementing a new AHRS backend:
 * 
 * 1. **Sensor Integration**: Use AP_InertialSensor and AP_GPS interfaces
 * 2. **Parameter Management**: Leverage AP_Param for user configuration
 * 3. **Logging Integration**: Implement comprehensive telemetry and debugging
 * 4. **Performance Optimization**: Target <5% CPU utilization on embedded hardware
 * 5. **Testing Validation**: Support SITL simulation and automated testing
 * 
 * @warning Backend implementations directly affect vehicle safety and must undergo
 *          rigorous validation before deployment in operational systems
 * 
 * @note This class cannot be instantiated directly - only concrete implementations
 *       should be used through the AP_AHRS frontend interface
 * 
 * @see AP_AHRS Main AHRS interface and backend selector
 * @see AP_AHRS_DCM Direction Cosine Matrix complementary filter implementation  
 * @see AP_NavEKF2 Extended Kalman Filter with basic sensor fusion
 * @see AP_NavEKF3 Advanced EKF with visual-inertial navigation support
 * 
 * @since ArduPilot 2.0
 * @version 4.0
 */
class AP_AHRS_Backend
{
public:

    /**
     * @brief Default constructor for AHRS backend
     * @details Initializes the backend interface with default values.
     *          Concrete implementations should perform minimal initialization
     *          here and defer heavy setup to the init() method.
     * @note This constructor should not access hardware or perform I/O operations
     */
    AP_AHRS_Backend() {}

    /**
     * @brief Virtual destructor for proper cleanup
     * @details Ensures proper cleanup of derived class resources when
     *          backend instances are destroyed through base class pointers.
     *          Concrete implementations should release any allocated resources.
     */
    virtual ~AP_AHRS_Backend() {}

    // Prevent copying to avoid resource management issues
    CLASS_NO_COPY(AP_AHRS_Backend);

    /**
     * @struct Estimates  
     * @brief Comprehensive state estimate output from AHRS backends
     * 
     * @details This structure contains the complete navigation state estimate produced
     *          by AHRS backends, including attitude, position, velocity, and sensor
     *          bias estimates with associated uncertainty and validity indicators.
     * 
     * ## Coordinate Frame Conventions
     * 
     * All estimates follow standard ArduPilot coordinate frame definitions:
     * - **Body Frame**: X-forward, Y-right, Z-down relative to vehicle
     * - **Earth Frame**: North-East-Down (NED) relative to WGS84 ellipsoid  
     * - **Navigation Frame**: Typically NED aligned with local geographic grid
     * 
     * ## Data Validation Requirements
     * 
     * Backend implementations must ensure all estimates satisfy physical constraints:
     * - **Attitude Angles**: Valid range checking and singularity avoidance
     * - **DCM Orthogonality**: Rotation matrix must maintain orthonormal properties
     * - **Velocity Limits**: Estimates must respect vehicle performance envelopes
     * - **Bias Stability**: Sensor bias estimates must remain within plausible bounds
     * 
     * @warning Critical safety data - all consumers must validate estimates before use
     * @note Structure fields are updated atomically by backend implementations
     */
    struct Estimates {
        /**
         * @brief Vehicle roll angle estimate
         * @details Roll angle (φ) representing rotation about the vehicle's longitudinal (X) axis.
         *          Positive roll indicates right wing down for fixed-wing aircraft or
         *          rightward tilt for rotorcraft. 
         * @units radians
         * @range [-π, +π]
         * @accuracy Typically ±2° RMS in benign flight conditions
         * @update_rate 50-400 Hz depending on backend implementation
         * @validation Must be finite, within physical limits for vehicle type
         * @note Derived from IMU integration with external attitude references
         */
        float roll_rad;
        
        /**
         * @brief Vehicle pitch angle estimate  
         * @details Pitch angle (θ) representing rotation about the vehicle's lateral (Y) axis.
         *          Positive pitch indicates nose up attitude for both fixed-wing and rotorcraft.
         * @units radians
         * @range [-π/2, +π/2] for most vehicle types
         * @accuracy Typically ±2° RMS in benign flight conditions
         * @update_rate 50-400 Hz depending on backend implementation  
         * @validation Must be finite, within vehicle operational envelope
         * @warning Excessive pitch angles may indicate attitude estimate divergence
         */
        float pitch_rad;
        
        /**
         * @brief Vehicle yaw angle estimate
         * @details Yaw angle (ψ) representing rotation about the vehicle's vertical (Z) axis.
         *          Typically referenced to magnetic or true north depending on configuration.
         *          Angle increases clockwise when viewed from above (NED convention).
         * @units radians
         * @range [-π, +π] with wrapping at boundaries
         * @accuracy Depends on magnetic declination and compass calibration quality
         * @update_rate 10-400 Hz, limited by compass update rate in many implementations
         * @validation Must be finite, consistent with compass/GPS track when available
         * @note May be referenced to magnetic north, GPS track, or external heading source
         */
        float yaw_rad;
        
        /**
         * @brief Direction Cosine Matrix (DCM) for coordinate transformation
         * @details 3x3 orthogonal rotation matrix transforming vectors from Earth frame (NED)
         *          to body frame (XYZ). Provides singularity-free attitude representation
         *          and efficient coordinate transformations for flight control algorithms.
         * 
         * Matrix structure:
         * ```
         * [m.a.x  m.a.y  m.a.z]   [Xx  Xy  Xz]
         * [m.b.x  m.b.y  m.b.z] = [Yx  Yy  Yz]  
         * [m.c.x  m.c.y  m.c.z]   [Zx  Zy  Zz]
         * ```
         * 
         * Where each row represents a body axis direction in Earth frame coordinates.
         * @units dimensionless (direction cosines)
         * @validation Must maintain orthogonality: det(DCM) = 1, DCM * DCM^T = I
         * @accuracy Derived from Euler angles, inherits their accuracy characteristics
         * @performance Optimized for real-time coordinate transformations
         * @note Preferred over Euler angles for control loops to avoid gimbal lock
         */
        Matrix3f dcm_matrix;
        
        /**
         * @brief Estimated gyroscope measurements corrected for bias and noise
         * @details Body-frame angular velocity estimate with gyro bias and noise removed.
         *          Represents the vehicle's true rotational rates about body axes.
         *          Used primarily for control system feedback and rate limiting.
         * @units radians/second  
         * @range Vehicle-dependent, typically ±10 rad/s for most platforms
         * @accuracy Limited by gyro noise floor and bias stability
         * @update_rate High rate (100-8000 Hz) to support control loops
         * @validation Must be finite, within physical rotation rate limits
         * @note [X, Y, Z] = [roll_rate, pitch_rate, yaw_rate] in body frame
         */
        Vector3f gyro_estimate;
        
        /**
         * @brief Current gyroscope bias estimate for drift compensation
         * @details Estimated systematic error (bias) in gyroscope measurements that
         *          accumulates due to temperature, aging, and manufacturing variations.
         *          Actively estimated and removed from raw gyro measurements.
         * @units radians/second
         * @range Typically ±0.1 rad/s for consumer-grade IMUs
         * @stability Should evolve slowly, rapid changes indicate estimation problems
         * @update_rate Slowly varying, updated at 1-50 Hz depending on backend
         * @validation Must remain within plausible bias bounds for sensor type
         * @note Critical for long-duration flights to prevent attitude drift
         */
        Vector3f gyro_drift;
        
        /**
         * @brief Acceleration estimate in Earth frame coordinates
         * @details Specific force vector in Earth frame (NED) with gravity removed.
         *          Represents vehicle acceleration due to thrust, drag, and external forces.
         *          Used for navigation, control, and performance monitoring.
         * @units meters/second²
         * @range Vehicle-dependent, typically ±50 m/s² for most aircraft
         * @accuracy Limited by accelerometer noise and attitude estimate quality  
         * @update_rate 50-400 Hz depending on navigation requirements
         * @validation Must be finite, consistent with vehicle performance envelope
         * @note Gravity component removed, represents net acceleration excluding Earth's gravity
         */
        Vector3f accel_ef;
        
        /**
         * @brief Accelerometer bias estimate for systematic error compensation
         * @details Estimated systematic error in accelerometer measurements due to
         *          manufacturing tolerances, temperature effects, and long-term drift.
         *          Continuously estimated and subtracted from raw accelerometer data.
         * @units meters/second²
         * @range Typically ±2 m/s² for consumer-grade accelerometers
         * @stability Should remain relatively constant, rapid changes indicate problems
         * @update_rate Slowly varying, updated at 1-50 Hz
         * @validation Must remain within expected bias bounds for accelerometer type
         * @warning Large bias estimates may indicate poor calibration or sensor degradation
         */
        Vector3f accel_bias;
        
        /**
         * @brief Current estimated geographic location
         * @details Geographic position estimate including latitude, longitude, altitude
         *          with associated reference frame information. Altitude reference frame
         *          may be absolute (MSL), relative to home, or relative to terrain.
         * @units Location class: lat/lng in 1E7 degrees, altitude in centimeters
         * @accuracy GPS-dependent when available, typically 2-5m CEP (50%)
         * @update_rate Limited by position sensor update rates (1-20 Hz typically)
         * @validation Coordinates must be within valid Earth coordinate bounds
         * @see Location class for detailed coordinate handling and frame conversions
         */
        Location location;
        
        /**
         * @brief Location estimate validity flag
         * @details Indicates whether the location estimate is currently valid and
         *          suitable for navigation use. Invalid location may result from
         *          GPS outages, initialization periods, or estimation failures.
         * @values true = location estimate valid, false = location estimate invalid/unavailable
         * @update_rate Updated synchronously with location estimate
         * @validation Must be checked before using location data for navigation
         * @warning Flight modes requiring position should verify this flag before operation
         */
        bool location_valid;
        
        /**
         * @brief Safe accessor for location estimate with validity checking
         * @details Provides thread-safe access to location estimate with integrated
         *          validity checking. Prevents use of invalid location data that
         *          could compromise vehicle safety.
         * 
         * @param[out] loc Location structure to populate with current estimate
         * @returns true if location is valid and was successfully copied, false otherwise
         * 
         * @note This method is thread-safe and should be preferred over direct field access
         * @warning Always check return value before using location data for navigation
         * 
         * Example usage:
         * ```cpp
         * Location current_pos;
         * if (estimates.get_location(current_pos)) {
         *     // Safe to use current_pos for navigation
         *     navigate_to_location(current_pos);
         * } else {
         *     // Location invalid - use fallback navigation method
         *     handle_position_unavailable();
         * }
         * ```
         */
        bool get_location(Location &loc) const {
            loc = location;
            return location_valid;
        };
    };

    /**
     * @brief Initialize AHRS backend with sensor configuration and calibration
     * @details Performs complete backend initialization including sensor interface setup,
     *          coordinate frame alignment, calibration data loading, and initial state
     *          estimation. Must be called before any other backend methods.
     * 
     * ## Initialization Sequence
     * 
     * The initialization process typically includes:
     * 1. **Sensor Interface Setup**: Configure IMU, GPS, compass sampling rates and filters
     * 2. **Coordinate Frame Alignment**: Establish body-to-sensor coordinate transformations
     * 3. **Calibration Data Loading**: Load sensor calibration parameters from persistent storage
     * 4. **Initial State Estimation**: Establish initial attitude and position estimates
     * 5. **Filter Initialization**: Initialize state covariance matrices and process noise
     * 6. **Health Monitoring Setup**: Configure sensor fault detection thresholds
     * 
     * ## Hardware Configuration
     * 
     * Backend implementations must configure:
     * - **IMU Orientation**: Board rotation and axis alignment corrections
     * - **Sampling Rates**: Optimize sensor polling rates for performance/accuracy balance
     * - **Filter Settings**: Configure low-pass filters and notch filters for vibration rejection
     * - **Redundancy Management**: Set up primary/backup sensor switching logic
     * 
     * ## Performance Considerations
     * 
     * - **Blocking Operation**: This method may block for several seconds during calibration
     * - **Memory Allocation**: All dynamic memory should be allocated during initialization
     * - **Hardware Access**: Direct hardware configuration should occur only during init
     * - **Error Handling**: Initialization failures should be clearly reported and logged
     * 
     * @pre Hardware abstraction layer (HAL) must be initialized
     * @pre Parameter system must be available for configuration loading
     * @post Backend is ready for update() calls at configured rate
     * @post All sensors are configured and health monitoring is active
     * 
     * @warning Initialization failure may compromise vehicle safety - validate thoroughly
     * @note This method is called once during system startup, not during runtime
     * 
     * @see AP_InertialSensor::init() IMU subsystem initialization
     * @see AP_Compass::init() Magnetometer subsystem initialization  
     * @see AP_GPS::init() GPS subsystem initialization
     */
    virtual void init();

    /**
     * @brief Get the index of the current primary gyroscope sensor
     * @details Returns the sensor instance index of the gyroscope currently being
     *          used as the primary attitude reference. This information is critical
     *          for sensor health monitoring, calibration procedures, and debugging.
     * 
     * ## Sensor Selection Logic
     * 
     * The primary gyro selection considers:
     * - **Sensor Health**: Only healthy, calibrated sensors are eligible
     * - **Update Rate**: Preference for sensors with higher update rates
     * - **Noise Characteristics**: Selection based on sensor noise floors and stability
     * - **User Configuration**: Respect user-specified sensor priorities when valid
     * - **Failover Logic**: Automatic switching during sensor failures
     * 
     * ## Usage Scenarios
     * 
     * Primary gyro index is used for:
     * - **Calibration Procedures**: Targeting calibration to active sensor
     * - **Sensor Health Monitoring**: Focused monitoring of critical sensor
     * - **Debugging and Logging**: Identifying sensor source for recorded data
     * - **Performance Analysis**: Correlating flight performance with sensor characteristics
     * 
     * @returns Index of primary gyroscope sensor (0-based)
     * @retval 0 Default when no inertial sensor subsystem available
     * @retval 0-7 Valid sensor index range for systems with multiple IMUs
     * 
     * @note Index corresponds to AP_InertialSensor gyro instance numbering
     * @note Return value may change during flight due to sensor failover
     * @warning Invalid index indicates system configuration problems
     * 
     * @see AP_InertialSensor::get_first_usable_gyro() Primary sensor selection
     * @see AP_InertialSensor::get_gyro_health() Sensor health status
     */
    virtual uint8_t get_primary_gyro_index(void) const {
#if AP_INERTIALSENSOR_ENABLED
        return AP::ins().get_first_usable_gyro();
#else
        return 0;
#endif
    }

    /// @name Core Estimation Methods
    /// @{
    
    /**
     * @brief Primary state estimation update cycle (PURE VIRTUAL)
     * @details Performs the main sensor fusion and state estimation update cycle.
     *          This method must be called at a consistent, high rate to maintain
     *          accurate attitude and navigation estimates. All sensor measurements
     *          are processed and the internal state estimate is updated.
     * 
     * ## Update Cycle Operations
     * 
     * Each update cycle typically performs:
     * 1. **Sensor Data Collection**: Read latest IMU, GPS, compass, airspeed measurements
     * 2. **Measurement Prediction**: Predict expected sensor readings based on current state
     * 3. **Innovation Calculation**: Compute differences between predicted and measured values
     * 4. **Innovation Validation**: Statistical testing to detect and reject outlier measurements
     * 5. **State Update**: Apply Kalman filter or complementary filter corrections
     * 6. **Uncertainty Propagation**: Update state covariance matrices and confidence bounds
     * 7. **Health Monitoring**: Assess sensor and estimator health status
     * 8. **Constraint Enforcement**: Apply physical constraints and limit checking
     * 
     * ## Real-Time Performance Requirements
     * 
     * - **Update Rate**: Must support 50-400 Hz operation depending on vehicle requirements
     * - **Execution Time**: Must complete within allocated time slice (typically <2.5ms)
     * - **Deterministic Timing**: Execution time must be predictable for real-time scheduling
     * - **Memory Access**: No dynamic memory allocation during runtime updates
     * - **Interrupt Safety**: Must handle sensor interrupt contexts properly
     * 
     * ## Thread Safety Considerations
     * 
     * Update method must ensure:
     * - **Atomic State Updates**: State transitions must be atomic relative to get_results()
     * - **Consistent Timestamps**: All estimates must have consistent temporal references
     * - **Interrupt Handling**: Proper handling of sensor interrupts during estimation
     * - **Concurrent Access**: Safe concurrent access to shared sensor data structures
     * 
     * ## Error Handling Requirements
     * 
     * Robust implementations must handle:
     * - **Sensor Failures**: Graceful degradation when sensors become unavailable
     * - **Numerical Issues**: Protection against matrix singularities and overflow conditions
     * - **Timing Violations**: Recovery from missed update cycles or timing jitter
     * - **State Divergence**: Detection and recovery from estimator divergence
     * 
     * @pre Backend must be initialized via init() method
     * @pre Sensor subsystems must be actively providing measurements
     * @post Internal state estimate updated with latest sensor information
     * @post Health status updated based on sensor and estimator performance
     * 
     * @warning This method is called at high rate - optimize for computational efficiency
     * @warning State estimation errors directly affect vehicle safety and performance
     * @note Implementation must be real-time safe with bounded execution time
     * 
     * @see get_results() Thread-safe access to updated state estimates
     * @see healthy() Backend health status after update processing
     */
    virtual void update() = 0;

    /**
     * @brief Retrieve current state estimates from backend (PURE VIRTUAL)
     * @details Provides thread-safe access to the complete current navigation state
     *          estimate including attitude, position, velocity, and uncertainty information.
     *          This method should return the most recent stable estimate available.
     * 
     * ## State Estimate Contents
     * 
     * The returned Estimates structure contains:
     * - **Attitude Information**: Roll, pitch, yaw angles and direction cosine matrix
     * - **Angular Rates**: Bias-corrected gyroscope estimates for vehicle rotation rates
     * - **Sensor Bias Estimates**: Current gyroscope and accelerometer bias corrections
     * - **Position/Location**: Geographic position with validity and uncertainty flags
     * - **Acceleration**: Earth-frame specific force estimates with gravity removed
     * 
     * ## Thread Safety Guarantees
     * 
     * This method must provide:
     * - **Atomic Access**: All fields in Estimates must represent a consistent snapshot
     * - **Non-blocking Operation**: Must not block waiting for sensor data or computation
     * - **Concurrent Safety**: Safe to call concurrently with update() method
     * - **Temporal Consistency**: All estimates must correspond to the same time epoch
     * 
     * ## Data Quality Assurance
     * 
     * Returned estimates must satisfy:
     * - **Physical Constraints**: All values within physically realizable bounds
     * - **Mathematical Validity**: No NaN, infinity, or other invalid floating-point values
     * - **Coordinate Frame Consistency**: All vectors expressed in documented reference frames
     * - **Uncertainty Bounds**: Confidence intervals that reflect actual estimation accuracy
     * 
     * ## Performance Considerations
     * 
     * - **Low Latency**: Should return most recent estimate with minimal processing delay
     * - **High Frequency Access**: Must support calls at 50+ Hz for real-time control
     * - **Minimal Overhead**: Avoid expensive computations in this accessor method
     * - **Cache Efficiency**: Optimize memory layout for efficient access patterns
     * 
     * @param[out] results Structure to populate with current state estimates
     * 
     * @pre Backend initialization completed and update() called at least once
     * @pre results parameter points to valid Estimates structure
     * @post results contains current state estimate with validity flags
     * @post All fields in results represent consistent temporal snapshot
     * 
     * @warning Always validate returned estimates before use in safety-critical applications
     * @note This method should not perform heavy computations - use cached results
     * @note Calling frequency may be higher than update rate for interpolated estimates
     * 
     * @see Estimates Structure documentation for field definitions and validation
     * @see healthy() Overall backend health status
     * @see update() Primary estimation update that produces results
     */
    virtual void get_results(Estimates &results) = 0;
    
    /// @}

    /// @name Safety and Pre-flight Validation  
    /// @{
    
    /**
     * @brief Comprehensive pre-flight safety validation (PURE VIRTUAL)
     * @details Performs thorough validation of AHRS backend health and configuration
     *          before allowing vehicle arming. This safety-critical method ensures
     *          that the navigation system is functioning properly and provides
     *          adequate accuracy for safe flight operations.
     * 
     * ## Validation Categories
     * 
     * Pre-arm checks typically validate:
     * 
     * ### Sensor Health Assessment
     * - **IMU Status**: Gyroscope and accelerometer calibration and health
     * - **Compass Calibration**: Magnetometer offsets and interference levels  
     * - **GPS Performance**: Satellite count, position dilution, accuracy metrics
     * - **Airspeed Sensor**: Calibration and reading plausibility (if equipped)
     * - **Barometer Health**: Pressure sensor functionality and noise levels
     * 
     * ### Estimation Quality Verification
     * - **Filter Convergence**: EKF initialization and covariance matrix stability
     * - **Innovation Consistency**: Measurement residuals within expected bounds
     * - **Attitude Accuracy**: Attitude estimate consistency across multiple cores
     * - **Position Accuracy**: GPS-based position estimate quality assessment
     * - **Velocity Consistency**: Velocity estimates from multiple sources agreement
     * 
     * ### Configuration Validation
     * - **Parameter Sanity**: Critical configuration parameters within valid ranges
     * - **Coordinate Frames**: Proper coordinate frame transformations configured
     * - **Sensor Alignment**: IMU board orientation and axis alignment verification
     * - **Magnetic Declination**: Proper magnetic variation configuration for location
     * 
     * ### Position-Dependent Checks (when requires_position = true)
     * - **GPS Lock Quality**: Sufficient satellite constellation and HDOP
     * - **Home Position**: Valid home location set for return-to-launch functionality
     * - **Origin Validity**: EKF origin properly established for local navigation
     * - **Position Accuracy**: GPS position estimate meets requirements for autonomous flight
     * 
     * ## Failure Message Requirements
     * 
     * When checks fail, the failure message should:
     * - **Be Specific**: Clearly identify which check failed and why
     * - **Be Actionable**: Provide guidance on how to resolve the issue
     * - **Be User-Friendly**: Use terminology understandable to operators
     * - **Be Concise**: Fit within the provided buffer length limits
     * 
     * ## Safety Philosophy
     * 
     * Pre-arm checks implement a "fail-safe" philosophy:
     * - **Conservative Approach**: Err on the side of caution when assessment is ambiguous
     * - **Clear Pass/Fail**: Avoid marginal conditions that could lead to in-flight failures  
     * - **Comprehensive Coverage**: Check all aspects that could affect flight safety
     * - **Consistent Standards**: Apply same validation criteria across all vehicle types
     * 
     * @param[in] requires_position true if horizontal position estimation is required for intended flight mode
     * @param[out] failure_msg Buffer to populate with human-readable failure description
     * @param[in] failure_msg_len Maximum length of failure message including null terminator
     * 
     * @returns true if all pre-arm checks pass and vehicle is safe to arm, false otherwise
     * @retval true All systems healthy and ready for flight operations
     * @retval false One or more critical issues detected, failure_msg populated with details
     * 
     * @pre Backend must be initialized and actively updating
     * @pre failure_msg must point to valid buffer of at least failure_msg_len bytes
     * @post failure_msg contains descriptive error message if return value is false
     * @post failure_msg is null-terminated and within length limits
     * 
     * @warning Vehicle must not be permitted to arm if this method returns false
     * @warning Inadequate pre-arm checks can lead to in-flight emergencies and crashes
     * @note Position requirements vary by intended flight mode and operational environment
     * @note Check execution time should be minimized as this blocks arming sequence
     * 
     * @see attitudes_consistent() Multi-core attitude validation
     * @see healthy() Overall backend health status
     * @see AP_Arming::pre_arm_checks() System-wide pre-flight validation
     */
    virtual bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const = 0;

    /**
     * @brief Validate attitude estimate consistency across multiple estimation cores
     * @details For systems with multiple AHRS backends or EKF cores, this method
     *          validates that attitude estimates from different sources are consistent
     *          within acceptable tolerances. Inconsistent attitudes may indicate
     *          sensor failures, calibration issues, or backend algorithm problems.
     * 
     * ## Consistency Validation Approach
     * 
     * Multi-core attitude validation typically checks:
     * - **Angular Differences**: Roll, pitch, yaw angle differences between cores
     * - **Rate Consistency**: Angular rate estimate agreement between implementations
     * - **Uncertainty Bounds**: Attitude estimates within declared uncertainty bounds
     * - **Temporal Stability**: Consistency maintained over time, not just instantaneously
     * 
     * ## Tolerance Criteria
     * 
     * Typical consistency tolerances:
     * - **Roll/Pitch**: <5° difference between cores under normal conditions
     * - **Yaw**: <10° difference (may be larger due to magnetic field variations)
     * - **Angular Rates**: <0.1 rad/s difference in steady-state flight
     * - **Trend Correlation**: Attitude changes should track between cores
     * 
     * ## Failure Scenarios
     * 
     * Attitude inconsistency may indicate:
     * - **Sensor Calibration Issues**: Poor gyro or accelerometer calibration
     * - **Magnetic Interference**: Compass corruption affecting one core
     * - **Algorithm Divergence**: EKF divergence in one estimation core
     * - **Hardware Failure**: IMU or other sensor hardware malfunction
     * - **Vibration Effects**: Excessive mechanical vibration affecting sensors
     * 
     * ## Default Implementation Behavior
     * 
     * Base class returns true (consistent) as many systems have only single cores.
     * Backends with multiple estimation cores should override this method to
     * perform actual consistency validation appropriate for their architecture.
     * 
     * @param[out] failure_msg Buffer to populate with inconsistency description
     * @param[in] failure_msg_len Maximum length of failure message including null terminator
     * 
     * @returns true if attitude estimates are consistent across cores, false otherwise
     * @retval true All attitude estimates agree within acceptable tolerances
     * @retval false Significant attitude inconsistency detected, see failure_msg for details
     * 
     * @pre Multiple estimation cores must be active and providing attitude estimates
     * @pre failure_msg must point to valid buffer of at least failure_msg_len bytes
     * @post failure_msg contains descriptive error message if return value is false
     * @post Inconsistent cores may be flagged for automatic switching or warnings
     * 
     * @warning Large attitude inconsistencies may indicate serious hardware or software problems
     * @note Single-core systems should return true (base class behavior)
     * @note This check may be performed continuously during flight for health monitoring
     * 
     * @see pre_arm_check() Comprehensive pre-flight validation
     * @see check_lane_switch() EKF core switching for fault tolerance
     * @see AP_NavEKF::cores_healthy() EKF core health assessment
     */
    virtual bool attitudes_consistent(char *failure_msg, const uint8_t failure_msg_len) const { return true; }
    
    /// @}

    /// @name Fault Tolerance and Sensor Switching
    /// @{
    
    /**
     * @brief Evaluate and perform EKF lane switching to avoid failsafe activation
     * @details Assesses the health of multiple EKF estimation cores and performs
     *          lane switching when necessary to maintain navigation performance
     *          and avoid triggering EKF failsafe conditions. This proactive approach
     *          helps maintain flight safety during sensor degradation scenarios.
     * 
     * ## Lane Switching Logic
     * 
     * The lane switching evaluation considers:
     * - **Innovation Analysis**: Innovation magnitude and consistency across cores
     * - **Covariance Assessment**: State uncertainty and filter convergence status  
     * - **Sensor Health**: Primary sensor availability and quality metrics
     * - **Switching Hysteresis**: Prevent rapid oscillation between estimation cores
     * - **Performance History**: Track record of each core's estimation accuracy
     * 
     * ## Switching Decision Criteria
     * 
     * Lane switches are triggered by:
     * - **Primary Core Degradation**: Innovation values exceeding safety thresholds
     * - **Sensor Failures**: Loss of critical sensors (GPS, compass, airspeed)
     * - **Navigation Accuracy**: Position/velocity estimates becoming unreliable
     * - **Filter Divergence**: Covariance matrix growing beyond acceptable bounds
     * - **Consistency Failures**: Attitude estimates inconsistent between cores
     * 
     * ## Switching Process
     * 
     * When lane switching is performed:
     * 1. **Candidate Evaluation**: Assess health of available backup cores
     * 2. **State Alignment**: Minimize discontinuities during core transition
     * 3. **Uncertainty Reset**: Adjust confidence bounds for new core
     * 4. **Monitoring Setup**: Enhanced monitoring during transition period
     * 5. **Logging/Telemetry**: Record switching event for analysis
     * 
     * ## Default Implementation
     * 
     * Base class provides empty implementation as not all backends support
     * multiple estimation cores. Backends with multi-core capability should
     * override this method to implement appropriate switching logic.
     * 
     * @pre Multiple EKF cores must be available and initialized
     * @pre Backend must be actively updating and monitoring core health
     * @post Active EKF core may be changed to healthier alternative
     * @post Switching event logged for post-flight analysis
     * 
     * @warning Improper lane switching can cause navigation discontinuities
     * @note This method is called continuously during flight for proactive monitoring
     * @note Single-core backends may provide empty implementation
     * 
     * @see attitudes_consistent() Multi-core consistency validation
     * @see healthy() Overall backend health assessment
     * @see AP_NavEKF::check_lane_switch_feasibility() EKF-specific switching logic
     */
    virtual void check_lane_switch(void) {}

    /**
     * @brief Check if non-compass sensor is providing yaw reference
     * @details Determines whether the backend is using alternative yaw reference
     *          sources such as GPS course, optical flow, or external navigation
     *          instead of or in addition to traditional compass measurements.
     *          This information allows compass pre-arm checks to be bypassed
     *          when alternative yaw sources provide adequate heading reference.
     * 
     * ## Alternative Yaw Sources
     * 
     * Non-compass yaw references include:
     * - **GPS Course**: Ground track from GPS velocity when moving
     * - **Dual-Antenna GPS**: GPS compass using multiple GPS receivers
     * - **Optical Flow**: Visual odometry providing heading information
     * - **External Navigation**: External navigation system (motion capture, SLAM)
     * - **Visual-Inertial Odometry**: Camera-based navigation with IMU fusion
     * - **Wheel Odometry**: Ground vehicle odometry from wheel encoders
     * 
     * ## Operational Implications
     * 
     * When non-compass yaw is active:
     * - **Compass Pre-arm**: Compass calibration checks may be relaxed or bypassed
     * - **Magnetic Declination**: May not be required depending on yaw source
     * - **Indoor Flight**: Enables operation in GPS-denied, magnetically disturbed environments
     * - **Precision Operations**: Alternative sources may provide higher accuracy than compass
     * 
     * ## Validation Requirements
     * 
     * Alternative yaw sources must demonstrate:
     * - **Sufficient Accuracy**: Heading accuracy adequate for intended operations
     * - **Update Rate**: Sufficient update frequency for vehicle control requirements  
     * - **Reliability**: Consistent availability and fault tolerance
     * - **Coverage**: Adequate performance across operational envelope
     * 
     * @returns true if non-compass sensor is primary yaw source, false if compass-dependent
     * @retval true Alternative yaw source active, compass pre-arm checks may be bypassed
     * @retval false Compass is primary yaw source, full compass validation required
     * 
     * @pre Backend must be initialized and actively estimating yaw
     * @post Return value reflects current yaw source configuration
     * 
     * @note Return value may change during flight as sensor availability changes
     * @note This method is consulted during pre-arm checks and flight mode validation
     * @warning Alternative yaw sources must be thoroughly validated before deployment
     * 
     * @see using_extnav_for_yaw() External navigation yaw source detection
     * @see use_compass() Compass integration status
     * @see AP_Compass::pre_arm_checks() Compass validation procedures
     */
    virtual bool using_noncompass_for_yaw(void) const { return false; }

    /**
     * @brief Check if external navigation system is providing yaw reference  
     * @details Determines whether an external navigation system (such as motion
     *          capture, SLAM, or visual-inertial odometry) is actively providing
     *          yaw/heading information to the AHRS backend. This allows for
     *          specialized handling of external navigation integration.
     * 
     * ## External Navigation Sources
     * 
     * External yaw sources include:
     * - **Motion Capture Systems**: OptiTrack, Vicon, or similar precision tracking
     * - **Visual SLAM**: Simultaneous localization and mapping systems
     * - **RTK GPS Compass**: High-precision GPS with dual antennas
     * - **Total Station**: Surveying equipment providing precise positioning
     * - **Computer Vision**: Visual odometry with known landmarks
     * - **Robotic Navigation**: ROS-based navigation stacks with pose estimation
     * 
     * ## Integration Characteristics
     * 
     * External navigation typically provides:
     * - **High Accuracy**: Often superior to onboard sensors in controlled environments
     * - **Absolute Reference**: True north or fixed coordinate frame reference
     * - **Low Update Rate**: May update slower than onboard sensors (1-30 Hz)
     * - **Environment Dependence**: May require specific infrastructure or conditions
     * 
     * ## Operational Considerations
     * 
     * When external navigation provides yaw:
     * - **Sensor Redundancy**: Onboard compass may serve as backup reference
     * - **Environment Limitations**: Performance may degrade outside calibrated space
     * - **Latency Compensation**: May require prediction/interpolation for real-time control
     * - **Coordinate Alignment**: Ensure proper alignment between external and body frames
     * 
     * @returns true if external navigation provides yaw, false if using onboard sensors
     * @retval true External navigation system actively providing yaw reference
     * @retval false Relying on onboard sensors (compass, GPS) for yaw estimation
     * 
     * @pre Backend must be initialized with external navigation interface configured
     * @pre External navigation system must be active and providing measurements
     * @post Return value reflects current external navigation integration status
     * 
     * @note This is a subset of using_noncompass_for_yaw() specifically for external systems
     * @note External navigation availability may change during flight
     * @warning Loss of external navigation may require automatic fallback to onboard sensors
     * 
     * @see using_noncompass_for_yaw() General non-compass yaw source detection
     * @see AP_ExternalAHRS External AHRS interface and integration
     * @see AP_VisualOdom Visual odometry integration
     */
    virtual bool using_extnav_for_yaw(void) const { return false; }

    /**
     * @brief Request EKF yaw angle reset to avoid lane switching or failsafe
     * @details Initiates a controlled yaw angle reset within the active EKF core
     *          to realign heading estimates when significant yaw inconsistencies
     *          are detected. This proactive correction can prevent the need for
     *          more disruptive lane switching or EKF failsafe activation.
     * 
     * ## Reset Scenarios
     * 
     * Yaw resets are requested when:
     * - **Compass Interference**: Temporary magnetic field disturbances detected
     * - **GPS/Compass Divergence**: Heading estimates from different sources disagree
     * - **Innovation Spikes**: Large yaw innovations indicating estimate divergence
     * - **Manual Compass Calibration**: New compass calibration requiring realignment
     * - **External Heading Update**: New absolute heading reference available
     * 
     * ## Reset Process
     * 
     * When yaw reset is performed:
     * 1. **Reference Selection**: Choose most reliable heading reference available
     * 2. **Uncertainty Increase**: Temporarily increase yaw estimate uncertainty
     * 3. **State Realignment**: Adjust yaw estimate to match reference
     * 4. **Covariance Reset**: Reset yaw-related covariance matrix elements
     * 5. **Monitoring Period**: Enhanced monitoring during convergence period
     * 
     * ## Safety Considerations
     * 
     * Yaw resets must consider:
     * - **Flight Mode Compatibility**: Some modes may not tolerate heading discontinuities
     * - **Control Authority**: Ensure vehicle has adequate yaw control during reset
     * - **Navigation Continuity**: Minimize impact on position/velocity estimates
     * - **Sensor Validation**: Verify reference heading quality before reset
     * 
     * ## Default Implementation
     * 
     * Base class provides empty implementation as not all backends support
     * yaw resets. EKF-based backends should override to implement appropriate
     * reset logic compatible with their filter architecture.
     * 
     * @pre Backend must be initialized and actively estimating attitude
     * @pre Reliable yaw reference must be available for reset alignment
     * @post Yaw estimate may be discontinuously adjusted to match reference
     * @post Yaw uncertainty bounds increased to reflect reset
     * 
     * @warning Yaw resets cause heading discontinuities that may affect vehicle control
     * @note This method provides alternative to more disruptive lane switching
     * @note Some flight modes may inhibit yaw resets for safety reasons
     * 
     * @see check_lane_switch() EKF lane switching for fault tolerance
     * @see getLastYawResetAngle() Retrieve information about recent yaw resets
     * @see AP_NavEKF::requestYawReset() EKF-specific yaw reset implementation
     */
    virtual void request_yaw_reset(void) {}

    /**
     * @brief Set active navigation source set for position, velocity, and yaw
     * @details Configures the backend to use a specific set of navigation sensors
     *          (primary, secondary, or tertiary) for position, velocity, and yaw
     *          estimation. This capability enables dynamic sensor switching for
     *          improved redundancy and graceful degradation during sensor failures.
     * 
     * ## Source Set Organization  
     * 
     * Navigation sensors are organized into source sets:
     * - **Primary (0)**: Highest quality, preferred sensors for normal operations
     * - **Secondary (1)**: Backup sensors for automatic failover scenarios  
     * - **Tertiary (2)**: Emergency sensors for compound failure situations
     * 
     * ## Typical Source Set Assignments
     * 
     * Common sensor assignments by priority:
     * 
     * | Source Set | GPS | Compass | Airspeed | External Nav |
     * |------------|-----|---------|----------|--------------|
     * | Primary    | GPS1| MAG1    | ARSP1    | EXT_NAV1     |
     * | Secondary  | GPS2| MAG2    | ARSP2    | EXT_NAV2     |  
     * | Tertiary   | GPS3| MAG3    | Synthetic| Dead Reckoning|
     * 
     * ## Switching Scenarios
     * 
     * Source set switching occurs during:
     * - **Sensor Degradation**: Primary sensors show reduced accuracy or health
     * - **Environmental Changes**: Sensor performance varies with operating conditions
     * - **Mission Phase**: Different flight phases may favor different sensor sets
     * - **Fault Recovery**: Systematic fallback through source set hierarchy
     * - **Manual Override**: Operator-commanded sensor selection for testing
     * 
     * ## Integration Process
     * 
     * When source set is changed:
     * 1. **Validation**: Verify new source set availability and health
     * 2. **Alignment**: Minimize state discontinuities during transition
     * 3. **Uncertainty Adjustment**: Modify confidence bounds for new sensors
     * 4. **Monitoring**: Enhanced sensor health monitoring during transition
     * 5. **Logging**: Record source set changes for analysis
     * 
     * ## Default Implementation
     * 
     * Base class provides empty implementation as not all backends support
     * multiple source sets. Advanced backends with source switching capability
     * should override this method to implement source set management.
     * 
     * @param[in] source_set_idx Navigation source set selection (0=primary, 1=secondary, 2=tertiary)
     * 
     * @pre Backend must support multiple navigation source sets
     * @pre Requested source set must be available and configured
     * @post Navigation estimates use sensors from specified source set
     * @post Source set change logged for post-flight analysis
     * 
     * @warning Source set switching may cause temporary navigation discontinuities
     * @note Not all backends support multiple source sets (default implementation empty)
     * @note Source set availability may change during flight due to sensor failures
     * 
     * @see AP_NavEKF_Source Navigation source management and selection
     * @see AP_NavEKF::setSourceSet() EKF source set switching implementation
     * @see check_lane_switch() EKF core switching for fault tolerance
     */
    virtual void set_posvelyaw_source_set(AP_NavEKF_Source::SourceSetSelection source_set_idx) {}
    
    /// @}

    /// @name State Reset and Calibration
    /// @{
    
    /**
     * @brief Reset gyroscope bias drift estimates (PURE VIRTUAL)
     * @details Clears the current gyroscope bias estimates and reinitializes
     *          the bias learning process. This method should be called whenever
     *          gyroscope calibration is performed or when significant changes
     *          in gyro characteristics are detected (temperature, vibration).
     * 
     * ## Gyroscope Bias Characteristics
     * 
     * Gyroscope bias drift arises from:
     * - **Manufacturing Tolerances**: Initial offset present in all MEMS gyroscopes
     * - **Temperature Effects**: Bias changes with sensor temperature variations
     * - **Long-term Drift**: Gradual bias evolution due to mechanical stress and aging
     * - **Vibration Effects**: High-frequency vibration can affect bias stability
     * - **Power Cycling**: Bias may change when sensors are powered off/on
     * 
     * ## Reset Scenarios
     * 
     * Gyro bias reset is required after:
     * - **Calibration Procedures**: Completion of gyro calibration routines
     * - **Temperature Changes**: Significant temperature variation detected
     * - **Hardware Changes**: IMU replacement or mechanical modifications
     * - **Attitude Divergence**: Detected attitude estimate drift indicating bias issues
     * - **Extended Shutdown**: Vehicle restart after extended power-off period
     * 
     * ## Reset Process Implementation
     * 
     * Effective bias reset should:
     * 1. **Clear Current Estimates**: Zero out existing bias estimates and uncertainty
     * 2. **Reset Learning Rates**: Restore initial bias adaptation parameters
     * 3. **Initialize Covariance**: Set appropriate initial uncertainty for bias states
     * 4. **Restart Convergence**: Begin new bias learning process from reset state
     * 5. **Monitor Progress**: Track bias convergence and stability after reset
     * 
     * ## Convergence Considerations
     * 
     * After bias reset:
     * - **Learning Period**: Allow sufficient time for new bias estimates to converge
     * - **Flight Restrictions**: May require flight mode limitations during convergence
     * - **Attitude Accuracy**: Expect reduced attitude accuracy until bias stabilizes
     * - **Monitoring Requirements**: Enhanced monitoring during bias relearning period
     * 
     * ## Safety Implications
     * 
     * Proper bias management is critical because:
     * - **Attitude Drift**: Uncorrected bias causes cumulative attitude errors
     * - **Long-Duration Flight**: Extended missions particularly sensitive to bias errors
     * - **Precision Operations**: High-precision flight modes require accurate bias estimates
     * - **Emergency Situations**: Poor bias estimates can compromise emergency navigation
     * 
     * @pre Backend must be initialized and actively receiving gyro measurements
     * @pre Gyro calibration procedure should be completed before calling this method
     * @post All gyro bias estimates cleared and reinitialization begun
     * @post Bias learning process restarted with appropriate initial conditions
     * 
     * @warning Attitude estimates may be less accurate until new bias estimates converge
     * @warning Should not be called during critical flight phases without adequate alternatives
     * @note Bias convergence typically requires 30 seconds to several minutes
     * @note Some flight modes may restrict operation until bias estimates stabilize
     * 
     * @see reset() Complete attitude estimator reset including bias
     * @see AP_InertialSensor::calibrate_gyros() Gyroscope calibration procedures
     * @see get_results() Access to current gyro bias estimates in Estimates.gyro_drift
     */
    virtual void reset_gyro_drift(void) = 0;

    /**
     * @brief Reset complete attitude estimator state (PURE VIRTUAL)
     * @details Performs comprehensive reset of all attitude estimation states
     *          including attitude angles, angular rates, sensor biases, and
     *          estimation filter internal states. This method is used during
     *          major system changes such as IMU calibration or sensor replacement.
     * 
     * ## Complete Reset Scope
     * 
     * Full attitude reset clears:
     * - **Attitude States**: Roll, pitch, yaw angle estimates and uncertainty
     * - **Angular Rate States**: Body frame angular velocity estimates
     * - **Sensor Bias States**: Gyroscope and accelerometer bias estimates
     * - **Filter States**: EKF state vectors and covariance matrices
     * - **Innovation History**: Measurement residual tracking and validation
     * - **Health Metrics**: Sensor health assessments and fault detection states
     * 
     * ## Reset Triggers
     * 
     * Complete reset is required after:
     * - **IMU Calibration**: New accelerometer or gyroscope calibration completed
     * - **Sensor Replacement**: Hardware changes affecting inertial measurements
     * - **Coordinate Frame Changes**: Vehicle orientation or IMU mounting modifications
     * - **Major Parameter Changes**: Configuration changes affecting attitude estimation
     * - **Filter Divergence**: Detected estimator divergence requiring complete restart
     * - **System Recovery**: Recovery from major system failures or watchdog resets
     * 
     * ## Reset Process Sequence
     * 
     * Comprehensive reset implementation:
     * 1. **State Initialization**: Reset all internal state variables to initial conditions
     * 2. **Covariance Reset**: Reinitialize uncertainty matrices with appropriate values
     * 3. **Bias Clearing**: Clear all sensor bias estimates and restart bias learning
     * 4. **Filter Restart**: Restart estimation filter with conservative initial conditions
     * 5. **Health Reset**: Clear sensor health history and restart health monitoring
     * 6. **Attitude Initialization**: Establish initial attitude from current sensor readings
     * 
     * ## Reinitialization Strategy
     * 
     * After reset, initial attitude estimate:
     * - **Accelerometer Leveling**: Use accelerometer for initial roll/pitch estimates
     * - **Compass Heading**: Use magnetometer for initial yaw reference (if available)
     * - **GPS Course**: Use GPS ground track for heading initialization (if moving)
     * - **Conservative Uncertainty**: Start with large uncertainty bounds
     * - **Rapid Convergence**: Tune filter for faster initial convergence
     * 
     * ## Flight Safety Considerations
     * 
     * During and after reset:
     * - **Flight Mode Restrictions**: Some modes may be unavailable until convergence
     * - **Attitude Accuracy**: Reduced accuracy during initial convergence period
     * - **Control Response**: May require modified control gains during startup
     * - **Operator Awareness**: Clear indication to operator that reset is in progress
     * - **Recovery Time**: Allow adequate time for estimator convergence before normal operations
     * 
     * ## Performance Impact
     * 
     * Reset operations should:
     * - **Minimize Duration**: Complete reset processing as quickly as possible
     * - **Maintain Safety**: Ensure vehicle remains controllable during reset
     * - **Signal Status**: Clearly indicate reset status to other system components
     * - **Log Events**: Record reset events for post-flight analysis and troubleshooting
     * 
     * @pre Backend must be initialized and sensor interfaces must be functional
     * @pre Major system changes (calibration, hardware) should be completed before reset
     * @post All attitude estimation states cleared and reinitialization begun
     * @post Attitude estimator ready to begin convergence with current sensor data
     * 
     * @warning Vehicle attitude control may be degraded until estimator convergence
     * @warning Should only be performed when vehicle is in stable, safe configuration
     * @note Reset operation may take several seconds to complete
     * @note Attitude accuracy will be reduced until filter convergence (typically 10-60 seconds)
     * 
     * @see reset_gyro_drift() Reset only gyroscope bias estimates
     * @see init() Initial backend setup and calibration
     * @see healthy() Monitor backend health after reset
     * @see pre_arm_check() Verify system ready after reset before flight
     */
    virtual void reset() = 0;
    
    /// @}

    /// @name Navigation and Environmental Estimation
    /// @{
    
    /**
     * @brief Get height above ground level estimate
     * @details Retrieves the current estimate of vehicle height above the local
     *          ground level (AGL) using available ranging sensors, terrain databases,
     *          or barometric altitude with terrain compensation. This measurement
     *          is critical for terrain following, obstacle avoidance, and landing operations.
     * 
     * ## Height Above Ground Sources
     * 
     * AGL estimates may be derived from:
     * - **Rangefinder Sensors**: Lidar, sonar, or radar altimeters providing direct ground distance
     * - **Terrain Database**: GPS altitude minus terrain elevation database values
     * - **Barometric Compensation**: Barometric altitude with terrain pressure corrections
     * - **Visual Odometry**: Camera-based ground plane estimation
     * - **Synthetic Estimates**: Derived from other navigation sources when direct measurement unavailable
     * 
     * ## Accuracy and Limitations
     * 
     * Height AGL accuracy depends on:
     * - **Sensor Type**: Rangefinders provide highest accuracy (±0.1-1m), terrain database less precise (±10-30m)
     * - **Terrain Characteristics**: Smooth terrain provides better estimates than rough or vegetated surfaces
     * - **Sensor Range**: Limited by maximum sensor range (typically 10-100m for rangefinders)
     * - **Environmental Conditions**: Weather, lighting, and surface reflectivity affect sensor performance
     * - **Database Quality**: Terrain database resolution and age affect synthetic estimates
     * 
     * ## Operational Applications
     * 
     * Height AGL is used for:
     * - **Terrain Following**: Maintaining constant height above varying terrain
     * - **Obstacle Avoidance**: Detecting and avoiding ground obstacles during low-level flight
     * - **Precision Landing**: Accurate height control during approach and touchdown
     * - **Safety Monitoring**: Ground proximity warnings and automatic terrain avoidance
     * - **Mission Planning**: Verification of adequate ground clearance for mission waypoints
     * 
     * ## Default Implementation
     * 
     * Base class returns false (no AGL estimate available) as many basic AHRS
     * implementations don't have access to ground-ranging sensors or terrain data.
     * Advanced backends with rangefinder integration or terrain awareness should
     * override this method to provide actual AGL estimates.
     * 
     * @param[out] height Current height above ground level estimate
     * @returns true if valid AGL estimate available, false otherwise
     * @retval true AGL estimate available and returned in height parameter
     * @retval false No AGL estimate available, height parameter unchanged
     * 
     * @units meters
     * @range [0, sensor_max_range] typically 0-100m for rangefinder-based estimates
     * @accuracy ±0.1-1m for rangefinder, ±10-30m for terrain database estimates
     * 
     * @pre Rangefinder sensors or terrain database must be available and configured
     * @post height contains valid AGL estimate if return value is true
     * 
     * @warning AGL estimates may be unavailable or inaccurate over water, dense vegetation, or at high altitudes
     * @note Return value may change rapidly as vehicle moves over varying terrain
     * @note Some sensors have minimum range limitations (may not work at very low altitudes)
     * 
     * @see AP_RangeFinder Rangefinder sensor integration and management
     * @see AP_Terrain Terrain database and elevation data handling
     * @see get_relative_position_D_origin() Relative altitude estimation
     */
    virtual bool get_hagl(float &height) const WARN_IF_UNUSED { return false; }

    /**
     * @brief Estimate environmental wind velocity vector (PURE VIRTUAL)
     * @details Provides current wind velocity estimate in Earth frame coordinates
     *          derived from vehicle motion, airspeed measurements, and GPS ground track.
     *          Wind estimation is critical for flight planning, energy management,
     *          and precision navigation in windy conditions.
     * 
     * ## Wind Estimation Methods
     * 
     * Wind estimates are typically derived using:
     * - **Vector Triangle Method**: Airspeed vector minus ground velocity vector
     * - **Extended Kalman Filter**: Statistical estimation with process/measurement noise modeling
     * - **Complementary Filter**: High-pass GPS wind, low-pass airspeed-based estimates
     * - **Machine Learning**: Neural network models incorporating multiple sensor inputs
     * - **Atmospheric Modeling**: Physics-based models with local meteorological inputs
     * 
     * ## Required Sensor Inputs
     * 
     * Accurate wind estimation requires:
     * - **Airspeed Measurement**: Pitot-static system or synthetic airspeed estimation
     * - **Ground Velocity**: GPS velocity or visual odometry for ground reference
     * - **Attitude Estimates**: Vehicle orientation for coordinate frame transformations
     * - **Flight Dynamics**: Vehicle motion through the air mass
     * 
     * ## Wind Vector Representation
     * 
     * Wind vector components:
     * - **North Component (X)**: Positive indicates wind from south (wind blowing northward)
     * - **East Component (Y)**: Positive indicates wind from west (wind blowing eastward)  
     * - **Down Component (Z)**: Positive indicates downdraft, negative indicates updraft
     * 
     * ## Estimation Accuracy Factors
     * 
     * Wind estimate quality depends on:
     * - **Vehicle Motion**: Sufficient airspeed and maneuvering for observability
     * - **Sensor Quality**: Airspeed sensor accuracy and GPS precision
     * - **Atmospheric Conditions**: Wind shear and turbulence affect estimate stability
     * - **Flight Pattern**: Varied headings improve wind estimate convergence
     * - **Altitude Effects**: Wind may vary significantly with altitude changes
     * 
     * ## Temporal Characteristics
     * 
     * Wind estimation considerations:
     * - **Convergence Time**: Requires 30-60 seconds of flight for initial estimate
     * - **Update Rate**: Typically updated at 1-10 Hz depending on sensor availability
     * - **Persistence**: Wind estimates should be persistent over time scales of minutes
     * - **Spatial Variation**: Wind may change with geographic location and altitude
     * 
     * @param[out] wind Three-dimensional wind velocity vector in Earth frame (NED)
     * @returns true if valid wind estimate available, false otherwise
     * @retval true Wind estimate available and returned in wind parameter
     * @retval false Wind estimation unavailable due to insufficient data or sensor failures
     * 
     * @units meters/second
     * @range Typically ±50 m/s for most atmospheric conditions
     * @accuracy ±1-5 m/s depending on sensor quality and flight conditions
     * @coordinate_frame North-East-Down (NED) Earth frame
     * 
     * @pre Airspeed and ground velocity measurements must be available
     * @pre Vehicle must have sufficient motion for wind observability
     * @post wind contains valid 3D wind estimate if return value is true
     * 
     * @warning Wind estimates may be inaccurate during aggressive maneuvering or in severe turbulence
     * @warning Inadequate airspeed sensor calibration significantly degrades wind estimate quality
     * @note Wind estimation accuracy improves with flight time and varied headings
     * @note Vertical wind component (downdrafts/updrafts) is often less accurate than horizontal components
     * 
     * @see airspeed_EAS() Airspeed measurement required for wind estimation
     * @see get_velocity_NED() Ground velocity required for wind estimation
     * @see AP_WindVane Ground-based wind measurement integration
     */
    virtual bool wind_estimate(Vector3f &wind) const = 0;

    /**
     * @brief Get equivalent airspeed (EAS) estimate from primary airspeed sensor
     * @details Returns the current equivalent airspeed estimate corrected for
     *          instrument errors but not corrected for altitude/temperature effects.
     *          EAS represents the dynamic pressure experienced by the aircraft and
     *          is used for flight envelope protection and aerodynamic calculations.
     * 
     * ## Equivalent Airspeed Definition
     * 
     * Equivalent Airspeed represents:
     * - **Dynamic Pressure**: √(2 × dynamic_pressure / standard_air_density)
     * - **Aerodynamic Loading**: Direct measure of aerodynamic forces on vehicle
     * - **Instrument Reading**: Calibrated airspeed corrected for position and instrument errors
     * - **Standard Conditions**: Referenced to sea level standard atmospheric conditions
     * 
     * ## Airspeed Sources
     * 
     * EAS estimates may come from:
     * - **Pitot-Static System**: Differential pressure measurement with calibration corrections
     * - **Synthetic Airspeed**: GPS ground speed corrected for estimated wind velocity
     * - **Inertial Estimation**: IMU-based airspeed using accelerometer integration
     * - **Multiple Sensor Fusion**: Combined estimates from multiple airspeed sources
     * 
     * ## Accuracy and Validation
     * 
     * Airspeed estimate quality factors:
     * - **Sensor Calibration**: Proper pitot-static system calibration critical for accuracy
     * - **Position Error**: Aircraft-specific corrections for probe location effects
     * - **Environmental Conditions**: Icing, contamination, or damage affects sensor performance
     * - **Speed Range**: Sensor accuracy may vary across operational speed envelope
     * - **Installation Quality**: Proper probe installation and plumbing affects measurements
     * 
     * ## Flight Envelope Applications
     * 
     * EAS is used for:
     * - **Stall Protection**: Monitoring approach to critical angle of attack
     * - **Overspeed Protection**: Preventing structural damage from excessive airspeed
     * - **Performance Optimization**: Optimizing flight efficiency and range
     * - **Flight Mode Logic**: Airspeed-dependent flight mode transitions and limits
     * - **Control System Gains**: Airspeed-scheduled control parameters
     * 
     * ## Default Implementation
     * 
     * Base class returns false (no airspeed available) as basic AHRS implementations
     * may not have access to airspeed sensors. Fixed-wing aircraft and advanced
     * multirotor systems should override this method when airspeed sensors are available.
     * 
     * @param[out] airspeed_ret Equivalent airspeed estimate from primary sensor
     * @returns true if valid airspeed estimate available, false otherwise
     * @retval true Airspeed estimate available from primary sensor
     * @retval false No airspeed available due to sensor failure or unavailability
     * 
     * @units meters/second
     * @range Typically 0-100 m/s for most aircraft, varies by vehicle type
     * @accuracy ±1-5 m/s depending on sensor quality and calibration
     * 
     * @pre Airspeed sensor must be connected, calibrated, and healthy
     * @pre Backend must be initialized and actively updating
     * @post airspeed_ret contains valid EAS estimate if return value is true
     * 
     * @warning Airspeed sensor failures can significantly affect flight safety in fixed-wing aircraft
     * @warning Inadequate calibration may lead to incorrect airspeed readings and flight envelope violations
     * @note EAS differs from True Airspeed (TAS) due to air density effects at altitude
     * @note Some aircraft operate safely without airspeed sensors using synthetic estimates
     * 
     * @see airspeed_TAS() True airspeed calculation including altitude correction
     * @see airspeed_EAS(uint8_t) Access to specific airspeed sensor by index
     * @see airspeed_sensor_enabled() Check airspeed sensor availability and health
     * @see AP_Airspeed Airspeed sensor management and calibration
     */
    virtual bool airspeed_EAS(float &airspeed_ret) const WARN_IF_UNUSED { return false; }
    
    /**
     * @brief Get equivalent airspeed from specific sensor by index
     * @details Returns equivalent airspeed estimate from a specified airspeed sensor
     *          instance, enabling access to redundant airspeed measurements for
     *          cross-checking, sensor health monitoring, and backup operation.
     * 
     * ## Multi-Sensor Airspeed Architecture
     * 
     * Systems with multiple airspeed sensors provide:
     * - **Primary/Backup Redundancy**: Automatic failover during sensor failures
     * - **Cross-Validation**: Comparison between sensors for fault detection
     * - **Installation Diversity**: Different probe locations for reduced common-mode failures
     * - **Sensor Type Diversity**: Different measurement principles (pitot-static, thermal, ultrasonic)
     * 
     * ## Sensor Index Organization
     * 
     * Airspeed sensor indexing typically follows:
     * - **Index 0**: Primary airspeed sensor, highest quality/priority
     * - **Index 1**: Secondary sensor for redundancy and validation
     * - **Index 2+**: Additional sensors for specialized applications or research
     * - **Invalid Index**: Returns false for non-existent sensor indices
     * 
     * ## Sensor-Specific Considerations
     * 
     * Individual sensors may have:
     * - **Different Calibrations**: Sensor-specific position error corrections
     * - **Different Ranges**: Varying operational speed envelopes
     * - **Different Update Rates**: Sensor-dependent measurement frequencies
     * - **Different Health Status**: Independent failure modes and characteristics
     * 
     * ## Default Implementation
     * 
     * Base class returns false as most basic systems don't support multiple
     * airspeed sensors. Advanced flight control systems with redundant airspeed
     * sensors should override this method to provide sensor-specific access.
     * 
     * @param[in] airspeed_index Zero-based index of desired airspeed sensor
     * @param[out] airspeed_ret Equivalent airspeed from specified sensor
     * @returns true if valid airspeed available from specified sensor, false otherwise
     * @retval true Specified sensor available and providing valid airspeed
     * @retval false Sensor index invalid or sensor not providing valid data
     * 
     * @units meters/second
     * @range Sensor-dependent, typically 0-100 m/s
     * @accuracy Varies by sensor type and calibration quality
     * 
     * @pre Specified sensor index must correspond to configured airspeed sensor
     * @pre Sensor must be connected, calibrated, and currently healthy
     * @post airspeed_ret contains valid EAS from specified sensor if return true
     * 
     * @warning Always validate sensor index and return value before using airspeed data
     * @note Different sensors may have different calibrations and accuracy characteristics
     * @note Sensor availability may change during flight due to failures or environmental conditions
     * 
     * @see airspeed_EAS() Primary airspeed sensor access
     * @see airspeed_sensor_enabled(uint8_t) Check specific sensor health status
     * @see AP_Airspeed::airspeed() Direct access to AP_Airspeed sensor management
     */
    virtual bool airspeed_EAS(uint8_t airspeed_index, float &airspeed_ret) const { return false; }
    
    /// @}

    /**
     * @brief Get true airspeed (TAS) estimate corrected for altitude and temperature
     * @details Calculates true airspeed by correcting equivalent airspeed for
     *          air density variations due to altitude and temperature. TAS represents
     *          the actual speed of the aircraft through the air mass and is used
     *          for navigation calculations and performance analysis.
     * 
     * ## True Airspeed Calculation
     * 
     * TAS is derived from EAS using the relationship:
     * ```
     * TAS = EAS × √(ρ₀ / ρ)
     * ```
     * Where:
     * - ρ₀ = Standard sea level air density (1.225 kg/m³)
     * - ρ = Actual air density at current altitude and temperature
     * 
     * ## Air Density Corrections
     * 
     * Air density variations account for:
     * - **Altitude Effects**: Decreasing atmospheric pressure with altitude
     * - **Temperature Effects**: Air density inversely proportional to temperature
     * - **Humidity Effects**: Water vapor reduces effective air density (typically minor)
     * - **Atmospheric Model**: Standard atmosphere model for pressure/temperature relationships
     * 
     * ## Navigation Applications
     * 
     * True airspeed is essential for:
     * - **Wind Calculation**: TAS vector minus ground velocity vector equals wind
     * - **Navigation Planning**: Flight time and fuel consumption calculations
     * - **Performance Analysis**: Aircraft efficiency and capability assessment
     * - **Weather Analysis**: Atmospheric condition assessment and reporting
     * - **Flight Management**: Optimal altitude and speed selection
     * 
     * ## Accuracy Considerations
     * 
     * TAS accuracy depends on:
     * - **EAS Accuracy**: Primary airspeed measurement quality
     * - **Altitude Accuracy**: Barometric or GPS altitude estimate precision
     * - **Temperature Model**: Atmospheric temperature model accuracy
     * - **Atmospheric Conditions**: Deviations from standard atmospheric model
     * 
     * ## Implementation Details
     * 
     * This non-virtual method:
     * 1. Calls airspeed_EAS() to get equivalent airspeed measurement
     * 2. Applies get_EAS2TAS() correction factor for current atmospheric conditions
     * 3. Returns false if EAS is unavailable, true with corrected TAS otherwise
     * 
     * @param[out] airspeed_ret True airspeed estimate corrected for atmospheric conditions
     * @returns true if valid TAS calculation available, false otherwise
     * @retval true TAS successfully calculated from available EAS and atmospheric data
     * @retval false EAS unavailable, making TAS calculation impossible
     * 
     * @units meters/second
     * @range Typically higher than EAS at altitude due to reduced air density
     * @accuracy Limited by EAS accuracy and atmospheric model precision
     * 
     * @pre Equivalent airspeed must be available from airspeed_EAS()
     * @pre Altitude information must be available for density correction
     * @post airspeed_ret contains TAS corrected for current atmospheric conditions
     * 
     * @warning TAS calculations assume standard atmospheric model - actual conditions may vary
     * @note TAS is always greater than or equal to EAS (equality only at sea level standard conditions)
     * @note At typical cruise altitudes, TAS may be 15-25% higher than EAS
     * 
     * @see airspeed_EAS() Equivalent airspeed measurement required for TAS calculation
     * @see get_EAS2TAS() Air density correction factor
     * @see wind_estimate() Wind calculation using TAS
     */
    bool airspeed_TAS(float &airspeed_ret) const WARN_IF_UNUSED {
        if (!airspeed_EAS(airspeed_ret)) {
            return false;
        }
        airspeed_ret *= get_EAS2TAS();
        return true;
    }

    /**
     * @brief Get air density correction factor from equivalent to true airspeed
     * @details Returns the multiplicative factor to convert equivalent airspeed (EAS)
     *          to true airspeed (TAS) based on current atmospheric conditions.
     *          This static method uses standard atmospheric model with current
     *          altitude to calculate air density ratio.
     * 
     * ## Correction Factor Calculation
     * 
     * The EAS-to-TAS correction factor is:
     * ```
     * EAS2TAS = √(ρ₀ / ρ) = √(P₀ × T / P × T₀)
     * ```
     * Where:
     * - ρ₀, P₀, T₀ = Standard sea level density, pressure, temperature
     * - ρ, P, T = Current air density, pressure, temperature
     * 
     * ## Standard Atmosphere Model
     * 
     * Calculations use ISA (International Standard Atmosphere):
     * - **Sea Level**: P₀ = 101,325 Pa, T₀ = 288.15 K, ρ₀ = 1.225 kg/m³
     * - **Temperature Lapse**: -6.5°C per 1000m in troposphere (0-11km)
     * - **Pressure Relationship**: Barometric formula with altitude
     * - **Density Calculation**: Ideal gas law relating pressure, temperature, density
     * 
     * ## Altitude Effects
     * 
     * Typical correction factors by altitude:
     * - **Sea Level**: 1.000 (no correction)
     * - **3,000 ft (914 m)**: ~1.03
     * - **10,000 ft (3,048 m)**: ~1.13
     * - **18,000 ft (5,486 m)**: ~1.28
     * - **30,000 ft (9,144 m)**: ~1.67
     * 
     * ## Implementation Notes
     * 
     * This static method:
     * - Uses current barometric altitude for atmospheric model calculations
     * - Assumes standard atmospheric temperature lapse rate
     * - Provides correction for typical flight operations up to ~50,000 ft
     * - Returns 1.0 if altitude information unavailable (conservative estimate)
     * 
     * @returns Multiplication factor to convert EAS to TAS
     * @retval 1.0 Sea level standard conditions or altitude unavailable
     * @retval >1.0 Higher altitude with reduced air density (typical)
     * @retval <1.0 Below sea level or non-standard high-density conditions (rare)
     * 
     * @units dimensionless ratio
     * @range Typically 1.0-2.0 for normal aircraft operations
     * @accuracy Limited by atmospheric model assumptions and altitude measurement precision
     * 
     * @pre Altitude information should be available for accurate correction
     * @post Returns multiplicative correction factor for current atmospheric conditions
     * 
     * @note Static method - can be called without backend instance
     * @note Uses standard atmosphere model - actual atmospheric conditions may differ
     * @warning Accuracy decreases significantly above 50,000 ft or in non-standard atmospheric conditions
     * 
     * @see get_TAS2EAS() Inverse conversion factor (TAS to EAS)
     * @see airspeed_TAS() True airspeed calculation using this correction
     */
    static float get_EAS2TAS(void);
    
    /**
     * @brief Get air density correction factor from true to equivalent airspeed
     * @details Returns the multiplicative factor to convert true airspeed (TAS)
     *          to equivalent airspeed (EAS). This is simply the reciprocal of
     *          the EAS-to-TAS correction factor and is provided for convenience.
     * 
     * ## Correction Factor Relationship
     * 
     * The TAS-to-EAS correction factor is:
     * ```
     * TAS2EAS = 1 / EAS2TAS = √(ρ / ρ₀)
     * ```
     * 
     * This represents the ratio of actual air density to standard sea level density.
     * 
     * ## Usage Applications
     * 
     * TAS-to-EAS conversion is used for:
     * - **Performance Analysis**: Converting flight test data to standard conditions
     * - **Flight Planning**: Converting cruise TAS requirements to indicated airspeed
     * - **Control Systems**: Converting TAS-based commands to EAS for sensors
     * - **Data Logging**: Standardizing airspeed measurements for analysis
     * 
     * @returns Multiplication factor to convert TAS to EAS
     * @retval 1.0 Sea level standard conditions
     * @retval <1.0 Higher altitude with reduced air density (typical)
     * @retval >1.0 Below sea level or high-density conditions (rare)
     * 
     * @units dimensionless ratio
     * @range Typically 0.5-1.0 for normal aircraft operations
     * @accuracy Same as get_EAS2TAS() but inverted
     * 
     * @note Static method implemented as inline reciprocal of get_EAS2TAS()
     * @note More computationally efficient than separate atmospheric calculation
     * 
     * @see get_EAS2TAS() Forward conversion factor and atmospheric model details
     */
    static float get_TAS2EAS(void) { return 1.0/get_EAS2TAS(); }

    /**
     * @brief Check if primary airspeed sensor is available and healthy
     * @details Determines whether a hardware airspeed sensor is currently providing
     *          valid measurements, as opposed to synthetic airspeed estimates derived
     *          from GPS and wind data. This information is critical for flight mode
     *          selection, control law adaptation, and flight envelope protection.
     * 
     * ## Sensor Health Criteria
     * 
     * An airspeed sensor is considered enabled when:
     * - **Hardware Present**: Physical sensor connected and detected by system
     * - **Configuration Active**: User configuration enables sensor usage
     * - **Health Status Good**: Sensor passing built-in health monitoring checks
     * - **Data Validity**: Sensor providing plausible airspeed measurements
     * - **Calibration Valid**: Sensor calibration parameters loaded and applied
     * 
     * ## Hardware vs. Synthetic Airspeed
     * 
     * The distinction is important because:
     * - **Hardware Sensors**: Direct pressure measurement, immediate response, works in still air
     * - **Synthetic Estimates**: GPS-based calculation, requires ground movement, wind-dependent
     * - **Accuracy Differences**: Hardware typically more accurate for flight control
     * - **Failure Modes**: Different failure characteristics and recovery strategies
     * - **Flight Envelope**: Hardware sensors enable full flight envelope operation
     * 
     * ## Operational Implications
     * 
     * When hardware sensor is enabled:
     * - **Flight Modes**: Full flight mode capability including airspeed-dependent modes
     * - **Control Laws**: Airspeed-scheduled control parameters and limiters active
     * - **Safety Systems**: Stall protection and overspeed warning systems operational
     * - **Performance**: Optimized flight efficiency and envelope utilization
     * 
     * When hardware sensor is disabled:
     * - **Synthetic Airspeed**: System falls back to GPS-based airspeed estimation
     * - **Mode Restrictions**: Some flight modes may be unavailable or limited
     * - **Reduced Accuracy**: Less precise airspeed information for control and safety
     * - **Environmental Limitations**: Poor performance in high wind or GPS-denied conditions
     * 
     * ## Static Method Design
     * 
     * This static method:
     * - Can be called without AHRS backend instance
     * - Accesses global airspeed subsystem directly
     * - Provides system-wide airspeed availability status
     * - Returns false when airspeed subsystem disabled at compile time
     * 
     * @returns true if hardware airspeed sensor is enabled and healthy, false otherwise
     * @retval true Physical airspeed sensor providing valid measurements
     * @retval false No airspeed sensor, sensor failed, or sensor disabled by configuration
     * 
     * @pre Airspeed subsystem must be initialized (if present)
     * @post Return value reflects current airspeed sensor availability
     * 
     * @note Static method - can be called from any context without backend instance
     * @note Return value may change during flight due to sensor failures or configuration changes
     * @warning Flight characteristics may change significantly when airspeed sensor becomes unavailable
     * 
     * @see airspeed_sensor_enabled(uint8_t) Check specific airspeed sensor status
     * @see airspeed_EAS() Access to hardware airspeed measurement
     * @see AP_Airspeed::healthy() Direct airspeed sensor health check
     */
    static bool airspeed_sensor_enabled(void) {
    #if AP_AIRSPEED_ENABLED
        const AP_Airspeed *_airspeed = AP::airspeed();
        return _airspeed != nullptr && _airspeed->use() && _airspeed->healthy();
    #else
        return false;
    #endif
    }

    /**
     * @brief Check if specific airspeed sensor is available and healthy by index
     * @details Determines the health and availability status of a particular airspeed
     *          sensor instance in systems with multiple airspeed sensors. This enables
     *          sensor-specific validation, redundancy management, and fault isolation.
     * 
     * ## Multi-Sensor Airspeed Systems
     * 
     * Advanced aircraft may have multiple airspeed sensors for:
     * - **Redundancy**: Backup sensors for critical flight operations
     * - **Cross-Validation**: Multiple measurements for fault detection
     * - **Installation Diversity**: Different mounting locations to avoid common-mode failures
     * - **Sensor Diversity**: Different sensor technologies (pitot-static, thermal, etc.)
     * 
     * ## Sensor-Specific Health Assessment
     * 
     * Individual sensor health considers:
     * - **Hardware Functionality**: Sensor electronics and pneumatic systems operational
     * - **Measurement Validity**: Readings within expected ranges and characteristics
     * - **Calibration Status**: Sensor-specific calibration parameters applied
     * - **Environmental Factors**: Icing, contamination, or damage detection
     * - **Configuration Status**: User-enabled operation for this specific sensor
     * 
     * ## Index-Based Access Benefits
     * 
     * Sensor-specific status enables:
     * - **Targeted Diagnostics**: Identify which specific sensor has issues
     * - **Selective Usage**: Use only healthy sensors for critical calculations
     * - **Service Scheduling**: Plan maintenance based on individual sensor condition
     * - **Performance Analysis**: Compare sensor characteristics and drift over time
     * - **Redundancy Management**: Implement sophisticated failover logic
     * 
     * ## Integration with System Architecture
     * 
     * This method supports:
     * - **Sensor Switching**: Automatic failover to backup sensors during failures
     * - **Health Monitoring**: Continuous assessment of sensor fleet condition
     * - **Maintenance Planning**: Predictive maintenance based on sensor health trends
     * - **Flight Safety**: Enhanced safety through redundant sensor validation
     * 
     * ## Static Implementation Rationale
     * 
     * Static method design provides:
     * - **Universal Access**: Available throughout system without backend dependency
     * - **Low Overhead**: Direct access to airspeed subsystem without abstraction layers
     * - **Consistent Interface**: Same calling convention as primary sensor status check
     * - **Compile-Time Safety**: Proper handling when airspeed subsystem disabled
     * 
     * @param[in] airspeed_index Zero-based index of airspeed sensor to check
     * @returns true if specified sensor is enabled and healthy, false otherwise
     * @retval true Specified sensor is present, configured, and providing valid data
     * @retval false Sensor index invalid, sensor failed, disabled, or not present
     * 
     * @pre Airspeed subsystem must be initialized if present
     * @pre airspeed_index should correspond to valid sensor configuration
     * @post Return value reflects current status of specified sensor
     * 
     * @warning Always validate airspeed_index range before using sensor data
     * @note Sensor health status may change rapidly due to environmental conditions
     * @note Invalid sensor indices always return false (safe default behavior)
     * 
     * @see airspeed_sensor_enabled() Primary airspeed sensor status
     * @see airspeed_EAS(uint8_t) Access measurements from specific sensor
     * @see AP_Airspeed::healthy(uint8_t) Direct sensor health check by index
     */
    static bool airspeed_sensor_enabled(uint8_t airspeed_index) {
    #if AP_AIRSPEED_ENABLED
        const AP_Airspeed *_airspeed = AP::airspeed();
        return _airspeed != nullptr && _airspeed->use(airspeed_index) && _airspeed->healthy(airspeed_index);
    #else
        return false;
    #endif
    }

    /// @name Velocity and Motion Estimation
    /// @{
    
    /**
     * @brief Get ground velocity vector in horizontal plane (PURE VIRTUAL)
     * @details Returns the vehicle's velocity relative to the ground in the horizontal
     *          plane, expressed in North-East coordinates. This fundamental navigation
     *          measurement is derived from GPS, visual odometry, or integration of
     *          accelerometer measurements with appropriate bias compensation.
     * 
     * ## Ground Velocity Sources
     * 
     * Horizontal ground velocity estimates typically come from:
     * - **GPS Velocity**: Direct Doppler velocity measurements from GPS receivers
     * - **Visual Odometry**: Camera-based motion estimation over ground features
     * - **Wheel Odometry**: Ground vehicle wheel encoder integration (rovers)
     * - **Inertial Integration**: IMU acceleration integration with bias correction
     * - **Optical Flow**: Downward-looking camera with range sensor for velocity
     * 
     * ## Coordinate Frame Definition
     * 
     * Ground velocity vector components:
     * - **North Component (X)**: Positive velocity toward true or magnetic north
     * - **East Component (Y)**: Positive velocity toward east
     * - **Coordinate Reference**: Earth-fixed frame, typically aligned with local navigation grid
     * - **Reference Frame**: Usually NED (North-East-Down) standard aviation convention
     * 
     * ## Accuracy and Performance Characteristics
     * 
     * Ground velocity accuracy depends on:
     * - **Primary Source Quality**: GPS precision, visual feature tracking quality
     * - **Environmental Conditions**: GPS satellite geometry, lighting for vision systems
     * - **Vehicle Dynamics**: Smooth motion provides better estimates than aggressive maneuvering
     * - **Sensor Fusion**: Multiple sources improve accuracy and provide fault tolerance
     * - **Update Rate**: Typically 1-20 Hz depending on primary velocity source
     * 
     * ## Navigation Applications
     * 
     * Ground velocity is essential for:
     * - **Position Integration**: Dead-reckoning navigation when GPS unavailable
     * - **Wind Estimation**: Combined with airspeed to calculate environmental wind
     * - **Track Control**: Ground track following and path planning
     * - **Performance Monitoring**: Ground speed analysis and efficiency calculation
     * - **Safety Systems**: Ground speed limits and runway approach monitoring
     * 
     * ## Vector Magnitude and Direction
     * 
     * From the returned vector:
     * - **Ground Speed**: magnitude = √(north² + east²)
     * - **Ground Track**: direction = atan2(east_component, north_component)
     * - **Navigation Calculations**: Direct use in path planning and control
     * 
     * ## Implementation Requirements
     * 
     * Backend implementations must ensure:
     * - **Consistent Units**: Always return velocity in meters/second
     * - **Frame Alignment**: Proper coordinate frame transformation from sensor data
     * - **Bias Compensation**: Remove systematic errors from inertial integration
     * - **Health Monitoring**: Validate velocity estimates for plausibility
     * - **Update Synchronization**: Coordinate with position updates for consistency
     * 
     * @returns Two-component ground velocity vector in Earth frame
     * @retval Vector2f.x North component of ground velocity
     * @retval Vector2f.y East component of ground velocity
     * 
     * @units meters/second
     * @range Typically ±100 m/s for most vehicle types
     * @accuracy ±0.1-2 m/s depending on velocity source quality
     * @coordinate_frame North-East horizontal plane in Earth-fixed reference
     * 
     * @pre Backend must be initialized with velocity source available
     * @pre Coordinate frame transformations must be properly configured
     * @post Returns current best estimate of horizontal ground velocity
     * 
     * @warning Inaccurate ground velocity significantly affects navigation performance
     * @warning Velocity estimates may degrade during GPS outages or sensor failures
     * @note This method never fails - returns best available estimate (may be zero during initialization)
     * @note Vertical velocity component not included - use get_velocity_NED() for 3D velocity
     * 
     * @see get_velocity_NED() Three-dimensional velocity including vertical component
     * @see wind_estimate() Wind calculation using ground velocity and airspeed
     * @see groundspeed() Scalar ground speed calculation from this vector
     */
    virtual Vector2f groundspeed_vector(void) = 0;

    /**
     * @brief Get three-dimensional ground velocity in NED coordinates
     * @details Returns the complete vehicle velocity vector relative to the ground
     *          in North-East-Down coordinates. This method provides full 3D velocity
     *          information including vertical motion, but may not be available on
     *          all backends or during all operational conditions.
     * 
     * ## Three-Dimensional Velocity Components
     * 
     * The NED velocity vector includes:
     * - **North Component (X)**: Horizontal velocity toward north
     * - **East Component (Y)**: Horizontal velocity toward east  
     * - **Down Component (Z)**: Vertical velocity, positive downward (NED convention)
     * 
     * ## Velocity Source Requirements
     * 
     * Accurate 3D velocity requires:
     * - **Horizontal Sources**: GPS velocity, visual odometry, or inertial integration
     * - **Vertical Sources**: Barometric rate, GPS vertical velocity, or rangefinder rate
     * - **Sensor Fusion**: Integration of multiple sources for optimal accuracy
     * - **Bias Estimation**: Compensation for inertial sensor systematic errors
     * 
     * ## Availability Conditions
     * 
     * 3D velocity may be unavailable when:
     * - **Basic AHRS Mode**: Simple backends without inertial navigation capability
     * - **Sensor Failures**: GPS outage or barometer malfunction affecting vertical estimate
     * - **Initialization Period**: During system startup before full sensor fusion active
     * - **Degraded Conditions**: Poor sensor quality or insufficient excitation for estimation
     * 
     * ## Inertial Navigation Dependency
     * 
     * This method typically requires full inertial navigation capability:
     * - **Extended Kalman Filter**: EKF-based backends with position/velocity states  
     * - **Sensor Fusion**: Integration of IMU, GPS, barometer, and other sensors
     * - **State Estimation**: Complete navigation state including position, velocity, attitude
     * - **Error Modeling**: Comprehensive error state estimation for sensor biases
     * 
     * ## Accuracy and Performance
     * 
     * 3D velocity accuracy factors:
     * - **Horizontal Accuracy**: Usually dominated by GPS velocity precision (±0.1-1 m/s)
     * - **Vertical Accuracy**: More challenging, typically ±0.5-2 m/s depending on sensors
     * - **Update Rate**: May be lower than 2D groundspeed due to processing complexity
     * - **Temporal Consistency**: Should be temporally aligned with position estimates
     * 
     * ## Navigation Applications
     * 
     * Full 3D velocity enables:
     * - **Precise Navigation**: Complete kinematic state for advanced flight control
     * - **Energy Management**: Climb/descent rate optimization for efficiency
     * - **Collision Avoidance**: Full velocity vector for trajectory prediction
     * - **Advanced Flight Modes**: Velocity-controlled flight modes in all axes
     * - **Wind Estimation**: More accurate 3D wind calculation including vertical component
     * 
     * ## Default Implementation
     * 
     * Base class returns false as many basic AHRS implementations don't provide
     * full inertial navigation capability. Advanced EKF-based backends should
     * override this method to provide complete 3D velocity estimates.
     * 
     * @param[out] vec Three-dimensional velocity vector in NED coordinates
     * @returns true if valid 3D velocity available, false otherwise
     * @retval true Complete 3D velocity estimate available and returned
     * @retval false 3D velocity unavailable due to backend limitations or sensor issues
     * 
     * @units meters/second
     * @range Typically ±100 m/s horizontal, ±50 m/s vertical for most aircraft
     * @accuracy ±0.1-2 m/s depending on sensor quality and backend sophistication
     * @coordinate_frame North-East-Down (NED) Earth-fixed reference frame
     * 
     * @pre Backend must support full inertial navigation (EKF or equivalent)
     * @pre Required sensors (GPS, barometer, IMU) must be available and healthy
     * @post vec contains valid 3D velocity estimate if return value is true
     * 
     * @warning Not all backends support 3D velocity - always check return value
     * @note Vertical velocity accuracy generally lower than horizontal components
     * @note May be unavailable during GPS outages even if horizontal velocity available
     * 
     * @see groundspeed_vector() Two-dimensional horizontal velocity (always available)
     * @see get_vert_pos_rate_D() Kinematically consistent vertical velocity for control
     * @see wind_estimate() 3D wind calculation using complete velocity vector
     */
    virtual bool get_velocity_NED(Vector3f &vec) const WARN_IF_UNUSED {
        return false;
    }

    /**
     * @brief Get kinematically consistent vertical position rate for control loops (PURE VIRTUAL)
     * @details Returns the time derivative of vertical position that is kinematically
     *          consistent with the position estimate used by flight control systems.
     *          This specialized velocity estimate may differ from EKF vertical velocity
     *          due to error corrections and is specifically designed for control stability.
     * 
     * ## Kinematic Consistency Requirement
     * 
     * Control systems require velocity estimates that satisfy:
     * ```
     * d(position)/dt = velocity_estimate
     * ```
     * 
     * Standard EKF velocity may not satisfy this due to:
     * - **Error Corrections**: Position corrections that don't immediately affect velocity
     * - **Sensor Fusion**: Different sensors contributing to position vs. velocity estimates
     * - **Filter Dynamics**: Internal filter states creating temporary inconsistencies
     * - **Bias Corrections**: Position bias corrections not reflected in velocity
     * 
     * ## Control Loop Applications
     * 
     * Kinematically consistent velocity is essential for:
     * - **Altitude Hold**: Maintaining stable altitude without steady-state errors
     * - **Climb Rate Control**: Precise vertical speed control for energy management
     * - **Landing Control**: Smooth touchdown with accurate descent rate control
     * - **Terrain Following**: Consistent height-above-ground maintenance
     * - **Formation Flight**: Precise relative position control between vehicles
     * 
     * ## Implementation Approaches
     * 
     * Consistent vertical velocity may be derived by:
     * - **Position Differentiation**: Numerical differentiation of position estimate
     * - **Filtered Differentiation**: Low-pass filtered derivative to reduce noise
     * - **Complementary Estimation**: Blend of position derivative and direct velocity measurement
     * - **State Predictor**: Forward prediction of position change from current state
     * 
     * ## Difference from Standard Velocity
     * 
     * This estimate differs from standard velocity because:
     * - **Control Oriented**: Optimized for control loop stability rather than navigation accuracy
     * - **Position Coupled**: Directly coupled to position estimate used by controllers
     * - **Reduced Latency**: May sacrifice some accuracy for reduced control delay
     * - **Noise Characteristics**: Filtering optimized for control rather than estimation accuracy
     * 
     * ## Coordinate Frame and Sign Convention
     * 
     * Vertical position rate follows:
     * - **Positive Direction**: Positive values indicate downward motion (NED convention)
     * - **Reference Frame**: Same vertical reference as position estimate (typically MSL, AGL, or relative)
     * - **Units**: Meters per second for consistency with position units
     * - **Update Rate**: Should match control loop requirements (typically 50-400 Hz)
     * 
     * ## Quality and Performance Requirements
     * 
     * For effective control use:
     * - **Low Latency**: Minimal delay between actual motion and estimate
     * - **Low Noise**: Sufficient filtering to avoid control instability
     * - **Consistent Scaling**: Proper calibration for accurate rate representation
     * - **Bounded Values**: Reasonable limits to prevent control saturation
     * 
     * @param[out] velocity Vertical position rate in m/s (positive down)
     * @returns true if valid kinematic velocity available, false otherwise
     * @retval true Kinematically consistent vertical velocity available
     * @retval false Vertical velocity unavailable due to sensor or estimation issues
     * 
     * @units meters/second
     * @range Typically ±50 m/s for most vehicle operations
     * @accuracy ±0.1-1 m/s depending on sensor quality and filtering
     * @sign_convention Positive indicates downward motion (NED convention)
     * 
     * @pre Backend must be initialized with vertical position estimation capability
     * @pre Vertical sensors (barometer, GPS, rangefinder) must be providing data
     * @post velocity contains kinematically consistent vertical rate if return true
     * 
     * @warning This velocity may differ from navigation velocity estimates
     * @warning Control instability may result if this estimate has excessive noise or latency
     * @note Specifically designed for control loops - use get_velocity_NED() for navigation
     * @note Update rate should match control loop frequency for optimal performance
     * 
     * @see get_velocity_NED() Navigation-oriented 3D velocity estimate
     * @see get_relative_position_D_origin() Vertical position estimate used with this rate
     * @see groundspeed_vector() Horizontal velocity components
     */
    virtual bool get_vert_pos_rate_D(float &velocity) const = 0;
    
    /// @}

    /// @name Position and Origin Management
    /// @{
    
    /**
     * @brief Set navigation coordinate system origin location
     * @details Establishes the reference point for relative position calculations
     *          in local navigation coordinates. The origin typically represents
     *          the takeoff location, mission start point, or a fixed reference
     *          location for local navigation operations.
     * 
     * ## Origin Coordinate System
     * 
     * The navigation origin defines:
     * - **Reference Point**: Geographic location (latitude, longitude, altitude) for local coordinates
     * - **Coordinate Frame**: Local NED (North-East-Down) frame centered at origin
     * - **Distance Calculations**: All relative positions measured from this point
     * - **Navigation Datum**: Foundation for local navigation and mission planning
     * 
     * ## Origin Selection Criteria
     * 
     * Appropriate origins should be:
     * - **Geographically Stable**: Fixed location that won't move during operations
     * - **Operationally Relevant**: Near the center of intended operational area
     * - **Precisely Known**: Accurate coordinates to minimize navigation errors
     * - **Accessible**: Location where vehicle can safely return if necessary (home position)
     * 
     * ## Typical Origin Scenarios
     * 
     * Common origin assignments:
     * - **Takeoff Location**: Current vehicle position at startup (most common)
     * - **Home Position**: Manually set safe return location
     * - **Mission Base**: Central point for survey or operational missions  
     * - **Landing Site**: Predetermined landing location for autonomous operations
     * - **Survey Reference**: Known survey marker for high-precision applications
     * 
     * ## Backend Compatibility
     * 
     * Origin setting capability varies:
     * - **EKF Backends**: Full support with internal coordinate system management
     * - **Basic AHRS**: May not support local coordinate systems
     * - **External Navigation**: May use external system's coordinate frame
     * - **Simulation**: Virtual origins for testing and validation
     * 
     * ## Setting Restrictions
     * 
     * Origin changes may be restricted:
     * - **Timing**: Some backends only allow origin setting during initialization
     * - **Operational State**: May require vehicle to be disarmed or stationary
     * - **Accuracy Requirements**: GPS must have adequate accuracy for reliable origin
     * - **Safety Considerations**: Origin changes affect all navigation calculations
     * 
     * ## Default Implementation
     * 
     * Base class returns false as many basic backends don't support settable origins.
     * Advanced navigation backends should override this method to implement proper
     * origin management with appropriate validation and coordinate transformations.
     * 
     * @param[in] loc Geographic location to set as navigation origin
     * @returns true if origin successfully set, false if operation not supported or failed
     * @retval true Origin successfully established at specified location
     * @retval false Origin setting failed due to backend limitations or invalid location
     * 
     * @units Location class (latitude/longitude in 1E7 degrees, altitude in centimeters)
     * @coordinate_frame WGS84 geographic coordinates
     * 
     * @pre loc must contain valid geographic coordinates within Earth bounds
     * @pre Backend should be in appropriate state for origin changes (typically initialized but not armed)
     * @post Navigation origin established at specified location if return true
     * @post All subsequent relative position calculations referenced to this origin
     * 
     * @warning Changing origin during flight will cause discontinuities in relative positions
     * @warning Invalid origins can cause navigation errors affecting flight safety
     * @note Not all backends support settable origins - check return value
     * @note Origin changes affect all relative position and navigation calculations
     * 
     * @see get_origin() Retrieve current navigation origin location
     * @see get_relative_position_NED_origin() Position measurements relative to origin
     * @see Location Location class definition and coordinate handling
     */
    virtual bool set_origin(const Location &loc) {
        return false;
    }
    
    /**
     * @brief Get current navigation coordinate system origin (PURE VIRTUAL)
     * @details Retrieves the geographic location currently being used as the
     *          reference point for local navigation coordinates. This origin
     *          defines the center of the local NED coordinate frame used for
     *          relative position calculations and mission planning.
     * 
     * ## Origin Information Content
     * 
     * The returned origin location includes:
     * - **Geographic Position**: Latitude and longitude in WGS84 coordinates
     * - **Altitude Reference**: Altitude value with associated reference frame
     * - **Coordinate Frame Flags**: Indicators for altitude reference (MSL, AGL, relative)
     * - **Precision Information**: Implicitly reflects the precision of origin establishment
     * 
     * ## Origin Establishment Methods
     * 
     * Navigation origins may be established:
     * - **Automatic**: System sets origin at first GPS lock or system initialization
     * - **Manual**: User or system explicitly calls set_origin() with desired location
     * - **Mission-Based**: Origin derived from mission planning or waypoint data
     * - **External**: Origin provided by external navigation or surveying systems
     * 
     * ## Origin Validity and Accuracy
     * 
     * Origin quality depends on:
     * - **GPS Accuracy**: Quality of GPS position when origin was established
     * - **Survey Precision**: For manually surveyed or precisely known origins
     * - **Time of Establishment**: GPS constellation and environmental conditions
     * - **Reference Frame**: Consistency of altitude reference frame definition
     * 
     * ## Operational Applications
     * 
     * Origin information is used for:
     * - **Mission Planning**: Converting between geographic and relative coordinates
     * - **Return-to-Launch**: Navigating back to origin location for landing
     * - **Position Reporting**: Converting local coordinates to geographic for telemetry
     * - **Coordinate Transformation**: Interface between global and local coordinate systems
     * - **Safety Monitoring**: Ensuring vehicle operations remain within reasonable distance of origin
     * 
     * ## Backend Implementation Requirements
     * 
     * All advanced navigation backends must:
     * - **Maintain Origin**: Store and maintain origin information persistently
     * - **Coordinate Consistency**: Ensure all relative positions reference this origin
     * - **Validity Checking**: Validate origin information for geographic reasonableness
     * - **Frame Management**: Handle altitude reference frame conversions appropriately
     * 
     * ## Error Handling
     * 
     * Backends should handle cases where:
     * - **Uninitialized Origin**: Origin not yet established (return false)
     * - **Invalid Origin**: Corrupted or unreasonable origin data detected
     * - **Coordinate Conversion**: Errors in geographic coordinate transformations
     * - **Reference Frame Issues**: Altitude reference frame ambiguities
     * 
     * @param[out] ret Location structure to populate with current origin
     * @returns true if valid origin available, false otherwise  
     * @retval true Current navigation origin available and returned
     * @retval false No origin established or origin data invalid
     * 
     * @units Location class (latitude/longitude in 1E7 degrees, altitude in centimeters)
     * @coordinate_frame WGS84 geographic coordinates with altitude reference indicators
     * 
     * @pre Backend must be initialized and have opportunity to establish origin
     * @pre ret parameter must point to valid Location structure
     * @post ret contains current navigation origin if return value is true
     * @post ret unchanged if no valid origin available
     * 
     * @warning Navigation calculations invalid if origin not properly established
     * @note All backends with relative positioning must implement this method
     * @note Origin may be established automatically or through set_origin() calls
     * 
     * @see set_origin() Manually establish navigation origin location
     * @see get_relative_position_NED_origin() Position measurements relative to this origin
     * @see Location Location class for geographic coordinate handling
     */
    virtual bool get_origin(Location &ret) const = 0;

    /**
     * @brief Get 3D position relative to navigation origin in NED coordinates
     * @details Returns complete three-dimensional position relative to the navigation
     *          origin in North-East-Down coordinates. This method provides the most
     *          comprehensive position information for navigation, control, and mission
     *          execution, but requires full inertial navigation capability.
     * 
     * ## Position Vector Components
     * 
     * The NED position vector contains:
     * - **North Component (X)**: Distance north of origin (positive = north)
     * - **East Component (Y)**: Distance east of origin (positive = east)  
     * - **Down Component (Z)**: Distance below origin (positive = down, NED convention)
     * 
     * ## High-Precision Position Type
     * 
     * Uses Vector3p (high-precision position type) because:
     * - **Extended Range**: Support for large distances from origin (kilometers)
     * - **Precision Maintenance**: Maintain precision at large distances from origin
     * - **Consistent Representation**: Match precision of underlying navigation calculations
     * - **Numerical Stability**: Avoid precision loss in coordinate transformations
     * 
     * ## Inertial Navigation Dependency
     * 
     * This method requires full inertial navigation capability:
     * - **EKF Implementation**: Extended Kalman Filter with position states
     * - **GPS Integration**: GPS position measurements fused with inertial data
     * - **Coordinate Transformations**: Proper coordinate frame management
     * - **Error State Estimation**: Comprehensive error modeling and correction
     * 
     * ## Position Accuracy Characteristics
     * 
     * Position accuracy depends on:
     * - **GPS Quality**: Primary position reference accuracy and availability
     * - **Origin Precision**: Accuracy of origin establishment
     * - **Time Since GPS**: Degradation during GPS outages due to dead reckoning
     * - **Sensor Quality**: IMU and other sensor accuracy affecting drift rates
     * - **Environmental Factors**: Multipath, ionospheric effects, and interference
     * 
     * ## Coordinate Frame Consistency
     * 
     * Position measurements maintain consistency with:
     * - **Origin Definition**: Referenced to origin established by set_origin() or automatic initialization
     * - **NED Convention**: Standard North-East-Down aviation coordinate frame
     * - **Earth-Fixed Frame**: Compensated for Earth rotation and motion effects
     * - **Temporal Alignment**: Synchronized with attitude and velocity estimates
     * 
     * ## Navigation Applications
     * 
     * 3D relative position enables:
     * - **Waypoint Navigation**: Precise navigation to relative coordinate waypoints
     * - **Formation Flight**: Accurate relative positioning between multiple vehicles
     * - **Precision Landing**: Accurate approach and touchdown relative to landing zone
     * - **Obstacle Avoidance**: Precise position for collision avoidance calculations
     * - **Mission Execution**: Complete spatial awareness for autonomous operations
     * 
     * ## Availability and Limitations
     * 
     * 3D position may be unavailable due to:
     * - **Backend Limitations**: Simple AHRS without full navigation capability
     * - **GPS Outages**: Extended periods without position reference
     * - **Initialization**: During system startup before navigation convergence
     * - **Sensor Failures**: Critical sensor failures affecting position estimation
     * 
     * ## Default Implementation
     * 
     * Base class returns false as many basic AHRS implementations don't provide
     * inertial navigation. Advanced EKF-based backends should override this method
     * to provide complete relative position information.
     * 
     * @param[out] vec Three-dimensional position vector relative to origin
     * @returns true if valid 3D position available, false otherwise
     * @retval true Complete 3D relative position available and returned
     * @retval false 3D position unavailable due to backend limitations or sensor issues
     * 
     * @units meters (high-precision position type)
     * @range Typically ±100 km from origin for most navigation applications
     * @accuracy ±1-10 meters depending on GPS quality and time since last GPS update
     * @coordinate_frame North-East-Down (NED) relative to navigation origin
     * 
     * @pre Backend must support full inertial navigation (EKF or equivalent)
     * @pre Navigation origin must be established via get_origin() or set_origin()
     * @pre GPS or equivalent position reference must be available or recently available
     * @post vec contains valid 3D relative position if return value is true
     * 
     * @warning Not all backends support 3D relative position - always check return value
     * @warning Position accuracy degrades during GPS outages due to dead reckoning errors
     * @note Requires more sophisticated backends than basic attitude-only AHRS
     * @note Position precision maintained even at large distances from origin
     * 
     * @see get_relative_position_NE_origin() Horizontal position components only
     * @see get_relative_position_D_origin() Vertical position component only
     * @see get_origin() Navigation origin reference point for position calculations
     * @see Vector3p High-precision position vector type definition
     */
    virtual bool get_relative_position_NED_origin(Vector3p &vec) const WARN_IF_UNUSED {
        return false;
    }

    /**
     * @brief Get horizontal position relative to navigation origin in NE coordinates
     * @details Returns the horizontal position components relative to the navigation
     *          origin in North-East coordinates. This method provides essential
     *          horizontal positioning information for navigation while potentially
     *          being available on more backend types than full 3D positioning.
     * 
     * ## Horizontal Position Components
     * 
     * The NE position vector contains:
     * - **North Component (X)**: Distance north of origin in meters
     * - **East Component (Y)**: Distance east of origin in meters
     * - **No Vertical**: Altitude/vertical position not included (use get_relative_position_D_origin())
     * 
     * ## Positioning Sources and Methods
     * 
     * Horizontal position may be derived from:
     * - **GPS Horizontal Position**: Primary source for absolute horizontal positioning
     * - **Visual Odometry**: Camera-based relative positioning over ground features
     * - **Dead Reckoning**: Integration of vehicle motion from last known position
     * - **External Navigation**: External positioning systems (motion capture, surveying)
     * - **Optical Flow**: Downward camera with rangefinder for relative motion
     * 
     * ## Accuracy and Performance
     * 
     * Horizontal position accuracy factors:
     * - **GPS Quality**: HDOP, satellite count, and constellation geometry
     * - **Environmental Conditions**: Multipath, atmospheric effects, interference
     * - **Time Since GPS**: Accuracy degrades during GPS outages due to accumulated errors
     * - **Dead Reckoning Quality**: IMU sensor quality and calibration affects drift
     * - **Origin Precision**: Accuracy of origin establishment affects absolute accuracy
     * 
     * ## Navigation Applications
     * 
     * Horizontal relative position is used for:
     * - **Waypoint Navigation**: Following horizontal flight paths and approach corridors
     * - **Loiter Control**: Maintaining position over specified ground locations
     * - **Search Patterns**: Executing systematic search grids and survey patterns
     * - **Formation Flying**: Maintaining horizontal separation between vehicles
     * - **Boundary Monitoring**: Ensuring operations remain within designated areas
     * 
     * ## Coordinate Frame and Accuracy
     * 
     * Position characteristics:
     * - **Reference Frame**: North-East horizontal plane at navigation origin
     * - **Earth-Fixed**: Compensated for Earth rotation and motion effects
     * - **Precision Type**: Vector2p maintains precision at large distances from origin
     * - **Typical Accuracy**: 1-10 meters depending on GPS quality and conditions
     * 
     * ## Backend Compatibility
     * 
     * Horizontal positioning may be available on:
     * - **Full Navigation Systems**: EKF-based backends with complete position estimation
     * - **GPS-Only Systems**: Simpler systems using GPS position with coordinate conversion
     * - **Vision-Based Systems**: Visual odometry or SLAM-based positioning
     * - **Hybrid Systems**: Combination of multiple positioning sources
     * 
     * ## Default Implementation
     * 
     * Base class returns false as basic AHRS systems typically don't provide
     * position information. Navigation-capable backends should override this method
     * to provide horizontal positioning relative to the established origin.
     * 
     * @param[out] vecNE Two-dimensional horizontal position vector relative to origin
     * @returns true if valid horizontal position available, false otherwise
     * @retval true Horizontal relative position available and returned
     * @retval false Horizontal position unavailable due to backend limitations or sensor issues
     * 
     * @units meters (high-precision position type)
     * @range Typically ±100 km from origin for most navigation applications  
     * @accuracy ±1-10 meters depending on positioning source quality
     * @coordinate_frame North-East horizontal plane relative to navigation origin
     * 
     * @pre Navigation origin must be established and valid
     * @pre Horizontal positioning source (GPS, visual, etc.) must be available or recently available
     * @post vecNE contains valid horizontal relative position if return value is true
     * 
     * @warning Position accuracy degrades during GPS outages due to dead reckoning
     * @note May be available on more backend types than full 3D positioning
     * @note Horizontal accuracy typically better than vertical accuracy
     * 
     * @see get_relative_position_NED_origin() Complete 3D position including vertical
     * @see get_relative_position_D_origin() Vertical position component
     * @see get_origin() Navigation origin reference for position calculations
     * @see Vector2p High-precision horizontal position vector type
     */
    virtual bool get_relative_position_NE_origin(Vector2p &vecNE) const WARN_IF_UNUSED {
        return false;
    }

    /**
     * @brief Get vertical position relative to navigation origin
     * @details Returns the vertical position component relative to the navigation
     *          origin altitude. This provides altitude information in the local
     *          coordinate frame for altitude control, terrain following, and
     *          vertical navigation applications.
     * 
     * ## Vertical Position Definition
     * 
     * The vertical position represents:
     * - **Down Component**: Distance below origin altitude (positive = below origin)
     * - **NED Convention**: Follows North-East-Down coordinate system standard
     * - **Origin Reference**: Measured relative to altitude of navigation origin
     * - **High Precision**: Uses postype_t for precision at large altitude differences
     * 
     * ## Altitude Sources and Integration
     * 
     * Vertical position may be derived from:
     * - **Barometric Altitude**: Primary source for smooth, high-rate altitude estimates
     * - **GPS Altitude**: Absolute altitude reference, typically less precise than barometric
     * - **Terrain Following**: Rangefinder-based height above ground integration
     * - **Visual Odometry**: Camera-based vertical motion estimation
     * - **Sensor Fusion**: Optimal combination of multiple altitude sources in EKF
     * 
     * ## Altitude Reference Frames
     * 
     * The origin altitude may be referenced to:
     * - **Mean Sea Level (MSL)**: Absolute altitude above geoid/ellipsoid
     * - **Above Ground Level (AGL)**: Height above local terrain at origin
     * - **Barometric Reference**: Local pressure reference at origin location
     * - **Survey Datum**: Precisely surveyed altitude reference for high-accuracy applications
     * 
     * ## Accuracy and Performance Characteristics
     * 
     * Vertical position accuracy depends on:
     * - **Barometric Pressure Stability**: Weather changes affect barometric altitude
     * - **GPS Altitude Quality**: GPS vertical accuracy typically 1.5x worse than horizontal
     * - **Temperature Effects**: Atmospheric temperature affects barometric calculations
     * - **Sensor Fusion Quality**: EKF integration of multiple altitude sources
     * - **Calibration**: Proper barometer calibration and temperature compensation
     * 
     * ## Navigation and Control Applications
     * 
     * Vertical relative position is essential for:
     * - **Altitude Hold**: Maintaining constant altitude relative to origin
     * - **Climb/Descent Control**: Precise vertical rate and altitude management
     * - **Terrain Following**: Maintaining consistent height above varying terrain
     * - **Landing Approach**: Precision altitude control during approach and touchdown
     * - **Mission Planning**: Altitude waypoint execution relative to origin
     * 
     * ## Environmental Considerations
     * 
     * Vertical position affected by:
     * - **Weather Changes**: Barometric pressure variations due to weather systems
     * - **Temperature Gradients**: Non-standard atmospheric conditions
     * - **Terrain Effects**: Local terrain influence on atmospheric pressure
     * - **Seasonal Variations**: Long-term atmospheric pressure changes
     * 
     * ## Default Implementation
     * 
     * Base class returns false as basic AHRS systems typically don't provide
     * position information. Navigation-capable backends with altitude estimation
     * should override this method to provide vertical positioning capability.
     * 
     * @param[out] posD Vertical position relative to origin (positive = below origin)
     * @returns true if valid vertical position available, false otherwise
     * @retval true Vertical relative position available and returned
     * @retval false Vertical position unavailable due to backend limitations or sensor issues
     * 
     * @units meters (high-precision position type)
     * @range Typically ±10,000 meters for most aviation applications
     * @accuracy ±0.5-5 meters depending on altitude source and environmental conditions
     * @sign_convention Positive values indicate position below navigation origin
     * 
     * @pre Navigation origin must be established with valid altitude reference
     * @pre Altitude sensor (barometer, GPS, etc.) must be available and calibrated
     * @post posD contains valid vertical relative position if return value is true
     * 
     * @warning Barometric altitude affected by weather changes and temperature
     * @warning GPS altitude typically less accurate than barometric for short-term variations
     * @note Vertical accuracy often lower than horizontal position accuracy
     * @note Sign convention: positive down consistent with NED coordinate system
     * 
     * @see get_relative_position_NED_origin() Complete 3D position including horizontal
     * @see get_relative_position_NE_origin() Horizontal position components
     * @see get_vert_pos_rate_D() Kinematically consistent vertical velocity
     * @see get_origin() Navigation origin including altitude reference
     */
    virtual bool get_relative_position_D_origin(postype_t &posD) const WARN_IF_UNUSED {
        return false;
    }
    
    /// @}

    /**
     * @brief Calculate scalar ground speed from horizontal velocity vector
     * @details Computes the magnitude of the horizontal ground velocity vector
     *          to provide scalar ground speed information. This convenience method
     *          is particularly useful for ground vehicles and applications requiring
     *          simple speed rather than vector velocity information.
     * 
     * ## Calculation Method
     * 
     * Ground speed is calculated as:
     * ```cpp
     * ground_speed = √(north_velocity² + east_velocity²)
     * ```
     * 
     * This represents the magnitude of horizontal motion regardless of direction.
     * 
     * ## Application Context
     * 
     * Scalar ground speed is particularly useful for:
     * - **Ground Vehicles**: Primary speed reference for rovers and surface vehicles
     * - **Speed Monitoring**: Simple speed limits and performance monitoring
     * - **Energy Calculations**: Power consumption and efficiency analysis
     * - **Display Systems**: Human-readable speed information for operators
     * - **Data Logging**: Simplified speed recording for analysis
     * 
     * ## Relationship to Vector Velocity
     * 
     * This method provides scalar magnitude while groundspeed_vector() provides:
     * - **Direction Information**: North/East components for navigation
     * - **Vector Operations**: Addition, subtraction for wind calculations
     * - **Control Applications**: Directional velocity control and tracking
     * 
     * ## Performance Characteristics
     * 
     * - **Computational Efficiency**: Simple magnitude calculation from cached vector
     * - **Update Rate**: Inherits update rate from groundspeed_vector() method
     * - **Accuracy**: Same accuracy characteristics as underlying vector measurement
     * - **Non-Virtual**: Inline calculation provides minimal overhead
     * 
     * @returns Scalar ground speed magnitude
     * @retval ≥0.0 Ground speed magnitude in meters/second
     * 
     * @units meters/second
     * @range 0 to maximum vehicle speed capability
     * @accuracy Inherits accuracy from groundspeed_vector() measurement
     * 
     * @pre Backend must be initialized and providing velocity estimates
     * @post Returns current ground speed magnitude
     * 
     * @note This is a non-virtual convenience method using groundspeed_vector()
     * @note Always returns non-negative value (speed magnitude)
     * @note Ground vehicles may prefer this over airspeed measurements
     * 
     * @see groundspeed_vector() Underlying vector velocity measurement
     * @see get_velocity_NED() Three-dimensional velocity vector
     */
    float groundspeed(void) {
        return groundspeed_vector().length();
    }

    /// @name Sensor Configuration and Health
    /// @{

    /**
     * @brief Check if compass will be used for yaw estimation (PURE VIRTUAL)
     * @details Determines whether the backend is configured to use compass/magnetometer
     *          measurements for yaw (heading) estimation. This information is critical
     *          for pre-flight checks, sensor validation, and understanding the
     *          navigation system's dependency on magnetic field measurements.
     * 
     * ## Compass Integration Factors
     * 
     * Compass usage depends on:
     * - **User Configuration**: COMPASS_USE parameter and related settings
     * - **Compass Health**: Magnetometer calibration quality and current health status
     * - **Alternative Sources**: Availability of GPS course, external navigation, or dual-antenna GPS
     * - **Vehicle Type**: Some platforms rely more heavily on compass than others
     * - **Flight Mode**: Certain modes may require compass while others do not
     * - **Environmental Factors**: Magnetic interference levels and declination availability
     * 
     * ## Compass-Dependent Operations
     * 
     * When compass is used for yaw:
     * - **Heading Reference**: Compass provides absolute heading reference
     * - **GPS Outage Navigation**: Heading maintained during GPS signal loss
     * - **Initial Heading**: Compass establishes initial yaw estimate during startup
     * - **Yaw Drift Compensation**: Long-term correction of gyro yaw drift
     * - **Magnetic Declination**: Correction for magnetic variation at current location
     * 
     * ## Alternative Yaw Sources
     * 
     * When compass is not used:
     * - **GPS Course**: Ground track from GPS velocity when moving
     * - **External Navigation**: External heading source (motion capture, survey, etc.)
     * - **Dual-Antenna GPS**: GPS compass using multiple GPS receivers
     * - **Visual Odometry**: Camera-based heading estimation from visual features
     * - **Dead Reckoning**: Pure gyro integration from known initial heading
     * 
     * ## Pre-Arm Check Implications
     * 
     * Compass usage affects pre-flight validation:
     * - **Compass Required**: Full compass calibration and health checks mandatory
     * - **Compass Optional**: Compass checks may be relaxed or bypassed
     * - **Backup Available**: Alternative yaw sources provide redundancy
     * - **Environment Suitability**: Indoor/magnetically disturbed environments
     * 
     * ## Operational Characteristics
     * 
     * Compass-based yaw estimation provides:
     * - **Absolute Reference**: True or magnetic north reference
     * - **Stationary Operation**: Heading available even when vehicle not moving
     * - **Environmental Sensitivity**: Affected by magnetic interference and declination
     * - **Calibration Dependency**: Requires periodic calibration for accuracy
     * 
     * ## Backend Implementation Requirements
     * 
     * Implementations must consider:
     * - **Configuration Changes**: Dynamic reconfiguration during flight
     * - **Health Monitoring**: Continuous assessment of compass health
     * - **Failover Logic**: Graceful transition when compass becomes unavailable
     * - **Accuracy Assessment**: Realistic assessment of heading accuracy with/without compass
     * 
     * @returns true if compass is configured for yaw estimation, false otherwise
     * @retval true Compass/magnetometer will be used for yaw estimation
     * @retval false Compass not used, alternative yaw sources employed
     * 
     * @pre Backend must be initialized and compass configuration determined
     * @post Return value reflects current compass usage configuration
     * 
     * @warning Compass usage may change during flight due to health or interference issues
     * @note Return value affects pre-arm check requirements and flight mode availability
     * @note Alternative yaw sources may provide adequate performance for many applications
     * 
     * @see using_noncompass_for_yaw() Alternative yaw source detection
     * @see pre_arm_check() Pre-flight validation including compass requirements
     * @see AP_Compass::use() Compass configuration and health management
     */
    virtual bool use_compass(void) = 0;

    /**
     * @brief Get attitude quaternion for NED to body frame rotation (PURE VIRTUAL)
     * @details Returns the unit quaternion representing the rotation from Earth
     *          frame (NED) to vehicle body frame (XYZ). Quaternions provide a
     *          singularity-free attitude representation that's optimal for control
     *          systems and coordinate transformations.
     * 
     * ## Quaternion Representation
     * 
     * The attitude quaternion q = [w, x, y, z] represents:
     * - **Scalar Part (w)**: Real component of quaternion
     * - **Vector Part (x,y,z)**: Imaginary components representing rotation axis
     * - **Unit Magnitude**: |q| = 1 for valid rotation quaternion
     * - **Rotation Direction**: From NED Earth frame to XYZ body frame
     * 
     * ## Coordinate Frame Transformation
     * 
     * The quaternion transforms vectors from Earth (NED) to body (XYZ) frame:
     * ```
     * v_body = q ⊗ v_earth ⊗ q*
     * ```
     * Where ⊗ represents quaternion multiplication and q* is quaternion conjugate.
     * 
     * ## Quaternion Components and Euler Relationship
     * 
     * Quaternion components relate to Euler angles (roll φ, pitch θ, yaw ψ):
     * ```
     * w = cos(φ/2)cos(θ/2)cos(ψ/2) + sin(φ/2)sin(θ/2)sin(ψ/2)
     * x = sin(φ/2)cos(θ/2)cos(ψ/2) - cos(φ/2)sin(θ/2)sin(ψ/2)
     * y = cos(φ/2)sin(θ/2)cos(ψ/2) + sin(φ/2)cos(θ/2)sin(ψ/2)
     * z = cos(φ/2)cos(θ/2)sin(ψ/2) - sin(φ/2)sin(θ/2)cos(ψ/2)
     * ```
     * 
     * ## Advantages Over Euler Angles
     * 
     * Quaternions provide:
     * - **No Singularities**: No gimbal lock at ±90° pitch angles
     * - **Computational Efficiency**: Fewer trigonometric operations for rotations
     * - **Numerical Stability**: Better numerical properties for integration
     * - **Interpolation**: Smooth interpolation via SLERP (spherical linear interpolation)
     * - **Composition**: Easy composition of multiple rotations
     * 
     * ## Control System Applications
     * 
     * Quaternion attitude is preferred for:
     * - **Attitude Control**: Avoiding singularities in control laws
     * - **Setpoint Tracking**: Smooth attitude command following
     * - **Path Planning**: Orientation interpolation for smooth flight paths
     * - **Multi-Copter Control**: Natural representation for omnidirectional vehicles
     * - **Advanced Algorithms**: Model predictive control and nonlinear control
     * 
     * ## Quaternion Validity and Normalization
     * 
     * Valid attitude quaternions must satisfy:
     * - **Unit Magnitude**: w² + x² + y² + z² = 1
     * - **Finite Values**: All components must be finite (no NaN or infinity)
     * - **Consistent Handedness**: Right-handed coordinate system convention
     * - **Temporal Continuity**: Smooth evolution over time without jumps
     * 
     * ## Conversion and Interoperability
     * 
     * Quaternion can be converted to:
     * - **Euler Angles**: For human-readable attitude display
     * - **Direction Cosine Matrix**: For efficient coordinate transformations
     * - **Axis-Angle**: For rotation visualization and analysis
     * - **Rodrigues Parameters**: For certain control applications
     * 
     * @param[out] quat Quaternion representing NED to body frame rotation
     * @returns true if valid quaternion available, false otherwise
     * @retval true Valid attitude quaternion available and returned
     * @retval false Attitude quaternion unavailable due to estimation issues
     * 
     * @units dimensionless (unit quaternion)
     * @range w,x,y,z ∈ [-1,1] with constraint w² + x² + y² + z² = 1
     * @accuracy Depends on underlying attitude estimation accuracy
     * @coordinate_frames Rotation from NED Earth frame to XYZ body frame
     * 
     * @pre Backend must be initialized and actively estimating attitude
     * @pre quat parameter must point to valid Quaternion structure
     * @post quat contains valid unit quaternion if return value is true
     * @post Quaternion magnitude should be 1.0 within numerical precision
     * 
     * @warning Invalid quaternions can cause control system instability
     * @warning Always validate return value before using quaternion for control
     * @note Quaternion representation preferred over Euler angles for control systems
     * @note Quaternion components may jump between equivalent representations (q and -q)
     * 
     * @see get_results() Access to Euler angle representation via Estimates structure
     * @see Quaternion Quaternion class definition and mathematical operations
     * @see Matrix3f DCM representation available in Estimates structure
     */
    virtual bool get_quaternion(Quaternion &quat) const WARN_IF_UNUSED = 0;

    /**
     * @brief Check overall AHRS backend health status (PURE VIRTUAL)
     * @details Provides comprehensive assessment of backend health including sensor
     *          status, estimation quality, and system functionality. This critical
     *          safety method indicates whether the AHRS backend is providing
     *          reliable estimates suitable for flight operations.
     * 
     * ## Health Assessment Criteria
     * 
     * Backend health evaluation typically includes:
     * 
     * ### Sensor Health Assessment
     * - **IMU Status**: Gyroscope and accelerometer functionality and calibration
     * - **GPS Health**: Satellite count, HDOP, position accuracy, and signal quality
     * - **Compass Status**: Magnetometer calibration, interference levels, consistency
     * - **Barometer Health**: Pressure sensor functionality and noise levels
     * - **Airspeed Sensor**: Sensor availability and measurement plausibility (if equipped)
     * 
     * ### Estimation Quality Validation
     * - **Filter Convergence**: EKF covariance bounds and numerical stability
     * - **Innovation Consistency**: Measurement residuals within expected statistical bounds
     * - **Attitude Accuracy**: Attitude estimate consistency and drift characteristics
     * - **Position Accuracy**: GPS-based position estimate quality and consistency
     * - **Temporal Consistency**: Smooth evolution of estimates over time
     * 
     * ### System Integration Health
     * - **Data Flow**: Proper sensor data acquisition and processing
     * - **Computational Performance**: Real-time processing meeting deadline requirements
     * - **Memory Management**: Proper memory usage without leaks or corruption
     * - **Parameter Consistency**: Valid configuration parameters and settings
     * 
     * ## Health Status Implications
     * 
     * When backend is healthy:
     * - **Full Capability**: All navigation and attitude functions available
     * - **Flight Mode Access**: Complete flight mode capability enabled
     * - **Control Authority**: Full flight envelope and performance available
     * - **Safety Systems**: All failsafes and safety features operational
     * 
     * When backend is unhealthy:
     * - **Degraded Operation**: Reduced capability or accuracy
     * - **Mode Restrictions**: Some flight modes may be unavailable
     * - **Safety Limitations**: Enhanced monitoring or operator intervention required
     * - **Emergency Procedures**: May trigger failsafe actions or emergency modes
     * 
     * ## Dynamic Health Monitoring
     * 
     * Health status may change due to:
     * - **Sensor Failures**: Hardware component failures or degradation
     * - **Environmental Conditions**: GPS outages, magnetic interference, severe weather
     * - **System Load**: Computational overload affecting estimation performance
     * - **Configuration Changes**: Parameter changes affecting system operation
     * - **External Interference**: Radio frequency interference or jamming
     * 
     * ## Integration with Safety Systems
     * 
     * Backend health status integrates with:
     * - **Pre-Arm Checks**: Health verification before allowing vehicle arming
     * - **In-Flight Monitoring**: Continuous health assessment during flight operations
     * - **Failsafe Systems**: Trigger emergency actions when health degraded
     * - **Ground Control**: Health status reporting for operator awareness
     * - **Data Logging**: Health events recorded for post-flight analysis
     * 
     * ## Implementation Considerations
     * 
     * Robust health assessment should:
     * - **Conservative Approach**: Err on side of caution for safety
     * - **Clear Thresholds**: Well-defined criteria for healthy vs. unhealthy status
     * - **Hysteresis**: Prevent rapid health status oscillation
     * - **Comprehensive Coverage**: Monitor all critical aspects of backend operation
     * - **Performance Impact**: Minimize computational overhead of health monitoring
     * 
     * @returns true if backend is healthy and providing reliable estimates, false otherwise
     * @retval true Backend operating normally with reliable attitude and navigation estimates
     * @retval false Backend experiencing issues that may affect estimation quality or availability
     * 
     * @pre Backend must be initialized and actively processing sensor data
     * @post Return value reflects current comprehensive health assessment
     * 
     * @warning Unhealthy backends may provide unreliable estimates affecting flight safety
     * @warning Flight operations should be restricted or terminated when backend reports unhealthy
     * @note Health status may change rapidly during sensor failures or environmental disturbances
     * @note Health assessment criteria may vary between different backend implementations
     * 
     * @see pre_arm_check() Pre-flight health validation with detailed failure reporting
     * @see attitudes_consistent() Multi-core consistency validation
     * @see initialised() Backend initialization status
     */
    virtual bool healthy(void) const = 0;

    /**
     * @brief Check if AHRS backend has completed initialization
     * @details Indicates whether the backend has finished its initialization process
     *          and is ready for normal operation. Initialization includes sensor
     *          setup, parameter loading, coordinate frame establishment, and
     *          initial state estimation convergence.
     * 
     * ## Initialization Process Stages
     * 
     * AHRS initialization typically includes:
     * - **Hardware Setup**: Sensor interface configuration and communication establishment
     * - **Parameter Loading**: Configuration parameter retrieval from persistent storage
     * - **Sensor Calibration**: Loading and applying sensor calibration data
     * - **Coordinate Frames**: Establishing body-to-sensor and Earth-to-body transformations
     * - **Initial Estimates**: Establishing initial attitude and navigation state estimates
     * - **Filter Initialization**: Setting up state covariance and process noise parameters
     * 
     * ## Initialization Dependencies
     * 
     * Successful initialization requires:
     * - **Sensor Availability**: Critical sensors (IMU, GPS, compass) must be detected and responsive
     * - **Valid Configuration**: Parameter values must be within valid ranges
     * - **Calibration Data**: Sensor calibration parameters must be available and valid
     * - **Environmental Conditions**: Adequate sensor signals for initial state estimation
     * 
     * ## Usage in System Startup
     * 
     * Initialization status is used for:
     * - **Startup Sequencing**: Ensuring AHRS ready before other systems depend on it
     * - **Error Detection**: Identifying initialization failures requiring attention
     * - **Graceful Degradation**: Managing system behavior when initialization incomplete
     * - **User Feedback**: Informing operators of system readiness status
     * 
     * ## Default Implementation
     * 
     * Base class returns true as simple backends may not have complex initialization.
     * Advanced backends with lengthy initialization processes should override this
     * method to provide accurate initialization status.
     * 
     * @returns true if initialization completed successfully, false otherwise
     * @retval true Backend fully initialized and ready for normal operation
     * @retval false Initialization still in progress or failed
     * 
     * @pre Backend construction completed and init() method called
     * @post Return value reflects current initialization status
     * 
     * @note Default implementation returns true for backwards compatibility
     * @note Complex backends should override to provide meaningful initialization status
     * @warning Using backend before initialization complete may result in invalid estimates
     * 
     * @see started() Alternative name for initialization status check
     * @see init() Backend initialization method
     * @see healthy() Overall backend health including initialization status
     */
    virtual bool initialised(void) const {
        return true;
    };
    
    /**
     * @brief Alternative method name for initialization status check  
     * @details Provides alternative naming for checking backend initialization status.
     *          This method is functionally identical to initialised() and is provided
     *          for API compatibility and user preference.
     * 
     * ## Method Equivalence
     * 
     * This method simply calls initialised() and provides identical functionality:
     * - Same return value and semantics
     * - Same initialization criteria  
     * - Same usage patterns and applications
     * 
     * ## Naming Convention
     * 
     * Both method names are provided to accommodate:
     * - **Regional Spelling**: "initialised" (British) vs "initialized" (American)
     * - **API Consistency**: Consistency with other ArduPilot naming conventions
     * - **Legacy Compatibility**: Maintaining compatibility with existing code
     * 
     * @returns true if backend startup completed successfully, false otherwise
     * @retval true Backend fully started and ready for normal operation
     * @retval false Startup still in progress or failed
     * 
     * @see initialised() Primary initialization status method
     */
    virtual bool started(void) const {
        return initialised();
    };
    
    /// @}

    /// @name State Reset and Diagnostic Information
    /// @{

    /**
     * @brief Get yaw angle change from most recent yaw reset event
     * @details Retrieves information about the most recent yaw angle reset including
     *          the magnitude of the yaw angle change and the time when the reset
     *          occurred. This information is essential for understanding navigation
     *          discontinuities and validating reset-based error recovery.
     * 
     * ## Yaw Reset Scenarios
     * 
     * Yaw angle resets occur during:
     * - **Compass Recalibration**: New magnetometer calibration requiring heading realignment
     * - **GPS Course Alignment**: Aligning heading estimate with GPS ground track
     * - **External Heading Update**: Integration of external navigation heading reference
     * - **Magnetic Interference Recovery**: Recovering from detected magnetic field disturbances
     * - **EKF Divergence Recovery**: Resetting heading when estimation diverges
     * - **Manual Reset Requests**: Operator-initiated heading corrections
     * 
     * ## Reset Information Content
     * 
     * The method provides:
     * - **Angle Change**: Magnitude of yaw angle discontinuity in radians
     * - **Reset Timestamp**: System time when reset occurred (milliseconds since boot)
     * - **Reset Occurrence**: Whether any reset has occurred since system startup
     * 
     * ## Applications and Usage
     * 
     * Reset information is used for:
     * - **Navigation Continuity**: Understanding heading discontinuities in flight logs
     * - **Control System Adaptation**: Adjusting control responses after heading resets
     * - **Data Analysis**: Post-flight analysis of navigation performance and events
     * - **Sensor Health Assessment**: Tracking frequency and magnitude of required resets
     * - **Validation**: Ensuring reset operations completed as expected
     * 
     * ## Timestamp Interpretation
     * 
     * The returned timestamp indicates:
     * - **Recent Reset**: Non-zero timestamp indicates recent reset event
     * - **No Reset**: Zero timestamp indicates no reset has occurred since startup
     * - **System Time**: Milliseconds since system boot for correlation with other events
     * - **Event Sequencing**: Chronological ordering of reset events
     * 
     * ## Default Implementation
     * 
     * Base class returns 0 (no reset occurred) as many simple backends don't
     * perform yaw resets. Advanced EKF-based backends with reset capability
     * should override this method to provide actual reset event history.
     * 
     * @param[out] yawAng Yaw angle change in radians from most recent reset
     * @returns System timestamp of last yaw reset, or 0 if no reset occurred
     * @retval >0 Timestamp in milliseconds since boot when last yaw reset occurred
     * @retval 0 No yaw reset has occurred since system startup
     * 
     * @units yawAng: radians, return: milliseconds since boot
     * @range yawAng: typically [-π, +π], timestamp: 0 to system uptime
     * @accuracy Depends on system clock precision and reset detection accuracy
     * 
     * @pre Backend must be initialized and maintaining reset event history
     * @post yawAng contains valid angle change if return value > 0
     * @post yawAng unchanged if no reset occurred (return value = 0)
     * 
     * @warning Large or frequent yaw resets may indicate system or sensor problems
     * @note Default implementation returns 0 (no reset) for backwards compatibility
     * @note Reset information persists only until next reset event
     * 
     * @see request_yaw_reset() Method to request yaw angle reset
     * @see getLastPosNorthEastReset() Position reset information
     * @see AP_NavEKF::getLastYawResetAngle() EKF-specific reset information
     */
    virtual uint32_t getLastYawResetAngle(float &yawAng) {
        return 0;
    };

    /**
     * @brief Get horizontal position change from most recent position reset
     * @details Retrieves information about the most recent horizontal position reset
     *          including the North-East position change vector and the time when
     *          the reset occurred. This data is crucial for understanding navigation
     *          discontinuities and maintaining position reference continuity.
     * 
     * ## Position Reset Triggers
     * 
     * Horizontal position resets typically occur during:
     * - **GPS Signal Reacquisition**: Large position corrections when GPS signal restored
     * - **EKF Lane Switching**: Position alignment when switching between estimation cores  
     * - **External Navigation Integration**: Position updates from external navigation systems
     * - **Manual Position Corrections**: Operator-initiated position corrections
     * - **Origin Changes**: Navigation origin updates causing position reference shifts
     * - **Filter Divergence Recovery**: Position corrections after estimation divergence
     * 
     * ## Reset Vector Information
     * 
     * The position change vector contains:
     * - **North Component**: Position change in meters toward north
     * - **East Component**: Position change in meters toward east
     * - **Magnitude**: Total horizontal position discontinuity
     * - **Direction**: Direction of position correction relative to North
     * 
     * ## Navigation Impact Assessment
     * 
     * Position reset information enables:
     * - **Flight Path Analysis**: Understanding trajectory discontinuities in logs
     * - **Control System Adaptation**: Adjusting position control after resets
     * - **Mission Continuity**: Ensuring mission execution continues appropriately after resets
     * - **Sensor Validation**: Assessing GPS and navigation sensor performance
     * - **Safety Monitoring**: Detecting excessive position corrections indicating problems
     * 
     * ## Coordinate Frame and Reference
     * 
     * Position changes are expressed in:
     * - **Earth Frame**: North-East horizontal plane at current location
     * - **Local Coordinates**: Relative to current navigation origin
     * - **Consistent Units**: Meters for direct distance interpretation
     * - **Vector Format**: Enables magnitude and direction calculations
     * 
     * ## Usage in Control Systems
     * 
     * Reset information supports:
     * ~~~ 
     * - **Waypoint Adjustment**: Correcting waypoint targets after position resets
     * - **Path Planning**: Accounting for position discontinuities in trajectory planning
     * - **Formation Control**: Maintaining formation when individual vehicles experience resets
     * - **Collision Avoidance**: Updating obstacle maps after position corrections
     * 
     * ## Default Implementation
     * 
     * Base class returns 0 (no reset) as basic backends typically don't perform
     * position resets. Navigation-capable backends with reset functionality should
     * override this method to provide position reset event history.
     * 
     * @param[out] pos North-East position change vector from most recent reset
     * @returns System timestamp of last position reset, or 0 if no reset occurred
     * @retval >0 Timestamp in milliseconds since boot when last position reset occurred
     * @retval 0 No position reset has occurred since system startup
     * 
     * @units pos: meters (North-East), return: milliseconds since boot
     * @range pos: typically ±1000m, timestamp: 0 to system uptime
     * @accuracy Limited by position estimate precision and reset detection
     * @coordinate_frame North-East horizontal plane in Earth-fixed reference
     * 
     * @pre Backend must support position estimation with reset capability
     * @post pos contains valid position change vector if return value > 0
     * @post pos unchanged if no reset occurred (return value = 0)
     * 
     * @warning Large position resets may indicate GPS or navigation system problems
     * @warning Control systems should account for position discontinuities after resets
     * @note Default implementation returns 0 for backends without reset capability
     * @note Reset information may be overwritten by subsequent reset events
     * 
     * @see getLastVelNorthEastReset() Velocity reset information
     * @see getLastPosDownReset() Vertical position reset information
     * @see check_lane_switch() EKF lane switching that may cause position resets
     */
    virtual uint32_t getLastPosNorthEastReset(Vector2f &pos) WARN_IF_UNUSED {
        return 0;
    };

    /**
     * @brief Get horizontal velocity change from most recent velocity reset
     * @details Retrieves information about the most recent horizontal velocity reset
     *          including the North-East velocity change vector and timing information.
     *          This data helps understand velocity discontinuities and their impact
     *          on navigation and control system performance.
     * 
     * ## Velocity Reset Scenarios
     * 
     * Horizontal velocity resets occur during:
     * - **GPS Velocity Corrections**: Large velocity updates when GPS data indicates estimation errors
     * - **EKF Core Switching**: Velocity alignment when transitioning between estimation cores
     * - **Sensor Fusion Updates**: Velocity corrections from new sensor integration
     * - **External Navigation**: Velocity updates from external navigation systems
     * - **Filter Reinitialization**: Velocity reset during navigation filter restarts
     * - **Bias Corrections**: Velocity adjustments due to accelerometer bias updates
     * 
     * ## Velocity Change Vector
     * 
     * The reset vector provides:
     * - **North Velocity Change**: Velocity correction in meters/second toward north
     * - **East Velocity Change**: Velocity correction in meters/second toward east
     * - **Magnitude**: Total horizontal velocity discontinuity magnitude
     * - **Direction**: Direction of velocity correction relative to North
     * 
     * ## Control System Impact
     * 
     * Velocity resets affect:
     * - **Control Loop Stability**: Sudden velocity changes may cause control responses
     * - **Flight Path Smoothness**: Velocity discontinuities can affect trajectory execution
     * - **Energy Management**: Velocity corrections impact kinetic energy calculations
     * - **Predictive Algorithms**: Path prediction algorithms require velocity continuity
     * - **Safety Monitoring**: Large velocity corrections may trigger safety responses
     * 
     * ## Integration with Navigation Systems
     * 
     * Reset information supports:
     * - **Kalman Filter Tuning**: Understanding when and why velocity corrections occur
     * - **Sensor Health Assessment**: Monitoring frequency and magnitude of required corrections
     * - **Performance Analysis**: Evaluating navigation system accuracy and stability
     * - **Algorithm Development**: Improving estimation algorithms based on reset patterns
     * 
     * ## Temporal Characteristics
     * 
     * Velocity reset timing provides:
     * - **Event Correlation**: Matching velocity resets with other system events
     * - **Frequency Analysis**: Understanding reset frequency and patterns
     * - **System Health**: Excessive resets may indicate underlying problems
     * - **Performance Metrics**: Reset frequency as navigation system performance indicator
     * 
     * ## Default Implementation
     * 
     * Base class returns 0 (no reset) as simple backends don't typically perform
     * velocity resets. Advanced navigation backends with sophisticated sensor fusion
     * should override this method to provide velocity reset event tracking.
     * 
     * @param[out] vel North-East velocity change vector from most recent reset
     * @returns System timestamp of last velocity reset, or 0 if no reset occurred
     * @retval >0 Timestamp in milliseconds since boot when last velocity reset occurred
     * @retval 0 No velocity reset has occurred since system startup
     * 
     * @units vel: meters/second (North-East), return: milliseconds since boot
     * @range vel: typically ±50 m/s, timestamp: 0 to system uptime
     * @accuracy Limited by velocity estimate precision and reset detection
     * @coordinate_frame North-East horizontal plane in Earth-fixed reference
     * 
     * @pre Backend must support velocity estimation with reset capability
     * @post vel contains valid velocity change vector if return value > 0
     * @post vel unchanged if no reset occurred (return value = 0)
     * 
     * @warning Large velocity resets may indicate sensor or estimation problems
     * @warning Control systems should be robust to velocity discontinuities
     * @note Default implementation returns 0 for backends without reset capability
     * @note Const method - can be called from const contexts
     * 
     * @see getLastPosNorthEastReset() Position reset information
     * @see getLastPosDownReset() Vertical position reset information
     * @see get_velocity_NED() Current velocity estimate
     */
    virtual uint32_t getLastVelNorthEastReset(Vector2f &vel) const WARN_IF_UNUSED {
        return 0;
    };

    /**
     * @brief Get vertical position change from most recent altitude reset
     * @details Retrieves information about the most recent vertical position reset
     *          including the altitude change magnitude and timing. This information
     *          is critical for understanding altitude discontinuities and their
     *          impact on vertical navigation and control systems.
     * 
     * ## Vertical Position Reset Triggers
     * 
     * Altitude resets typically occur during:
     * - **Barometer Calibration**: Barometric pressure reference updates
     * - **GPS Altitude Corrections**: Large altitude corrections from GPS altitude data
     * - **Terrain Database Updates**: Corrections based on terrain elevation data
     * - **Height Datum Changes**: Reference altitude changes for navigation origin
     * - **Rangefinder Integration**: Altitude corrections from ground-ranging sensors
     * - **External Altitude Sources**: Updates from external navigation or surveying systems
     * 
     * ## Altitude Reference Considerations
     * 
     * Vertical position resets may involve:
     * - **Mean Sea Level (MSL)**: Absolute altitude above geoid reference
     * - **Above Ground Level (AGL)**: Height above local terrain surface
     * - **Barometric Reference**: Local pressure altitude at reference conditions
     * - **Navigation Origin**: Altitude relative to established navigation reference
     * 
     * ## Reset Magnitude Significance
     * 
     * The altitude change magnitude indicates:
     * - **Small Resets (<1m)**: Normal sensor fusion corrections and calibration updates
     * - **Medium Resets (1-10m)**: Significant sensor corrections or reference changes  
     * - **Large Resets (>10m)**: Major estimation errors or sensor failures
     * - **Reset Frequency**: Frequent resets may indicate system health issues
     * 
     * ## Control System Impact
     * 
     * Vertical resets affect:
     * - **Altitude Hold**: Sudden altitude reference changes impact altitude control
     * - **Climb/Descent Control**: Vertical velocity calculations affected by resets
     * - **Terrain Following**: Ground-relative altitude calculations may be disrupted
     * - **Landing Control**: Critical during precision approach and landing phases
     * - **Safety Systems**: Altitude-based safety limits and warnings may be affected
     * 
     * ## Sign Convention and Units
     * 
     * Altitude change follows:
     * - **Positive Values**: Altitude increased (vehicle moved up relative to reference)
     * - **Negative Values**: Altitude decreased (vehicle moved down relative to reference)
     * - **Meter Units**: Direct interpretation of vertical position change
     * - **NED Convention**: Consistent with Down-positive coordinate system
     * 
     * ## Default Implementation
     * 
     * Base class returns 0 (no reset) as basic backends don't typically perform
     * altitude resets. Advanced backends with barometric altitude integration or
     * sophisticated vertical navigation should override this method.
     * 
     * @param[out] posDelta Vertical position change from most recent reset (positive = up)
     * @returns System timestamp of last vertical position reset, or 0 if no reset occurred
     * @retval >0 Timestamp in milliseconds since boot when last vertical reset occurred
     * @retval 0 No vertical position reset has occurred since system startup
     * 
     * @units posDelta: meters, return: milliseconds since boot
     * @range posDelta: typically ±1000m, timestamp: 0 to system uptime
     * @accuracy Limited by altitude estimate precision and reset detection
     * @sign_convention Positive indicates altitude increase (upward motion)
     * 
     * @pre Backend must support vertical position estimation with reset capability
     * @post posDelta contains valid altitude change if return value > 0
     * @post posDelta unchanged if no reset occurred (return value = 0)
     * 
     * @warning Large altitude resets may indicate barometer or navigation problems
     * @warning Critical to account for altitude discontinuities in landing and terrain following
     * @note Default implementation returns 0 for backends without reset capability
     * @note Sign convention: positive = altitude increase (opposite to NED Down convention)
     * 
     * @see getLastPosNorthEastReset() Horizontal position reset information
     * @see resetHeightDatum() Method to perform controlled altitude datum reset
     * @see get_relative_position_D_origin() Current vertical position estimate
     */
    virtual uint32_t getLastPosDownReset(float &posDelta) WARN_IF_UNUSED {
        return 0;
    };

    /**
     * @brief Reset barometric height datum to current altitude
     * @details Performs a controlled reset of the height reference datum by adjusting
     *          barometer calibration and EKF origin altitude while maintaining
     *          continuity in the relative height estimate. This operation is useful
     *          for eliminating accumulated altitude errors and establishing new
     *          altitude references.
     * 
     * ## Height Datum Reset Process
     * 
     * The reset operation involves:
     * 1. **Current Height Capture**: Record current EKF height estimate
     * 2. **Barometer Zero**: Reset barometer to read zero at current altitude
     * 3. **EKF Height Reset**: Reset EKF internal height state to zero
     * 4. **Origin Adjustment**: Adjust navigation origin altitude to maintain continuity
     * 5. **Reference Update**: Update all height references to new datum
     * 
     * ## Continuity Preservation
     * 
     * The reset maintains navigation continuity by ensuring:
     * ```
     * new_total_height = new_ekf_height + new_origin_height = old_total_height
     * ```
     * Where:
     * - new_ekf_height = 0 (reset to zero)
     * - new_origin_height = old_ekf_height + old_origin_height
     * 
     * ## Use Cases and Applications
     * 
     * Height datum reset is beneficial for:
     * - **Long Duration Flights**: Eliminating accumulated barometric altitude drift
     * - **Multi-Leg Missions**: Resetting altitude reference between mission segments
     * - **Landing Preparation**: Establishing local altitude reference for precision landing
     * - **Survey Operations**: Setting consistent altitude datum for survey missions
     * - **Altitude Error Correction**: Correcting known altitude reference errors
     * 
     * ## Operational Restrictions
     * 
     * Reset may not be performed when:
     * - **Rangefinder Primary**: System using rangefinder as primary height source
     * - **GPS Altitude Primary**: System configured for GPS altitude as primary reference
     * - **Flight Mode Restrictions**: Some flight modes may prevent datum changes
     * - **System State**: Vehicle must be in appropriate state for datum reset
     * - **Sensor Health**: Barometer must be healthy and providing valid data
     * 
     * ## Barometric vs. Rangefinder Height
     * 
     * Reset behavior depends on height source:
     * - **Barometric Height**: Full reset capability with datum adjustment
     * - **Rangefinder Height**: No reset performed (returns false)
     * - **GPS Height**: May or may not support reset depending on backend
     * - **Fused Height**: Reset may affect only barometric component
     * 
     * ## Timing and Safety Considerations
     * 
     * Safe datum reset requires:
     * - **Stable Flight**: Vehicle should be in stable flight condition
     * - **Operator Awareness**: Clear indication to operator that reset occurred
     * - **Control Adaptation**: Control systems should handle datum discontinuity
     * - **Mission Planning**: Mission altitudes may need adjustment after reset
     * 
     * ## Default Implementation
     * 
     * Base class returns false as many backends don't support height datum reset.
     * Backends with barometric altitude integration and EKF-based height estimation
     * should override this method to provide actual reset capability.
     * 
     * @returns true if height datum reset successfully performed, false otherwise
     * @retval true Height datum reset completed, barometer and EKF origin adjusted
     * @retval false Reset not performed due to configuration, sensor, or safety restrictions
     * 
     * @pre Barometer must be available and configured as height source
     * @pre Vehicle should be in stable flight condition appropriate for datum changes
     * @post Barometer reading reset to zero at current altitude if return true
     * @post EKF height state reset to zero with origin altitude adjusted if return true
     * @post Height continuity maintained across reset operation if return true
     * 
     * @warning Height datum reset may cause temporary altitude control disturbances
     * @warning Mission altitude references may need adjustment after datum reset
     * @note Returns false when rangefinder is primary height source
     * @note Operation should be logged for post-flight analysis and debugging
     * 
     * @see get_relative_position_D_origin() Current vertical position relative to origin
     * @see getLastPosDownReset() Information about recent vertical position resets
     * @see AP_Baro::update_calibration() Barometer calibration update procedures
     */
    virtual bool resetHeightDatum(void) WARN_IF_UNUSED {
        return false;
    }
    
    /// @}

    /// @name Diagnostic and Filter Information  
    /// @{

    /**
     * @brief Get navigation filter innovation values for diagnostic analysis
     * @details Retrieves innovation (measurement residual) values from the navigation
     *          filter, providing insight into measurement consistency and filter
     *          performance. Innovations represent the difference between predicted
     *          and actual sensor measurements, indicating estimation accuracy.
     * 
     * ## Innovation Definition and Significance
     * 
     * Innovation values represent measurement residuals:
     * ```
     * innovation = measurement - predicted_measurement
     * ```
     * Where:
     * - **Zero Innovation**: Perfect agreement between measurement and prediction
     * - **Small Innovation**: Good filter performance with minor corrections
     * - **Large Innovation**: Measurement inconsistency or filter divergence
     * - **Innovation Pattern**: Persistent bias may indicate calibration issues
     * 
     * ## Innovation Categories Provided
     * 
     * The method returns innovations for:
     * 
     * ### Velocity Innovations (velInnov)
     * - **North Velocity**: Innovation in meters/second for northward velocity
     * - **East Velocity**: Innovation in meters/second for eastward velocity  
     * - **Down Velocity**: Innovation in meters/second for downward velocity
     * 
     * ### Position Innovations (posInnov)
     * - **North Position**: Innovation in meters for northward position
     * - **East Position**: Innovation in meters for eastward position
     * - **Down Position**: Innovation in meters for downward position (altitude)
     * 
     * ### Magnetometer Innovations (magInnov)
     * - **Mag X**: Innovation in magnetic field X-axis component
     * - **Mag Y**: Innovation in magnetic field Y-axis component  
     * - **Mag Z**: Innovation in magnetic field Z-axis component
     * 
     * ### Airspeed Innovation (tasInnov)
     * - **True Airspeed**: Innovation in meters/second for airspeed measurement
     * 
     * ### Yaw Innovation (yawInnov)
     * - **Yaw Angle**: Innovation in radians for heading/yaw angle
     * 
     * ## Diagnostic Applications
     * 
     * Innovation analysis enables:
     * - **Filter Health Assessment**: Monitoring filter convergence and performance
     * - **Sensor Validation**: Detecting sensor failures, biases, or calibration errors
     * - **System Tuning**: Adjusting filter parameters and noise characteristics
     * - **Fault Detection**: Identifying navigation system anomalies and failures
     * - **Performance Analysis**: Quantifying estimation accuracy and consistency
     * 
     * ## Interpretation Guidelines
     * 
     * Innovation magnitude interpretation:
     * - **Velocity Innovations**: Typically <0.5 m/s for healthy system
     * - **Position Innovations**: Typically <5m for GPS-based navigation
     * - **Magnetometer Innovations**: Typically <50 milliGauss for good magnetic environment
     * - **Airspeed Innovations**: Typically <2 m/s for calibrated airspeed system
     * - **Yaw Innovations**: Typically <0.1 radians (~6°) for stable heading
     * 
     * ## Statistical Characteristics
     * 
     * In a well-functioning filter:
     * - **Zero Mean**: Innovations should average to zero over time
     * - **White Noise**: Innovations should be uncorrelated over time
     * - **Bounded Variance**: Innovation variance should match filter expectations
     * - **Gaussian Distribution**: Innovations should follow normal distribution
     * 
     * ## Backend Compatibility
     * 
     * Innovation data availability depends on:
     * - **EKF Backends**: Full innovation set typically available
     * - **Simple Backends**: May return false or limited innovation data
     * - **Filter State**: Filter must be initialized and converged
     * - **Sensor Availability**: Innovations only available for active sensors
     * 
     * ## Default Implementation
     * 
     * Base class returns false as simple backends don't typically maintain
     * innovation statistics. Advanced EKF-based backends should override this
     * method to provide comprehensive innovation reporting.
     * 
     * @param[out] velInnov Velocity innovations [North, East, Down] in m/s
     * @param[out] posInnov Position innovations [North, East, Down] in meters
     * @param[out] magInnov Magnetometer innovations [X, Y, Z] in body frame
     * @param[out] tasInnov True airspeed innovation in m/s
     * @param[out] yawInnov Yaw angle innovation in radians
     * @returns true if innovation data available and returned, false otherwise
     * @retval true Innovation data successfully retrieved and populated
     * @retval false Innovation data not available from this backend
     * 
     * @units velInnov: m/s, posInnov: m, magInnov: sensor units, tasInnov: m/s, yawInnov: radians
     * @accuracy Depends on filter implementation and sensor characteristics
     * @coordinate_frame Position/velocity: NED Earth frame, magnetometer: body frame
     * 
     * @pre Backend must be initialized and actively estimating navigation state
     * @post Innovation values populated if return value is true
     * @post Output parameters unchanged if return value is false
     * 
     * @note Default implementation returns false for backends without innovation tracking
     * @note Innovation magnitudes provide insight into sensor health and filter performance
     * @note Persistent large innovations may indicate sensor failures or calibration issues
     * 
     * @see get_variances() Normalized innovation variance information
     * @see get_vel_innovations_and_variances_for_source() Source-specific velocity innovations
     * @see AP_NavEKF::getInnovations() EKF-specific innovation retrieval
     */
    virtual bool get_innovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const {
        return false;
    }

    /**
     * @brief Get comprehensive navigation filter status information  
     * @details Retrieves detailed status information from the navigation filter
     *          including convergence state, sensor usage, and health indicators.
     *          This comprehensive status provides insight into filter operation
     *          and sensor integration for diagnostic and monitoring purposes.
     * 
     * ## Filter Status Categories
     * 
     * The nav_filter_status union typically includes:
     * 
     * ### Estimation Status Flags
     * - **Attitude Valid**: Attitude estimate converged and reliable
     * - **Horizontal Velocity Valid**: North-East velocity estimates available
     * - **Vertical Velocity Valid**: Down velocity estimate available  
     * - **Horizontal Position Valid**: North-East position estimates available
     * - **Vertical Position Valid**: Altitude estimate available
     * 
     * ### Sensor Integration Status
     * - **GPS Used**: GPS measurements actively integrated into filter
     * - **Compass Used**: Magnetometer measurements used for heading
     * - **Optical Flow Used**: Optical flow providing velocity updates
     * - **Terrain Valid**: Terrain height estimate available and reliable
     * - **Dead Reckoning**: Operating in GPS-denied mode using IMU only
     * 
     * ### Filter Health Indicators
     * - **Filter Converged**: Navigation filter reached convergence
     * - **Filter Diverged**: Filter estimates becoming unreliable
     * - **Innovation Consistency**: Measurements consistent with predictions
     * - **Covariance Health**: Filter uncertainty estimates reasonable
     * 
     * ## Status Information Applications
     * 
     * Filter status enables:
     * - **Pre-Flight Checks**: Validating filter readiness before vehicle operation
     * - **In-Flight Monitoring**: Continuous assessment of navigation system health
     * - **Fault Detection**: Early identification of navigation system problems
     * - **Mode Selection**: Determining appropriate flight modes based on capability
     * - **Safety Systems**: Triggering failsafes when filter performance degrades
     * 
     * ## Status Reliability and Interpretation
     * 
     * Status interpretation guidelines:
     * - **Conservative Assessment**: Status flags err on side of caution for safety
     * - **Dynamic Updates**: Status may change rapidly during sensor transitions
     * - **Hysteresis**: Status changes include hysteresis to prevent oscillation
     * - **Composite Indicators**: Overall health based on multiple individual checks
     * 
     * ## Integration with ArduPilot Systems
     * 
     * Filter status integrates with:
     * - **Pre-Arm Checks**: Status validation before allowing vehicle arming
     * - **Flight Mode Restrictions**: Limiting modes based on available estimates
     * - **Failsafe Systems**: Triggering emergency procedures when status degrades
     * - **Telemetry**: Reporting navigation system status to ground control
     * - **Data Logging**: Recording status changes for post-flight analysis
     * 
     * ## Backend-Specific Implementation
     * 
     * Status availability and detail varies by backend:
     * - **EKF Backends**: Comprehensive status with detailed sensor integration flags
     * - **Simple DCM**: Basic attitude and limited navigation status
     * - **External Navigation**: Status reflecting external system capability
     * - **Simulation**: Full status simulation for testing and development
     * 
     * ## Default Implementation
     * 
     * Base class returns false as basic backends don't maintain comprehensive
     * filter status. Advanced navigation backends should override this method
     * to provide detailed operational status information.
     * 
     * @param[out] status Navigation filter status structure with comprehensive flags
     * @returns true if status information available and populated, false otherwise
     * @retval true Filter status successfully retrieved and populated in status parameter
     * @retval false Filter status not available from this backend
     * 
     * @pre Backend must be initialized and actively processing navigation data
     * @post status structure populated with current filter status if return true
     * @post status structure unchanged if return false
     * 
     * @note Default implementation returns false for backends without status tracking
     * @note Status flags provide safety-critical information for flight operations
     * @note Status may change rapidly during GPS outages or sensor failures
     * 
     * @see nav_filter_status Union definition for status flag details
     * @see healthy() Overall backend health assessment
     * @see pre_arm_check() Pre-flight validation using filter status
     */
    virtual bool get_filter_status(union nav_filter_status &status) const {
        return false;
    }

    /**
     * @brief Get normalized innovation variance values for filter performance assessment
     * @details Retrieves innovation variance values normalized by expected variance,
     *          providing statistical measures of measurement consistency and filter
     *          health. Normalized variances indicate how well measurements agree
     *          with filter predictions relative to expected uncertainty levels.
     * 
     * ## Normalized Innovation Variance Definition
     * 
     * Normalized variance is calculated as:
     * ```
     * normalized_variance = (innovation^2) / expected_innovation_variance
     * ```
     * Where:
     * - **Value = 0**: Perfect measurement consistency (innovation = 0)
     * - **Value = 1**: Maximum acceptable inconsistency (innovation at noise limit)
     * - **Value > 1**: Excessive inconsistency indicating potential problems
     * - **Value << 1**: Very good measurement agreement (possibly over-confident filter)
     * 
     * ## Variance Categories Provided
     * 
     * ### Velocity Variance (velVar)
     * - **Composite Metric**: Combined North-East-Down velocity consistency
     * - **Range**: 0.0 (perfect) to >1.0 (excessive inconsistency)
     * - **Threshold**: Values >1.0 may indicate velocity estimation problems
     * 
     * ### Position Variance (posVar)
     * - **Horizontal Position**: Combined North-East position consistency
     * - **GPS Integration**: Reflects GPS measurement agreement with predictions
     * - **Threshold**: Values >1.0 may indicate position estimation divergence
     * 
     * ### Height Variance (hgtVar)
     * - **Vertical Position**: Altitude measurement consistency with predictions
     * - **Barometric/GPS**: May reflect barometer or GPS altitude agreement
     * - **Threshold**: Values >1.0 may indicate altitude sensor problems
     * 
     * ### Magnetometer Variance (magVar)
     * - **3-Axis Vector**: Individual X, Y, Z magnetometer consistency values
     * - **Magnetic Environment**: Reflects magnetic field measurement quality
     * - **Interference Detection**: High values may indicate magnetic interference
     * 
     * ### True Airspeed Variance (tasVar)
     * - **Airspeed Consistency**: Airspeed sensor agreement with predictions
     * - **Calibration Quality**: Reflects airspeed sensor calibration accuracy
     * - **Dynamic Pressure**: May indicate pitot-static system problems
     * 
     * ## Statistical Interpretation and Thresholds
     * 
     * Variance interpretation guidelines:
     * - **0.0 - 0.5**: Excellent measurement consistency, filter performing well
     * - **0.5 - 1.0**: Good performance, measurements within expected uncertainty
     * - **1.0 - 2.0**: Marginal performance, increased monitoring recommended
     * - **>2.0**: Poor consistency, potential sensor or filter problems
     * 
     * ## Filter Tuning Applications
     * 
     * Variance information supports:
     * - **Process Noise Tuning**: Adjusting filter process noise parameters
     * - **Measurement Noise Tuning**: Calibrating sensor noise characteristics
     * - **Sensor Health Monitoring**: Detecting sensor degradation or failures
     * - **Environmental Assessment**: Understanding environmental impact on sensors
     * - **Filter Performance**: Quantifying overall estimation system performance
     * 
     * ## Diagnostic Workflow Integration
     * 
     * Variance analysis typically combined with:
     * - **Innovation Values**: Raw measurement residuals from get_innovations()
     * - **Filter Status**: Overall filter health from get_filter_status()
     * - **Sensor Health**: Individual sensor status and calibration state
     * - **Environmental Context**: Wind, temperature, magnetic field conditions
     * 
     * ## Real-Time vs. Statistical Analysis
     * 
     * Variance information useful for:
     * - **Real-Time Monitoring**: Immediate detection of measurement problems
     * - **Trending Analysis**: Long-term sensor and filter performance assessment  
     * - **Threshold Alerting**: Automated warnings when consistency degrades
     * - **Post-Flight Analysis**: Detailed performance evaluation and tuning
     * 
     * ## Default Implementation
     * 
     * Base class returns false as simple backends don't maintain variance
     * statistics. EKF-based backends with comprehensive sensor fusion should
     * override this method to provide normalized variance reporting.
     * 
     * @param[out] velVar Normalized velocity innovation variance (composite)
     * @param[out] posVar Normalized horizontal position innovation variance  
     * @param[out] hgtVar Normalized height/altitude innovation variance
     * @param[out] magVar Normalized magnetometer innovation variance [X,Y,Z]
     * @param[out] tasVar Normalized true airspeed innovation variance
     * @returns true if variance data available and populated, false otherwise
     * @retval true Variance data successfully retrieved and populated
     * @retval false Variance data not available from this backend
     * 
     * @units All variance values are dimensionless normalized ratios
     * @range 0.0 (perfect consistency) to >1.0 (excessive inconsistency)
     * @threshold 1.0 represents nominal maximum acceptable inconsistency
     * 
     * @pre Backend must be initialized with active sensor fusion
     * @pre Filter must have sufficient data for variance calculations
     * @post Variance values populated if return value is true
     * @post Output parameters unchanged if return value is false
     * 
     * @note Normalized variances provide statistical measures independent of sensor units
     * @note Values >1.0 indicate measurements exceeding expected noise characteristics
     * @note Useful for automated filter health monitoring and alerting systems
     * 
     * @see get_innovations() Raw innovation values for detailed analysis
     * @see get_filter_status() Overall filter health and convergence status
     * @see AP_NavEKF::getVariances() EKF-specific variance reporting
     */
    virtual bool get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const {
        return false;
    }

    /**
     * @brief Get velocity innovations and variances for specific sensor source
     * @details Retrieves velocity innovation and variance information for a specific
     *          sensor source, enabling detailed analysis of individual sensor
     *          performance and contribution to navigation estimation. This method
     *          provides source-specific diagnostic information for advanced
     *          sensor health monitoring and system tuning.
     * 
     * ## Sensor Source Identification
     * 
     * The source parameter identifies sensor sources based on AP_NavEKF_Source::SourceXY:
     * - **0**: None/Invalid - No velocity source active
     * - **1**: GPS - GPS velocity measurements
     * - **2**: Beacon - External beacon positioning system
     * - **3**: Range Beacon - Radio frequency ranging beacons
     * - **4**: Optical Flow - Vision-based velocity estimation
     * - **5**: External Navigation - External positioning/motion capture system
     * - **6**: Wheel Encoders - Ground vehicle wheel odometry
     * - **7**: External Visual Odometry - Camera-based motion estimation
     * 
     * ## Source-Specific Innovation Analysis
     * 
     * Per-source innovation analysis enables:
     * - **Individual Sensor Health**: Monitoring each sensor's measurement consistency
     * - **Sensor Comparison**: Comparing performance between different velocity sources
     * - **Fusion Weighting**: Understanding how different sources contribute to final estimate
     * - **Fault Isolation**: Identifying which specific sensor may be experiencing problems
     * - **Environmental Impact**: Understanding how conditions affect different sensor types
     * 
     * ## Innovation Vector Components
     * 
     * The innovations vector contains:
     * - **North Component**: Velocity innovation in meters/second toward north
     * - **East Component**: Velocity innovation in meters/second toward east  
     * - **Down Component**: Velocity innovation in meters/second downward (may be zero)
     * 
     * ## Variance Vector Components
     * 
     * The variances vector contains corresponding uncertainties:
     * - **North Variance**: Expected innovation variance for north velocity component
     * - **East Variance**: Expected innovation variance for east velocity component
     * - **Down Variance**: Expected innovation variance for down velocity component
     * 
     * ## Multi-Source Sensor Fusion Context
     * 
     * Source-specific analysis supports:
     * - **Weighted Fusion**: Understanding how filter weights different sources
     * - **Source Switching**: Monitoring when filter switches between sources
     * - **Redundancy Assessment**: Evaluating backup sensor capability
     * - **Quality Metrics**: Quantifying individual source contribution quality
     * - **Calibration Validation**: Assessing individual sensor calibration accuracy
     * 
     * ## Diagnostic Applications
     * 
     * Per-source innovation data enables:
     * - **Sensor Ranking**: Identifying most reliable velocity sources
     * - **Predictive Maintenance**: Early detection of sensor degradation
     * - **Environmental Adaptation**: Understanding sensor performance in different conditions
     * - **System Optimization**: Tuning fusion parameters for optimal performance
     * - **Fault Diagnosis**: Isolating specific sensor failures or miscalibrations
     * 
     * ## Innovation Interpretation by Source Type
     * 
     * ### GPS Velocity (Source 1)
     * - **Typical Range**: ±2 m/s innovations for healthy GPS
     * - **Environmental Factors**: Affected by multipath, ionospheric conditions
     * - **Quality Indicators**: HDOP, satellite count, velocity accuracy estimates
     * 
     * ### Optical Flow (Source 4)
     * - **Typical Range**: ±1 m/s innovations for good lighting/texture
     * - **Environmental Factors**: Lighting conditions, surface texture, altitude
     * - **Quality Indicators**: Feature count, correlation quality, processing time
     * 
     * ### External Navigation (Source 5)
     * - **Typical Range**: ±0.5 m/s innovations for high-precision systems
     * - **Environmental Factors**: Line-of-sight, update rate, system accuracy
     * - **Quality Indicators**: Signal strength, latency, position accuracy
     * 
     * ## Default Implementation
     * 
     * Base class returns false as source-specific innovation tracking requires
     * advanced sensor fusion capabilities. EKF-based backends with multi-source
     * velocity fusion should override this method.
     * 
     * @param[in] source Sensor source identifier (0-7, see AP_NavEKF_Source::SourceXY)
     * @param[out] innovations Velocity innovations [North, East, Down] in m/s
     * @param[out] variances Innovation variances [North, East, Down] in (m/s)²
     * @returns true if data available for specified source, false otherwise
     * @retval true Innovation and variance data successfully retrieved for source
     * @retval false Source not active, invalid, or data not available
     * 
     * @units innovations: m/s, variances: (m/s)²
     * @range innovations: typically ±10 m/s, variances: typically 0.01-100 (m/s)²
     * @coordinate_frame NED Earth-fixed reference frame
     * 
     * @pre Backend must support multi-source velocity fusion
     * @pre source parameter must be valid source identifier (0-7)
     * @post innovations and variances populated if return value is true
     * @post Output parameters unchanged if return value is false
     * 
     * @note Source availability depends on sensor configuration and health
     * @note Down component may be zero for horizontal-only sensors (GPS, optical flow)
     * @note Useful for diagnosing multi-sensor navigation system performance
     * 
     * @see AP_NavEKF_Source::SourceXY Sensor source identifier definitions
     * @see get_innovations() Overall innovation values across all sources
     * @see get_variances() Normalized variance values for filter assessment
     */
    virtual bool get_vel_innovations_and_variances_for_source(uint8_t source, Vector3f &innovations, Vector3f &variances) const WARN_IF_UNUSED {
        return false;
    }

    /**
     * @brief Send EKF status report via MAVLink telemetry (PURE VIRTUAL)
     * @details Transmits comprehensive Extended Kalman Filter status information
     *          to ground control station via MAVLink protocol. This critical
     *          telemetry function provides real-time monitoring of navigation
     *          system health, sensor integration status, and estimation quality
     *          for flight operations and diagnostic purposes.
     * 
     * ## MAVLink EKF Status Messages
     * 
     * Typical EKF status reporting includes:
     * 
     * ### EKF_STATUS_REPORT Message
     * - **Filter Health Flags**: Overall filter convergence and health status
     * - **Velocity Variance**: Horizontal and vertical velocity estimate uncertainty
     * - **Position Variance**: Horizontal and vertical position estimate uncertainty  
     * - **Compass Variance**: Magnetometer measurement consistency indicators
     * - **Terrain Height Variance**: Terrain height estimate uncertainty (if available)
     * 
     * ### VIBRATION Message Integration
     * - **IMU Vibration Levels**: Accelerometer and gyroscope vibration measurements
     * - **Vibration Impact**: Effect of vibration on navigation estimate quality
     * - **Clipping Detection**: Sensor saturation due to excessive vibration or dynamics
     * 
     * ### Innovation and Variance Reporting
     * - **Measurement Residuals**: Innovation values for key sensor measurements
     * - **Statistical Consistency**: Normalized innovation variances for health assessment
     * - **Sensor Integration**: Status of individual sensor fusion and health
     * 
     * ## Ground Control Integration
     * 
     * Status reporting supports:
     * - **Real-Time Monitoring**: Continuous assessment of navigation system performance
     * - **Alert Generation**: Automatic warnings when EKF performance degrades
     * - **Diagnostic Displays**: Graphical representation of filter health and status
     * - **Data Logging**: Recording EKF status for post-flight analysis
     * - **Operator Feedback**: Clear indication of navigation system reliability
     * 
     * ## Flight Safety Integration
     * 
     * EKF status reporting contributes to:
     * - **Pre-Flight Validation**: Confirming navigation system readiness before flight
     * - **In-Flight Monitoring**: Continuous safety assessment during autonomous operations
     * - **Failsafe Decision Making**: Providing data for automated safety system decisions
     * - **Manual Intervention**: Supporting operator decisions during degraded conditions
     * 
     * ## Message Rate and Prioritization
     * 
     * Status reporting typically includes:
     * - **Standard Rate**: Regular status updates at 1-5 Hz for normal operations
     * - **High Rate**: Increased reporting frequency during navigation system transitions
     * - **Priority Messaging**: Immediate status updates when critical conditions detected
     * - **Bandwidth Management**: Adaptive reporting rate based on telemetry link capacity
     * 
     * ## Multi-Core EKF Reporting
     * 
     * For systems with multiple EKF cores:
     * - **Primary Core Status**: Status of currently active navigation filter
     * - **Secondary Core Health**: Health status of backup/redundant filters
     * - **Core Switching Events**: Reporting when system switches between filter cores
     * - **Consensus Monitoring**: Agreement between multiple running filters
     * 
     * ## Backend-Specific Implementation
     * 
     * Different backends provide varying levels of detail:
     * - **EKF2/EKF3 Backends**: Comprehensive status with detailed sensor integration
     * - **DCM Backend**: Basic attitude status and limited navigation information
     * - **External Navigation**: Status reflecting external system capability and health
     * - **SITL Backend**: Full simulation status for testing and development
     * 
     * ## Diagnostic and Debugging Support
     * 
     * Status reporting aids:
     * - **Remote Diagnosis**: Enabling ground-based analysis of in-flight navigation issues
     * - **Performance Optimization**: Data for tuning navigation filter parameters
     * - **Sensor Health Assessment**: Monitoring individual sensor contribution and health
     * - **Environmental Impact Analysis**: Understanding how conditions affect navigation
     * 
     * @param[in] link MAVLink communication channel for status message transmission
     * 
     * @pre Backend must be initialized and actively estimating navigation state
     * @pre MAVLink communication link must be active and available
     * @post EKF status information transmitted via specified MAVLink channel
     * 
     * @warning Critical method for flight safety - must provide accurate status information
     * @note Implementation must handle potential communication link failures gracefully
     * @note Status reporting frequency should adapt to navigation system health and criticality
     * 
     * @see GCS_MAVLINK MAVLink communication interface and message transmission
     * @see EKF_STATUS_REPORT MAVLink message definition for status reporting
     * @see get_filter_status() Local filter status information retrieval
     */
    virtual void send_ekf_status_report(class GCS_MAVLINK &link) const = 0;

    /// @}

    /// @name Control System Integration and Limits
    /// @{

    /**
     * @brief Get maximum height limit for control system operation
     * @details Retrieves the maximum altitude that should be observed by flight
     *          control loops, providing safety-critical height limiting for
     *          autonomous operations. This limit helps prevent vehicles from
     *          exceeding safe operational altitudes due to navigation errors
     *          or control system malfunctions.
     * 
     * ## Height Limit Sources and Rationale
     * 
     * Height control limits may be derived from:
     * - **Regulatory Constraints**: Maximum altitude limits imposed by aviation regulations
     * - **Safety Margins**: Conservative altitude limits for safe autonomous operation
     * - **Sensor Range Limits**: Maximum altitude where sensors maintain adequate performance
     * - **Communication Range**: Altitude limits based on telemetry and control link range
     * - **Emergency Recovery**: Maximum altitude allowing safe emergency descent procedures
     * - **Environmental Factors**: Weather, terrain, or airspace-specific altitude restrictions
     * 
     * ## Control System Integration
     * 
     * Height limits integrate with flight control through:
     * - **Altitude Control**: Maximum altitude setpoint enforcement in altitude hold modes
     * - **Mission Planning**: Automatic altitude constraint application during mission execution
     * - **Climb Rate Limiting**: Preventing excessive climb rates approaching altitude limits
     * - **Safety Monitoring**: Triggering warnings or failsafe actions when approaching limits
     * - **Auto Landing**: Initiating automatic landing procedures when limits exceeded
     * 
     * ## Limit Enforcement Strategies
     * 
     * Control systems may implement limits through:
     * - **Soft Limits**: Gradual control authority reduction approaching maximum altitude
     * - **Hard Limits**: Absolute altitude ceiling with immediate control intervention
     * - **Warning Zones**: Alert generation when approaching height restrictions
     * - **Automatic Descent**: Initiated descent procedures when limits approached or exceeded
     * 
     * ## Dynamic Limit Updates
     * 
     * Height limits may change based on:
     * - **Flight Phase**: Different limits for takeoff, cruise, approach, and landing
     * - **Aircraft Configuration**: Limits may vary with aircraft loading or configuration
     * - **Environmental Conditions**: Weather-dependent altitude restrictions
     * - **Mission Context**: Mission-specific altitude constraints and requirements
     * - **Regulatory Updates**: Real-time updates to airspace restrictions
     * 
     * ## Safety and Certification Considerations
     * 
     * Height limiting supports:
     * - **Regulatory Compliance**: Ensuring operation within legal altitude restrictions
     * - **Risk Management**: Limiting potential consequences of control system failures
     * - **Insurance Requirements**: Meeting insurance policy requirements for autonomous operations
     * - **Certification Standards**: Supporting certification requirements for commercial operations
     * 
     * ## Backend Implementation Variations
     * 
     * Limit availability varies by backend:
     * - **Advanced EKF Backends**: May provide sophisticated altitude limiting based on multiple factors
     * - **Simple Backends**: May not implement height limiting (returns false)
     * - **External Navigation**: May provide limits based on external system constraints
     * - **Simulation**: May provide configurable limits for testing different scenarios
     * 
     * ## Integration with Other Safety Systems
     * 
     * Height limits coordinate with:
     * - **Geofencing**: Vertical geofence boundaries for spatial flight restrictions
     * - **Battery Failsafe**: Ensuring adequate battery for descent from maximum altitude
     * - **Communication Failsafe**: Maintaining communication link within altitude limits
     * - **Weather Systems**: Avoiding dangerous weather conditions at high altitudes
     * 
     * ## Default Implementation
     * 
     * Base class returns false indicating no height limiting is required. Backends
     * implementing safety-critical altitude management should override this method
     * to provide appropriate height control limits.
     * 
     * @param[out] limit Maximum height limit in meters above origin/sea level
     * @returns true if height limiting required and limit provided, false otherwise
     * @retval true Height limit active and limit value populated
     * @retval false No height limiting required by this backend
     * 
     * @units limit: meters
     * @range limit: typically 0-500m above ground level, or 0-3000m above sea level
     * @accuracy Depends on altitude reference system and regulatory requirements
     * @altitude_reference May be relative to launch point, ground level, or mean sea level
     * 
     * @pre Backend must be initialized and aware of operational constraints
     * @post limit contains valid height constraint if return value is true
     * @post limit unchanged if return value is false (no limiting required)
     * 
     * @warning Height limits are safety-critical and must be conservatively implemented
     * @warning Control systems must reliably enforce limits to prevent regulatory violations
     * @note Default implementation returns false (no limiting) for backwards compatibility
     * @note Limit may change dynamically based on flight phase and environmental conditions
     * 
     * @see set_terrain_hgt_stable() Terrain height reference stability indication
     * @see get_relative_position_D_origin() Current altitude relative to origin
     * @see AP_Fence Geofencing system for spatial flight restrictions
     */
    virtual bool get_hgt_ctrl_limit(float &limit) const WARN_IF_UNUSED { return false; };

    /**
     * @brief Set terrain height stability indication for height reference usage
     * @details Informs the backend whether the terrain underneath the vehicle is
     *          stable and suitable for use as a height reference. This information
     *          is distinct from terrain following and affects how the navigation
     *          system manages altitude references and height estimation accuracy.
     * 
     * ## Terrain Stability Assessment Criteria
     * 
     * Terrain stability evaluation considers:
     * - **Surface Consistency**: Uniform terrain height without significant variations
     * - **Measurement Reliability**: Consistent rangefinder or terrain database readings
     * - **Temporal Stability**: Terrain height remains constant over time (not moving objects)
     * - **Spatial Uniformity**: Terrain height consistent across vehicle's operational area
     * - **Environmental Factors**: Weather conditions not affecting terrain measurements
     * 
     * ## Stable vs. Unstable Terrain Characteristics
     * 
     * ### Stable Terrain (stable = true)
     * - **Flat Ground**: Level surfaces with minimal height variation (<1m variation)
     * - **Solid Surfaces**: Concrete, asphalt, packed earth, or other firm surfaces
     * - **Static Environment**: No moving objects or changing surface conditions
     * - **Good Visibility**: Clear line-of-sight for rangefinder measurements
     * - **Consistent Materials**: Uniform surface properties for reliable ranging
     * 
     * ### Unstable Terrain (stable = false)
     * - **Rough Terrain**: Significant height variations, rocks, vegetation, or obstacles
     * - **Water Surfaces**: Moving water, waves, or reflective surfaces causing measurement errors
     * - **Vegetation**: Tall grass, crops, or foliage causing inconsistent height references
     * - **Moving Objects**: Vehicles, people, or other dynamic elements below aircraft
     * - **Poor Visibility**: Dust, fog, or other conditions affecting rangefinder performance
     * 
     * ## Impact on Height Reference Selection
     * 
     * Terrain stability affects navigation system behavior:
     * 
     * ### When Terrain is Stable
     * - **Enhanced Altitude Accuracy**: Terrain height can improve altitude estimation
     * - **Ground Reference**: Stable terrain provides reliable ground-relative height
     * - **Landing Assistance**: Terrain data supports precision landing operations
     * - **Safety Margins**: More accurate height above ground for safety calculations
     * 
     * ### When Terrain is Unstable  
     * - **Barometric Preference**: Increased reliance on barometric altitude
     * - **GPS Altitude**: Greater weight on GPS altitude measurements
     * - **Conservative Operation**: Larger safety margins due to height uncertainty
     * - **Reduced Precision**: Less precise ground-relative altitude information
     * 
     * ## Applications Beyond Terrain Following
     * 
     * This terrain stability indication is specifically NOT for terrain following,
     * but rather supports:
     * - **Height Reference Selection**: Choosing optimal altitude measurement sources
     * - **Navigation Filter Tuning**: Adjusting sensor weights based on terrain reliability
     * - **Safety System Configuration**: Setting appropriate height-based safety margins
     * - **Landing System Operation**: Configuring landing systems for terrain conditions
     * - **Obstacle Avoidance**: Understanding ground reference quality for obstacle detection
     * 
     * ## Dynamic Terrain Assessment
     * 
     * Terrain stability may change due to:
     * - **Vehicle Movement**: Moving over different terrain types during flight
     * - **Environmental Changes**: Weather conditions affecting surface visibility
     * - **Seasonal Variations**: Vegetation growth or snow cover changing terrain characteristics
     * - **Human Activity**: Construction, farming, or other activities altering terrain
     * 
     * ## Integration with Sensor Systems
     * 
     * Terrain stability information integrates with:
     * - **Rangefinder Systems**: Optimizing rangefinder measurement weighting
     * - **Terrain Databases**: Validating database accuracy against measured heights
     * - **Landing Systems**: Configuring precision landing for terrain conditions
     * - **Obstacle Detection**: Adjusting ground plane assumptions for obstacle detection
     * 
     * ## Default Implementation
     * 
     * Base class provides empty implementation as not all backends utilize terrain
     * height information. Backends with terrain-aware navigation capabilities should
     * override this method to utilize terrain stability information.
     * 
     * @param[in] stable true if terrain is stable enough for height reference, false otherwise
     * 
     * @pre Backend should be capable of utilizing terrain height information
     * @post Backend adjusts height reference weighting based on terrain stability
     * 
     * @note This is NOT related to terrain following flight modes
     * @note Terrain stability affects navigation accuracy, not flight path planning
     * @note Default implementation does nothing - backends must override for functionality
     * 
     * @see get_hagl() Height above ground level measurement
     * @see AP_RangeFinder Rangefinder system providing terrain height measurements
     * @see AP_Terrain Terrain database system for ground height information
     */
    virtual void set_terrain_hgt_stable(bool stable) {}

    /**
     * @brief Get navigation system control limits for flight control integration (PURE VIRTUAL)
     * @details Retrieves critical control limits from the navigation system that must
     *          be observed by flight control loops to ensure safe and stable operation.
     *          These limits prevent control commands that exceed navigation system
     *          capabilities or could cause estimation divergence.
     * 
     * ## Control Limit Categories
     * 
     * ### Ground Speed Limit (ekfGndSpdLimit)
     * The maximum horizontal ground speed that the navigation system can reliably track:
     * - **Navigation Accuracy**: Speed limit where position estimation remains accurate
     * - **Sensor Update Rates**: Maximum speed before sensor update rates become inadequate
     * - **Filter Dynamics**: Speed limit preventing navigation filter divergence
     * - **GPS Limitations**: Maximum speed for reliable GPS velocity measurements
     * - **Safety Margins**: Conservative limits ensuring robust navigation performance
     * 
     * ### Control Scale Factor (controlScaleXY)
     * Scaling factor for horizontal control authority based on navigation confidence:
     * - **Full Authority (1.0)**: Navigation system fully confident, normal control gains
     * - **Reduced Authority (0.0-1.0)**: Navigation uncertainty requires reduced control gains
     * - **Zero Authority (0.0)**: Navigation system not reliable, disable position control
     * - **Dynamic Scaling**: Factor changes based on navigation system health and accuracy
     * 
     * ## Ground Speed Limit Applications
     * 
     * Ground speed limiting affects:
     * - **Waypoint Navigation**: Maximum speed for accurate waypoint following
     * - **Position Hold**: Speed limits for stable position holding in wind
     * - **Manual Flight Modes**: Maximum commanded horizontal velocities
     * - **Emergency Procedures**: Speed constraints during failsafe operations
     * - **Mission Planning**: Automatic speed constraint application during missions
     * 
     * ## Control Scale Factor Applications
     * 
     * Control scaling affects:
     * - **Position Control Gains**: Proportional scaling of position control authority
     * - **Velocity Control Gains**: Velocity controller gain adjustment based on confidence
     * - **Control Response**: Gradual control authority reduction as navigation degrades
     * - **Mode Restrictions**: Preventing position-based modes when scaling very low
     * - **Smooth Transitions**: Gradual control scaling prevents abrupt behavior changes
     * 
     * ## Navigation System Health Integration
     * 
     * Control limits reflect navigation system status:
     * 
     * ### Healthy Navigation System
     * - **High Speed Limits**: Full ground speed capability (e.g., 20-50 m/s)
     * - **Full Control Authority**: Control scale factor = 1.0
     * - **Normal Operation**: All position-based flight modes available
     * - **Optimal Performance**: Maximum vehicle performance and capability
     * 
     * ### Degraded Navigation System
     * - **Reduced Speed Limits**: Lower speed limits for reliable tracking (e.g., 5-15 m/s)
     * - **Scaled Control Authority**: Control scale factor 0.3-0.8
     * - **Limited Modes**: Some flight modes may be restricted
     * - **Conservative Operation**: Increased safety margins and reduced performance
     * 
     * ### Failed Navigation System
     * - **Minimum Speed Limits**: Very low speeds or zero for emergency operation
     * - **Zero Control Authority**: Control scale factor = 0.0
     * - **Mode Restrictions**: Position-based modes disabled
     * - **Emergency Procedures**: Vehicle limited to attitude-only control
     * 
     * ## Dynamic Limit Adjustment
     * 
     * Control limits may change based on:
     * - **Sensor Health**: GPS, IMU, compass, and other sensor status
     * - **Environmental Conditions**: GPS reception, magnetic interference, vibration
     * - **Flight Phase**: Different limits for takeoff, cruise, approach, landing
     * - **Vehicle Configuration**: Aircraft loading, center of gravity, or configuration changes
     * - **External Factors**: Weather conditions, altitude, or geographic location
     * 
     * ## Control System Integration Requirements
     * 
     * Flight control systems must:
     * - **Honor Speed Limits**: Never command ground speeds exceeding ekfGndSpdLimit
     * - **Apply Control Scaling**: Scale position/velocity control gains by controlScaleXY
     * - **Monitor Limit Changes**: Respond appropriately to dynamic limit updates
     * - **Smooth Transitions**: Avoid abrupt control changes when limits change
     * - **Safety Prioritization**: Prioritize safety when navigation limits are restrictive
     * 
     * ## Backend-Specific Implementation
     * 
     * Different backends provide varying control limits:
     * - **EKF Backends**: Sophisticated limits based on filter covariance and innovation analysis
     * - **DCM Backend**: Basic limits based on sensor availability and health
     * - **External Navigation**: Limits reflecting external system capabilities and accuracy
     * - **Simulation**: Configurable limits for testing various degraded navigation scenarios
     * 
     * ## Typical Limit Values
     * 
     * ### Ground Speed Limits
     * - **Excellent Navigation**: 30-50 m/s (67-112 mph)
     * - **Good Navigation**: 15-25 m/s (34-56 mph) 
     * - **Degraded Navigation**: 5-10 m/s (11-22 mph)
     * - **Emergency Navigation**: 1-3 m/s (2-7 mph)
     * 
     * ### Control Scale Factors
     * - **Excellent Navigation**: 1.0 (full authority)
     * - **Good Navigation**: 0.7-0.9 (slightly reduced authority)
     * - **Degraded Navigation**: 0.3-0.6 (significantly reduced authority)
     * - **Emergency Navigation**: 0.0-0.2 (minimal or no position control)
     * 
     * @param[out] ekfGndSpdLimit Maximum reliable ground speed in meters/second
     * @param[out] controlScaleXY Horizontal control authority scaling factor (0.0-1.0)
     * 
     * @pre Backend must be initialized and actively assessing navigation performance
     * @post ekfGndSpdLimit contains maximum safe ground speed for current navigation state
     * @post controlScaleXY contains appropriate control authority scaling for navigation confidence
     * 
     * @units ekfGndSpdLimit: meters/second, controlScaleXY: dimensionless scale factor
     * @range ekfGndSpdLimit: 0-50 m/s typical, controlScaleXY: 0.0-1.0
     * @accuracy Limits should be conservative to ensure safe operation under all conditions
     * 
     * @warning Control limits are safety-critical and must be reliably implemented
     * @warning Flight control systems must never exceed navigation system limitations
     * @note Limits may change rapidly during sensor failures or environmental disturbances
     * @note Control scale factor of 0.0 indicates position control should be disabled
     * 
     * @see healthy() Overall backend health affecting control limits
     * @see get_filter_status() Navigation filter status influencing control capabilities
     * @see groundspeed() Current ground speed measurement for limit comparison
     */
    virtual void get_control_limits(float &ekfGndSpdLimit, float &controlScaleXY) const = 0;
    
    /// @}
};
};
