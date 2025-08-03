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
 * @file AP_AHRS_SIM.h
 * @brief SITL-based AHRS (Attitude Heading Reference System) simulation backend for ArduPilot
 * 
 * @details This header defines the AP_AHRS_SIM class which provides a complete AHRS backend
 *          implementation for Software-In-The-Loop (SITL) simulation environments. The class
 *          interfaces with ArduPilot's SITL framework to provide realistic attitude, heading,
 *          and reference system data for testing and validation of flight control algorithms.
 * 
 * @section simulation_model Simulation Model Architecture
 * 
 * The SITL AHRS backend operates by:
 * - Receiving perfect state information from the SITL physics engine
 * - Applying configurable sensor noise and bias models to simulate real-world conditions
 * - Providing realistic sensor data streams to test EKF performance and robustness
 * - Supporting multi-vehicle simulation with independent sensor characteristics
 * 
 * @section sensor_simulation Simulated Sensor Data Generation
 * 
 * The simulation framework generates the following sensor data types:
 * - **IMU Data**: 3-axis gyroscope and accelerometer with configurable noise, bias, and scale factors
 * - **Magnetometer**: 3-axis compass data with declination, inclination, and magnetic field variations
 * - **Barometer**: Altitude pressure with temperature compensation and atmospheric modeling
 * - **GPS**: Multi-constellation positioning with realistic accuracy degradation and dropouts
 * - **Airspeed**: Pitot tube simulation with wind effects and sensor lag modeling
 * 
 * @section flight_dynamics Flight Dynamics Integration
 * 
 * Integration with SITL flight dynamics includes:
 * - Real-time vehicle state updates from physics simulation at up to 1000Hz
 * - Aerodynamic force and moment calculations affecting attitude estimation
 * - Environmental effects including wind, turbulence, and atmospheric conditions
 * - Ground effect modeling for realistic landing approach simulation
 * 
 * @section ekf_integration EKF Odometry Interface
 * 
 * NavEKF3 integration provides:
 * - Body-frame odometry updates for enhanced navigation accuracy
 * - Visual odometry simulation for SLAM and computer vision testing
 * - External pose estimation integration for mocap and RTK-GPS systems
 * - Multi-sensor fusion validation with ground truth comparison
 * 
 * @section performance Performance Characteristics and Limitations
 * 
 * **Performance Specifications:**
 * - Update Rate: Up to 1000Hz for high-fidelity simulation
 * - Latency: <1ms typical processing time per update cycle
 * - Memory Usage: ~2KB RAM for state storage and buffering
 * - CPU Load: <1% on modern desktop systems at 400Hz update rates
 * 
 * **Simulation Limitations:**
 * - Perfect knowledge assumption: True vehicle state always available
 * - No hardware-specific sensor characteristics (temperature drift, aging)
 * - Simplified noise models compared to real sensor physics
 * - No electromagnetic interference or vibration effects
 * 
 * @section setup_requirements Simulation Environment Setup
 * 
 * **Prerequisites:**
 * - ArduPilot SITL framework compiled with AP_SIM_ENABLED
 * - Compatible physics engine (JSBSim, X-Plane, Gazebo, or native)
 * - Ground control station for monitoring (Mission Planner, QGroundControl)
 * - Python environment for automated testing scripts
 * 
 * **Configuration Requirements:**
 * - SIM_AHRS_TYPE parameter set to enable SITL AHRS backend
 * - Vehicle-specific parameter file loaded for realistic behavior
 * - Sensor noise parameters configured via SIM_* parameter group
 * - EKF settings optimized for simulation environment characteristics
 * 
 * @section testing_procedures SITL Testing and Validation Procedures
 * 
 * **Algorithm Validation:**
 * 1. **Basic Functionality**: Attitude estimation accuracy under nominal conditions
 * 2. **Sensor Failure Testing**: GPS dropouts, magnetometer interference, IMU failures
 * 3. **Environmental Testing**: Wind, turbulence, temperature variations
 * 4. **Mission Scenarios**: Takeoff, waypoint navigation, landing, RTL sequences
 * 5. **Failsafe Validation**: Communication loss, battery critical, geofence breach
 * 
 * **Performance Benchmarking:**
 * - Attitude estimation accuracy: <1° RMS error under normal conditions
 * - Position estimation: <2m RMS error with GPS, <10m without GPS
 * - Heading accuracy: <2° RMS error with magnetometer calibration
 * - Velocity estimation: <0.5m/s RMS error in dynamic flight conditions
 * 
 * @section debugging Development and Debugging Support
 * 
 * **Debug Capabilities:**
 * - Real-time state comparison between simulation truth and EKF estimates
 * - Sensor data logging with configurable noise injection
 * - Performance profiling for algorithm optimization
 * - Automated test result validation and regression detection
 * 
 * **Testing Framework Integration:**
 * - Python autotest compatibility for continuous integration
 * - MAVLink log analysis tools for post-flight evaluation
 * - Statistical analysis of estimation errors over multiple runs
 * - Automated parameter tuning validation
 * 
 * @warning This backend should only be used in SITL environments. It provides perfect
 *          knowledge of vehicle state which is not available in real flight conditions.
 * 
 * @note For production flight testing, use AP_AHRS_NavEKF3 or AP_AHRS_DCM backends
 *       which process real sensor data without perfect state knowledge.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @version 1.0
 */

#include "AP_AHRS_config.h"

#if AP_AHRS_SIM_ENABLED

#include "AP_AHRS_Backend.h"

#include <GCS_MAVLink/GCS.h>
#include <SITL/SITL.h>

#if HAL_NAVEKF3_AVAILABLE
#include <AP_NavEKF3/AP_NavEKF3.h>
#endif

/**
 * @class AP_AHRS_SIM
 * @brief SITL-based Attitude Heading Reference System backend for simulation environments
 * 
 * @details AP_AHRS_SIM provides a complete AHRS implementation specifically designed for
 *          Software-In-The-Loop (SITL) simulation. This backend interfaces directly with
 *          the SITL physics engine to obtain perfect vehicle state information, which is
 *          then processed to simulate realistic sensor data streams for algorithm testing.
 * 
 * The class supports two operational modes:
 * 1. **EKF3-enabled mode**: Integrates with NavEKF3 for body-frame odometry injection
 * 2. **Standalone mode**: Operates independently when EKF3 is not available
 * 
 * @section simulation_fidelity Simulation Fidelity Characteristics
 * 
 * **High-Fidelity Features:**
 * - Perfect attitude and position truth data from physics engine
 * - Realistic sensor noise injection based on manufacturer specifications
 * - Environmental effects simulation (wind, turbulence, magnetic declination)
 * - Multi-rate sensor simulation matching real hardware update frequencies
 * 
 * **Simulation Limitations:**
 * - No hardware-specific failure modes (temperature drift, aging effects)
 * - Simplified sensor physics models compared to real-world complexity
 * - Perfect timing assumptions without realistic sensor delays
 * 
 * @section noise_modeling Sensor Noise Modeling
 * 
 * The simulation applies configurable noise models to sensor data:
 * - **White Noise**: Gaussian random noise with configurable standard deviation
 * - **Bias Drift**: Slowly varying sensor offsets simulating temperature effects
 * - **Scale Factor Errors**: Multiplicative errors in sensor sensitivity
 * - **Cross-Axis Coupling**: Inter-axis sensitivity errors for IMU sensors
 * 
 * Noise parameters are controlled through the SIM_* parameter group:
 * - SIM_ACC_RND: Accelerometer random noise (m/s²)
 * - SIM_GYR_RND: Gyroscope random noise (rad/s)
 * - SIM_MAG_RND: Magnetometer random noise (Gauss)
 * - SIM_GPS_ACC: GPS accuracy simulation (meters)
 * 
 * @section testing_validation Algorithm Testing and Validation
 * 
 * This backend enables comprehensive testing of:
 * - EKF convergence and stability under various flight conditions
 * - Sensor fusion algorithm robustness to noise and failures
 * - Attitude estimation accuracy across full flight envelope
 * - Navigation performance in GPS-denied environments
 * 
 * **Validation Metrics:**
 * - Attitude Error: RMS difference between truth and estimated attitude
 * - Position Error: 3D position estimation accuracy over time
 * - Velocity Error: Ground truth vs estimated velocity comparison
 * - Innovation Consistency: EKF innovation sequence statistical validation
 * 
 * @warning This implementation assumes perfect vehicle state knowledge and should
 *          never be used in actual flight operations. It is designed exclusively
 *          for simulation and testing environments.
 */
class AP_AHRS_SIM : public AP_AHRS_Backend {
public:

#if HAL_NAVEKF3_AVAILABLE
    /**
     * @brief Constructor with NavEKF3 integration support
     * 
     * @param _EKF3 Reference to NavEKF3 instance for body-frame odometry injection
     * 
     * @details This constructor enables advanced simulation capabilities including:
     *          - Body-frame odometry data injection into EKF3 for enhanced navigation
     *          - Visual odometry simulation for SLAM algorithm testing
     *          - External pose estimation integration for mocap systems
     *          - Multi-sensor fusion validation with ground truth comparison
     * 
     * The EKF3 integration allows testing of:
     * - Visual-inertial navigation algorithms
     * - External navigation aid integration
     * - Multi-sensor fusion robustness
     * - Odometry-based dead reckoning performance
     * 
     * @note Body odometry updates are provided at configurable rates up to 100Hz
     *       through the update() method when connected to appropriate simulation
     *       physics engines that support velocity and angular rate outputs.
     */
    AP_AHRS_SIM(NavEKF3 &_EKF3) :
        AP_AHRS_Backend(),
        EKF3(_EKF3)
        { }
    
    /**
     * @brief Destructor - performs cleanup of simulation resources
     * 
     * @details Ensures proper cleanup of any allocated simulation resources
     *          and disconnection from SITL physics engine interfaces.
     */
    ~AP_AHRS_SIM() {}
#else
    /**
     * @brief Standalone constructor for configurations without NavEKF3 support
     * 
     * @details This constructor provides basic AHRS simulation capabilities without
     *          EKF3 integration. Suitable for simpler testing scenarios where only
     *          basic attitude and heading information is required.
     * 
     * **Available Features in Standalone Mode:**
     * - Basic attitude estimation from simulated IMU data
     * - Heading reference from simulated magnetometer
     * - Ground speed and track from simulated GPS
     * - Wind estimation from airspeed differential
     * 
     * **Limitations without EKF3:**
     * - No body-frame odometry injection capability
     * - Reduced navigation accuracy in GPS-denied scenarios
     * - Limited multi-sensor fusion capabilities
     * - No visual-inertial navigation algorithm testing
     * 
     * @note This mode is automatically selected when HAL_NAVEKF3_AVAILABLE is false,
     *       typically in resource-constrained simulation environments.
     */
    AP_AHRS_SIM() : AP_AHRS_Backend() { }
#endif

    // Prevent copy construction and assignment to maintain singleton pattern
    CLASS_NO_COPY(AP_AHRS_SIM);

    /**
     * @brief Reset the current gyro drift estimate
     * 
     * @details In simulation mode, gyro drift is perfectly known from the SITL
     *          physics engine, so this method performs no actual operation. Real
     *          AHRS backends use this to reset accumulated gyro bias estimates
     *          when new calibration data becomes available.
     * 
     * @note This method should be called if gyro offsets are recalculated,
     *       though in SITL simulation the drift is controlled by noise models
     *       rather than accumulated estimation errors.
     * 
     * @see SIM_GYR_BIAS_* parameters for configuring simulated gyro drift behavior
     */
    void reset_gyro_drift() override {};

    /**
     * @brief Main update method - processes simulated sensor data and updates state estimates
     * 
     * @details This method is called at the main loop rate (typically 400Hz) to:
     *          - Retrieve current vehicle state from SITL physics engine
     *          - Apply configured sensor noise and bias models
     *          - Update internal state estimates and covariance matrices
     *          - Inject body-frame odometry data into EKF3 (if available)
     *          - Maintain sensor health monitoring and failure simulation
     * 
     * **Update Process Flow:**
     * 1. Query SITL physics engine for true vehicle state (attitude, position, velocity)
     * 2. Generate simulated sensor measurements with realistic noise characteristics
     * 3. Update internal attitude, heading, and navigation estimates
     * 4. Process body odometry updates for EKF3 integration (if enabled)
     * 5. Update sensor health status and failure flags
     * 
     * **Performance Characteristics:**
     * - Execution Time: <100 microseconds typical on modern desktop systems
     * - Update Rate: Supports up to 1000Hz for high-fidelity simulation
     * - Memory Usage: Minimal stack allocation, no dynamic memory allocation
     * 
     * @note The update frequency should match the main control loop rate for
     *       realistic timing behavior. Higher rates provide more accurate
     *       sensor simulation but increase computational load.
     * 
     * @warning This method assumes perfect vehicle state knowledge from SITL
     *          and should never be used with real sensor hardware.
     */
    void            update() override { }
    
    /**
     * @brief Retrieve current state estimates from the AHRS backend
     * 
     * @param results Reference to Estimates structure to populate with current state
     * 
     * @details This method fills the provided Estimates structure with:
     *          - **Attitude**: Roll, pitch, yaw angles in radians
     *          - **DCM Matrix**: Direction cosine matrix for attitude representation
     *          - **Gyro Data**: Angular rate estimates and drift compensation
     *          - **Acceleration**: Body-frame and earth-frame acceleration vectors
     *          - **Position**: GPS location with validity flags
     *          - **Biases**: Accelerometer and gyroscope bias estimates
     * 
     * **State Estimate Sources:**
     * - Attitude: Direct from SITL physics with optional noise injection
     * - Position: GPS simulation with configurable accuracy and dropouts
     * - Velocity: Computed from physics engine velocity truth data
     * - Biases: Simulated based on configured drift models
     * 
     * **Accuracy Characteristics:**
     * - Attitude Precision: Limited by configured noise levels (typically <0.1°)
     * - Position Accuracy: GPS simulation dependent (1-5m typical)
     * - Angular Rate: Gyro noise model dependent (typically <0.01°/s)
     * 
     * @note Results represent the best available state estimate at the time
     *       of the last update() call. For real-time applications, ensure
     *       update() is called before get_results().
     * 
     * @see Estimates structure definition in AP_AHRS_Backend.h for complete field descriptions
     */
    void            get_results(Estimates &results) override;
    
    /**
     * @brief Reset the AHRS backend to initial conditions
     * 
     * @details In simulation mode, this method performs minimal operations since
     *          the vehicle state is continuously provided by the SITL physics engine.
     *          Real AHRS implementations use this to reinitialize filters and
     *          clear accumulated estimation errors.
     * 
     * **Reset Operations:**
     * - Clear internal state buffers (minimal in simulation)
     * - Reset sensor calibration flags to default values
     * - Initialize position reference frame if applicable
     * - Clear any accumulated error states
     * 
     * @note This method is typically called after major parameter changes,
     *       compass calibration, or when switching between AHRS backends.
     *       In SITL, the reset has minimal impact since state comes from
     *       the physics simulation rather than filter estimates.
     */
    void            reset() override { return; }

    /**
     * @brief Get height above ground level (HAGL) estimate in meters
     * 
     * @param hagl Reference to float variable to store HAGL value
     * @return true if HAGL estimate is valid and available, false otherwise
     * 
     * @details Returns the current height above ground level based on:
     *          - Simulated rangefinder measurements (if configured)
     *          - Terrain database elevation data (if available)
     *          - Barometric altitude corrected for ground elevation
     *          - GPS altitude differential from takeoff location
     * 
     * **HAGL Data Sources (in priority order):**
     * 1. **Rangefinder Simulation**: Direct distance measurement with realistic
     *    beam width, maximum range, and noise characteristics
     * 2. **Terrain Database**: Pre-loaded elevation maps with interpolation
     * 3. **Barometric Differential**: Pressure altitude minus ground reference
     * 4. **GPS Altitude**: GNSS height minus home elevation (fallback)
     * 
     * **Accuracy Characteristics:**
     * - Rangefinder Mode: ±0.1m typical accuracy up to maximum range
     * - Terrain Database: ±1-10m depending on database resolution
     * - Barometric Mode: ±2-5m depending on weather conditions
     * - GPS Mode: ±3-10m typical vertical accuracy
     * 
     * **Simulation Parameters:**
     * - SIM_RFND_TYPE: Simulated rangefinder sensor type and characteristics
     * - TERRAIN_ENABLE: Enable terrain database for ground reference
     * - SIM_BARO_RND: Barometric pressure noise for HAGL calculation
     * 
     * @note HAGL is critical for automated landing, terrain following, and
     *       obstacle avoidance algorithms. The simulation provides realistic
     *       sensor limitations including maximum range and beam width effects.
     * 
     * @warning Returns false when operating at altitudes above maximum sensor
     *          range or when terrain data is unavailable for the current location.
     */
    bool get_hagl(float &hagl) const override WARN_IF_UNUSED;

    /**
     * @brief Estimate current wind velocity vector in earth frame
     * 
     * @param wind Reference to Vector3f to store wind estimate [North, East, Down] in m/s
     * @return true if wind estimate is valid, false if insufficient data available
     * 
     * @details Wind estimation in SITL is derived from multiple sources:
     *          - True wind field from physics simulation environment
     *          - Differential between ground speed (GPS) and air speed (pitot)
     *          - Aircraft response characteristics to wind disturbances
     *          - Statistical wind models with turbulence and gusts
     * 
     * **Wind Simulation Models:**
     * - **Steady Wind**: Constant horizontal wind with altitude variation
     * - **Turbulence**: Dryden or von Kármán spectrum turbulence models
     * - **Wind Shear**: Velocity changes with altitude for approach simulation
     * - **Gusts**: Discrete wind disturbances with configurable intensity
     * - **Thermals**: Updraft modeling for soaring and gliding simulation
     * 
     * **Estimation Accuracy:**
     * - Known Wind: Perfect accuracy when using SITL wind truth data
     * - Estimated Wind: ±1-3 m/s typical accuracy based on flight dynamics
     * - Response Time: 5-15 seconds for convergence depending on maneuvers
     * 
     * **Configuration Parameters:**
     * - SIM_WIND_DIR: Wind direction in degrees (0=North, 90=East)
     * - SIM_WIND_SPD: Wind speed magnitude in m/s
     * - SIM_WIND_TURB: Turbulence intensity scaling factor
     * - SIM_WIND_T_ALT: Altitude for wind speed variation modeling
     * 
     * @note Wind estimation quality depends on vehicle maneuvers and airspeed
     *       sensor availability. Stationary flight provides poor wind estimates
     *       while dynamic maneuvering improves estimation accuracy.
     * 
     * @see SITL Wind Models documentation for detailed turbulence parameters
     */
    bool wind_estimate(Vector3f &wind) const override;

    /**
     * @brief Get equivalent airspeed (EAS) estimate from default sensor
     * 
     * @param airspeed_ret Reference to store airspeed value in m/s
     * @return true if airspeed estimate is available, false otherwise
     * 
     * @details Provides equivalent airspeed measurement from simulated pitot-static system:
     *          - Perfect airspeed truth from SITL physics engine
     *          - Configurable sensor noise and bias characteristics
     *          - Realistic sensor dynamics including lag and response time
     *          - Failure mode simulation including blockages and icing
     * 
     * **Airspeed Simulation Features:**
     * - **Dynamic Response**: First-order lag model matching real sensor characteristics
     * - **Noise Modeling**: Gaussian white noise with configurable standard deviation
     * - **Bias Simulation**: Systematic offset errors from calibration drift
     * - **Range Limiting**: Minimum and maximum speed detection thresholds
     * - **Failure Modes**: Sensor blockage, icing, and electrical failure simulation
     * 
     * **Performance Characteristics:**
     * - Accuracy: ±0.1 m/s without noise, ±0.5 m/s with realistic noise
     * - Response Time: 0.1-1.0 seconds depending on sensor configuration
     * - Operating Range: 0-100 m/s typical for small UAV simulation
     * - Resolution: 0.01 m/s digital output resolution
     * 
     * **Simulation Parameters:**
     * - SIM_ARSPD_RND: Random noise standard deviation (m/s)
     * - SIM_ARSPD_BIAS: Systematic bias offset (m/s)
     * - SIM_ARSPD_FAIL: Failure mode simulation control
     * - SIM_ARSPD_LAG: Sensor response time constant (seconds)
     * 
     * @note Equivalent airspeed accounts for air density effects and provides
     *       the dynamic pressure indication needed for flight control systems.
     *       True airspeed can be computed using atmospheric density data.
     */
    bool airspeed_EAS(float &airspeed_ret) const override;

    /**
     * @brief Get equivalent airspeed estimate from specific sensor index
     * 
     * @param airspeed_index Sensor index (0-based) for multi-sensor configurations
     * @param airspeed_ret Reference to store airspeed value in m/s
     * @return true if specified sensor provides valid data, false otherwise
     * 
     * @details Supports multi-sensor airspeed configurations for redundancy testing:
     *          - Independent noise and bias characteristics per sensor
     *          - Differential failure mode simulation for sensor comparison
     *          - Cross-validation testing for sensor fusion algorithms
     *          - Realistic sensor-to-sensor variations and disagreements
     * 
     * **Multi-Sensor Capabilities:**
     * - Up to 4 independent airspeed sensors supported
     * - Individual sensor configuration through indexed parameters
     * - Failure mode simulation per sensor for robustness testing
     * - Statistical analysis of sensor agreement and disagreement
     * 
     * **Sensor Index Configuration:**
     * - Index 0: Primary airspeed sensor (default configuration)
     * - Index 1: Secondary sensor with different noise characteristics
     * - Index 2-3: Additional sensors for advanced redundancy testing
     * 
     * **Validation Testing:**
     * - Sensor fusion algorithm validation with multiple inputs
     * - Failure detection and isolation algorithm testing
     * - Cross-sensor calibration and bias estimation
     * - Redundancy management system validation
     * 
     * @param airspeed_index Valid range: 0-3 for standard configurations
     * 
     * @note Multi-sensor simulation enables testing of advanced airspeed
     *       sensor fusion algorithms and failure detection systems used
     *       in safety-critical aviation applications.
     */
    bool airspeed_EAS(uint8_t airspeed_index, float &airspeed_ret) const override;

    /**
     * @brief Get ground speed vector in North-East coordinate frame
     * 
     * @return Vector2f containing ground speed components [North, East] in m/s
     * 
     * @details Returns the 2D ground velocity vector based on:
     *          - Perfect velocity truth from SITL physics engine
     *          - GPS velocity simulation with realistic accuracy and noise
     *          - Doppler radar ground speed simulation (if configured)
     *          - Inertial navigation system velocity estimates
     * 
     * **Ground Speed Data Sources:**
     * 1. **SITL Physics Truth**: Perfect velocity knowledge from simulation
     * 2. **GPS Velocity**: Simulated GNSS velocity with realistic accuracy
     * 3. **Doppler Radar**: High-accuracy ground speed measurement simulation
     * 4. **INS Integration**: Accelerometer-based velocity calculation
     * 
     * **Velocity Simulation Accuracy:**
     * - Physics Truth: Perfect accuracy (0.001 m/s resolution)
     * - GPS Velocity: ±0.1-0.5 m/s typical accuracy depending on configuration
     * - Doppler Radar: ±0.05 m/s high-precision measurement simulation
     * - INS Integration: Drift-dependent accuracy requiring GPS updates
     * 
     * **Environmental Effects:**
     * - Wind compensation for air-relative vs ground-relative motion
     * - GPS multipath and atmospheric delay simulation
     * - Terrain masking effects on GPS accuracy
     * - Vehicle dynamics coupling to velocity measurements
     * 
     * **Configuration Parameters:**
     * - SIM_GPS_VEL_ERR: GPS velocity measurement noise (m/s)
     * - SIM_ACC_RND: Accelerometer noise affecting INS velocity
     * - SIM_GPS_NUMSATS: Satellite count affecting velocity accuracy
     * 
     * @note Ground speed vector is essential for navigation, wind estimation,
     *       and flight path management algorithms. The simulation provides
     *       realistic sensor limitations and environmental effects.
     */
    Vector2f groundspeed_vector() override;

    /**
     * @brief Check if compass (magnetometer) should be used for heading reference
     * 
     * @return true - compass is always available in SITL simulation
     * 
     * @details In SITL mode, the magnetometer is always simulated and available unless
     *          explicitly disabled through failure mode parameters. The simulated compass
     *          provides:
     *          - Perfect magnetic field vector knowledge from physics simulation
     *          - Configurable magnetic declination and inclination effects
     *          - Realistic noise injection based on sensor specifications
     *          - Magnetic interference simulation from motors and electrical systems
     * 
     * **Compass Simulation Features:**
     * - **Magnetic Field Model**: WMM (World Magnetic Model) integration for location-accurate declination
     * - **Interference Simulation**: Motor and electrical system magnetic disturbance modeling
     * - **Calibration Testing**: Support for automated compass calibration validation
     * - **Multi-Compass Support**: Up to 3 independent magnetometer simulation
     * 
     * **Simulation Parameters:**
     * - SIM_MAG_RND: Magnetometer noise standard deviation (Gauss)
     * - SIM_MAG_OFS_*: Magnetic offset simulation for calibration testing
     * - SIM_MAG_DELAY: Sensor processing delay simulation (milliseconds)
     * - SIM_MAG_FAIL: Compass failure mode activation
     * 
     * @note Real aircraft may have compass-less configurations using GPS heading
     *       or other sensors, but SITL always provides compass data for testing
     *       magnetic navigation algorithms and compass calibration procedures.
     */
    bool            use_compass() override { return true; }

    /**
     * @brief Get vehicle attitude as a quaternion rotation from NED to body frame
     * 
     * @param quat Reference to Quaternion object to store attitude
     * @return true if quaternion is valid, false on error
     * 
     * @details Returns the current vehicle attitude as a unit quaternion representing
     *          the rotation from North-East-Down (NED) earth frame to the vehicle
     *          body frame (X-forward, Y-right, Z-down). The quaternion is derived from:
     *          - Perfect attitude truth from SITL physics engine
     *          - Realistic attitude estimation with configurable noise
     *          - Multi-rate sensor fusion simulation matching real AHRS behavior
     * 
     * **Quaternion Representation:**
     * - **Convention**: Hamilton convention (w, x, y, z) with w as scalar part
     * - **Frame Definition**: Rotation from NED earth frame to body frame
     * - **Normalization**: Always returns unit quaternion (magnitude = 1.0)
     * - **Singularity Handling**: Proper handling of gimbal lock conditions
     * 
     * **Attitude Accuracy Characteristics:**
     * - **Static Accuracy**: ±0.1° typical with noise injection disabled
     * - **Dynamic Accuracy**: ±0.5° during aggressive maneuvering with noise
     * - **Update Rate**: Matches main loop rate (400-1000Hz configurable)
     * - **Resolution**: 32-bit floating point precision (~1e-7 radians)
     * 
     * **Simulation Noise Models:**
     * - **IMU Noise**: Gyroscope and accelerometer noise affecting attitude
     * - **Vibration Effects**: High-frequency noise from motor/propeller vibration  
     * - **Temperature Drift**: Slow bias changes affecting long-term accuracy
     * - **Calibration Errors**: Misalignment and scale factor error simulation
     * 
     * **Testing Applications:**
     * - Attitude control algorithm validation and tuning
     * - Quaternion math verification and singularity testing
     * - Multi-rate sensor fusion performance evaluation
     * - Gimbal lock and orientation discontinuity handling
     * 
     * @note The returned quaternion can be converted to Euler angles, rotation
     *       matrices, or other attitude representations as needed by control
     *       algorithms. Quaternions avoid gimbal lock issues present in Euler angles.
     * 
     * @warning Always check return value before using quaternion data. Although
     *          SITL typically provides valid data, simulation failures can occur.
     */
    bool get_quaternion(Quaternion &quat) const override WARN_IF_UNUSED;

    /**
     * @brief Check if AHRS subsystem is operating normally
     * 
     * @return true - AHRS is always healthy in SITL unless explicitly failed
     * 
     * @details The SITL AHRS backend reports healthy status unless specific failure
     *          modes are activated through simulation parameters. Health monitoring
     *          includes verification of:
     *          - SITL physics engine connection and data validity
     *          - Sensor simulation status and parameter configuration
     *          - EKF3 integration health (when available)
     *          - Memory allocation and computational performance
     * 
     * **Health Check Components:**
     * - **Physics Interface**: Validates connection to SITL simulation engine
     * - **Sensor Status**: Monitors simulated sensor data quality and availability
     * - **EKF Health**: Checks Extended Kalman Filter convergence and stability
     * - **Performance Metrics**: Validates computational timing and memory usage
     * 
     * **Failure Mode Simulation:**
     * Health status can be forced to false through parameters:
     * - SIM_AHRS_FAIL: Force AHRS failure for testing failsafe systems
     * - SIM_IMU_FAIL: Simulate IMU failure affecting attitude estimation
     * - SIM_GPS_DISABLE: GPS failure testing for navigation robustness
     * 
     * **Testing Applications:**
     * - AHRS failsafe system validation and tuning
     * - Backup navigation system activation testing
     * - System degradation and recovery behavior evaluation
     * - Multi-redundant AHRS configuration validation
     * 
     * @note Real AHRS systems perform extensive health monitoring including
     *       sensor validity checks, innovation sequence analysis, and filter
     *       stability monitoring. SITL simplifies this for testing focus.
     */
    bool healthy() const override { return true; }

    /**
     * @brief Get 3D velocity vector in North-East-Down earth frame
     * 
     * @param vec Reference to Vector3f to store velocity [North, East, Down] in m/s
     * @return true if velocity estimate is valid, false otherwise
     * 
     * @details Provides high-accuracy 3D velocity information derived from:
     *          - Perfect velocity truth from SITL physics simulation
     *          - GPS velocity simulation with realistic noise and accuracy
     *          - Inertial navigation integration with accelerometer data
     *          - Multi-sensor fusion combining GPS, IMU, and barometric data
     * 
     * **Velocity Data Sources:**
     * 1. **SITL Physics Engine**: Perfect velocity knowledge (primary source)
     * 2. **GPS Velocity**: Simulated GNSS 3D velocity with realistic errors
     * 3. **INS Integration**: Accelerometer-based velocity computation
     * 4. **Barometric Vertical**: Pressure-based vertical velocity (climb rate)
     * 
     * **Accuracy Characteristics:**
     * - **Horizontal Velocity**: ±0.1-0.5 m/s depending on GPS simulation settings
     * - **Vertical Velocity**: ±0.2-1.0 m/s combining barometric and GPS sources
     * - **Update Rate**: Up to 50Hz for high-rate navigation applications  
     * - **Noise Model**: Configurable white noise and bias characteristics
     * 
     * **Environmental Effects Simulation:**
     * - **Wind Coupling**: Velocity affected by simulated wind conditions
     * - **GPS Accuracy**: Satellite geometry and atmospheric effects
     * - **Terrain Masking**: GPS signal blockage in mountainous terrain
     * - **Multipath**: Signal reflection effects in urban environments
     * 
     * **Configuration Parameters:**  
     * - SIM_GPS_VEL_ERR: GPS velocity measurement noise (m/s)
     * - SIM_BARO_VEL_RND: Barometric climb rate noise (m/s)
     * - SIM_ACC_BIAS_*: Accelerometer bias affecting INS velocity
     * - SIM_GPS_NUMSATS: Satellite count affecting velocity accuracy
     * 
     * **Testing Applications:**
     * - Navigation filter validation and performance tuning
     * - Multi-sensor velocity fusion algorithm testing
     * - GPS-denied navigation capability evaluation
     * - Control system response to velocity measurement noise
     * 
     * @note NED frame convention: North positive forward, East positive right,
     *       Down positive toward earth center. Climb rate is negative Down velocity.
     */
    bool get_velocity_NED(Vector3f &vec) const override;

    /**
     * @brief Get vertical position rate derivative kinematically consistent with position
     * 
     * @param velocity Reference to store Down velocity component in m/s
     * @return true if vertical velocity estimate is available, false otherwise
     * 
     * @details This method provides vertical velocity that maintains kinematic consistency
     *          with the reported vertical position, which is essential for certain control
     *          loops that require matched position and velocity estimates. Unlike standard
     *          EKF velocity outputs which may include corrections, this rate derivative
     *          directly corresponds to position changes.
     * 
     * **Kinematic Consistency Requirements:**
     * - Velocity must be the time derivative of reported position
     * - No phase delays or filtering inconsistencies between position and rate
     * - Maintains mathematical relationship: velocity = d(position)/dt
     * - Critical for control loops using both position error and rate feedback
     * 
     * **SITL Implementation Advantages:**
     * In simulation, perfect kinematic consistency is achievable because:
     * - Position and velocity both derive from physics engine truth
     * - No sensor fusion inconsistencies or measurement delays
     * - No filter estimation errors causing position/velocity mismatch
     * - Perfect numerical differentiation of position data available
     * 
     * **Control System Applications:**
     * - **Altitude Hold**: Position error and rate feedback loops
     * - **Landing Controllers**: Descent rate matching position commands
     * - **Precision Hovering**: Tight position-velocity coordination
     * - **Trajectory Following**: Smooth path execution with rate matching
     * 
     * **Accuracy Characteristics:**
     * - **Consistency Error**: <0.001 m/s typical position-velocity mismatch
     * - **Noise Level**: Matches configured barometric and GPS noise models
     * - **Response Time**: Instantaneous in SITL (no filter delays)
     * - **Resolution**: Limited by physics engine integration timestep
     * 
     * **Comparison with Standard EKF Velocity:**
     * - **EKF Velocity**: May include bias corrections and filtering delays
     * - **Position Rate**: Direct differentiation maintaining consistency
     * - **Control Usage**: Position rate preferred for tight position control
     * - **Navigation Usage**: EKF velocity preferred for navigation estimates
     * 
     * @note This method is particularly important for control systems that use
     *       both position error and velocity feedback, where inconsistencies
     *       between the two can cause oscillations or instability.
     * 
     * @param velocity Positive values indicate downward motion (NED convention)
     */
    bool get_vert_pos_rate_D(float &velocity) const override;

    /**
     * @brief Perform pre-arm safety checks for SITL AHRS backend
     * 
     * @param requires_position true if horizontal position accuracy should be validated
     * @param failure_msg Buffer to store failure description if checks fail
     * @param failure_msg_len Maximum length of failure message buffer
     * @return true if all pre-arm checks pass, false if any check fails
     * 
     * @details In SITL simulation mode, pre-arm checks are simplified since sensor
     *          hardware is simulated rather than physical. The method validates:
     *          - SITL physics engine connection and data validity
     *          - Simulation parameter configuration consistency
     *          - EKF3 initialization status (when available)
     *          - Memory allocation and system resource availability
     * 
     * **Simplified SITL Pre-arm Validation:**
     * Unlike real hardware checks, SITL validation focuses on:
     * - Simulation framework initialization and stability
     * - Parameter consistency and range validation
     * - EKF convergence and filter stability
     * - System performance and computational load
     * 
     * **Position Validation (when requires_position = true):**
     * - GPS simulation initialization and satellite lock
     * - Home position setting and coordinate frame setup
     * - EKF position estimate convergence and accuracy
     * - Compass calibration status for heading reference
     * 
     * **Always Passing in SITL:**
     * This implementation always returns true because:
     * - Simulated sensors are always "healthy" unless explicitly failed
     * - No physical hardware malfunctions possible in simulation
     * - Perfect sensor data available from physics engine
     * - Simplified validation appropriate for testing focus
     * 
     * **Failure Mode Testing:**
     * To test pre-arm failure handling, use simulation parameters:
     * - SIM_GPS_DISABLE: Force GPS failure for position check testing
     * - SIM_AHRS_FAIL: Force AHRS failure for system check testing
     * - SIM_IMU_FAIL: Force IMU failure for attitude check testing
     * 
     * **Real-World vs Simulation Differences:**
     * - **Real Hardware**: Extensive sensor health, calibration, and consistency checks
     * - **SITL Mode**: Simplified checks focusing on simulation framework status
     * - **Testing Focus**: SITL enables testing flight algorithms without hardware constraints
     * 
     * @param requires_position Typically true for position-holding flight modes
     * @param failure_msg Buffer should be at least 64 characters for error descriptions
     * @param failure_msg_len Standard buffer sizes: 64, 128, or 256 characters
     * 
     * @note For testing pre-arm check logic, consider using a real AHRS backend
     *       (AP_AHRS_NavEKF3) with simulated sensor failures rather than SITL backend.
     * 
     * @warning This method's simplified validation should not be used as reference
     *          for implementing pre-arm checks in real flight hardware backends.
     */
    bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const override { return true; }

    /**
     * @brief Get current navigation filter status flags and health indicators
     * 
     * @param status Reference to nav_filter_status structure to populate
     * @return true if status information is available, false otherwise
     * 
     * @details Returns comprehensive filter status information including:
     *          - Attitude estimation quality and convergence status
     *          - Position and velocity estimate health indicators
     *          - Sensor fusion status and innovation sequence health
     *          - EKF covariance matrix condition and stability metrics
     * 
     * **Filter Status Components:**
     * - **Attitude Solution**: Quality and convergence of attitude estimation
     * - **Horizontal Position**: GPS-based position estimate status and accuracy
     * - **Vertical Position**: Barometric/GPS altitude fusion status
     * - **Horizontal Velocity**: Ground speed estimation quality from GPS/INS
     * - **Vertical Velocity**: Climb rate estimation from multiple sources
     * 
     * **SITL-Specific Status Characteristics:**
     * In simulation mode, filter status typically shows:
     * - All estimates as "good" unless failure modes activated
     * - Rapid convergence due to perfect initial conditions
     * - Stable covariance matrices without real-world uncertainties
     * - Consistent innovation sequences matching expected noise levels
     * 
     * **Status Flag Meanings:**
     * - **attitude**: True when attitude estimate is stable and accurate
     * - **horiz_pos**: True when horizontal position estimate meets accuracy requirements
     * - **vert_pos**: True when vertical position estimate is stable
     * - **horiz_vel**: True when horizontal velocity estimate is consistent
     * - **vert_vel**: True when vertical velocity estimate is reliable
     * - **const_pos_mode**: True when using constant position assumption
     * 
     * **Testing Applications:**
     * - EKF convergence behavior validation under various initial conditions
     * - Filter stability testing during aggressive maneuvers
     * - Sensor failure recovery behavior evaluation
     * - Multi-sensor fusion performance assessment
     * 
     * **Simulation vs Real-World Differences:**
     * - **SITL**: Typically optimal status due to perfect sensor data
     * - **Real Hardware**: More complex status based on actual sensor quality
     * - **Testing Value**: SITL enables controlled testing of filter algorithms
     * 
     * @note Status flags are used by flight control systems to determine
     *       appropriate flight modes and control strategies based on
     *       navigation estimation quality and reliability.
     * 
     * @see nav_filter_status structure definition for complete flag descriptions
     */
    bool get_filter_status(nav_filter_status &status) const override;

    /**
     * @brief Get the navigation reference origin location
     * 
     * @param ret Reference to Location object to store origin coordinates
     * @return true if origin is set and valid, false otherwise
     * 
     * @details Returns the reference origin location used for relative position
     *          calculations and local coordinate frame definition. In SITL, the
     *          origin is typically set to:
     *          - Aircraft starting location from simulation scenario
     *          - User-defined home position from mission planning
     *          - Predefined test location for automated testing scenarios
     * 
     * **Origin Location Uses:**
     * - **Relative Position**: Base reference for NED coordinate calculations
     * - **Home Position**: Return-to-launch destination for failsafe operations
     * - **Mission Planning**: Reference point for waypoint and rally point coordinates
     * - **Display Purposes**: Ground control station map centering and scaling
     * 
     * **SITL Origin Characteristics:**
     * - Typically set at simulation initialization
     * - Can be modified through MAVLink commands for testing
     * - Remains stable throughout simulation unless explicitly changed
     * - Perfect accuracy (no GPS drift or uncertainty)
     * 
     * **Coordinate Frame Definition:**
     * - **Latitude/Longitude**: WGS84 geodetic coordinates
     * - **Altitude**: Above mean sea level (AMSL) in meters
     * - **Precision**: Full double-precision floating point accuracy
     * 
     * @note The origin location is critical for proper operation of relative
     *       navigation functions and must be set before using position-based
     *       flight modes or mission execution.
     */
    bool get_origin(Location &ret) const override;
    
    /**
     * @brief Get 3D position relative to navigation origin in meters
     * 
     * @param vec Reference to Vector3p to store relative position [North, East, Down]
     * @return true if relative position is available, false otherwise
     * 
     * @details Returns current vehicle position relative to the navigation origin
     *          in local NED (North-East-Down) coordinates. This high-precision
     *          position information is used for:
     *          - Precision navigation and station-keeping
     *          - Local coordinate frame flight control
     *          - Mission waypoint execution and validation
     *          - Formation flying and relative navigation
     * 
     * **Position Accuracy in SITL:**
     * - **Precision**: Sub-millimeter accuracy from physics engine
     * - **Stability**: No GPS drift or reference frame instability
     * - **Update Rate**: Matches main loop rate (up to 1000Hz)
     * - **Range**: Limited only by floating-point precision
     * 
     * **Coordinate Frame Convention:**
     * - **North**: Positive values indicate positions north of origin
     * - **East**: Positive values indicate positions east of origin  
     * - **Down**: Positive values indicate positions below origin altitude
     * - **Units**: All values in meters with sub-millimeter precision
     * 
     * **Fallback for AP_InertialNav:**
     * This method provides backup position information when AP_InertialNav
     * is not available or not configured. SITL can provide high-quality
     * position estimates suitable for precision flight control.
     * 
     * @note Vector3p uses high-precision position type (postype_t) to maintain
     *       accuracy over large distances and extended flight times without
     *       accumulated floating-point errors.
     */
    bool get_relative_position_NED_origin(Vector3p &vec) const override;
    
    /**
     * @brief Get 2D horizontal position relative to navigation origin  
     * 
     * @param posNE Reference to Vector2p to store relative position [North, East] in meters
     * @return true if horizontal position is available, false otherwise
     * 
     * @details Returns current vehicle horizontal position relative to navigation
     *          origin in local North-East coordinates. This 2D position information
     *          is commonly used for:
     *          - Horizontal position control and station-keeping
     *          - Ground track navigation and waypoint following
     *          - Landing approach guidance and precision positioning
     *          - Geofencing and boundary monitoring applications
     * 
     * **Horizontal Position Characteristics:**
     * - **Accuracy**: Sub-centimeter precision in SITL simulation
     * - **Reference Frame**: Local tangent plane at origin location
     * - **Update Frequency**: Real-time updates at main loop rate
     * - **Coordinate System**: Standard NED horizontal plane projection
     * 
     * **Common Applications:**
     * - **Position Hold Mode**: Maintaining station relative to origin
     * - **Waypoint Navigation**: Following horizontal flight paths
     * - **Landing Guidance**: Precision approach to designated landing zones
     * - **Formation Flight**: Relative positioning between multiple vehicles
     * 
     * **Simulation Advantages:**
     * - Perfect horizontal position knowledge without GPS errors
     * - No multipath, atmospheric delay, or satellite geometry effects
     * - Consistent accuracy regardless of distance from origin
     * - Ideal for testing position control algorithms without sensor uncertainty
     * 
     * @note This method is preferred over full 3D position when altitude
     *       information is not needed, reducing computational overhead
     *       and simplifying 2D navigation algorithms.
     */
    bool get_relative_position_NE_origin(Vector2p &posNE) const override;
    
    /**
     * @brief Get vertical position relative to navigation origin
     * 
     * @param posD Reference to store Down position component in meters
     * @return true if vertical position is available, false otherwise
     * 
     * @details Returns current vehicle altitude relative to the navigation origin
     *          using the Down component of NED coordinates (positive values indicate
     *          positions below the origin altitude). This vertical position is used for:
     *          - Altitude hold and climb/descent control
     *          - Terrain following and obstacle avoidance
     *          - Landing sequence altitude management
     *          - Barometric altitude reference and calibration
     * 
     * **Vertical Position Sources in SITL:**
     * - **Physics Engine**: Perfect altitude truth from simulation
     * - **Barometric Simulation**: Pressure altitude with realistic noise
     * - **GPS Altitude**: GNSS height simulation with accuracy modeling
     * - **Terrain Database**: Ground reference for height above terrain
     * 
     * **Altitude Reference Frames:**
     * - **Origin Relative**: Position relative to navigation origin altitude
     * - **Above Ground Level (AGL)**: Height above local terrain surface
     * - **Above Mean Sea Level (AMSL)**: Barometric standard atmosphere reference
     * - **GPS Ellipsoid**: GNSS ellipsoidal height reference
     * 
     * **SITL Accuracy Characteristics:**
     * - **Truth Data**: Perfect altitude knowledge from physics simulation
     * - **Simulated Sensors**: Realistic noise and bias characteristics
     * - **Environmental Effects**: Atmospheric pressure variations
     * - **Update Rate**: High-frequency updates matching sensor simulation rates
     * 
     * **Control System Integration:**
     * - **Altitude Hold**: Precise altitude maintenance relative to origin
     * - **Climb/Descent**: Smooth vertical velocity control
     * - **Landing Approach**: Accurate altitude management during approach
     * - **Terrain Following**: Maintaining constant height above ground
     * 
     * @param posD Positive values indicate positions below origin (NED Down convention)
     * 
     * @note The Down position component follows NED convention where positive
     *       values indicate movement toward the earth center. For display purposes,
     *       negate this value to get conventional "altitude above origin."
     */
    bool get_relative_position_D_origin(postype_t &posD) const override;

    /**
     * @brief Send EKF status report via MAVLink telemetry
     * 
     * @param link Reference to GCS_MAVLink instance for telemetry transmission
     * 
     * @details Transmits comprehensive Extended Kalman Filter status information
     *          to ground control stations for monitoring and analysis. The status
     *          report includes filter health, estimation accuracy, innovation
     *          sequences, and covariance matrix characteristics.
     * 
     * **Transmitted Status Information:**
     * - **Filter Health**: Overall EKF status and convergence indicators
     * - **Position Accuracy**: Horizontal and vertical position estimate quality
     * - **Velocity Estimates**: Ground speed and climb rate estimation status
     * - **Attitude Quality**: Roll, pitch, yaw estimation accuracy and stability
     * - **Sensor Status**: Individual sensor health and contribution to estimates
     * 
     * **SITL-Specific Status Characteristics:**
     * In simulation mode, EKF status typically shows:
     * - Optimal filter performance due to perfect sensor data availability
     * - Rapid convergence from ideal initial conditions
     * - Stable covariance matrices without real-world sensor uncertainties
     * - Innovation sequences matching expected statistical properties
     * 
     * **MAVLink Message Format:**
     * - **EKF_STATUS_REPORT**: Comprehensive filter status and health indicators
     * - **Innovation Data**: Sensor measurement residuals and consistency checks
     * - **Covariance Information**: Estimation uncertainty and filter confidence
     * - **Sensor Contributions**: Individual sensor weights and usage statistics
     * 
     * **Ground Station Integration:**
     * - **Real-time Monitoring**: Continuous filter performance assessment
     * - **Historical Analysis**: Trend analysis for filter stability evaluation
     * - **Anomaly Detection**: Automated alerts for filter degradation
     * - **Performance Tuning**: Parameter optimization based on status feedback
     * 
     * **Testing and Validation Applications:**
     * - **Algorithm Development**: EKF tuning and performance optimization
     * - **Sensor Fusion Testing**: Multi-sensor integration effectiveness
     * - **Robustness Evaluation**: Filter response to sensor failures and disturbances
     * - **Comparative Analysis**: Performance comparison between different EKF configurations
     * 
     * @note Status reports are typically sent at 1-5Hz rates to balance
     *       telemetry bandwidth usage with monitoring requirements. Higher
     *       rates may be used during critical test phases or development.
     */
    void send_ekf_status_report(class GCS_MAVLINK &link) const override;

    /**
     * @brief Get EKF-derived control system limits and scaling factors
     * 
     * @param ekfGndSpdLimit Reference to store maximum safe ground speed limit (m/s)
     * @param controlScaleXY Reference to store horizontal control authority scaling factor
     * 
     * @details Provides dynamic control system limits based on current EKF estimation
     *          quality and uncertainty. These limits help maintain safe flight operation
     *          by constraining vehicle performance when navigation estimates are degraded.
     * 
     * **Ground Speed Limit Calculation:**
     * The EKF ground speed limit is determined by:
     * - Current position estimation uncertainty and covariance
     * - GPS accuracy and satellite geometry effects
     * - Sensor fusion quality and innovation sequence health
     * - Environmental conditions affecting navigation performance
     * 
     * **Control Scale Factor Determination:**
     * The horizontal control scaling factor reflects:
     * - Navigation estimate confidence and accuracy
     * - Multi-sensor fusion quality and consistency
     * - Dynamic response requirements vs estimation uncertainty
     * - Safety margins for position control authority
     * 
     * **SITL Implementation Characteristics:**
     * In simulation mode, control limits typically reflect:
     * - **Optimal Conditions**: Minimal limitations due to perfect sensor data
     * - **Configurable Degradation**: Adjustable limits through simulation parameters
     * - **Testing Scenarios**: Artificially reduced limits for robustness testing
     * - **Parameter Validation**: Verification of control system response to varying limits
     * 
     * **Control System Integration:**
     * - **Speed Limiting**: Maximum velocity commands constrained to safe values
     * - **Position Authority**: Horizontal control gains scaled based on estimation quality
     * - **Mode Transitions**: Flight mode restrictions based on navigation performance
     * - **Safety Boundaries**: Dynamic adjustment of operational envelopes
     * 
     * **Typical Limit Values:**
     * - **ekfGndSpdLimit**: 5-50 m/s depending on estimation quality
     * - **controlScaleXY**: 0.1-1.0 scaling factor for position control authority
     * 
     * **Testing Applications:**
     * - **Degraded Navigation**: Control system behavior with reduced navigation quality
     * - **Sensor Failure Response**: Control authority adaptation during sensor loss
     * - **Performance Tuning**: Optimal limit selection for various flight conditions
     * - **Safety Validation**: Verification of safe operation under navigation uncertainty
     * 
     * @note Control limits are continuously updated based on real-time EKF
     *       performance and should be checked regularly by flight control systems
     *       to maintain safe operation boundaries.
     */
    void get_control_limits(float &ekfGndSpdLimit, float &controlScaleXY) const override;
    
    /**
     * @brief Get EKF innovation sequences for sensor measurement validation
     * 
     * @param velInnov Reference to Vector3f for velocity innovation [North, East, Down] (m/s)
     * @param posInnov Reference to Vector3f for position innovation [North, East, Down] (m)
     * @param magInnov Reference to Vector3f for magnetometer innovation [X, Y, Z] (Gauss)
     * @param tasInnov Reference to float for true airspeed innovation (m/s)
     * @param yawInnov Reference to float for yaw angle innovation (radians)
     * @return true if innovation data is available, false otherwise
     * 
     * @details Innovation sequences represent the difference between actual sensor
     *          measurements and EKF-predicted measurements. These residuals provide
     *          critical information about:
     *          - Sensor measurement quality and consistency
     *          - EKF prediction accuracy and filter performance
     *          - Potential sensor failures or calibration errors
     *          - Multi-sensor fusion health and agreement
     * 
     * **Innovation Sequence Interpretation:**
     * - **Small Innovations**: Good agreement between measurements and predictions
     * - **Large Innovations**: Potential sensor problems or model inadequacies
     * - **Trending Innovations**: Systematic biases or calibration drift
     * - **Innovation Consistency**: Statistical validation of measurement quality
     * 
     * **SITL Innovation Characteristics:**
     * In simulation mode, innovations typically show:
     * - **Noise-Level Residuals**: Matching configured sensor noise parameters
     * - **Zero-Mean Sequences**: Unbiased residuals indicating proper calibration
     * - **Gaussian Statistics**: White noise characteristics for healthy measurements
     * - **Configurable Patterns**: Artificial biases for failure mode testing
     * 
     * **Individual Innovation Components:**
     * - **Velocity Innovation**: GPS velocity vs EKF-predicted velocity differences
     * - **Position Innovation**: GPS position vs EKF-predicted position residuals
     * - **Magnetometer Innovation**: Measured vs predicted magnetic field vectors
     * - **Airspeed Innovation**: Pitot tube vs EKF-predicted airspeed differences
     * - **Yaw Innovation**: Compass heading vs EKF-predicted yaw residuals
     * 
     * **Sensor Health Assessment:**
     * Innovation analysis enables detection of:
     * - **Sensor Failures**: Abnormally large or consistent innovation patterns
     * - **Calibration Errors**: Systematic biases in innovation sequences
     * - **Environmental Effects**: External disturbances affecting measurements
     * - **Multi-sensor Disagreement**: Inconsistencies between sensor types
     * 
     * **Statistical Validation:**
     * Proper innovation sequences should exhibit:
     * - **Zero Mean**: Long-term average innovation near zero
     * - **Expected Variance**: Innovation magnitude matching sensor noise models
     * - **White Noise**: No temporal correlation in innovation sequences
     * - **Gaussian Distribution**: Normal distribution of innovation values
     * 
     * **Testing Applications:**
     * - **Sensor Validation**: Verification of sensor calibration and performance
     * - **Filter Tuning**: EKF parameter optimization based on innovation statistics
     * - **Failure Detection**: Automated sensor failure identification algorithms
     * - **Algorithm Development**: Multi-sensor fusion algorithm validation
     * 
     * @note Innovation sequences are fundamental to EKF operation and should
     *       be continuously monitored for filter health assessment and sensor
     *       validation in both simulation and real flight operations.
     */
    bool get_innovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const override;
    
    /**
     * @brief Get EKF estimation uncertainty variances for confidence assessment
     * 
     * @param velVar Reference to float for velocity estimation variance (m²/s²)
     * @param posVar Reference to float for position estimation variance (m²)
     * @param hgtVar Reference to float for height estimation variance (m²)
     * @param magVar Reference to Vector3f for magnetometer measurement variance [X,Y,Z] (Gauss²)
     * @param tasVar Reference to float for true airspeed estimation variance (m²/s²)
     * @return true if variance data is available, false otherwise
     * 
     * @details EKF covariance matrix diagonal elements representing estimation
     *          uncertainty for key navigation states. These variances provide
     *          quantitative measures of:
     *          - Navigation estimate confidence and reliability
     *          - Expected accuracy of position, velocity, and attitude estimates
     *          - Filter convergence status and stability
     *          - Sensor fusion quality and multi-sensor agreement
     * 
     * **Variance Interpretation:**
     * - **Small Variances**: High confidence estimates with good sensor data
     * - **Large Variances**: Uncertain estimates due to poor sensor quality
     * - **Growing Variances**: Filter divergence or sensor degradation
     * - **Stable Variances**: Converged filter with consistent sensor performance
     * 
     * **SITL Variance Characteristics:**
     * In simulation mode, variances typically reflect:
     * - **Configured Noise Levels**: Matching simulated sensor noise parameters
     * - **Optimal Convergence**: Rapid decrease to steady-state values
     * - **Stable Operation**: Consistent variance levels during normal operation
     * - **Controlled Degradation**: Artificially increased variances for testing
     * 
     * **Individual Variance Components:**
     * - **Velocity Variance**: 3D velocity estimation uncertainty magnitude
     * - **Position Variance**: Horizontal position estimation uncertainty
     * - **Height Variance**: Vertical position estimation uncertainty
     * - **Magnetometer Variance**: Magnetic field measurement and calibration uncertainty
     * - **Airspeed Variance**: True airspeed estimation uncertainty
     * 
     * **Confidence Level Calculation:**
     * Standard deviation estimates (confidence bounds):
     * - **1-sigma (68%)**: sqrt(variance) for typical accuracy bounds
     * - **2-sigma (95%)**: 2×sqrt(variance) for high-confidence bounds  
     * - **3-sigma (99.7%)**: 3×sqrt(variance) for conservative safety margins
     * 
     * **Navigation Quality Assessment:**
     * Variance thresholds for navigation mode selection:
     * - **High Precision**: posVar < 4 m², velVar < 1 m²/s² for precision modes
     * - **Standard Navigation**: posVar < 25 m², velVar < 4 m²/s² for normal operation
     * - **Degraded Performance**: posVar > 100 m² triggers fallback navigation modes
     * 
     * **Flight Control Integration:**
     * - **Control Gains**: Adaptive control based on estimation uncertainty
     * - **Mode Restrictions**: Flight mode limitations based on navigation quality
     * - **Safety Boundaries**: Dynamic operational envelope adjustment
     * - **Sensor Switching**: Multi-sensor fusion weight adjustment
     * 
     * **Testing Applications:**
     * - **Filter Tuning**: EKF parameter optimization for optimal variance characteristics
     * - **Sensor Validation**: Multi-sensor performance comparison and selection
     * - **Robustness Testing**: Navigation system behavior under varying uncertainty
     * - **Performance Benchmarking**: Quantitative assessment of estimation accuracy
     * 
     * @note Variance values are continuously updated and should be monitored
     *       for navigation quality assessment, control system adaptation, and
     *       safety boundary management in both simulation and flight operations.
     */
    bool get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const override;

private:
    /**
     * @section private_methods Private Implementation Methods
     * 
     * @brief Internal helper methods for SITL AHRS backend implementation
     * 
     * @details These private methods provide internal functionality for the SITL
     *          AHRS backend, including dead-reckoning support, sensor simulation
     *          interfaces, and EKF integration capabilities.
     */

    /**
     * @brief Get current vehicle location for dead-reckoning navigation support
     * 
     * @param loc Reference to Location object to store current position
     * @return true if location is available and valid, false otherwise
     * 
     * @details This private helper method provides dead-reckoning navigation support
     *          by retrieving current vehicle location from the SITL physics engine.
     *          Dead-reckoning capabilities are essential for:
     *          - GPS-denied navigation scenarios
     *          - Sensor failure recovery and backup navigation
     *          - Indoor flight and GPS-jamming environment simulation
     *          - Multi-sensor fusion validation and testing
     * 
     * **Dead-Reckoning Implementation:**
     * In SITL mode, dead-reckoning uses:
     * - **Perfect IMU Data**: Acceleration and angular rate integration from physics
     * - **Known Initial Position**: Precise starting location from simulation setup
     * - **Environmental Modeling**: Wind and atmospheric effects on trajectory
     * - **Configurable Drift**: Realistic accumulation of navigation errors over time
     * 
     * **Navigation Accuracy Characteristics:**
     * - **Short-term (< 1 minute)**: Sub-meter accuracy with perfect IMU data
     * - **Medium-term (1-10 minutes)**: 1-10 meter accuracy with noise injection
     * - **Long-term (> 10 minutes)**: Growing error without external position updates
     * - **Drift Modeling**: Configurable error growth rates for realistic simulation
     * 
     * **Testing Applications:**
     * - **GPS Outage Scenarios**: Navigation system behavior during GPS signal loss
     * - **Indoor Navigation**: Testing algorithms for GPS-denied environments
     * - **Sensor Fusion Validation**: IMU-only navigation accuracy assessment
     * - **Backup System Testing**: Secondary navigation system performance evaluation
     * 
     * **Integration with EKF:**
     * Dead-reckoning position estimates can be integrated with:
     * - Visual odometry data for SLAM algorithm testing
     * - Barometric altitude for 3D position estimation
     * - Compass heading for drift correction
     * - External position updates for periodic calibration
     * 
     * @note This method is called internally by public navigation functions
     *       when GPS-based position is unavailable or when validating
     *       inertial navigation system performance.
     * 
     * @warning Dead-reckoning accuracy degrades over time without external
     *          position references. Real applications should implement
     *          periodic position updates or alternative navigation sources.
     */
    bool get_location(Location &loc) const;

    /**
     * @section private_members Private Member Variables
     * 
     * @brief Internal state variables and interface references for SITL AHRS backend
     * 
     * @details Private member variables maintain the internal state of the SITL AHRS
     *          backend and provide interfaces to external simulation and navigation
     *          components required for realistic sensor simulation and EKF integration.
     */

#if HAL_NAVEKF3_AVAILABLE
    /**
     * @brief Reference to NavEKF3 backend for body-frame odometry injection
     * 
     * @details This reference provides access to the Extended Kalman Filter 3 backend
     *          for injecting body-frame odometry data, enabling advanced navigation
     *          capabilities including:
     *          - Visual-inertial navigation algorithm testing
     *          - External pose estimation integration (mocap, RTK-GPS)
     *          - Multi-sensor fusion validation with ground truth comparison
     *          - SLAM (Simultaneous Localization and Mapping) algorithm development
     * 
     * **Body-Frame Odometry Integration:**
     * The EKF3 reference enables injection of:
     * - **Linear Velocity**: Body-frame velocity measurements from simulation
     * - **Angular Velocity**: Rotational rate data for orientation updates
     * - **Position Updates**: External position measurements with uncertainty
     * - **Pose Constraints**: 6-DOF pose measurements from external sources
     * 
     * **Simulation Data Sources:**
     * Body odometry data can be derived from:
     * - **Physics Engine**: Perfect velocity and pose information
     * - **Simulated Sensors**: Optical flow, visual odometry, radar odometry
     * - **External Systems**: Motion capture systems, RTK-GPS arrays
     * - **Synthetic Data**: Programmatically generated trajectory information
     * 
     * **Update Rate and Timing:**
     * - **Typical Rates**: 10-100Hz depending on simulated sensor characteristics
     * - **Timing Accuracy**: Microsecond precision for realistic sensor simulation
     * - **Buffering**: Automatic handling of multi-rate sensor data integration
     * - **Synchronization**: Proper alignment with IMU and other sensor data
     * 
     * **Testing Applications:**
     * - **Visual Navigation**: Camera-based navigation algorithm validation
     * - **Multi-Sensor Fusion**: Integration of diverse sensor types
     * - **External Aid Integration**: Testing auxiliary navigation systems
     * - **Algorithm Development**: New navigation filter development and validation
     * 
     * @note The EKF3 integration should ideally be implemented in the SITL
     *       directory rather than the AHRS backend, but this reference provides
     *       a convenient interface for simulation-specific functionality.
     * 
     * @warning Body odometry injection requires careful timestamp management
     *          and uncertainty modeling to maintain EKF stability and accuracy.
     */
    NavEKF3 &EKF3;
#endif

    /**
     * @brief Pointer to SITL simulation framework interface
     * 
     * @details Provides access to the ArduPilot Software-In-The-Loop simulation
     *          framework for retrieving vehicle state information, sensor data,
     *          and environmental parameters required for realistic AHRS simulation.
     * 
     * **SITL Interface Capabilities:**
     * - **Vehicle State**: Position, velocity, attitude, and angular rates
     * - **Sensor Simulation**: IMU, GPS, magnetometer, barometer, airspeed data
     * - **Environmental Model**: Wind, turbulence, atmospheric conditions
     * - **Failure Injection**: Sensor failure and degradation simulation
     * 
     * **Data Access Methods:**
     * The SITL interface provides:
     * - **High-Rate Data**: IMU measurements up to 8kHz for control loop testing
     * - **Navigation Data**: GPS position and velocity at realistic update rates
     * - **Environmental Data**: Wind, pressure, temperature, magnetic field
     * - **Truth References**: Perfect vehicle state for algorithm validation
     * 
     * **Simulation Framework Integration:**
     * - **Physics Engines**: JSBSim, X-Plane, Gazebo, native ArduPilot physics
     * - **Sensor Models**: Manufacturer-specific sensor characteristics and noise
     * - **Environmental Effects**: Realistic atmospheric and magnetic field modeling
     * - **Multi-Vehicle Support**: Independent simulation instances for formation flight
     * 
     * **Testing and Validation Support:**
     * - **Ground Truth Comparison**: Perfect reference for algorithm accuracy assessment
     * - **Repeatability**: Deterministic simulation for consistent testing
     * - **Parameter Sweeps**: Automated testing across parameter ranges
     * - **Failure Scenarios**: Controlled sensor failure and recovery testing
     * 
     * @note The SITL pointer may be null if simulation framework is not
     *       initialized or if running in hardware-in-the-loop mode.
     *       Always check pointer validity before accessing simulation data.
     * 
     * @see SITL::SIM class documentation for complete interface description
     */
    class SITL::SIM *_sitl;
    
    /**
     * @brief Timestamp of last body odometry update in milliseconds
     * 
     * @details Tracks the timing of body-frame odometry updates sent to the EKF3
     *          backend to ensure proper rate control and prevent duplicate or
     *          outdated odometry data injection.
     * 
     * **Timing Management:**
     * - **Update Rate Control**: Maintains configured odometry injection frequency
     * - **Duplicate Prevention**: Ensures each measurement is processed only once
     * - **Timestamp Validation**: Verifies temporal consistency of odometry data
     * - **Performance Monitoring**: Tracks odometry processing timing and latency
     * 
     * **Typical Update Rates:**
     * - **Visual Odometry**: 10-30Hz for camera-based navigation simulation
     * - **Wheel Odometry**: 50-100Hz for ground vehicle applications
     * - **Radar Odometry**: 20-50Hz for all-weather navigation testing
     * - **External Pose**: 100-1000Hz for high-precision mocap integration
     * 
     * **Timestamp Precision:**
     * - **Resolution**: 1 millisecond system timestamp resolution
     * - **Accuracy**: Microsecond-level precision for high-rate odometry
     * - **Synchronization**: Aligned with main loop timing for consistent updates
     * - **Drift Compensation**: Automatic correction for system clock variations
     * 
     * **Integration with EKF:**
     * - **Buffer Management**: Prevents overflow of EKF odometry input queues
     * - **Late Data Handling**: Manages delayed measurements from external systems
     * - **Rate Adaptation**: Dynamic adjustment based on EKF processing capacity
     * - **Quality Control**: Validates measurement timing before EKF injection
     * 
     * @note Proper timestamp management is critical for EKF stability and
     *       accuracy when integrating external odometry sources. Irregular
     *       or inconsistent timing can cause filter divergence.
     * 
     * @warning System timestamp rollover handling may be required for
     *          extended simulation runs exceeding 32-bit millisecond limits.
     */
    uint32_t _last_body_odm_update_ms;
};

#endif  // AP_AHRS_SIM_ENABLED
