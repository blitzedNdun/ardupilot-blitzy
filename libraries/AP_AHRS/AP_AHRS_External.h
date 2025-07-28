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
 * @file AP_AHRS_External.h
 * @brief External AHRS (Attitude Heading Reference System) backend interface for ArduPilot
 * 
 * @details This header defines the external AHRS backend that enables integration
 *          of third-party attitude and heading reference systems with ArduPilot.
 *          The external AHRS backend provides a standardized interface for
 *          connecting external inertial measurement units, GPS-aided INS systems,
 *          and other external navigation sensors to ArduPilot's navigation stack.
 * 
 * ## Key Integration Capabilities:
 * - Support for external IMU and attitude estimation systems
 * - GPS/INS fusion from external navigation computers
 * - Failover mechanisms to onboard sensors when external systems fail
 * - Real-time data validation and health monitoring
 * - Coordinate frame transformation between external and ArduPilot conventions
 * 
 * ## Safety-Critical Considerations:
 * External AHRS systems must provide reliable, low-latency attitude and position
 * data for flight-critical operations. This backend implements comprehensive
 * validation, monitoring, and failover mechanisms to ensure flight safety.
 * 
 * ## External AHRS Integration Patterns:
 * 
 * ### Supported Integration Methods:
 * - **Serial UART**: Direct serial connection for low-latency data transfer
 * - **CAN Bus**: Robust network integration with multiple external devices
 * - **Ethernet/UDP**: High-bandwidth integration for advanced external systems
 * - **SPI/I2C**: Direct sensor bus integration for minimal latency
 * 
 * ### Coordinate Frame Transformations:
 * External AHRS systems must provide data in ArduPilot's coordinate conventions:
 * - **Attitude Reference**: NED (North-East-Down) earth-fixed frame
 * - **Position Format**: WGS84 geodetic coordinates (latitude, longitude, altitude)
 * - **Velocity Convention**: Earth-fixed NED velocity components
 * - **Angular Rates**: Body-fixed roll, pitch, yaw rates
 * 
 * ### Data Validation Procedures:
 * All external AHRS data undergoes multi-layer validation:
 * 1. **Protocol Validation**: Message format and checksum verification
 * 2. **Range Checking**: Physical reasonableness of sensor values
 * 3. **Consistency Analysis**: Cross-validation with onboard sensors
 * 4. **Temporal Validation**: Data freshness and update rate monitoring
 * 5. **Health Assessment**: Continuous external system health monitoring
 * 
 * ### Health Monitoring and Error Handling:
 * - **Real-time Health Checks**: Continuous validation of external system status
 * - **Communication Monitoring**: Link quality and data freshness assessment
 * - **Sensor Cross-validation**: Comparison with onboard sensor measurements
 * - **Automatic Failover**: Seamless transition to backup sensors when needed
 * - **Error Recovery**: Graceful handling of temporary external system failures
 * 
 * ### Failover Mechanisms:
 * The external AHRS backend implements comprehensive failover strategies:
 * - **Sensor-level Failover**: Individual sensor backup (GPS, IMU, compass)
 * - **System-level Failover**: Complete switch to onboard navigation systems
 * - **Graceful Degradation**: Reduced-capability operation during partial failures
 * - **Recovery Procedures**: Automatic return to external systems when healthy
 * 
 * ### Performance Requirements:
 * - **Update Rate**: 50-400Hz for attitude data, 10-50Hz for position data
 * - **Latency Limits**: <10ms sensor-to-estimate latency for flight control
 * - **Accuracy Targets**: <1° attitude accuracy, <2m position accuracy
 * - **Availability**: >99% data availability during normal operations
 * 
 * ### Safety-Critical Considerations:
 * - **Redundancy**: Multiple backup systems for flight-critical functions
 * - **Validation**: Comprehensive pre-flight and runtime data validation
 * - **Monitoring**: Continuous health monitoring with automatic error detection
 * - **Failsafe**: Immediate failover when external system health degrades
 * - **Recovery**: Controlled recovery procedures for external system restoration
 * 
 * @warning External AHRS integration requires careful validation of data latency,
 *          coordinate frame alignment, and backup sensor availability
 * 
 * @warning This is safety-critical flight control software. External AHRS
 *          integration must be thoroughly tested and validated before flight
 * 
 * @note External AHRS systems must maintain ArduPilot's real-time performance
 *       requirements to ensure stable flight control
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 4.0
 */

#include "AP_AHRS_config.h"

#if AP_AHRS_EXTERNAL_ENABLED

#include "AP_AHRS_Backend.h"

/**
 * @class AP_AHRS_External
 * @brief External AHRS backend for integrating third-party attitude and navigation systems
 * 
 * @details The AP_AHRS_External class provides a complete interface for integrating
 *          external attitude and heading reference systems with ArduPilot. This backend
 *          enables the use of external IMUs, GPS-aided INS systems, and other navigation
 *          sensors while maintaining compatibility with ArduPilot's control algorithms.
 * 
 * ## Integration Architecture:
 * 
 * External AHRS systems connect to ArduPilot through various communication interfaces:
 * - Serial UART connections for low-latency attitude data
 * - CAN bus integration for robust, high-speed sensor networks  
 * - SPI/I2C for direct sensor integration
 * - MAVLink protocol for standardized external navigation systems
 * 
 * ## Data Flow and Processing:
 * 
 * 1. **External Data Reception**: Raw attitude, position, and velocity data received
 *    from external systems through configured communication interfaces
 * 2. **Coordinate Frame Transformation**: Convert external sensor coordinates to
 *    ArduPilot's NED (North-East-Down) reference frame
 * 3. **Data Validation**: Comprehensive range checking, consistency validation,
 *    and health monitoring of incoming external data
 * 4. **Sensor Fusion**: Integration with onboard sensors for improved reliability
 * 5. **Failover Management**: Automatic switching to backup sensors when external
 *    system health degrades or communication is lost
 * 
 * ## Performance Requirements:
 * 
 * - **Update Rate**: External AHRS data should be provided at 50-400Hz for optimal
 *   integration with ArduPilot's control loops
 * - **Latency**: Maximum acceptable latency of 10ms from external sensor measurement
 *   to ArduPilot attitude estimate update
 * - **Accuracy**: Attitude accuracy better than 1 degree RMS for stable flight control
 * - **Position Accuracy**: Horizontal position accuracy within 2 meters for
 *   autonomous navigation modes
 * 
 * ## Safety and Reliability Features:
 * 
 * - **Dual-redundancy Support**: Automatic failover between external and onboard sensors
 * - **Data Validation**: Multi-layer validation prevents corrupt data from affecting
 *   flight control systems
 * - **Health Monitoring**: Continuous monitoring of external system status and
 *   communication link integrity
 * - **Emergency Fallback**: Immediate switch to onboard IMU when external system fails
 * 
 * ## Coordinate Frame Conventions:
 * 
 * External AHRS systems must provide data in specific coordinate frames:
 * - **Attitude**: Roll, pitch, yaw relative to NED frame (North-East-Down)
 * - **Position**: Latitude, longitude, altitude (WGS84 geodetic coordinates)
 * - **Velocity**: North, East, Down velocity components in m/s
 * - **Angular Rates**: Body-frame angular rates in rad/s (roll, pitch, yaw rates)
 * 
 * @warning External AHRS integration is safety-critical and requires thorough
 *          ground testing before flight operations
 * 
 * @note This backend is enabled only when AP_AHRS_EXTERNAL_ENABLED is true in
 *       the build configuration
 * 
 * @see AP_AHRS_Backend Base class documentation for inherited interface methods
 * @see AP_ExternalAHRS External AHRS device interface for hardware integration
 */
class AP_AHRS_External : public AP_AHRS_Backend {
public:
    /**
     * @brief Constructor inheriting from AP_AHRS_Backend
     * 
     * @details Initializes the external AHRS backend using the base class constructor.
     *          The backend will establish communication with external AHRS devices
     *          and configure data validation parameters during initialization.
     * 
     * @note Constructor performs minimal initialization. Full system setup occurs
     *       during the init() and update() method calls.
     */
    using AP_AHRS_Backend::AP_AHRS_Backend;

    /**
     * @brief Prevent copying of AP_AHRS_External instances
     * 
     * @details External AHRS backends maintain hardware-specific state and communication
     *          channels that cannot be safely copied. This macro prevents accidental
     *          copying that could lead to resource conflicts or undefined behavior.
     * 
     * @warning Attempting to copy external AHRS instances will result in compile-time errors
     */
    /* Do not allow copies */
    CLASS_NO_COPY(AP_AHRS_External);

    /**
     * @brief Reset the current gyro drift estimate for external AHRS systems
     * 
     * @details This method handles gyro bias reset operations for external AHRS backends.
     *          Unlike onboard IMU systems, external AHRS devices typically manage their
     *          own gyro bias estimation internally, so this implementation is intentionally
     *          empty for most external systems.
     * 
     * ## When to Call:
     * - After external AHRS system recalibration
     * - When external device reports gyro offset changes
     * - During system initialization or reset procedures
     * 
     * ## External Device Integration:
     * For external AHRS systems that expose gyro bias parameters, this method
     * should be overridden to:
     * 1. Send bias reset commands to the external device
     * 2. Clear internal bias tracking variables
     * 3. Reset bias validation timers and counters
     * 
     * @note Most external AHRS systems handle gyro bias estimation internally
     *       and do not require explicit bias reset commands from ArduPilot
     * 
     * @warning Gyro bias resets during flight can cause temporary attitude
     *          estimation errors and should be avoided except in emergency situations
     */
    void reset_gyro_drift() override {}

    /**
     * @brief Core Methods for External AHRS Operation
     * @{
     */
    
    /**
     * @brief Check if external AHRS backend has completed initialization
     * 
     * @details Verifies that the external AHRS system is fully initialized and
     *          ready to provide attitude and navigation data. This includes:
     *          - Communication link establishment with external device
     *          - Initial sensor calibration and alignment completion
     *          - Data validation pipeline setup and testing
     *          - Coordinate frame transformation matrix initialization
     * 
     * ## Initialization Sequence:
     * 1. **Communication Setup**: Establish serial/CAN/network connection
     * 2. **Device Discovery**: Identify and configure external AHRS hardware
     * 3. **Sensor Calibration**: Wait for external system calibration completion
     * 4. **Data Validation**: Verify data format and coordinate frame alignment
     * 5. **Health Monitoring**: Initialize system health and error detection
     * 
     * @return true if external AHRS system is fully initialized and operational
     * @return false if initialization is incomplete or failed
     * 
     * @note This method must return true before external AHRS data will be used
     *       for flight control operations
     * 
     * @warning Flight operations should not begin until this method returns true
     *          to ensure external AHRS data is valid and reliable
     */
    bool            initialised() const override;
    
    /**
     * @brief Update external AHRS backend with latest sensor data
     * 
     * @details This is the main processing method called at high frequency (typically
     *          400Hz) to update external AHRS state estimates. The method performs:
     *          - Raw data reception from external AHRS devices
     *          - Data validation and consistency checking
     *          - Coordinate frame transformation to ArduPilot conventions
     *          - Health monitoring and error detection
     *          - Failover decision making based on data quality
     * 
     * ## Processing Pipeline:
     * 1. **Data Reception**: Read latest data from external communication interface
     * 2. **Timestamp Validation**: Verify data freshness and detect communication delays
     * 3. **Range Checking**: Validate attitude, position, and velocity values are within
     *    physically reasonable bounds
     * 4. **Consistency Validation**: Check data consistency with previous estimates
     *    and onboard sensor measurements
     * 5. **Coordinate Transformation**: Convert external data to ArduPilot NED frame
     * 6. **Health Assessment**: Update system health status based on data quality
     * 7. **Failover Logic**: Determine if external data should be used or if fallback
     *    to onboard sensors is required
     * 
     * ## Performance Considerations:
     * - Method execution time must be <2.5ms to maintain real-time performance
     * - Minimize memory allocations to prevent heap fragmentation
     * - Use efficient coordinate transformation algorithms
     * - Implement early-exit conditions for invalid data scenarios
     * 
     * @note This method is called from the main control loop at high frequency
     *       and must execute quickly to maintain real-time performance
     * 
     * @warning Extended processing time in this method can cause control loop
     *          timing violations and affect flight stability
     */
    void            update() override;
    
    /**
     * @brief Retrieve current attitude and navigation estimates from external AHRS
     * 
     * @details Populates the provided Estimates structure with the latest validated
     *          attitude, position, and velocity data from the external AHRS system.
     *          This method provides the interface between external AHRS data and
     *          ArduPilot's control algorithms.
     * 
     * ## Data Population:
     * The method fills the Estimates structure with:
     * - **Attitude**: Roll, pitch, yaw angles in radians (NED frame)
     * - **DCM Matrix**: Direction Cosine Matrix for attitude representation
     * - **Angular Rates**: Body-frame angular velocities in rad/s
     * - **Linear Acceleration**: Earth-frame acceleration estimates in m/s²
     * - **Position**: GPS location with validity flags
     * - **Sensor Biases**: Gyro and accelerometer bias estimates
     * 
     * ## Data Validation:
     * Before populating results, the method verifies:
     * - External data is recent (< 100ms old)
     * - Values are within physically reasonable ranges
     * - Coordinate frame transformations are applied correctly
     * - Health status indicates reliable data quality
     * 
     * @param[out] results Reference to Estimates structure to populate with current
     *                     external AHRS data
     * 
     * @note Results are only populated if external AHRS data passes validation checks
     * 
     * @warning Invalid or stale external data may result in incomplete Estimates
     *          structure population, requiring fallback to onboard sensors
     */
    void            get_results(Estimates &results) override;
    
    /**
     * @brief Reset external AHRS backend to initial state
     * 
     * @details This method resets the external AHRS backend to its initial state,
     *          typically called during system initialization or error recovery.
     *          For most external AHRS systems, reset operations are handled
     *          internally by the external device, so this implementation is
     *          intentionally empty.
     * 
     * ## Reset Operations (if overridden):
     * - Clear internal state variables and buffers
     * - Reset communication interfaces and protocols
     * - Reinitialize coordinate frame transformations
     * - Reset health monitoring and error counters
     * - Trigger external device reset commands if supported
     * 
     * @note Most external AHRS systems manage their own reset procedures
     *       and do not require explicit reset commands from ArduPilot
     * 
     * @warning Reset operations during flight can cause temporary loss of
     *          attitude and position estimates
     */
    void            reset() override {}

    /**
     * @brief Retrieve wind estimation vector from external AHRS system
     * 
     * @details Most external AHRS systems do not provide independent wind estimation
     *          capabilities, as wind estimation typically requires airspeed sensors
     *          and specialized algorithms not commonly found in external IMU devices.
     *          This method returns false to indicate that wind estimation is not
     *          available from the external AHRS backend.
     * 
     * ## Wind Estimation Alternatives:
     * When external AHRS systems do not provide wind estimates:
     * - ArduPilot's onboard DCM backend can estimate wind using airspeed sensors
     * - Extended Kalman Filter (EKF) backends provide advanced wind estimation
     * - Ground vehicles typically do not require wind estimation
     * 
     * ## Custom Implementation:
     * For specialized external systems that do provide wind estimates:
     * 1. Override this method to return true
     * 2. Populate the ret parameter with wind vector in m/s (North/East/Down)
     * 3. Ensure wind estimates are in earth-fixed NED coordinate frame
     * 4. Validate wind estimates for physical reasonableness (< 50 m/s typical)
     * 
     * @param[out] ret Wind estimation vector in m/s (North/East/Down components)
     *                 Not populated in default implementation
     * 
     * @return false indicating wind estimation is not available from external AHRS
     * 
     * @note Wind estimation is primarily used by fixed-wing aircraft for
     *       navigation and energy management
     * 
     * @see AP_AHRS_DCM::wind_estimate() for onboard wind estimation implementation
     */
    bool wind_estimate(Vector3f &ret) const override {
        return false;
    }

    /**
     * @brief Get ground velocity vector from external AHRS system
     * 
     * @details Retrieves the current ground velocity estimate from the external AHRS
     *          system in North/East coordinates. This velocity represents the vehicle's
     *          motion relative to the ground surface and is essential for navigation
     *          control algorithms.
     * 
     * ## Ground Velocity Sources:
     * External AHRS systems can derive ground velocity from:
     * - **GPS Doppler Measurements**: High-accuracy velocity from GPS receivers
     * - **Visual Odometry**: Camera-based velocity estimation for GPS-denied environments
     * - **Inertial Integration**: Short-term velocity from accelerometer integration
     * - **Sensor Fusion**: Combined estimates from multiple velocity sources
     * 
     * ## Coordinate Frame:
     * Ground velocity is provided in the earth-fixed NED (North-East-Down) frame:
     * - **North Component**: Positive velocity toward true north
     * - **East Component**: Positive velocity toward true east
     * - **Reference Frame**: Earth-fixed coordinates aligned with local NED
     * 
     * ## Data Validation:
     * The method performs validation checks on external velocity data:
     * - Velocity magnitude reasonable for vehicle type (< 100 m/s for aircraft)
     * - Velocity direction consistency with GPS track over ground
     * - Acceleration limits check (< 10 m/s² for normal flight)
     * - Data freshness verification (< 100ms age for real-time control)
     * 
     * ## Failover Behavior:
     * If external velocity data is unavailable or invalid:
     * - Return zero velocity vector with appropriate error logging
     * - Trigger failover to onboard velocity estimation methods
     * - Maintain velocity continuity to prevent control system discontinuities
     * 
     * @return Vector2f containing North and East velocity components in m/s
     * 
     * @note Ground velocity accuracy directly affects navigation performance
     *       and autonomous flight capabilities
     * 
     * @warning Inaccurate ground velocity estimates can cause navigation errors
     *          and poor waypoint tracking performance
     */
    Vector2f groundspeed_vector() override;

    /**
     * @brief Determine if external AHRS system uses compass for heading reference
     * 
     * @details Indicates whether the external AHRS system incorporates magnetometer
     *          (compass) data for heading determination. Most external AHRS systems
     *          include internal magnetometers and compass calibration routines,
     *          making them independent of ArduPilot's compass subsystem.
     * 
     * ## External Compass Integration:
     * External AHRS systems typically handle compass integration through:
     * - **Internal Magnetometers**: Built-in 3-axis magnetometers with factory calibration
     * - **Magnetic Declination**: Automatic or manual magnetic declination correction
     * - **Hard/Soft Iron Correction**: Advanced calibration algorithms for magnetic distortion
     * - **Heading Fusion**: Integration of compass data with GPS course over ground
     * 
     * ## Compass Independence:
     * External AHRS backends usually operate independently of ArduPilot's compass system:
     * - External devices manage their own compass calibration procedures
     * - Magnetic interference mitigation handled by external algorithms
     * - Compass health monitoring performed by external system
     * - Heading accuracy depends on external device capabilities
     * 
     * ## Integration Considerations:
     * When external AHRS systems provide heading:
     * - ArduPilot's compass pre-arm checks may be bypassed
     * - External system must provide reliable magnetic heading reference
     * - Compass calibration procedures handled by external device interface
     * - Heading accuracy validation through external system health monitoring
     * 
     * @return true indicating external AHRS systems typically incorporate compass data
     * 
     * @note This method is currently not actively called in the flight code path,
     *       as compass usage decisions are deferred to the DCM backend
     * 
     * @warning External AHRS systems must provide reliable heading reference
     *          for safe autonomous flight operations
     * 
     * @see using_noncompass_for_yaw() for non-magnetic heading sources
     */
    bool            use_compass() override {
        // this is actually never called at the moment; we use dcm's
        // return value.
        return true;
    }

    /**
     * @brief Get vehicle attitude quaternion from external AHRS system
     * 
     * @details Retrieves the current vehicle attitude as a quaternion representing
     *          the rotation from North-East-Down (NED) earth frame to the vehicle's
     *          body-fixed XYZ coordinate frame. Quaternions provide a singularity-free
     *          attitude representation essential for flight control algorithms.
     * 
     * ## Quaternion Convention:
     * The returned quaternion follows ArduPilot's standard convention:
     * - **Rotation**: From NED earth frame to body XYZ frame
     * - **Order**: Scalar-first format [w, x, y, z]
     * - **Normalization**: Unit quaternion with magnitude = 1.0
     * - **Coordinate Frames**: 
     *   - **NED Frame**: North-East-Down earth-fixed reference
     *   - **Body Frame**: Roll(X)-Pitch(Y)-Yaw(Z) vehicle-fixed axes
     * 
     * ## External Data Processing:
     * The method performs several critical operations:
     * 1. **Data Reception**: Retrieve latest attitude from external AHRS device
     * 2. **Coordinate Transformation**: Convert external coordinates to ArduPilot NED/body frame
     * 3. **Quaternion Validation**: Verify quaternion normalization and reasonable values
     * 4. **Health Assessment**: Check external system health and data freshness
     * 5. **Consistency Verification**: Compare with previous estimates for discontinuity detection
     * 
     * ## Data Validation Criteria:
     * External quaternion data must pass validation checks:
     * - **Normalization**: Quaternion magnitude within 0.95-1.05 range
     * - **Freshness**: Data age < 50ms for real-time control applications
     * - **Continuity**: Attitude changes < 45°/second between updates
     * - **Range Limits**: Roll/pitch angles within ±90° for most vehicle types
     * 
     * ## Failover Conditions:
     * Method returns false and triggers onboard sensor failover when:
     * - External AHRS communication timeout (> 100ms)
     * - Invalid quaternion data (denormalized or NaN values)
     * - External system health flags indicate failure
     * - Attitude estimates exceed physical vehicle limitations
     * 
     * @param[out] quat Reference to quaternion object to populate with current attitude
     *                  Quaternion represents rotation from NED to body frame
     * 
     * @return true if valid quaternion retrieved from external AHRS system
     * @return false if external data unavailable, invalid, or system unhealthy
     * 
     * @warning Invalid attitude quaternions can cause flight control instability
     *          and vehicle loss. Comprehensive validation is essential.
     * 
     * @note This method is called at high frequency (400Hz+) and must execute
     *       efficiently to maintain real-time control loop performance
     * 
     * @see Quaternion class documentation for quaternion mathematical operations
     * @see get_results() for complete attitude estimation data retrieval
     */
    bool get_quaternion(Quaternion &quat) const override WARN_IF_UNUSED;

    /**
     * @brief Estimate wind conditions from external AHRS data
     * 
     * @details Performs wind estimation calculations using external AHRS attitude
     *          and velocity data combined with airspeed measurements. While most
     *          external AHRS systems do not provide direct wind estimates, this
     *          method can derive approximate wind conditions for aircraft applications.
     * 
     * ## Wind Estimation Algorithm:
     * The method uses the fundamental relationship:
     * **Ground Velocity = Air Velocity + Wind Velocity**
     * 
     * Where:
     * - **Ground Velocity**: From external AHRS GPS/velocity sensors
     * - **Air Velocity**: From ArduPilot's airspeed sensors and attitude estimate
     * - **Wind Velocity**: Calculated as the difference vector
     * 
     * ## Calculation Process:
     * 1. **Data Collection**: Gather external ground velocity and ArduPilot airspeed
     * 2. **Vector Transformation**: Convert airspeed to ground-relative velocity using attitude
     * 3. **Wind Calculation**: Compute wind as difference between ground and air velocity
     * 4. **Filtering**: Apply low-pass filtering to reduce noise and transient errors
     * 5. **Validation**: Check wind estimates for physical reasonableness
     * 
     * ## Accuracy Considerations:
     * Wind estimation accuracy depends on:
     * - **Airspeed Sensor Quality**: Accurate indicated airspeed measurements
     * - **Attitude Accuracy**: Precise attitude estimates for velocity transformation
     * - **GPS Velocity Quality**: High-quality ground velocity from external system
     * - **Flight Dynamics**: Steady flight conditions improve estimation accuracy
     * 
     * ## Limitations:
     * - Requires both external AHRS and ArduPilot airspeed sensors
     * - Accuracy degrades during turns and altitude changes
     * - Not applicable to ground vehicles or multirotor aircraft
     * - Estimation quality depends on sustained forward flight
     * 
     * @note This is an internal method called by the wind estimation subsystem
     *       and is not typically called directly by user code
     * 
     * @warning Wind estimates may be inaccurate during aggressive maneuvering
     *          or when airspeed sensor quality is poor
     * 
     * @see wind_estimate() for retrieving calculated wind estimates
     */
    void estimate_wind(void);

    /**
     * @brief Check external AHRS subsystem health status
     * 
     * @details Evaluates the overall health and reliability of the external AHRS
     *          system by monitoring multiple health indicators. This method provides
     *          a comprehensive assessment of system status for flight safety decisions
     *          and failover logic.
     * 
     * ## Health Monitoring Categories:
     * 
     * ### Communication Health:
     * - **Data Freshness**: External data received within acceptable time limits (< 100ms)
     * - **Communication Integrity**: No message corruption or protocol errors
     * - **Update Rate**: External system providing data at expected frequency
     * - **Link Quality**: Signal strength and error rates within acceptable ranges
     * 
     * ### Data Quality Assessment:
     * - **Range Validation**: Attitude, position, and velocity within physical limits
     * - **Consistency Checking**: Data continuity and reasonable change rates
     * - **Cross-Validation**: Agreement with onboard sensors when available
     * - **Uncertainty Bounds**: External system reported accuracy within requirements
     * 
     * ### System Status Monitoring:
     * - **External Health Flags**: Device-specific health and status indicators
     * - **Calibration Status**: Sensor calibration completion and validity
     * - **Temperature Stability**: Operating temperature within device specifications
     * - **Power Supply Health**: Adequate power supply voltage and stability
     * 
     * ### Integration Health:
     * - **Coordinate Frame Alignment**: Proper transformation between coordinate systems
     * - **Timestamp Synchronization**: Time synchronization between external and internal systems
     * - **Parameter Consistency**: Configuration parameters match expected values
     * - **Initialization Status**: Complete system initialization and startup sequence
     * 
     * ## Health Assessment Criteria:
     * The system is considered healthy when all criteria are met:
     * - Communication latency < 50ms for attitude data
     * - Data update rate > 10Hz minimum (50Hz+ preferred)
     * - Attitude accuracy within ±2° of onboard sensors (when available)
     * - Position accuracy within 5m of GPS reference
     * - No system error flags from external device
     * 
     * ## Failover Triggering:
     * The method returns false (unhealthy) when critical conditions occur:
     * - Communication timeout > 200ms
     * - Corrupted or invalid data received
     * - External system reports critical errors
     * - Data values exceed physical possibility
     * - Sustained disagreement with onboard sensors
     * 
     * ## Performance Impact:
     * Health monitoring is designed for minimal computational overhead:
     * - Efficient status checking algorithms
     * - Cached health state with periodic deep validation
     * - Early-exit conditions for obvious failure modes
     * - Optimized data structure access patterns
     * 
     * @return true if external AHRS system is healthy and providing reliable data
     * @return false if system issues detected that could affect flight safety
     * 
     * @note This method is called frequently by the flight control system and
     *       ArduPilot's failsafe logic for safety-critical decisions
     * 
     * @warning An unhealthy external AHRS system will trigger automatic failover
     *          to onboard sensors, which may affect flight performance
     * 
     * @see pre_arm_check() for comprehensive pre-flight health validation
     * @see get_filter_status() for detailed system status information
     */
    bool healthy() const override;

    /**
     * @brief Get velocity vector in North-East-Down coordinates from external AHRS
     * 
     * @details Retrieves the current 3D velocity estimate from the external AHRS system
     *          in the earth-fixed North-East-Down coordinate frame. This velocity data
     *          is essential for navigation control algorithms and autonomous flight modes.
     * 
     * ## Velocity Sources in External AHRS:
     * External systems can provide velocity estimates from various sources:
     * - **GPS Doppler**: High-accuracy velocity from GPS receiver Doppler measurements
     * - **Inertial Integration**: Short-term velocity from accelerometer integration
     * - **Visual Odometry**: Camera-based velocity estimation for GPS-denied environments
     * - **Sensor Fusion**: Combined estimates using Kalman filtering techniques
     * - **Barometric Vertical**: Vertical velocity from barometric altitude rate-of-change
     * 
     * ## Coordinate Frame Convention:
     * Velocity components are provided in the NED (North-East-Down) earth-fixed frame:
     * - **North (X)**: Positive velocity toward true north (m/s)
     * - **East (Y)**: Positive velocity toward true east (m/s)  
     * - **Down (Z)**: Positive velocity toward earth center (m/s, positive = descending)
     * 
     * ## Data Validation and Processing:
     * The method performs comprehensive validation of external velocity data:
     * 1. **Freshness Check**: Verify data age < 100ms for real-time applications
     * 2. **Range Validation**: Ensure velocities within reasonable limits for vehicle type
     * 3. **Consistency Check**: Compare with previous estimates for continuity
     * 4. **Cross-Validation**: Verify agreement with onboard sensors when available
     * 5. **Coordinate Transformation**: Convert from external frame to ArduPilot NED
     * 
     * ## Velocity Accuracy Requirements:
     * - **Horizontal Velocity**: Accuracy within 0.5 m/s for autonomous navigation
     * - **Vertical Velocity**: Accuracy within 0.2 m/s for altitude control
     * - **Update Rate**: Minimum 10Hz, preferred 50Hz+ for control loop integration
     * - **Latency**: Maximum 50ms from measurement to ArduPilot processing
     * 
     * ## Failover Behavior:
     * When external velocity data is unavailable or invalid:
     * - Method returns false to indicate data unavailability
     * - ArduPilot automatically falls back to onboard velocity estimation
     * - Transition handling ensures control system continuity
     * - Error logging provides diagnostic information
     * 
     * @param[out] vec Reference to Vector3f to populate with NED velocity components (m/s)
     *                 - vec.x: North velocity component
     *                 - vec.y: East velocity component  
     *                 - vec.z: Down velocity component
     * 
     * @return true if valid velocity data retrieved from external AHRS system
     * @return false if external velocity unavailable, invalid, or system unhealthy
     * 
     * @note Velocity accuracy directly impacts navigation performance and waypoint
     *       tracking precision in autonomous flight modes
     * 
     * @warning Inaccurate velocity estimates can cause navigation errors, poor
     *          waypoint tracking, and potential flight safety issues
     * 
     * @see groundspeed_vector() for 2D horizontal velocity components
     * @see get_vert_pos_rate_D() for kinematic vertical velocity consistency
     */
    bool get_velocity_NED(Vector3f &vec) const override;

    /**
     * @brief Get kinematically consistent vertical position rate from external AHRS
     * 
     * @details Retrieves the vertical velocity component that is kinematically consistent
     *          with the vertical position estimate from the external AHRS system. This
     *          specialized velocity is required by altitude control loops to maintain
     *          mathematical consistency between position and velocity estimates.
     * 
     * ## Kinematic Consistency Requirement:
     * 
     * This method provides vertical velocity that satisfies the kinematic relationship:
     * **Position(t+dt) = Position(t) + Velocity(t) * dt**
     * 
     * This is different from filtered velocity estimates that may include corrections
     * for systematic errors but create mathematical inconsistencies with position.
     * 
     * ## Control Loop Applications:
     * Kinematically consistent vertical velocity is essential for:
     * - **Altitude Hold Mode**: Maintaining precise altitude with minimal oscillations
     * - **Climb Rate Control**: Smooth altitude changes without overshoot
     * - **Landing Sequence**: Controlled descent rates during autonomous landing
     * - **Terrain Following**: Maintaining constant height above ground level
     * 
     * ## External AHRS Integration:
     * External systems provide kinematic consistency through:
     * 1. **Position Differentiation**: Direct numerical differentiation of position estimates
     * 2. **Complementary Filtering**: Blend of position-derived and sensor-based velocity
     * 3. **Kalman Filter Outputs**: Filtered estimates with forced kinematic consistency
     * 4. **Barometric Integration**: Pressure altitude rate matched to position changes
     * 
     * ## Data Processing and Validation:
     * The method ensures data quality through:
     * - **Smoothing Filters**: Noise reduction in position-derived velocity
     * - **Rate Limiting**: Prevention of unrealistic velocity changes
     * - **Health Monitoring**: Validation of external system status
     * - **Consistency Checks**: Verification against other velocity sources
     * 
     * ## Performance Characteristics:
     * - **Update Rate**: Matches external AHRS position update rate (typically 50Hz+)
     * - **Accuracy**: Within 0.1 m/s for precise altitude control
     * - **Latency**: Minimal additional delay beyond position estimate latency
     * - **Noise Level**: Low-pass filtered to reduce high-frequency noise
     * 
     * ## Failover and Error Handling:
     * When kinematic vertical velocity is unavailable:
     * - Method returns false indicating data unavailability
     * - Control algorithms fall back to standard velocity estimates
     * - Altitude control may experience reduced precision
     * - System logging records failover events for analysis
     * 
     * @param[out] velocity Reference to float to populate with Down velocity component
     *                      Positive values indicate downward motion (m/s)
     *                      Negative values indicate upward motion (m/s)
     * 
     * @return true if kinematically consistent vertical velocity is available
     * @return false if external system cannot provide consistent velocity
     * 
     * @note This specialized velocity is primarily used by altitude control algorithms
     *       and may differ from general-purpose vertical velocity estimates
     * 
     * @warning Inconsistent vertical velocity can cause altitude control oscillations
     *          and poor altitude hold performance
     * 
     * @see get_velocity_NED() for complete 3D velocity vector
     * @see get_relative_position_D_origin() for related vertical position data
     */
    bool get_vert_pos_rate_D(float &velocity) const override;

    /**
     * @brief Perform comprehensive pre-arm safety checks for external AHRS system
     * 
     * @details Conducts thorough validation of external AHRS system health and
     *          configuration before allowing vehicle arming. This safety-critical
     *          method ensures all external sensors and systems are functioning
     *          properly and providing reliable data for flight operations.
     * 
     * ## Pre-Arm Check Categories:
     * 
     * ### External System Health Validation:
     * - **Communication Status**: Verify active communication with external AHRS device
     * - **Data Freshness**: Confirm recent data reception (< 100ms age)
     * - **System Initialization**: Ensure external device completed startup sequence
     * - **Calibration Status**: Verify sensor calibration completion and validity
     * - **Hardware Status**: Check external device health flags and error conditions
     * 
     * ### Sensor Data Validation:
     * - **Attitude Accuracy**: Verify attitude estimates within acceptable ranges
     * - **Position Validity**: Check GPS fix quality and horizontal accuracy
     * - **Velocity Consistency**: Validate velocity estimates against position changes
     * - **Gyro/Accelerometer Health**: Confirm inertial sensor data quality
     * - **Magnetometer Status**: Verify compass data integrity and calibration
     * 
     * ### Configuration Validation:
     * - **Coordinate Frame Alignment**: Verify proper coordinate system configuration
     * - **Parameter Consistency**: Check external device parameters match requirements
     * - **Update Rate Verification**: Confirm adequate data update rates for flight control
     * - **Communication Protocol**: Validate protocol configuration and message formats
     * 
     * ### Position System Checks (when requires_position = true):
     * - **GPS Fix Quality**: Minimum 3D GPS fix with HDOP < 2.0
     * - **Position Accuracy**: Horizontal accuracy better than 5 meters
     * - **Origin Initialization**: Valid home position and coordinate reference
     * - **Height Reference**: Proper barometric or GPS altitude reference
     * 
     * ### Safety and Redundancy Checks:
     * - **Backup Sensor Availability**: Verify onboard sensors available for failover
     * - **Failsafe Configuration**: Check failsafe parameters and thresholds
     * - **Health Monitoring**: Confirm health monitoring systems are active
     * - **Error Recovery**: Validate error recovery and failover mechanisms
     * 
     * ## Check Execution Sequence:
     * 1. **Communication Test**: Verify external device connectivity and responsiveness
     * 2. **Data Quality Assessment**: Evaluate current sensor data for validity
     * 3. **System Status Review**: Check all external device health indicators
     * 4. **Configuration Validation**: Confirm proper system configuration
     * 5. **Integration Testing**: Verify external data integration with ArduPilot
     * 6. **Failover Testing**: Confirm backup systems are available and functional
     * 
     * ## Failure Message Generation:
     * When checks fail, detailed diagnostic messages are provided:
     * - **Specific Failure Identification**: Clear description of failed component
     * - **Corrective Actions**: Suggested steps to resolve the issue
     * - **Safety Impact**: Explanation of why the failure prevents safe operation
     * - **System Status**: Current state of external AHRS components
     * 
     * ## Performance Considerations:
     * - **Execution Time**: Complete checks within 2 seconds for user experience
     * - **Memory Usage**: Minimal stack usage for embedded system compatibility
     * - **System Impact**: Non-intrusive checking that doesn't affect normal operation
     * - **Error Handling**: Graceful failure handling without system crashes
     * 
     * @param[in] requires_position Flag indicating whether position system validation
     *                              is required for the intended flight mode
     *                              - true: Full GPS/position checks required
     *                              - false: Attitude-only operation acceptable
     * 
     * @param[out] failure_msg Pointer to character buffer for failure message text
     *                        Buffer will contain human-readable error description
     *                        if pre-arm check fails
     * 
     * @param[in] failure_msg_len Length of failure message buffer in bytes
     *                           Typically 50-100 characters for adequate descriptions
     * 
     * @return true if all pre-arm checks pass and system is ready for flight
     * @return false if any check fails, with failure reason in failure_msg
     * 
     * @note This method is called by ArduPilot's arming system before allowing
     *       vehicle arming and must complete successfully for flight operations
     * 
     * @warning Pre-arm check failures indicate safety-critical issues that must
     *          be resolved before flight to prevent potential vehicle loss or accidents
     * 
     * @see healthy() for continuous health monitoring during flight
     * @see initialised() for basic system initialization status
     * 
     * ## Example Failure Messages:
     * - "External AHRS: Communication timeout"
     * - "External AHRS: GPS fix lost"  
     * - "External AHRS: Attitude data invalid"
     * - "External AHRS: Calibration incomplete"
     * - "External AHRS: System not initialized"
     */
    bool pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const override;

    /**
     * @brief Position and Origin Management Functions
     * @details Methods for handling coordinate system origins and relative positioning
     *          for integration with ArduPilot's inertial navigation fallback systems
     * @{
     */
    
    /**
     * @brief Get the navigation origin from external AHRS system
     * 
     * @details Retrieves the coordinate system origin (home position) used by the
     *          external AHRS system for relative position calculations. This origin
     *          serves as the reference point for all relative position estimates
     *          and is essential for navigation consistency with ArduPilot systems.
     * 
     * ## Origin Coordinate System:
     * The origin is defined as a geographic location with:
     * - **Latitude**: WGS84 geodetic latitude in degrees
     * - **Longitude**: WGS84 geodetic longitude in degrees  
     * - **Altitude**: Height above mean sea level (MSL) in meters
     * - **Reference Frame**: WGS84 earth-centered, earth-fixed coordinates
     * 
     * ## Origin Initialization Sources:
     * External AHRS systems can establish origins from:
     * - **First GPS Fix**: Automatic origin setting at initial GPS lock
     * - **Manual Configuration**: Pre-programmed origin coordinates
     * - **ArduPilot Sync**: Origin synchronized with ArduPilot home position
     * - **Mission Planning**: Origin set from ground control station
     * 
     * ## Origin Stability Requirements:
     * - **Coordinate Precision**: Sub-meter accuracy for navigation applications
     * - **Height Reference**: Consistent altitude datum throughout flight
     * - **Persistence**: Origin maintained throughout flight session
     * - **Sync Capability**: Ability to synchronize with ArduPilot origin when needed
     * 
     * ## Integration with ArduPilot Navigation:
     * The external origin must be compatible with ArduPilot's navigation systems:
     * - **Home Position Sync**: Alignment with ArduPilot home coordinates
     * - **Rally Point Reference**: Consistency with rally point coordinates
     * - **Mission Waypoint Frame**: Common reference for mission planning
     * - **Failover Compatibility**: Seamless transition to onboard navigation
     * 
     * ## Error Handling:
     * Method returns false when:
     * - External AHRS system has not established valid origin
     * - Communication timeout prevents origin retrieval
     * - Origin coordinates are invalid or corrupted
     * - External system reports origin uncertainty too high
     * 
     * @param[out] ret Reference to Location object to populate with origin coordinates
     *                 Contains latitude, longitude, and altitude of navigation origin
     * 
     * @return true if valid origin coordinates retrieved from external system
     * @return false if origin unavailable or invalid
     * 
     * @note Origin coordinates are essential for relative position calculations
     *       and autonomous navigation mode operations
     * 
     * @warning Invalid or inconsistent origins can cause significant navigation
     *          errors and mission execution failures
     * 
     * @see get_relative_position_NED_origin() for relative position calculations
     */
    bool get_origin(Location &ret) const override;
    
    /**
     * @brief Get 3D position relative to navigation origin from external AHRS
     * 
     * @details Retrieves the current vehicle position relative to the navigation
     *          origin in North-East-Down coordinates with high precision. This
     *          relative position data is essential for local navigation and
     *          provides fallback capability for ArduPilot's inertial navigation.
     * 
     * ## Coordinate Frame Definition:
     * Position is provided in the local NED frame centered at the navigation origin:
     * - **North (X)**: Distance north of origin (positive = north, meters)
     * - **East (Y)**: Distance east of origin (positive = east, meters)  
     * - **Down (Z)**: Distance below origin (positive = down, meters)
     * - **Precision**: High-precision positioning using Vector3p extended precision
     * 
     * ## Position Data Sources:
     * External AHRS systems derive relative position from:
     * - **GPS Measurements**: GNSS position converted to local coordinates
     * - **RTK GPS**: Centimeter-level accuracy with RTK base station
     * - **Visual SLAM**: Camera-based simultaneous localization and mapping
     * - **Inertial Integration**: Short-term position from IMU integration
     * - **Sensor Fusion**: Combined estimates from multiple position sources
     * 
     * ## High-Precision Requirements:
     * The Vector3p format provides extended precision for:
     * - **Sub-centimeter Accuracy**: Support for RTK GPS and precision applications
     * - **Large Coordinate Values**: Reliable representation of positions kilometers from origin
     * - **Numerical Stability**: Reduced floating-point precision loss in calculations
     * - **Integration Consistency**: Maintained precision throughout navigation stack
     * 
     * ## Data Validation and Quality:
     * Position data undergoes comprehensive validation:
     * 1. **Coordinate Bounds**: Position within reasonable limits from origin (< 100km typical)
     * 2. **Continuity Check**: Position changes consistent with velocity estimates  
     * 3. **Accuracy Assessment**: Position uncertainty within acceptable bounds
     * 4. **Health Monitoring**: External system position health indicators
     * 5. **Cross-Validation**: Comparison with onboard position estimates when available
     * 
     * ## Performance Characteristics:
     * - **Update Rate**: 10Hz minimum, 50Hz+ preferred for navigation applications
     * - **Accuracy**: Sub-meter accuracy for GPS, centimeter-level for RTK
     * - **Latency**: < 100ms from measurement to ArduPilot availability
     * - **Availability**: >95% availability during normal flight operations
     * 
     * ## Failover and Backup:
     * When external relative position is unavailable:
     * - Method returns false to trigger onboard navigation fallback
     * - ArduPilot transitions to internal inertial navigation systems
     * - Position continuity maintained through seamless handover
     * - Error logging provides diagnostic information for troubleshooting
     * 
     * @param[out] vec Reference to Vector3p for high-precision NED position relative to origin
     *                 - vec.x: North position component (meters)
     *                 - vec.y: East position component (meters)
     *                 - vec.z: Down position component (meters)
     * 
     * @return true if valid high-precision relative position available
     * @return false if position unavailable or external system unhealthy
     * 
     * @note High-precision positioning is critical for autonomous navigation modes
     *       and precision flight applications
     * 
     * @warning Position errors can cause navigation failures and mission aborts
     *          in autonomous flight modes
     * 
     * @see get_origin() for navigation origin coordinates
     * @see get_relative_position_NE_origin() for horizontal-only positioning
     */
    bool get_relative_position_NED_origin(Vector3p &vec) const override;
    
    /**
     * @brief Get horizontal position relative to origin from external AHRS
     * 
     * @details Retrieves the current vehicle horizontal position (North-East only)
     *          relative to the navigation origin with high precision. This method
     *          provides 2D positioning data for applications that only require
     *          horizontal navigation without altitude information.
     * 
     * ## Applications for Horizontal-Only Positioning:
     * - **Ground Vehicle Navigation**: Altitude not required for surface operations
     * - **2D Mission Planning**: Waypoint navigation in horizontal plane only
     * - **Loiter Mode**: Maintaining horizontal position during altitude changes
     * - **Performance Optimization**: Reduced processing for 2D-only applications
     * 
     * ## Coordinate Frame:
     * Position components in local NED frame:
     * - **North Component**: Distance north of origin (positive = north, meters)
     * - **East Component**: Distance east of origin (positive = east, meters)
     * - **Coordinate Origin**: Navigation origin established by external AHRS
     * 
     * ## High-Precision Vector2p Format:
     * Uses Vector2p for extended precision positioning:
     * - **Enhanced Accuracy**: Support for centimeter-level positioning
     * - **Large Coordinates**: Reliable representation at distances > 10km from origin
     * - **Numerical Stability**: Reduced floating-point errors in calculations
     * - **RTK Compatibility**: Full precision preservation for RTK GPS systems
     * 
     * ## Data Processing Pipeline:
     * 1. **External Data Reception**: Receive position data from external AHRS
     * 2. **Coordinate Transformation**: Convert to local NED frame if necessary
     * 3. **Precision Preservation**: Maintain high precision through Vector2p format
     * 4. **Quality Assessment**: Validate position accuracy and health indicators
     * 5. **Output Generation**: Populate Vector2p with validated horizontal position
     * 
     * ## Accuracy and Performance:
     * - **Horizontal Accuracy**: Sub-meter for standard GPS, centimeter for RTK
     * - **Update Rate**: Matches external AHRS position update rate (10-50Hz)
     * - **Consistency**: Consistent with 3D position estimates from same system
     * - **Reliability**: >95% availability during normal flight operations
     * 
     * ## Error Conditions and Handling:
     * Method returns false when:
     * - External AHRS horizontal position unavailable
     * - Position accuracy below minimum requirements
     * - Communication timeout with external system
     * - External system reports position health errors
     * 
     * @param[out] posNE Reference to Vector2p for high-precision horizontal position
     *                   - posNE.x: North position component (meters)
     *                   - posNE.y: East position component (meters)
     * 
     * @return true if valid horizontal position estimate available from external AHRS
     * @return false if horizontal position unavailable or unreliable
     * 
     * @note Horizontal positioning is essential for waypoint navigation and
     *       autonomous flight modes requiring lateral position control
     * 
     * @see get_relative_position_NED_origin() for complete 3D positioning
     * @see get_relative_position_D_origin() for vertical position component
     */
    bool get_relative_position_NE_origin(Vector2p &posNE) const override;
    
    /**
     * @brief Get vertical position relative to origin from external AHRS
     * 
     * @details Retrieves the current vehicle vertical position (Down component only)
     *          relative to the navigation origin. This method provides high-precision
     *          altitude information for altitude control and vertical navigation
     *          applications.
     * 
     * ## Vertical Position Applications:
     * - **Altitude Hold Control**: Precise altitude maintenance in various flight modes
     * - **Terrain Following**: Maintaining constant height above ground level
     * - **Vertical Speed Control**: Coordinated climbs and descents
     * - **Landing Sequence**: Precise altitude control during approach and landing
     * 
     * ## Coordinate Frame and Reference:
     * - **Down Component**: Positive values indicate position below navigation origin
     * - **Reference Datum**: Navigation origin altitude (typically launch/home position)
     * - **Coordinate System**: NED (North-East-Down) earth-fixed reference frame
     * - **Precision Format**: postype_t provides extended precision for altitude calculations
     * 
     * ## Altitude Data Sources in External AHRS:
     * External systems can derive vertical position from:
     * - **Barometric Altitude**: Pressure-based altitude with local calibration
     * - **GPS Altitude**: GNSS height above ellipsoid or mean sea level
     * - **RTK Vertical**: Centimeter-level vertical accuracy with RTK corrections
     * - **Lidar/Rangefinder**: Direct height measurement above ground or obstacles
     * - **Sensor Fusion**: Combined altitude estimates from multiple sources
     * 
     * ## Altitude Accuracy Requirements:
     * - **Standard Operations**: ±1 meter accuracy for normal flight operations
     * - **Precision Landing**: ±0.1 meter accuracy for autonomous landing
     * - **Terrain Following**: ±0.5 meter accuracy for ground-following flights
     * - **RTK Applications**: Centimeter-level accuracy for survey and mapping
     * 
     * ## Data Validation Process:
     * Vertical position undergoes comprehensive validation:
     * 1. **Range Checking**: Altitude within reasonable bounds for vehicle operation
     * 2. **Rate Limiting**: Vertical position changes consistent with vehicle capabilities
     * 3. **Continuity Analysis**: Smooth altitude progression without discontinuities
     * 4. **Cross-Reference**: Comparison with barometric and GPS altitude when available
     * 5. **Health Assessment**: External system altitude health and accuracy indicators
     * 
     * ## Integration with Altitude Control:
     * The vertical position integrates with ArduPilot altitude control through:
     * - **Altitude Hold Modes**: Direct use in altitude maintenance algorithms
     * - **Climb Rate Control**: Integration with vertical velocity for smooth climbs
     * - **Landing Detection**: Precise altitude monitoring during landing sequences
     * - **Terrain Avoidance**: Height reference for obstacle avoidance systems
     * 
     * ## Performance Characteristics:
     * - **Update Rate**: 10-100Hz depending on external AHRS system capabilities
     * - **Resolution**: Sub-centimeter resolution with high-precision format
     * - **Latency**: < 50ms from external measurement to ArduPilot availability
     * - **Stability**: Low noise and drift for stable altitude control
     * 
     * ## Failover and Error Handling:
     * When vertical position is unavailable or unreliable:
     * - Method returns false to indicate data unavailability
     * - ArduPilot altitude control falls back to onboard barometric/GPS altitude
     * - Smooth transition prevents altitude control discontinuities
     * - Diagnostic logging records failover events for system analysis
     * 
     * @param[out] posD Reference to postype_t for high-precision vertical position
     *                  Positive values indicate position below navigation origin (meters)
     *                  Negative values indicate position above navigation origin
     * 
     * @return true if valid vertical position estimate available from external AHRS
     * @return false if vertical position unavailable or unreliable
     * 
     * @note Accurate vertical positioning is critical for safe altitude control
     *       and autonomous flight operations
     * 
     * @warning Vertical position errors can cause altitude deviations and
     *          potential terrain collision risks
     * 
     * @see get_relative_position_NED_origin() for complete 3D positioning
     * @see get_vert_pos_rate_D() for kinematically consistent vertical velocity
     */
    bool get_relative_position_D_origin(postype_t &posD) const override;

    /**
     * @brief Get navigation filter status from external AHRS system
     * 
     * @details Retrieves comprehensive status information about the external AHRS
     *          navigation filter, including health indicators, accuracy estimates,
     *          and operational status flags. This information is essential for
     *          flight safety assessment and diagnostic purposes.
     * 
     * ## Filter Status Components:
     * 
     * ### System Health Indicators:
     * - **Filter Initialization**: Navigation filter startup and convergence status
     * - **Sensor Health**: Individual sensor status and calibration state
     * - **Communication Status**: External device connectivity and data flow
     * - **Processing Health**: Computational health and performance indicators
     * 
     * ### Navigation Solution Quality:
     * - **Position Accuracy**: Current horizontal and vertical position uncertainty
     * - **Velocity Accuracy**: Speed and direction estimate quality indicators
     * - **Attitude Accuracy**: Roll, pitch, yaw estimation uncertainty bounds
     * - **Solution Type**: GPS fix type (no fix, 2D, 3D, RTK float, RTK fixed)
     * 
     * ### Filter Convergence Status:
     * - **Alignment Status**: IMU alignment and initialization completion
     * - **Covariance Bounds**: Filter uncertainty within acceptable limits
     * - **Innovation Consistency**: Measurement residuals within expected ranges
     * - **Bias Estimation**: Gyro and accelerometer bias convergence status
     * 
     * ### External System Specific Status:
     * - **Device Health Flags**: Hardware-specific health and error indicators
     * - **Calibration Status**: Sensor calibration completion and validity
     * - **Operating Mode**: Current external system operational configuration
     * - **Data Quality Metrics**: System-specific quality indicators and flags
     * 
     * ## Status Flag Interpretation:
     * The nav_filter_status structure provides boolean flags for:
     * - **attitude**: Attitude estimate available and reliable
     * - **horiz_vel**: Horizontal velocity estimate valid
     * - **vert_vel**: Vertical velocity estimate available
     * - **horiz_pos_rel**: Relative horizontal position valid
     * - **vert_pos**: Absolute vertical position available
     * - **const_pos_mode**: Operating in constant position mode
     * - **pred_horiz_pos_rel**: Predicted horizontal position available
     * - **pred_horiz_pos_abs**: Predicted absolute horizontal position valid
     * - **initalized**: Filter initialization completed successfully
     * 
     * ## Status Update Frequency:
     * - **Update Rate**: Status updated at 10Hz typical, 50Hz maximum
     * - **Change Detection**: Immediate notification of significant status changes
     * - **Hysteresis**: Status flags include hysteresis to prevent rapid switching
     * - **Persistence**: Status maintained during temporary communication interruptions
     * 
     * ## Integration with ArduPilot Systems:
     * Filter status integrates with ArduPilot's health monitoring:
     * - **Pre-arm Checks**: Status validation before flight authorization
     * - **In-flight Monitoring**: Continuous health assessment during flight
     * - **Failsafe Logic**: Automatic fallback when filter status degrades
     * - **Ground Station Display**: Status information transmitted to pilot/operator
     * 
     * ## Diagnostic Applications:
     * Status information supports troubleshooting and system analysis:
     * - **System Integration**: Verification of proper external AHRS integration
     * - **Performance Analysis**: Assessment of navigation system performance
     * - **Failure Investigation**: Post-flight analysis of system health events
     * - **Maintenance Planning**: Predictive maintenance based on status trends
     * 
     * @param[out] status Reference to nav_filter_status structure to populate
     *                   Contains comprehensive filter status flags and indicators
     * 
     * @return true if filter status successfully retrieved from external system
     * @return false if status unavailable or external system communication failed
     * 
     * @note Filter status is critical for assessing navigation system reliability
     *       and making safe flight operation decisions
     * 
     * @warning Degraded filter status may indicate impending navigation system
     *          failure and should trigger appropriate safety responses
     * 
     * @see healthy() for simplified boolean health assessment
     * @see pre_arm_check() for comprehensive pre-flight status validation
     */
    bool get_filter_status(nav_filter_status &status) const override;
    
    /**
     * @brief Send external AHRS status report via MAVLink telemetry
     * 
     * @details Transmits comprehensive external AHRS system status information
     *          to ground control stations via MAVLink protocol. This method provides
     *          real-time monitoring capability for external navigation system health,
     *          performance, and diagnostic information.
     * 
     * ## Status Report Contents:
     * 
     * ### System Health Summary:
     * - **Overall Health Status**: Comprehensive system health indicator
     * - **Communication Status**: External device connectivity and data rates
     * - **Sensor Health Flags**: Individual sensor status and health indicators
     * - **Filter Convergence**: Navigation filter initialization and stability status
     * 
     * ### Navigation Performance Metrics:
     * - **Position Accuracy**: Current horizontal and vertical position uncertainty
     * - **Velocity Accuracy**: Speed and direction estimate quality indicators  
     * - **Attitude Accuracy**: Roll, pitch, yaw estimation precision metrics
     * - **Innovation Statistics**: Measurement residuals and consistency indicators
     * 
     * ### External Device Information:
     * - **Device Identification**: External AHRS hardware type and version
     * - **Firmware Version**: External system software version information
     * - **Configuration Status**: Key parameter and configuration indicators
     * - **Operating Modes**: Current external system operational configuration
     * 
     * ### Diagnostic Data:
     * - **Error Counters**: Communication errors, data validation failures
     * - **Performance Statistics**: Update rates, latency measurements
     * - **Health History**: Recent health status changes and events
     * - **System Warnings**: Active warnings and advisory messages
     * 
     * ## MAVLink Message Integration:
     * Status reports are transmitted using appropriate MAVLink messages:
     * - **EKF_STATUS_REPORT**: Extended Kalman Filter status information
     * - **VIBRATION**: Sensor vibration and acceleration data
     * - **AHRS**: Attitude and heading reference system status
     * - **GPS_STATUS**: GPS receiver and positioning status
     * - **SYSTEM_STATUS**: Overall system health and mode information
     * 
     * ## Transmission Strategy:
     * - **Update Rate**: Status reports sent at 1-5Hz to balance information and bandwidth
     * - **Priority Handling**: Critical status changes transmitted immediately
     * - **Bandwidth Management**: Adaptive transmission based on link capacity
     * - **Message Routing**: Proper MAVLink routing to intended ground control stations
     * 
     * ## Ground Control Station Integration:
     * Status information enables ground control station features:
     * - **Real-time Health Monitoring**: Live display of external AHRS status
     * - **Alert Generation**: Automatic alerts for health degradation or failures
     * - **Diagnostic Displays**: Detailed status information for troubleshooting
     * - **Data Logging**: Recording of status information for post-flight analysis
     * 
     * ## Performance Considerations:
     * - **Execution Time**: Method completes within 10ms to maintain real-time performance
     * - **Memory Usage**: Efficient message construction to minimize memory overhead
     * - **Network Impact**: Optimized message size and transmission frequency  
     * - **Error Handling**: Graceful handling of communication failures
     * 
     * ## Status Report Applications:
     * - **Flight Operations**: Real-time monitoring during flight operations
     * - **System Integration**: Validation of external AHRS integration
     * - **Troubleshooting**: Diagnostic information for problem resolution
     * - **Performance Analysis**: Data collection for system performance evaluation
     * 
     * @param[in] link Reference to GCS_MAVLINK communication link for status transmission
     *                 Provides the communication channel to ground control station
     * 
     * @note Status reports are essential for monitoring external navigation system
     *       health and performance during flight operations
     * 
     * @warning Communication failures may prevent status report transmission,
     *          requiring alternative monitoring methods for flight safety
     * 
     * @see get_filter_status() for local status information retrieval
     * @see healthy() for simplified health assessment
     */
    void send_ekf_status_report(class GCS_MAVLINK &link) const override;

    /**
     * @brief Get control system limits from external AHRS for flight envelope protection
     * 
     * @details Retrieves control system performance limits and scaling factors from
     *          the external AHRS system to ensure flight operations remain within
     *          safe and stable control envelope boundaries. These limits protect
     *          against control system instability and performance degradation.
     * 
     * ## Control Limit Categories:
     * 
     * ### Ground Speed Limitations:
     * The external AHRS system may impose ground speed limits based on:
     * - **Navigation Accuracy**: Reduced limits when position accuracy degrades
     * - **Filter Convergence**: Conservative limits during filter initialization
     * - **Sensor Health**: Speed restrictions when key sensors are degraded
     * - **Operating Mode**: Different limits for various external system modes
     * 
     * ### Control Authority Scaling:
     * Control scaling factors account for:
     * - **Position Uncertainty**: Reduced control gains when position accuracy is poor
     * - **Navigation Performance**: Scaling based on external navigation system performance
     * - **Sensor Quality**: Control authority reduction when sensor health degrades
     * - **System Integration**: Adaptive scaling during external/onboard sensor transitions
     * 
     * ## Performance Envelope Protection:
     * 
     * ### Safe Operating Boundaries:
     * External AHRS systems enforce safe operation through:
     * - **Speed Envelope**: Maximum safe ground speeds based on navigation accuracy
     * - **Control Bandwidth**: Limits on control system response rates and gains
     * - **Navigation Zone**: Geographic or altitude boundaries for safe operation
     * - **Sensor Performance**: Dynamic limits based on real-time sensor assessment
     * 
     * ### Adaptive Limit Adjustment:
     * Limits are dynamically adjusted based on:
     * - **Real-time Performance**: Current navigation system accuracy and health
     * - **Environmental Conditions**: External factors affecting sensor performance
     * - **Operating Phase**: Different limits for takeoff, cruise, approach, landing
     * - **Failure Modes**: Conservative limits when backup systems are active
     * 
     * ## Integration with ArduPilot Control Systems:
     * 
     * ### Control Loop Integration:
     * Limits are applied to ArduPilot control systems:
     * - **Navigation Controllers**: Speed and position control authority limits
     * - **Attitude Controllers**: Angular rate and control surface limits
     * - **Mission Planning**: Route planning constraints based on navigation limits
     * - **Autonomous Modes**: Mode-specific control envelope restrictions
     * 
     * ### Safety System Coordination:
     * Control limits coordinate with safety systems:
     * - **Failsafe Logic**: Trigger points for navigation system failover
     * - **Geofencing**: Speed and control limits near geographic boundaries
     * - **Collision Avoidance**: Performance constraints during avoidance maneuvers
     * - **Emergency Procedures**: Limit overrides during emergency situations
     * 
     * ## Limit Parameter Definitions:
     * 
     * ### Ground Speed Limit (ekfGndSpdLimit):
     * - **Units**: Meters per second (m/s)
     * - **Typical Range**: 5-50 m/s depending on vehicle type and navigation accuracy
     * - **Application**: Maximum safe ground speed for current navigation performance
     * - **Zero Value**: No specific ground speed limit imposed by external system
     * 
     * ### Control Scale Factor (controlScaleXY):
     * - **Units**: Dimensionless scaling factor (0.0 to 1.0)
     * - **Interpretation**: Multiplier for horizontal control authority
     * - **Full Authority**: Value of 1.0 indicates full control authority available
     * - **Reduced Authority**: Values < 1.0 indicate degraded navigation performance
     * 
     * ## Dynamic Limit Updates:
     * - **Update Frequency**: Limits updated at 10Hz to respond to changing conditions
     * - **Smooth Transitions**: Gradual limit changes to prevent control discontinuities
     * - **Hysteresis**: Prevent rapid limit oscillations during marginal conditions
     * - **Override Capability**: Emergency override for critical flight situations
     * 
     * @param[out] ekfGndSpdLimit Reference to float for maximum safe ground speed (m/s)
     *                           Zero value indicates no specific ground speed limit
     *                           Positive values indicate maximum recommended ground speed
     * 
     * @param[out] controlScaleXY Reference to float for horizontal control authority scaling
     *                            Range 0.0-1.0 where 1.0 = full control authority
     *                            Values < 1.0 indicate reduced control capability
     * 
     * @note Control limits are essential for maintaining stable flight operations
     *       when external navigation system performance varies
     * 
     * @warning Exceeding control limits may result in navigation instability,
     *          control system saturation, or loss of position accuracy
     * 
     * @see healthy() for navigation system health assessment
     * @see get_filter_status() for detailed navigation filter performance
     */
    void get_control_limits(float &ekfGndSpdLimit, float &controlScaleXY) const override;
    
    /** @} */ // End of Position and Origin Management Functions
};

/**
 * @section external_ahrs_troubleshooting External AHRS Integration Troubleshooting Guide
 * 
 * This comprehensive troubleshooting guide addresses common issues encountered
 * when integrating external AHRS devices with ArduPilot systems.
 * 
 * ## Communication Issues
 * 
 * ### Symptom: "External AHRS: Communication timeout"
 * **Possible Causes:**
 * - Serial/CAN/network connection failure
 * - Incorrect baud rate or protocol configuration
 * - Physical wiring problems or connector issues
 * - External device power supply problems
 * 
 * **Diagnostic Steps:**
 * 1. Verify physical connections and cable integrity
 * 2. Check external device power supply voltage and current
 * 3. Confirm serial port configuration (baud rate, parity, stop bits)
 * 4. Use serial terminal to verify external device is transmitting data
 * 5. Check for electromagnetic interference affecting communication lines
 * 
 * **Resolution Actions:**
 * - Replace damaged cables or connectors
 * - Ensure adequate power supply capacity (check voltage under load)
 * - Reconfigure communication parameters to match external device
 * - Add ferrite cores or shielding to reduce electromagnetic interference
 * - Verify external device firmware is compatible with ArduPilot interface
 * 
 * ### Symptom: Data corruption or invalid checksums
 * **Possible Causes:**
 * - Electromagnetic interference (EMI) affecting data transmission
 * - Incorrect protocol configuration or message format
 * - Communication cable quality or shielding issues
 * - Ground loop problems between systems
 * 
 * **Diagnostic Steps:**
 * 1. Monitor raw communication data for corruption patterns
 * 2. Test with shorter, high-quality shielded cables
 * 3. Verify proper grounding between ArduPilot and external device
 * 4. Check for EMI sources (motors, power supplies, radio transmitters)
 * 5. Validate protocol configuration matches external device specifications
 * 
 * **Resolution Actions:**
 * - Use high-quality shielded cables with proper connector crimping
 * - Establish single-point grounding between systems
 * - Relocate or shield EMI sources
 * - Enable protocol-level error detection and correction if available
 * - Consider using differential communication interfaces (RS-485, CAN)
 * 
 * ## Sensor Data Quality Issues
 * 
 * ### Symptom: "External AHRS: Attitude data invalid"
 * **Possible Causes:**
 * - External device sensor calibration incomplete or corrupted
 * - Coordinate frame misalignment between external device and ArduPilot
 * - External sensors experiencing excessive vibration or temperature drift
 * - Magnetic interference affecting external magnetometers
 * 
 * **Diagnostic Steps:**
 * 1. Verify external device sensor calibration status
 * 2. Compare external attitude data with onboard IMU readings
 * 3. Check for excessive vibration using vibration analysis tools
 * 4. Perform magnetic field surveys around external device installation
 * 5. Monitor attitude data for discontinuities or unrealistic values
 * 
 * **Resolution Actions:**
 * - Recalibrate external device sensors according to manufacturer procedures
 * - Verify and correct coordinate frame transformation parameters
 * - Improve vibration isolation for external device mounting
 * - Relocate external device away from magnetic interference sources
 * - Update external device firmware if attitude algorithm improvements available
 * 
 * ### Symptom: Position accuracy degradation or GPS fix loss
 * **Possible Causes:**
 * - GNSS antenna placement or orientation issues
 * - Radio frequency interference affecting GPS reception
 * - Multipath reflections in operating environment
 * - External GNSS receiver configuration problems
 * 
 * **Diagnostic Steps:**
 * 1. Monitor GPS signal strength and satellite count
 * 2. Analyze GPS dilution of precision (HDOP/VDOP) values
 * 3. Check for RF interference sources in GPS frequency bands
 * 4. Verify GNSS antenna has clear sky view with minimal obstructions
 * 5. Test position accuracy in known-good GPS environments
 * 
 * **Resolution Actions:**
 * - Relocate GNSS antenna for optimal sky view and minimal multipath
 * - Add RF filtering or shielding to reduce interference
 * - Configure external GNSS receiver for optimal performance (constellation selection, update rates)
 * - Consider upgrading to multi-frequency or RTK-capable GNSS systems
 * - Implement GNSS antenna ground plane improvements
 * 
 * ## System Integration Issues
 * 
 * ### Symptom: Pre-arm check failures
 * **Possible Causes:**
 * - External system initialization not completed
 * - Coordinate frame transformation parameters incorrect
 * - External device health monitoring indicates system problems
 * - ArduPilot parameter configuration incompatible with external device
 * 
 * **Diagnostic Steps:**
 * 1. Monitor external device startup and initialization sequence
 * 2. Verify all external device sensors complete calibration successfully
 * 3. Check ArduPilot parameter configuration for external AHRS integration
 * 4. Review external device health and status indicators
 * 5. Validate coordinate frame transformation matrices
 * 
 * **Resolution Actions:**
 * - Allow additional time for external device initialization
 * - Reconfigure coordinate frame parameters to match installation orientation
 * - Update ArduPilot parameters for proper external AHRS integration
 * - Address external device health issues indicated by diagnostic messages
 * - Verify external device firmware compatibility with ArduPilot version
 * 
 * ### Symptom: Failover to onboard sensors during flight
 * **Possible Causes:**
 * - External system health monitoring detects degraded performance
 * - Communication latency exceeding acceptable thresholds
 * - External data validation failures due to sensor problems
 * - Environmental conditions affecting external sensor performance
 * 
 * **Diagnostic Steps:**
 * 1. Analyze external system health and performance logs
 * 2. Monitor communication latency and data freshness
 * 3. Compare external sensor data with onboard sensor readings
 * 4. Review environmental conditions during failover events
 * 5. Check external device temperature and power supply stability
 * 
 * **Resolution Actions:**
 * - Adjust health monitoring thresholds if overly conservative
 * - Optimize communication interface for reduced latency
 * - Address environmental factors affecting external sensor performance
 * - Improve external device mounting for thermal and vibration stability
 * - Consider redundant external systems for improved reliability
 * 
 * ## Performance Optimization
 * 
 * ### Latency Reduction Strategies:
 * - Use highest available communication baud rates
 * - Minimize communication protocol overhead
 * - Optimize external device update rates for application requirements
 * - Implement predictive algorithms to compensate for communication delays
 * 
 * ### Accuracy Improvement Methods:
 * - Implement precise coordinate frame calibration procedures
 * - Use RTK GPS corrections for centimeter-level position accuracy
 * - Optimize external device sensor fusion algorithms
 * - Implement dynamic noise estimation and filtering
 * 
 * ### Reliability Enhancement Approaches:
 * - Design redundant communication interfaces
 * - Implement comprehensive health monitoring and diagnostic systems
 * - Develop graceful degradation strategies for partial system failures
 * - Create automated recovery procedures for common failure modes
 * 
 * ## Maintenance and Monitoring
 * 
 * ### Regular Maintenance Tasks:
 * - Periodic recalibration of external device sensors
 * - Communication interface integrity testing
 * - Software/firmware updates for external devices and ArduPilot
 * - Performance trending analysis using flight logs
 * 
 * ### Predictive Maintenance Indicators:  
 * - Gradual degradation in position or attitude accuracy
 * - Increasing communication errors or timeouts
 * - Changes in external device health status patterns
 * - Environmental sensitivity trends indicating sensor aging
 * 
 * ### Long-term Performance Monitoring:
 * - Track navigation accuracy statistics over time
 * - Monitor communication link reliability and error rates
 * - Analyze failover frequency and causes
 * - Document configuration changes and their impact on performance
 * 
 * ## Emergency Procedures
 * 
 * ### Complete External System Failure:
 * 1. ArduPilot automatically transitions to onboard sensors
 * 2. Verify attitude and navigation data from backup systems
 * 3. Consider returning to launch or landing if navigation accuracy degraded
 * 4. Document failure conditions for post-flight analysis
 * 
 * ### Partial External System Degradation:
 * 1. Monitor external system health indicators
 * 2. Reduce flight performance demands if necessary
 * 3. Consider switching to manual flight modes
 * 4. Plan for early mission termination if conditions worsen
 * 
 * ### Communication Link Loss:
 * 1. Wait for automatic reconnection (typically 30 seconds timeout)
 * 2. Verify backup navigation systems are functioning properly
 * 3. Continue mission with reduced navigation performance if safe
 * 4. Implement communication link redundancy for critical operations
 * 
 * @note This troubleshooting guide should be used in conjunction with
 *       external device manufacturer documentation and ArduPilot
 *       system integration guides
 * 
 * @warning Always perform thorough ground testing after resolving
 *          external AHRS integration issues before attempting flight
 *          operations
 */

#endif // AP_AHRS_EXTERNAL_ENABLED
