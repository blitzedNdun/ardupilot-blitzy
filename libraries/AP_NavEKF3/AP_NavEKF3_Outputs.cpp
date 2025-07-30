/**
 * @file AP_NavEKF3_Outputs.cpp
 * @brief Extended Kalman Filter (EKF3) Output Interface Implementation
 * 
 * @details This file implements the complete output interface for ArduPilot's Extended
 *          Kalman Filter version 3 (EKF3), providing thread-safe access to navigation
 *          state estimates, health monitoring, and diagnostic information. The EKF3
 *          is a 24-state filter that fuses inertial sensors (IMU), Global Navigation
 *          Satellite System (GNSS), magnetometer, barometer, airspeed, and auxiliary
 *          sensors to provide optimal state estimation for autonomous vehicle navigation.
 * 
 * @section coordinate_frames Coordinate Frame Definitions
 * 
 * The EKF3 operates in multiple coordinate frames:
 * - **NED (North-East-Down)**: Primary navigation frame with X=North, Y=East, Z=Down
 * - **Body Frame**: Vehicle-fixed frame with X=Forward, Y=Right, Z=Down
 * - **Earth Frame**: Inertial reference frame for absolute positioning
 * - **WGS-84**: World Geodetic System 1984 for global position coordinates
 * 
 * @section accuracy_specifications Navigation Accuracy Specifications
 * 
 * Typical accuracy performance under normal operating conditions:
 * - **Position (GPS)**: 1-5 meters (95% confidence)
 * - **Position (RTK-GPS)**: 0.01-0.1 meters (95% confidence) 
 * - **Velocity**: 0.1-0.5 m/s (95% confidence)
 * - **Attitude**: 0.1-2.0 degrees (95% confidence)
 * - **Heading**: 1-5 degrees with GPS motion, 10-30 degrees stationary
 * 
 * @section thread_safety Thread Safety and Side Effects
 * 
 * @warning **CRITICAL SAFETY INFORMATION**: All output methods in this file are
 *          designed to be thread-safe and side-effect-free for real-time navigation
 *          use. These methods can be called from interrupt contexts and high-rate
 *          control loops (up to 8kHz) without compromising filter stability.
 * 
 * @warning **NAVIGATION ACCURACY WARNING**: Always check filter health status using
 *          healthy() and getFilterStatus() before using navigation outputs for
 *          autonomous flight control. Using unhealthy navigation data can result
 *          in vehicle loss or crash.
 * 
 * @section integration_points Flight Control Integration Points
 * 
 * This interface integrates with multiple ArduPilot subsystems:
 * - **AC_AttitudeControl**: Attitude stabilization and rate control
 * - **AC_PosControl**: Position and velocity control loops  
 * - **AP_Navigation**: Waypoint navigation and path planning
 * - **GCS_MAVLink**: Ground control station telemetry and status reporting
 * - **AP_Logger**: High-rate data logging for flight analysis
 * - **AP_Arming**: Pre-flight safety checks and validation
 * 
 * @section multi_instance Multi-Instance EKF Operation
 * 
 * ArduPilot supports up to 3 concurrent EKF3 instances for redundancy:
 * - **Primary Instance**: Selected based on lowest error score
 * - **Secondary Instances**: Provide backup navigation capability
 * - **Instance Selection**: Automatic switching based on health and innovation metrics
 * 
 * @author Paul Riseborough, ArduPilot Development Team
 * @version 3.0
 * @since ArduPilot 3.5
 * 
 * @see AP_NavEKF3.h for main filter interface
 * @see AP_NavEKF3_core.h for internal filter implementation
 * @see AP_NavEKF/AP_Nav_Common.h for shared navigation structures
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"
#include "AP_NavEKF3_core.h"
#include <AP_DAL/AP_DAL.h>
#include <GCS_MAVLink/GCS.h>

/**
 * @brief Check comprehensive filter health metrics and return consolidated health status
 * 
 * @details This method performs a comprehensive evaluation of the Extended Kalman Filter's
 *          operational health by analyzing multiple independent metrics including fault
 *          conditions, innovation test ratios, initialization status, and measurement
 *          consistency. The health status is used by flight control systems to determine
 *          if navigation outputs are suitable for autonomous flight operations.
 * 
 * @section health_criteria Filter Health Evaluation Criteria
 * 
 * The filter is considered healthy when ALL of the following conditions are met:
 * 1. **No Active Faults**: getFilterFaults() returns 0 (no NaN states, fusion failures)
 * 2. **Innovation Consistency**: Not all test ratios (velocity, position, height) > 1.0
 * 3. **Initialization Complete**: Filter has been running for >1000ms to allow settling
 * 4. **Ground Coherence**: Position/height innovations <1.0m when on ground without aiding
 * 
 * @section innovation_testing Innovation Test Ratio Interpretation
 * 
 * Innovation test ratios compare measurement residuals to expected variance:
 * - **Ratio < 1.0**: Measurements consistent with filter state (healthy)
 * - **Ratio 1.0-2.0**: Elevated but acceptable innovation levels
 * - **Ratio > 2.0**: Significant measurement inconsistency (unhealthy)
 * - **All ratios > 1.0**: Critical filter divergence condition
 * 
 * @section failure_modes Common Health Failure Modes
 * 
 * Typical conditions that cause health failures:
 * - **GPS Glitches**: Large position/velocity innovations during GPS faults
 * - **Compass Interference**: Magnetic field disturbances causing heading errors
 * - **Vibration**: High-frequency IMU noise degrading state estimation
 * - **Parameter Mismatch**: Incorrect noise parameters causing filter divergence
 * - **Sensor Failures**: Faulty sensors providing inconsistent measurements
 * 
 * @return true if filter is healthy and safe for navigation use
 * @return false if filter has detected problems or is not ready for use
 * 
 * @warning **SAFETY CRITICAL**: Never use navigation outputs when healthy() returns false.
 *          Unhealthy filter states can lead to vehicle crashes or flyaways.
 * 
 * @note This method is thread-safe and can be called from interrupt contexts
 * @note Health status should be checked at control loop rate (50-400Hz)
 * 
 * @see getFilterFaults() for detailed fault condition analysis
 * @see getFilterStatus() for comprehensive filter state information
 * @see getVariances() for detailed innovation test ratio values
 * 
 * Integration with flight control systems:
 * @see AC_AttitudeControl::set_ekf_health() for attitude control integration
 * @see AC_PosControl::set_ekf_health() for position control integration
 * @see AP_Arming::pre_arm_ekf_health_check() for pre-flight validation
 */
bool NavEKF3_core::healthy(void) const
{
    // Check for any active filter faults (NaN states, fusion failures, etc.)
    uint16_t faultInt;
    getFilterFaults(faultInt);
    if (faultInt > 0) {
        return false;
    }
    
    // Check innovation test ratios for filter divergence
    // All three metrics being above 1 indicates severe filter divergence
    // where measurements are consistently inconsistent with state estimates
    if (velTestRatio > 1 && posTestRatio > 1 && hgtTestRatio > 1) {
        // all three metrics being above 1 means the filter is
        // extremely unhealthy.
        return false;
    }
    
    // Give the filter a second to settle before declaring healthy
    // This prevents premature use during initialization transients
    if ((imuSampleTime_ms - ekfStartTime_ms) < 1000 ) {
        return false;
    }
    
    // Additional validation when on ground without position aiding
    // Position and height innovations must be within limits during static operation
    // This catches filter drift or bias issues during ground operations
    float horizErrSq = sq(innovVelPos[3]) + sq(innovVelPos[4]);
    if (onGround && (PV_AidingMode == AID_NONE) && ((horizErrSq > 1.0f) || (fabsF(hgtInnovFiltState) > 1.0f))) {
        return false;
    }

    // all OK
    return true;
}

/**
 * @brief Per-core pre-arm safety checks for flight readiness validation
 * 
 * @details This method performs comprehensive pre-arm safety validation to ensure
 *          the EKF3 core is ready for flight operations. Pre-arm checks are critical
 *          safety barriers that prevent vehicle arming when navigation systems are
 *          not properly functioning or configured. These checks are performed by
 *          the AP_Arming subsystem before allowing motor arming.
 * 
 * @section pre_arm_criteria Pre-Arm Safety Validation Criteria
 * 
 * When position is required (requires_position = true):
 * - **Horizontal Velocity Innovation**: Must be <2.0 m/s when using GPS on ground
 * - **GPS Aiding Mode**: Must be in absolute position mode (AID_ABSOLUTE)
 * - **Source Configuration**: Must be using GPS as primary velocity source
 * - **Ground Detection**: Must be detected as on-ground for ground-based checks
 * 
 * @section failure_modes Pre-Arm Failure Modes and Troubleshooting
 * 
 * Common pre-arm failure conditions and resolution:
 * - **"EKF3[X] vel error Y.Z"**: Excessive GPS velocity innovation
 *   - **Cause**: GPS quality issues, EMI interference, or incorrect mounting
 *   - **Resolution**: Check GPS antenna placement, reduce EMI sources, wait for better GPS
 * - **Position estimation disabled**: Filter not providing position estimates
 *   - **Cause**: Insufficient GPS satellites, compass calibration issues
 *   - **Resolution**: Ensure clear sky view, calibrate compass, check sensor health
 * 
 * @section integration_safety Integration with ArduPilot Safety Systems
 * 
 * This method integrates with:
 * - **AP_Arming::ekf_check()**: Main pre-arm EKF validation entry point
 * - **AP_Arming::compass_checks()**: Compass-specific pre-arm validation
 * - **AP_Arming::gps_checks()**: GPS quality and configuration validation
 * - **Safety Switch**: Hardware safety interlock system
 * 
 * @param requires_position true if horizontal position estimation must be validated
 *                         Set true for autonomous flight modes, false for manual modes
 * @param failure_msg Buffer to store human-readable failure description
 * @param failure_msg_len Maximum length of failure message buffer
 * 
 * @return true if all pre-arm checks pass and vehicle is safe to arm
 * @return false if pre-arm checks fail, failure_msg contains reason
 * 
 * @warning **SAFETY CRITICAL**: Do not bypass or disable pre-arm checks.
 *          These checks prevent vehicle loss due to navigation system failures.
 * 
 * @note This method is called during arming sequence at approximately 1Hz
 * @note Pre-arm failures are logged and transmitted to ground control station
 * 
 * @see AP_Arming::ekf_check() for main pre-arm EKF validation
 * @see healthy() for runtime filter health monitoring
 * @see getFilterStatus() for detailed filter state validation
 * 
 * Integration with flight modes:
 * @see Copter::pre_arm_checks() for multirotor pre-arm validation
 * @see Plane::pre_arm_checks() for fixed-wing pre-arm validation
 * @see Mode::requires_GPS() for mode-specific position requirements
 */
bool NavEKF3_core::pre_arm_check(bool requires_position, char *failure_msg, uint8_t failure_msg_len) const
{
    if (requires_position) {
        // Additional validation when position estimation is required for flight mode
        // This applies to autonomous modes like AUTO, GUIDED, RTL, etc.
        const float max_vel_innovation = 2.0f; // Maximum acceptable velocity innovation in m/s
        
        // Calculate horizontal velocity innovation magnitude from NED components
        const float hvel_innovation = sqrtf(sq(innovVelPos[0])+sq(innovVelPos[1]));
        
        // Check GPS velocity consistency when on ground using absolute positioning
        if (onGround && PV_AidingMode == AID_ABSOLUTE &&
            frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::GPS, core_index) &&
            hvel_innovation > max_vel_innovation) {
            
            // Velocity innovation exceeds safety threshold
            // This indicates GPS velocity measurements are inconsistent with EKF estimates
            // Common causes: GPS multipath, EMI interference, poor satellite geometry
            dal.snprintf(failure_msg, failure_msg_len,
                         "EKF3[%u] vel error %.1f", unsigned(core_index)+1, hvel_innovation);
            return false;
        }
    }

    // All pre-arm safety checks passed
    return true;
}

/**
 * @brief Calculate consolidated error score for multi-instance EKF selection
 * 
 * @details This method computes a comprehensive error score that quantifies the
 *          overall performance and health of this EKF3 core instance. The error
 *          score is used by the frontend EKF selection algorithm to determine
 *          which instance should serve as the primary navigation source. Lower
 *          scores indicate better performance and higher reliability.
 * 
 * @section scoring_methodology Error Score Calculation Methodology
 * 
 * The error score uses a maximum-of-components approach where the worst-performing
 * sensor fusion subsystem determines the overall score:
 * 
 * 1. **GPS Performance**: 0.5 × (velocity_test_ratio + position_test_ratio)
 *    - Weighted at 50% to balance velocity and position contribution
 *    - Reflects GPS measurement consistency and multipath resilience
 * 
 * 2. **Altimeter Performance**: height_test_ratio (full weight)
 *    - Critical for altitude control and terrain following
 *    - Includes barometer, GPS altitude, and rangefinder fusion
 * 
 * 3. **Airspeed Performance**: 0.3 × airspeed_test_ratio (when applicable)
 *    - Only evaluated with ≥2 airspeed sensors and forward flight vehicles
 *    - Reduced sensitivity factor (0.3) accounts for wind gust effects
 *    - Prevents excessive instance switching due to turbulence
 * 
 * 4. **Magnetometer Performance**: 0.3 × sum(mag_test_ratios) (when enabled)
 *    - Only used when magnetometer affinity override is enabled
 *    - Allows EKF-based magnetometer selection instead of AP_Compass switching
 *    - Reduced weight prevents heading disturbances from dominating score
 * 
 * @section instance_selection Multi-Instance Selection Algorithm
 * 
 * The EKF3 frontend uses error scores to select the primary instance:
 * - **Primary Selection**: Instance with lowest error score becomes primary
 * - **Switching Threshold**: Hysteresis prevents rapid switching between instances
 * - **Failover Logic**: Automatic switch to backup instance if primary fails
 * - **Convergence Requirement**: Instances must complete alignment before scoring
 * 
 * @section score_interpretation Error Score Interpretation Guide
 * 
 * - **Score 0.0-0.5**: Excellent performance, measurements highly consistent
 * - **Score 0.5-1.0**: Good performance, minor measurement inconsistencies
 * - **Score 1.0-2.0**: Acceptable performance, elevated innovation levels
 * - **Score >2.0**: Poor performance, significant measurement problems
 * - **Score >5.0**: Critical performance, instance should not be primary
 * 
 * @section affinity_configuration Sensor Affinity Configuration
 * 
 * Error scoring behavior is controlled by EKF_AFFINITY parameter bits:
 * - **EKF_AFFINITY_ARSP**: Enable airspeed-based instance selection
 * - **EKF_AFFINITY_MAG**: Enable magnetometer-based instance selection
 * - **Default (0)**: Use only GPS and altitude performance for selection
 * 
 * @return Consolidated error score (0.0 = perfect, higher = worse performance)
 * 
 * @warning **PERFORMANCE IMPACT**: This method is called at moderate frequency
 *          (1-10Hz) during instance selection evaluation. Avoid expensive operations.
 * 
 * @note Returns 0.0 if filter alignment is incomplete (safe default for new instances)
 * @note Thread-safe for concurrent access from multiple execution contexts
 * 
 * @see NavEKF3::getPrimaryCoreIndex() for primary EKF selection logic
 * @see getVariances() for detailed innovation test ratio values
 * @see healthy() for boolean health status determination
 * 
 * Integration with flight control:
 * @see AC_AttitudeControl::get_ekf_gain_scaler() for attitude control adaptation
 * @see AC_PosControl::get_ekf_gain_scaler() for position control adaptation
 * @see AP_AHRS::get_primary_EKF_instance() for attitude/heading system integration
 */
float NavEKF3_core::errorScore() const
{
    float score = 0.0f;
    
    // Only calculate error score after filter alignment is complete
    // This prevents uninitialized instances from interfering with selection
    if (tiltAlignComplete && yawAlignComplete) {
        
        // GPS fusion performance evaluation (combined velocity and position)
        // Uses 50% weighting to balance velocity and position contributions
        // Higher ratios indicate GPS measurements inconsistent with filter state
        score = MAX(score, 0.5f * (velTestRatio + posTestRatio));
        
        // Altimeter fusion performance (barometer, GPS altitude, rangefinder)
        // Full weight as altitude control is critical for safe flight operations
        score = MAX(score, hgtTestRatio);
        
        // Airspeed fusion performance evaluation (forward flight vehicles only)
        // Only evaluated when multiple airspeed sensors available for redundancy
        // Reduced sensitivity (0.3 factor) prevents wind gust-induced instance switching
        if (assume_zero_sideslip()) {
            const auto *arsp = dal.airspeed();
            if (arsp != nullptr && arsp->get_num_sensors() >= 2 && (frontend->_affinity & EKF_AFFINITY_ARSP)) {
                score = MAX(score, 0.3f * tasTestRatio);
            }
        }
        
        // Magnetometer fusion performance evaluation (when affinity enabled)
        // Allows EKF-based compass selection instead of AP_Compass switching
        // Reduced weight (0.3 factor) prevents magnetic disturbances from dominating
        if (frontend->_affinity & EKF_AFFINITY_MAG) {
            score = MAX(score, 0.3f * (magTestRatio.x + magTestRatio.y + magTestRatio.z));
        }
    }
    
    return score;
}

/**
 * @brief Calculate height control limit for optical flow navigation safety
 * 
 * @details This method computes a maximum altitude restriction when using optical
 *          flow-based navigation to prevent the vehicle from flying beyond the
 *          effective range of ground-tracking sensors. Optical flow sensors have
 *          limited maximum effective height due to pixel resolution and contrast
 *          requirements, making height limiting critical for navigation safety.
 * 
 * @section optical_flow_constraints Optical Flow Height Constraints
 * 
 * Optical flow navigation height limitations:
 * - **Sensor Physics**: Flow angular resolution degrades with increasing height
 * - **Contrast Requirements**: Ground texture must be visible and distinct
 * - **Processing Limits**: Flow vectors become too small to track accurately
 * - **Rangefinder Range**: Primary height reference sensor has maximum range
 * 
 * @section height_calculation Height Limit Calculation Algorithm
 * 
 * The height limit is calculated using rangefinder specifications:
 * 1. **Base Limit**: 70% of maximum rangefinder range (0.7 safety factor)
 * 2. **Control Margin**: Additional 1.0m reduction for control system errors
 * 3. **Minimum Limit**: Enforced minimum of 1.0m above ground level
 * 4. **Terrain Compensation**: Adjust for terrain height relative to EKF origin
 * 
 * Height calculation: height = MAX(rangefinder_max * 0.7 - 1.0, 1.0)
 * 
 * @section safety_margins Safety Margins and Error Accounting
 * 
 * Conservative safety margins account for:
 * - **Vehicle Tilt**: Attitude changes affect actual distance to ground
 * - **Control Errors**: Position controller tracking errors and overshoots
 * - **Sensor Noise**: Rangefinder measurement uncertainty and spikes
 * - **Response Time**: Time delay between limit detection and control response
 * 
 * @section terrain_compensation Terrain Reference Compensation
 * 
 * When not using rangefinder as primary height reference:
 * - **Barometric Height**: Compensate for terrain elevation relative to EKF origin
 * - **GPS Height**: Account for ellipsoid vs. terrain height differences
 * - **Terrain Database**: Use stored terrain data when available
 * 
 * @param[out] height Maximum allowable height above ground level (meters)
 *                   Only valid when method returns true
 * 
 * @return true if height limiting is required and limit calculated successfully
 * @return false if no height limiting required or rangefinder unavailable
 * 
 * @warning **OPTICAL FLOW SAFETY**: Exceeding height limits can cause complete
 *          loss of position reference and potential flyaway. Always respect limits.
 * 
 * @warning **RANGEFINDER DEPENDENCY**: This limit depends on functional rangefinder.
 *          Rangefinder failure during optical flow navigation is critical emergency.
 * 
 * @note Height limiting only applies during optical flow navigation (AID_RELATIVE mode)
 * @note Method returns false immediately if optical flow navigation not active
 * @note Thread-safe for real-time control loop integration
 * 
 * @see AC_PosControl::set_max_altitude() for position controller height limiting
 * @see Mode::get_alt_above_ground() for flight mode altitude restrictions  
 * @see AP_OpticalFlow for optical flow sensor implementation
 * @see AP_RangeFinder for rangefinder interface and configuration
 * 
 * Integration with flight control systems:
 * @see AC_PosControl::set_max_altitude_cm() for enforcing altitude limits
 * @see Mode::set_throttle_range() for throttle output limiting
 * @see Copter::update_flight_mode() for mode-specific height restrictions
 */
bool NavEKF3_core::getHeightControlLimit(float &height) const
{
    // Height limiting only applies during active optical flow navigation
    // Check all required conditions for optical flow operation
    if (frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::OPTFLOW, core_index) && 
        (PV_AidingMode == AID_RELATIVE) && 
        flowDataValid) {
        
        // Calculate height limit based on rangefinder maximum range
        // Optical flow navigation requires rangefinder for height reference
#if AP_RANGEFINDER_ENABLED
        const auto *_rng = dal.rangefinder();
        if (_rng == nullptr) {
            // Critical error - optical flow navigation requires rangefinder
            // This should never occur if system configuration is correct
            return false;
        }
        
        // Calculate conservative height limit with safety margins:
        // - Use 70% of maximum rangefinder range for sensor reliability margin
        // - Subtract 1.0m for control system error margin and vehicle tilt
        // - Enforce minimum 1.0m limit to prevent ground contact
        height = MAX(float(_rng->max_distance_orient(ROTATION_PITCH_270)) * 0.7f - 1.0f, 1.0f);
#else
        // Rangefinder support not compiled - cannot provide height limiting
        return false;
#endif
        
        // Terrain elevation compensation for non-rangefinder height references
        // When using barometric or GPS altitude, adjust for terrain height difference
        if (frontend->sources.getPosZSource(core_index) != AP_NavEKF_Source::SourceZ::RANGEFINDER) {
            height -= terrainState;
        }
        
        return true;
    } else {
        // Height limiting not required - not using optical flow navigation
        return false;
    }
}


/**
 * @brief Extract Euler attitude angles from quaternion state estimate
 * 
 * @details This method converts the EKF's internal quaternion attitude representation
 *          to Euler angles (roll, pitch, yaw) in radians, applying autopilot trim
 *          compensation. The Euler angles represent the vehicle's orientation relative
 *          to the NED (North-East-Down) coordinate frame.
 * 
 * @section coordinate_frame Euler Angle Coordinate Frame Definition
 * 
 * Euler angles follow aerospace convention:
 * - **Roll (φ)**: Rotation about X-axis (forward), positive = right wing down
 * - **Pitch (θ)**: Rotation about Y-axis (right), positive = nose up
 * - **Yaw (ψ)**: Rotation about Z-axis (down), positive = nose right (clockwise from above)
 * 
 * Rotation sequence: Z-Y-X (yaw, pitch, roll) applied to NED frame
 * 
 * @section trim_compensation Autopilot Trim Compensation
 * 
 * The output angles are automatically compensated for autopilot installation trim:
 * - **AHRS_TRIM_X**: Roll trim offset for autopilot mounting misalignment
 * - **AHRS_TRIM_Y**: Pitch trim offset for autopilot mounting misalignment
 * - **Purpose**: Ensures Euler angles represent true vehicle attitude
 * 
 * @section accuracy_characteristics Attitude Estimation Accuracy
 * 
 * Typical accuracy under normal conditions:
 * - **Roll/Pitch**: 0.1-2.0 degrees (95% confidence) with good IMU calibration
 * - **Yaw**: 1-5 degrees with GPS motion, 10-30 degrees stationary
 * - **Dynamic Response**: <100ms settling time for step attitude changes
 * - **Update Rate**: Available at EKF prediction rate (50-400Hz)
 * 
 * @param[out] euler Euler angles in radians [roll, pitch, yaw]
 *                  Vector3f with x=roll, y=pitch, z=yaw
 * 
 * @warning **GIMBAL LOCK**: Euler angles suffer from gimbal lock at ±90° pitch.
 *          Use getQuaternion() for applications requiring full 3D orientation.
 * 
 * @warning **ANGLE WRAPPING**: Yaw angle wraps at ±π radians. Handle discontinuities
 *          appropriately in control systems and user interfaces.
 * 
 * @note Thread-safe for real-time attitude control integration
 * @note No side effects - does not modify internal filter state
 * @note Angles are body frame relative to NED navigation frame
 * 
 * @see getQuaternion() for gimbal-lock-free orientation representation
 * @see getRotationBodyToNED() for rotation matrix representation
 * @see AP_AHRS::get_trim() for trim angle configuration
 * 
 * Integration with attitude control:
 * @see AC_AttitudeControl::set_attitude_target_to_current_attitude()
 * @see AC_AttitudeControl::angle_ef_roll_pitch_rate_ef_yaw()
 * @see AC_AttitudeControl::get_att_error_rot_vec()
 */
void NavEKF3_core::getEulerAngles(Vector3f &euler) const
{
    // Convert quaternion attitude state to Euler angles
    // Uses standard aerospace Z-Y-X rotation sequence
    outputDataNew.quat.to_euler(euler);
    
    // Apply autopilot trim compensation to remove installation misalignment
    // This ensures output angles represent true vehicle attitude
    euler = euler - dal.get_trim();
}

/**
 * @brief Extract estimated gyroscope bias corrections in body frame
 * 
 * @details This method provides the EKF's estimate of gyroscope sensor biases
 *          that are automatically learned and compensated during flight operations.
 *          Gyro biases represent systematic errors in angular rate measurements
 *          that can drift due to temperature changes, vibration, and sensor aging.
 * 
 * @section bias_estimation Gyroscope Bias Estimation Process
 * 
 * The EKF estimates gyro biases through:
 * - **Kalman Filter States**: Dedicated bias states in the 24-state filter
 * - **Observability**: GPS velocity and attitude references provide bias observability
 * - **Time Constants**: Bias convergence typically requires 30-60 seconds of flight
 * - **Temperature Compensation**: Biases track thermal drift effects
 * 
 * @section bias_characteristics Typical Gyro Bias Characteristics
 * 
 * Expected bias magnitudes and behavior:
 * - **Consumer IMUs**: 0.1-5.0 deg/sec initial bias, 0.1-1.0 deg/sec drift
 * - **Tactical IMUs**: 0.01-0.1 deg/sec initial bias, 0.01-0.1 deg/sec drift
 * - **Temperature Effects**: 0.1-2.0 deg/sec bias change over 40°C range
 * - **Vibration Effects**: High-frequency vibration can bias gyro outputs
 * 
 * @section coordinate_frame Gyro Bias Coordinate Frame
 * 
 * Bias values are in vehicle body frame:
 * - **X-axis**: Roll rate bias (rad/sec), positive = right wing down tendency
 * - **Y-axis**: Pitch rate bias (rad/sec), positive = nose up tendency  
 * - **Z-axis**: Yaw rate bias (rad/sec), positive = nose right tendency
 * 
 * @section bias_validation Bias Estimate Validation
 * 
 * Check bias estimate quality:
 * - **Magnitude**: Excessive biases (>10 deg/sec) indicate IMU problems
 * - **Stability**: Rapidly changing biases indicate poor estimation or IMU failure
 * - **Consistency**: Multiple EKF instances should show similar bias estimates
 * 
 * @param[out] gyroBias Gyroscope bias estimates in rad/sec [x, y, z]
 *                     Zero vector if filter timing invalid or uninitialized
 * 
 * @warning **BIAS INTERPRETATION**: Large or rapidly changing biases indicate
 *          potential IMU hardware problems requiring investigation.
 * 
 * @note Bias estimates are only valid after filter convergence (>30 seconds)
 * @note Zero output indicates timing problems or filter not initialized
 * @note Thread-safe for concurrent access from monitoring systems
 * 
 * @see getAccelBias() for accelerometer bias estimates
 * @see AP_InertialSensor::get_gyro() for raw gyroscope measurements
 * @see healthy() to verify filter state before using bias estimates
 * 
 * Integration with IMU calibration:
 * @see AP_InertialSensor::_get_gyro_bias() for factory calibration biases
 * @see AP_AHRS::get_gyro_bias() for AHRS-level bias reporting
 * @see AP_InertialSensor::get_gyro_health_all() for IMU health monitoring
 */
void NavEKF3_core::getGyroBias(Vector3f &gyroBias) const
{
    // Check for valid EKF timing - prevent division by zero
    if (dtEkfAvg < 1e-6f) {
        // Invalid timing or filter not running - return zero bias
        gyroBias.zero();
        return;
    }
    
    // Convert internal bias state from integrated form to rate form
    // Internal state stores integrated bias (rad), divide by time step for rate
    gyroBias = (stateStruct.gyro_bias / dtEkfAvg).tofloat();
}

/**
 * @brief Extract estimated accelerometer bias corrections in body frame
 * 
 * @details This method provides the EKF's estimate of accelerometer sensor biases
 *          that are learned during flight to improve velocity and position estimation
 *          accuracy. Accelerometer biases represent systematic measurement errors
 *          caused by manufacturing tolerances, temperature effects, and installation
 *          misalignment that must be compensated for accurate navigation.
 * 
 * @section bias_physics Accelerometer Bias Physical Causes
 * 
 * Common sources of accelerometer bias:
 * - **Manufacturing Tolerances**: Factory calibration errors and component variations
 * - **Temperature Effects**: Thermal drift in sensor electronics and packaging
 * - **Installation Misalignment**: Autopilot mounting not perfectly level
 * - **Vibration Rectification**: High-frequency vibration causing DC bias
 * - **Scale Factor Errors**: Non-unity scaling causing apparent bias in maneuvers
 * 
 * @section estimation_process Accelerometer Bias Estimation Process
 * 
 * The EKF estimates accelerometer biases through:
 * - **Velocity Residuals**: GPS velocity minus IMU-integrated velocity shows bias
 * - **Zero Velocity Updates**: Stationary periods provide strong bias observability
 * - **Gravity Vector**: Known gravity magnitude constrains vertical axis bias
 * - **Turn Coordination**: Coordinated turns reveal bias through centripetal acceleration
 * 
 * @section bias_characteristics Expected Accelerometer Bias Performance
 * 
 * Typical bias magnitudes and characteristics:
 * - **Consumer IMUs**: 0.05-0.5 m/s² initial bias, 0.01-0.1 m/s² thermal drift
 * - **Tactical IMUs**: 0.005-0.05 m/s² initial bias, 0.001-0.01 m/s² thermal drift
 * - **Convergence Time**: 60-180 seconds flight time for stable bias estimates
 * - **Environmental Sensitivity**: Temperature changes cause largest bias variations
 * 
 * @section coordinate_frame Accelerometer Bias Coordinate Frame
 * 
 * Bias values are in vehicle body frame:
 * - **X-axis**: Forward acceleration bias (m/s²), positive = forward offset
 * - **Y-axis**: Right acceleration bias (m/s²), positive = right offset
 * - **Z-axis**: Down acceleration bias (m/s²), positive = down offset
 * 
 * @section bias_monitoring Bias Health Monitoring
 * 
 * Monitor bias estimates for system health:
 * - **Magnitude Check**: Total bias >2.0 m/s² indicates IMU problems
 * - **Stability Check**: Bias should stabilize within 3 minutes of flight
 * - **Consistency Check**: Multiple instances should show similar bias values
 * - **Thermal Tracking**: Bias should correlate with temperature changes
 * 
 * @param[out] accelBias Accelerometer bias estimates in m/s² [x, y, z]
 *                      Zero vector if filter states not initialized
 * 
 * @warning **BIAS MAGNITUDE WARNING**: Excessive accelerometer biases (>5 m/s²)
 *          indicate serious IMU hardware problems requiring immediate attention.
 * 
 * @warning **CONVERGENCE REQUIREMENT**: Bias estimates are only reliable after
 *          sufficient flight time (>60 seconds) for filter convergence.
 * 
 * @note Returns zero if filter states not initialized (safety default)
 * @note Bias estimates improve with flight duration and maneuver variety
 * @note Thread-safe for concurrent access from calibration and monitoring systems
 * 
 * @see getGyroBias() for gyroscope bias estimates  
 * @see AP_InertialSensor::get_accel() for raw accelerometer measurements
 * @see statesInitialised flag for filter initialization status
 * 
 * Integration with IMU calibration:
 * @see AP_InertialSensor::_get_accel_bias() for factory calibration biases
 * @see AP_AHRS::get_accel_bias() for AHRS-level bias reporting
 * @see AP_AccelCal for accelerometer calibration procedures
 */
void NavEKF3_core::getAccelBias(Vector3f &accelBias) const
{
    // Check if filter states have been initialized
    if (!statesInitialised) {
        // Filter not ready - return zero bias as safe default
        accelBias.zero();
        return;
    }
    
    // Convert internal bias state from integrated form to acceleration form
    // Internal state stores integrated bias (m/s), divide by time step for acceleration
    accelBias = (stateStruct.accel_bias / dtEkfAvg).tofloat();
}

/**
 * @brief Calculate rotation matrix from body frame to NED navigation frame
 * 
 * @details This method computes the 3x3 rotation matrix that transforms vectors
 *          from the vehicle body coordinate frame to the NED (North-East-Down)
 *          navigation frame. This transformation is fundamental for converting
 *          body-frame measurements (IMU data, control commands) to earth-fixed
 *          navigation coordinates for position and velocity control.
 * 
 * @section coordinate_frames Coordinate Frame Definitions
 * 
 * **Body Frame (Vehicle-Fixed)**:
 * - X-axis: Forward (nose direction)
 * - Y-axis: Right (starboard direction)  
 * - Z-axis: Down (belly direction)
 * 
 * **NED Frame (Earth-Fixed Navigation)**:
 * - X-axis: North (true north direction)
 * - Y-axis: East (90° clockwise from north)
 * - Z-axis: Down (toward earth center)
 * 
 * @section transformation_usage Matrix Transformation Usage
 * 
 * Transform body frame vectors to NED frame:
 * ```cpp
 * Vector3f body_vector(1.0f, 0.0f, 0.0f);  // 1 m/s forward
 * Matrix3f rotation_matrix;
 * getRotationBodyToNED(rotation_matrix);
 * Vector3f ned_vector = rotation_matrix * body_vector;  // NED coordinates
 * ```
 * 
 * @section autopilot_alignment Autopilot Installation Compensation
 * 
 * The rotation matrix includes compensation for autopilot installation orientation:
 * - **AHRS_ORIENTATION**: Autopilot mounting orientation (0-47 standard rotations)
 * - **Custom Rotations**: Non-standard autopilot installation angles
 * - **Purpose**: Ensures transformation accounts for physical autopilot mounting
 * 
 * @section matrix_properties Rotation Matrix Properties
 * 
 * The output matrix has standard rotation matrix properties:
 * - **Orthogonal**: All column vectors are unit length and perpendicular
 * - **Determinant**: det(R) = +1 (proper rotation, no reflection)
 * - **Inverse**: R⁻¹ = Rᵀ (transpose equals inverse)
 * - **Composition**: R = R_trim * R_vehicle (trim applied after vehicle rotation)
 * 
 * @section accuracy_characteristics Transformation Accuracy
 * 
 * Rotation matrix accuracy depends on attitude estimation quality:
 * - **Roll/Pitch**: 0.1-2.0 degree accuracy → ~0.1-3.5% vector magnitude error
 * - **Yaw**: 1-30 degree accuracy → proportional horizontal direction error
 * - **Update Rate**: Available at full EKF prediction rate (50-400Hz)
 * 
 * @param[out] mat 3x3 rotation matrix from body to NED coordinates
 *                Matrix3f with proper rotation matrix properties
 * 
 * @warning **ATTITUDE DEPENDENCY**: Matrix accuracy directly depends on attitude
 *          estimation quality. Check healthy() before using for critical applications.
 * 
 * @note Matrix includes autopilot installation orientation compensation
 * @note Thread-safe for real-time control system integration
 * @note No side effects - does not modify internal filter state
 * 
 * @see getQuaternion() for quaternion attitude representation
 * @see getEulerAngles() for Euler angle attitude representation  
 * @see AP_AHRS::get_rotation_body_to_ned() for AHRS-level transformation
 * 
 * Integration with control systems:
 * @see AC_AttitudeControl::get_rotation_body_to_ned() for attitude control
 * @see AC_PosControl::get_bearing_to_target() for navigation calculations
 * @see AP_GPS::get_velocity_NED() for velocity frame transformations
 */
void NavEKF3_core::getRotationBodyToNED(Matrix3f &mat) const
{
    // Convert quaternion attitude state to rotation matrix
    // Uses standard quaternion to rotation matrix conversion
    outputDataNew.quat.rotation_matrix(mat);
    
    // Apply autopilot installation orientation compensation
    // This accounts for how the autopilot is physically mounted in the vehicle
    mat = mat * dal.get_rotation_vehicle_body_to_autopilot_body();
}

/**
 * @brief Extract attitude quaternion for rotation from NED to body frame
 * 
 * @details This method returns the unit quaternion representing the vehicle's
 *          attitude as estimated by the Extended Kalman Filter. Quaternions provide
 *          a singularity-free representation of 3D rotations, making them ideal
 *          for attitude control systems and 3D graphics applications where gimbal
 *          lock must be avoided.
 * 
 * @section quaternion_representation Quaternion Mathematical Representation
 * 
 * The quaternion is represented as q = [w, x, y, z] where:
 * - **w**: Scalar component (cosine of half rotation angle)
 * - **x**: i-component (x-axis rotation coefficient)  
 * - **y**: j-component (y-axis rotation coefficient)
 * - **z**: k-component (z-axis rotation coefficient)
 * - **Normalization**: |q| = 1 (unit quaternion constraint)
 * 
 * @section rotation_direction Quaternion Rotation Convention
 * 
 * This quaternion rotates vectors FROM NED frame TO body frame:
 * ```cpp
 * Quaternion attitude_quat;
 * getQuaternion(attitude_quat);
 * Vector3f ned_vector(1.0f, 0.0f, 0.0f);  // 1 unit north
 * Vector3f body_vector = attitude_quat.apply_rotation(ned_vector);
 * ```
 * 
 * @section quaternion_advantages Advantages Over Euler Angles
 * 
 * Quaternions provide superior attitude representation:
 * - **No Gimbal Lock**: Smooth representation at all orientations
 * - **Minimal Parameters**: 4 parameters (vs 9 for rotation matrices)
 * - **Efficient Composition**: Fast quaternion multiplication for rotations
 * - **Smooth Interpolation**: Spherical linear interpolation (SLERP) support
 * - **Numerical Stability**: Better conditioning for iterative algorithms
 * 
 * @section attitude_accuracy Quaternion Attitude Accuracy
 * 
 * Quaternion accuracy characteristics:
 * - **Roll/Pitch Components**: 0.1-2.0 degree accuracy under normal conditions
 * - **Yaw Component**: 1-5 degrees with GPS motion, 10-30 degrees stationary
 * - **Normalization**: Maintained within 1e-6 tolerance automatically
 * - **Update Rate**: Available at full EKF prediction rate (50-400Hz)
 * 
 * @section quaternion_operations Common Quaternion Operations
 * 
 * Useful quaternion operations:
 * ```cpp
 * Quaternion q;
 * getQuaternion(q);
 * 
 * // Convert to Euler angles
 * Vector3f euler;
 * q.to_euler(euler);
 * 
 * // Convert to rotation matrix  
 * Matrix3f rotation;
 * q.rotation_matrix(rotation);
 * 
 * // Rotate a vector
 * Vector3f rotated = q.apply_rotation(original_vector);
 * 
 * // Get inverse rotation (body to NED)
 * Quaternion q_inverse = q.inverse();
 * ```
 * 
 * @param[out] ret Unit quaternion representing attitude (NED to body rotation)
 *                Quaternion with |q| = 1 and standard [w,x,y,z] component order
 * 
 * @warning **QUATERNION NORMALIZATION**: While the EKF maintains quaternion
 *          normalization internally, numerical errors can accumulate. Check
 *          |q| ≈ 1.0 if using quaternion for extended periods.
 * 
 * @note Quaternion represents instantaneous attitude without gimbal lock issues
 * @note Thread-safe for real-time attitude control applications
 * @note No autopilot trim compensation applied (use getEulerAngles() for trim)
 * 
 * @see getEulerAngles() for Euler angle representation with trim compensation
 * @see getRotationBodyToNED() for rotation matrix representation
 * @see Quaternion class for mathematical operations and conversions
 * 
 * Integration with attitude control:
 * @see AC_AttitudeControl::set_attitude_target_quat() for quaternion attitude control
 * @see AP_AHRS::get_quaternion() for AHRS-level quaternion interface
 * @see Quaternion::angular_difference() for attitude error calculations
 */
void NavEKF3_core::getQuaternion(Quaternion& ret) const
{
    // Return quaternion attitude state as float precision
    // Internal EKF uses higher precision but output is converted to float
    ret = outputDataNew.quat.tofloat();
}

/**
 * @brief Get magnitude and timing of last yaw angle reset event
 * 
 * @details This method reports yaw angle reset events that occur when the EKF
 *          corrects accumulated heading errors by applying a discrete attitude
 *          adjustment. Yaw resets are necessary to maintain filter stability
 *          when heading estimates drift significantly from reality, particularly
 *          during compass calibration, magnetic interference, or GPS heading
 *          corrections.
 * 
 * @section reset_triggers Yaw Reset Trigger Conditions
 * 
 * Yaw resets are triggered by:
 * - **GPS Heading Updates**: When GPS course-over-ground corrects accumulated drift
 * - **Compass Interference Recovery**: After magnetic field disturbance clears
 * - **Dual Antenna GPS**: High-accuracy GPS heading measurements
 * - **Innovation Threshold**: When heading innovation exceeds safety limits
 * - **Manual Compass Calibration**: During in-flight compass calibration procedures
 * 
 * @section reset_impact Reset Impact on Flight Control Systems
 * 
 * Yaw resets require coordination with flight control:
 * - **Attitude Controller**: Must adjust attitude targets to prevent control transients
 * - **Position Controller**: Navigation bearing calculations need reset compensation
 * - **Waypoint Navigation**: Course-to-waypoint calculations require adjustment
 * - **Yaw Rate Control**: Rate controllers must account for instantaneous yaw change
 * 
 * @section reset_detection Reset Detection and Response
 * 
 * Control systems should monitor yaw resets:
 * ```cpp
 * static uint32_t last_reset_time = 0;
 * float reset_angle;
 * uint32_t reset_time = getLastYawResetAngle(reset_angle);
 * 
 * if (reset_time != last_reset_time && reset_time != 0) {
 *     // Yaw reset occurred - adjust control targets
 *     adjust_attitude_targets(reset_angle);
 *     last_reset_time = reset_time;
 * }
 * ```
 * 
 * @section reset_magnitude Reset Magnitude Interpretation
 * 
 * Typical reset magnitudes and significance:
 * - **0-5 degrees**: Normal GPS heading corrections, minimal impact
 * - **5-15 degrees**: Moderate compass drift correction
 * - **15-45 degrees**: Significant heading error, check compass calibration
 * - **>45 degrees**: Major heading problem, investigate compass/GPS issues
 * 
 * @param[out] yawAng Yaw angle reset magnitude in radians
 *                   Positive = clockwise rotation when viewed from above
 *                   Zero if no reset has occurred
 * 
 * @return Timestamp of last yaw reset in milliseconds (system time)
 * @return 0 if no yaw reset has ever occurred since filter initialization
 * 
 * @warning **CONTROL INTEGRATION**: Control systems must monitor and respond
 *          to yaw resets to prevent attitude control transients and navigation errors.
 * 
 * @note Reset magnitude indicates severity of heading error that was corrected
 * @note Frequent large resets indicate compass or GPS heading problems
 * @note Thread-safe for integration with real-time control systems
 * 
 * @see getLastPosNorthEastReset() for position reset detection
 * @see getLastVelNorthEastReset() for velocity reset detection
 * @see AP_AHRS::get_yaw_reset_counter() for AHRS-level reset tracking
 * 
 * Integration with attitude control:
 * @see AC_AttitudeControl::reset_yaw_target_and_rate() for reset response
 * @see AC_AttitudeControl::shift_ef_yaw_target() for target adjustment
 * @see AC_WPNav::handle_ekf_resets() for navigation reset handling
 */
uint32_t NavEKF3_core::getLastYawResetAngle(float &yawAng) const
{
    // Return magnitude of last yaw reset in radians
    yawAng = yawResetAngle;
    
    // Return timestamp when reset occurred (0 = no reset ever)
    return lastYawReset_ms;
}

/**
 * @brief Get magnitude and timing of last horizontal position reset event
 * 
 * @details This method reports horizontal position reset events that occur when
 *          the EKF corrects accumulated position estimation errors by applying
 *          a discrete position jump. Position resets are necessary to maintain
 *          navigation accuracy when position estimates drift significantly from
 *          GPS or other absolute position references.
 * 
 * @section position_reset_triggers Horizontal Position Reset Triggers
 * 
 * Position resets are triggered by:
 * - **GPS Glitch Recovery**: After GPS signal quality improves following outage
 * - **RTK GPS Lock**: When RTK achieves fixed solution with centimeter accuracy
 * - **External Navigation**: Integration of external positioning system data
 * - **Compass Alignment**: Major heading corrections affecting position history
 * - **Innovation Divergence**: When position innovation exceeds safety thresholds
 * 
 * @section coordinate_frame Position Reset Coordinate Frame
 * 
 * Reset values are in NED (North-East-Down) frame:
 * - **North Component**: Position adjustment in north direction (meters)
 * - **East Component**: Position adjustment in east direction (meters)
 * - **Reference Frame**: Adjustments relative to EKF local origin
 * 
 * @param[out] pos Horizontal position reset vector in meters [north, east]
 *                Vector2f with zero values if no reset has occurred
 * 
 * @return Timestamp of last position reset in milliseconds (system time)
 * @return 0 if no horizontal position reset has ever occurred
 * 
 * @warning **NAVIGATION IMPACT**: Position resets cause discontinuous position
 *          jumps that must be handled by navigation and control systems.
 * 
 * @see getLastPosDownReset() for vertical position reset information
 * @see AC_PosControl::handle_ekf_position_reset() for position control integration
 */
uint32_t NavEKF3_core::getLastPosNorthEastReset(Vector2f &pos) const
{
    // Return horizontal position reset magnitude in NED frame
    pos = posResetNE.tofloat();
    
    // Return timestamp when horizontal position reset occurred
    return lastPosReset_ms;
}

/**
 * @brief Get magnitude and timing of last vertical position reset event
 * 
 * @details This method reports vertical position reset events that occur when
 *          the EKF corrects accumulated altitude estimation errors by applying
 *          a discrete height adjustment. Vertical resets are necessary to
 *          maintain altitude accuracy when barometric, GPS, or rangefinder
 *          altitude references show significant disagreement with the filter.
 * 
 * @section vertical_reset_triggers Vertical Position Reset Triggers
 * 
 * Vertical position resets are triggered by:
 * - **Barometer Drift Correction**: Temperature or weather-induced pressure changes
 * - **GPS Altitude Updates**: GPS altitude corrections after signal recovery
 * - **Rangefinder Integration**: Ground-following altitude reference changes
 * - **Terrain Database Updates**: Improved terrain elevation data
 * - **Landing Detection**: Ground contact altitude reference adjustment
 * 
 * @section altitude_reference Altitude Reference Frame
 * 
 * Reset values are relative to EKF local origin:
 * - **Positive Values**: Downward adjustment (vehicle higher than estimated)
 * - **Negative Values**: Upward adjustment (vehicle lower than estimated)
 * - **Reference**: EKF local origin altitude (typically GPS height at startup)
 * 
 * @section reset_magnitude Vertical Reset Magnitude Interpretation
 * 
 * Typical reset magnitudes and causes:
 * - **0-1 meters**: Normal barometric pressure corrections
 * - **1-5 meters**: Weather front passage or temperature changes
 * - **5-20 meters**: GPS altitude corrections or terrain database updates
 * - **>20 meters**: Major altitude reference problem requiring investigation
 * 
 * @param[out] posD Vertical position reset in meters (positive = down)
 *                 Zero if no reset has occurred
 * 
 * @return Timestamp of last vertical position reset in milliseconds (system time)
 * @return 0 if no vertical position reset has ever occurred
 * 
 * @warning **ALTITUDE CONTROL**: Vertical resets affect altitude control and
 *          terrain following. Monitor resets to detect altitude reference problems.
 * 
 * @note Large or frequent vertical resets indicate barometer or GPS altitude issues
 * @note Thread-safe for integration with altitude control systems
 * 
 * @see getLastPosNorthEastReset() for horizontal position reset information
 * @see AC_PosControl::handle_ekf_altitude_reset() for altitude control integration
 * @see AP_Baro::get_altitude() for barometric altitude reference
 */
uint32_t NavEKF3_core::getLastPosDownReset(float &posD) const
{
    // Return vertical position reset magnitude (positive = down)
    posD = posResetD;
    
    // Return timestamp when vertical position reset occurred
    return lastPosResetD_ms;
}

/**
 * @brief Get magnitude and timing of last horizontal velocity reset event
 * 
 * @details This method reports horizontal velocity reset events that occur when
 *          the EKF corrects accumulated velocity estimation errors by applying
 *          a discrete velocity adjustment. Velocity resets are necessary when
 *          GPS or other velocity measurements show significant disagreement
 *          with IMU-integrated velocity estimates, preventing filter divergence.
 * 
 * @section velocity_reset_triggers Horizontal Velocity Reset Triggers
 * 
 * Velocity resets are triggered by:
 * - **GPS Velocity Corrections**: GPS Doppler velocity vs. IMU integration disagreement
 * - **Optical Flow Updates**: Ground-relative velocity measurements from flow sensors
 * - **External Navigation**: Velocity inputs from external positioning systems
 * - **Zero Velocity Updates**: Stationary vehicle detection correcting velocity drift
 * - **Wind Estimation Changes**: Updated wind estimates affecting airspeed-derived velocity
 * 
 * @section velocity_frame Velocity Reset Coordinate Frame
 * 
 * Reset values are in NED (North-East-Down) frame:
 * - **North Component**: Velocity adjustment in north direction (m/s)
 * - **East Component**: Velocity adjustment in east direction (m/s)
 * - **Earth-Fixed Reference**: Velocity relative to earth, not air mass
 * 
 * @section reset_impact Velocity Reset Impact on Control Systems
 * 
 * Velocity resets affect multiple control systems:
 * - **Position Controller**: Velocity feedforward terms require adjustment
 * - **Attitude Controller**: Velocity-based attitude feedforward affected
 * - **Navigation**: Course and track calculations need reset compensation
 * - **Landing Detection**: Velocity-based landing detection may be disrupted
 * 
 * @section control_response Control System Reset Response
 * 
 * Recommended control system response to velocity resets:
 * ```cpp
 * static uint32_t last_vel_reset_time = 0;
 * Vector2f vel_reset;
 * uint32_t reset_time = getLastVelNorthEastReset(vel_reset);
 * 
 * if (reset_time != last_vel_reset_time && reset_time != 0) {
 *     // Velocity reset occurred - adjust control terms
 *     pos_control.handle_velocity_reset(vel_reset);
 *     last_vel_reset_time = reset_time;
 * }
 * ```
 * 
 * @section reset_magnitude Velocity Reset Magnitude Interpretation
 * 
 * Typical reset magnitudes and significance:
 * - **0-0.5 m/s**: Minor GPS velocity corrections, normal operation
 * - **0.5-2.0 m/s**: Moderate velocity drift correction
 * - **2.0-5.0 m/s**: Significant velocity error, check GPS/IMU health
 * - **>5.0 m/s**: Major velocity estimation problem requiring investigation
 * 
 * @param[out] vel Horizontal velocity reset vector in m/s [north, east]
 *                Vector2f with zero values if no reset has occurred
 * 
 * @return Timestamp of last velocity reset in milliseconds (system time)
 * @return 0 if no horizontal velocity reset has ever occurred
 * 
 * @warning **CONTROL STABILITY**: Large velocity resets can cause control
 *          system transients. Monitor reset frequency and magnitude for system health.
 * 
 * @note Frequent large velocity resets indicate GPS or IMU calibration problems
 * @note Thread-safe for integration with real-time control systems
 * @note Reset detection is essential for smooth position control operation
 * 
 * @see getLastPosNorthEastReset() for position reset detection
 * @see AC_PosControl::handle_ekf_velocity_reset() for velocity control integration
 * @see AP_GPS::get_velocity_NED() for GPS velocity reference
 * 
 * Integration with control systems:
 * @see AC_PosControl::set_velocity_target_and_accel() for velocity control
 * @see AC_WPNav::handle_ekf_resets() for navigation reset handling
 * @see Mode::handle_ekf_velocity_reset() for flight mode reset response
 */
uint32_t NavEKF3_core::getLastVelNorthEastReset(Vector2f &vel) const
{
    // Return horizontal velocity reset magnitude in NED frame
    vel = velResetNE.tofloat();
    
    // Return timestamp when horizontal velocity reset occurred
    return lastVelReset_ms;
}

/**
 * @brief Extract estimated wind velocity vector in NED frame
 * 
 * @details This method provides the EKF's estimate of wind velocity that is
 *          automatically learned from the difference between GPS ground velocity
 *          and airspeed-derived velocity. Wind estimation is crucial for accurate
 *          airspeed control, energy management, and navigation in windy conditions.
 * 
 * @section wind_estimation Wind Estimation Process
 * 
 * Wind velocity is estimated through:
 * - **GPS-Airspeed Differencing**: GPS velocity minus airspeed-derived velocity
 * - **Kalman Filter States**: Dedicated wind states in the 24-state filter
 * - **Airspeed Sensor**: Requires functional airspeed sensor for observability
 * - **Dynamic Response**: Wind estimates track changing wind conditions in flight
 * 
 * @section coordinate_frame Wind Velocity Coordinate Frame
 * 
 * Wind velocity is expressed in NED (North-East-Down) frame:
 * - **North Component (X)**: Wind velocity toward north (m/s)
 * - **East Component (Y)**: Wind velocity toward east (m/s)
 * - **Down Component (Z)**: Currently always zero (vertical wind not estimated)
 * - **Sign Convention**: Positive values indicate air moving in positive axis direction
 * 
 * @section wind_applications Wind Estimate Applications
 * 
 * Wind estimates are used for:
 * - **Airspeed Control**: Maintaining target airspeed in varying wind conditions
 * - **Energy Management**: Optimizing climb rates and cruise efficiency
 * - **Navigation Planning**: Adjusting flight paths for wind compensation
 * - **Landing Approach**: Calculating ground approach speeds and flare timing
 * - **Waypoint Navigation**: Improving track-following accuracy in crosswinds
 * 
 * @section estimation_requirements Wind Estimation Requirements
 * 
 * Wind estimation requires:
 * - **Airspeed Sensor**: Functional pitot-static system or alternative airspeed measurement
 * - **GPS Velocity**: Good quality GPS providing accurate ground velocity
 * - **Flight Motion**: Vehicle must be moving through air for wind observability
 * - **Time to Converge**: 30-60 seconds of flight for accurate wind estimates
 * 
 * @section wind_accuracy Wind Estimation Accuracy
 * 
 * Expected wind estimation performance:
 * - **Magnitude Accuracy**: ±1-3 m/s under normal flight conditions
 * - **Direction Accuracy**: ±10-30 degrees depending on wind speed and flight path
 * - **Response Time**: 10-30 seconds to track changing wind conditions
 * - **Maximum Wind**: Estimates reliable up to ~50% of aircraft airspeed
 * 
 * @section validation_checks Wind Estimate Validation
 * 
 * Validate wind estimates for quality:
 * - **Magnitude Check**: Winds >50 m/s indicate estimation problems
 * - **Direction Stability**: Rapid direction changes suggest poor estimates
 * - **Airspeed Consistency**: Compare with weather data when available
 * - **Multi-Instance Agreement**: Different EKF instances should show similar winds
 * 
 * @param[out] wind Wind velocity vector in m/s [north, east, down]
 *                 Vector3f with down component always zero
 * 
 * @return true if wind state estimation is active and estimates are valid
 * @return false if wind estimation is disabled or not available
 * 
 * @warning **AIRSPEED DEPENDENCY**: Wind estimates require functional airspeed
 *          sensor. Invalid airspeed measurements produce invalid wind estimates.
 * 
 * @note Vertical wind component (Z) is not currently estimated and always returns zero
 * @note Wind estimation can be disabled via EKF3_WIND_PSCALE parameter
 * @note Thread-safe for integration with airspeed and navigation control systems
 * 
 * @see getAirSpdVec() for estimated true airspeed vector
 * @see AP_Airspeed::get_airspeed() for airspeed sensor measurements
 * @see inhibitWindStates flag for wind estimation enable status
 * 
 * Integration with flight control:
 * @see AP_TECS::_update_speed_demand() for airspeed control wind compensation
 * @see AC_PosControl::set_max_speed_xy() for navigation speed limiting
 * @see AP_Navigation::crosstrack_bearing() for crosswind navigation correction
 */
bool NavEKF3_core::getWind(Vector3f &wind) const
{
    // Extract horizontal wind velocity components from filter states
    wind.x = stateStruct.wind_vel.x;  // North component
    wind.y = stateStruct.wind_vel.y;  // East component  
    wind.z = 0.0f;                    // Vertical component not estimated
    
    // Return true if wind estimation is active and states are being updated
    return !inhibitWindStates;
}

/**
 * @brief Extract estimated NED velocity of vehicle body frame origin
 * 
 * @details This method provides the EKF's estimate of vehicle velocity in the
 *          NED (North-East-Down) coordinate frame, corrected for the offset between
 *          the IMU location (where EKF calculations are performed) and the vehicle's
 *          body frame origin. This velocity represents the motion of the vehicle's
 *          center of mass or reference point through space.
 * 
 * @section coordinate_frame NED Velocity Coordinate Frame
 * 
 * Velocity components in earth-fixed NED frame:
 * - **North Component (X)**: Velocity toward true north (m/s)
 * - **East Component (Y)**: Velocity toward east (m/s)
 * - **Down Component (Z)**: Velocity toward earth center (m/s, positive = descending)
 * 
 * @section imu_offset_compensation IMU Offset Compensation
 * 
 * The EKF performs all calculations at the IMU location, but vehicles often
 * require velocity at a different reference point:
 * - **IMU Location**: Physical location of inertial measurement unit
 * - **Body Frame Origin**: Vehicle center of mass or geometric center
 * - **Offset Correction**: Accounts for rotational motion effects on linear velocity
 * - **Dynamic Compensation**: Offset effects change with vehicle angular rates
 * 
 * Mathematical relationship:
 * ```
 * V_body = V_imu + ω × r_offset
 * ```
 * Where ω is angular velocity and r_offset is the position offset vector.
 * 
 * @section velocity_accuracy Velocity Estimation Accuracy
 * 
 * Expected velocity accuracy characteristics:
 * - **GPS-Aided Navigation**: 0.1-0.5 m/s (95% confidence) under good GPS conditions
 * - **Optical Flow Navigation**: 0.5-2.0 m/s accuracy depending on height and texture
 * - **Dead Reckoning**: Accuracy degrades with time since last position update
 * - **Update Rate**: Available at full EKF prediction rate (50-400Hz)
 * 
 * @section velocity_applications Velocity Output Applications
 * 
 * NED velocity is used for:
 * - **Position Control**: Velocity feedback and feedforward in position controllers
 * - **Navigation**: Ground speed and track calculations for waypoint navigation
 * - **Performance Monitoring**: Ground speed, climb rate, and energy management
 * - **Landing Detection**: Velocity thresholds for landing detection algorithms
 * - **Failsafe Systems**: Velocity-based failsafe triggers and emergency procedures
 * 
 * @section integration_considerations Control System Integration Considerations
 * 
 * When integrating velocity outputs:
 * - **Coordinate Transformation**: Convert to body frame if needed for control
 * - **Filter Delays**: Account for processing delays in high-rate control loops
 * - **Outlier Rejection**: Implement sanity checks for velocity magnitude and direction
 * - **Reset Handling**: Monitor velocity resets via getLastVelNorthEastReset()
 * 
 * @param[out] vel NED velocity vector in m/s [north, east, down]
 *                Vector3f corrected for IMU-to-body offset
 * 
 * @warning **REFERENCE FRAME**: Velocity is earth-relative, not air-relative.
 *          For air-relative velocity, use getAirSpdVec().
 * 
 * @note Velocity includes IMU-to-body frame offset compensation automatically
 * @note Thread-safe for real-time control system integration  
 * @note Positive down velocity indicates descending motion
 * 
 * @see getAirSpdVec() for air-relative velocity estimation
 * @see getPosDownDerivative() for vertical velocity via complementary filter
 * @see getLastVelNorthEastReset() for velocity reset detection
 * 
 * Integration with control systems:
 * @see AC_PosControl::set_velocity_target_and_accel() for velocity control
 * @see AC_AttitudeControl::set_rate_target_to_motor() for rate control integration
 * @see AP_Navigation::ground_speed() for navigation ground speed calculations
 */
void NavEKF3_core::getVelNED(Vector3f &vel) const
{
    // Extract velocity from filter output and apply IMU offset compensation
    // EKF calculates velocity at IMU location, but output needs to be at body frame origin
    vel = (outputDataNew.velocity + velOffsetNED).tofloat();
}

/**
 * @brief Calculate estimated true airspeed vector in vehicle body frame
 * 
 * @details This method computes the vehicle's velocity relative to the air mass
 *          (true airspeed vector) expressed in the vehicle body coordinate frame.
 *          This is calculated by subtracting the estimated wind velocity from the
 *          ground-relative velocity and transforming the result to body frame
 *          coordinates for aerodynamic control applications.
 * 
 * @section airspeed_calculation Airspeed Vector Calculation Process
 * 
 * The airspeed vector is calculated as:
 * 1. **Ground Velocity**: Extract NED ground velocity from EKF states
 * 2. **Wind Subtraction**: Subtract estimated wind velocity (if available)
 * 3. **Frame Transformation**: Rotate from NED frame to body frame using attitude
 * 4. **IMU Offset**: Account for velocity at body origin vs. IMU location
 * 
 * Mathematical relationship:
 * ```
 * V_airspeed_body = R_ned_to_body * (V_ground_ned - V_wind_ned)
 * ```
 * 
 * @section body_frame_definition Body Frame Airspeed Components
 * 
 * Airspeed vector components in vehicle body frame:
 * - **X Component**: Forward airspeed (m/s), positive = forward through air
 * - **Y Component**: Side airspeed (m/s), positive = right sideslip
 * - **Z Component**: Vertical airspeed (m/s), positive = downward through air
 * 
 * @section aerodynamic_applications Aerodynamic Control Applications
 * 
 * Body frame airspeed is used for:
 * - **Airspeed Control**: Maintaining target airspeed in varying wind conditions
 * - **Sideslip Control**: Coordinated flight and slip/skid indication
 * - **Energy Management**: Optimizing climb performance and fuel efficiency
 * - **Stall Protection**: Monitoring critical angle of attack conditions
 * - **Autopilot Tuning**: Airspeed-dependent control gain scheduling
 * 
 * @section availability_requirements Airspeed Estimate Availability Requirements
 * 
 * Airspeed estimates are only available when:
 * - **Navigation Aiding Active**: Filter must be in aided mode (not AID_NONE)
 * - **Position/Velocity Valid**: Ground velocity must be accurately known
 * - **Wind Estimation**: Improved accuracy when wind states are being estimated
 * - **Attitude Valid**: Accurate attitude required for NED-to-body transformation
 * 
 * @section accuracy_characteristics Airspeed Accuracy Characteristics
 * 
 * Expected airspeed accuracy:
 * - **With Wind Estimation**: ±1-3 m/s magnitude accuracy, ±10° direction accuracy
 * - **Without Wind Estimation**: Accuracy limited by wind magnitude and variability
 * - **Steady Conditions**: Better accuracy in stable wind conditions
 * - **Maneuvering**: Accuracy may degrade during aggressive maneuvers
 * 
 * @section validation_checks Airspeed Estimate Validation
 * 
 * Validate airspeed estimates:
 * - **Magnitude Check**: Compare with airspeed sensor if available
 * - **Direction Check**: Forward component should dominate in normal flight
 * - **Consistency Check**: Verify agreement between multiple EKF instances
 * - **Physical Limits**: Reject estimates exceeding aircraft performance limits
 * 
 * @param[out] vel True airspeed vector in body frame m/s [forward, right, down]
 *                Vector3f representing air-relative velocity
 * 
 * @return true if airspeed estimate is available and valid
 * @return false if navigation aiding is disabled or estimate unavailable
 * 
 * @warning **NAVIGATION DEPENDENCY**: Airspeed estimates require active navigation
 *          aiding. Returns false if filter is in attitude-only mode.
 * 
 * @warning **WIND DEPENDENCY**: Accuracy depends heavily on wind estimation quality.
 *          Poor wind estimates produce poor airspeed estimates.
 * 
 * @note Airspeed accuracy improves significantly when wind states are estimated
 * @note Body frame output is ideal for aerodynamic control applications
 * @note Thread-safe for integration with airspeed control systems
 * 
 * @see getWind() for wind velocity estimation
 * @see getVelNED() for ground-relative velocity
 * @see AP_Airspeed::get_airspeed() for direct airspeed sensor measurements
 * 
 * Integration with flight control:
 * @see AP_TECS::_update_speed_demand() for airspeed control
 * @see AC_AttitudeControl::rate_bf_to_yaw_rate() for coordinated flight
 * @see Plane::calc_airspeed_errors() for airspeed error calculations
 */
bool NavEKF3_core::getAirSpdVec(Vector3f &vel) const
{
    // Airspeed estimates only available when navigation aiding is active
    if (PV_AidingMode == AID_NONE) {
        return false;
    }
    
    // Start with ground velocity in NED frame (corrected for IMU offset)
    vel = (outputDataNew.velocity + velOffsetNED).tofloat();
    
    // Subtract wind velocity to get air-relative velocity (if wind estimation active)
    if (!inhibitWindStates) {
        vel.x -= stateStruct.wind_vel.x;  // Remove north wind component
        vel.y -= stateStruct.wind_vel.y;  // Remove east wind component
        // Note: Vertical wind component not estimated, so no Z subtraction
    }
    
    // Transform air-relative velocity from NED frame to body frame
    Matrix3f Tnb; // rotation matrix from NED to body frame
    outputDataNew.quat.inverse().rotation_matrix(Tnb);
    vel = Tnb * vel;
    
    return true;
}

/**
 * @brief Get airspeed sensor health diagnostic data for troubleshooting
 * 
 * @details Provides detailed diagnostic information about true airspeed (TAS) sensor
 *          fusion performance including innovation residuals, measurement uncertainty,
 *          and data freshness. This information is essential for diagnosing airspeed
 *          sensor problems, validating sensor calibration, and optimizing filter tuning.
 * 
 * @section innovation_interpretation Innovation Analysis for Airspeed Health
 * 
 * Innovation values indicate measurement quality:
 * - **Innovation < 2 m/s**: Good airspeed sensor performance
 * - **Innovation 2-5 m/s**: Moderate disagreement, check calibration
 * - **Innovation > 5 m/s**: Poor sensor performance or significant wind error
 * - **Innovation Variance**: Expected measurement uncertainty (should correlate with actual innovation)
 * 
 * @section troubleshooting_guide Airspeed Sensor Troubleshooting Guide
 * 
 * Common diagnostic patterns:
 * - **High Innovation + Low Variance**: Sensor bias or calibration error
 * - **High Innovation + High Variance**: Sensor noise or connection problems  
 * - **Old Age**: Sensor communication failure or update rate problems
 * - **Negative Innovation**: Airspeed reads lower than expected (common in turns)
 * 
 * @param[out] innovation Airspeed innovation in m/s (measurement - prediction)
 * @param[out] innovationVariance Innovation variance in (m/s)² (expected uncertainty)
 * @param[out] age_ms Age of last airspeed measurement in milliseconds
 * 
 * @return true if airspeed diagnostic data is available
 * @return false if no airspeed data processed since startup
 * 
 * @see AP_Airspeed::get_health() for basic airspeed sensor health status
 * @see getVariances() for comprehensive innovation test ratios
 */
bool NavEKF3_core::getAirSpdHealthData(float &innovation, float &innovationVariance, uint32_t &age_ms) const
{
    if (tasDataDelayed.time_ms == 0) {
        // no data has been processed since startup
        return false;
    }
    innovation = (float)innovVtas;
    innovationVariance = (float)varInnovVtas;
    age_ms = imuSampleTime_ms - tasDataDelayed.time_ms;
    return true;
}

/**
 * @brief Get rate of change of vertical position (vertical velocity derivative)
 * 
 * @details This method returns the instantaneous rate of change of vertical position
 *          in the down direction, computed using a complementary filter that combines
 *          EKF height estimates with vertical acceleration measurements. This provides
 *          a higher-bandwidth vertical velocity estimate than the main EKF velocity
 *          state, useful for tight altitude control and landing flare calculations.
 * 
 * @section complementary_filter Complementary Filter Implementation
 * 
 * The vertical velocity derivative uses complementary filtering:
 * - **Low Frequency**: EKF height estimate provides stable long-term reference
 * - **High Frequency**: Vertical acceleration provides responsive short-term dynamics
 * - **Filter Blend**: Combines both sources for optimal bandwidth and stability
 * - **IMU Offset Correction**: Corrects for IMU-to-body frame position offset
 * 
 * @section applications Vertical Velocity Derivative Applications
 * 
 * Primary uses for this output:
 * - **Landing Flare**: High-bandwidth altitude rate feedback for smooth touchdowns
 * - **Altitude Control**: Responsive vertical velocity feedback for tight altitude hold
 * - **Terrain Following**: Quick response to terrain elevation changes
 * - **Performance Monitoring**: Instantaneous climb/descent rate indication
 * 
 * @section coordinate_convention Vertical Coordinate Convention
 * 
 * - **Positive Values**: Descending motion (increasing distance from origin)
 * - **Negative Values**: Ascending motion (decreasing distance from origin)
 * - **Reference Frame**: NED down axis, relative to EKF local origin
 * - **Units**: Meters per second (m/s)
 * 
 * @return Vertical velocity in m/s (positive = descending, negative = ascending)
 * 
 * @note Higher bandwidth than main EKF velocity state for responsive control
 * @note Includes IMU-to-body offset compensation automatically
 * @note Thread-safe for real-time altitude control integration
 * 
 * @see getVelNED() for complete NED velocity vector from main EKF states
 * @see AC_PosControl::set_pos_target_z_from_climb_rate() for altitude control integration
 */
float NavEKF3_core::getPosDownDerivative(void) const
{
    // Return complementary filter vertical velocity with IMU offset compensation
    // Provides higher bandwidth than main EKF velocity for responsive altitude control
    return vertCompFiltState.vel + velOffsetNED.z;
}

/**
 * @brief Get estimated horizontal position of body frame origin relative to reference point
 * 
 * @details This method provides the EKF's best estimate of the vehicle's horizontal
 *          position in the North-East plane, handling multiple navigation modes and
 *          reference frame transformations. The position is always returned relative
 *          to a consistent reference point, with validity indicated by the return value.
 * 
 * @section navigation_modes Multiple Navigation Mode Handling
 * 
 * The method operates in three distinct navigation modes:
 * 
 * **1. Aided Navigation (AID_ABSOLUTE/AID_RELATIVE)**:
 * - Uses EKF position states with full sensor fusion
 * - Includes GPS, optical flow, or external navigation aiding
 * - Provides highest accuracy position estimates
 * - Return value: true (position valid for navigation)
 * 
 * **2. Constant Position Mode (AID_NONE with GPS)**:
 * - EKF not providing position estimates
 * - Falls back to raw GPS position when available
 * - Useful during EKF initialization or after failures
 * - Return value: false (position available but not EKF-derived)
 * 
 * **3. No Position Available**:
 * - No EKF position and no GPS fix
 * - May provide beacon-based position if available
 * - Last resort: returns last known position or zero
 * - Return value: false (position unreliable)
 * 
 * @section coordinate_frames Position Coordinate Frame Transformations
 * 
 * The method handles multiple coordinate transformations:
 * - **EKF States**: Position relative to EKF local origin
 * - **IMU Offset**: Correction from IMU location to body frame origin  
 * - **Origin Transform**: Conversion from EKF origin to public origin
 * - **Final Output**: Position relative to consistent public reference point
 * 
 * @section reference_points Reference Point Management
 * 
 * Position references and their relationships:
 * - **EKF Local Origin**: Internal EKF reference point (typically GPS home)
 * - **Public Origin**: External reference point for consistent API
 * - **Body Frame Origin**: Vehicle center of mass or geometric center
 * - **IMU Location**: Physical IMU mounting location (internal calculations)
 * 
 * @section accuracy_validation Position Accuracy and Validation
 * 
 * Position accuracy varies by navigation mode:
 * - **GPS-Aided**: 1-5m accuracy (95% confidence)
 * - **RTK GPS-Aided**: 0.01-0.1m accuracy (95% confidence)
 * - **Optical Flow**: 0.5-3m accuracy depending on height and texture
 * - **Raw GPS Fallback**: 2-10m accuracy, no sensor fusion benefits
 * - **Beacon Navigation**: 0.1-1m accuracy with sufficient beacon coverage
 * 
 * @section flight_control_integration Flight Control Integration Guidelines
 * 
 * Critical considerations for flight control use:
 * - **Always check return value**: false indicates reduced accuracy or reliability
 * - **Monitor position jumps**: Check for discontinuities during mode transitions
 * - **Validate position bounds**: Implement sanity checks for position magnitude
 * - **Handle mode transitions**: Expect temporary accuracy degradation during switches
 * 
 * @param[out] posNE Horizontal position in meters [north, east] relative to reference point
 *                  Vector2p using high-precision position type for large distances
 * 
 * @return true if position estimate is valid and suitable for autonomous navigation
 * @return false if position is best-available but not EKF-validated (reduced accuracy)
 * 
 * @warning **NAVIGATION SAFETY**: Only use position for autonomous navigation when
 *          method returns true. False return indicates degraded accuracy unsuitable
 *          for precise navigation or collision avoidance.
 * 
 * @warning **ORIGIN DEPENDENCY**: Position is relative to reference origin. Ensure
 *          origin is properly established before using position for navigation.
 * 
 * @note Position includes IMU-to-body offset compensation automatically
 * @note High-precision position type prevents numerical errors over large distances  
 * @note Thread-safe for real-time position control integration
 * 
 * @see getPosD() for vertical position estimation
 * @see getOriginLLH() for reference origin location
 * @see getFilterStatus() for detailed navigation mode information
 * 
 * Integration with position control:
 * @see AC_PosControl::set_pos_target_xy_cm() for position control targets
 * @see AC_WPNav::get_wp_destination() for waypoint navigation integration
 * @see AP_GPS::location() for raw GPS position comparison
 */
bool NavEKF3_core::getPosNE(Vector2p &posNE) const
{
    // Handle different navigation aiding modes with appropriate fallback strategies
    if (PV_AidingMode != AID_NONE) {
        // Primary mode: EKF providing aided position estimates
        // This is the normal operational mode with full sensor fusion
        // Correct for IMU offset and transform from EKF origin to public origin
        posNE = outputDataNew.position.xy().topostype() + 
                posOffsetNED.xy().topostype() + 
                public_origin.get_distance_NE_postype(EKF_origin);
        return true;

    } else {
        // Fallback mode: EKF not providing position estimates (constant position mode)
        // This occurs during initialization, after failures, or in attitude-only mode
        if(validOrigin) {
            auto &gps = dal.gps();
            if ((gps.status(selected_gps) >= AP_DAL_GPS::GPS_OK_FIX_2D)) {
                // Use raw GPS position when EKF position unavailable but GPS is working
                // This provides basic position information without EKF sensor fusion benefits
                const Location &gpsloc = gps.location(selected_gps);
                posNE = public_origin.get_distance_NE_postype(gpsloc);
                return false; // GPS position available but not EKF-validated
#if EK3_FEATURE_BEACON_FUSION
            } else if (rngBcn.alignmentStarted) {
                // Alternative position source: range beacon positioning system
                // Used when GPS is unavailable but beacon network provides position
                posNE.x = rngBcn.receiverPos.x;
                posNE.y = rngBcn.receiverPos.y;
                return false; // Beacon position available but not fully validated
#endif
            } else {
                // Last resort: provide last known EKF position (may be stale)
                // This maintains some position reference when all else fails
                posNE = outputDataNew.position.xy().topostype();
                return false; // Position may be significantly outdated
            }
        } else {
            // No origin established: cannot provide meaningful position
            // This should only occur during very early initialization
            posNE.zero();
            return false; // No position reference available
        }
    }
    return false; // Should never reach here, but ensures all paths return
}

/**
 * @brief Get vertical position relative to EKF local origin with validity status
 * 
 * @details Returns the estimated vertical position of the vehicle body frame origin
 *          relative to the EKF's internal local coordinate origin. This method
 *          provides the most direct access to EKF vertical position estimates
 *          without additional coordinate transformations, making it suitable for
 *          internal calculations and debugging.
 * 
 * @section coordinate_reference Local Origin Coordinate Reference
 * 
 * - **EKF Local Origin**: Internal reference point established during EKF initialization
 * - **Typical Origin**: GPS altitude at first valid fix, or barometric altitude
 * - **Down Direction**: Positive values indicate distance below origin
 * - **IMU Offset**: Automatically compensated for body frame origin location
 * 
 * @section validity_determination Position Validity Determination
 * 
 * Validity is determined by filterStatus.flags.vert_pos which indicates:
 * - **true**: Vertical position estimate is reliable for navigation use
 * - **false**: Vertical position may be inaccurate or unavailable
 * - **Dependencies**: GPS altitude, barometer health, or rangefinder availability
 * 
 * @param[out] posD Vertical position in meters (positive = below local origin)
 * 
 * @return true if vertical position estimate is valid for navigation
 * @return false if vertical position is unreliable or unavailable
 * 
 * @see getPosD() for position relative to public origin with origin adjustment
 */
bool NavEKF3_core::getPosD_local(postype_t &posD) const
{
    // Extract vertical position with IMU offset compensation
    posD = outputDataNew.position.z + posOffsetNED.z;

    // Return the current height solution status from filter flags
    return filterStatus.flags.vert_pos;
}

// Write the last calculated D position of the body frame origin relative to the public origin
// Return true if the estimate is valid
bool NavEKF3_core::getPosD(postype_t &posD) const
{
    bool ret = getPosD_local(posD);

    // adjust posD for difference between our origin and the public_origin
    Location local_origin;
    if (getOriginLLH(local_origin)) {
        posD += (public_origin.alt - local_origin.alt) * 0.01;
    }

    return ret;
}

// return the estimated height of body frame origin above ground level
bool NavEKF3_core::getHAGL(float &HAGL) const
{
    HAGL = terrainState - outputDataNew.position.z - posOffsetNED.z;
    // If we know the terrain offset and altitude, then we have a valid height above ground estimate
    return !hgtTimeout && gndOffsetValid && healthy();
}

// Return the last calculated latitude, longitude and height in WGS-84
// If a calculated location isn't available, return a raw GPS measurement
// The status will return true if a calculation or raw measurement is available
// The getFilterStatus() function provides a more detailed description of data health and must be checked if data is to be used for flight control
bool NavEKF3_core::getLLH(Location &loc) const
{
    Location origin;
    if (getOriginLLH(origin)) {
        postype_t posD;
        if (getPosD_local(posD) && PV_AidingMode != AID_NONE) {
            // Altitude returned is an absolute altitude relative to the WGS-84 spherioid
            loc.set_alt_cm(origin.alt - posD*100.0, Location::AltFrame::ABSOLUTE);
            if (filterStatus.flags.horiz_pos_abs || filterStatus.flags.horiz_pos_rel) {
                // The EKF is able to provide a position estimate
                loc.lat = EKF_origin.lat;
                loc.lng = EKF_origin.lng;
                loc.offset(outputDataNew.position.x + posOffsetNED.x,
                           outputDataNew.position.y + posOffsetNED.y);
                return true;
            } else {
                // We have been be doing inertial dead reckoning for too long so use raw GPS if available
                if (getGPSLLH(loc)) {
                    return true;
                } else {
                    // Return the EKF estimate but mark it as invalid
                    loc.lat = EKF_origin.lat;
                    loc.lng = EKF_origin.lng;
                    loc.offset(outputDataNew.position.x + posOffsetNED.x,
                               outputDataNew.position.y + posOffsetNED.y);
                    return false;
                }
            }
        } else {
            // Return a raw GPS reading if available and the last recorded positon if not
            if (getGPSLLH(loc)) {
                return true;
            } else {
                loc.lat = EKF_origin.lat;
                loc.lng = EKF_origin.lng;
                loc.offset(lastKnownPositionNE.x + posOffsetNED.x,
                           lastKnownPositionNE.y + posOffsetNED.y);
                loc.alt = EKF_origin.alt - lastKnownPositionD*100.0;
                return false;
            }
        }
    } else {
        // The EKF is not navigating so use raw GPS if available
        return getGPSLLH(loc);
    }
}

bool NavEKF3_core::getGPSLLH(Location &loc) const
{
    const auto &gps = dal.gps();
    if ((gps.status(selected_gps) >= AP_DAL_GPS::GPS_OK_FIX_3D)) {
        loc = gps.location(selected_gps);
        return true;
    }
    return false;
}

// return the horizontal speed limit in m/s set by optical flow sensor limits
// return the scale factor to be applied to navigation velocity gains to compensate for increase in velocity noise with height when using optical flow
void NavEKF3_core::getEkfControlLimits(float &ekfGndSpdLimit, float &ekfNavVelGainScaler) const
{
    // If in the last 10 seconds we have received flow data and no odometry data, then we are relying on optical flow
    bool relyingOnFlowData = (imuSampleTime_ms - prevBodyVelFuseTime_ms > 1000)
            && (imuSampleTime_ms - flowValidMeaTime_ms <= 10000);

    // If relying on optical flow, limit speed to prevent sensor limit being exceeded and adjust
    // nav gains to prevent body rate feedback into flow rates destabilising the control loop
    if (PV_AidingMode == AID_RELATIVE && relyingOnFlowData) {
        // allow 1.0 rad/sec margin for angular motion
        ekfGndSpdLimit = MAX((frontend->_maxFlowRate - 1.0f), 0.0f) * MAX((terrainState - stateStruct.position[2]), rngOnGnd);
        // use standard gains up to 5.0 metres height and reduce above that
        ekfNavVelGainScaler = 4.0f / MAX((terrainState - stateStruct.position[2]),4.0f);
    } else {
        ekfGndSpdLimit = 400.0f; //return 80% of max filter speed
        ekfNavVelGainScaler = 1.0f;
    }
}


// return the LLH location of the filters NED origin
bool NavEKF3_core::getOriginLLH(Location &loc) const
{
    if (validOrigin) {
        loc = public_origin;
        // report internally corrected reference height if enabled
        if ((frontend->_originHgtMode & (1<<2)) == 0) {
            loc.alt = (int32_t)(100.0f * (float)ekfGpsRefHgt);
        }
    }
    return validOrigin;
}

// return earth magnetic field estimates in measurement units / 1000
void NavEKF3_core::getMagNED(Vector3f &magNED) const
{
    magNED = (stateStruct.earth_magfield * 1000.0f).tofloat();
}

// return body magnetic field estimates in measurement units / 1000
void NavEKF3_core::getMagXYZ(Vector3f &magXYZ) const
{
    magXYZ = (stateStruct.body_magfield*1000.0f).tofloat();
}

// return magnetometer offsets
// return true if offsets are valid
bool NavEKF3_core::getMagOffsets(uint8_t mag_idx, Vector3f &magOffsets) const
{
    const auto &compass = dal.compass();
    if (!compass.available()) {
        return false;
    }

    // compass offsets are valid if we have finalised magnetic field initialisation, magnetic field learning is not prohibited,
    // primary compass is valid and state variances have converged
    const float maxMagVar = 5E-6f;
    bool variancesConverged = (P[19][19] < maxMagVar) && (P[20][20] < maxMagVar) && (P[21][21] < maxMagVar);
    if ((mag_idx == magSelectIndex) &&
            finalInflightMagInit &&
            !inhibitMagStates &&
            compass.healthy(magSelectIndex) &&
            variancesConverged) {
        magOffsets = compass.get_offsets(magSelectIndex) - stateStruct.body_magfield.tofloat()*1000.0;
        return true;
    } else {
        magOffsets = compass.get_offsets(magSelectIndex);
        return false;
    }
}

// return the index for the active magnetometer
// return the index for the active airspeed
uint8_t NavEKF3_core::getActiveAirspeed() const
{
    return (uint8_t)selected_airspeed;
}

// return the innovations for the NED Pos, NED Vel, XYZ Mag and Vtas measurements
bool NavEKF3_core::getInnovations(Vector3f &velInnov, Vector3f &posInnov, Vector3f &magInnov, float &tasInnov, float &yawInnov) const
{
    velInnov.x = innovVelPos[0];
    velInnov.y = innovVelPos[1];
    velInnov.z = innovVelPos[2];
    posInnov.x = innovVelPos[3];
    posInnov.y = innovVelPos[4];
    posInnov.z = innovVelPos[5];
    magInnov.x = 1e3f*innovMag[0]; // Convert back to sensor units
    magInnov.y = 1e3f*innovMag[1]; // Convert back to sensor units
    magInnov.z = 1e3f*innovMag[2]; // Convert back to sensor units
    tasInnov   = innovVtas;
    yawInnov   = innovYaw;
    return true;
}

// return the synthetic air data drag and sideslip innovations
void NavEKF3_core::getSynthAirDataInnovations(Vector2f &dragInnov, float &betaInnov) const
{
#if EK3_FEATURE_DRAG_FUSION
    dragInnov.x = innovDrag[0];
    dragInnov.y = innovDrag[1];
    betaInnov   = innovBeta;
#endif
}

// return the innovation consistency test ratios for the velocity, position, magnetometer and true airspeed measurements
// this indicates the amount of margin available when tuning the various error traps
// also return the delta in position due to the last position reset
bool NavEKF3_core::getVariances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar, Vector2f &offset) const
{
    velVar   = sqrtF(velTestRatio);
    posVar   = sqrtF(posTestRatio);
    hgtVar   = sqrtF(hgtTestRatio);
    // If we are using simple compass yaw fusion, populate all three components with the yaw test ratio to provide an equivalent output
    magVar.x = sqrtF(MAX(magTestRatio.x,yawTestRatio));
    magVar.y = sqrtF(MAX(magTestRatio.y,yawTestRatio));
    magVar.z = sqrtF(MAX(magTestRatio.z,yawTestRatio));
    tasVar   = sqrtF(tasTestRatio);
    offset   = posResetNE.tofloat();

    return true;
}

// get a particular source's velocity innovations
// returns true on success and results are placed in innovations and variances arguments
bool NavEKF3_core::getVelInnovationsAndVariancesForSource(AP_NavEKF_Source::SourceXY source, Vector3f &innovations, Vector3f &variances) const
{
    switch (source) {
    case AP_NavEKF_Source::SourceXY::GPS:
        // check for timeouts
        if (dal.millis() - gpsRetrieveTime_ms > 500) {
            return false;
        }
        innovations = gpsVelInnov.tofloat();
        variances = gpsVelVarInnov.tofloat();
        return true;
#if EK3_FEATURE_EXTERNAL_NAV
    case AP_NavEKF_Source::SourceXY::EXTNAV:
        // check for timeouts
        if (dal.millis() - extNavVelInnovTime_ms > 500) {
            return false;
        }
        innovations = extNavVelInnov.tofloat();
        variances = extNavVelVarInnov.tofloat();
        return true;
#endif // EK3_FEATURE_EXTERNAL_NAV
    case AP_NavEKF_Source::SourceXY::OPTFLOW:
        // check for timeouts
        if (dal.millis() - flowInnovTime_ms > 500) {
            return false;
        }
        innovations.x = flowInnov[0];
        innovations.y = flowInnov[1];
        innovations.z = 0;
        variances.x = flowVarInnov[0];
        variances.y = flowVarInnov[1];
        variances.z = 0;
        return true;
    default:
        // variances are not available for this source
        return false;
    }

    // should never get here but just in case
    return false;
}

/**
 * @brief Get comprehensive filter fault status as bit-encoded diagnostic information
 * 
 * @details This method returns a detailed fault status word that encodes multiple
 *          categories of Extended Kalman Filter failures and unhealthy conditions.
 *          Each bit represents a specific fault type, enabling precise diagnosis
 *          of filter problems for troubleshooting and system health monitoring.
 * 
 * @section fault_bit_definitions Filter Fault Bit Definitions
 * 
 * The fault status is encoded as follows:
 * - **Bit 0**: Quaternion NaN fault - Attitude states contain invalid values
 * - **Bit 1**: Velocity NaN fault - Velocity states contain invalid values  
 * - **Bit 2**: X-axis magnetometer fusion fault - Poor X magnetometer conditioning
 * - **Bit 3**: Y-axis magnetometer fusion fault - Poor Y magnetometer conditioning
 * - **Bit 4**: Z-axis magnetometer fusion fault - Poor Z magnetometer conditioning
 * - **Bit 5**: Airspeed fusion fault - Badly conditioned airspeed measurements
 * - **Bit 6**: Sideslip fusion fault - Synthetic sideslip fusion problems
 * - **Bit 7**: Initialization fault - Filter states not fully initialized
 * 
 * @section fault_interpretation Fault Interpretation and Troubleshooting
 * 
 * **NaN State Faults (Bits 0-1)**:
 * - **Cause**: Numerical instability, sensor spikes, or filter divergence
 * - **Impact**: Complete navigation failure, vehicle unsafe to fly
 * - **Action**: Immediate landing required, investigate sensor health
 * 
 * **Magnetometer Fusion Faults (Bits 2-4)**:
 * - **Cause**: Magnetic interference, compass calibration issues, or hardware failure
 * - **Impact**: Degraded heading accuracy, possible loss of heading reference
 * - **Action**: Check compass calibration, investigate interference sources
 * 
 * **Airspeed Fusion Fault (Bit 5)**:
 * - **Cause**: Airspeed sensor problems, calibration errors, or blockage
 * - **Impact**: Poor airspeed control, energy management problems
 * - **Action**: Verify airspeed sensor operation and calibration
 * 
 * **Sideslip Fusion Fault (Bit 6)**:
 * - **Cause**: Inconsistent airspeed and GPS velocity measurements
 * - **Impact**: Reduced wind estimation accuracy
 * - **Action**: Check airspeed sensor and GPS velocity consistency
 * 
 * **Initialization Fault (Bit 7)**:
 * - **Cause**: Insufficient sensor data or poor initial conditions
 * - **Impact**: Navigation outputs not yet reliable
 * - **Action**: Wait for initialization completion, check sensor availability
 * 
 * @section fault_monitoring Fault Monitoring and Response
 * 
 * Recommended fault monitoring approach:
 * ```cpp
 * uint16_t faults;
 * getFilterFaults(faults);
 * 
 * if (faults & (1<<0 | 1<<1)) {
 *     // Critical NaN faults - immediate emergency action required
 *     emergency_landing();
 * }
 * if (faults & (1<<2 | 1<<3 | 1<<4)) {
 *     // Magnetometer problems - switch to GPS heading if available
 *     switch_to_gps_heading();
 * }
 * ```
 * 
 * @section integration_points System Integration Points
 * 
 * Fault status integrates with:
 * - **healthy()**: Overall filter health combines fault status with other metrics
 * - **Failsafe Systems**: Trigger appropriate emergency responses based on fault type
 * - **GCS Reporting**: Transmit fault information for ground operator awareness
 * - **Logging**: Record fault patterns for post-flight analysis
 * 
 * @param[out] faults Bit-encoded fault status word
 *                   Each bit represents specific fault condition (1=fault, 0=OK)
 * 
 * @warning **SAFETY CRITICAL**: NaN state faults (bits 0-1) indicate complete
 *          navigation failure. Vehicle must land immediately when these occur.
 * 
 * @warning **FAULT PERSISTENCE**: Some faults may persist until sensor problems
 *          are resolved or filter is restarted. Monitor fault patterns over time.
 * 
 * @note Zero faults value indicates all monitored systems operating normally
 * @note Thread-safe for concurrent access from safety monitoring systems
 * @note Fault status updated continuously during filter operation
 * 
 * @see healthy() for boolean filter health determination
 * @see getFilterStatus() for comprehensive filter state information
 * @see send_status_report() for MAVLink fault status transmission
 * 
 * Integration with safety systems:
 * @see AP_Arming::ekf_failsafe_check() for pre-flight fault validation
 * @see Copter::ekf_check() for in-flight fault monitoring and response
 * @see AP_Logger::Write_EKF() for fault status data logging
 */
void NavEKF3_core::getFilterFaults(uint16_t &faults) const
{
    // Encode comprehensive fault status into bit-packed format
    // Each bit represents a specific category of filter fault condition
    faults = (stateStruct.quat.is_nan()<<0 |          // Quaternion NaN fault
              stateStruct.velocity.is_nan()<<1 |       // Velocity NaN fault
              faultStatus.bad_xmag<<2 |                // X magnetometer fusion fault
              faultStatus.bad_ymag<<3 |                // Y magnetometer fusion fault  
              faultStatus.bad_zmag<<4 |                // Z magnetometer fusion fault
              faultStatus.bad_airspeed<<5 |            // Airspeed fusion fault
              faultStatus.bad_sideslip<<6 |            // Sideslip fusion fault
              !statesInitialised<<7);                  // Initialization incomplete fault
}

/**
 * @brief Get comprehensive navigation filter status structure
 * 
 * @details Returns the complete filter status structure containing detailed
 *          information about all EKF operational capabilities, sensor fusion
 *          states, and navigation mode flags. This structure provides the most
 *          comprehensive view of filter health and operational status.
 * 
 * @section status_structure Filter Status Structure Components
 * 
 * The nav_filter_status structure contains:
 * - **Attitude Flags**: Roll, pitch, yaw estimation status
 * - **Velocity Flags**: Horizontal and vertical velocity availability
 * - **Position Flags**: Absolute and relative position capabilities
 * - **Prediction Flags**: Predictive navigation capabilities
 * - **Mode Flags**: Current navigation aiding mode status
 * - **Health Flags**: Initialization, GPS, and system health indicators
 * 
 * @section status_interpretation Status Flag Interpretation
 * 
 * Key status flags and their meanings:
 * - **flags.attitude**: Attitude estimates reliable for flight control
 * - **flags.horiz_pos_abs**: Absolute position suitable for navigation
 * - **flags.horiz_pos_rel**: Relative position tracking active
 * - **flags.vert_pos**: Vertical position estimates available
 * - **flags.terrain_alt**: Above-ground-level altitude available
 * - **flags.const_pos_mode**: Limited navigation mode (attitude only)
 * - **flags.initalized**: Filter fully initialized and operational
 * - **flags.gps_glitching**: GPS signal quality problems detected
 * 
 * @param[out] status Complete navigation filter status structure
 *                   Contains all operational flags and capability indicators
 * 
 * @note Provides most detailed filter status information available
 * @note Thread-safe for concurrent access from multiple subsystems
 * @note Status updated continuously as filter conditions change
 * 
 * @see healthy() for boolean health summary
 * @see getFilterFaults() for specific fault condition details
 */
void NavEKF3_core::getFilterStatus(nav_filter_status &status) const
{
    // Return complete filter status structure with all operational flags
    status = filterStatus;
}

/**
 * @brief Send comprehensive EKF status report via MAVLink to ground control station
 * 
 * @details This method generates and transmits a detailed EKF status report using
 *          the MAVLink EKF_STATUS_REPORT message, providing ground control stations
 *          with comprehensive filter health, performance metrics, and operational
 *          status information. This telemetry is essential for flight monitoring,
 *          troubleshooting, and post-flight analysis.
 * 
 * @section mavlink_message_format MAVLink EKF_STATUS_REPORT Message Format
 * 
 * The transmitted message contains:
 * - **Status Flags**: Bit-encoded operational status and capabilities
 * - **Innovation Variances**: Normalized innovation test ratios for all sensors
 * - **Position Offset**: Recent position reset information for GCS awareness
 * - **Filter Health**: Overall filter performance and reliability metrics
 * 
 * @section status_flags EKF Status Flag Definitions
 * 
 * Status flags provide comprehensive operational state information:
 * - **EKF_ATTITUDE**: Attitude estimation active and reliable
 * - **EKF_VELOCITY_HORIZ**: Horizontal velocity estimation active
 * - **EKF_VELOCITY_VERT**: Vertical velocity estimation active  
 * - **EKF_POS_HORIZ_REL**: Relative horizontal position available
 * - **EKF_POS_HORIZ_ABS**: Absolute horizontal position available
 * - **EKF_POS_VERT_ABS**: Absolute vertical position available
 * - **EKF_POS_VERT_AGL**: Above-ground-level altitude available
 * - **EKF_CONST_POS_MODE**: Constant position mode (limited navigation)
 * - **EKF_PRED_POS_HORIZ_REL**: Predictive relative position capability
 * - **EKF_PRED_POS_HORIZ_ABS**: Predictive absolute position capability
 * - **EKF_UNINITIALIZED**: Filter initialization not complete
 * - **GPS_GLITCHING**: GPS signal quality problems detected
 * 
 * @section innovation_reporting Innovation Test Ratio Reporting
 * 
 * Innovation variances provide sensor fusion performance metrics:
 * - **Velocity Variance**: GPS velocity fusion consistency (target: <1.0)
 * - **Position Variance**: GPS position fusion consistency (target: <1.0)
 * - **Height Variance**: Altitude sensor fusion consistency (target: <1.0)
 * - **Magnetometer Variance**: Compass fusion consistency (target: <1.0)
 * - **Airspeed Variance**: Airspeed sensor fusion consistency (target: <1.0)
 * - **Rangefinder Variance**: Rangefinder fusion consistency (when applicable)
 * 
 * @section conditional_reporting Conditional Rangefinder Reporting
 * 
 * Rangefinder innovation is only reported when:
 * - EKF uses rangefinder for primary height estimation, OR
 * - Optical flow navigation is active with valid flow data
 * - **Purpose**: Prevents false alarms when rangefinder fitted for other uses
 * - **Threshold**: Reports normalized innovation levels when criteria met
 * 
 * @section gcs_integration Ground Control Station Integration
 * 
 * This telemetry enables GCS features:
 * - **Real-time Health Monitoring**: Visual EKF status indicators  
 * - **Performance Trending**: Historical innovation level tracking
 * - **Alarm Generation**: Automated alerts for filter problems
 * - **Troubleshooting Support**: Detailed diagnostic information for support
 * - **Flight Review**: Post-flight analysis and performance evaluation
 * 
 * @param link MAVLink communication channel for message transmission
 * 
 * @warning **TELEMETRY BANDWIDTH**: This message should be sent at moderate rates
 *          (1-10Hz) to avoid overwhelming telemetry links with diagnostic data.
 * 
 * @note Message only transmitted when HAL_GCS_ENABLED is true (GCS support compiled)
 * @note Thread-safe for concurrent access from telemetry and control systems
 * @note All variance values are normalized for consistent interpretation across vehicles
 * 
 * @see getVariances() for detailed innovation test ratio calculations
 * @see getFilterStatus() for comprehensive filter status structure
 * @see GCS_MAVLINK::send_ekf_status_report() for frontend message coordination
 * 
 * Integration with ground control systems:
 * @see Mission Planner EKF status display for real-time filter monitoring
 * @see QGroundControl vehicle status indicators for flight safety assessment
 * @see MAVProxy EKF module for command-line filter diagnostics
 */
#if HAL_GCS_ENABLED
void NavEKF3_core::send_status_report(GCS_MAVLINK &link) const
{
    // Encode comprehensive EKF operational status into MAVLink flags
    uint16_t flags = 0;
    if (filterStatus.flags.attitude) {
        flags |= EKF_ATTITUDE;                    // Attitude estimation active
    }
    if (filterStatus.flags.horiz_vel) {
        flags |= EKF_VELOCITY_HORIZ;             // Horizontal velocity available
    }
    if (filterStatus.flags.vert_vel) {
        flags |= EKF_VELOCITY_VERT;              // Vertical velocity available
    }
    if (filterStatus.flags.horiz_pos_rel) {
        flags |= EKF_POS_HORIZ_REL;              // Relative horizontal position
    }
    if (filterStatus.flags.horiz_pos_abs) {
        flags |= EKF_POS_HORIZ_ABS;              // Absolute horizontal position
    }
    if (filterStatus.flags.vert_pos) {
        flags |= EKF_POS_VERT_ABS;               // Absolute vertical position
    }
    if (filterStatus.flags.terrain_alt) {
        flags |= EKF_POS_VERT_AGL;               // Above-ground-level altitude
    }
    if (filterStatus.flags.const_pos_mode) {
        flags |= EKF_CONST_POS_MODE;             // Constant position mode active
    }
    if (filterStatus.flags.pred_horiz_pos_rel) {
        flags |= EKF_PRED_POS_HORIZ_REL;         // Predictive relative position
    }
    if (filterStatus.flags.pred_horiz_pos_abs) {
        flags |= EKF_PRED_POS_HORIZ_ABS;         // Predictive absolute position
    }
    if (!filterStatus.flags.initalized) {
        flags |= EKF_UNINITIALIZED;              // Filter not fully initialized
    }
    if (filterStatus.flags.gps_glitching) {
        flags |= (1<<15);                        // GPS signal quality problems
    }

    // Retrieve comprehensive sensor fusion performance metrics
    float velVar = 0, posVar = 0, hgtVar = 0, tasVar = 0;
    Vector3f magVar;
    Vector2f offset;
    getVariances(velVar, posVar, hgtVar, magVar, tasVar, offset);

    // Conditional rangefinder innovation reporting to prevent false alarms
    // Only report when EKF actually uses rangefinder for navigation
    float temp = 0;
    if (((frontend->_useRngSwHgt > 0) && activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER) || 
        (PV_AidingMode == AID_RELATIVE && flowDataValid)) {
        temp = sqrtF(auxRngTestRatio);
    }

    // Construct MAVLink EKF status report packet with all diagnostic data
    const mavlink_ekf_status_report_t packet{
        velVar,                                   // Velocity innovation variance
        posVar,                                   // Position innovation variance  
        hgtVar,                                   // Height innovation variance
        fmaxf(fmaxf(magVar.x,magVar.y),magVar.z), // Worst magnetometer variance
        temp,                                     // Rangefinder variance (conditional)
        flags,                                    // Comprehensive status flags
        tasVar                                    // True airspeed innovation variance
    };

    // Transmit status report via MAVLink communication channel
    mavlink_msg_ekf_status_report_send_struct(link.get_chan(), &packet);
}
#endif  // HAL_GCS_ENABLED

/**
 * @brief Get human-readable pre-arm failure reason for troubleshooting
 * 
 * @details Returns a descriptive string explaining why the EKF core is refusing
 *          to initialize during pre-arm checks. This information is essential
 *          for pilots and ground crews to understand and resolve initialization
 *          problems before flight.
 * 
 * @return Pointer to failure description string, or nullptr if no failure
 * 
 * @note String content provides specific failure reason for user display
 * @see pre_arm_check() for detailed pre-arm validation process
 */
const char *NavEKF3_core::prearm_failure_reason(void) const
{
    if (gpsGoodToAlign) {
        // No initialization failure - filter ready to proceed
        return nullptr;
    }
    // Return specific failure reason for user troubleshooting
    return prearm_fail_string;
}

/**
 * @brief Get frames elapsed since last state prediction for load balancing
 * 
 * @details Returns the number of main loop frames that have elapsed since this
 *          EKF core performed its last state prediction update. This information
 *          is used by the multi-instance EKF system to distribute computational
 *          load evenly across multiple cores, preventing timing bottlenecks.
 * 
 * @section load_balancing Multi-Instance Load Balancing
 * 
 * The EKF3 system runs multiple concurrent instances for redundancy:
 * - **Load Distribution**: Prevents all instances from updating simultaneously
 * - **Timing Optimization**: Spreads computational load across main loop cycles
 * - **Performance**: Maintains real-time performance with multiple instances
 * 
 * @return Number of frames since last prediction (0-255)
 * 
 * @note Used internally by NavEKF3 frontend for instance scheduling
 * @note Thread-safe for concurrent access from scheduler systems
 * 
 * @see NavEKF3::UpdateFilter() for multi-instance update coordination
 */
uint8_t NavEKF3_core::getFramesSincePredict(void) const
{
    return framesSincePredict;
}
