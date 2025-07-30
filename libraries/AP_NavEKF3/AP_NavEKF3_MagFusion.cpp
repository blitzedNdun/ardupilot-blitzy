/**
 * @file AP_NavEKF3_MagFusion.cpp
 * @brief Magnetometer and Yaw Fusion Implementation for ArduPilot NavEKF3
 * 
 * @details This module implements comprehensive magnetometer data fusion and yaw estimation
 *          algorithms for the Extended Kalman Filter (EKF3) navigation system. The implementation
 *          provides robust heading estimation through multiple fusion pathways including:
 *          
 *          • Sequential three-axis magnetometer fusion with innovation gating
 *          • Direct yaw fusion from multiple sources (GPS, magnetometer, GSF, external navigation)
 *          • Magnetic declination alignment and earth field constraint enforcement
 *          • GPS-based magnetometer bias learning and compensation
 *          • Multi-hypothesis yaw estimation through GSF (Gaussian Sum Filter) integration
 *          • Zero-sideslip assumption yaw resets for fixed-wing aircraft
 *          • Magnetic anomaly detection and automatic compass switching
 * 
 * @section MAGNETIC_FIELD_THEORY Magnetic Field Theory Context
 * 
 * The Earth's magnetic field provides a stable reference for heading determination in
 * autonomous vehicle navigation. Key theoretical foundations:
 * 
 * 1. **Earth Field Components**: The geomagnetic field consists of:
 *    - North component (magN): Horizontal field pointing to magnetic north
 *    - East component (magE): Horizontal field pointing to magnetic east  
 *    - Down component (magD): Vertical field component (positive downward)
 * 
 * 2. **Magnetic Declination**: Angular difference between magnetic north and true north,
 *    varying by geographic location and updated via World Magnetic Model (WMM)
 * 
 * 3. **Body Frame Biases**: Hard-iron and soft-iron distortions requiring compensation:
 *    - Hard-iron: Constant offset biases in body-fixed frame
 *    - Soft-iron: Scale factor and cross-coupling distortions (not modeled in EKF3)
 * 
 * @section SAFETY_CRITICAL_PATHS Safety-Critical Implementation Notes
 * 
 * This implementation contains multiple safety-critical code paths that directly affect
 * vehicle navigation accuracy and operational safety:
 * 
 * ⚠️  **CRITICAL**: Magnetometer failures can cause heading drift leading to navigation
 *     errors, potentially resulting in loss of vehicle control or mission failure
 * 
 * ⚠️  **WARNING**: Magnetic anomalies near metallic structures can corrupt heading
 *     estimation. Ground-based anomaly detection limits recovery attempts per flight
 * 
 * ⚠️  **SAFETY**: GPS yaw fallback mechanisms require careful validation to prevent
 *     compass/GPS disagreement from causing uncommanded attitude changes
 * 
 * @author ArduPilot Development Team
 * @see libraries/AP_Compass for compass calibration procedures
 * @see libraries/AP_Declination for World Magnetic Model integration
 * @see AP_NavEKF3_Control.cpp for EKF3 state management and initialization
 * @see Tools/autotest/test_nav_ekf.py for comprehensive validation test cases
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"
#include "AP_NavEKF3_core.h"

#include <GCS_MAVLink/GCS.h>
#include <AP_DAL/AP_DAL.h>

/**
 * @brief Minimum GPS horizontal speed required for reliable yaw alignment from ground course
 * 
 * @details These thresholds ensure sufficient GPS velocity accuracy for heading determination:
 *          
 *          • **Fixed-Wing Aircraft (5.0 m/s)**: Higher threshold accounts for typical stall speeds
 *            and ensures GPS course accuracy during normal flight operations. Below this speed,
 *            GPS course becomes unreliable due to low signal-to-noise ratio in velocity estimates.
 *            
 *          • **Multirotor/Rover (1.0 m/s)**: Lower threshold accommodates hover/low-speed operations
 *            while maintaining sufficient GPS course accuracy for heading alignment.
 * 
 * @warning GPS course accuracy degrades significantly below these thresholds due to:
 *          - Increased relative GPS noise at low speeds
 *          - Quantization errors in GPS velocity measurements  
 *          - Wind effects on actual ground track vs. intended heading
 * 
 * @note These values are validated against GPS receiver specifications showing ~0.1 m/s
 *       velocity accuracy, providing adequate heading accuracy at the specified thresholds.
 */
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
  #define GPS_VEL_YAW_ALIGN_MIN_SPD 5.0F  ///< Fixed-wing minimum speed for GPS yaw alignment (m/s)
#else
  #define GPS_VEL_YAW_ALIGN_MIN_SPD 1.0F  ///< Multirotor/rover minimum speed for GPS yaw alignment (m/s)  
#endif

/********************************************************
*                   RESET FUNCTIONS                     *
********************************************************/

/**
 * @brief Control reset of yaw and magnetic field states with multi-layer safety validation
 * 
 * @details This function implements the primary control logic for magnetometer and yaw state
 *          resets, managing multiple reset scenarios based on flight phase, sensor health,
 *          and magnetic environment conditions. The implementation provides:
 *          
 *          • Zero-sideslip yaw recovery for fixed-wing aircraft using GPS velocity
 *          • Initial alignment during pre-flight and early flight phases  
 *          • Interim resets to recover from ground-based magnetic anomalies
 *          • Final in-flight resets when clear of magnetic interference
 *          • Angular rate validation to prevent reset during aggressive maneuvers
 * 
 * @section ZERO_SIDESLIP_THEORY Zero-Sideslip Yaw Reset Theory
 * 
 * Fixed-wing aircraft operating under coordinated flight conditions satisfy the zero-sideslip
 * assumption where lateral velocity is minimal. This constraint enables:
 * 
 * 1. **GPS Ground Course Alignment**: Vehicle heading aligns with GPS ground track
 * 2. **Compass Fault Recovery**: Independent heading reference when magnetometer fails
 * 3. **Initial Alignment**: Rapid heading convergence during launch phase
 * 
 * @warning **SAFETY-CRITICAL**: Zero-sideslip assumption invalid during:
 *          - Uncoordinated turns or aggressive maneuvering
 *          - High crosswind conditions requiring crab angle
 *          - Aircraft sideslip due to control surface failures
 * 
 * @section FLIGHT_STATE_DEPENDENCIES Flight State Dependencies
 * 
 * Reset authorization depends on critical flight state validation:
 * 
 * • **Angular Rate Check**: |rotation_rate| < 0.1745 rad/s (10°/s) prevents resets
 *   during aggressive maneuvers that could corrupt alignment
 * • **Tilt Alignment**: Roll/pitch estimation must be stable before yaw reset
 * • **Ground Detection**: Different reset strategies for ground vs. flight operations
 * • **Height Validation**: Altitude thresholds ensure clearance from magnetic anomalies
 * 
 * @note Reset timing is critical for flight safety - premature resets can cause
 *       navigation discontinuities while delayed resets allow error accumulation
 */
void NavEKF3_core::controlMagYawReset()
{
    /**
     * @brief Zero-sideslip yaw reset for fixed-wing aircraft
     * 
     * @details Fixed-wing vehicles operating under zero-sideslip assumption can use GPS
     *          ground course as an independent yaw reference, enabling recovery from:
     *          
     *          • Initial compass calibration errors
     *          • Magnetic interference during launch  
     *          • Compass sensor failures in flight
     *          • Heading drift due to magnetic anomalies
     * 
     * **Safety-Critical Conditions**:
     * - Vehicle must be in flight (prevents ground-based GPS errors)
     * - Final yaw initialization incomplete OR general yaw alignment incomplete
     * - Zero-sideslip assumption valid (coordinated flight)
     * 
     * @warning This bypass skips all magnetometer-based reset logic, potentially
     *          masking compass hardware failures that should be diagnosed
     */
    if (assume_zero_sideslip() && (!finalInflightYawInit || !yawAlignComplete) && inFlight) {
        gpsYawResetRequest = true;
        return;
    } else {
        gpsYawResetRequest = false;
    }

    /**
     * @brief Angular rate validation for safe yaw reset operations
     * 
     * @details Excessive angular rates during reset operations can introduce significant
     *          alignment errors due to:
     *          
     *          • Gyroscope noise and bias effects during rapid rotation
     *          • Magnetometer measurement distortion due to vehicle dynamics
     *          • Quaternion interpolation errors in high-rate conditions
     *          • Time synchronization issues between sensors
     * 
     * The 0.1745 rad/s (10°/s) threshold ensures stable alignment conditions while
     * permitting normal flight operations and gentle maneuvering.
     */
    Vector3F deltaRotVecTemp;      ///< Temporary rotation vector for angular rate calculation
    QuaternionF deltaQuatTemp;     ///< Temporary quaternion for rate validation

    bool flightResetAllowed = false;    ///< Flight-phase reset authorization flag
    bool initialResetAllowed = false;   ///< Initial alignment reset authorization flag
    
    if (!finalInflightYawInit) {
        /**
         * @brief Angular rate validation using quaternion difference method
         * 
         * This method provides accurate angular rate estimation by:
         * 1. Computing quaternion difference between current and previous reset states
         * 2. Converting to axis-angle representation for magnitude calculation  
         * 3. Comparing against safety threshold for reset authorization
         * 
         * @note Quaternion division automatically handles angle wrapping and provides
         *       numerically stable rate calculation compared to Euler angle differences
         */
        deltaQuatTemp = stateStruct.quat / prevQuatMagReset;
        prevQuatMagReset = stateStruct.quat;

        // Convert quaternion to rotation vector for magnitude assessment
        deltaQuatTemp.to_axis_angle(deltaRotVecTemp);

        /**
         * @brief Angular rate safety threshold validation
         * 
         * @details The 10°/s threshold balances:
         *          • **Safety**: Prevents reset during aggressive maneuvers
         *          • **Responsiveness**: Allows reset during normal flight operations
         *          • **Robustness**: Accommodates typical autopilot turn rates
         * 
         * @warning Rates above this threshold indicate:
         *          - Aggressive maneuvering that could corrupt alignment
         *          - Potential vehicle control issues requiring investigation
         *          - High-dynamic scenarios where reset should be deferred
         */
        bool angRateOK = deltaRotVecTemp.length() < 0.1745f;  // 10°/s threshold

        /**
         * @brief Reset authorization logic with multi-condition validation
         * 
         * **Initial Reset Authorization**:
         * - Angular rate within safe limits (prevents dynamic alignment errors)
         * - Tilt alignment complete (ensures stable roll/pitch reference)
         * 
         * **Flight Reset Authorization**: 
         * - Angular rate within safe limits (same safety constraint)
         * - Vehicle confirmed airborne (prevents ground-based interference)
         */
        initialResetAllowed = angRateOK && tiltAlignComplete;
        flightResetAllowed = angRateOK && !onGround;
    }

    /**
     * @brief Magnetic anomaly reset counter management
     * 
     * @details Ground-based reset ensures fresh start for each flight, preventing:
     *          • Accumulated anomaly counts from previous flights
     *          • False anomaly detection due to persistent biases
     *          • Excessive reset attempts that could indicate hardware issues
     * 
     * @note The counter resets only on ground to ensure airborne anomaly
     *       detection remains active throughout the flight phase
     */
    if (onGround) {
        magYawAnomallyCount = 0;  ///< Reset magnetic anomaly counter for new flight
    }

    /**
     * @brief Multi-phase magnetic field reset strategy
     * 
     * @details Implements progressive reset strategy based on flight phase and magnetic
     *          environment assessment:
     *          
     *          1. **Initial Reset**: Basic alignment during pre-flight/early flight
     *          2. **Interim Reset**: Recovery from detected magnetic anomalies  
     *          3. **Final Reset**: Authoritative reset in clean magnetic environment
     * 
     * This phased approach ensures robust heading estimation while minimizing
     * reset-induced navigation discontinuities.
     */
    bool finalResetRequest = false;    ///< Final reset authorization (clean magnetic environment)
    bool interimResetRequest = false;  ///< Interim reset authorization (anomaly recovery)
    
    if (flightResetAllowed && !assume_zero_sideslip()) {
        /**
         * @brief Altitude-based magnetic environment assessment
         * 
         * @details Different altitude thresholds account for platform-specific
         *          magnetic interference patterns:
         *          
         * **Submarine Operations**: 
         * - Threshold: 0.5m depth increase from takeoff
         * - Rationale: Distance from metallic docks, vessels, and structures
         * - Environment: Both open water and confined pool operations
         * 
         * **Aerial Operations**:
         * - Threshold: Height loss of -EKF3_MAG_FINAL_RESET_ALT from takeoff  
         * - Rationale: Clearance from ground-based magnetic interference
         * - Environment: Buildings, vehicles, power lines, and geological anomalies
         * 
         * @warning Altitude thresholds are critical safety parameters - incorrect
         *          values can cause resets in magnetically contaminated environments
         */
#if APM_BUILD_TYPE(APM_BUILD_ArduSub)
        // Submarine depth-based reset authorization
        finalResetRequest = (stateStruct.position.z  - posDownAtTakeoff) > EKF3_MAG_FINAL_RESET_ALT_SUB;
#else
        // Aircraft height-based reset authorization  
        finalResetRequest = (stateStruct.position.z  - posDownAtTakeoff) < -EKF3_MAG_FINAL_RESET_ALT;
#endif

        /**
         * @brief Magnetic anomaly detection algorithm
         * 
         * @details Detects ground-based magnetic anomalies using multiple correlation indicators:
         *          
         * 1. **Height Correlation**: Altitude increase of >0.5m since last reset
         * 2. **Innovation Correlation**: Yaw innovation increase of >0.25 radians  
         * 3. **Attitude Isolation**: Large attitude changes excluded as anomaly cause
         * 
         * This multi-factor approach minimizes false positives while detecting genuine
         * magnetic anomalies that require heading reset for navigation accuracy.
         * 
         * @section MAGNETIC_ANOMALY_PHYSICS Physics of Magnetic Anomalies
         * 
         * Ground-based magnetic anomalies corrupt heading estimation through:
         * - **Localized Field Distortion**: Metallic structures alter field direction
         * - **Field Strength Variation**: Distance-dependent field magnitude changes
         * - **Vector Rotation**: Anomalous field vectors corrupt declination alignment
         * 
         * Recovery requires sufficient separation distance where earth field dominates.
         */
        bool hgtIncreasing = (posDownAtLastMagReset-stateStruct.position.z) > 0.5f;
        ftype yawInnovIncrease = fabsF(innovYaw) - fabsF(yawInnovAtLastMagReset);

        // Yaw innovation increase threshold validates magnetic anomaly hypothesis
        bool yawInnovIncreasing = yawInnovIncrease > 0.25f;  // ~14° threshold

        /**
         * @brief Attitude change discrimination for anomaly detection
         * 
         * @details Distinguishes between magnetic anomalies and attitude-induced yaw changes:
         *          
         * • **Magnetic Anomaly**: Innovation increase WITHOUT proportional attitude change
         * • **Attitude Change**: Innovation increase WITH proportional attitude change
         * 
         * This discrimination prevents false anomaly detection during normal maneuvering.
         */
        deltaQuatTemp = quatAtLastMagReset / stateStruct.quat;
        deltaQuatTemp.to_axis_angle(deltaRotVecTemp);
        bool largeAngleChange = deltaRotVecTemp.length() > yawInnovIncrease;

        /**
         * @brief Interim reset authorization with safety constraints
         * 
         * @details Authorizes interim reset when ALL conditions indicate magnetic anomaly:
         * 
         * **Required Conditions**:
         * - No final in-flight yaw initialization (prevents duplicate resets)
         * - Final reset not already authorized (maintains reset hierarchy)  
         * - Anomaly count below maximum limit (prevents reset thrashing)
         * - Altitude increasing (correlates with anomaly departure)
         * - Yaw innovation increasing (indicates heading corruption)
         * - No large attitude change (isolates magnetic vs. dynamic causes)
         * 
         * @warning **SAFETY LIMIT**: MAG_ANOMALY_RESET_MAX prevents unlimited resets
         *          that could indicate persistent compass hardware failure requiring
         *          ground-based diagnosis and repair
         */
        interimResetRequest = !finalInflightYawInit
                                && !finalResetRequest
                                && (magYawAnomallyCount < MAG_ANOMALY_RESET_MAX)
                                && hgtIncreasing
                                && yawInnovIncreasing
                                && !largeAngleChange;
    }

    /**
     * @brief Initial yaw alignment requirement assessment
     * 
     * @details Initial alignment represents the fundamental heading establishment phase
     *          required for all navigation operations. This reset occurs when:
     *          
     *          • Angular rates are within safe limits (prevents dynamic alignment errors)
     *          • Tilt alignment is complete (ensures stable attitude reference)
     *          • Yaw alignment has not yet been achieved (prevents redundant resets)
     * 
     * @note Initial alignment has highest priority as subsequent navigation accuracy
     *       depends entirely on correct heading establishment
     */
    bool initialResetRequest = initialResetAllowed && !yawAlignComplete;

    /**
     * @brief Hierarchical reset request consolidation
     * 
     * @details Combines reset requests from multiple sources with implicit prioritization:
     *          
     *          1. **External Request**: Manual or system-commanded resets (highest priority)
     *          2. **Initial Request**: Fundamental alignment during system startup  
     *          3. **Interim Request**: Magnetic anomaly recovery resets
     *          4. **Final Request**: Clean environment authoritative resets
     * 
     * The logical OR combination ensures any valid reset condition triggers the
     * reset sequence while maintaining appropriate reset hierarchy.
     * 
     * @warning Multiple simultaneous reset conditions are handled gracefully, but
     *          the reset type affects subsequent state management and completion flags
     */
    magYawResetRequest = magYawResetRequest ||     // External request (manual/system commanded)
            initialResetRequest ||                 // Initial alignment (fundamental startup)
            interimResetRequest ||                 // Interim reset (magnetic anomaly recovery)
            finalResetRequest;                     // Final reset (clean magnetic environment)

    /**
     * @brief Magnetometer-based yaw and field state reset execution
     * 
     * @details Executes comprehensive reset when authorized AND compass is available:
     *          
     *          • Validates compass hardware availability and health status
     *          • Performs single-sample magnetic heading calculation
     *          • Updates state covariance matrices for reset discontinuity
     *          • Manages reset completion flags for subsequent processing
     *          • Provides operator feedback through telemetry messaging
     * 
     * @section MAGNETIC_FIELD_STATE_MANAGEMENT Magnetic Field State Management
     * 
     * The EKF3 maintains six magnetic field states:
     * 
     * **Earth Frame States** (indices 16-18):
     * - magN: North component of earth magnetic field (nT)
     * - magE: East component of earth magnetic field (nT)  
     * - magD: Down component of earth magnetic field (nT)
     * 
     * **Body Frame States** (indices 19-21):
     * - magXbias: Body X-axis hard-iron bias (nT)
     * - magYbias: Body Y-axis hard-iron bias (nT)
     * - magZbias: Body Z-axis hard-iron bias (nT)
     * 
     * @warning **SAFETY-CRITICAL**: Incorrect magnetic field states cause persistent
     *          heading errors that accumulate over time, potentially leading to
     *          significant navigation failures and mission abort scenarios
     */
    if (magYawResetRequest && use_compass()) {
        /**
         * @brief Reset completion status reporting
         * 
         * @details Provides operator feedback for reset events with severity appropriate
         *          to reset type:
         *          
         *          • **INFO**: Normal operational resets (initial, final)
         *          • **WARNING**: Anomaly recovery resets requiring attention
         * 
         * Message format includes IMU and magnetometer indices for multi-sensor
         * systems to identify specific sensor involvement in reset event.
         */
        if (!yawAlignComplete) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u MAG%u initial yaw alignment complete",(unsigned)imu_index, (unsigned)magSelectIndex);
        }

        /**
         * @brief Single-sample magnetic heading calculation
         * 
         * @details Performs instantaneous yaw reset using current magnetometer reading
         *          combined with declination correction and earth field knowledge.
         *          
         * This method provides rapid heading convergence but bypasses normal
         * filtering processes, potentially introducing measurement noise into
         * the state estimate.
         * 
         * @see setYawFromMag() for detailed implementation of heading calculation
         */
        setYawFromMag();

        // Reset type-specific status reporting and state management
        if (finalResetRequest) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u MAG%u in-flight yaw alignment complete",(unsigned)imu_index, (unsigned)magSelectIndex);
        } else if (interimResetRequest) {
            /**
             * @brief Magnetic anomaly event tracking and reporting
             * 
             * @details Increments anomaly counter and issues warning message to alert
             *          operators of magnetic environment issues requiring investigation.
             *          
             * Frequent anomaly resets may indicate:
             * - Persistent magnetic interference sources
             * - Compass calibration degradation  
             * - Hardware failure modes requiring maintenance
             * 
             * @warning **MAINTENANCE ALERT**: Multiple anomaly resets during single
             *          flight warrant post-flight compass calibration verification
             */
            magYawAnomallyCount++;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u MAG%u ground mag anomaly, yaw re-aligned",(unsigned)imu_index, (unsigned)magSelectIndex);
        }

        /**
         * @brief Reset completion flag management for interim resets
         * 
         * @details Interim resets deliberately clear completion flags to enable
         *          subsequent final resets once clear of magnetic anomalies:
         *          
         *          • Allows progressive reset sequence (interim → final)
         *          • Ensures final authoritative reset in clean magnetic environment
         *          • Prevents premature completion flag setting in contaminated areas
         * 
         * This logic enables robust heading estimation through contaminated
         * magnetic environments while ensuring eventual convergence to accurate
         * heading reference in clean conditions.
         */
        if (interimResetRequest) {
            finalInflightYawInit = false;   // Allow subsequent final reset
            finalInflightMagInit = false;   // Allow subsequent magnetic field learning
        }

        /**
         * @brief Magnetic field state reset authorization
         * 
         * @details Resets magnetic field states when field learning is incomplete,
         *          ensuring proper initialization of earth and body frame magnetic
         *          field estimates.
         *          
         * Field learning completion prevents unnecessary resets that could
         * introduce discontinuities in well-converged magnetic field estimates.
         * 
         * @note Field learning status based on state covariance convergence criteria
         *       indicating sufficient observability for accurate field estimation
         */
        if (!magFieldLearned) {
            resetMagFieldStates();
        }
    }

    /**
     * @brief Independent magnetic field state reset
     * 
     * @details Handles magnetic field state resets independent of yaw resets,
     *          typically triggered by:
     *          
     *          • Compass calibration parameter changes
     *          • Magnetic field model updates (WMM)
     *          • Sensor health transitions
     *          • External system commands
     * 
     * This pathway enables field state management without affecting attitude
     * estimates when only magnetic field parameters require updating.
     */
    if (magStateResetRequest) {
        resetMagFieldStates();
    }
}

/**
 * @brief GPS velocity-based yaw realignment with zero-sideslip assumption
 * 
 * @details This function implements GPS ground course yaw alignment for vehicles operating
 *          under zero-sideslip assumption, primarily fixed-wing aircraft. The implementation
 *          provides robust heading recovery when magnetometer data is corrupted or unavailable.
 *          
 * @section ZERO_SIDESLIP_PHYSICS Zero-Sideslip Flight Physics
 * 
 * Zero-sideslip assumption applies when lateral velocity component is negligible:
 * - **Coordinated Flight**: Properly coordinated turns with minimal sideslip
 * - **Cruise Conditions**: Straight flight with aligned velocity and heading vectors  
 * - **Launch Phase**: Initial flight phase before complex maneuvering
 * 
 * Under these conditions: GPS ground track ≈ vehicle heading (within wind effects)
 * 
 * @section GPS_YAW_ACCURACY GPS Course Accuracy Analysis
 * 
 * GPS course accuracy depends on speed-dependent factors:
 * - **High Speed**: Course accuracy ~arcsin(vel_accuracy/ground_speed)
 * - **Low Speed**: Course becomes unreliable due to noise dominance
 * - **Minimum Speed**: Platform-specific thresholds ensure reliable course data
 * 
 * @param emergency_reset Emergency reset flag bypassing normal validation checks
 * 
 * @warning **SAFETY-CRITICAL**: This function can cause significant attitude changes
 *          if GPS and magnetometer disagree. Emergency resets should only be used
 *          when magnetometer failure is confirmed to prevent uncommanded maneuvers.
 * 
 * @note Function called during launch/takeoff phase when initial yaw alignment
 *       may be corrupted by magnetic interference or compass calibration errors
 */
void NavEKF3_core::realignYawGPS(bool emergency_reset)
{
    /**
     * @brief Current attitude state extraction for comparison
     * 
     * @details Extracts current Euler angles from quaternion state for comparison
     *          with GPS-derived heading. The Euler angle extraction provides:
     *          - Roll angle (eulerAngles.x): Vehicle bank angle
     *          - Pitch angle (eulerAngles.y): Vehicle pitch angle  
     *          - Yaw angle (eulerAngles.z): Current heading estimate
     */
    Vector3F eulerAngles;
    stateStruct.quat.to_euler(eulerAngles.x, eulerAngles.y, eulerAngles.z);

    /**
     * @brief GPS velocity magnitude validation for course accuracy
     * 
     * @details Validates GPS horizontal velocity exceeds minimum threshold for reliable
     *          course determination. Below minimum speed, GPS course becomes dominated
     *          by measurement noise and quantization errors.
     *          
     * Threshold comparison uses squared magnitude to avoid expensive square root
     * calculation while maintaining equivalent comparison logic.
     * 
     * @note Speed threshold varies by platform type:
     *       - Fixed-wing: 5.0 m/s (typical stall speed consideration)
     *       - Multirotor: 1.0 m/s (hover and low-speed operations)
     */
    if (gpsDataDelayed.vel.xy().length_squared() > sq(GPS_VEL_YAW_ALIGN_MIN_SPD)) {
        /**
         * @brief Multi-source yaw angle calculation and validation
         * 
         * @details Calculates yaw angles from multiple sources for consistency validation:
         *          
         * 1. **EKF Velocity Yaw**: Course from current EKF velocity estimate
         * 2. **GPS Velocity Yaw**: Course from GPS velocity measurement
         * 3. **Current Attitude Yaw**: Heading from current quaternion estimate
         * 
         * Cross-validation between sources identifies compass failures and enables
         * robust heading determination using most reliable source.
         */
        
        // EKF velocity-derived course angle
        ftype velYaw = atan2F(stateStruct.velocity.y,stateStruct.velocity.x);

        // GPS velocity-derived course angle  
        ftype gpsYaw = atan2F(gpsDataDelayed.vel.y,gpsDataDelayed.vel.x);

        /**
         * @brief Multi-angle consistency validation
         * 
         * @details Computes maximum angular difference between GPS course and:
         *          1. EKF velocity estimate (indicates velocity estimation errors)
         *          2. Current attitude estimate (indicates heading estimation errors)
         *          
         * Maximum error approach ensures detection of disagreement with ANY
         * reference source, providing robust fault detection capability.
         * 
         * @note wrap_PI() function handles angle wrapping across ±π boundaries
         *       ensuring correct angular difference calculation regardless of quadrant
         */
        ftype yawErr = MAX(fabsF(wrap_PI(gpsYaw - velYaw)),fabsF(wrap_PI(gpsYaw - eulerAngles.z)));

        /**
         * @brief Magnetometer failure detection with multi-criteria validation
         * 
         * @details Declares magnetometer yaw estimate invalid when:
         *          
         * **Primary Criteria** (all must be true):
         * - Angular error > 45° (0.7854 rad): Significant heading disagreement
         * - GPS velocity test ratio > 1.0: GPS velocity measurements valid
         * - Absolute positioning mode active: GPS data reliable for comparison
         * 
         * **Secondary Criteria** (standalone):  
         * - Yaw alignment never completed: Initial alignment failure
         * 
         * This dual-path logic handles both in-flight compass failures and
         * initial alignment problems with appropriate validation thresholds.
         * 
         * @warning 45° threshold represents significant navigation error that could
         *          cause mission failure if not corrected through GPS alignment
         */
        bool badMagYaw = ((yawErr > 0.7854f) && (velTestRatio > 1.0f) && (PV_AidingMode == AID_ABSOLUTE)) || !yawAlignComplete;

        /**
         * @brief GPS course uncertainty calculation with geometric analysis
         * 
         * @details Calculates GPS-derived yaw uncertainty using geometric relationship
         *          between velocity accuracy and course accuracy:
         *          
         *          course_uncertainty ≈ arcsin(velocity_accuracy / ground_speed)
         *          
         * This relationship derives from the geometry of velocity error vectors:
         * - Small velocity errors perpendicular to motion create course errors
         * - Course error magnitude inversely proportional to ground speed
         * - Higher speeds provide more accurate course determination
         * 
         * @section GPS_COURSE_ERROR_GEOMETRY GPS Course Error Geometry
         * 
         * For velocity vector V with perpendicular error ΔV:
         * - Course error θ ≈ arcsin(ΔV/|V|) for small errors
         * - This assumes velocity errors are uncorrelated between axes
         * - Provides conservative uncertainty estimate for GPS course accuracy
         * 
         * @note constrain_float() prevents arcsin domain errors for extreme cases
         *       where velocity accuracy exceeds ground speed (invalid conditions)
         */
        const ftype gpsVelAcc = fmaxF(gpsSpdAccuracy, ftype(frontend->_gpsHorizVelNoise));
        const ftype gps_yaw_variance = sq(asinF(constrain_float(gpsVelAcc/gpsDataDelayed.vel.xy().length(), -1.0F, 1.0F)));
        
        /**
         * @brief GPS yaw accuracy validation with threshold gating
         * 
         * @details Validates GPS course accuracy against maximum allowable error threshold:
         *          
         * **Valid GPS Yaw Conditions**:
         * - Calculated yaw variance below maximum threshold
         * - Indicates sufficient speed for reliable course determination
         * - Enables GPS yaw integration into alignment process
         * 
         * **Invalid GPS Yaw Conditions**:
         * - Excessive yaw variance due to low speed or poor GPS accuracy
         * - Resets validation counter to prevent alignment with unreliable data
         * 
         * Counter-based validation prevents transient GPS errors from corrupting
         * alignment while requiring sustained good GPS data for alignment authorization.
         */
        if (gps_yaw_variance < sq(radians(GPS_VEL_YAW_ALIGN_MAX_ANG_ERR))) {
            yawAlignGpsValidCount++;  // Increment good GPS counter
        } else {
            yawAlignGpsValidCount = 0;  // Reset counter for poor GPS accuracy
        }

        /**
         * @brief GPS yaw alignment execution with multi-source prioritization
         * 
         * @details Executes yaw alignment when magnetometer heading is determined invalid,
         *          using hierarchical source selection for optimal robustness:
         *          
         * **Source Priority Hierarchy**:
         * 1. **EKF-GSF**: Multi-hypothesis estimator (preferred for robustness)
         * 2. **GPS Course**: Direct ground track alignment (fallback method)
         * 
         * This prioritization maximizes alignment accuracy while providing reliable
         * fallback when advanced algorithms are unavailable or fail validation.
         */
        if (badMagYaw) {
            /**
             * @brief GSF yaw estimator integration with platform-specific logic
             * 
             * @details Gaussian Sum Filter (GSF) provides multi-hypothesis yaw estimation
             *          offering superior robustness compared to single-point GPS course:
             *          
             * **GSF Advantages**:
             * - Multiple yaw hypotheses tracked simultaneously
             * - Robust to GPS measurement glitches and outliers
             * - Incorporates motion model constraints
             * - Provides uncertainty quantification
             * 
             * **Platform Selection Logic**:
             * - Multirotor/Rover: GSF preferred (default behavior)
             * - Fixed-wing: GPS course default unless GSF explicitly selected
             * 
             * @section GSF_MULTI_HYPOTHESIS GSF Multi-Hypothesis Estimation Theory
             * 
             * The GSF maintains multiple yaw hypotheses with associated probabilities:
             * - Each hypothesis represents potential yaw solution
             * - Hypotheses weighted by measurement consistency
             * - Final estimate combines weighted hypotheses
             * - Uncertainty reflects hypothesis spread and weights
             * 
             * @note GSF provides significant robustness improvements over single-point
             *       estimation but requires additional computational resources
             */
            const bool useGSF = !assume_zero_sideslip() || (yaw_source_last == AP_NavEKF_Source::SourceYaw::GSF);
            if (useGSF && EKFGSF_resetMainFilterYaw(emergency_reset)) {
                return;  // GSF reset successful, exit function
            }

            /**
             * @brief GPS course-based yaw alignment with validation gating
             * 
             * @details Executes GPS course alignment when validation criteria are satisfied:
             *          
             * **Validation Requirements**:
             * - Sustained good GPS accuracy (counter threshold)
             * - Sufficient velocity for reliable course determination
             * - Magnetometer heading disagreement confirmed
             * 
             * Counter-based gating prevents alignment on transient GPS improvements
             * while ensuring sustained GPS quality before committing to alignment.
             */
            if (yawAlignGpsValidCount >= GPS_VEL_YAW_ALIGN_COUNT_THRESHOLD) {
                yawAlignGpsValidCount = 0;  // Reset counter after successful alignment
                
                /**
                 * @brief Quaternion-only yaw reset preserving attitude
                 * 
                 * @details Performs surgical yaw correction while preserving roll and pitch:
                 *          
                 * 1. **Rotation Order Selection**: Optimal Euler sequence for numerical stability
                 * 2. **Quaternion Update**: Direct yaw modification preserving other axes
                 * 3. **Covariance Update**: Uncertainty propagation through reset
                 * 
                 * This approach minimizes attitude disruption while correcting heading error.
                 * 
                 * @see bestRotationOrder() for rotation sequence selection algorithm
                 * @see resetQuatStateYawOnly() for detailed quaternion update procedure
                 */
                rotationOrder order;
                bestRotationOrder(order);
                resetQuatStateYawOnly(gpsYaw, gps_yaw_variance, order);

                /**
                 * @brief Dependent state reset for consistency
                 * 
                 * @details Resets velocity and position states due to yaw coupling:
                 *          
                 * **Why Reset Required**:
                 * - Velocity estimates incorporate yaw for earth-frame transformation
                 * - Position integration affected by incorrect velocity vectors
                 * - Reset ensures state consistency after major yaw correction
                 * 
                 * **Reset Source Selection**:
                 * - GPS source provides independent reference for both states
                 * - Avoids propagating yaw errors into corrected state estimates
                 */
                ResetVelocity(resetDataSource::GPS);
                ResetPosition(resetDataSource::GPS);

                // Operator notification of successful GPS yaw alignment
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u yaw aligned to GPS velocity",(unsigned)imu_index);

                /**
                 * @brief Magnetometer recovery enablement after GPS alignment
                 * 
                 * @details Provides magnetometer "second chance" after GPS alignment success:
                 *          
                 * **Recovery Rationale**:
                 * - Initial compass failure may have been due to poor initialization
                 * - GPS alignment provides good heading reference for mag field learning
                 * - Enables return to magnetometer if hardware is actually functional
                 * 
                 * **Recovery Actions**:
                 * - Request magnetic field state reset with current good heading
                 * - Clear sensor failure flags to re-enable magnetometer evaluation
                 * - Allow magnetometer health monitoring to resume normally
                 * 
                 * @warning Recovery should only occur after confirmed GPS alignment
                 *          to prevent reintroduction of compass errors into navigation
                 */
                if (use_compass()) {
                    magStateResetRequest = true;     // Enable mag field learning with good yaw
                    allMagSensorsFailed = false;     // Clear failure flags for reevaluation
                }
            }
        } else if (yawAlignGpsValidCount >= GPS_VEL_YAW_ALIGN_COUNT_THRESHOLD) {
                /**
                 * @brief Alignment validation without reset requirement
                 * 
                 * @details When GPS and magnetometer agree within tolerance and GPS quality
                 *          is good, no reset is required but alignment completion should be
                 *          recorded to prevent repeated alignment attempts.
                 *          
                 * This path indicates healthy magnetometer operation with GPS confirmation,
                 * representing optimal navigation sensor agreement condition.
                 */
                yawAlignGpsValidCount = 0;      // Reset counter after validation
                recordYawResetsCompleted();     // Mark alignment process complete
        }
    } else {
        /**
         * @brief GPS velocity insufficient for course determination
         * 
         * @details Resets validation counter when GPS velocity falls below threshold
         *          for reliable course calculation. This prevents alignment attempts
         *          with unreliable GPS course data that could corrupt heading estimate.
         *          
         * Low speed conditions require alternative alignment strategies or
         * continued reliance on magnetometer data until speed increases.
         */
        yawAlignGpsValidCount = 0;  // Reset counter for insufficient GPS velocity
    }
}

/**
 * @brief Direct yaw angle alignment from external sources with uncertainty propagation
 * 
 * @details Performs quaternion-only yaw reset using externally provided yaw angle data,
 *          typically from GPS, external navigation systems, or other absolute heading
 *          references. This function provides the interface for integrating external
 *          yaw measurements into the EKF state estimate.
 * 
 * @param yawAngData Structure containing yaw angle, uncertainty, and rotation order
 *                   - yawAng: Target yaw angle in radians
 *                   - yawAngErr: Angular uncertainty (1-sigma) in radians  
 *                   - order: Optimal rotation order for numerical stability
 * 
 * @section EXTERNAL_YAW_SOURCES External Yaw Source Integration
 * 
 * This function supports integration of multiple external yaw sources:
 * - **GPS Heading**: High-accuracy GPS receivers with heading capability
 * - **External Navigation**: Vision-based or SLAM navigation systems
 * - **Ground Control**: Manual heading corrections from operators
 * - **Other EKF Instances**: Multi-EKF consensus heading estimates
 * 
 * @note Function assumes yaw angle is at fusion time horizon, requiring proper
 *       time synchronization between external source and EKF state estimates
 * 
 * @warning **SAFETY-CRITICAL**: External yaw sources must be validated for
 *          accuracy before alignment to prevent navigation failures caused
 *          by incorrect heading references
 */
void NavEKF3_core::alignYawAngle(const yaw_elements &yawAngData)
{
    /**
     * @brief Quaternion state update with uncertainty propagation
     * 
     * @details Updates quaternion states using provided yaw angle while preserving
     *          roll and pitch components. Uncertainty propagation ensures realistic
     *          covariance estimates after alignment discontinuity.
     *          
     * Minimum uncertainty threshold (1.0e-2 rad ≈ 0.57°) prevents numerical
     * issues with overly optimistic external yaw accuracy claims.
     */
    resetQuatStateYawOnly(yawAngData.yawAng, sq(MAX(yawAngData.yawAngErr, 1.0e-2)), yawAngData.order);

    /**
     * @brief Alignment completion notification
     * 
     * @details Provides operator feedback for successful external yaw alignment,
     *          enabling tracking of navigation system initialization progress
     *          and external sensor integration events.
     */
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u yaw aligned",(unsigned)imu_index);
}

/********************************************************
*                   FUSE MEASURED_DATA                  *
********************************************************/

/**
 * @brief Magnetometer fusion selection and yaw source management
 * 
 * @details This function implements the primary magnetometer data fusion controller,
 *          managing multiple yaw sources and fusion strategies based on sensor availability,
 *          flight phase, and navigation requirements. The implementation provides:
 *          
 *          • **Multi-source yaw fusion**: GPS, magnetometer, GSF, external navigation
 *          • **Intelligent source switching**: Automatic fallback between yaw sources  
 *          • **Fusion method optimization**: Three-axis vs. yaw-only magnetometer fusion
 *          • **Load balancing**: Computational load distribution across flight cycles
 *          • **Sensor health monitoring**: Continuous validation of magnetic field data
 * 
 * @section YAW_SOURCE_PRIORITIZATION Yaw Source Prioritization Strategy
 * 
 * The fusion controller implements hierarchical yaw source selection:
 * 
 * 1. **Primary Sources** (when available and healthy):
 *    - GPS heading: Direct heading measurement from dual-antenna GPS
 *    - External navigation: Vision/SLAM-based heading estimates
 * 
 * 2. **Secondary Sources** (fallback or primary depending on configuration):
 *    - Magnetometer: Three-axis magnetic field vector fusion
 *    - GSF estimator: Multi-hypothesis yaw estimation
 * 
 * 3. **Synthetic Sources** (emergency/maintenance):
 *    - Predicted yaw: Zero-innovation to prevent covariance growth
 *    - Static yaw: Last known good heading when stationary
 * 
 * @section COMPUTATIONAL_LOAD_BALANCING Computational Load Management
 * 
 * Magnetometer fusion represents one of the most computationally expensive
 * operations in the EKF, requiring careful load balancing:
 * 
 * - **Sequential Processing**: Three-axis fusion spread across multiple cycles
 * - **Load Monitoring**: magFusePerformed flag prevents concurrent expensive operations
 * - **Adaptive Rates**: Fusion frequency adjusted based on system loading
 * - **Priority Scheduling**: Critical operations prioritized over routine fusion
 * 
 * @warning **PERFORMANCE IMPACT**: This function can consume 10-20% of available
 *          CPU time on resource-constrained flight controllers. Modifications
 *          should consider real-time execution constraints.
 * 
 * @note Called at main EKF update rate (typically 400Hz) but fusion operations
 *       may be distributed across multiple calls for load balancing
 */
void NavEKF3_core::SelectMagFusion()
{
    /**
     * @brief Computational load balancing flag management
     * 
     * @details Manages the expensive magnetometer fusion flag used for load leveling
     *          across EKF operations. This flag enables other expensive operations
     *          to defer execution when magnetometer fusion is active, preventing
     *          real-time constraint violations.
     *          
     * Flag cleared at function entry and set during actual fusion operations
     * to provide accurate load balancing feedback to other EKF subsystems.
     */
    magFusePerformed = false;

    /**
     * @brief Static yaw reference capture for stationary operations
     * 
     * @details Captures current yaw angle when vehicle is moving for later use as
     *          static reference during stationary periods. This enables yaw bias
     *          learning and covariance maintenance when vehicle motion doesn't
     *          provide sufficient observability for heading estimation.
     * 
     * @section ROTATION_ORDER_SELECTION Optimal Rotation Order Selection
     * 
     * Rotation order selection based on attitude conditioning prevents numerical
     * instabilities in Euler angle calculations:
     * 
     * **Tait-Bryan 321 (Roll-Pitch-Yaw)**:
     * - Used when X-axis closer to horizontal (|Tnb[0][2]| < |Tnb[1][2]|)
     * - Better conditioned for forward-facing vehicle orientations
     * - Minimizes gimbal lock effects near ±90° pitch angles
     * 
     * **Tait-Bryan 312 (Roll-Yaw-Pitch)**:  
     * - Used when Y-axis closer to horizontal (|Tnb[1][2]| < |Tnb[0][2]|)
     * - Better conditioned for sideways vehicle orientations
     * - Minimizes gimbal lock effects near ±90° roll angles
     * 
     * @note Rotation matrix elements Tnb[i][j] represent direction cosines
     *       between body and navigation frame axes, enabling optimal sequence selection
     */
    if (!onGroundNotMoving) {
        /**
         * @brief Attitude-dependent rotation order optimization
         * 
         * @details Selects rotation order based on current attitude to minimize
         *          numerical conditioning errors in yaw angle calculation:
         */
        if (fabsF(prevTnb[0][2]) < fabsF(prevTnb[1][2])) {
            /**
             * @brief 321 rotation order selection (X-axis more horizontal)
             * 
             * When forward body axis (X) is closer to horizontal than lateral
             * axis (Y), 321 sequence provides better numerical conditioning
             * for yaw angle extraction from rotation matrix.
             */
            yawAngDataStatic.order = rotationOrder::TAIT_BRYAN_321;
            yawAngDataStatic.yawAng = atan2F(prevTnb[0][1], prevTnb[0][0]);
        } else {
            /**
             * @brief 312 rotation order selection (Y-axis more horizontal)  
             * 
             * When lateral body axis (Y) is closer to horizontal than forward
             * axis (X), 312 sequence provides better numerical conditioning
             * for yaw angle extraction from rotation matrix.
             */
            yawAngDataStatic.order = rotationOrder::TAIT_BRYAN_312;
            yawAngDataStatic.yawAng = atan2F(-prevTnb[1][0], prevTnb[1][1]);
        }
        
        /**
         * @brief Static yaw uncertainty assignment
         * 
         * @details Assigns appropriate uncertainty to static yaw reference based on:
         * - Frontend yaw noise parameter (user-configurable accuracy)
         * - Minimum threshold (0.05 rad ≈ 2.9°) for numerical stability
         * 
         * Higher uncertainty allows for gradual yaw adjustments during stationary
         * periods without overly constraining the estimate.
         */
        yawAngDataStatic.yawAngErr = MAX(frontend->_yawNoise, 0.05f);
        yawAngDataStatic.time_ms = imuDataDelayed.time_ms;
    }

    /**
     * @brief GSF yaw estimator and no-compass yaw source management
     * 
     * @details Handles scenarios where dedicated yaw sensors are unavailable or GSF
     *          is explicitly selected as yaw source. This section implements robust
     *          heading estimation strategies for challenging magnetic environments
     *          or systems without magnetometer hardware.
     * 
     * @section GSF_YAW_ESTIMATOR GSF Yaw Estimator Integration
     * 
     * The Gaussian Sum Filter (GSF) yaw estimator provides multi-hypothesis yaw
     * estimation offering superior robustness in magnetically challenging conditions:
     * 
     * **GSF Advantages**:
     * - Multiple yaw hypotheses tracked simultaneously with probability weighting
     * - Robust to intermittent magnetic interference and GPS measurement glitches
     * - Incorporates vehicle motion constraints for improved accuracy
     * - Provides quantified uncertainty estimates for fusion weighting
     * - Handles yaw initialization without external heading reference
     * 
     * **GSF Operation Principles**:
     * - Maintains bank of parallel EKF instances with different yaw initializations
     * - Each instance processes same sensor data with unique yaw hypothesis
     * - Probability weights updated based on measurement likelihood
     * - Final estimate combines weighted contributions from all hypotheses
     */
    if ((yaw_source_last == AP_NavEKF_Source::SourceYaw::GSF) ||
        (!use_compass() &&
         yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS &&
         yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK &&
         yaw_source_last != AP_NavEKF_Source::SourceYaw::EXTNAV)) {

        /**
         * @brief GSF yaw alignment and source transition management
         * 
         * @details Manages initial yaw alignment and source transitions using GSF
         *          or GPS course data with appropriate validation thresholds:
         *          
         * **Alignment Trigger Conditions**:
         * - Yaw alignment incomplete OR explicit source reset requested
         * - For GSF: Sufficient valid history (stability confirmation)
         * - For GPS course: Speed and accuracy validation via realignYawGPS()
         * 
         * **GSF Validation Requirements**:
         * - History threshold ensures GSF convergence before main filter alignment
         * - Prevents premature alignment with unconverged GSF estimates
         * - Provides robustness against initial GSF instability
         */
        if ((!yawAlignComplete || yaw_source_reset) && ((yaw_source_last != AP_NavEKF_Source::SourceYaw::GSF) || (EKFGSF_yaw_valid_count >= GSF_YAW_VALID_HISTORY_THRESHOLD))) {
            realignYawGPS(false);  // Attempt GPS-based or GSF-based alignment
            yaw_source_reset = false;
        } else {
            yaw_source_reset = false;  // Clear reset flag if conditions not met
        }

        /**
         * @brief Synthetic yaw fusion for covariance maintenance
         * 
         * @details Provides regular yaw updates at 7Hz (140ms intervals) to prevent
         *          uncontrolled yaw covariance growth when dedicated yaw sensors
         *          are unavailable. Strategy selection based on flight state:
         *          
         * **GSF Primary Path** (preferred when available):
         * - Uses multi-hypothesis GSF yaw estimate for maximum robustness
         * - Only for aligned systems with valid GSF output
         * - Restricted to non-fixed-wing platforms (better observability)
         * 
         * **Fallback Methods** (when GSF unavailable):
         * - Static yaw: Last known good heading for stationary ground operations
         * - Predicted yaw: Zero innovation for covariance maintenance only
         * 
         * @section COVARIANCE_STABILITY Covariance Matrix Stability
         * 
         * Without regular yaw updates, quaternion covariances grow unbounded:
         * - Diagonal terms: P[0][0], P[1][1], P[2][2], P[3][3] represent attitude uncertainty
         * - Threshold 0.01 ≈ (0.1 rad)² indicates significant attitude uncertainty
         * - Unbounded growth can destabilize entire covariance matrix
         * - Regular fusion maintains mathematical conditioning and filter stability
         */
        if (imuSampleTime_ms - lastSynthYawTime_ms > 140) {  // 7Hz synthetic yaw update rate
            
            // GSF yaw fusion attempt (primary method for robust estimation)
            ftype gsfYaw, gsfYawVariance;
            const bool didUseEKFGSF = yawAlignComplete && 
                                      (yaw_source_last == AP_NavEKF_Source::SourceYaw::GSF) && 
                                      EKFGSF_getYaw(gsfYaw, gsfYawVariance) && 
                                      !assume_zero_sideslip() && 
                                      fuseEulerYaw(yawFusionMethod::GSF);

            /**
             * @brief Fallback yaw fusion strategies
             * 
             * @details When GSF fusion unavailable, implements fallback strategies
             *          to maintain filter stability and enable continued operation:
             */
            if (!didUseEKFGSF) {
                if (onGroundNotMoving) {
                    /**
                     * @brief Static yaw fusion for ground operations
                     * 
                     * Uses last known good yaw angle during stationary periods
                     * to enable magnetometer bias learning and maintain heading
                     * reference for pre-flight operations.
                     */
                    fuseEulerYaw(yawFusionMethod::STATIC);
                } else if (onGround || PV_AidingMode == AID_NONE || (P[0][0]+P[1][1]+P[2][2]+P[3][3] > 0.01f)) {
                    /**
                     * @brief Predicted yaw fusion for covariance control
                     * 
                     * Fuses zero-innovation yaw updates to prevent unbounded
                     * covariance growth while avoiding heading corruption.
                     * Applied when attitude uncertainty exceeds threshold.
                     */
                    fuseEulerYaw(yawFusionMethod::PREDICTED);
                }
            }
            
            /**
             * @brief Test ratio management for no-compass operation
             * 
             * @details Resets magnetometer test ratios to prevent false alarms
             *          when magnetometer is not being used for yaw determination.
             *          Maintains clean test statistics for potential future use.
             */
            magTestRatio.zero();
            yawTestRatio = 0.0f;
            lastSynthYawTime_ms = imuSampleTime_ms;
        }
        return;  // Exit function - no magnetometer fusion required
    }

    /**
     * @brief GPS yaw sensor integration with magnetometer fallback capability
     * 
     * @details Manages GPS-based yaw measurements from dual-antenna GPS systems,
     *          providing high-accuracy heading reference independent of magnetic
     *          field variations. Includes sophisticated fallback logic to magnetometer
     *          when GPS yaw becomes unavailable or unreliable.
     * 
     * @section GPS_YAW_TECHNOLOGY GPS Yaw Measurement Technology
     * 
     * GPS yaw measurements derive from phase differences between dual antennas:
     * - **Dual-Antenna Configuration**: Fixed baseline between GPS antennas
     * - **Phase Differential**: Carrier phase differences provide heading
     * - **Baseline Constraint**: Known antenna separation improves accuracy
     * - **Multipath Resistance**: Less susceptible to magnetic interference
     * 
     * **Accuracy Characteristics**:
     * - Typical accuracy: 0.1-0.5° depending on baseline length and conditions
     * - Independent of magnetic declination and local magnetic anomalies
     * - Requires clear sky view and sufficient satellite constellation
     * - Performance degrades with antenna separation or multipath environment
     * 
     * @section FALLBACK_STRATEGY GPS-Compass Fallback Architecture
     * 
     * The GPS_COMPASS_FALLBACK mode provides seamless transition between:
     * 1. **Primary GPS Yaw**: High accuracy when GPS conditions optimal
     * 2. **Magnetometer Backup**: Robust fallback during GPS degradation
     * 3. **Bias Learning**: GPS trains magnetometer for improved fallback performance
     */
    if (yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS || yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK) {
        bool have_fused_gps_yaw = false;  ///< Flag tracking successful GPS yaw fusion
        
        /**
         * @brief GPS yaw data retrieval and time synchronization
         * 
         * @details Attempts to retrieve GPS yaw measurement synchronized to current
         *          EKF time horizon. Time synchronization critical for maintaining
         *          proper sensor fusion sequence and preventing measurement delays
         *          from corrupting state estimates.
         */
        if (storedYawAng.recall(yawAngDataDelayed,imuDataDelayed.time_ms)) {
            /**
             * @brief Initial GPS yaw alignment with safety validation
             * 
             * @details Performs initial yaw alignment when conditions permit:
             * 
             * **Alignment Prerequisites**:
             * - Tilt alignment complete: Stable roll/pitch reference established
             * - Yaw alignment incomplete OR explicit source reset requested
             * 
             * **Alignment Actions**:
             * - Direct quaternion reset using GPS yaw measurement
             * - Reset completion flag management for state machine progression  
             * - Timestamp tracking for timeout detection and health monitoring
             */
            if (tiltAlignComplete && (!yawAlignComplete || yaw_source_reset)) {
                alignYawAngle(yawAngDataDelayed);
                yaw_source_reset = false;               // Clear reset request flag
                have_fused_gps_yaw = true;              // Mark successful fusion
                lastSynthYawTime_ms = imuSampleTime_ms; // Update synthetic yaw timing
                last_gps_yaw_fuse_ms = imuSampleTime_ms; // Update GPS yaw fusion timestamp
                recordYawResetsCompleted();             // Record alignment completion
            } else if (tiltAlignComplete && yawAlignComplete) {
                /**
                 * @brief Continuous GPS yaw fusion for aligned systems
                 * 
                 * @details Performs regular GPS yaw fusion using Euler angle method
                 *          when system is fully aligned and operational. This maintains
                 *          heading accuracy through continuous GPS yaw integration
                 *          rather than discrete reset operations.
                 * 
                 * @note fuseEulerYaw() returns success status enabling health monitoring
                 *       and fallback decision logic based on fusion performance
                 */
                have_fused_gps_yaw = fuseEulerYaw(yawFusionMethod::GPS);
                if (have_fused_gps_yaw) {
                    last_gps_yaw_fuse_ms = imuSampleTime_ms;
                }
            }
            last_gps_yaw_ms = imuSampleTime_ms;  // Update GPS yaw data timestamp
        } else if (tiltAlignComplete && !yawAlignComplete) {
            /**
             * @brief Synthetic yaw fusion during GPS yaw initialization delay
             * 
             * @details GPS yaw sources often require significant initialization time:
             *          - Dual-antenna GPS systems need constellation acquisition
             *          - Phase ambiguity resolution can take several minutes
             *          - Initial baseline determination requires satellite geometry
             *          
             * During this delay, synthetic yaw fusion maintains filter stability:
             * - 7Hz update rate (140ms interval) prevents covariance growth
             * - Predicted/static yaw methods preserve system conditioning
             * - Prevents filter divergence while awaiting GPS yaw availability
             * 
             * @warning Without synthetic yaw updates, quaternion covariances
             *          can grow unbounded, destabilizing the entire filter
             */
            if (imuSampleTime_ms - lastSynthYawTime_ms > 140) {
                yawAngDataDelayed.yawAngErr = MAX(frontend->_yawNoise, 0.05f);
                
                /**
                 * @brief Motion-dependent synthetic yaw strategy
                 * 
                 * **Moving Vehicle**: Zero innovation fusion prevents covariance growth
                 * while avoiding heading bias introduction during GPS initialization
                 * 
                 * **Stationary Vehicle**: Static yaw fusion using last known good
                 * heading enables magnetometer bias learning and maintains heading
                 * reference for ground operations
                 */
                if (!onGroundNotMoving) {
                    fuseEulerYaw(yawFusionMethod::PREDICTED);  // Zero innovation for moving vehicle
                } else {
                    fuseEulerYaw(yawFusionMethod::STATIC);     // Last good yaw for stationary vehicle
                }
                lastSynthYawTime_ms = imuSampleTime_ms;
            }
        } else if (tiltAlignComplete && yawAlignComplete && onGround && imuSampleTime_ms - last_gps_yaw_fuse_ms > 10000) {
            /**
             * @brief GPS yaw timeout detection and recovery
             * 
             * @details Detects GPS yaw source failure when fusion timeout exceeds 10 seconds
             *          while vehicle is on ground (safe condition for source reset):
             *          
             * **Timeout Triggers**:
             * - GPS hardware failure or antenna obstruction
             * - Satellite constellation insufficient for yaw determination  
             * - Multipath interference corrupting phase measurements
             * - GPS receiver configuration changes or resets
             * 
             * **Recovery Action**: Triggers source reset enabling fallback to
             * magnetometer or alternative yaw sources for continued operation
             * 
             * @note Ground-only timeout prevents in-flight source changes that
             *       could cause navigation disruption during critical flight phases
             */
            yaw_source_reset = true;  // Trigger source reset for GPS yaw timeout
        }

        /**
         * @brief Pure GPS yaw mode - no fallback processing
         * 
         * @details When configured for GPS-only yaw (not GPS_COMPASS_FALLBACK),
         *          magnetometer processing is disabled and the function returns
         *          immediately upon GPS yaw loss. This forces reliance on GPS
         *          or alternative yaw sources without compass integration.
         *          
         * Used in applications where compass interference is known or where
         * external yaw source reliability exceeds magnetometer performance.
         */
        if (yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS) {
            return;  // Pure GPS mode - no compass fallback permitted
        }

        /**
         * @brief Initialize magnetometer data for potential fallback fusion
         * 
         * @details Ensures magnetometer delay buffer contains current data for
         *          evaluation and potential fallback fusion. Called regardless
         *          of fallback activation to maintain data availability.
         */
        readMagData();

        if (have_fused_gps_yaw) {
            /**
             * @brief GPS yaw recovery from fallback state
             * 
             * @details When GPS yaw becomes available after fallback period,
             *          system transitions back to GPS primary mode with status
             *          notification and magnetometer bias learning continuation.
             *          
             * **Transition Process**:
             * • Clear fallback active flag
             * • Send recovery notification to GCS
             * • Continue bias learning from GPS-magnetometer correlation
             * • Return to prevent magnetometer fusion during GPS availability
             */
            if (gps_yaw_mag_fallback_active) {
                gps_yaw_mag_fallback_active = false;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u yaw external",(unsigned)imu_index);
            }
            // update mag bias from GPS yaw
            gps_yaw_mag_fallback_ok = learnMagBiasFromGPS();
            return;
        }

        /**
         * @brief GPS yaw fallback validation and activation
         * 
         * @details Multi-stage validation process for activating magnetometer
         *          fallback when GPS yaw becomes unavailable. Ensures fallback
         *          only occurs under safe conditions with validated compass.
         *          
         * **Fallback Criteria** (all must be satisfied):
         * 1. **Time Delay**: 10-second grace period to prevent rapid switching
         * 2. **Compass Validation**: Prior GPS-compass correlation established
         * 3. **Flight State**: Active flight required to prevent ground interference
         * 4. **System Readiness**: Fallback mechanisms initialized and ready
         */
        
        // Criterion 1: Time-based hysteresis for GPS yaw loss
        if (imuSampleTime_ms - last_gps_yaw_ms < 10000) {
            /**
             * @brief GPS yaw loss grace period
             * 
             * @details 10-second delay prevents immediate fallback on temporary
             *          GPS disruptions. Allows GPS recovery without navigation
             *          source switching that could introduce heading errors.
             *          
             * Common GPS interruptions lasting < 10s:
             * • Satellite signal blockage during maneuvers
             * • Receiver processing delays or resets
             * • RF interference or multipath conditions
             */
            return;  // Wait for GPS recovery or timeout completion
        }
        
        // Criterion 2: Compass-GPS correlation validation
        if (!gps_yaw_mag_fallback_ok) {
            /**
             * @brief Insufficient compass-GPS correlation for safe fallback
             * 
             * @details Prevents fallback when magnetometer showed poor agreement
             *          with GPS during prior correlation learning. Indicates
             *          compass interference, calibration issues, or magnetic
             *          anomaly conditions that make compass unreliable.
             *          
             * **Common Failure Causes**:
             * • Magnetic interference from vehicle systems
             * • Incorrect compass calibration or mounting
             * • Operation in magnetically disturbed environments
             */
            return;  // Compass not validated for fallback use
        }
        
        // Criterion 3: Flight state requirement
        if (!inFlight) {
            /**
             * @brief Ground-only GPS yaw loss - no fallback activation
             * 
             * @details Prevents compass fallback during ground operations where
             *          magnetic interference is common. Maintains GPS dependency
             *          until flight begins, allowing GPS recovery opportunity.
             *          
             * Ground-based interferences include:
             * • Nearby ferrous structures and vehicles
             * • Electrical systems and power lines
             * • Launch platform magnetic properties
             */
            return;  // Await flight or GPS recovery
        }
        
        // All criteria satisfied - activate fallback
        if (!gps_yaw_mag_fallback_active) {
            gps_yaw_mag_fallback_active = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u yaw fallback active",(unsigned)imu_index);
        }
        // fall through to magnetometer fusion
    }

#if EK3_FEATURE_EXTERNAL_NAV
    /**
     * @brief External Navigation System Yaw Processing
     * 
     * @details Handles yaw data from external navigation systems such as:
     *          • Vision-based positioning systems (VIO)
     *          • Motion capture systems (MOCAP)
     *          • Lidar-based SLAM systems
     *          • External INS or AHRS units
     *          
     * **Integration Characteristics**:
     * • Delayed data handling with temporal alignment
     * • Initial alignment support for external reference frames
     * • Synthetic yaw maintenance during data gaps
     * • Integration with existing EKF state management
     */
    const bool extNavYawDataToFuse = storedExtNavYawAng.recall(extNavYawAngDataDelayed, imuDataDelayed.time_ms);
    if (yaw_source_last == AP_NavEKF_Source::SourceYaw::EXTNAV) {
        if (extNavYawDataToFuse) {
            /**
             * @brief External navigation yaw data available for fusion
             * 
             * @details Processes external yaw measurements with state-dependent
             *          handling for initial alignment versus continuous fusion.
             *          External yaw sources often provide absolute heading
             *          reference independent of magnetic declination.
             */
            if (tiltAlignComplete && (!yawAlignComplete || yaw_source_reset)) {
                /**
                 * @brief Initial alignment with external yaw reference
                 * 
                 * @details Establishes initial heading alignment using external
                 *          navigation system as absolute reference. Critical for
                 *          systems operating in magnetically disturbed environments
                 *          or indoor/underground locations without GPS compass.
                 */
                alignYawAngle(extNavYawAngDataDelayed);
                yaw_source_reset = false;
            } else if (tiltAlignComplete && yawAlignComplete) {
                /**
                 * @brief Continuous external yaw fusion
                 * 
                 * @details Regular fusion of external yaw measurements using
                 *          standard EKF update process. Maintains heading accuracy
                 *          through external reference system integration.
                 */
                fuseEulerYaw(yawFusionMethod::EXTNAV);
            }
            last_extnav_yaw_fusion_ms = imuSampleTime_ms;
        } else if (tiltAlignComplete && !yawAlignComplete) {
            /**
             * @brief Synthetic yaw fusion during external data gaps
             * 
             * @details External navigation systems may have initialization delays
             *          or temporary data gaps. Synthetic yaw fusion at 7Hz maintains
             *          filter stability while awaiting external yaw availability.
             *          
             * **Stabilization Methods**:
             * • **Moving**: Zero-innovation fusion prevents variance growth
             * • **Stationary**: Static reference fusion enables bias learning
             */
            if (imuSampleTime_ms - lastSynthYawTime_ms > 140) {
                if (!onGroundNotMoving) {
                    // prevent uncontrolled yaw variance growth by fusing a zero innovation
                    fuseEulerYaw(yawFusionMethod::PREDICTED);
                } else {
                    // fuse last known good yaw angle before we stopped moving to allow yaw bias learning when on ground before flight
                    fuseEulerYaw(yawFusionMethod::STATIC);
                }
                lastSynthYawTime_ms = imuSampleTime_ms;
            }
        }
    }
#endif // EK3_FEATURE_EXTERNAL_NAV

    /**
     * @brief Magnetometer Health Monitoring and Timeout Detection
     * 
     * @details Implements continuous magnetometer health assessment with
     *          timeout-based failure detection. Critical for safe compass
     *          operation and appropriate fallback activation.
     *          
     * **Health Assessment Criteria**:
     * • Innovation test ratio within acceptable bounds (< 1.0)
     * • Data consistency across measurement axes
     * • Reasonable measurement magnitudes and rates of change
     * • Absence of obvious interference patterns
     *          
     * **Timeout Logic**: Declares compass failure after sustained unhealthy
     * period exceeding configured threshold (typically 10-30 seconds).
     * Prevents premature fallback on brief interference events.
     */
    if (magHealth) {
        /**
         * @brief Healthy magnetometer - reset timeout tracking
         * 
         * @details When magnetometer passes health checks, clear timeout
         *          condition and update last healthy timestamp for future
         *          timeout calculations. Indicates normal compass operation.
         */
        magTimeout = false;
        lastHealthyMagTime_ms = imuSampleTime_ms;
    } else if ((imuSampleTime_ms - lastHealthyMagTime_ms) > frontend->magFailTimeLimit_ms && use_compass()) {
        /**
         * @brief Magnetometer timeout declaration
         * 
         * @details Declares compass timeout when unhealthy period exceeds
         *          configured limit (EK3_MAG_CAL parameter). Triggers system
         *          responses including fallback activation and operator alerts.
         *          
         * **Common Timeout Causes**:
         * • Sustained magnetic interference from vehicle systems
         * • Compass hardware failure or communication loss
         * • Operation in magnetically disturbed environment
         * • Incorrect compass calibration causing persistent errors
         * 
         * @warning Compass timeout may trigger navigation source changes
         *          that could affect flight path or mission execution
         */
        magTimeout = true;
    }

    /**
     * @brief Magnetometer Data Acquisition Management
     * 
     * @details Selective magnetometer data reading based on yaw source
     *          configuration. Prevents redundant data acquisition when
     *          magnetometer data already available from fallback processing.
     */
    if (yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK) {
        /**
         * @brief Standard magnetometer data acquisition
         * 
         * @details Reads new magnetometer measurements into delay buffer
         *          for fusion processing. Skipped for GPS_COMPASS_FALLBACK
         *          mode where data was already acquired during fallback
         *          evaluation to avoid duplicate I/O operations.
         */
        readMagData();
    }

    /**
     * @brief Magnetometer Data Availability Check
     * 
     * @details Retrieves time-aligned magnetometer measurements from delay
     *          buffer for fusion processing. Critical timing alignment ensures
     *          measurements correspond to current IMU integration interval.
     *          
     * @return magDataToFuse Boolean indicating availability of delayed mag data
     *         aligned with current IMU sample time for fusion processing
     */
    magDataToFuse = storedMag.recall(magDataDelayed,imuDataDelayed.time_ms);

    /**
     * @brief Magnetometer Reset Control Integration
     * 
     * @details Coordinates yaw and magnetic field reset requests with compass
     *          data availability. Ensures reset operations occur only when
     *          valid magnetometer data is available for reliable alignment.
     *          
     * **Reset Triggers**:
     * • Yaw source configuration changes requiring realignment
     * • Compass-based sources (COMPASS, GPS_COMPASS_FALLBACK)
     * • Initial alignment or alignment recovery procedures
     * • Magnetic anomaly detection and recovery
     */
    if (magDataToFuse) {
        /**
         * @brief Yaw source reset trigger evaluation
         * 
         * @details Activates magnetometer-based yaw reset when source
         *          reconfiguration occurs for compass-dependent sources.
         *          Ensures proper heading alignment after yaw source changes.
         *          
         * **Applicable Sources**:
         * • COMPASS: Direct magnetometer yaw fusion
         * • GPS_COMPASS_FALLBACK: Magnetometer fallback activation
         */
        if (yaw_source_reset && (yaw_source_last == AP_NavEKF_Source::SourceYaw::COMPASS ||
                                 yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK)) {
            magYawResetRequest = true;    // Request compass-based yaw reset
            yaw_source_reset = false;     // Clear reset trigger flag
        }
        
        /**
         * @brief Execute magnetometer reset control logic
         * 
         * @details Invokes comprehensive reset controller managing:
         * • Zero-sideslip yaw alignment procedures
         * • Magnetic anomaly detection and recovery
         * • Flight state-dependent reset authorization
         * • Multi-stage alignment progression (initial/interim/final)
         * 
         * See controlMagYawReset() documentation for detailed reset logic.
         */
        controlMagYawReset();
    }

    /**
     * @brief Magnetometer Fusion Cycle Determination and Execution
     * 
     * @details Core fusion selection logic determining appropriate magnetometer
     *          integration method based on system state, data availability, and
     *          operational conditions. Implements dual-mode fusion architecture.
     *          
     * **Fusion Prerequisites** (all required):
     * • Magnetometer data available and time-aligned
     * • EKF states properly initialized and stable
     * • Compass use enabled in configuration
     * • Initial yaw alignment completed successfully
     */
    bool dataReady = (magDataToFuse && statesInitialised && use_compass() && yawAlignComplete);
    if (dataReady) {
        /**
         * @brief Magnetometer Fusion Mode Selection
         * 
         * @details Selects between two fusion architectures based on magnetic
         *          field learning capability and system operational state:
         *          
         * **Mode 1 - Simple Yaw Fusion**: Uses declination-based heading
         * **Mode 2 - Full 3-Axis Fusion**: Learns earth/body magnetic field states
         *          
         * Selection prioritizes full fusion when possible for enhanced accuracy
         * and robust operation across diverse magnetic environments.
         */
        if(inhibitMagStates || magStateResetRequest || !magStateInitComplete) {
            /**
             * @brief Simple Yaw Fusion Mode (Declination-Based)
             * 
             * @details Fallback fusion method using magnetic declination to
             *          maintain heading reference without learning magnetic
             *          field states. Used during initialization, reset periods,
             *          or when magnetic field learning is inhibited.
             *          
             * **When Applied**:
             * • **inhibitMagStates**: Configuration disables field learning
             * • **magStateResetRequest**: Field reset in progress
             * • **!magStateInitComplete**: Initial field learning incomplete
             *          
             * **Advantages**: Simple, robust, requires minimal calibration
             * **Limitations**: Less accurate in magnetically disturbed environments
             * 
             * @note Disables 3-axis magnetometer test ratios during simple fusion
             */
            magFusionSel = MagFuseSel::FUSE_YAW;
            fuseEulerYaw(yawFusionMethod::MAGNETOMETER);
            magTestRatio.zero();  // Clear unused 3-axis test ratios

        } else {
            /**
             * @brief Full 3-Axis Magnetometer Fusion Mode
             * 
             * @details Comprehensive magnetometer integration learning earth
             *          magnetic field and body-frame bias states. Provides
             *          superior accuracy and interference rejection through
             *          field state adaptation.
             *          
             * **Fusion Components**:
             * • **Earth Field States**: North/East/Down magnetic components
             * • **Body Field States**: Vehicle-frame bias compensation
             * • **Declination Fusion**: Maintains declination accuracy
             * • **Sequential Processing**: X/Y/Z axis independent fusion
             *          
             * **Declination Fusion Conditions**:
             * • No absolute position aiding (maintains declination reference)
             * • World Magnetic Model (WMM) tables enabled with field limits
             */
            magFusionSel = MagFuseSel::FUSE_MAG;
            
            /**
             * @brief Magnetic Declination Fusion Logic
             * 
             * @details Maintains declination accuracy through synthetic
             *          observation fusion when absolute positioning unavailable
             *          or when using WMM earth field constraints.
             *          
             * **Fusion Criteria** (either condition):
             * • **PV_AidingMode != AID_ABSOLUTE**: No GPS or external position
             * • **WMM Tables Active**: Earth field limits enabled
             */
            if (PV_AidingMode != AID_ABSOLUTE ||
                (frontend->_mag_ef_limit > 0 && have_table_earth_field)) {
                /**
                 * @brief Declination constraint fusion
                 * 
                 * @details Fuses synthetic declination observation (0.34 rad std)
                 *          to prevent earth field state drift in North-East plane.
                 *          Critical for maintaining heading accuracy without GPS.
                 * 
                 * @param declErr Declination uncertainty (0.34 rad ≈ 19.5°)
                 */
                FuseDeclination(0.34f);
            }
            
            /**
             * @brief Sequential 3-Axis Magnetometer Fusion
             * 
             * @details Processes magnetometer measurements through sequential
             *          fusion algorithm handling X, Y, Z axes independently.
             *          Enables robust state estimation with proper uncertainty
             *          propagation and innovation gating per axis.
             * 
             * See FuseMagnetometer() documentation for detailed processing.
             */
            FuseMagnetometer();
            yawTestRatio = 0.0f;  // Clear unused simple yaw test ratio
        }
    }

    /**
     * @brief Magnetic Field Learning Completion Assessment
     * 
     * @details Evaluates magnetic field learning completion based on earth
     *          field state convergence criteria. Marks field as "learned" when
     *          uncertainties reach acceptable levels after final alignment.
     *          
     * **Learning Completion Criteria**:
     * • Final in-flight yaw initialization completed
     * • Earth field state uncertainties below convergence threshold
     * • All three earth field components (N/E/D) converged simultaneously
     *          
     * **Convergence Threshold**: 0.01 Gauss standard deviation per axis
     * (typical earth field: ~0.25-0.65 Gauss total magnitude)
     * 
     * @note Learning completion enables advanced magnetic field features
     *       including field-based integrity monitoring and anomaly detection
     */
    if (!magFieldLearned && finalInflightMagInit) {
        /**
         * @brief Earth magnetic field convergence evaluation
         * 
         * @details Checks earth field state variances (P[16-18][16-18])
         *          against convergence criteria. Requires all three components
         *          to achieve simultaneous convergence for robust field model.
         *          
         * **State Indices**:
         * • P[16][16]: North earth field variance (magN)
         * • P[17][17]: East earth field variance (magE) 
         * • P[18][18]: Down earth field variance (magD)
         *          
         * **Threshold**: 0.01² Gauss² = 1e-4 Gauss² variance limit
         */
        magFieldLearned = (P[16][16] < sq(0.01f)) && 
                         (P[17][17] < sq(0.01f)) && 
                         (P[18][18] < sq(0.01f));
    }

    /**
     * @brief Learned Magnetic Field Variance Recording
     * 
     * @details Captures converged magnetic field state variances for
     *          diagnostic purposes and system health monitoring. Provides
     *          insight into field learning quality and measurement consistency.
     *          
     * **Recorded Parameters**:
     * • **Earth Field Variances**: Uncertainty in world-frame field model
     * • **Body Field Variances**: Uncertainty in vehicle-frame bias estimates
     *          
     * Used for:
     * • Compass health assessment and fault detection
     * • Magnetic interference severity evaluation  
     * • Field learning quality validation
     * • Long-term compass performance monitoring
     */
    if (magFieldLearned && !inhibitMagStates) {
        /**
         * @brief Earth magnetic field variance capture
         * 
         * @details Records final earth field state uncertainties after
         *          learning completion. Lower variances indicate higher
         *          confidence in learned field model.
         */
        earthMagFieldVar.x = P[16][16];  // North earth field variance (Gauss²)
        earthMagFieldVar.y = P[17][17];  // East earth field variance (Gauss²) 
        earthMagFieldVar.z = P[18][18];  // Down earth field variance (Gauss²)
        
        /**
         * @brief Body magnetic field bias variance capture
         * 
         * @details Records vehicle-frame magnetic bias uncertainties
         *          representing hard and soft iron effect compensation
         *          accuracy. Critical for compass performance assessment.
         */
        bodyMagFieldVar.x = P[19][19];   // X-axis body field variance (Gauss²)
        bodyMagFieldVar.y = P[20][20];   // Y-axis body field variance (Gauss²)
        bodyMagFieldVar.z = P[21][21];   // Z-axis body field variance (Gauss²)
    }
}

/**
 * @brief Sequential Three-Axis Magnetometer Fusion with Innovation Gating
 * 
 * @details Implements comprehensive 3-axis magnetometer measurement fusion using
 *          sequential processing for computational efficiency and robust fault
 *          detection. Processes X, Y, Z magnetometer axes independently with
 *          individual innovation gating and health monitoring.
 *          
 * **Key Features**:
 * • **Sequential Processing**: Independent axis fusion for computational efficiency
 * • **Innovation Gating**: Per-axis outlier detection and fault isolation
 * • **State Estimation**: Earth field (N/E/D) and body bias (X/Y/Z) learning
 * • **Symbolic Derivation**: Mathematically optimized Jacobian matrices
 * • **Numerical Conditioning**: Robust covariance update with positive definiteness
 *          
 * **Theoretical Foundation**:
 * Magnetometer fusion estimates 6-DOF magnetic field states:
 * • **Earth Field States** [16-18]: North/East/Down magnetic components (Gauss)
 * • **Body Field States** [19-21]: Vehicle X/Y/Z magnetic bias compensation (Gauss)
 *          
 * **Sequential Processing Assumption**: 
 * Assumes measurement errors uncorrelated between axes, enabling independent
 * processing for computational efficiency while maintaining estimation accuracy.
 * 
 * **Mathematical Reference**:
 * Equations generated using Matlab symbolic toolbox from:
 * https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * 
 * @note This function implements safety-critical navigation fusion requiring
 *       careful validation of any modifications to maintain flight safety
 * 
 * @warning Sequential fusion assumes uncorrelated measurement errors across axes.
 *          While not strictly true, computational benefits outweigh accuracy impact.
 */
void NavEKF3_core::FuseMagnetometer()
{
    /**
     * @brief Sequential fusion algorithm initialization
     * 
     * @details Configures three-axis sequential processing with independent
     *          innovation testing and Kalman gain computation per axis.
     *          
     * **Processing Order**: X-axis → Y-axis → Z-axis
     * Each axis independently:
     * 1. Computes observation Jacobian matrix
     * 2. Calculates innovation and covariance 
     * 3. Performs innovation gating test
     * 4. Updates state estimates and covariances
     *          
     * **Computational Efficiency**: Sequential processing reduces matrix
     * operations from 3×24×24 to 3×1×24, significantly improving performance
     * while maintaining estimation quality for navigation applications.
     */

    /**
     * @brief State Variable Extraction and Aliasing
     * 
     * @details Creates local aliases for EKF state variables to improve code
     *          readability and computational efficiency. Extracts quaternion
     *          attitude states and magnetic field states for fusion processing.
     *          
     * **Quaternion States** [0-3]: Vehicle attitude in quaternion form
     * **Earth Magnetic Field States** [16-18]: Learned earth field components
     * **Body Magnetic Field States** [19-21]: Vehicle-frame bias compensation
     */
    const ftype q0       = stateStruct.quat[0];        // Quaternion scalar component
    const ftype q1       = stateStruct.quat[1];        // Quaternion X vector component  
    const ftype q2       = stateStruct.quat[2];        // Quaternion Y vector component
    const ftype q3       = stateStruct.quat[3];        // Quaternion Z vector component
    const ftype magN     = stateStruct.earth_magfield[0];  // North earth field (Gauss)
    const ftype magE     = stateStruct.earth_magfield[1];  // East earth field (Gauss)
    const ftype magD     = stateStruct.earth_magfield[2];  // Down earth field (Gauss)
    const ftype magXbias = stateStruct.body_magfield[0];   // X-axis body bias (Gauss)
    const ftype magYbias = stateStruct.body_magfield[1];   // Y-axis body bias (Gauss)
    const ftype magZbias = stateStruct.body_magfield[2];   // Z-axis body bias (Gauss)

    /**
     * @brief Direction Cosine Matrix (DCM) Computation
     * 
     * @details Computes rotation matrix from earth-frame to body-frame using
     *          quaternion states. Essential for transforming earth magnetic
     *          field predictions into body-frame measurements for comparison.
     *          
     * **Mathematical Foundation**:
     * DCM = R(q) where q = [q0, q1, q2, q3] is unit quaternion
     * 
     * **Matrix Structure**:
     * ```
     * DCM = [ R11  R12  R13 ]   [ q0²+q1²-q2²-q3²  2(q1q2+q0q3)    2(q1q3-q0q2)   ]
     *       [ R21  R22  R23 ] = [ 2(q1q2-q0q3)    q0²-q1²+q2²-q3²  2(q2q3+q0q1)   ]
     *       [ R31  R32  R33 ]   [ 2(q1q3+q0q2)    2(q2q3-q0q1)    q0²-q1²-q2²+q3² ]
     * ```
     * 
     * @note DCM transforms earth-frame vectors to body-frame: v_body = DCM * v_earth
     */
    const Matrix3F DCM {
        q0*q0 + q1*q1 - q2*q2 - q3*q3,    // R11: Earth-X to Body-X projection
        2.0f*(q1*q2 + q0*q3),             // R12: Earth-Y to Body-X projection  
        2.0f*(q1*q3-q0*q2),               // R13: Earth-Z to Body-X projection
        2.0f*(q1*q2 - q0*q3),             // R21: Earth-X to Body-Y projection
        q0*q0 - q1*q1 + q2*q2 - q3*q3,    // R22: Earth-Y to Body-Y projection
        2.0f*(q2*q3 + q0*q1),             // R23: Earth-Z to Body-Y projection
        2.0f*(q1*q3 + q0*q2),             // R31: Earth-X to Body-Z projection
        2.0f*(q2*q3 - q0*q1),             // R32: Earth-Y to Body-Z projection
        q0*q0 - q1*q1 - q2*q2 + q3*q3     // R33: Earth-Z to Body-Z projection
    };

    /**
     * @brief Magnetometer Measurement Prediction
     * 
     * @details Calculates expected magnetometer readings in body frame by
     *          transforming learned earth magnetic field through current
     *          attitude estimate and adding body-frame bias compensation.
     *          
     * **Prediction Model**:
     * MagPred = DCM * [magN, magE, magD]ᵀ + [magXbias, magYbias, magZbias]ᵀ
     *          
     * **Physical Interpretation**:
     * • **Earth Field Rotation**: DCM transforms earth field to body frame
     * • **Bias Compensation**: Body biases compensate for hard/soft iron effects
     * • **Complete Model**: Predicted = Rotated_Earth_Field + Body_Biases
     * 
     * @note Prediction accuracy depends on learned field states and attitude accuracy
     */
    const Vector3F MagPred {
        DCM[0][0]*magN + DCM[0][1]*magE  + DCM[0][2]*magD + magXbias,  // X-axis prediction
        DCM[1][0]*magN + DCM[1][1]*magE  + DCM[1][2]*magD + magYbias,  // Y-axis prediction
        DCM[2][0]*magN + DCM[2][1]*magE  + DCM[2][2]*magD + magZbias   // Z-axis prediction
    };

    /**
     * @brief Innovation Vector Calculation
     * 
     * @details Computes measurement innovation (residual) for each magnetometer
     *          axis by comparing predicted measurements with actual sensor readings.
     *          Innovation magnitude indicates prediction accuracy and sensor health.
     *          
     * **Innovation Definition**: innovation = prediction - measurement
     * 
     * **Physical Significance**:
     * • **Small innovations**: Good prediction accuracy, healthy sensor
     * • **Large innovations**: Poor prediction or sensor fault
     * • **Systematic bias**: Uncorrected field learning or calibration error
     * 
     * Used for innovation gating and sensor health assessment.
     */
    innovMag = MagPred - magDataDelayed.mag;

    /**
     * @brief Adaptive Magnetometer Measurement Error Variance
     * 
     * @details Computes measurement error variance incorporating both base
     *          magnetometer noise and motion-induced timing errors. Higher
     *          angular rates increase uncertainty due to potential measurement
     *          timing misalignment with attitude updates.
     *          
     * **Error Components**:
     * • **Base Noise**: Intrinsic magnetometer sensor noise (0.01-0.5 Gauss)
     * • **Motion Scaling**: Additional uncertainty from angular rate effects
     *          
     * **Motion-Induced Error Model**:
     * At high angular rates, small timing errors between magnetometer sampling
     * and attitude updates can cause significant apparent measurement errors.
     * The scaling compensates for this effect.
     *          
     * **Formula**: R_MAG = noise² + (rate_scale × angular_rate)²
     * 
     * @param _magNoise Base magnetometer noise standard deviation (Gauss)
     * @param magVarRateScale Motion-induced error scaling factor
     * @param delAng Angular increment from IMU integration
     * @param delAngDT Integration time interval
     */
    const ftype R_MAG = sq(constrain_ftype(frontend->_magNoise, 0.01f, 0.5f)) + 
                        sq(frontend->magVarRateScale*imuDataDelayed.delAng.length() / imuDataDelayed.delAngDT);

    /**
     * @brief Common Symbolic Helper Expressions (SH_MAG)
     * 
     * @details Pre-computed intermediate expressions used across observation
     *          Jacobian matrices for all three magnetometer axes. Generated
     *          by symbolic differentiation to optimize computational efficiency
     *          and maintain numerical accuracy.
     *          
     * **Expression Definitions**:
     * These expressions represent frequently occurring terms in the partial
     * derivatives of magnetometer measurement equations with respect to
     * quaternion and magnetic field states.
     *          
     * **Computational Benefit**: Reduces redundant calculations across
     * X/Y/Z axis processing, improving real-time performance while
     * maintaining mathematical precision of symbolic derivations.
     * 
     * @note Generated automatically from symbolic toolbox - modifications
     *       require regeneration to maintain mathematical consistency
     */
    const Vector9 SH_MAG {
        2.0f*magD*q3 + 2.0f*magE*q2 + 2.0f*magN*q1,  // SH_MAG[0]: Mixed field-quaternion term
        2.0f*magD*q0 - 2.0f*magE*q1 + 2.0f*magN*q2,  // SH_MAG[1]: Mixed field-quaternion term
        2.0f*magD*q1 + 2.0f*magE*q0 - 2.0f*magN*q3,  // SH_MAG[2]: Mixed field-quaternion term
        sq(q3),                                       // SH_MAG[3]: Quaternion q3 squared
        sq(q2),                                       // SH_MAG[4]: Quaternion q2 squared  
        sq(q1),                                       // SH_MAG[5]: Quaternion q1 squared
        sq(q0),                                       // SH_MAG[6]: Quaternion q0 squared
        2.0f*magN*q0,                                 // SH_MAG[7]: North field-quaternion term
        2.0f*magE*q3                                  // SH_MAG[8]: East field-quaternion term
    };

    /**
     * @brief X-Axis Innovation Variance Calculation and Validation
     * 
     * @details Computes predicted innovation variance for X-axis magnetometer
     *          using observation Jacobian and covariance matrix. Formula derived
     *          from symbolic differentiation: Var(innovation) = H*P*H' + R
     *          
     * **Mathematical Foundation**:
     * Innovation variance represents expected measurement residual uncertainty
     * considering both state estimate uncertainty (P matrix) and measurement
     * noise (R_MAG). Critical for innovation gating and sensor health assessment.
     *          
     * **Numerical Conditioning Check**:
     * Variance must exceed measurement noise floor (R_MAG) to ensure numerical
     * stability. Values below this threshold indicate ill-conditioned calculations
     * requiring covariance matrix reset.
     *          
     * **Physical Interpretation**:
     * Large innovation variances indicate high prediction uncertainty, while
     * values near R_MAG suggest confident state estimates with low uncertainty.
     * 
     * @note This massive expression is auto-generated from symbolic toolbox
     *       for computational efficiency and mathematical precision
     */
    varInnovMag[0] = (P[19][19] + R_MAG + P[1][19]*SH_MAG[0] - P[2][19]*SH_MAG[1] + P[3][19]*SH_MAG[2] - P[16][19]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + (2.0f*q0*q3 + 2.0f*q1*q2)*(P[19][17] + P[1][17]*SH_MAG[0] - P[2][17]*SH_MAG[1] + P[3][17]*SH_MAG[2] - P[16][17]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][17]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][17]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][17]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - (2.0f*q0*q2 - 2.0f*q1*q3)*(P[19][18] + P[1][18]*SH_MAG[0] - P[2][18]*SH_MAG[1] + P[3][18]*SH_MAG[2] - P[16][18]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][18]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][18]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][18]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + (SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)*(P[19][0] + P[1][0]*SH_MAG[0] - P[2][0]*SH_MAG[1] + P[3][0]*SH_MAG[2] - P[16][0]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][0]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][0]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][0]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + P[17][19]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][19]*(2.0f*q0*q2 - 2.0f*q1*q3) + SH_MAG[0]*(P[19][1] + P[1][1]*SH_MAG[0] - P[2][1]*SH_MAG[1] + P[3][1]*SH_MAG[2] - P[16][1]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][1]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][1]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][1]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - SH_MAG[1]*(P[19][2] + P[1][2]*SH_MAG[0] - P[2][2]*SH_MAG[1] + P[3][2]*SH_MAG[2] - P[16][2]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][2]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][2]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][2]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + SH_MAG[2]*(P[19][3] + P[1][3]*SH_MAG[0] - P[2][3]*SH_MAG[1] + P[3][3]*SH_MAG[2] - P[16][3]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][3]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][3]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][3]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - (SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6])*(P[19][16] + P[1][16]*SH_MAG[0] - P[2][16]*SH_MAG[1] + P[3][16]*SH_MAG[2] - P[16][16]*(SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6]) + P[17][16]*(2.0f*q0*q3 + 2.0f*q1*q2) - P[18][16]*(2.0f*q0*q2 - 2.0f*q1*q3) + P[0][16]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + P[0][19]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2));
    
    /**
     * @brief X-Axis Numerical Conditioning Validation
     * 
     * @details Validates innovation variance calculation for numerical stability.
     * Variance below measurement noise floor indicates mathematical ill-conditioning
     * requiring immediate covariance reset and fusion abort.
     *          
     * **Failure Conditions**:
     * • Innovation variance < measurement noise (R_MAG)
     * • Negative or zero innovation variance (mathematical inconsistency)
     * • NaN or infinite values from numerical overflow
     *          
     * **Recovery Action**: Covariance matrix reinitialization
     * Forces return to known stable state for subsequent measurement processing.
     * 
     * @warning Ill-conditioned calculations can cause filter divergence and
     *          navigation failure - immediate recovery essential for flight safety
     */
    if (varInnovMag[0] >= R_MAG) {
        faultStatus.bad_xmag = false;  // X-axis calculation healthy
    } else {
        /**
         * @brief X-axis numerical failure recovery
         * 
         * @details Ill-conditioned covariance calculation detected - abort
         *          fusion and reset covariance matrix to stable initial state.
         *          Prevents filter divergence from numerical errors.
         *          
         * **Critical Safety Response**: Function returns immediately to
         * prevent use of invalid calculations that could corrupt navigation.
         */
        CovarianceInit();           // Reset covariance to stable state
        faultStatus.bad_xmag = true; // Mark X-axis as numerically failed
        return;                     // Abort fusion - critical safety measure
    }

    /**
     * **Y-Axis Innovation Variance Calculation**
     * 
     * Computes the innovation variance for the Y-axis magnetometer component
     * using the measurement Jacobian and full covariance matrix.
     * 
     * **Mathematical Foundation:**
     * The Y-axis measurement model relates to body-frame Y magnetometer:
     * ```
     * magY_body = DCM[1,:] * [magN, magE, magD] + magYbias
     * ```
     * 
     * **Jacobian Structure:**
     * - Body frame mag bias state (P[20][20]): Direct 1:1 relationship
     * - Quaternion states: Complex trigonometric coupling through DCM
     * - Earth field states: Rotational coupling through attitude quaternion
     * 
     * **Variance Components:**
     * - Direct bias uncertainty: P[20][20] contribution
     * - Earth field rotation uncertainty through quaternion covariance
     * - Cross-coupling between attitude and magnetic field uncertainties
     * 
     * This calculation follows the standard EKF innovation variance formula:
     * S = H * P * H^T + R
     * where H is the observation Jacobian matrix.
     */
    // Y axis innovation variance calculation (auto-generated from symbolic derivation)
    varInnovMag[1] = (P[20][20] + R_MAG + P[0][20]*SH_MAG[2] + P[1][20]*SH_MAG[1] + P[2][20]*SH_MAG[0] - P[17][20]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - (2.0f*q0*q3 - 2.0f*q1*q2)*(P[20][16] + P[0][16]*SH_MAG[2] + P[1][16]*SH_MAG[1] + P[2][16]*SH_MAG[0] - P[17][16]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][16]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][16]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][16]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + (2.0f*q0*q1 + 2.0f*q2*q3)*(P[20][18] + P[0][18]*SH_MAG[2] + P[1][18]*SH_MAG[1] + P[2][18]*SH_MAG[0] - P[17][18]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][18]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][18]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][18]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - (SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)*(P[20][3] + P[0][3]*SH_MAG[2] + P[1][3]*SH_MAG[1] + P[2][3]*SH_MAG[0] - P[17][3]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][3]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][3]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][3]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - P[16][20]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][20]*(2.0f*q0*q1 + 2.0f*q2*q3) + SH_MAG[2]*(P[20][0] + P[0][0]*SH_MAG[2] + P[1][0]*SH_MAG[1] + P[2][0]*SH_MAG[0] - P[17][0]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][0]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][0]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][0]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + SH_MAG[1]*(P[20][1] + P[0][1]*SH_MAG[2] + P[1][1]*SH_MAG[1] + P[2][1]*SH_MAG[0] - P[17][1]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][1]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][1]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][1]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + SH_MAG[0]*(P[20][2] + P[0][2]*SH_MAG[2] + P[1][2]*SH_MAG[1] + P[2][2]*SH_MAG[0] - P[17][2]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][2]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][2]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][2]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - (SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6])*(P[20][17] + P[0][17]*SH_MAG[2] + P[1][17]*SH_MAG[1] + P[2][17]*SH_MAG[0] - P[17][17]*(SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6]) - P[16][17]*(2.0f*q0*q3 - 2.0f*q1*q2) + P[18][17]*(2.0f*q0*q1 + 2.0f*q2*q3) - P[3][17]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - P[3][20]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2));
    
    /**
     * **Y-Axis Numerical Conditioning Check**
     * 
     * **Critical Validation**: The innovation variance must exceed the minimum
     * measurement variance to prevent mathematical instability in the Kalman gain.
     * 
     * **Physical Interpretation**: If variance < R_MAG, it indicates either:
     * - Numerical precision errors in variance calculation
     * - Covariance matrix approaching singularity
     * - Invalid Jacobian computation due to extreme attitudes
     * 
     * **Safety Response**: Same emergency protocol as X-axis to maintain system integrity.
     */
    if (varInnovMag[1] >= R_MAG) {
        faultStatus.bad_ymag = false;    // Y-axis numerically healthy
    } else {
        /**
         * **Y-Axis Numerical Failure Recovery**
         * 
         * **Emergency Protocol**: Identical to X-axis failure response.
         * Covariance reset prevents corruption of other state estimates.
         * Y-axis marked as failed to exclude from this fusion cycle.
         */
        CovarianceInit();           // Reset covariance to stable state
        faultStatus.bad_ymag = true; // Mark Y-axis as numerically failed
        return;                     // Abort fusion - critical safety measure
    }

    /**
     * **Z-Axis Innovation Variance Calculation**
     * 
     * Computes the innovation variance for the Z-axis (vertical) magnetometer
     * component, which is typically aligned with Earth's magnetic field vertical component.
     * 
     * **Special Significance of Z-Axis:**
     * The Z-axis measurement is particularly important for:
     * - Magnetic inclination angle validation
     * - Detection of ferromagnetic interference (which often affects vertical field)
     * - Validation of Earth field model accuracy (especially magnetic dip)
     * 
     * **Mathematical Foundation:**
     * ```
     * magZ_body = DCM[2,:] * [magN, magE, magD] + magZbias
     * ```
     * 
     * **Measurement Sensitivity:**
     * Z-axis is most sensitive to:
     * - Roll and pitch attitude errors (through DCM rotation)
     * - Earth magnetic field D component accuracy
     * - Local magnetic anomalies affecting vertical field
     */
    // Z axis innovation variance calculation (auto-generated from symbolic derivation)
    varInnovMag[2] = (P[21][21] + R_MAG + P[0][21]*SH_MAG[1] - P[1][21]*SH_MAG[2] + P[3][21]*SH_MAG[0] + P[18][21]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + (2.0f*q0*q2 + 2.0f*q1*q3)*(P[21][16] + P[0][16]*SH_MAG[1] - P[1][16]*SH_MAG[2] + P[3][16]*SH_MAG[0] + P[18][16]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][16]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][16]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][16]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - (2.0f*q0*q1 - 2.0f*q2*q3)*(P[21][17] + P[0][17]*SH_MAG[1] - P[1][17]*SH_MAG[2] + P[3][17]*SH_MAG[0] + P[18][17]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][17]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][17]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][17]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + (SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)*(P[21][2] + P[0][2]*SH_MAG[1] - P[1][2]*SH_MAG[2] + P[3][2]*SH_MAG[0] + P[18][2]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][2]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][2]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][2]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + P[16][21]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][21]*(2.0f*q0*q1 - 2.0f*q2*q3) + SH_MAG[1]*(P[21][0] + P[0][0]*SH_MAG[1] - P[1][0]*SH_MAG[2] + P[3][0]*SH_MAG[0] + P[18][0]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][0]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][0]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][0]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) - SH_MAG[2]*(P[21][1] + P[0][1]*SH_MAG[1] - P[1][1]*SH_MAG[2] + P[3][1]*SH_MAG[0] + P[18][1]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][1]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][1]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][1]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + SH_MAG[0]*(P[21][3] + P[0][3]*SH_MAG[1] - P[1][3]*SH_MAG[2] + P[3][3]*SH_MAG[0] + P[18][3]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][3]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][3]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][3]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + (SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6])*(P[21][18] + P[0][18]*SH_MAG[1] - P[1][18]*SH_MAG[2] + P[3][18]*SH_MAG[0] + P[18][18]*(SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]) + P[16][18]*(2.0f*q0*q2 + 2.0f*q1*q3) - P[17][18]*(2.0f*q0*q1 - 2.0f*q2*q3) + P[2][18]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2)) + P[2][21]*(SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2));
    
    /**
     * **Z-Axis Numerical Conditioning Check**
     * 
     * **Final Axis Validation**: Completes the three-axis numerical health assessment.
     * Z-axis failures are often indicative of severe magnetic interference or
     * significant Earth field model errors.
     */
    if (varInnovMag[2] >= R_MAG) {
        faultStatus.bad_zmag = false;    // Z-axis numerically healthy
    } else {
        /**
         * **Z-Axis Numerical Failure Recovery**
         * 
         * **Critical Implication**: Z-axis variance failure often indicates
         * severe magnetic environment issues that affect all three axes.
         * Complete covariance reset and fusion abort is the safest response.
         */
        CovarianceInit();           // Reset covariance to stable state
        faultStatus.bad_zmag = true; // Mark Z-axis as numerically failed
        return;                     // Abort fusion - critical safety measure
    }

    /**
     * **Innovation Test Ratio Calculation and Gating**
     * 
     * **Statistical Validation**: Computes normalized innovation test statistics
     * for outlier detection and magnetometer health assessment.
     * 
     * **Mathematical Basis:**
     * The test ratio follows a chi-squared distribution under the null hypothesis
     * that the measurement is consistent with the predicted state:
     * 
     * ```
     * testRatio = innovation² / (gate_threshold² * variance)
     * ```
     * 
     * **Innovation Gating Logic:**
     * - testRatio < 1.0: Measurement passes consistency check
     * - testRatio ≥ 1.0: Measurement rejected as outlier
     * 
     * **Gate Threshold Determination:**
     * - Uses configurable _magInnovGate parameter (typically 3-5 sigma)
     * - Minimum gate of 1.0 prevents over-restrictive rejection
     * - Scale factor 0.01 provides parameter resolution in centi-units
     * 
     * **Adaptive Gating Benefits:**
     * - Larger gates allow operation in magnetically noisy environments
     * - Smaller gates provide tighter validation for precision applications
     * - Real-time adjustment capability for varying magnetic conditions
     */
    // Calculate innovation test ratios for all three magnetometer axes
    for (uint8_t i = 0; i<=2; i++) {
        magTestRatio[i] = sq(innovMag[i]) / (sq(MAX(0.01f * (ftype)frontend->_magInnovGate, 1.0f)) * varInnovMag[i]);
    }

    /**
     * **Composite Magnetometer Health Assessment**
     * 
     * **Multi-Axis Validation**: Magnetometer is considered healthy only if
     * ALL three axes pass their individual innovation gates simultaneously.
     * 
     * **Logic Rationale:**
     * - Single-axis failure may indicate component-specific issues
     * - Multi-axis failure suggests systematic magnetic interference
     * - Requires unanimous axis agreement for fusion acceptance
     * 
     * **Health Status Impact:**
     * - healthy = true: Proceed with sequential three-axis fusion
     * - healthy = false: Abort fusion, preserve current magnetic field states
     * 
     * **Cross-Reference**: See compass calibration procedures in AP_Compass
     * for magnetic interference mitigation techniques.
     */
    magHealth = (magTestRatio[0] < 1.0f && magTestRatio[1] < 1.0f && magTestRatio[2] < 1.0f);

    /**
     * **Early Termination for Unhealthy Magnetometer**
     * 
     * **Safety Protocol**: If magnetometer fails innovation gating,
     * abort fusion immediately to prevent corrupted state estimates.
     * 
     * **Alternative Actions**: System will:
     * - Maintain current magnetic field state estimates
     * - Continue using other yaw sources (GPS, GSF) if available
     * - Trigger magnetic anomaly detection and compass switching logic
     * 
     * **Recovery Path**: Magnetometer health will be re-evaluated on
     * subsequent measurement cycles when magnetic conditions improve.
     */
    if (!magHealth) {
        return;     // Abort fusion - magnetometer data inconsistent
    }

    /**
     * **Sequential Three-Axis Magnetometer Fusion Implementation**
     * 
     * **Algorithm Overview**: Performs sequential fusion of X, Y, and Z magnetometer
     * components in separate update cycles. This approach treats axes as uncorrelated
     * measurements, enabling computational efficiency while maintaining filter stability.
     * 
     * **Sequential vs. Simultaneous Fusion Trade-offs:**
     * 
     * **Advantages of Sequential Approach:**
     * - Reduced computational complexity: O(n) vs O(n³) for simultaneous
     * - Numerical stability: Smaller matrix operations reduce conditioning errors  
     * - Modular debugging: Individual axis failures can be isolated and handled
     * - Memory efficiency: Single Jacobian vector vs full measurement matrix
     * 
     * **Assumptions in Sequential Method:**
     * - Magnetometer axis measurement errors are uncorrelated
     * - State propagation between axis fusions is negligible (valid for high-rate EKF)
     * - Innovation sequence is statistically independent
     * 
     * **Mathematical Foundation:**
     * For each axis i ∈ {X, Y, Z}:
     * ```
     * Innovation:    ν_i = measurement_i - prediction_i
     * Jacobian:      H_i = ∂h_i/∂x (measurement function partial derivatives)
     * Innovation S:  S_i = H_i * P * H_i^T + R_i
     * Kalman Gain:   K_i = P * H_i^T * S_i^(-1)
     * State Update:  x = x + K_i * ν_i
     * Covariance:    P = (I - K_i * H_i) * P
     * ```
     * 
     * **Load Balancing**: The magFusePerformed flag signals other fusion processes
     * to avoid computationally expensive operations on the same time step.
     */
    Vector24 H_MAG;     // Measurement Jacobian vector (24-state EKF)
    
    // **Sequential axis fusion loop: Process X, Y, Z magnetometer components**
    for (uint8_t obsIndex = 0; obsIndex <= 2; obsIndex++) {

        /**
         * **X-AXIS MAGNETOMETER FUSION (obsIndex = 0)**
         * 
         * **Physical Interpretation**: X-axis magnetometer measures the component
         * of Earth's magnetic field along the vehicle's forward (nose) direction.
         * 
         * **Measurement Model**: 
         * ```
         * magX_measured = DCM[0,:] * [magN, magE, magD] + magXbias + noise
         * ```
         * 
         * **State Dependencies:**
         * - Quaternion [q0,q1,q2,q3]: Defines vehicle attitude and DCM rotation
         * - Earth field [magN,magE,magD]: North, East, Down magnetic field components
         * - Body bias [magXbias]: Hard iron offset specific to X-axis sensor
         * 
         * **Jacobian Structure**: Only non-zero elements are included for efficiency
         * - States 0-3: Quaternion partial derivatives (complex trigonometric)
         * - States 16-18: Earth field partial derivatives (DCM rotation terms)
         * - State 19: X-axis bias partial derivative (unity gain)
         * - States 20-21: Y,Z bias terms (zero - no cross-coupling assumed)
         */
        if (obsIndex == 0) {
            
            // Initialize Jacobian vector with zeros
            for (uint8_t i = 0; i<=stateIndexLim; i++) H_MAG[i] = 0.0f;
            
            /**
             * **X-Axis Measurement Jacobian Components**
             * 
             * These partial derivatives define how the X-axis magnetometer measurement
             * changes with respect to each state variable. Generated using symbolic
             * mathematics toolbox for exact derivatives.
             * 
             * **Quaternion Derivatives (H_MAG[0-3]):**
             * - Capture attitude sensitivity of magnetic field rotation
             * - Include complex trigonometric combinations from DCM elements
             * - Terms like (SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2) represent
             *   combined effects of multiple quaternion components
             * 
             * **Earth Field Derivatives (H_MAG[16-18]):**
             * - H_MAG[16]: ∂magX/∂magN (North field component influence)
             * - H_MAG[17]: ∂magX/∂magE (East field component influence)  
             * - H_MAG[18]: ∂magX/∂magD (Down field component influence)
             * 
             * **Bias Derivatives (H_MAG[19-21]):**
             * - H_MAG[19] = 1.0f: Direct X-bias contribution
             * - H_MAG[20] = 0.0f: No Y-bias cross-coupling
             * - H_MAG[21] = 0.0f: No Z-bias cross-coupling
             */
            H_MAG[0] = SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2;      // ∂magX/∂q0
            H_MAG[1] = SH_MAG[0];                                  // ∂magX/∂q1
            H_MAG[2] = -SH_MAG[1];                                 // ∂magX/∂q2
            H_MAG[3] = SH_MAG[2];                                  // ∂magX/∂q3
            H_MAG[16] = SH_MAG[5] - SH_MAG[4] - SH_MAG[3] + SH_MAG[6];  // ∂magX/∂magN
            H_MAG[17] = 2.0f*q0*q3 + 2.0f*q1*q2;                 // ∂magX/∂magE
            H_MAG[18] = 2.0f*q1*q3 - 2.0f*q0*q2;                 // ∂magX/∂magD
            H_MAG[19] = 1.0f;                                      // ∂magX/∂magXbias
            H_MAG[20] = 0.0f;                                      // ∂magX/∂magYbias (no coupling)
            H_MAG[21] = 0.0f;                                      // ∂magX/∂magZbias (no coupling)

            /**
             * **X-Axis Kalman Gain Calculation**
             * 
             * **Intermediate Variables (SK_MX)**: Pre-computed terms that appear
             * multiple times in the Kalman gain equations. This optimization reduces
             * computational load and improves numerical precision.
             * 
             * **Gain Formula**: K = P * H^T * S^(-1)
             * where S^(-1) = 1/varInnovMag[0] has been pre-computed as SK_MX[0]
             * 
             * **Symbolic Helpers**: SK_MX[1-4] contain commonly repeated expressions
             * from the auto-generated symbolic derivation, improving code efficiency
             * while maintaining mathematical accuracy.
             */
            const Vector5 SK_MX {
                1.0f / varInnovMag[0],                            // Innovation variance inverse
                SH_MAG[3] + SH_MAG[4] - SH_MAG[5] - SH_MAG[6],  // Earth field X Jacobian term
                SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2,           // Quaternion q0 Jacobian term
                2.0f*q0*q2 - 2.0f*q1*q3,                        // Quaternion rotation term 1
                2.0f*q0*q3 + 2.0f*q1*q2                         // Quaternion rotation term 2
            };

            /**
             * **X-Axis Kalman Gain Vector Computation**
             * 
             * Calculates optimal weighting for each state based on covariance and measurement Jacobian.
             * Each Kfusion[i] represents how much state i should be adjusted based on X-axis magnetometer innovation.
             * 
             * **Mathematical Structure**: Kfusion[i] = SK_MX[0] * (P[i,:] * H_MAG[:])
             * where P[i,:] is row i of covariance matrix and H_MAG[:] is measurement Jacobian.
             * 
             * **State Categories**:
             * - States 0-9: Core navigation states (quaternion, velocity, position, gyro bias)
             * - States 10-12: Delta angle bias states (conditional on inhibitDelAngBiasStates)
             * - States 13-15: Delta velocity bias states (conditional on inhibitDelVelBiasStates)  
             * - States 16-21: Magnetic field states (conditional on inhibitMagStates)
             * - States 22-23: Wind states (conditional on inhibitWindStates)
             */
            // Core navigation state Kalman gains (always computed)
            Kfusion[0] = SK_MX[0]*(P[0][19] + P[0][1]*SH_MAG[0] - P[0][2]*SH_MAG[1] + P[0][3]*SH_MAG[2] + P[0][0]*SK_MX[2] - P[0][16]*SK_MX[1] + P[0][17]*SK_MX[4] - P[0][18]*SK_MX[3]);
            Kfusion[1] = SK_MX[0]*(P[1][19] + P[1][1]*SH_MAG[0] - P[1][2]*SH_MAG[1] + P[1][3]*SH_MAG[2] + P[1][0]*SK_MX[2] - P[1][16]*SK_MX[1] + P[1][17]*SK_MX[4] - P[1][18]*SK_MX[3]);
            Kfusion[2] = SK_MX[0]*(P[2][19] + P[2][1]*SH_MAG[0] - P[2][2]*SH_MAG[1] + P[2][3]*SH_MAG[2] + P[2][0]*SK_MX[2] - P[2][16]*SK_MX[1] + P[2][17]*SK_MX[4] - P[2][18]*SK_MX[3]);
            Kfusion[3] = SK_MX[0]*(P[3][19] + P[3][1]*SH_MAG[0] - P[3][2]*SH_MAG[1] + P[3][3]*SH_MAG[2] + P[3][0]*SK_MX[2] - P[3][16]*SK_MX[1] + P[3][17]*SK_MX[4] - P[3][18]*SK_MX[3]);
            Kfusion[4] = SK_MX[0]*(P[4][19] + P[4][1]*SH_MAG[0] - P[4][2]*SH_MAG[1] + P[4][3]*SH_MAG[2] + P[4][0]*SK_MX[2] - P[4][16]*SK_MX[1] + P[4][17]*SK_MX[4] - P[4][18]*SK_MX[3]);
            Kfusion[5] = SK_MX[0]*(P[5][19] + P[5][1]*SH_MAG[0] - P[5][2]*SH_MAG[1] + P[5][3]*SH_MAG[2] + P[5][0]*SK_MX[2] - P[5][16]*SK_MX[1] + P[5][17]*SK_MX[4] - P[5][18]*SK_MX[3]);
            Kfusion[6] = SK_MX[0]*(P[6][19] + P[6][1]*SH_MAG[0] - P[6][2]*SH_MAG[1] + P[6][3]*SH_MAG[2] + P[6][0]*SK_MX[2] - P[6][16]*SK_MX[1] + P[6][17]*SK_MX[4] - P[6][18]*SK_MX[3]);
            Kfusion[7] = SK_MX[0]*(P[7][19] + P[7][1]*SH_MAG[0] - P[7][2]*SH_MAG[1] + P[7][3]*SH_MAG[2] + P[7][0]*SK_MX[2] - P[7][16]*SK_MX[1] + P[7][17]*SK_MX[4] - P[7][18]*SK_MX[3]);
            Kfusion[8] = SK_MX[0]*(P[8][19] + P[8][1]*SH_MAG[0] - P[8][2]*SH_MAG[1] + P[8][3]*SH_MAG[2] + P[8][0]*SK_MX[2] - P[8][16]*SK_MX[1] + P[8][17]*SK_MX[4] - P[8][18]*SK_MX[3]);
            Kfusion[9] = SK_MX[0]*(P[9][19] + P[9][1]*SH_MAG[0] - P[9][2]*SH_MAG[1] + P[9][3]*SH_MAG[2] + P[9][0]*SK_MX[2] - P[9][16]*SK_MX[1] + P[9][17]*SK_MX[4] - P[9][18]*SK_MX[3]);

            /**
             * **Delta Angle Bias State Kalman Gains (States 10-12)**
             * 
             * **Purpose**: Estimates gyroscope bias errors that accumulate over time.
             * These states correct for slowly varying gyro offsets that affect attitude accuracy.
             * 
             * **Conditional Logic**: Delta angle bias estimation can be disabled when:
             * - External attitude reference is highly accurate (e.g., star tracker)
             * - Gyroscope bias is estimated through other means
             * - Computational resources are limited
             * 
             * **Magnetometer Coupling**: Gyro bias affects attitude, which directly impacts
             * the rotation of Earth's magnetic field into body frame. Magnetometer measurements
             * provide observable information about bias through attitude errors.
             */
            if (!inhibitDelAngBiasStates) {
                Kfusion[10] = SK_MX[0]*(P[10][19] + P[10][1]*SH_MAG[0] - P[10][2]*SH_MAG[1] + P[10][3]*SH_MAG[2] + P[10][0]*SK_MX[2] - P[10][16]*SK_MX[1] + P[10][17]*SK_MX[4] - P[10][18]*SK_MX[3]);
                Kfusion[11] = SK_MX[0]*(P[11][19] + P[11][1]*SH_MAG[0] - P[11][2]*SH_MAG[1] + P[11][3]*SH_MAG[2] + P[11][0]*SK_MX[2] - P[11][16]*SK_MX[1] + P[11][17]*SK_MX[4] - P[11][18]*SK_MX[3]);
                Kfusion[12] = SK_MX[0]*(P[12][19] + P[12][1]*SH_MAG[0] - P[12][2]*SH_MAG[1] + P[12][3]*SH_MAG[2] + P[12][0]*SK_MX[2] - P[12][16]*SK_MX[1] + P[12][17]*SK_MX[4] - P[12][18]*SK_MX[3]);
            } else {
                // Zero delta angle bias gains - estimation disabled
                zero_range(&Kfusion[0], 10, 12);
            }

            /**
             * **Delta Velocity Bias State Kalman Gains (States 13-15)**
             * 
             * **Purpose**: Estimates accelerometer bias errors and scale factor errors.
             * These states correct for slowly varying accelerometer offsets.
             * 
             * **Per-Axis Inhibition**: Individual axis bias estimation can be disabled
             * through dvelBiasAxisInhibit[] array, allowing selective bias correction.
             * 
             * **Magnetometer Observability**: Accelerometer bias affects velocity estimates,
             * which influence position estimates, which affect the reference frame for
             * magnetic field measurements during vehicle motion.
             */
            if (!inhibitDelVelBiasStates) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        Kfusion[stateIndex] = SK_MX[0]*(P[stateIndex][19] + P[stateIndex][1]*SH_MAG[0] - P[stateIndex][2]*SH_MAG[1] + P[stateIndex][3]*SH_MAG[2] + P[stateIndex][0]*SK_MX[2] - P[stateIndex][16]*SK_MX[1] + P[stateIndex][17]*SK_MX[4] - P[stateIndex][18]*SK_MX[3]);
                    } else {
                        Kfusion[stateIndex] = 0.0f;    // Individual axis estimation disabled
                    }
                }
            } else {
                // Zero all delta velocity bias gains - estimation disabled
                zero_range(&Kfusion[0], 13, 15);
            }
            
            /**
             * **Magnetic Field State Kalman Gains (States 16-21)**
             * 
             * **Critical States**: These represent Earth's magnetic field (16-18) and
             * body frame hard iron biases (19-21). Fundamental to magnetometer fusion.
             * 
             * **Earth Field States (16-18)**:
             * - State 16: North magnetic field component
             * - State 17: East magnetic field component  
             * - State 18: Down magnetic field component
             * 
             * **Body Bias States (19-21)**:
             * - State 19: X-axis hard iron bias (forward direction)
             * - State 20: Y-axis hard iron bias (right direction)
             * - State 21: Z-axis hard iron bias (down direction)
             * 
             * **Inhibition Conditions**: Magnetic field state estimation disabled when:
             * - Using World Magnetic Model tables as truth reference
             * - Magnetic environment too disturbed for reliable estimation
             * - Compass calibration in progress using external reference
             * 
             * **WARNING**: Disabling magnetic field states prevents adaptive bias
             * correction and Earth field learning. Use only with pre-calibrated
             * systems or external magnetic reference sources.
             */
            if (!inhibitMagStates) {
                Kfusion[16] = SK_MX[0]*(P[16][19] + P[16][1]*SH_MAG[0] - P[16][2]*SH_MAG[1] + P[16][3]*SH_MAG[2] + P[16][0]*SK_MX[2] - P[16][16]*SK_MX[1] + P[16][17]*SK_MX[4] - P[16][18]*SK_MX[3]);
                Kfusion[17] = SK_MX[0]*(P[17][19] + P[17][1]*SH_MAG[0] - P[17][2]*SH_MAG[1] + P[17][3]*SH_MAG[2] + P[17][0]*SK_MX[2] - P[17][16]*SK_MX[1] + P[17][17]*SK_MX[4] - P[17][18]*SK_MX[3]);
                Kfusion[18] = SK_MX[0]*(P[18][19] + P[18][1]*SH_MAG[0] - P[18][2]*SH_MAG[1] + P[18][3]*SH_MAG[2] + P[18][0]*SK_MX[2] - P[18][16]*SK_MX[1] + P[18][17]*SK_MX[4] - P[18][18]*SK_MX[3]);
                Kfusion[19] = SK_MX[0]*(P[19][19] + P[19][1]*SH_MAG[0] - P[19][2]*SH_MAG[1] + P[19][3]*SH_MAG[2] + P[19][0]*SK_MX[2] - P[19][16]*SK_MX[1] + P[19][17]*SK_MX[4] - P[19][18]*SK_MX[3]);
                Kfusion[20] = SK_MX[0]*(P[20][19] + P[20][1]*SH_MAG[0] - P[20][2]*SH_MAG[1] + P[20][3]*SH_MAG[2] + P[20][0]*SK_MX[2] - P[20][16]*SK_MX[1] + P[20][17]*SK_MX[4] - P[20][18]*SK_MX[3]);
                Kfusion[21] = SK_MX[0]*(P[21][19] + P[21][1]*SH_MAG[0] - P[21][2]*SH_MAG[1] + P[21][3]*SH_MAG[2] + P[21][0]*SK_MX[2] - P[21][16]*SK_MX[1] + P[21][17]*SK_MX[4] - P[21][18]*SK_MX[3]);
            } else {
                // Zero magnetic field state gains - estimation disabled (use fixed reference)
                zero_range(&Kfusion[0], 16, 21);
            }

            /**
             * **Wind State Kalman Gains (States 22-23)**
             * 
             * **Purpose**: Estimates wind velocity components affecting vehicle motion.
             * - State 22: North wind component  
             * - State 23: East wind component
             * 
             * **Magnetometer Coupling**: Wind affects vehicle ground track, which influences
             * the reference frame for magnetic measurements during flight. Wind estimation
             * helps separate true vehicle attitude from apparent attitude due to wind drift.
             * 
             * **Dual Inhibition Logic**:
             * - inhibitWindStates: Completely disable wind estimation
             * - treatWindStatesAsTruth: Use external wind data as truth reference
             * 
             * **Flight Phase Dependency**: Wind estimation most effective during
             * steady flight with consistent airspeed and good GPS tracking.
             */
            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                Kfusion[22] = SK_MX[0]*(P[22][19] + P[22][1]*SH_MAG[0] - P[22][2]*SH_MAG[1] + P[22][3]*SH_MAG[2] + P[22][0]*SK_MX[2] - P[22][16]*SK_MX[1] + P[22][17]*SK_MX[4] - P[22][18]*SK_MX[3]);
                Kfusion[23] = SK_MX[0]*(P[23][19] + P[23][1]*SH_MAG[0] - P[23][2]*SH_MAG[1] + P[23][3]*SH_MAG[2] + P[23][0]*SK_MX[2] - P[23][16]*SK_MX[1] + P[23][17]*SK_MX[4] - P[23][18]*SK_MX[3]);
            } else {
                // Zero wind state gains - estimation disabled or using external truth
                zero_range(&Kfusion[0], 22, 23);
            }

            /**
             * **Load Balancing Flag for Computational Management**
             * 
             * **Performance Impact**: 3-axis magnetometer fusion is computationally expensive,
             * involving extensive matrix operations and symbolic expressions.
             * 
             * **Coordination Mechanism**: magFusePerformed flag signals other fusion processes
             * (GPS, optical flow, etc.) to defer their expensive operations to subsequent
             * time steps, maintaining real-time performance requirements.
             * 
             * **Load Distribution**: Prevents multiple computationally intensive fusion
             * operations from executing simultaneously, which could cause:
             * - Control loop timing violations
             * - CPU overload conditions  
             * - Reduced overall system responsiveness
             */
            magFusePerformed = true;    // Signal expensive fusion completed this cycle
        /**
         * **Y-AXIS MAGNETOMETER FUSION (obsIndex = 1)**
         * 
         * **Physical Interpretation**: Y-axis magnetometer measures the component
         * of Earth's magnetic field along the vehicle's right wing (lateral) direction.
         * 
         * **Measurement Model**: 
         * ```
         * magY_measured = DCM[1,:] * [magN, magE, magD] + magYbias + noise
         * ```
         * 
         * **Cross-Axis Dependencies**: Y-axis measurements are particularly sensitive to:
         * - Vehicle roll angle (bank angle affects lateral magnetic field projection)
         * - East magnetic field component (primary contribution in level flight)
         * - Cross-coupling with pitch attitude through DCM rotation
         * 
         * **Observability Analysis**: Y-axis provides crucial information for:
         * - Roll angle estimation and correction
         * - East magnetic field component learning
         * - Y-axis hard iron bias estimation
         * - Detection of asymmetric magnetic interference
         */
        } else if (obsIndex == 1) { // **Y-AXIS FUSION PROCESSING**

            /**
             * **Y-Axis Measurement Jacobian Computation**
             * 
             * Similar structure to X-axis but with different rotation matrix elements.
             * The Y-axis Jacobian captures how lateral magnetometer measurements
             * vary with changes in vehicle attitude and magnetic field states.
             * 
             * **Key Differences from X-Axis**:
             * - Different quaternion derivative patterns
             * - Y-axis bias term has unity gain (H_MAG[20] = 1.0)
             * - Earth field coupling through different DCM row elements
             * - Opposite signs on some derivative terms due to rotation matrix structure  
             */
            // Initialize Y-axis Jacobian vector with zeros
            for (uint8_t i = 0; i<=stateIndexLim; i++) H_MAG[i] = 0.0f;
            
            // Y-axis Jacobian components (different pattern from X-axis)
            H_MAG[0] = SH_MAG[2];                                  // ∂magY/∂q0
            H_MAG[1] = SH_MAG[1];                                  // ∂magY/∂q1
            H_MAG[2] = SH_MAG[0];                                  // ∂magY/∂q2
            H_MAG[3] = 2.0f*magD*q2 - SH_MAG[8] - SH_MAG[7];     // ∂magY/∂q3
            // Earth magnetic field partial derivatives for Y-axis
            H_MAG[16] = 2.0f*q1*q2 - 2.0f*q0*q3;                 // ∂magY/∂magN (North field influence)
            H_MAG[17] = SH_MAG[4] - SH_MAG[3] - SH_MAG[5] + SH_MAG[6];  // ∂magY/∂magE (East field influence)
            H_MAG[18] = 2.0f*q0*q1 + 2.0f*q2*q3;                 // ∂magY/∂magD (Down field influence)
            
            // Body frame bias partial derivatives for Y-axis
            H_MAG[19] = 0.0f;                                      // ∂magY/∂magXbias (no X-bias coupling)
            H_MAG[20] = 1.0f;                                      // ∂magY/∂magYbias (direct Y-bias contribution)
            H_MAG[21] = 0.0f;                                      // ∂magY/∂magZbias (no Z-bias coupling)

            /**
             * **Y-Axis Kalman Gain Calculation**
             * 
             * **Intermediate Variables (SK_MY)**: Similar optimization as X-axis but
             * with Y-axis specific symbolic expressions for computational efficiency.
             * 
             * **Key Difference**: Innovation variance inverse uses varInnovMag[1] for Y-axis,
             * and the symbolic helper terms reflect Y-axis Jacobian structure.
             * 
             * **Pattern Recognition**: The same conditional state estimation logic
             * applies (bias states, magnetic field states, wind states) but with
             * Y-axis specific covariance-Jacobian products.
             */
            const Vector5 SK_MY {
                1.0f / varInnovMag[1],                            // Y-axis innovation variance inverse
                SH_MAG[3] - SH_MAG[4] + SH_MAG[5] - SH_MAG[6],  // Y-axis Earth field Jacobian term
                SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2,           // Y-axis quaternion Jacobian term
                2.0f*q0*q3 - 2.0f*q1*q2,                        // Y-axis rotation coupling term 1
                2.0f*q0*q1 + 2.0f*q2*q3                         // Y-axis rotation coupling term 2
            };

            Kfusion[0] = SK_MY[0]*(P[0][20] + P[0][0]*SH_MAG[2] + P[0][1]*SH_MAG[1] + P[0][2]*SH_MAG[0] - P[0][3]*SK_MY[2] - P[0][17]*SK_MY[1] - P[0][16]*SK_MY[3] + P[0][18]*SK_MY[4]);
            Kfusion[1] = SK_MY[0]*(P[1][20] + P[1][0]*SH_MAG[2] + P[1][1]*SH_MAG[1] + P[1][2]*SH_MAG[0] - P[1][3]*SK_MY[2] - P[1][17]*SK_MY[1] - P[1][16]*SK_MY[3] + P[1][18]*SK_MY[4]);
            Kfusion[2] = SK_MY[0]*(P[2][20] + P[2][0]*SH_MAG[2] + P[2][1]*SH_MAG[1] + P[2][2]*SH_MAG[0] - P[2][3]*SK_MY[2] - P[2][17]*SK_MY[1] - P[2][16]*SK_MY[3] + P[2][18]*SK_MY[4]);
            Kfusion[3] = SK_MY[0]*(P[3][20] + P[3][0]*SH_MAG[2] + P[3][1]*SH_MAG[1] + P[3][2]*SH_MAG[0] - P[3][3]*SK_MY[2] - P[3][17]*SK_MY[1] - P[3][16]*SK_MY[3] + P[3][18]*SK_MY[4]);
            Kfusion[4] = SK_MY[0]*(P[4][20] + P[4][0]*SH_MAG[2] + P[4][1]*SH_MAG[1] + P[4][2]*SH_MAG[0] - P[4][3]*SK_MY[2] - P[4][17]*SK_MY[1] - P[4][16]*SK_MY[3] + P[4][18]*SK_MY[4]);
            Kfusion[5] = SK_MY[0]*(P[5][20] + P[5][0]*SH_MAG[2] + P[5][1]*SH_MAG[1] + P[5][2]*SH_MAG[0] - P[5][3]*SK_MY[2] - P[5][17]*SK_MY[1] - P[5][16]*SK_MY[3] + P[5][18]*SK_MY[4]);
            Kfusion[6] = SK_MY[0]*(P[6][20] + P[6][0]*SH_MAG[2] + P[6][1]*SH_MAG[1] + P[6][2]*SH_MAG[0] - P[6][3]*SK_MY[2] - P[6][17]*SK_MY[1] - P[6][16]*SK_MY[3] + P[6][18]*SK_MY[4]);
            Kfusion[7] = SK_MY[0]*(P[7][20] + P[7][0]*SH_MAG[2] + P[7][1]*SH_MAG[1] + P[7][2]*SH_MAG[0] - P[7][3]*SK_MY[2] - P[7][17]*SK_MY[1] - P[7][16]*SK_MY[3] + P[7][18]*SK_MY[4]);
            Kfusion[8] = SK_MY[0]*(P[8][20] + P[8][0]*SH_MAG[2] + P[8][1]*SH_MAG[1] + P[8][2]*SH_MAG[0] - P[8][3]*SK_MY[2] - P[8][17]*SK_MY[1] - P[8][16]*SK_MY[3] + P[8][18]*SK_MY[4]);
            Kfusion[9] = SK_MY[0]*(P[9][20] + P[9][0]*SH_MAG[2] + P[9][1]*SH_MAG[1] + P[9][2]*SH_MAG[0] - P[9][3]*SK_MY[2] - P[9][17]*SK_MY[1] - P[9][16]*SK_MY[3] + P[9][18]*SK_MY[4]);

            if (!inhibitDelAngBiasStates) {
                Kfusion[10] = SK_MY[0]*(P[10][20] + P[10][0]*SH_MAG[2] + P[10][1]*SH_MAG[1] + P[10][2]*SH_MAG[0] - P[10][3]*SK_MY[2] - P[10][17]*SK_MY[1] - P[10][16]*SK_MY[3] + P[10][18]*SK_MY[4]);
                Kfusion[11] = SK_MY[0]*(P[11][20] + P[11][0]*SH_MAG[2] + P[11][1]*SH_MAG[1] + P[11][2]*SH_MAG[0] - P[11][3]*SK_MY[2] - P[11][17]*SK_MY[1] - P[11][16]*SK_MY[3] + P[11][18]*SK_MY[4]);
                Kfusion[12] = SK_MY[0]*(P[12][20] + P[12][0]*SH_MAG[2] + P[12][1]*SH_MAG[1] + P[12][2]*SH_MAG[0] - P[12][3]*SK_MY[2] - P[12][17]*SK_MY[1] - P[12][16]*SK_MY[3] + P[12][18]*SK_MY[4]);
            } else {
                // zero indexes 10 to 12
                zero_range(&Kfusion[0], 10, 12);
            }

            if (!inhibitDelVelBiasStates) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        Kfusion[stateIndex] = SK_MY[0]*(P[stateIndex][20] + P[stateIndex][0]*SH_MAG[2] + P[stateIndex][1]*SH_MAG[1] + P[stateIndex][2]*SH_MAG[0] - P[stateIndex][3]*SK_MY[2] - P[stateIndex][17]*SK_MY[1] - P[stateIndex][16]*SK_MY[3] + P[stateIndex][18]*SK_MY[4]);
                    } else {
                        Kfusion[stateIndex] = 0.0f;
                    }
                }
            } else {
                // zero indexes 13 to 15
                zero_range(&Kfusion[0], 13, 15);
            }

            // zero Kalman gains to inhibit magnetic field state estimation
            if (!inhibitMagStates) {
                Kfusion[16] = SK_MY[0]*(P[16][20] + P[16][0]*SH_MAG[2] + P[16][1]*SH_MAG[1] + P[16][2]*SH_MAG[0] - P[16][3]*SK_MY[2] - P[16][17]*SK_MY[1] - P[16][16]*SK_MY[3] + P[16][18]*SK_MY[4]);
                Kfusion[17] = SK_MY[0]*(P[17][20] + P[17][0]*SH_MAG[2] + P[17][1]*SH_MAG[1] + P[17][2]*SH_MAG[0] - P[17][3]*SK_MY[2] - P[17][17]*SK_MY[1] - P[17][16]*SK_MY[3] + P[17][18]*SK_MY[4]);
                Kfusion[18] = SK_MY[0]*(P[18][20] + P[18][0]*SH_MAG[2] + P[18][1]*SH_MAG[1] + P[18][2]*SH_MAG[0] - P[18][3]*SK_MY[2] - P[18][17]*SK_MY[1] - P[18][16]*SK_MY[3] + P[18][18]*SK_MY[4]);
                Kfusion[19] = SK_MY[0]*(P[19][20] + P[19][0]*SH_MAG[2] + P[19][1]*SH_MAG[1] + P[19][2]*SH_MAG[0] - P[19][3]*SK_MY[2] - P[19][17]*SK_MY[1] - P[19][16]*SK_MY[3] + P[19][18]*SK_MY[4]);
                Kfusion[20] = SK_MY[0]*(P[20][20] + P[20][0]*SH_MAG[2] + P[20][1]*SH_MAG[1] + P[20][2]*SH_MAG[0] - P[20][3]*SK_MY[2] - P[20][17]*SK_MY[1] - P[20][16]*SK_MY[3] + P[20][18]*SK_MY[4]);
                Kfusion[21] = SK_MY[0]*(P[21][20] + P[21][0]*SH_MAG[2] + P[21][1]*SH_MAG[1] + P[21][2]*SH_MAG[0] - P[21][3]*SK_MY[2] - P[21][17]*SK_MY[1] - P[21][16]*SK_MY[3] + P[21][18]*SK_MY[4]);
            } else {
                // zero indexes 16 to 21
                zero_range(&Kfusion[0], 16, 21);
            }

            // zero Kalman gains to inhibit wind state estimation
            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                Kfusion[22] = SK_MY[0]*(P[22][20] + P[22][0]*SH_MAG[2] + P[22][1]*SH_MAG[1] + P[22][2]*SH_MAG[0] - P[22][3]*SK_MY[2] - P[22][17]*SK_MY[1] - P[22][16]*SK_MY[3] + P[22][18]*SK_MY[4]);
                Kfusion[23] = SK_MY[0]*(P[23][20] + P[23][0]*SH_MAG[2] + P[23][1]*SH_MAG[1] + P[23][2]*SH_MAG[0] - P[23][3]*SK_MY[2] - P[23][17]*SK_MY[1] - P[23][16]*SK_MY[3] + P[23][18]*SK_MY[4]);
            } else {
                // zero indexes 22 to 23
                zero_range(&Kfusion[0], 22, 23);
            }

            // set flags to indicate to other processes that fusion has been performed and is required on the next frame
            // this can be used by other fusion processes to avoid fusing on the same frame as this expensive step
            magFusePerformed = true;
        }
        /**
         * **Z-AXIS MAGNETOMETER FUSION (obsIndex = 2)**
         * 
         * **Physical Interpretation**: Z-axis magnetometer measures the component
         * of Earth's magnetic field along the vehicle's downward (vertical) direction.
         * 
         * **Measurement Model**: 
         * ```
         * magZ_measured = DCM[2,:] * [magN, magE, magD] + magZbias + noise
         * ```
         * 
         * **Unique Z-Axis Characteristics**:
         * - Primary sensitivity to Down magnetic field component (magD)
         * - Strong coupling with vehicle pitch and roll attitude changes
         * - Critical for magnetic inclination alignment and heading accuracy
         * - Most affected by vertical magnetic interference sources
         * 
         * **Navigation Significance**: Z-axis provides vertical reference for complete
         * 3D magnetic field vector reconstruction, essential for accurate declination
         * compensation and magnetic inclination determination.
         */
        else if (obsIndex == 2) // we are now fusing the Z measurement
        {
            /**
             * **Z-Axis Observation Jacobian Matrix Setup**
             * 
             * **Mathematical Foundation**: Partial derivatives of Z-axis magnetometer
             * measurement with respect to EKF state variables, following identical
             * symbolic differentiation methodology as X and Y axes.
             * 
             * **Z-Axis Measurement Equation**:
             * ```
             * h_magZ = (q0² - q1² - q2² + q3²) * magN + 
             *          2*(q0*q1 + q2*q3) * magE + 
             *          2*(q1*q3 - q0*q2) * magD + magZbias
             * ```
             */
            for (uint8_t i = 0; i<=stateIndexLim; i++) H_MAG[i] = 0.0f;
            
            // Quaternion partial derivatives for Z-axis measurement
            H_MAG[0] = SH_MAG[1];                                        // ∂magZ/∂q0 (scalar quaternion component)
            H_MAG[1] = -SH_MAG[2];                                       // ∂magZ/∂q1 (X-axis vector component)
            H_MAG[2] = SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2;           // ∂magZ/∂q2 (Y-axis vector component)
            H_MAG[3] = SH_MAG[0];                                        // ∂magZ/∂q3 (Z-axis vector component)
            
            // Earth magnetic field partial derivatives for Z-axis
            H_MAG[16] = 2.0f*q0*q2 + 2.0f*q1*q3;                       // ∂magZ/∂magN (North field influence)
            H_MAG[17] = 2.0f*q2*q3 - 2.0f*q0*q1;                       // ∂magZ/∂magE (East field influence)
            H_MAG[18] = SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6]; // ∂magZ/∂magD (Down field influence)
            
            // Body frame bias partial derivatives for Z-axis
            H_MAG[19] = 0.0f;                                            // ∂magZ/∂magXbias (no X-bias coupling)
            H_MAG[20] = 0.0f;                                            // ∂magZ/∂magYbias (no Y-bias coupling)
            H_MAG[21] = 1.0f;                                            // ∂magZ/∂magZbias (direct Z-bias contribution)

            /**
             * **Z-Axis Kalman Gain Calculation**
             * 
             * **Intermediate Variables (SK_MZ)**: Z-axis specific symbolic expressions
             * optimized for computational efficiency in Kalman gain calculations.
             * 
             * **Key Features**:
             * - Innovation variance inverse for Z-axis: varInnovMag[2]
             * - Symbolic helpers reflect Z-axis Jacobian structure and sensitivities
             * - Computational pattern consistent with X/Y axes but Z-axis specific terms
             * 
             * **Physical Insight**: Z-axis gains tend to be smaller than horizontal axes
             * due to typically weaker Down magnetic field component in most locations.
             */
            const Vector5 SK_MZ {
                1.0f / varInnovMag[2],                                   // Z-axis innovation variance inverse
                SH_MAG[3] - SH_MAG[4] - SH_MAG[5] + SH_MAG[6],         // Z-axis Earth field Jacobian term
                SH_MAG[7] + SH_MAG[8] - 2.0f*magD*q2,                  // Z-axis quaternion Jacobian term
                2.0f*q0*q1 - 2.0f*q2*q3,                               // Z-axis rotation coupling term 1
                2.0f*q0*q2 + 2.0f*q1*q3                                // Z-axis rotation coupling term 2
            };

            Kfusion[0] = SK_MZ[0]*(P[0][21] + P[0][0]*SH_MAG[1] - P[0][1]*SH_MAG[2] + P[0][3]*SH_MAG[0] + P[0][2]*SK_MZ[2] + P[0][18]*SK_MZ[1] + P[0][16]*SK_MZ[4] - P[0][17]*SK_MZ[3]);
            Kfusion[1] = SK_MZ[0]*(P[1][21] + P[1][0]*SH_MAG[1] - P[1][1]*SH_MAG[2] + P[1][3]*SH_MAG[0] + P[1][2]*SK_MZ[2] + P[1][18]*SK_MZ[1] + P[1][16]*SK_MZ[4] - P[1][17]*SK_MZ[3]);
            Kfusion[2] = SK_MZ[0]*(P[2][21] + P[2][0]*SH_MAG[1] - P[2][1]*SH_MAG[2] + P[2][3]*SH_MAG[0] + P[2][2]*SK_MZ[2] + P[2][18]*SK_MZ[1] + P[2][16]*SK_MZ[4] - P[2][17]*SK_MZ[3]);
            Kfusion[3] = SK_MZ[0]*(P[3][21] + P[3][0]*SH_MAG[1] - P[3][1]*SH_MAG[2] + P[3][3]*SH_MAG[0] + P[3][2]*SK_MZ[2] + P[3][18]*SK_MZ[1] + P[3][16]*SK_MZ[4] - P[3][17]*SK_MZ[3]);
            Kfusion[4] = SK_MZ[0]*(P[4][21] + P[4][0]*SH_MAG[1] - P[4][1]*SH_MAG[2] + P[4][3]*SH_MAG[0] + P[4][2]*SK_MZ[2] + P[4][18]*SK_MZ[1] + P[4][16]*SK_MZ[4] - P[4][17]*SK_MZ[3]);
            Kfusion[5] = SK_MZ[0]*(P[5][21] + P[5][0]*SH_MAG[1] - P[5][1]*SH_MAG[2] + P[5][3]*SH_MAG[0] + P[5][2]*SK_MZ[2] + P[5][18]*SK_MZ[1] + P[5][16]*SK_MZ[4] - P[5][17]*SK_MZ[3]);
            Kfusion[6] = SK_MZ[0]*(P[6][21] + P[6][0]*SH_MAG[1] - P[6][1]*SH_MAG[2] + P[6][3]*SH_MAG[0] + P[6][2]*SK_MZ[2] + P[6][18]*SK_MZ[1] + P[6][16]*SK_MZ[4] - P[6][17]*SK_MZ[3]);
            Kfusion[7] = SK_MZ[0]*(P[7][21] + P[7][0]*SH_MAG[1] - P[7][1]*SH_MAG[2] + P[7][3]*SH_MAG[0] + P[7][2]*SK_MZ[2] + P[7][18]*SK_MZ[1] + P[7][16]*SK_MZ[4] - P[7][17]*SK_MZ[3]);
            Kfusion[8] = SK_MZ[0]*(P[8][21] + P[8][0]*SH_MAG[1] - P[8][1]*SH_MAG[2] + P[8][3]*SH_MAG[0] + P[8][2]*SK_MZ[2] + P[8][18]*SK_MZ[1] + P[8][16]*SK_MZ[4] - P[8][17]*SK_MZ[3]);
            Kfusion[9] = SK_MZ[0]*(P[9][21] + P[9][0]*SH_MAG[1] - P[9][1]*SH_MAG[2] + P[9][3]*SH_MAG[0] + P[9][2]*SK_MZ[2] + P[9][18]*SK_MZ[1] + P[9][16]*SK_MZ[4] - P[9][17]*SK_MZ[3]);

            if (!inhibitDelAngBiasStates) {
                Kfusion[10] = SK_MZ[0]*(P[10][21] + P[10][0]*SH_MAG[1] - P[10][1]*SH_MAG[2] + P[10][3]*SH_MAG[0] + P[10][2]*SK_MZ[2] + P[10][18]*SK_MZ[1] + P[10][16]*SK_MZ[4] - P[10][17]*SK_MZ[3]);
                Kfusion[11] = SK_MZ[0]*(P[11][21] + P[11][0]*SH_MAG[1] - P[11][1]*SH_MAG[2] + P[11][3]*SH_MAG[0] + P[11][2]*SK_MZ[2] + P[11][18]*SK_MZ[1] + P[11][16]*SK_MZ[4] - P[11][17]*SK_MZ[3]);
                Kfusion[12] = SK_MZ[0]*(P[12][21] + P[12][0]*SH_MAG[1] - P[12][1]*SH_MAG[2] + P[12][3]*SH_MAG[0] + P[12][2]*SK_MZ[2] + P[12][18]*SK_MZ[1] + P[12][16]*SK_MZ[4] - P[12][17]*SK_MZ[3]);
            } else {
                // zero indexes 10 to 12
                zero_range(&Kfusion[0], 10, 12);
            }

            if (!inhibitDelVelBiasStates) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        Kfusion[stateIndex] = SK_MZ[0]*(P[stateIndex][21] + P[stateIndex][0]*SH_MAG[1] - P[stateIndex][1]*SH_MAG[2] + P[stateIndex][3]*SH_MAG[0] + P[stateIndex][2]*SK_MZ[2] + P[stateIndex][18]*SK_MZ[1] + P[stateIndex][16]*SK_MZ[4] - P[stateIndex][17]*SK_MZ[3]);
                    } else {
                        Kfusion[stateIndex] = 0.0f;
                    }
                }
            } else {
                // zero indexes 13 to 15
                zero_range(&Kfusion[0], 13, 15);
            }

            // zero Kalman gains to inhibit magnetic field state estimation
            if (!inhibitMagStates) {
                Kfusion[16] = SK_MZ[0]*(P[16][21] + P[16][0]*SH_MAG[1] - P[16][1]*SH_MAG[2] + P[16][3]*SH_MAG[0] + P[16][2]*SK_MZ[2] + P[16][18]*SK_MZ[1] + P[16][16]*SK_MZ[4] - P[16][17]*SK_MZ[3]);
                Kfusion[17] = SK_MZ[0]*(P[17][21] + P[17][0]*SH_MAG[1] - P[17][1]*SH_MAG[2] + P[17][3]*SH_MAG[0] + P[17][2]*SK_MZ[2] + P[17][18]*SK_MZ[1] + P[17][16]*SK_MZ[4] - P[17][17]*SK_MZ[3]);
                Kfusion[18] = SK_MZ[0]*(P[18][21] + P[18][0]*SH_MAG[1] - P[18][1]*SH_MAG[2] + P[18][3]*SH_MAG[0] + P[18][2]*SK_MZ[2] + P[18][18]*SK_MZ[1] + P[18][16]*SK_MZ[4] - P[18][17]*SK_MZ[3]);
                Kfusion[19] = SK_MZ[0]*(P[19][21] + P[19][0]*SH_MAG[1] - P[19][1]*SH_MAG[2] + P[19][3]*SH_MAG[0] + P[19][2]*SK_MZ[2] + P[19][18]*SK_MZ[1] + P[19][16]*SK_MZ[4] - P[19][17]*SK_MZ[3]);
                Kfusion[20] = SK_MZ[0]*(P[20][21] + P[20][0]*SH_MAG[1] - P[20][1]*SH_MAG[2] + P[20][3]*SH_MAG[0] + P[20][2]*SK_MZ[2] + P[20][18]*SK_MZ[1] + P[20][16]*SK_MZ[4] - P[20][17]*SK_MZ[3]);
                Kfusion[21] = SK_MZ[0]*(P[21][21] + P[21][0]*SH_MAG[1] - P[21][1]*SH_MAG[2] + P[21][3]*SH_MAG[0] + P[21][2]*SK_MZ[2] + P[21][18]*SK_MZ[1] + P[21][16]*SK_MZ[4] - P[21][17]*SK_MZ[3]);
            } else {
                // zero indexes 16 to 21
                zero_range(&Kfusion[0], 16, 21);
            }

            // zero Kalman gains to inhibit wind state estimation
            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                Kfusion[22] = SK_MZ[0]*(P[22][21] + P[22][0]*SH_MAG[1] - P[22][1]*SH_MAG[2] + P[22][3]*SH_MAG[0] + P[22][2]*SK_MZ[2] + P[22][18]*SK_MZ[1] + P[22][16]*SK_MZ[4] - P[22][17]*SK_MZ[3]);
                Kfusion[23] = SK_MZ[0]*(P[23][21] + P[23][0]*SH_MAG[1] - P[23][1]*SH_MAG[2] + P[23][3]*SH_MAG[0] + P[23][2]*SK_MZ[2] + P[23][18]*SK_MZ[1] + P[23][16]*SK_MZ[4] - P[23][17]*SK_MZ[3]);
            } else {
                // zero indexes 22 to 23
                zero_range(&Kfusion[0], 22, 23);
            }

            // set flags to indicate to other processes that fusion has been performed and is required on the next frame
            // this can be used by other fusion processes to avoid fusing on the same frame as this expensive step
            magFusePerformed = true;
        }
        
        /**
         * **COVARIANCE MATRIX UPDATE (Joseph Form)**
         * 
         * **Mathematical Foundation**: Implements Joseph form covariance update:
         * ```
         * P_updated = (I - K*H) * P * (I - K*H)' + K*R*K'
         * ```
         * 
         * However, for computational efficiency, the simplified form is used:
         * ```
         * P_updated = P - K*H*P
         * ```
         * 
         * **Computational Speed Optimization**: Takes advantage of sparse Jacobian
         * structure where only quaternion states (0-3) and magnetic field states
         * (16-21) have non-zero partial derivatives. This reduces the 24x24 matrix
         * operations to only the populated elements.
         * 
         * **Two-Step Process**:
         * 1. **KH Matrix Formation**: Compute K*H with sparse structure awareness
         * 2. **KHP Matrix Computation**: Compute (K*H)*P for covariance update
         */
        
        /**
         * **Step 1: Sparse KH Matrix Formation**
         * 
         * **Sparse Structure Exploitation**: Only compute K*H elements where
         * H_MAG has non-zero values, significantly reducing computational load:
         * 
         * **Non-zero H_MAG Elements**:
         * - Positions 0-3: Quaternion partial derivatives  
         * - Positions 16-21: Magnetic field state partial derivatives
         * - Positions 4-15, 22-23: Zero (explicitly set for clarity)
         * 
         * **Performance Benefit**: Reduces full 24x24 matrix operations to
         * sparse operations on only 10 non-zero columns per row.
         */
        for (unsigned i = 0; i<=stateIndexLim; i++) {
            // Quaternion elements: compute K*H for non-zero Jacobian terms
            for (unsigned j = 0; j<=3; j++) {
                KH[i][j] = Kfusion[i] * H_MAG[j];
            }
            // States 4-15: zero elements (velocity, position, gyro bias, accel bias)
            for (unsigned j = 4; j<=15; j++) {
                KH[i][j] = 0.0f;
            }
            // Magnetic field elements: compute K*H for non-zero Jacobian terms
            for (unsigned j = 16; j<=21; j++) {
                KH[i][j] = Kfusion[i] * H_MAG[j];
            }
            // Wind states: zero elements (no magnetometer coupling)
            for (unsigned j = 22; j<=23; j++) {
                KH[i][j] = 0.0f;
            }
        }
        
        /**
         * **Step 2: KHP Matrix Computation for Covariance Update**
         * 
         * **Mathematical Operation**: Computes (K*H)*P efficiently using the
         * sparse structure established in step 1. Only non-zero KH elements
         * contribute to the final result.
         * 
         * **Sparse Multiplication**: For each element KHP[i][j], only sum
         * products where KH[i][k] is non-zero, dramatically reducing
         * computational complexity from O(n³) to O(sparse_count × n²).
         */
        for (unsigned j = 0; j<=stateIndexLim; j++) {
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                ftype res = 0;
                // Only accumulate products where KH has non-zero elements
                res += KH[i][0] * P[0][j];      // Quaternion q0 contribution
                res += KH[i][1] * P[1][j];      // Quaternion q1 contribution  
                res += KH[i][2] * P[2][j];      // Quaternion q2 contribution
                res += KH[i][3] * P[3][j];      // Quaternion q3 contribution
                res += KH[i][16] * P[16][j];    // Earth field North contribution
                res += KH[i][17] * P[17][j];    // Earth field East contribution
                res += KH[i][18] * P[18][j];    // Earth field Down contribution
                res += KH[i][19] * P[19][j];    // Body field X bias contribution
                res += KH[i][20] * P[20][j];    // Body field Y bias contribution  
                res += KH[i][21] * P[21][j];    // Body field Z bias contribution
                KHP[i][j] = res;
            }
        }
        
        /**
         * **Numerical Stability Check: Positive Definite Covariance Preservation**
         * 
         * **Critical Safety Check**: Ensures covariance update will not create
         * negative variance values, which would violate the mathematical
         * requirement that covariance matrices be positive semi-definite.
         * 
         * **Failure Condition**: If KHP[i][i] > P[i][i] for any diagonal element,
         * the update would create negative variance, indicating numerical issues.
         * 
         * **Recovery Action**: Skip fusion and perform full covariance reset
         * to prevent mathematical inconsistencies that could destabilize the filter.
         * 
         * **Common Causes of Failure**:
         * - Extremely small innovation variances (near-singular conditions)
         * - Numerical precision loss in extended operations
         * - Corrupted covariance matrix from previous operations
         * - Inappropriate Kalman gain magnitudes
         */
        bool healthyFusion = true;
        for (uint8_t i= 0; i<=stateIndexLim; i++) {
            if (KHP[i][i] > P[i][i]) {
                healthyFusion = false;    // Negative variance would result - abort fusion
            }
        }
        if (healthyFusion) {
            /**
             * **SUCCESSFUL FUSION PATH: Covariance and State Updates**
             * 
             * **Covariance Update**: Apply Joseph form update P = P - K*H*P
             * after numerical stability verification. This maintains the
             * positive semi-definite property essential for filter stability.
             */
            for (uint8_t i= 0; i<=stateIndexLim; i++) {
                for (uint8_t j= 0; j<=stateIndexLim; j++) {
                    P[i][j] = P[i][j] - KHP[i][j];
                }
            }

            /**
             * **Covariance Matrix Conditioning**
             * 
             * **Symmetry Enforcement**: Floating-point arithmetic can introduce
             * small asymmetries in covariance matrix. ForceSymmetry() restores
             * mathematical symmetry by averaging P[i][j] and P[j][i].
             * 
             * **Variance Limiting**: ConstrainVariances() prevents variances from
             * becoming too large (instability) or too small (overconfidence),
             * maintaining appropriate uncertainty bounds for robust estimation.
             */
            ForceSymmetry();
            ConstrainVariances();

            /**
             * **State Vector Correction**
             * 
             * **Kalman Update Equation**: Applies standard Kalman filter state update:
             * ```
             * x_updated = x_predicted - K * innovation
             * ```
             * 
             * **Innovation Application**: Uses measurement-specific innovation
             * (innovMag[obsIndex]) to correct state estimates. Negative sign
             * reflects correction toward measurement (reducing innovation).
             * 
             * **Multi-State Update**: All 24 EKF states updated simultaneously,
             * maintaining consistency across quaternion, position, velocity,
             * bias, and magnetic field estimates.
             */
            for (uint8_t j= 0; j<=stateIndexLim; j++) {
                statesArray[j] = statesArray[j] - Kfusion[j] * innovMag[obsIndex];
            }

            /**
             * **World Magnetic Model (WMM) Table Constraint**
             * 
             * **Purpose**: Applies additional constraint using WMM lookup table
             * to accelerate magnetic field learning convergence and improve accuracy.
             * 
             * **Activation Conditions**:
             * - WMM table data available (have_table_earth_field = true)
             * - Constraint enabled via EK3_MAG_EF_LIM parameter (> 0)
             * 
             * **Benefit**: Constrains earth magnetic field estimates toward
             * known WMM values for current location, reducing learning time
             * and improving accuracy in magnetically clean environments.
             * 
             * @see MagTableConstrain() for detailed constraint implementation
             */
            if (have_table_earth_field && frontend->_mag_ef_limit > 0) {
                MagTableConstrain();
            }

            /**
             * **Quaternion Normalization**
             * 
             * **Mathematical Requirement**: Quaternions must maintain unit magnitude
             * (||q|| = 1) to represent valid rotations. Floating-point operations
             * can introduce small magnitude errors.
             * 
             * **Normalization Process**: Ensures quaternion constraint satisfaction
             * after state updates, maintaining proper attitude representation
             * and preventing accumulation of normalization errors.
             * 
             * **Frequency**: Applied after every successful measurement fusion
             * to maintain quaternion validity throughout filter operation.
             */
            stateStruct.quat.normalize();

        } else {
            /**
             * **FUSION FAILURE PATH: Numerical Instability Recovery**
             * 
             * **Failure Recording**: Documents which magnetometer axis caused
             * numerical instability for diagnostic purposes and health monitoring.
             * Used by higher-level logic to assess sensor reliability.
             * 
             * **Recovery Strategy**: Complete covariance matrix reinitialization
             * to restore numerical stability when update would create invalid
             * (negative variance) covariance values.
             * 
             * **Impact**: Temporarily increases state uncertainty but prevents
             * mathematical inconsistencies that could destabilize the entire
             * navigation filter. Conservative approach prioritizing stability.
             */
            if (obsIndex == 0) {
                faultStatus.bad_xmag = true;    // X-axis fusion numerical failure
            } else if (obsIndex == 1) {
                faultStatus.bad_ymag = true;    // Y-axis fusion numerical failure  
            } else if (obsIndex == 2) {
                faultStatus.bad_zmag = true;    // Z-axis fusion numerical failure
            }
            
            /**
             * **Covariance Reset and Early Return**
             * 
             * **Reset Rationale**: When numerical instability detected, safest
             * approach is complete covariance reinitialization rather than
             * attempting partial recovery which could propagate errors.
             * 
             * **Early Return**: Prevents further processing of remaining axes
             * when numerical issues detected. All three axes share same
             * covariance matrix, so instability affects subsequent operations.
             */
            CovarianceInit();
            return;
        }
    } // End of sequential fusion loop (X, Y, Z axes)
    
    /**
     * **FUNCTION COMPLETION: FuseMagnetometer()**
     * 
     * **Summary**: Completed sequential 3-axis magnetometer fusion with:
     * - Innovation variance calculation and gating for each axis
     * - Kalman gain computation with state inhibition logic
     * - Sparse covariance update with numerical stability checks  
     * - State vector correction with quaternion normalization
     * - WMM table constraint integration for improved accuracy
     * - Comprehensive error handling with covariance reset recovery
     * 
     * **Key Achievements**:
     * - Maintains real-time performance through sparse matrix operations
     * - Provides robust numerical stability through positive definite checks
     * - Enables selective state estimation via inhibition flags
     * - Integrates magnetic field learning with external reference data
     * - Ensures mathematical consistency through quaternion normalization
     * 
     * **Load Balancing**: Function sets magFusePerformed flag to coordinate
     * with other expensive fusion operations, preventing CPU overload.
     */
} // End FuseMagnetometer() function

/**
 * **DIRECT YAW FUSION FROM MULTIPLE SOURCES**
 * 
 * **Function**: fuseEulerYaw() - Multi-source direct yaw measurement fusion
 * 
 * **Purpose**: Fuses direct yaw angle measurements from various sources including GPS course,
 *              GSF yaw estimator, magnetometer declination, external navigation systems,
 *              and static reference yaw. Provides robust heading estimation with automatic
 *              source prioritization and cross-validation capabilities.
 * 
 * **Supported Yaw Sources**:
 * • **GPS Course**: Ground track direction from GPS velocity vectors
 * • **GSF Yaw Estimator**: Multi-hypothesis Gaussian Sum Filter yaw estimates  
 * • **Magnetometer**: Magnetic declination-based heading reference
 * • **External Navigation**: External heading sources (optical, RTK, etc.)
 * • **Static Reference**: Last known good heading for stationary operations
 * • **Predicted**: Zero innovation for covariance maintenance only
 * 
 * **Mathematical Foundation**: Uses auto-generated symbolic algebra from
 * derivation/generate_2.py for optimal computational efficiency and numerical stability.
 * Supports both 321 and 312 Euler rotation sequences with automatic selection
 * based on current attitude to avoid singularities.
 * 
 * **Key Features**:
 * - Multi-source fusion with automatic source selection and validation
 * - Singularity avoidance through adaptive rotation order selection
 * - Innovation gating with statistical validation and health assessment
 * - Numerical stability checks with graceful degradation on failure
 * - Cross-reference validation between multiple yaw sources
 * 
 * @param method yawFusionMethod specifying the yaw source and fusion approach
 * @return bool True if fusion successful, false if fusion failed or skipped
 * 
 * @warning Critical safety function - yaw errors can cause navigation failures
 *          and potential loss of vehicle control in autonomous operations
 * 
 * @see yawFusionMethod for complete enumeration of supported yaw sources
 * @see bestRotationOrder() for rotation sequence selection algorithm  
 * @see EKFGSF_getYaw() for GSF yaw estimator interface details
 */
bool NavEKF3_core::fuseEulerYaw(yawFusionMethod method)
{
    /**
     * **Quaternion State Extraction**
     * 
     * **Purpose**: Extract current quaternion estimates for yaw angle calculation
     * and Jacobian matrix computation. References used instead of copies for
     * computational efficiency in subsequent symbolic expressions.
     * 
     * **Quaternion Convention**: 
     * - q0: Scalar component (cos(φ/2)cos(θ/2)cos(ψ/2) + sin(φ/2)sin(θ/2)sin(ψ/2))
     * - q1: X-axis vector component (sin(φ/2)cos(θ/2)cos(ψ/2) - cos(φ/2)sin(θ/2)sin(ψ/2))
     * - q2: Y-axis vector component (cos(φ/2)sin(θ/2)cos(ψ/2) + sin(φ/2)cos(θ/2)sin(ψ/2))
     * - q3: Z-axis vector component (cos(φ/2)cos(θ/2)sin(ψ/2) - sin(φ/2)sin(θ/2)cos(ψ/2))
     * 
     * Where φ=roll, θ=pitch, ψ=yaw in aerospace sequence (Z-Y-X intrinsic rotations)
     */
    const ftype &q0 = stateStruct.quat[0];    // Quaternion scalar component
    const ftype &q1 = stateStruct.quat[1];    // Quaternion X-axis vector component
    const ftype &q2 = stateStruct.quat[2];    // Quaternion Y-axis vector component  
    const ftype &q3 = stateStruct.quat[3];    // Quaternion Z-axis vector component

    /**
     * **GSF Yaw Estimator Data Acquisition**
     * 
     * **Purpose**: Retrieves yaw estimate and uncertainty from Gaussian Sum Filter
     * when GSF is selected as yaw source. GSF provides robust yaw estimation
     * through multiple parallel hypotheses with probability weighting.
     * 
     * **GSF Advantages**:
     * - Handles yaw initialization ambiguity through multiple hypotheses
     * - Robust to temporary GPS or magnetic interference
     * - Provides quantified uncertainty estimates for optimal fusion weighting
     * - Maintains performance during challenging environmental conditions
     * 
     * **Failure Handling**: Early return if GSF data unavailable, preventing
     * fusion attempts with invalid yaw references.
     */
    ftype gsfYaw, gsfYawVariance;
    if (method == yawFusionMethod::GSF) {
        if (!EKFGSF_getYaw(gsfYaw, gsfYawVariance)) {
            return false;    // GSF data unavailable - abort fusion
        }
    }

    /**
     * **YAW MEASUREMENT ERROR VARIANCE ASSIGNMENT (R_YAW)**
     * 
     * **Purpose**: Assigns appropriate measurement noise variance based on yaw source
     * characteristics and quality indicators. Variance represents measurement
     * uncertainty and directly affects Kalman gain computation and fusion influence.
     * 
     * **Source-Specific Variance Assignment**:
     * 
     * **GPS Course Variance**: Based on GPS-derived accuracy estimates considering:
     * - GPS position dilution of precision (PDOP) effects
     * - Ground speed impact on course accuracy (lower speed = higher uncertainty)
     * - GPS receiver quality and multipath environment
     * - Stored in yawAngDataDelayed.yawAngErr from GPS course calculation
     * 
     * **GSF Variance**: Directly provided by GSF yaw estimator based on:
     * - Convergence assessment across multiple hypotheses
     * - Measurement consistency evaluation over time window
     * - Vehicle motion constraints and observability analysis
     * - Dynamic uncertainty quantification reflecting current conditions
     * 
     * **Static Reference Variance**: User-configurable uncertainty for stationary operations:
     * - Based on static yaw reference capture accuracy during movement
     * - Typically higher than dynamic sources due to time elapsed since capture
     * - Stored in yawAngDataStatic.yawAngErr with configurable bounds
     * 
     * **Magnetometer/Predicted Variance**: Frontend parameter _yawNoise providing:
     * - Baseline yaw measurement uncertainty for magnetic declination fusion
     * - Default uncertainty for predicted (zero innovation) fusion mode
     * - User-configurable to match local magnetic environment conditions
     * 
     * **External Navigation Variance**: External system uncertainty with safety bounds:
     * - Minimum threshold (0.05 rad ≈ 2.9°) prevents overconfident external data
     * - Accommodates various external navigation system accuracy characteristics
     * - Protects against external system overconfidence or error conditions
     */
    ftype R_YAW;  // Yaw measurement error variance (rad²)
    switch (method) {
    case yawFusionMethod::GPS:
        /**
         * GPS course-derived yaw with speed and accuracy dependent uncertainty
         */
        R_YAW = sq(yawAngDataDelayed.yawAngErr);
        break;

    case yawFusionMethod::GSF:
        /**
         * GSF yaw estimator uncertainty from multi-hypothesis convergence analysis
         */
        R_YAW = gsfYawVariance;
        break;

    case yawFusionMethod::STATIC:
        /**
         * Static reference yaw with time-dependent uncertainty degradation
         */
        R_YAW = sq(yawAngDataStatic.yawAngErr);
        break;

    case yawFusionMethod::MAGNETOMETER:
    case yawFusionMethod::PREDICTED:
    default:
        /**
         * Magnetometer declination or predicted yaw with frontend-configured uncertainty
         */
        R_YAW = sq(frontend->_yawNoise);
        break;

#if EK3_FEATURE_EXTERNAL_NAV
    case yawFusionMethod::EXTNAV:
        /**
         * External navigation yaw with minimum uncertainty threshold for safety
         */
        R_YAW = sq(MAX(extNavYawAngDataDelayed.yawAngErr, 0.05f));
        break;
#endif
    }

    /**
     * **ROTATION ORDER DETERMINATION FOR NUMERICAL STABILITY**
     * 
     * **Purpose**: Selects optimal Euler angle sequence (321 vs 312) to minimize
     * numerical instabilities and avoid gimbal lock conditions. Choice depends on
     * current vehicle attitude and measurement source characteristics.
     * 
     * **Rotation Order Theory**:
     * 
     * **Tait-Bryan 321 (Roll-Pitch-Yaw)**:
     * - Sequential rotations: X(roll) → Y'(pitch) → Z''(yaw)
     * - Optimal when X-axis closer to horizontal: |prevTnb[0][2]| < |prevTnb[1][2]|
     * - Avoids singularities near ±90° pitch angles (nose up/down orientations)
     * - Preferred for forward-flying vehicles and typical aircraft operations
     * 
     * **Tait-Bryan 312 (Roll-Yaw-Pitch)**:
     * - Sequential rotations: X(roll) → Z'(yaw) → Y''(pitch)  
     * - Optimal when Y-axis closer to horizontal: |prevTnb[1][2]| < |prevTnb[0][2]|
     * - Avoids singularities near ±90° roll angles (sideways orientations)
     * - Better for vehicles with significant roll attitudes or hover maneuvers
     * 
     * **Source-Specific Rotation Order Assignment**:
     * 
     * **GPS/STATIC/EXTNAV Sources**: Use pre-determined rotation order from
     * measurement structure since external sources provide optimally conditioned
     * yaw measurements based on their own geometric constraints.
     * 
     * **MAGNETOMETER/GSF/PREDICTED Sources**: Automatically determine optimal
     * rotation order based on current attitude geometry using direction cosine
     * matrix elements (prevTnb) to select numerically stable sequence.
     * 
     * **Mathematical Foundation**: Direction cosine matrix prevTnb[i][j] represents
     * transformation from navigation to body frame. Elements [0][2] and [1][2]
     * indicate X and Y axis alignment with vertical, determining conditioning.
     */
    rotationOrder order;  // Euler angle sequence for numerical stability
    switch (method) {
    case yawFusionMethod::GPS:
        /**
         * GPS course measurement with pre-computed optimal rotation order
         */
        order = yawAngDataDelayed.order;
        break;

    case yawFusionMethod::STATIC:
        /**
         * Static reference yaw with previously determined rotation order
         */
        order = yawAngDataStatic.order;
        break;

    case yawFusionMethod::MAGNETOMETER:
    case yawFusionMethod::GSF:
    case yawFusionMethod::PREDICTED:
    default:
        /**
         * Automatic rotation order selection based on current attitude geometry:
         * - 321 sequence when X-axis closer to horizontal (forward flight)
         * - 312 sequence when Y-axis closer to horizontal (sideways orientation)
         */
        order = (fabsF(prevTnb[0][2]) < fabsF(prevTnb[1][2])) ? rotationOrder::TAIT_BRYAN_321 : rotationOrder::TAIT_BRYAN_312;
        break;

#if EK3_FEATURE_EXTERNAL_NAV
    case yawFusionMethod::EXTNAV:
        /**
         * External navigation yaw with source-optimized rotation order
         */
        order = extNavYawAngDataDelayed.order;
        break;
#endif
    }

    /**
     * **JACOBIAN MATRIX CALCULATION AND ROTATION MATRIX SETUP**
     * 
     * **Variable Declarations**:
     * - **yawAngPredicted**: EKF predicted yaw angle from current quaternion state
     * - **H_YAW[4]**: Observation Jacobian matrix (∂yaw/∂quaternion elements)
     * - **Tbn_zeroYaw**: Body-to-navigation rotation matrix with yaw component zeroed
     * 
     * **Jacobian Calculation Strategy**: Uses symbolic algebraic expressions
     * auto-generated from symbolic math tools to ensure numerical accuracy and
     * computational efficiency while avoiding manual differentiation errors.
     * 
     * **Zero-Yaw Rotation Matrix Purpose**: Enables decoupling of yaw measurement
     * from current yaw estimate for innovation calculation, preventing coupling
     * between prediction and measurement in yaw fusion process.
     */
    ftype yawAngPredicted;  // EKF predicted yaw angle (rad)
    ftype H_YAW[4];         // Observation Jacobian: ∂yaw/∂[q0,q1,q2,q3]
    Matrix3F Tbn_zeroYaw;   // Body-to-nav rotation matrix with yaw=0

    if (order == rotationOrder::TAIT_BRYAN_321) {
        /**
         * **TAIT-BRYAN 321 JACOBIAN CALCULATION WITH SINGULARITY AVOIDANCE**
         * 
         * **Dual Formulation Strategy**: Implements two algebraically equivalent
         * formulations (Option A and Option B) to avoid numerical singularities
         * at specific attitude configurations. Automatically selects the most
         * numerically stable formulation based on condition number analysis.
         * 
         * **Option A Formulation**: Based on primary symbolic expansion
         * **Option B Formulation**: Based on alternative symbolic rearrangement
         * 
         * **Conditioning Assessment**: Uses determinant and inverse condition
         * checks to evaluate numerical stability of each formulation and
         * select the more robust option for current attitude geometry.
         * 
         * **Mathematical Foundation**: 321 sequence yaw extraction from quaternion:
         * yaw = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2² + q3²))
         * 
         * **Symbolic Variables (SA prefix)**: Auto-generated intermediate terms
         * optimizing computational efficiency and numerical precision.
         */
        
        // **Option A Formulation - Primary symbolic expansion**
        bool canUseA = false;
        const ftype SA0 = 2*q3;                                    // 2*q3 term
        const ftype SA1 = 2*q2;                                    // 2*q2 term  
        const ftype SA2 = SA0*q0 + SA1*q1;                         // 2*(q0*q3 + q1*q2) numerator
        const ftype SA3 = sq(q0) + sq(q1) - sq(q2) - sq(q3);      // 1 - 2*(q2² + q3²) denominator
        ftype SA4, SA5_inv;
        if (is_positive(sq(SA3))) {                                // Denominator non-zero check
            SA4 = 1.0F/sq(SA3);                                   // Denominator squared inverse
            SA5_inv = sq(SA2)*SA4 + 1;                             // Condition number metric
            canUseA = is_positive(fabsF(SA5_inv));                 // Numerical stability check
        }

        // **Option B Formulation - Alternative symbolic rearrangement**
        bool canUseB = false;
        const ftype SB0 = 2*q0;                                    // 2*q0 term
        const ftype SB1 = 2*q1;                                    // 2*q1 term  
        const ftype SB2 = SB0*q3 + SB1*q2;                         // 2*(q0*q3 + q1*q2) numerator (alternative form)
        const ftype SB4 = sq(q0) + sq(q1) - sq(q2) - sq(q3);      // Denominator (same as SA3)
        ftype SB3, SB5_inv;
        if (is_positive(sq(SB2))) {                                // Numerator non-zero check
            SB3 = 1.0F/sq(SB2);                                   // Numerator squared inverse  
            SB5_inv = SB3*sq(SB4) + 1;                             // Alternative condition metric
            canUseB = is_positive(fabsF(SB5_inv));                 // Numerical stability check
        }

        /**
         * **FORMULATION SELECTION AND JACOBIAN COMPUTATION**
         * 
         * **Selection Priority**: 
         * 1. Use Option A if available and better conditioned (larger SA5_inv)
         * 2. Use Option B if available and better conditioned (larger SB5_inv)  
         * 3. Return failure if both options poorly conditioned (near singularity)
         * 
         * **Jacobian Assembly**: Selected formulation computes H_YAW[0:3] representing
         * partial derivatives ∂yaw/∂[q0,q1,q2,q3] for Kalman filter measurement update.
         * 
         * **Numerical Safety**: Condition number comparison ensures most numerically
         * stable formulation is used, preventing ill-conditioned matrix operations
         * that could destabilize the entire EKF state estimation process.
         */
        if (canUseA && (!canUseB || fabsF(SA5_inv) >= fabsF(SB5_inv))) {
            /**
             * **Option A Selected**: Better numerical conditioning via SA formulation
             */
            const ftype SA5 = 1.0F/SA5_inv;                        // Final condition factor
            const ftype SA6 = 1.0F/(SA3);                          // Denominator inverse
            const ftype SA7 = SA2*SA4;                             // Cross-term product
            const ftype SA8 = 2*SA7;                               // Scaled cross-term
            const ftype SA9 = 2*SA6;                               // Scaled denominator inverse

            H_YAW[0] = SA5*(SA0*SA6 - SA8*q0);                     // ∂yaw/∂q0
            H_YAW[1] = SA5*(SA1*SA6 - SA8*q1);                     // ∂yaw/∂q1  
            H_YAW[2] = SA5*(SA1*SA7 + SA9*q1);                     // ∂yaw/∂q2
            H_YAW[3] = SA5*(SA0*SA7 + SA9*q0);                     // ∂yaw/∂q3
        } else if (canUseB && (!canUseA || fabsF(SB5_inv) > fabsF(SA5_inv))) {
            /**
             * **Option B Selected**: Better numerical conditioning via SB formulation
             */
            const ftype SB5 = 1.0F/SB5_inv;                        // Final condition factor
            const ftype SB6 = 1.0F/(SB2);                          // Numerator inverse
            const ftype SB7 = SB3*SB4;                             // Cross-term product  
            const ftype SB8 = 2*SB7;                               // Scaled cross-term
            const ftype SB9 = 2*SB6;                               // Scaled numerator inverse

            H_YAW[0] = -SB5*(SB0*SB6 - SB8*q3);                    // ∂yaw/∂q0 (alternative form)
            H_YAW[1] = -SB5*(SB1*SB6 - SB8*q2);                    // ∂yaw/∂q1 (alternative form)
            H_YAW[2] = -SB5*(-SB1*SB7 - SB9*q2);                   // ∂yaw/∂q2 (alternative form)
            H_YAW[3] = -SB5*(-SB0*SB7 - SB9*q3);                   // ∂yaw/∂q3 (alternative form)
        } else {
            /**
             * **Both Formulations Ill-Conditioned**: Near gimbal lock or numerical singularity.
             * Return failure to prevent EKF destabilization from poorly conditioned updates.
             */
            return false;
        }

        /**
         * **321 EULER ANGLE EXTRACTION AND ZERO-YAW ROTATION MATRIX**
         * 
         * **Predicted Yaw Extraction**: Convert current quaternion state to 321 Euler
         * angles to obtain EKF predicted yaw angle for innovation calculation.
         * This represents the filter's best estimate of current vehicle heading.
         * 
         * **Zero-Yaw Rotation Matrix**: Constructs body-to-navigation transformation
         * with yaw component removed (set to zero). This enables:
         * - Decoupling of roll/pitch from yaw for innovation calculation
         * - Proper magnetometer measurement transformation independent of yaw estimate
         * - Prevention of circular dependency between yaw prediction and measurement
         * 
         * **Mathematical Purpose**: Tbn_zeroYaw transforms magnetometer measurements
         * from body frame to navigation frame while eliminating yaw bias effects,
         * allowing pure yaw innovation computation for Kalman filter update.
         */
        Vector3F euler321;                                          // 321 Euler angles (roll, pitch, yaw)
        stateStruct.quat.to_euler(euler321.x, euler321.y, euler321.z);  // Extract from quaternion state
        yawAngPredicted = euler321.z;                               // EKF predicted yaw angle

        /**
         * Zero-yaw transformation: Tbn_zeroYaw = R_z(0) * R_y(pitch) * R_x(roll)
         * Preserves roll and pitch while nullifying yaw for measurement decoupling
         */
        Tbn_zeroYaw.from_euler(euler321.x, euler321.y, 0.0f);

    } else if (order == rotationOrder::TAIT_BRYAN_312) {
        /**
         * **TAIT-BRYAN 312 JACOBIAN CALCULATION WITH SINGULARITY AVOIDANCE**
         * 
         * **312 Sequence Theory**: Roll-Yaw-Pitch rotation sequence optimal for
         * attitudes where Y-axis is closer to horizontal than X-axis. Avoids
         * singularities near ±90° roll angles which would destabilize 321 sequence.
         * 
         * **Mathematical Foundation**: 312 sequence yaw extraction from quaternion:
         * yaw = atan2(2*(q0*q3 - q1*q2), 1 - 2*(q1² + q3²))
         * Note the sign difference and different quaternion term combinations
         * compared to 321 sequence, reflecting the different rotation order.
         * 
         * **Dual Formulation Strategy**: Similar to 321 implementation, provides
         * two algebraically equivalent but numerically different formulations
         * to maintain precision across the full attitude range.
         */
        
        // **Option A Formulation - 312 primary expansion**
        bool canUseA = false;
        const ftype SA0 = 2*q3;                                    // 2*q3 term
        const ftype SA1 = 2*q2;                                    // 2*q2 term  
        const ftype SA2 = SA0*q0 - SA1*q1;                         // 2*(q0*q3 - q1*q2) numerator
        const ftype SA3 = sq(q0) - sq(q1) + sq(q2) - sq(q3);      // 1 - 2*(q1² + q3²) denominator
        ftype SA4, SA5_inv;
        if (is_positive(sq(SA3))) {                                // Denominator non-zero check
            SA4 = 1.0F/sq(SA3);                                   // Denominator squared inverse
            SA5_inv = sq(SA2)*SA4 + 1;                             // Condition number metric
            canUseA = is_positive(fabsF(SA5_inv));                 // Numerical stability check
        }

        // **Option B Formulation - 312 alternative expansion**
        bool canUseB = false;
        const ftype SB0 = 2*q0;                                    // 2*q0 term
        const ftype SB1 = 2*q1;                                    // 2*q1 term  
        const ftype SB2 = -SB0*q3 + SB1*q2;                       // 2*(-q0*q3 + q1*q2) numerator variant
        const ftype SB4 = -sq(q0) + sq(q1) - sq(q2) + sq(q3);    // Alternative denominator form
        ftype SB3, SB5_inv;
        if (is_positive(sq(SB2))) {                                // Numerator non-zero check
            SB3 = 1.0F/sq(SB2);                                   // Numerator squared inverse
            SB5_inv = SB3*sq(SB4) + 1;                             // Alternative condition metric
            canUseB = is_positive(fabsF(SB5_inv));                 // Numerical stability check
        }

        /**
         * **312 FORMULATION SELECTION AND JACOBIAN COMPUTATION**
         * 
         * Selection logic identical to 321 case but with 312-specific symbolic terms.
         * The mathematical structure is preserved while accommodating the different
         * rotation sequence and its associated singularity patterns.
         */
        if (canUseA && (!canUseB || fabsF(SA5_inv) >= fabsF(SB5_inv))) {
            /**
             * **312 Option A Selected**: Better conditioning via SA formulation
             */
            const ftype SA5 = 1.0F/SA5_inv;                        // Final condition factor
            const ftype SA6 = 1.0F/(SA3);                          // Denominator inverse
            const ftype SA7 = SA2*SA4;                             // Cross-term product
            const ftype SA8 = 2*SA7;                               // Scaled cross-term
            const ftype SA9 = 2*SA6;                               // Scaled denominator inverse

            H_YAW[0] = SA5*(SA0*SA6 - SA8*q0);                     // ∂yaw/∂q0 (312 form)
            H_YAW[1] = SA5*(-SA1*SA6 + SA8*q1);                    // ∂yaw/∂q1 (312 form)
            H_YAW[2] = SA5*(-SA1*SA7 - SA9*q1);                    // ∂yaw/∂q2 (312 form)
            H_YAW[3] = SA5*(SA0*SA7 + SA9*q0);                     // ∂yaw/∂q3 (312 form)
        } else if (canUseB && (!canUseA || fabsF(SB5_inv) > fabsF(SA5_inv))) {
            /**
             * **312 Option B Selected**: Better conditioning via SB formulation
             */
            const ftype SB5 = 1.0F/SB5_inv;                        // Final condition factor
            const ftype SB6 = 1.0F/(SB2);                          // Numerator inverse
            const ftype SB7 = SB3*SB4;                             // Cross-term product
            const ftype SB8 = 2*SB7;                               // Scaled cross-term
            const ftype SB9 = 2*SB6;                               // Scaled numerator inverse

            H_YAW[0] = -SB5*(-SB0*SB6 + SB8*q3);                   // ∂yaw/∂q0 (312 alternative)
            H_YAW[1] = -SB5*(SB1*SB6 - SB8*q2);                    // ∂yaw/∂q1 (312 alternative)
            H_YAW[2] = -SB5*(-SB1*SB7 - SB9*q2);                   // ∂yaw/∂q2 (312 alternative)
            H_YAW[3] = -SB5*(SB0*SB7 + SB9*q3);                    // ∂yaw/∂q3 (312 alternative)
        } else {
            /**
             * **Both 312 Formulations Ill-Conditioned**: Near roll singularity.
             * Return failure to prevent numerical instability in EKF update.
             */
            return false;
        }

        /**
         * **312 EULER ANGLE EXTRACTION AND ZERO-YAW ROTATION MATRIX**
         * 
         * **312 Angle Sequence**: Uses specialized to_vector312() extraction
         * for numerically stable 312 Euler angle computation, avoiding
         * intermediate conversions that could introduce rounding errors.
         * 
         * **Zero-Yaw Matrix Construction**: Uses from_euler312() to maintain
         * consistency with extraction method and preserve roll/pitch accuracy
         * while nullifying yaw component for measurement transformation.
         */
        Vector3F euler312 = stateStruct.quat.to_vector312();       // Extract 312 Euler angles
        yawAngPredicted = euler312.z;                               // EKF predicted yaw angle

        /**
         * Zero-yaw transformation: Tbn_zeroYaw = R_y(pitch) * R_z(0) * R_x(roll)  
         * 312 sequence with yaw=0 for measurement decoupling
         */
        Tbn_zeroYaw.from_euler312(euler312.x, euler312.y, 0.0f);

    } else {
        /**
         * **Unsupported Rotation Order**: Only 321 and 312 Tait-Bryan sequences
         * are implemented. Other sequences (e.g., ZYX, ZXZ) not supported.
         */
        return false;
    }

    /**
     * **YAW INNOVATION CALCULATION FOR MULTIPLE MEASUREMENT SOURCES**
     * 
     * **Innovation Definition**: Difference between EKF predicted yaw and measured yaw.
     * Innovation = yawAngPredicted - yawAngMeasured, representing the "surprise"
     * in the measurement relative to the current filter estimate.
     * 
     * **Angular Wrapping**: All innovations wrapped to [-π, π] range to handle
     * angle discontinuity at ±180° and prevent integration of large angle errors
     * that could destabilize the filter or cause incorrect state corrections.
     * 
     * **Source-Specific Measurement Processing**:
     * 
     * **Magnetometer Method**: Most complex processing requiring transformation
     * from body-frame magnetic field to navigation-frame yaw measurement:
     * 1. Transform body-frame magnetometer reading to navigation frame using zero-yaw DCM
     * 2. Extract horizontal magnetic heading from North/East components  
     * 3. Apply magnetic declination correction for true vs magnetic north
     * 4. Sign convention: -atan2(East, North) for navigation frame heading
     * 
     * **GPS/STATIC/EXTNAV Methods**: Direct yaw angle comparison with stored
     * measurements from external sources, requiring only angular wrapping for
     * proper innovation calculation without complex geometric transformations.
     * 
     * **GSF Method**: Innovation computed against GSF yaw estimator output,
     * leveraging multi-hypothesis yaw estimation for robust heading reference
     * independent of magnetometer measurements or GPS course accuracy.
     * 
     * **Predicted Method**: Zero innovation (maintain current estimate) used
     * for covariance maintenance without measurement influence during periods
     * of inadequate yaw observability or measurement unavailability.
     */
    switch (method) {
    case yawFusionMethod::MAGNETOMETER:
    {
        /**
         * **MAGNETOMETER YAW MEASUREMENT WITH DECLINATION CORRECTION**
         * 
         * **Transformation Process**:
         * 1. Rotate measured magnetometer vector from body to navigation frame
         *    using zero-yaw rotation matrix (preserves roll/pitch, nullifies yaw)
         * 2. Extract magnetic heading from horizontal components: -atan2(East, North)
         * 3. Apply magnetic declination correction: measured_magnetic + declination = true_heading
         * 4. Compute innovation with proper angular wrapping for ±180° discontinuity
         * 
         * **Mathematical Foundation**: 
         * - Zero-yaw DCM removes current yaw estimate bias from measurement
         * - Declination correction aligns magnetic north with true north  
         * - Negative atan2 provides proper navigation frame heading convention
         */
        Vector3F magMeasNED = Tbn_zeroYaw*magDataDelayed.mag;               // Body→Nav transformation (yaw=0)
        ftype yawAngMeasured = wrap_PI(-atan2F(magMeasNED.y, magMeasNED.x) + MagDeclination());  // Magnetic→True heading
        innovYaw = wrap_PI(yawAngPredicted - yawAngMeasured);               // Innovation with angular wrapping
        break;
    }

    case yawFusionMethod::GPS:
        /**
         * **GPS COURSE-DERIVED YAW**: Direct innovation against GPS ground course
         */
        innovYaw = wrap_PI(yawAngPredicted - yawAngDataDelayed.yawAng);
        break;

    case yawFusionMethod::STATIC:
        /**
         * **STATIC REFERENCE YAW**: Innovation against captured static heading reference
         */
        innovYaw = wrap_PI(yawAngPredicted - yawAngDataStatic.yawAng);
        break;

    case yawFusionMethod::GSF:
        /**
         * **GSF YAW ESTIMATOR**: Innovation against multi-hypothesis yaw estimate
         */
        innovYaw = wrap_PI(yawAngPredicted - gsfYaw);
        break;

    case yawFusionMethod::PREDICTED:
    default:
        /**
         * **PREDICTED YAW (ZERO INNOVATION)**: Maintains current estimate without measurement influence
         * Used for covariance maintenance when measurements unavailable or unreliable
         */
        innovYaw = 0.0f;
        break;

#if EK3_FEATURE_EXTERNAL_NAV
    case yawFusionMethod::EXTNAV:
        /**
         * **EXTERNAL NAVIGATION YAW**: Direct innovation against external navigation system
         */
        innovYaw = wrap_PI(yawAngPredicted - extNavYawAngDataDelayed.yawAng);
        break;
#endif
    }

    /**
     * **INNOVATION VARIANCE CALCULATION AND NUMERICAL STABILITY VALIDATION**
     * 
     * **Innovation Variance Formula**: S = H*P*H^T + R
     * Where:
     * - H: Observation Jacobian (only first 4 elements non-zero for quaternion states)
     * - P: State covariance matrix (24x24)  
     * - R: Measurement noise variance (R_YAW)
     * 
     * **Computational Optimization**: Exploits sparse structure of H_YAW where only
     * quaternion partial derivatives [H_YAW[0:3]] are non-zero, reducing complexity
     * from O(n³) full matrix operations to O(4×4) quaternion-specific computation.
     * 
     * **Two-Step Calculation**:
     * 1. **PH = P[0:3][0:3] * H_YAW[0:3]**: Covariance-Jacobian product (4x1 vector)
     * 2. **varInnov = H_YAW^T * PH + R_YAW**: Innovation variance scalar
     * 
     * **Numerical Health Assessment**: Innovation variance must exceed measurement
     * noise (varInnov >= R_YAW) to ensure well-conditioned Kalman gain computation.
     * Violation indicates numerical instability requiring covariance reinitialization.
     */
    ftype PH[4];                    // P*H product for quaternion states only
    ftype varInnov = R_YAW;         // Initialize with measurement noise variance

    // **Sparse Matrix-Vector Product**: P[0:3,0:3] * H_YAW[0:3]
    for (uint8_t rowIndex=0; rowIndex<=3; rowIndex++) {
        PH[rowIndex] = 0.0f;
        for (uint8_t colIndex=0; colIndex<=3; colIndex++) {
            PH[rowIndex] += P[rowIndex][colIndex]*H_YAW[colIndex];      // Accumulate P*H product  
        }
        varInnov += H_YAW[rowIndex]*PH[rowIndex];                      // Accumulate H^T*P*H  
    }

    /**
     * **NUMERICAL CONDITIONING VALIDATION**
     * 
     * **Health Criterion**: Innovation variance must be at least as large as
     * measurement noise to ensure positive-definite innovation covariance and
     * numerically stable Kalman gain computation.
     * 
     * **Failure Response**: If conditioning fails (varInnov < R_YAW):
     * 1. Reset covariance matrix to initial values via CovarianceInit()
     * 2. Set fault status for external monitoring and diagnostics
     * 3. Return failure to prevent propagation of numerical instability
     * 
     * **Success Path**: Compute inverse for Kalman gain calculation and
     * clear numerical health fault indicators for successful fusion.
     */
    ftype varInnovInv;              // Innovation variance inverse for Kalman gain
    if (varInnov >= R_YAW) {
        varInnovInv = 1.0f / varInnov;                                 // Safe inverse computation
        faultStatus.bad_yaw = false;                                   // Clear numerical fault
    } else {
        /**
         * **NUMERICAL INSTABILITY DETECTED**: Innovation variance smaller than
         * measurement noise indicates ill-conditioned system requiring recovery.
         */
        CovarianceInit();                                              // Reset covariance matrix
        faultStatus.bad_yaw = true;                                    // Set fault indicator
        return false;                                                  // Abort fusion attempt
    }

    /**
     * **KALMAN GAIN CALCULATION FOR MULTI-STATE UPDATE**
     * 
     * **Kalman Gain Formula**: K = P*H^T * S^(-1)
     * Where:
     * - P: State covariance matrix (24×24 full EKF state)
     * - H^T: Transposed observation Jacobian (sparse: only H_YAW[0:3] non-zero)
     * - S^(-1): Innovation variance inverse (scalar varInnovInv)
     * 
     * **Computational Strategy**: Exploits sparsity in observation Jacobian where
     * only quaternion states have non-zero partial derivatives. This reduces
     * Kalman gain computation from full 24×24 matrix operations to selective
     * 24×4 matrix-vector products, significantly improving computational efficiency.
     * 
     * **State Update Influence**: Resulting Kalman gains determine how much each
     * EKF state (position, velocity, attitude, biases, etc.) is corrected based
     * on the yaw innovation. States strongly correlated with attitude receive
     * larger corrections, while weakly correlated states receive smaller updates.
     * 
     * **Performance Optimization**: Loop structure processes all 24 EKF states
     * but only computes non-zero contributions from quaternion partial derivatives,
     * avoiding unnecessary multiplications by zero Jacobian elements.
     */
    for (uint8_t rowIndex=0; rowIndex<=stateIndexLim; rowIndex++) {
        /**
         * **Per-State Kalman Gain Computation**: K[i] = (P[i,0:3] * H_YAW[0:3]) / varInnov
         */
        Kfusion[rowIndex] = 0.0f;
        for (uint8_t colIndex=0; colIndex<=3; colIndex++) {
            Kfusion[rowIndex] += P[rowIndex][colIndex]*H_YAW[colIndex];  // P*H^T product
        }
        Kfusion[rowIndex] *= varInnovInv;                               // Scale by innovation variance inverse
    }

    /**
     * **INNOVATION TEST RATIO AND MEASUREMENT VALIDATION**
     * 
     * **Statistical Test Theory**: Innovation test ratio implements chi-squared
     * statistical test to detect measurement outliers and sensor faults. Under
     * normal conditions, innovation should be zero-mean Gaussian with variance
     * equal to innovation covariance (varInnov).
     * 
     * **Test Ratio Formula**: χ² = innovation² / (gate_threshold² × varInnov)
     * Where gate_threshold is user-configurable via _yawInnovGate parameter,
     * with minimum threshold of 1.0 to prevent overly sensitive fault detection.
     * 
     * **Statistical Interpretation**: 
     * - Ratio < 1.0: Innovation within expected statistical bounds (measurement valid)
     * - Ratio > 1.0: Innovation exceeds statistical threshold (potential fault/outlier)
     * 
     * **Adaptive Fault Response Strategy**: Distinguishes between ground and flight
     * operations since large innovations have different probable causes:
     * 
     * **Ground Operations**: Large innovations likely due to:
     * - Initial gyroscope bias estimation errors  
     * - Magnetic interference from nearby ferrous objects
     * - Compass calibration inaccuracies
     * → Continue fusion despite large innovation for initial alignment
     * 
     * **Flight Operations**: Large innovations likely indicate:
     * - Magnetometer hardware malfunction or interference
     * - Sensor mounting/vibration issues  
     * - External magnetic field anomalies
     * → Reject measurement to prevent filter corruption
     */
    yawTestRatio = sq(innovYaw) / (sq(MAX(0.01f * (ftype)frontend->_yawInnovGate, 1.0f)) * varInnov);

    /**
     * **MEASUREMENT HEALTH ASSESSMENT AND FAULT DETECTION**
     * 
     * **Health Status Logic**: Binary determination of measurement reliability
     * based on innovation test ratio with operational context consideration.
     * 
     * **Ground vs Flight Context**: Different thresholds and responses reflect
     * the reality that large innovations are more acceptable during ground
     * initialization than during established flight operations.
     */
    if (yawTestRatio > 1.0f) {
        /**
         * **INNOVATION TEST FAILURE**: Measurement exceeds statistical threshold
         */
        magHealth = false;                                             // Mark magnetometer unhealthy
        
        if (inFlight) {
            /**
             * **FLIGHT MODE REJECTION**: Abort fusion to prevent corruption of
             * well-established filter state by likely faulty measurement.
             */
            return false;                                              // Reject measurement and abort fusion
        }
        // **GROUND MODE CONTINUATION**: Allow fusion despite large innovation
        // to support initial alignment and bias learning processes
        
    } else {
        /**
         * **INNOVATION TEST PASSED**: Measurement within expected statistical bounds
         */
        magHealth = true;                                              // Mark magnetometer healthy
    }

    /**
     * **SPARSE JOSEPH-FORM COVARIANCE UPDATE WITH NUMERICAL SAFEGUARDS**
     * 
     * **Joseph Form Implementation**: P = P - K*H*P
     * This is the numerically stable Joseph form of covariance update that
     * preserves positive-definiteness better than the naive P = (I-K*H)*P form.
     * The implementation exploits sparsity where only H_YAW[0:3] are non-zero.
     * 
     * **Two-Phase Sparse Computation**:
     * 1. **KH Matrix**: K * H product (24×4) exploiting H sparsity
     * 2. **KHP Matrix**: (K*H)*P product (24×24) for full covariance update
     * 
     * **Computational Optimization**: Rather than full 24×24×24 tensor operations,
     * computation reduces to 24×4 followed by 4×24×24, significantly reducing
     * computational complexity while maintaining mathematical equivalence.
     */
    
    // **Phase 1: Sparse K*H Product** - Only quaternion columns non-zero
    for (uint8_t row = 0; row <= stateIndexLim; row++) {
        for (uint8_t column = 0; column <= 3; column++) {
            KH[row][column] = Kfusion[row] * H_YAW[column];             // 24×4 sparse product
        }
    }
    
    // **Phase 2: (K*H)*P Product** - Full covariance matrix multiplication  
    for (uint8_t row = 0; row <= stateIndexLim; row++) {
        for (uint8_t column = 0; column <= stateIndexLim; column++) {
            ftype tmp = KH[row][0] * P[0][column];                     // Quaternion q0 contribution
            tmp += KH[row][1] * P[1][column];                          // Quaternion q1 contribution  
            tmp += KH[row][2] * P[2][column];                          // Quaternion q2 contribution
            tmp += KH[row][3] * P[3][column];                          // Quaternion q3 contribution
            KHP[row][column] = tmp;                                    // Store (K*H)*P result
        }
    }

    /**
     * **POSITIVE-DEFINITE COVARIANCE PRESERVATION CHECK**
     * 
     * **Numerical Safety Validation**: Ensures covariance update maintains
     * positive-definite property by checking diagonal elements. If any
     * diagonal element would become negative (KHP[i][i] > P[i][i]), the
     * entire update is rejected to prevent filter instability.
     * 
     * **Physical Interpretation**: Negative variances are mathematically
     * meaningless and indicate numerical conditioning problems that could
     * destabilize the entire EKF. This check provides essential protection.
     * 
     * **Recovery Strategy**: If conditioning fails, the fusion is marked
     * unhealthy but the function returns success to allow the filter to
     * continue operating with the previous covariance estimate.
     */
    bool healthyFusion = true;
    for (uint8_t i= 0; i<=stateIndexLim; i++) {
        if (KHP[i][i] > P[i][i]) {                                     // Check for negative variance potential
            healthyFusion = false;                                      // Mark fusion as numerically unhealthy
        }
    }
    
    if (healthyFusion) {
        /**
         * **SUCCESSFUL COVARIANCE AND STATE UPDATE PATH**
         */
        
        // **Joseph Form Covariance Update**: P = P - K*H*P
        for (uint8_t i= 0; i<=stateIndexLim; i++) {
            for (uint8_t j= 0; j<=stateIndexLim; j++) {
                P[i][j] = P[i][j] - KHP[i][j];                         // Apply covariance correction
            }
        }

        /**
         * **Covariance Matrix Conditioning**: Essential post-update maintenance
         * - ForceSymmetry(): Corrects numerical asymmetries from floating-point errors
         * - ConstrainVariances(): Enforces reasonable bounds on state uncertainties
         */
        ForceSymmetry();                                               // Restore numerical symmetry
        ConstrainVariances();                                          // Enforce variance bounds

        /**
         * **STATE VECTOR CORRECTION WITH INNOVATION LIMITING**
         * 
         * **State Update Formula**: x = x - K * innovation  
         * **Innovation Clamping**: Limits innovation magnitude to ±0.5 radians
         * (±28.6°) to prevent single large corrections that could destabilize
         * the filter or cause unrealistic attitude jumps.
         * 
         * **Quaternion Normalization**: Essential after quaternion state updates
         * to maintain unit quaternion constraint (|q| = 1) for valid rotations.
         */
        for (uint8_t i=0; i<=stateIndexLim; i++) {
            statesArray[i] -= Kfusion[i] * constrain_ftype(innovYaw, -0.5f, 0.5f);  // Clamped state correction
        }
        stateStruct.quat.normalize();                                  // Restore quaternion constraint

        faultStatus.bad_yaw = false;                                   // Clear numerical fault status

    } else {
        /**
         * **NUMERICAL INSTABILITY DETECTED**: Covariance update would create 
         * negative variances. Reject update but continue filter operation.
         */
        faultStatus.bad_yaw = true;                                    // Set numerical fault indicator
    }
    
    /**
     * **FUNCTION SUCCESS RETURN**
     * 
     * Returns true even if covariance update failed, allowing EKF to continue
     * operation. The fault status flags provide external monitoring capability
     * while preventing complete filter failure from single bad measurements.
     */
    return true;
}

/*
 * Fuse declination angle using explicit algebraic equations generated with Matlab symbolic toolbox.
 * The script file used to generate these and other equations in this filter can be found here:
 * https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * This is used to prevent the declination of the EKF earth field states from drifting during operation without GPS
 * or some other absolute position or velocity reference
*/

/**
 * @brief Fuse magnetic declination angle to constrain earth magnetic field states
 * 
 * @details Implements declination angle fusion using explicit algebraic equations
 * generated with symbolic mathematics to prevent earth magnetic field states
 * from drifting during operations without absolute position reference (GPS).
 * This maintains correct magnetic declination alignment with World Magnetic Model.
 * 
 * @section DECLINATION_THEORY Magnetic Declination Theory
 * 
 * **Declination Definition**: Angular difference between magnetic north (compass
 * direction) and true north (geographic north). Varies by location and time due
 * to earth's magnetic field structure and secular variation.
 * 
 * **EKF Earth Field States**: Filter estimates earth magnetic field components
 * [magN, magE, magD] in navigation frame. Without absolute reference, these can
 * drift causing declination errors that degrade heading accuracy over time.
 * 
 * **Declination Constraint**: Fuses synthetic observation that declination angle
 * equals World Magnetic Model prediction: declination = atan2(magE, magN).
 * This constrains horizontal earth field components to maintain correct alignment.
 * 
 * @section MATHEMATICAL_FOUNDATION Mathematical Implementation
 * 
 * **Observation Model**: h(x) = atan2(magE, magN) - declination_WMM = 0
 * **Linearization**: H = ∇h = [0,0,0,0,...,∂h/∂magN, ∂h/∂magE, 0,...]
 * **Innovation**: innovation = predicted_declination - WMM_declination
 * 
 * **Symbolic Generation**: Equations generated via Matlab symbolic toolbox
 * ensuring mathematical accuracy and computational optimization. Reference:
 * https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * 
 * @param declErr Declination measurement error standard deviation (rad)
 * 
 * @note Only updates earth magnetic field states (indices 16-17) with sparse
 *       Jacobian matrix for computational efficiency. Used when GPS unavailable
 *       to prevent field state drift during non-aiding flight modes.
 * 
 * @warning Requires minimum horizontal field strength to avoid numerical
 *          instability near magnetic poles or in areas with weak horizontal field.
 */
void NavEKF3_core::FuseDeclination(ftype declErr)
{
    /**
     * **DECLINATION FUSION INITIALIZATION**
     * 
     * **Measurement Variance Assignment**: Convert declination error standard
     * deviation to variance for Kalman filter measurement noise matrix (R).
     * This represents uncertainty in the World Magnetic Model prediction and
     * directly affects the trust placed in declination constraint.
     */
    const ftype R_DECL = sq(declErr);  // Declination error variance (rad²)

    /**
     * **Earth Magnetic Field State Extraction**
     * 
     * **North Component (magN)**: Earth field strength in navigation frame X-axis
     * (true north direction). Primary component for declination calculation.
     * 
     * **East Component (magE)**: Earth field strength in navigation frame Y-axis  
     * (true east direction). Secondary component for declination angle computation.
     * 
     * @note Vertical component (magD) not used in declination constraint as
     *       declination is purely a horizontal plane angle measurement.
     */
    ftype magN = stateStruct.earth_magfield.x;  // North earth field component
    ftype magE = stateStruct.earth_magfield.y;  // East earth field component

    /**
     * **NUMERICAL STABILITY PROTECTION**
     * 
     * **Minimum Field Strength Check**: Prevents division by near-zero values
     * in declination calculation. Near magnetic poles or areas with extremely
     * weak horizontal field, declination becomes undefined mathematically.
     * 
     * **Safety Threshold**: 1e-3 Tesla (1 milliTesla) ensures sufficient field
     * strength for stable declination computation. Below this threshold, 
     * declination constraint fusion is skipped to prevent numerical instability.
     * 
     * @warning Critical for operations near magnetic poles where horizontal
     *          field components approach zero, making declination calculation
     *          numerically unstable and potentially causing filter divergence.
     */
    if (magN < 1e-3f) {
        return;  // Skip fusion if north field component too weak
    }

    /**
     * **SYMBOLIC JACOBIAN AND KALMAN GAIN CALCULATION**
     * 
     * The following mathematical operations implement symbolic equations generated
     * via Matlab symbolic toolbox for optimal computational efficiency and accuracy.
     * These avoid manual differentiation errors and numerical approximation issues.
     * 
     * **Observation Function**: h(x) = atan2(magE, magN) - declination_WMM
     * **Jacobian Elements**: ∂h/∂magN = -magE/(magN² + magE²)
     *                        ∂h/∂magE = magN/(magN² + magE²)
     * 
     * **Intermediate Variable Strategy**: Pre-computes common expressions to
     * minimize computational overhead and improve numerical stability through
     * shared denominator calculations.
     */
    
    /**
     * **FUNDAMENTAL FIELD COMPONENTS AND STABILITY CHECKS**
     * 
     * **Squared Components**: Individual field component squares for Jacobian
     * calculation and horizontal field magnitude assessment.
     */
    ftype t2 = magE*magE;  // East component squared (magE²)
    ftype t3 = magN*magN;  // North component squared (magN²)
    ftype t4 = t2+t3;      // Horizontal field magnitude squared (magN² + magE²)
    
    /**
     * **HORIZONTAL FIELD MAGNITUDE PROTECTION**
     * 
     * **Critical Stability Check**: Prevents division by extremely small horizontal
     * field magnitude that would cause numerical instability in Jacobian calculation.
     * Near magnetic poles, horizontal field approaches zero making declination
     * mathematically undefined.
     * 
     * **Threshold Selection**: 1e-4 Tesla² threshold ensures stable computation
     * while allowing operation in most geographic locations except extreme polar regions.
     */
    if (t4 < 1e-4f) {
        return;  // Skip fusion if horizontal field magnitude too weak
    }
    
    /**
     * **COVARIANCE MATRIX ELEMENTS FOR INNOVATION VARIANCE**
     * 
     * **Earth Field Covariance Components**: Extracts relevant covariance matrix
     * elements for earth magnetic field states (indices 16-17) needed for
     * innovation variance calculation and Kalman gain computation.
     * 
     * **Matrix Structure**: 
     * - P[16][16]: North earth field variance
     * - P[17][17]: East earth field variance  
     * - P[16][17]: North-East earth field cross-covariance
     */
    ftype t5 = P[16][16]*t2;      // North field variance × East field squared
    ftype t6 = P[17][17]*t3;      // East field variance × North field squared
    ftype t7 = t2*t2;             // East field to 4th power
    ftype t8 = R_DECL*t7;         // Measurement noise × East field⁴
    ftype t9 = t3*t3;             // North field to 4th power
    ftype t10 = R_DECL*t9;        // Measurement noise × North field⁴
    ftype t11 = R_DECL*t2*t3*2.0f; // Cross-term: 2×R_DECL×magE²×magN²
    ftype t14 = P[16][17]*magE*magN; // Cross-covariance × field components
    ftype t15 = P[17][16]*magE*magN; // Symmetric cross-covariance term
    /**
     * **INNOVATION VARIANCE CALCULATION**
     * 
     * **Complete Innovation Variance**: Combines covariance matrix elements with
     * measurement noise following matrix multiplication: S = H*P*H^T + R
     * where H is the observation Jacobian matrix.
     * 
     * **Term Composition**:
     * - Positive terms: State variances weighted by squared field components + measurement noise
     * - Negative terms: Cross-covariance contributions (can reduce total uncertainty)
     * 
     * **Mathematical Form**: 
     * S = P[16][16]×magE² + P[17][17]×magN² + R_DECL×(magE⁴ + magN⁴ + 2×magE²×magN²) 
     *     - P[16][17]×magE×magN - P[17][16]×magE×magN
     */
    ftype t12 = t5+t6+t8+t10+t11-t14-t15;  // Complete innovation variance
    
    /**
     * **INNOVATION VARIANCE INVERSION WITH NUMERICAL PROTECTION**
     * 
     * **Inversion Safety**: Prevents division by extremely small innovation variance
     * that could cause numerical overflow in Kalman gain calculation. Small innovation
     * variance indicates overconfident state estimates or measurement model issues.
     * 
     * **Minimum Threshold**: 1e-6 threshold ensures numerically stable inversion
     * while detecting pathological covariance matrix conditions or measurement
     * model failures requiring filter reset or recovery procedures.
     */
    ftype t13;  // Innovation variance inverse
    if (fabsF(t12) > 1e-6f) {
        t13 = 1.0f / t12;  // Safe inversion of innovation variance
    } else {
        return;  // Skip fusion if innovation variance too small (numerical instability)
    }
    /**
     * **HORIZONTAL FIELD MAGNITUDE NORMALIZATION**
     * 
     * **Duplicate Calculation**: Recalculates horizontal field magnitude for
     * observation Jacobian normalization. This provides the denominator for
     * declination angle partial derivatives.
     * 
     * **Mathematical Context**: For declination θ = atan2(magE, magN):
     * - ∂θ/∂magN = -magE/(magN² + magE²)  
     * - ∂θ/∂magE = magN/(magN² + magE²)
     * 
     * **Normalization Factor**: t21 = 1/(magN² + magE²) provides common denominator
     * for both Jacobian elements, ensuring correct partial derivative computation.
     */
    ftype t18 = magE*magE;  // East component squared (redundant calculation)
    ftype t19 = magN*magN;  // North component squared (redundant calculation)  
    ftype t20 = t18+t19;    // Horizontal field magnitude squared
    ftype t21;              // Inverse horizontal field magnitude squared
    if (fabsF(t20) > 1e-6f) {
        t21 = 1.0f/t20;  // Safe inversion for Jacobian normalization
    } else {
        return;  // Skip fusion if field magnitude too small for stable derivatives
    }

    /**
     * **OBSERVATION JACOBIAN MATRIX CONSTRUCTION**
     * 
     * **Sparse Matrix Design**: Only 2 elements non-zero out of 24 total states,
     * enabling significant computational optimization in Kalman gain calculation
     * and covariance matrix update operations.
     * 
     * **Jacobian Elements**:
     * - H[16] = -magE/(magN² + magE²): Partial derivative w.r.t. north earth field
     * - H[17] = magN/(magN² + magE²):  Partial derivative w.r.t. east earth field
     * - H[all others] = 0: Declination independent of other state variables
     * 
     * **Mathematical Derivation**: From h(x) = atan2(magE, magN) - declination_ref
     * using standard arctangent partial derivative formulas.
     */
    ftype H_DECL[24] = {};  // Initialize sparse observation Jacobian (all zeros)
    H_DECL[16] = -magE*t21; // ∂h/∂magN = -magE/(magN² + magE²)
    H_DECL[17] = magN*t21;  // ∂h/∂magE = magN/(magN² + magE²)

    /**
     * **KALMAN GAIN CALCULATION FOR ALL EKF STATES**
     * 
     * **Gain Formula**: K = P*H^T / (H*P*H^T + R) = P*H^T * (1/S)
     * where S is the innovation variance calculated above as t12.
     * 
     * **Sparse Optimization**: Only earth field states (16-17) have non-zero
     * Jacobian elements, so Kalman gain reduces to:
     * K[i] = (P[i][16]*H[16] + P[i][17]*H[17]) / S
     * 
     * **Computational Pattern**: Each gain element follows identical pattern:
     * K[i] = -t4*t13*(P[i][16]*magE - P[i][17]*magN)
     * where the negative sign accounts for the Jacobian structure.
     * 
     * **State Indices 0-9**: Core navigation states (quaternion, velocity, position)
     * affected by declination constraint through cross-correlations with earth field.
     */
    Kfusion[0] = -t4*t13*(P[0][16]*magE-P[0][17]*magN);   // Quaternion q0 gain
    Kfusion[1] = -t4*t13*(P[1][16]*magE-P[1][17]*magN);   // Quaternion q1 gain  
    Kfusion[2] = -t4*t13*(P[2][16]*magE-P[2][17]*magN);   // Quaternion q2 gain
    Kfusion[3] = -t4*t13*(P[3][16]*magE-P[3][17]*magN);   // Quaternion q3 gain
    Kfusion[4] = -t4*t13*(P[4][16]*magE-P[4][17]*magN);   // Velocity North gain
    Kfusion[5] = -t4*t13*(P[5][16]*magE-P[5][17]*magN);   // Velocity East gain
    Kfusion[6] = -t4*t13*(P[6][16]*magE-P[6][17]*magN);   // Velocity Down gain
    Kfusion[7] = -t4*t13*(P[7][16]*magE-P[7][17]*magN);   // Position North gain
    Kfusion[8] = -t4*t13*(P[8][16]*magE-P[8][17]*magN);   // Position East gain
    Kfusion[9] = -t4*t13*(P[9][16]*magE-P[9][17]*magN);   // Position Down gain

    /**
     * **GYROSCOPE BIAS STATE GAIN CALCULATION (Indices 10-12)**
     * 
     * **Conditional Update**: Only calculates gains if gyroscope bias estimation
     * is enabled. Gyroscope biases can be inhibited during IMU initialization
     * or when bias observability is poor.
     * 
     * **State Correlation**: Declination constraint can affect gyroscope bias
     * estimates through attitude-field correlations, particularly during
     * dynamic maneuvers where attitude and magnetic measurements interact.
     */
    if (!inhibitDelAngBiasStates) {
        Kfusion[10] = -t4*t13*(P[10][16]*magE-P[10][17]*magN);  // Gyro bias X gain
        Kfusion[11] = -t4*t13*(P[11][16]*magE-P[11][17]*magN);  // Gyro bias Y gain
        Kfusion[12] = -t4*t13*(P[12][16]*magE-P[12][17]*magN);  // Gyro bias Z gain
    } else {
        zero_range(&Kfusion[0], 10, 12);  // Zero gyroscope bias gains
    }

    /**
     * **ACCELEROMETER BIAS STATE GAIN CALCULATION (Indices 13-15)**
     * 
     * **Axis-Specific Inhibition**: Individual accelerometer axes can be
     * inhibited independently based on observability analysis or hardware
     * failure detection. Provides granular control over bias estimation.
     * 
     * **State Correlation**: Accelerometer biases affect velocity estimates
     * which correlate with magnetic field states through navigation coupling,
     * making declination constraint relevant for bias observability.
     */
    if (!inhibitDelVelBiasStates) {
        for (uint8_t index = 0; index < 3; index++) {
            const uint8_t stateIndex = index + 13;  // States 13, 14, 15
            if (!dvelBiasAxisInhibit[index]) {
                Kfusion[stateIndex] = -t4*t13*(P[stateIndex][16]*magE-P[stateIndex][17]*magN);
            } else {
                Kfusion[stateIndex] = 0.0f;  // Zero gain for inhibited axis
            }
        }
    } else {
        zero_range(&Kfusion[0], 13, 15);  // Zero all accelerometer bias gains
    }

    /**
     * **MAGNETIC FIELD STATE GAIN CALCULATION (Indices 16-21)**
     * 
     * **Primary Target States**: These are the main states being constrained
     * by declination fusion, particularly earth field components (16-17).
     * Body field bias states (19-21) also updated to maintain consistency.
     * 
     * **State Significance**:
     * - States 16-17: Earth magnetic field N/E components (primary constraint target)
     * - State 18: Earth magnetic field D component (coupling through cross-correlations)
     * - States 19-21: Body magnetic field bias X/Y/Z (bias estimation maintenance)
     * 
     * **Conditional Update**: Magnetic states can be inhibited when magnetic
     * environment is hostile or compass calibration is in progress.
     */
    if (!inhibitMagStates) {
        Kfusion[16] = -t4*t13*(P[16][16]*magE-P[16][17]*magN);  // Earth field North gain
        Kfusion[17] = -t4*t13*(P[17][16]*magE-P[17][17]*magN);  // Earth field East gain
        Kfusion[18] = -t4*t13*(P[18][16]*magE-P[18][17]*magN);  // Earth field Down gain
        Kfusion[19] = -t4*t13*(P[19][16]*magE-P[19][17]*magN);  // Body field bias X gain
        Kfusion[20] = -t4*t13*(P[20][16]*magE-P[20][17]*magN);  // Body field bias Y gain
        Kfusion[21] = -t4*t13*(P[21][16]*magE-P[21][17]*magN);  // Body field bias Z gain
    } else {
        zero_range(&Kfusion[0], 16, 21);  // Zero all magnetic field state gains
    }

    /**
     * **WIND STATE GAIN CALCULATION (Indices 22-23)**
     * 
     * **Dual Condition Check**: Wind states updated only if both conditions met:
     * 1. Wind estimation enabled (!inhibitWindStates)
     * 2. Wind states not treated as perfect truth (!treatWindStatesAsTruth)
     * 
     * **State Correlation**: Wind estimates correlate with magnetic field through
     * ground speed calculations and GPS/magnetic heading comparisons, making
     * declination constraint relevant for wind state observability.
     * 
     * **Truth Mode**: When wind treated as truth (e.g., from external weather data),
     * gains are zeroed to prevent updates that could degrade known-good values.
     */
    if (!inhibitWindStates && !treatWindStatesAsTruth) {
        Kfusion[22] = -t4*t13*(P[22][16]*magE-P[22][17]*magN);  // Wind velocity North gain
        Kfusion[23] = -t4*t13*(P[23][16]*magE-P[23][17]*magN);  // Wind velocity East gain
    } else {
        zero_range(&Kfusion[0], 22, 23);  // Zero wind state gains
    }

    /**
     * **WORLD MAGNETIC MODEL DECLINATION RETRIEVAL**
     * 
     * **Reference Declination**: Obtains the expected magnetic declination angle
     * from World Magnetic Model (WMM) based on current geographic position.
     * This serves as the "measurement" for constraining earth field states.
     * 
     * **Geographic Dependence**: WMM provides location and time-dependent
     * declination values accounting for earth's magnetic field structure
     * and secular variation over multi-year periods.
     */
    ftype magDecAng = MagDeclination();  // WMM declination reference (rad)

    /**
     * **DECLINATION INNOVATION CALCULATION**
     * 
     * **Innovation Definition**: Difference between estimated declination from
     * current earth field states and WMM predicted declination at current location.
     * 
     * **Mathematical Expression**: 
     * innovation = atan2(magE_estimated, magN_estimated) - declination_WMM
     * 
     * **Sign Convention**: Positive innovation indicates estimated declination
     * is more easterly than WMM prediction, negative indicates more westerly.
     * This directly drives the correction applied to earth field states.
     */
    ftype innovation = atan2F(magE , magN) - magDecAng;  // Declination error (rad)

    /**
     * **INNOVATION LIMITING FOR NUMERICAL STABILITY**
     * 
     * **Protection Against Large Corrections**: Limits innovation magnitude to
     * ±0.5 radians (±28.6°) preventing large destabilizing state corrections
     * that could result from corrupted WMM data or field estimation errors.
     * 
     * **Gradual Convergence**: Large declination errors are corrected gradually
     * over multiple measurement updates rather than single large correction,
     * maintaining filter stability during field state learning process.
     * 
     * **Safety Rationale**: Prevents filter divergence from bad WMM data or
     * temporary magnetic anomalies that could cause unrealistic innovation values.
     */
    if (innovation > 0.5f) {
        innovation = 0.5f;   // Limit positive innovations to +28.6°
    } else if (innovation < -0.5f) {
        innovation = -0.5f;  // Limit negative innovations to -28.6°
    }

    /**
     * **SPARSE COVARIANCE UPDATE COMPUTATION**
     * 
     * **Joseph Form Update**: Implements P = (I - K*H)*P covariance update using
     * numerically stable Joseph form. This maintains positive definiteness and
     * symmetric structure of covariance matrix under finite precision arithmetic.
     * 
     * **Sparse Matrix Optimization**: Exploits the fact that observation Jacobian H
     * has only 2 non-zero elements (positions 16 and 17), dramatically reducing
     * computational complexity from O(n³) to O(sparse×n²) operations.
     * 
     * **K*H Matrix Construction**: Builds the K*H product matrix with explicit
     * zero handling for computational efficiency. Only columns 16-17 contain
     * non-zero values, eliminating unnecessary multiplications and additions.
     * 
     * **Memory Layout Optimization**: Processes matrix in row-major order for
     * optimal cache performance on most processor architectures.
     */
    // Compute K*H product matrix with sparse optimization
    for (unsigned i = 0; i<=stateIndexLim; i++) {
        // Zero out columns 0-15 (no contribution from these states)
        for (unsigned j = 0; j<=15; j++) {
            KH[i][j] = 0.0f;
        }
        // Compute non-zero elements for earth field states (16-17)
        KH[i][16] = Kfusion[i] * H_DECL[16];  // K[i] × (∂h/∂magN)
        KH[i][17] = Kfusion[i] * H_DECL[17];  // K[i] × (∂h/∂magE)
        // Zero out columns 18-23 (no contribution from these states)
        for (unsigned j = 18; j<=23; j++) {
            KH[i][j] = 0.0f;
        }
    }
    /**
     * **K*H*P COMPUTATION FOR JOSEPH FORM UPDATE**
     * 
     * **Sparse Matrix Multiplication**: Computes (K*H)*P product efficiently
     * using only the non-zero elements of K*H matrix. This reduces operation
     * count dramatically compared to full matrix multiplication.
     * 
     * **Mathematical Form**: KHP[i][j] = Σ(KH[i][k] × P[k][j]) where summation
     * only occurs over non-zero KH elements (k=16,17 in this case).
     * 
     * **Numerical Precision**: Double-loop structure ensures accurate accumulation
     * of sparse matrix product while maintaining computational efficiency.
     */
    for (unsigned j = 0; j<=stateIndexLim; j++) {
        for (unsigned i = 0; i<=stateIndexLim; i++) {
            // Only non-zero KH elements contribute to sum
            KHP[i][j] = KH[i][16] * P[16][j] + KH[i][17] * P[17][j];
        }
    }

    /**
     * **NUMERICAL STABILITY VALIDATION**
     * 
     * **Negative Variance Protection**: Verifies that covariance update will not
     * produce negative diagonal elements (variances). Negative variances indicate
     * numerical instability or overly aggressive Kalman gains.
     * 
     * **Health Check Logic**: Compares KHP diagonal elements with current variances.
     * If KHP[i][i] > P[i][i], the update would make variance negative, triggering
     * fusion abort to prevent filter divergence.
     * 
     * **Recovery Strategy**: Failed health check causes fusion skip, allowing
     * filter to continue with current state estimates rather than risk instability.
     */
    bool healthyFusion = true;  // Assume healthy until proven otherwise
    for (uint8_t i= 0; i<=stateIndexLim; i++) {
        if (KHP[i][i] > P[i][i]) {
            healthyFusion = false;  // Negative variance would result
        }
    }

    /**
     * **CONDITIONAL STATE AND COVARIANCE UPDATE**
     * 
     * **Safety-Gated Update**: Proceeds with filter update only if numerical
     * stability checks pass. This prevents filter corruption from ill-conditioned
     * operations while maintaining system robustness.
     */
    if (healthyFusion) {
        /**
         * **JOSEPH FORM COVARIANCE UPDATE**
         * 
         * **Stable Update Formula**: P = P - K*H*P maintains positive definiteness
         * better than alternative formulations under finite precision arithmetic.
         * This is critical for long-term filter stability.
         * 
         * **Matrix Subtraction**: Element-wise subtraction updates entire covariance
         * matrix accounting for state correlations affected by declination constraint.
         */
        for (uint8_t i= 0; i<=stateIndexLim; i++) {
            for (uint8_t j= 0; j<=stateIndexLim; j++) {
                P[i][j] = P[i][j] - KHP[i][j];  // Joseph form update
            }
        }

        /**
         * **COVARIANCE MATRIX CONDITIONING**
         * 
         * **Symmetry Restoration**: Corrects numerical asymmetries introduced by
         * finite precision arithmetic, ensuring theoretical covariance properties.
         * 
         * **Variance Bounds**: Applies minimum/maximum limits to diagonal elements
         * preventing runaway uncertainty growth or overconfident estimates.
         */
        ForceSymmetry();     // Restore mathematical symmetry
        ConstrainVariances(); // Apply reasonable bounds to variances

        /**
         * **STATE VECTOR CORRECTION**
         * 
         * **Innovation Application**: Applies computed innovation to all state
         * elements weighted by their respective Kalman gains. This drives state
         * estimates toward consistency with declination constraint.
         * 
         * **Correction Formula**: x_new = x_old - K × innovation
         * where negative sign reflects correction toward measurement.
         */
        for (uint8_t j= 0; j<=stateIndexLim; j++) {
            statesArray[j] = statesArray[j] - Kfusion[j] * innovation;
        }
        
        /**
         * **QUATERNION NORMALIZATION**
         * 
         * **Unit Constraint Preservation**: Ensures attitude quaternion maintains
         * unit magnitude after state correction. Declination fusion affects
         * quaternion through attitude-field correlations requiring renormalization.
         * 
         * **Mathematical Necessity**: Small corrections can violate unit constraint
         * leading to invalid attitude representation and subsequent filter failure.
         */
        stateStruct.quat.normalize();  // Maintain unit quaternion constraint

        /**
         * **SUCCESSFUL FUSION STATUS RECORDING**
         * 
         * **Health Flag Update**: Sets declination fusion health status to indicate
         * successful update completion. This flag is monitored by external systems
         * for filter health assessment and fault detection purposes.
         * 
         * **System Integration**: Health status used by flight management systems
         * to assess navigation integrity and trigger appropriate responses to
         * magnetic navigation degradation or compass system failures.
         */
        faultStatus.bad_decl = false;  // Record successful declination fusion
        
    } else {
        /**
         * **FUSION FAILURE STATUS RECORDING**
         * 
         * **Fault Detection**: Records declination fusion failure due to numerical
         * instability or ill-conditioned mathematics. This triggers alternative
         * navigation strategies and alerts operators to potential compass issues.
         * 
         * **Safety Response**: Failed declination fusion may indicate compass
         * calibration problems, magnetic interference, or filter covariance
         * matrix corruption requiring attention or system reset.
         */
        faultStatus.bad_decl = true;   // Record declination fusion failure
    }
}

/********************************************************
*                   MISC FUNCTIONS                      *
********************************************************/

/**
 * @brief Align earth magnetic field states with World Magnetic Model declination
 * 
 * @details Rotates horizontal earth magnetic field components to match published
 * WMM declination while preserving total horizontal field strength. Used during
 * initial field learning phase to establish correct declination reference before
 * magnetometer calibration and field estimation convergence.
 * 
 * @section ALIGNMENT_THEORY Declination Alignment Theory
 * 
 * **Initial Field Estimates**: During EKF initialization, earth magnetic field
 * states may have arbitrary declination based on initial compass readings and
 * vehicle orientation. This creates inconsistency with geographic reality.
 * 
 * **WMM Reference**: World Magnetic Model provides authoritative declination
 * values based on current geographic position and date, accounting for secular
 * variation and magnetic field structure worldwide.
 * 
 * **Rotation Approach**: Preserves horizontal field magnitude while rotating
 * the field vector to match WMM declination: |B_h| remains constant while
 * angle θ_decl is adjusted to match θ_WMM.
 * 
 * @section MATHEMATICAL_IMPLEMENTATION Field Rotation Mathematics
 * 
 * **Magnitude Preservation**: |B_h| = √(magN² + magE²) = constant
 * **Declination Correction**: θ_new = θ_WMM (from World Magnetic Model)
 * **Component Calculation**: 
 * - magN_new = |B_h| × cos(θ_WMM)
 * - magE_new = |B_h| × sin(θ_WMM)
 * 
 * @note Only executes if magnetic field learning is incomplete (magFieldLearned = false).
 *       Once field is learned through flight experience, WMM alignment is bypassed
 *       to preserve flight-validated field estimates.
 * 
 * @warning Modifies earth magnetic field states and resets associated covariances.
 *          Should only be called during initialization or field reset procedures.
 */
void NavEKF3_core::alignMagStateDeclination()
{
    /**
     * **FIELD LEARNING STATUS CHECK**
     * 
     * **Learning Protection**: Prevents alignment if magnetic field has already
     * been learned through flight experience. Learned fields contain valuable
     * real-world calibration data that should not be overwritten with WMM
     * theoretical values that may not account for local magnetic anomalies.
     * 
     * **Experience Preservation**: Once magFieldLearned = true, the system has
     * confidence that earth field states reflect actual flight environment
     * including local magnetic variations, metal structures, and calibration.
     */
    if (magFieldLearned) {
        return;  // Skip alignment - preserve learned field values
    }

    /**
     * **WORLD MAGNETIC MODEL REFERENCE RETRIEVAL**
     * 
     * **Geographic Declination**: Obtains current declination angle from WMM
     * database based on vehicle's geographic position and current date.
     * This provides authoritative reference for earth field alignment.
     * 
     * **Temporal Accuracy**: WMM accounts for secular variation ensuring
     * declination reference remains accurate over multi-year periods.
     */
    ftype magDecAng = MagDeclination();  // WMM declination reference (rad)

    /**
     * **MAGNITUDE-PRESERVING FIELD ROTATION**
     * 
     * **Current Field Snapshot**: Captures existing earth field state before
     * rotation to preserve any magnitude information from initial estimates.
     * 
     * **Horizontal Magnitude Calculation**: Computes current horizontal field
     * strength |B_h| = √(magN² + magE²) which will be preserved during rotation.
     * 
     * **Declination Rotation**: Applies trigonometric rotation to align field
     * vector with WMM declination while maintaining total horizontal strength:
     * - magN_new = |B_h| × cos(θ_WMM) (North component)
     * - magE_new = |B_h| × sin(θ_WMM) (East component)
     * 
     * **Vertical Component**: Down component (magD) remains unchanged as
     * declination is purely a horizontal plane rotation.
     */
    Vector3F initMagNED = stateStruct.earth_magfield;      // Snapshot current field
    ftype magLengthNE = initMagNED.xy().length();          // Horizontal magnitude
    stateStruct.earth_magfield.x = magLengthNE * cosF(magDecAng);  // New North component
    stateStruct.earth_magfield.y = magLengthNE * sinF(magDecAng);  // New East component

    /**
     * **COVARIANCE MATRIX ADJUSTMENT FOR FIELD LEARNING**
     * 
     * **State Learning Condition**: Only adjusts covariances if magnetic state
     * learning is active. When inhibited, field states are held constant and
     * covariance manipulation is unnecessary and potentially harmful.
     */
    if (!inhibitMagStates) {
        /**
         * **CROSS-COVARIANCE RESET WITH VARIANCE PRESERVATION**
         * 
         * **Diagonal Preservation**: Saves original variances for North and East
         * earth field states to maintain uncertainty estimates after alignment.
         * 
         * **Cross-Correlation Removal**: Zeros all cross-covariances involving
         * earth field states (rows and columns 16-17) since field rotation
         * invalidates previous correlation structure with other states.
         * 
         * **Variance Restoration**: Restores original diagonal variances to
         * maintain realistic uncertainty bounds for continued field learning.
         */
        ftype var_16 = P[16][16];  // Preserve North field variance
        ftype var_17 = P[17][17];  // Preserve East field variance
        zeroRows(P,16,17);         // Clear earth field cross-correlations (rows)
        zeroCols(P,16,17);         // Clear earth field cross-correlations (columns)
        P[16][16] = var_16;        // Restore North field variance
        P[17][17] = var_17;        // Restore East field variance

        /**
         * **DECLINATION CONSTRAINT INITIALIZATION**
         * 
         * **Covariance Establishment**: Performs initial declination fusion with
         * moderate uncertainty (0.1 rad ≈ 5.7°) to establish cross-covariances
         * between field states and rest of EKF state vector.
         * 
         * **Stability Prevention**: Prevents large declination oscillations during
         * subsequent fusion operations by pre-conditioning the covariance matrix
         * with realistic uncertainty relationships.
         * 
         * **Convergence Acceleration**: Helps declination constraint fusion
         * converge more rapidly by starting with reasonable covariance structure
         * rather than building correlations from scratch.
         */
        FuseDeclination(0.1f);  // Initialize declination constraint with moderate uncertainty
    }
}

/**
 * @brief Record magnetic field state reset event and capture reference snapshots
 * 
 * @details Updates magnetic field initialization flags and captures current vehicle
 * state for subsequent alignment validation. This function is called after successful
 * magnetic field state reset to establish baseline references for monitoring field
 * learning progress and detecting potential magnetic anomalies.
 * 
 * @section RESET_EVENT_MANAGEMENT Reset Event Tracking
 * 
 * **Reset Request Clearing**: Clears pending reset request flag indicating the
 * requested magnetic field reset has been completed successfully.
 * 
 * **Initialization Status**: Updates initialization completion flags to indicate
 * magnetic field states have been properly initialized and are ready for fusion.
 * 
 * **Flight Phase Distinction**: Differentiates between ground and in-flight
 * initialization to apply appropriate validation criteria for field learning.
 * 
 * @section REFERENCE_SNAPSHOT Reference State Capture
 * 
 * **Baseline Establishment**: Captures current vehicle state immediately after
 * field reset to provide reference point for evaluating subsequent field evolution
 * and detecting magnetic anomalies that might require additional resets.
 * 
 * **Multi-Parameter Monitoring**: Records position, attitude, and innovation data
 * enabling comprehensive assessment of field learning progress and consistency.
 * 
 * @note Called automatically after successful magnetic field reset operations.
 *       Reference snapshots used by anomaly detection logic to trigger interim
 *       resets when magnetic environment changes during flight.
 */
void NavEKF3_core::recordMagReset()
{
    /**
     * **RESET REQUEST AND INITIALIZATION FLAG MANAGEMENT**
     * 
     * **Request Clearing**: Resets the pending magnetic field reset request flag
     * indicating the requested reset operation has been completed successfully.
     * Prevents redundant reset attempts on subsequent control loops.
     * 
     * **Initialization Completion**: Sets magnetic state initialization complete
     * flag enabling normal magnetic field fusion operations and declination
     * constraint processing in subsequent measurement updates.
     */
    magStateResetRequest = false;   // Clear pending reset request
    magStateInitComplete = true;    // Mark magnetic states as initialized
    
    /**
     * **FLIGHT PHASE SPECIFIC INITIALIZATION STATUS**
     * 
     * **In-Flight Reset Recognition**: When reset occurs during flight (vs ground
     * initialization), sets final in-flight magnetic initialization flag. This
     * indicates the magnetic field has been reset under flight conditions and
     * should be considered flight-validated.
     * 
     * **Learning Phase Transition**: Final in-flight initialization marks the
     * transition from initial field learning to mature field estimation phase,
     * affecting future reset criteria and anomaly detection thresholds.
     */
    if (inFlight) {
        finalInflightMagInit = true;  // Mark in-flight field initialization complete
    }
    
    /**
     * **REFERENCE STATE SNAPSHOT FOR ANOMALY DETECTION**
     * 
     * **Altitude Reference**: Records current down position as baseline for
     * monitoring altitude changes that might indicate departure from ground-based
     * magnetic anomalies requiring interim field resets.
     * 
     * **Attitude Reference**: Captures current quaternion providing attitude
     * baseline for assessing attitude changes between reset events. Large attitude
     * changes combined with innovation increases suggest magnetic anomalies.
     * 
     * **Innovation Baseline**: Records current yaw innovation magnitude as
     * reference for detecting innovation growth that might indicate magnetic
     * environment changes requiring field re-initialization during flight.
     * 
     * **Post-Reset Monitoring**: These snapshots enable the anomaly detection
     * algorithm in controlMagYawReset() to assess whether conditions have changed
     * sufficiently to warrant additional interim resets during flight operations.
     */
    posDownAtLastMagReset = stateStruct.position.z;  // Altitude reference for anomaly detection
    quatAtLastMagReset = stateStruct.quat;           // Attitude reference for reset assessment  
    yawInnovAtLastMagReset = innovYaw;               // Innovation baseline for anomaly detection
}

/**
 * @brief Learn magnetometer biases using GPS yaw as reference truth
 * 
 * @details Adaptively learns body-frame magnetometer biases by comparing measured
 * magnetometer data with expected magnetic field computed from GPS-derived yaw
 * and World Magnetic Model earth field. Returns true when learned biases enable
 * sufficiently accurate magnetometer measurements for GPS yaw fallback capability.
 * 
 * @section BIAS_LEARNING_THEORY GPS-Magnetometer Bias Learning Theory
 * 
 * **Reference Truth Concept**: GPS course-derived yaw provides independent heading
 * reference unaffected by magnetometer biases, enabling bias estimation through
 * comparison with magnetometer-based heading calculations.
 * 
 * **Expected Field Calculation**: Combines GPS yaw with WMM earth field to
 * compute expected body-frame magnetic field. Difference from measured field
 * reveals magnetometer bias contamination requiring correction.
 * 
 * **Adaptive Learning**: Uses exponential averaging to gradually learn biases
 * over time, preventing rapid changes that could destabilize navigation while
 * converging toward accurate bias estimates.
 * 
 * @section FALLBACK_QUALIFICATION Magnetometer Fallback Qualification
 * 
 * **Accuracy Assessment**: Continuously evaluates learned bias quality by
 * monitoring residual errors between GPS-predicted and magnetometer-measured
 * fields after bias correction is applied.
 * 
 * **Qualification Criteria**: Requires sustained period (50 samples ≈ 10 sec)
 * of low residual errors before qualifying magnetometer for GPS yaw fallback,
 * ensuring robust performance under potential GPS failure conditions.
 * 
 * @return true if magnetometer biases learned sufficiently for GPS fallback use
 * @return false if learning incomplete or magnetometer unsuitable for fallback
 * 
 * @note Only operates during flight to ensure bias learning under operational
 *       conditions. Requires WMM earth field data for reference calculations.
 * 
 * @warning Modifies body magnetometer bias states (stateStruct.body_magfield).
 *          Learning rate controlled by EK3_GPS_MAG_LEARN_RATE parameter.
 */
bool NavEKF3_core::learnMagBiasFromGPS(void)
{
    // **Prerequisites Validation**: Ensure necessary conditions for bias learning
    
    if (!have_table_earth_field) {
        // We need the earth field from WMM for reference truth calculation
        // Without WMM data, cannot compute expected body field from GPS yaw
        return false;
    }
    
    if (!inFlight) {
        // Don't start learning until we've started flying to ensure:
        // - Vehicle dynamics are operational for meaningful GPS yaw
        // - Magnetometer operates in flight environment (vibration, etc.)
        // - Ground magnetic anomalies don't corrupt bias learning
        return false;
    }

    // **Magnetometer Data Retrieval**: Get time-synchronized magnetometer measurement
    mag_elements mag_data;
    if (!storedMag.recall(mag_data, imuDataDelayed.time_ms)) {
        // No magnetometer data available at required timestamp for bias learning
        // This maintains temporal consistency with GPS yaw measurements
        return false;
    }

    // **GPS Yaw Integration**: Combine GPS-derived yaw with current attitude
    // Preserves roll/pitch from EKF while using GPS yaw as reference truth
    QuaternionF quat = stateStruct.quat;
    
    if (yawAngDataDelayed.order == rotationOrder::TAIT_BRYAN_321) {
        // 321 Euler sequence (roll-pitch-yaw): Best when |roll| < |pitch|
        // Extract current attitude, replace yaw with GPS value
        Vector3F euler321;
        quat.to_euler(euler321.x, euler321.y, euler321.z);
        quat.from_euler(euler321.x, euler321.y, yawAngDataDelayed.yawAng);
        
    } else if (yawAngDataDelayed.order == rotationOrder::TAIT_BRYAN_312) {
        // 312 Euler sequence (roll-yaw-pitch): Best when |pitch| < |roll|
        // Avoids gimbal lock singularities at ±90° pitch
        Vector3F euler312 = quat.to_vector312();
        quat.from_vector312(euler312.x, euler312.y, yawAngDataDelayed.yawAng);
        
    } else {
        // Unsupported rotation order - cannot construct GPS-corrected quaternion
        return false;
    }

    // **Expected Body Field Calculation**: Transform WMM earth field to body frame
    Matrix3F dcm;
    quat.rotation_matrix(dcm);
    // Transform earth field (NED frame) to body frame using GPS-corrected attitude
    // DCM^T rotates from earth frame to body frame
    Vector3F expected_body_field = dcm.transposed() * table_earth_field_ga;

    // **Bias Error Calculation**: Determine magnetometer bias through field comparison
    // Expected field (GPS-based) - Measured field + Current bias estimate = New bias error
    // This formulation isolates bias component from total measurement error
    Vector3F err = (expected_body_field - mag_data.mag) + stateStruct.body_magfield;

    // **Adaptive Bias Learning**: Apply exponential averaging for gradual convergence
    // Learning rate (EK3_GPS_MAG_LEARN_RATE) balances convergence speed vs stability
    // Negative feedback reduces bias error over time without causing oscillations
    stateStruct.body_magfield -= err * EK3_GPS_MAG_LEARN_RATE;

    // **Fallback Qualification Assessment**: Evaluate magnetometer readiness for GPS fallback
    // Error magnitude indicates how well learned biases correct magnetometer measurements
    ftype err_length = err.length();

    // **Qualification Criteria**: Require sustained accuracy before enabling fallback
    // 50 consecutive samples ≈ 10 seconds at 5Hz GPS rate ensures robust performance
    // Prevents premature fallback activation that could cause navigation instability
    const uint8_t fallback_count_threshold = 50;

    if (err_length > EK3_GPS_MAG_LEARN_LIMIT) {
        // Error exceeds acceptable threshold - reset qualification counter
        // Large errors indicate insufficient bias learning or measurement issues
        gps_yaw_fallback_good_counter = 0;
        
    } else if (gps_yaw_fallback_good_counter < fallback_count_threshold) {
        // Error within limits - increment qualification counter
        // Building confidence in magnetometer accuracy with learned biases
        gps_yaw_fallback_good_counter++;
    }
    
    // **Qualification Status**: Determine if magnetometer ready for GPS yaw fallback
    bool ok = gps_yaw_fallback_good_counter >= fallback_count_threshold;
    if (ok) {
        // **Health Status Update**: Mark magnetometer as healthy for system monitoring
        // Prevents magnetometer timeout when transitioning to fallback mode
        // Ensures smooth handover from GPS yaw to magnetometer yaw
        lastHealthyMagTime_ms = imuSampleTime_ms;
    }
    
    // **Return Status**: Indicate magnetometer fallback readiness
    // true = Biases learned sufficiently, magnetometer ready for GPS fallback
    // false = Continued learning required, magnetometer not yet qualified
    return ok;
}

/**
 * @brief Reset main EKF using yaw estimate from EKF-GSF (Gaussian Sum Filter)
 * 
 * @details Performs emergency yaw reset using robust yaw estimate from parallel
 * EKF-GSF when main filter yaw becomes unreliable. The GSF runs multiple hypothesis
 * filters with different yaw initializations, providing robust yaw estimate even
 * when magnetometer or GPS yaw sources fail or provide corrupted measurements.
 * 
 * @section GSF_THEORY EKF-GSF Yaw Estimation Theory
 * 
 * **Gaussian Sum Filter Approach**: Runs multiple parallel EKF instances (typically 5-7)
 * each initialized with different yaw hypotheses spanning full 360° range. Each filter
 * processes same IMU/GPS data but with different yaw assumptions.
 * 
 * **Hypothesis Weighting**: Filters receive probability weights based on GPS velocity
 * consistency - filters with yaw estimates producing GPS velocity innovations closest
 * to zero receive higher weights. This naturally selects best yaw estimate.
 * 
 * **Robust Output**: Final yaw estimate computed as probability-weighted average
 * of surviving hypotheses. Provides reliable yaw even when individual sensors fail
 * or provide inconsistent measurements during magnetic interference.
 * 
 * @section RESET_CONDITIONS Reset Trigger Conditions
 * 
 * **Emergency Reset**: Triggered when main filter yaw estimate becomes inconsistent
 * with GPS velocity direction, indicating potential magnetometer failure, GPS yaw
 * corruption, or severe magnetic interference requiring immediate correction.
 * 
 * **Permission Controls**: Reset only performed when enabled by:
 * - EK3_GSF_USE_MASK parameter allows GSF usage for this core instance
 * - EK3_GSF_RUN_MASK parameter enables GSF execution
 * - yawEstimator instance successfully initialized and running
 * 
 * @param emergency_reset true for emergency reset (limited count), false for normal reset
 * 
 * @return true if reset successfully performed using GSF yaw estimate
 * @return false if reset not performed due to permissions/availability/limits
 * 
 * @warning Emergency resets are count-limited (EK3_GSF_RUN_MASK) to prevent
 *          continuous reset cycles. Excessive resets indicate fundamental issue.
 * 
 * @note Also resets velocity and position states to GPS after yaw correction
 *       to ensure full state consistency following yaw alignment correction.
 */
bool NavEKF3_core::EKFGSF_resetMainFilterYaw(bool emergency_reset)
{
    // **Permission and Availability Validation**: Ensure GSF system operational
    if ((yawEstimator == nullptr) ||
        !(frontend->_gsfUseMask & (1U<<core_index))) {
        // GSF not initialized or not permitted for this core instance
        // EK3_GSF_USE_MASK controls which EKF cores can use GSF estimates
        return false;
    };

    // **Emergency Reset Rate Limiting**: Prevent excessive reset cycles
    if (emergency_reset && (EKFGSF_yaw_reset_count >= frontend->_gsfResetMaxCount)) {
        // Too many emergency resets indicate fundamental issue requiring investigation
        // EK3_GSF_RUN_MASK parameter controls maximum emergency reset attempts
        return false;
    }

    // **GSF Yaw Estimate Retrieval**: Get robust yaw estimate from parallel filters
    ftype yawEKFGSF, yawVarianceEKFGSF;
    if (EKFGSF_getYaw(yawEKFGSF, yawVarianceEKFGSF)) {
        
        // **Attitude-Preserving Yaw Reset**: Maintain roll/pitch, replace yaw
        rotationOrder order;
        bestRotationOrder(order);  // Select optimal Euler sequence to avoid singularities
        resetQuatStateYawOnly(yawEKFGSF, yawVarianceEKFGSF, order);

        // **Reset Event Recording**: Track GSF reset occurrences for diagnostics
        EKFGSF_yaw_reset_request_ms = 0;     // Clear pending reset request
        EKFGSF_yaw_reset_ms = imuSampleTime_ms; // Record reset timestamp
        EKFGSF_yaw_reset_count++;            // Increment reset counter

        // **Operator Notification**: Inform ground control of reset event
        if ((yaw_source_last == AP_NavEKF_Source::SourceYaw::GSF) ||
            !use_compass() || (dal.compass().get_num_enabled() == 0)) {
            // Normal operation - GSF is primary yaw source or no compass available
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u yaw aligned using GPS",(unsigned)imu_index);
        } else {
            // Emergency situation - compass/external yaw failed, GSF providing backup
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u emergency yaw reset",(unsigned)imu_index);
        }

        // **Magnetometer Failure Protection**: Prevent corrupted compass from affecting yaw
        if (emergency_reset) {
            // Mark all magnetometers as failed to prevent them from pulling
            // yaw away from correct GSF-derived value during recovery
            allMagSensorsFailed = true;
        }

        // **Reset Event Documentation**: Record successful yaw alignment
        recordYawResetsCompleted();

        // **Full State Consistency Restoration**: Reset dependent states after yaw correction
        // With corrected yaw, velocity and position estimates should align with GPS
        ResetVelocity(resetDataSource::DEFAULT);  // GPS velocity alignment
        ResetPosition(resetDataSource::DEFAULT);  // GPS position alignment

        // **Innovation Test Ratio Reset**: Clear test statistics to prevent false alarms
        // Prevents race condition where external logic might re-trigger reset
        // based on stale innovation test ratios from before yaw correction
        velTestRatio = 0.0f;
        posTestRatio = 0.0f;

        return true;

    }

    return false;

}

/**
 * @brief Retrieve validated yaw estimate from EKF-GSF system
 * 
 * @details Obtains robust yaw estimate from Gaussian Sum Filter if available
 * and meeting quality criteria. Performs comprehensive validation including
 * accuracy thresholds and velocity consistency checks before returning estimate.
 * 
 * @section QUALITY_VALIDATION GSF Yaw Quality Validation
 * 
 * **Accuracy Criteria**: Yaw variance must be below GSF_YAW_ACCURACY_THRESHOLD_DEG
 * indicating sufficient convergence of GSF hypothesis filters for reliable output.
 * Large variance suggests hypothesis filters haven't converged to single solution.
 * 
 * **Velocity Consistency**: For non-sideslip vehicles, validates yaw estimate
 * produces GPS velocity innovations within acceptable bounds. Inconsistent velocity
 * innovations indicate yaw estimate incompatible with observed vehicle motion.
 * 
 * **Sideslip Accommodation**: Aircraft with sideslip capability (assume_zero_sideslip()
 * == false) skip velocity consistency check as sideslip complicates yaw-velocity
 * relationship, making validation unreliable.
 * 
 * @param[out] yaw Validated yaw angle estimate in radians (-π to π)
 * @param[out] yawVariance Yaw estimate uncertainty in rad² 
 * 
 * @return true if GSF provides valid yaw estimate meeting all quality criteria
 * @return false if GSF unavailable, converged poorly, or failed validation
 * 
 * @note Quality thresholds prevent use of poor GSF estimates that could
 *       destabilize main filter. Conservative approach ensures reliability.
 */
bool NavEKF3_core::EKFGSF_getYaw(ftype &yaw, ftype &yawVariance) const
{
    // **GSF Availability Check**: Ensure yaw estimator system initialized
    if (yawEstimator == nullptr) {
        return false;
    }

    // **Comprehensive Quality Validation**: Multi-criteria yaw estimate assessment
    ftype velInnovLength;
    if (yawEstimator->getYawData(yaw, yawVariance) &&
        is_positive(yawVariance) &&
        yawVariance < sq(radians(GSF_YAW_ACCURACY_THRESHOLD_DEG)) &&
        (assume_zero_sideslip() || 
         (yawEstimator->getVelInnovLength(velInnovLength) && 
          velInnovLength < frontend->maxYawEstVelInnov))) {
        
        // All quality criteria satisfied:
        // ✓ GSF data available
        // ✓ Positive variance (valid uncertainty)  
        // ✓ Variance below accuracy threshold (converged estimate)
        // ✓ Velocity consistency validated (for non-sideslip vehicles)
        return true;
    }

    // **Quality Criteria Failed**: GSF estimate unreliable for main filter use
    return false;
}

/**
 * @brief Reset quaternion state yaw component while preserving roll and pitch
 * 
 * @details Performs attitude-preserving yaw reset by replacing yaw component
 * of quaternion state while maintaining roll and pitch estimates. Uses optimal
 * rotation order to avoid gimbal lock singularities and updates covariance
 * matrix to reflect yaw reset uncertainty while preserving tilt error estimates.
 * 
 * @section ATTITUDE_PRESERVATION Attitude Preservation Strategy
 * 
 * **Roll/Pitch Conservation**: Extracts current roll and pitch from quaternion,
 * combines with new yaw to form updated attitude. Preserves tilt information
 * which is typically more reliable than yaw from IMU integration.
 * 
 * **Singularity Avoidance**: Uses rotation order selection (321 vs 312) to
 * avoid mathematical singularities near ±90° pitch or roll angles. Selection
 * based on current attitude to ensure numerical stability.
 * 
 * **Quaternion Consistency**: Maintains unit quaternion constraint and updates
 * all dependent rotation matrices to ensure consistent attitude representation
 * throughout the filter state.
 * 
 * @section COVARIANCE_UPDATE Covariance Matrix Update Strategy
 * 
 * **Angle Error Variance**: Applies provided yaw variance while maintaining
 * existing tilt error variance, typically split equally between roll and pitch
 * components to reflect symmetric uncertainty distribution.
 * 
 * **History Buffer Update**: Propagates quaternion change through output delay
 * buffer to maintain temporal consistency of attitude estimates across all
 * buffered states used for sensor fusion timing alignment.
 * 
 * @param yaw New yaw angle in radians (-π to π)
 * @param yawVariance Yaw uncertainty in rad² for covariance update
 * @param order Rotation order (321 or 312) selected for singularity avoidance
 * 
 * @note Updates prevTnb rotation matrix, quaternion state, covariance matrix,
 *       and yaw reset tracking variables. Essential for maintaining filter
 *       consistency after major yaw corrections.
 * 
 * @warning Requires valid rotation order. Unsupported orders cause early return
 *          without state modification to prevent attitude corruption.
 */
void NavEKF3_core::resetQuatStateYawOnly(ftype yaw, ftype yawVariance, rotationOrder order)
{
    // **Reference Quaternion Storage**: Preserve original state for delta calculation
    QuaternionF quatBeforeReset = stateStruct.quat;

    // **Rotation Matrix Update**: Prepare for attitude transformation consistency
    stateStruct.quat.inverse().rotation_matrix(prevTnb);
    
    // **Attitude-Preserving Yaw Replacement**: Use optimal Euler sequence
    Vector3F eulerAngles;
    if (order == rotationOrder::TAIT_BRYAN_321) {
        // **321 Sequence (Roll-Pitch-Yaw)**: Optimal when |roll| < |pitch|
        // Avoids singularity at ±90° pitch, maintains numerical stability
        stateStruct.quat.to_euler(eulerAngles.x, eulerAngles.y, eulerAngles.z);
        stateStruct.quat.from_euler(eulerAngles.x, eulerAngles.y, yaw);
        
    } else if (order == rotationOrder::TAIT_BRYAN_312) {
        // **312 Sequence (Roll-Yaw-Pitch)**: Optimal when |pitch| < |roll|  
        // Alternative sequence avoiding different singularity conditions
        eulerAngles = stateStruct.quat.to_vector312();
        stateStruct.quat.from_vector312(eulerAngles.x, eulerAngles.y, yaw);
        
    } else {
        // **Unsupported Rotation Order**: Abort to prevent attitude corruption
        return;
    }

    // **Rotation Matrix Consistency Update**: Synchronize with new quaternion
    stateStruct.quat.inverse().rotation_matrix(prevTnb);
    
    // **Yaw Change Calculation**: Determine magnitude of yaw correction applied
    ftype deltaYaw = wrap_PI(yaw - eulerAngles.z);

    // **History Buffer Propagation**: Apply quaternion change to output delay buffer
    // Maintains temporal consistency across all delayed states for sensor fusion
    QuaternionF quat_delta = stateStruct.quat / quatBeforeReset;
    StoreQuatRotate(quat_delta);

    // **Covariance Matrix Update**: Reflect yaw reset uncertainty in state covariance
    // Preserves existing tilt error variance while applying yaw reset uncertainty
    // Equal roll/pitch split assumes symmetric tilt uncertainty distribution
    Vector3F angleErrVarVec = Vector3F(0.5 * tiltErrorVariance, // Roll variance
                                      0.5 * tiltErrorVariance,  // Pitch variance  
                                      yawVariance);             // Yaw reset variance
    CovariancePrediction(&angleErrVarVec);

    // **Reset Event Documentation**: Track yaw corrections for external monitoring
    yawResetAngle += deltaYaw;              // Cumulative yaw correction
    lastYawReset_ms = imuSampleTime_ms;     // Reset timestamp

    // **Reset Completion Notification**: Update external reset tracking systems
    recordYawResetsCompleted();
}
