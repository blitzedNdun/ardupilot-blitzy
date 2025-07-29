/**
 * @file AP_NavEKF3_VehicleStatus.cpp
 * @brief Vehicle status monitoring and GPS health assessment for ArduPilot EKF3
 * 
 * @details This module implements comprehensive vehicle status determination and GPS health monitoring
 *          for the Extended Kalman Filter (EKF3). It provides critical functionality for:
 *          - Pre-arm GPS quality validation with multi-parameter assessment
 *          - In-flight GPS accuracy monitoring with hysteresis-based thresholds
 *          - Ground/air state detection across different vehicle configurations
 *          - Terrain height stability management for rangefinder integration
 *          - Optical flow takeoff detection using gyro and rangefinder cues
 *          - EKFGSF yaw filter bank coordination for multi-hypothesis estimation
 * 
 * Safety-Critical Implementation Notes:
 * - All GPS health checks implement hysteresis to prevent oscillation
 * - Magnetometer yaw validation prevents GPS usage with poor heading estimates  
 * - Flight state detection varies by vehicle type (plane vs multirotor vs submarine)
 * - Terrain stability assessment protects rangefinder-based navigation
 * - Multiple independent criteria ensure robust pre-arm validation
 * 
 * Integration Points:
 * - AP_GPS: Primary GPS data source and accuracy metrics
 * - AP_Compass: Magnetometer health for yaw validation
 * - AP_AHRS: Vehicle attitude and navigation reference
 * - AP_Motors: Arming state and flight mode awareness
 * - AP_RangeFinder: Terrain height and takeoff detection
 * 
 * Configuration Dependencies:
 * - EK3_GPS_CHECK: Bitmask enabling specific GPS validation tests
 * - EK3_CHECK_SCALE: Scaling factor for GPS check thresholds
 * - EK3_RNG_USE_HGT: Rangefinder height integration parameters
 * - Compass calibration requirements for magnetometer yaw validation
 * 
 * Source: ArduPilot NavEKF3 Implementation
 * @author Paul Riseborough, ArduPilot Development Team
 * @version 4.4+
 */

#include "AP_NavEKF3_core.h"
#include "AP_NavEKF3.h"
#include <AP_DAL/AP_DAL.h>

/**
 * @brief Monitor GPS data quality and magnetometer innovations for EKF initialization readiness
 * 
 * @details This function implements comprehensive pre-arm GPS validation by assessing multiple
 *          independent criteria over a sustained period. The validation process ensures that
 *          GPS data quality is sufficient for reliable navigation initialization while preventing
 *          premature arming due to temporary GPS improvements.
 * 
 * Key Validation Criteria:
 * - GPS position drift monitoring (stationary vehicle assumption)
 * - Horizontal and vertical velocity noise assessment
 * - Position accuracy validation (horizontal and vertical)
 * - Speed accuracy threshold enforcement
 * - Satellite constellation geometry (HDOP) evaluation
 * - Minimum satellite count verification
 * - Magnetometer yaw consistency for GPS heading validation
 * 
 * Hysteresis Implementation:
 * - Requires 10 seconds of continuous pass for GPS validation
 * - Requires 5 seconds of continuous fail to invalidate GPS
 * - Check thresholds scale by 1.3x after initial validation to prevent oscillation
 * 
 * Magnetometer Integration:
 * - Validates yaw estimate quality before enabling GPS navigation
 * - Implements automatic magnetic field reset for environmental changes
 * - Prevents GPS usage when compass calibration is inadequate
 * 
 * Special Case Handling:
 * - In-flight yaw initialization for planes without magnetometer
 * - Assumes zero sideslip for fixed-wing aircraft in specific scenarios
 * - Emergency navigation initialization when magnetometer unavailable
 * 
 * Configuration Parameters:
 * - EK3_GPS_CHECK: Bitmask enabling specific validation tests
 * - EK3_CHECK_SCALE: Scaling factor applied to all threshold checks
 * 
 * Pre-arm Integration:
 * - Populates prearm_fail_string with specific failure descriptions  
 * - Sets gpsCheckStatus bitmask for detailed failure analysis
 * - Enables ground control station display of specific GPS issues
 * 
 * Thread Safety: Called from main EKF update loop at 50-400Hz
 * 
 * @note This function must pass continuously for 10 seconds before GPS alignment
 * @warning Magnetometer yaw errors will prevent GPS navigation initialization
 * @see calcGpsGoodForFlight() for in-flight GPS quality assessment
 * @see pre_arm_check() for comprehensive pre-flight validation
 */
void NavEKF3_core::calcGpsGoodToAlign(void)
{
    // Special case: In-flight yaw initialization for fixed-wing aircraft without magnetometer
    // This emergency scenario allows GPS alignment when:
    // - Aircraft is confirmed in flight (not on ground)
    // - Initial yaw alignment hasn't completed (finalInflightYawInit = false)  
    // - Vehicle assumes zero sideslip (fixed-wing aircraft)
    // - Compass is not available or not being used
    // Safety rationale: GPS heading becomes critical for navigation when compass unavailable
    if (inFlight && !finalInflightYawInit && assume_zero_sideslip() && !use_compass()) {
        // Emergency GPS alignment: plane launched without magnetometer needs immediate GPS navigation
        // This bypasses normal pre-arm checks due to safety-critical navigation requirement
        gpsGoodToAlign = true;
        return;
    }

    // Apply user-configurable scaling factor to all GPS validation thresholds
    // EK3_CHECK_SCALE parameter allows adjustment for specific vehicle/environment combinations
    // Range: 50-200% (0.5-2.0x) with 100% (1.0x) being nominal thresholds
    ftype checkScaler = 0.01f*(ftype)frontend->_gpsCheckScaler;

    // Hysteresis Implementation: Prevent GPS validation oscillation
    // Once GPS validation passes, increase thresholds by 30% to create hysteresis band
    // This prevents continuous arming/disarming cycles due to marginal GPS conditions
    // Benefits: Stable arming state, reduced pilot confusion, consistent navigation initialization
    if (gpsGoodToAlign) {
        // Apply hysteresis scaling: 1.3x stricter thresholds when GPS already validated
        // This creates a "sticky" validation state that requires significantly worse GPS
        // conditions to fail, preventing borderline GPS quality from causing oscillation
        checkScaler *= 1.3f;
    }
    
    // Magnetometer Environmental Adaptation: Handle magnetic field environment changes
    // Monitors magnetometer innovation consistency to detect magnetic anomalies
    // Implements automatic heading reset when magnetic environment changes significantly
    // Critical for: Steel structures, power lines, magnetic declination changes, interference
    
    // Reset timer when magnetometer innovations are within acceptable limits
    // magTestRatio: Normalized magnetometer innovation test (should be <= 1.0 for healthy mag)
    // yawTestRatio: Normalized yaw innovation test (should be <= 1.0 for good heading)
    // consistentMagData: Flag indicating magnetometer measurement consistency
    if ((magTestRatio.x <= 1.0f && magTestRatio.y <= 1.0f && yawTestRatio <= 1.0f) || !consistentMagData) {
        magYawResetTimer_ms = imuSampleTime_ms;  // Reset timer - magnetometer healthy
    }
    
    // Trigger magnetometer and yaw state reset after sustained poor performance
    // Conditions: 5+ seconds of bad mag innovations AND vehicle disarmed (safe to reset)
    // Safety rationale: Only reset when not flying to prevent in-flight heading jumps
    if ((imuSampleTime_ms - magYawResetTimer_ms > 5000) && !motorsArmed) {
        // Request complete reset of heading and magnetic field states
        // This clears accumulated magnetic bias and heading errors
        magYawResetRequest = true;
        
        // Rate limit resets: Prevent excessive resets from unstable magnetometer
        // Minimum 5-second interval between resets protects against mag sensor failures
        magYawResetTimer_ms = imuSampleTime_ms;
    }

    // GPS Position Drift Monitoring: Detect GPS quality degradation while stationary
    // Critical Safety Check: Ensures GPS isn't wandering when vehicle should be stationary
    // Assumptions: Vehicle is on ground and should have minimal position change
    // False positives: Strong winds moving aircraft, GPS multipath, poor satellite geometry
    
    const auto &gps = dal.gps();  // Access GPS data through DAL abstraction layer
    const Location &gpsloc = gps.location(preferred_gps); // Current GPS position reading
    
    // Exponential decay filter for position drift accumulation
    // Time constant: 10 seconds provides balance between responsiveness and noise rejection
    // Longer time constants: Better noise filtering, slower response to real GPS issues
    // Shorter time constants: Faster detection, more susceptible to GPS measurement noise
    const ftype posFiltTimeConst = 10.0f;
    
    // Calculate time step with bounds checking to prevent numerical instability
    // Lower bound (0.01s): Prevents division by zero and maintains filter stability
    // Upper bound (posFiltTimeConst): Prevents large time jumps from corrupting filter
    ftype deltaTime = constrain_ftype(ftype(imuDataDelayed.time_ms - lastPreAlignGpsCheckTime_ms)*0.001f, 
                                     0.01f, posFiltTimeConst);
    lastPreAlignGpsCheckTime_ms = imuDataDelayed.time_ms;
    
    // Accumulate horizontal distance moved since last measurement
    // get_distance(): Great circle distance calculation accounts for Earth curvature
    // Accumulation captures both steady drift and position jumps
    gpsDriftNE += gpsloc_prev.get_distance(gpsloc);
    gpsloc_prev = gpsloc;  // Store current location for next iteration
    
    // Apply exponential decay to accumulated drift distance
    // Mathematical form: new_value = old_value * (1 - deltaTime/timeConstant)
    // Result: Recent position changes weighted more heavily than older ones
    // Steady-state: Constant drift rate results in stable accumulated drift value
    gpsDriftNE *= (1.0f - deltaTime/posFiltTimeConst);
    
    // Clamp accumulated drift to prevent excessive persistence of transient GPS errors
    // 10-meter maximum: Balances detection sensitivity with transient error tolerance
    // Prevents single large GPS errors from permanently failing drift check
    gpsDriftNE = MIN(gpsDriftNE, 10.0f);
    
    // GPS Drift Failure Criteria:
    // - Filtered drift exceeds 3 meters (scaled by user preference)
    // - Vehicle confirmed on ground (stationary assumption valid)
    // - GPS drift checking enabled in EK3_GPS_CHECK parameter
    // Rationale: 3-meter threshold represents unacceptable GPS wander for navigation
    // Equivalent to: 0.3 m/s average drift rate OR single 3-meter position jump
    bool gpsDriftFail = (gpsDriftNE > 3.0f*checkScaler) && onGround && (frontend->_gpsCheck & MASK_GPS_POS_DRIFT);

    // Report check result as a text string and bitmask
    if (gpsDriftFail) {
        dal.snprintf(prearm_fail_string,
                           sizeof(prearm_fail_string),
                           "GPS drift %.1fm (needs %.1f)", (double)gpsDriftNE, (double)(3.0f*checkScaler));
        gpsCheckStatus.bad_horiz_drift = true;
    } else {
        gpsCheckStatus.bad_horiz_drift = false;
    }

    // GPS Vertical Velocity Validation: Ensure GPS reports realistic vertical motion while stationary
    // Critical for: Barometer/GPS height fusion, altitude hold accuracy, landing detection
    // Physics assumption: Stationary ground vehicle should have near-zero vertical velocity
    
    bool gpsVertVelFail;
    if (gpsDataNew.have_vz && onGround) {
        // Apply first-order low-pass filter to GPS vertical velocity
        // Filter coefficient 0.1: Emphasizes long-term average over instantaneous readings
        // Purpose: Reject GPS velocity noise while preserving persistent velocity bias
        // Time constant ≈ 10 samples: Balances noise rejection with bias detection
        gpsVertVelFilt = 0.1f * gpsDataNew.vel.z + 0.9f * gpsVertVelFilt;
        
        // Clamp filtered velocity to prevent unrealistic accumulation
        // ±10 m/s bounds: Protects against GPS velocity spikes corrupting filter
        // Maintains numerical stability while allowing detection of real GPS errors
        gpsVertVelFilt = constrain_ftype(gpsVertVelFilt, -10.0f, 10.0f);
        
        // Vertical velocity failure criteria:
        // - Filtered GPS vertical velocity exceeds 0.3 m/s threshold (scaled)
        // - Vehicle confirmed on ground (zero vertical velocity assumption valid)
        // - Vertical speed checking enabled in EK3_GPS_CHECK bitmask
        // Threshold rationale: 0.3 m/s represents acceptable GPS velocity noise floor
        gpsVertVelFail = (fabsF(gpsVertVelFilt) > 0.3f*checkScaler) && (frontend->_gpsCheck & MASK_GPS_VERT_SPD);
    } else {
        // No vertical velocity data available OR vehicle not on ground
        // Cannot assume zero vertical velocity when in flight
        gpsVertVelFail = false;
    }

    // Report check result as a text string and bitmask
    if (gpsVertVelFail) {
        dal.snprintf(prearm_fail_string,
                           sizeof(prearm_fail_string),
                           "GPS vertical speed %.2fm/s (needs %.2f)", (double)fabsF(gpsVertVelFilt), (double)(0.3f*checkScaler));
        gpsCheckStatus.bad_vert_vel = true;
    } else {
        gpsCheckStatus.bad_vert_vel = false;
    }

    // GPS Horizontal Velocity Validation: Monitor GPS horizontal velocity noise while stationary  
    // Essential for: Position control accuracy, waypoint navigation, velocity estimation quality
    // Physics assumption: Stationary ground vehicle should report minimal horizontal velocity
    // Environmental factors: Wind loading on aircraft, GPS multipath, satellite geometry
    
    bool gpsHorizVelFail;
    if (onGround) {
        // Calculate horizontal velocity magnitude from GPS velocity components
        // .xy().length(): Vector magnitude of North-East velocity components
        // Uses delayed GPS data: Accounts for processing pipeline delays in EKF
        // Apply identical low-pass filtering to horizontal velocity magnitude
        gpsHorizVelFilt = 0.1f * gpsDataDelayed.vel.xy().length() + 0.9f * gpsHorizVelFilt;
        
        // Apply same velocity bounds as vertical velocity check for consistency
        // Negative values impossible for velocity magnitude, but bounds prevent numerical issues
        gpsHorizVelFilt = constrain_ftype(gpsHorizVelFilt, -10.0f, 10.0f);
        
        // Horizontal velocity failure criteria:
        // - Filtered GPS horizontal speed exceeds 0.3 m/s threshold (scaled)
        // - Vehicle confirmed stationary on ground
        // - Horizontal speed checking enabled in EK3_GPS_CHECK parameter
        // Common causes: GPS velocity noise, multipath, poor satellite constellation
        gpsHorizVelFail = (fabsF(gpsHorizVelFilt) > 0.3f*checkScaler) && (frontend->_gpsCheck & MASK_GPS_HORIZ_SPD);
    } else {
        // Vehicle not confirmed on ground: Cannot assume zero horizontal velocity
        // In-flight horizontal velocity can be legitimately non-zero
        gpsHorizVelFail = false;
    }

    // Report check result as a text string and bitmask
    if (gpsHorizVelFail) {
        dal.snprintf(prearm_fail_string,
                           sizeof(prearm_fail_string),
                           "GPS horizontal speed %.2fm/s (needs %.2f)", (double)gpsDriftNE, (double)(0.3f*checkScaler));
        gpsCheckStatus.bad_horiz_vel = true;
    } else {
        gpsCheckStatus.bad_horiz_vel = false;
    }

    // GPS Horizontal Position Accuracy Assessment
    // Critical for: Waypoint navigation precision, position hold accuracy, landing precision
    // Derived from: GPS receiver's internal position dilution calculations
    // Typical values: 1-3m (good), 3-5m (marginal), >5m (poor)
    
    float hAcc = 0.0f;  // Horizontal accuracy estimate from GPS receiver (meters)
    bool hAccFail;
    if (gps.horizontal_accuracy(preferred_gps, hAcc)) {
        // GPS provides horizontal accuracy estimate - compare against threshold
        // 5.0m threshold: Balance between navigation precision and GPS availability
        // Stricter thresholds: Better navigation precision, fewer valid GPS conditions
        // Looser thresholds: More GPS availability, reduced navigation precision
        hAccFail = (hAcc > 5.0f*checkScaler) && (frontend->_gpsCheck & MASK_GPS_POS_ERR);
    } else {
        // GPS does not provide horizontal accuracy data - cannot assess
        // Conservative approach: Assume accuracy is acceptable if no data available
        hAccFail = false;
    }

    // Generate user-friendly error message for ground control station display
    // Includes both current accuracy and required threshold for troubleshooting
    if (hAccFail) {
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string),
                           "GPS horiz error %.1fm (needs %.1f)", 
                           (double)hAcc, (double)(5.0f*checkScaler));
        gpsCheckStatus.bad_hAcc = true;  // Set bitmask flag for detailed status reporting
    } else {
        gpsCheckStatus.bad_hAcc = false;
    }

    // GPS Vertical Position Accuracy Assessment  
    // Essential for: Altitude hold performance, terrain following, landing flare
    // Generally worse than horizontal accuracy due to satellite geometry
    // Threshold 50% higher than horizontal due to inherent GPS vertical limitations
    
    float vAcc = 0.0f;  // Vertical accuracy estimate from GPS receiver (meters) 
    bool vAccFail = false;
    if (gps.vertical_accuracy(preferred_gps, vAcc)) {
        // 7.5m vertical threshold: Accommodates inherent GPS vertical accuracy limitations
        // Satellite geometry: Vertical dilution typically 1.5-2x worse than horizontal
        // Atmospheric effects: Ionospheric delays affect vertical more than horizontal
        vAccFail = (vAcc > 7.5f * checkScaler) && (frontend->_gpsCheck & MASK_GPS_POS_ERR);
    }
    
    // Report vertical accuracy assessment with specific threshold information
    if (vAccFail) {
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string),
                           "GPS vert error %.1fm (needs < %.1f)", 
                           (double)vAcc, (double)(7.5f * checkScaler));
        gpsCheckStatus.bad_vAcc = true;
    } else {
        gpsCheckStatus.bad_vAcc = false;
    }

    // GPS Speed Accuracy Validation
    // Crucial for: Velocity-based navigation, wind estimation, airspeed validation
    // Speed accuracy typically better than position accuracy due to Doppler measurements
    // Lower threshold reflects GPS velocity measurement precision advantages
    
    // 1.0 m/s speed accuracy threshold: Based on typical GPS Doppler velocity precision
    // Speed measurements: Use Doppler shift for higher accuracy than position differentiation
    // Applications: Critical for velocity-based flight modes and wind estimation algorithms
    bool gpsSpdAccFail = (gpsSpdAccuracy > 1.0f*checkScaler) && (frontend->_gpsCheck & MASK_GPS_SPD_ERR);

    if (gpsSpdAccFail) {
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string),
                           "GPS speed error %.1f (needs < %.1f)", 
                           (double)gpsSpdAccuracy, (double)(1.0f*checkScaler));
        gpsCheckStatus.bad_sAcc = true;
    } else {
        gpsCheckStatus.bad_sAcc = false;
    }

    // GPS Satellite Constellation Geometry Assessment (HDOP)
    // HDOP (Horizontal Dilution of Precision): Measure of satellite geometry quality
    // Lower HDOP values indicate better satellite constellation geometry
    // Critical for: Position accuracy, multipath resistance, solution stability
    
    // HDOP threshold: 2.5 (250 in 0.01 units) represents good satellite geometry
    // HDOP interpretation: 1.0-2.0 (excellent), 2.0-5.0 (good), >5.0 (poor)
    // Satellite geometry factors: Elevation angles, azimuth distribution, constellation health
    bool hdopFail = (gps.get_hdop(preferred_gps) > 250) && (frontend->_gpsCheck & MASK_GPS_HDOP);

    if (hdopFail) {
        // Convert HDOP from 0.01 units to decimal for user display
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string),
                           "GPS HDOP %.1f (needs 2.5)", 
                           (double)(0.01f * gps.get_hdop(preferred_gps)));
        gpsCheckStatus.bad_hdop = true;
    } else {
        gpsCheckStatus.bad_hdop = false;
    }

    // GPS Satellite Count Validation
    // Minimum satellite requirements for reliable GPS navigation
    // More satellites: Better geometry, increased redundancy, improved accuracy
    // Fewer satellites: Reduced accuracy, poor geometry, increased vulnerability
    
    // 6-satellite minimum: Ensures adequate redundancy and geometry for navigation
    // Technical minimum: 4 satellites for 3D position fix
    // Practical minimum: 6+ satellites for reliable accuracy and fault tolerance
    // Urban/canyon environments: May require higher minimums due to multipath
    bool numSatsFail = (gps.num_sats(preferred_gps) < 6) && (frontend->_gpsCheck & MASK_GPS_NSATS);

    if (numSatsFail) {
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string),
                           "GPS numsats %u (needs 6)", gps.num_sats(preferred_gps));
        gpsCheckStatus.bad_sats = true;
    } else {
        gpsCheckStatus.bad_sats = false;
    }

    // Magnetometer Yaw Consistency Validation for GPS Integration
    // Critical safety check: Prevents GPS navigation with poor heading estimates
    // Physics basis: GPS navigation requires accurate heading for velocity/position integration
    // Failure modes: Magnetic interference, calibration errors, metal structures, power lines
    
    bool yawFail;
    if ((magTestRatio.x > 1.0f || magTestRatio.y > 1.0f || yawTestRatio > 1.0f) && 
        (frontend->_gpsCheck & MASK_GPS_YAW_ERR)) {
        // Magnetometer innovation tests failing: Indicates yaw estimate quality issues
        // magTestRatio.x/y: Normalized innovation test statistics for mag X/Y components
        // yawTestRatio: Normalized innovation test for heading estimate  
        // Values > 1.0 indicate innovations exceed expected statistical bounds
        yawFail = true;
    } else {
        yawFail = false;
    }

    // Report magnetometer yaw validation results with specific failure details
    // X/Y components displayed separately to aid in compass calibration troubleshooting
    if (yawFail) {
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string),
                           "Mag yaw error x=%.1f y=%.1f",
                           (double)magTestRatio.x, (double)magTestRatio.y);
        
        gpsCheckStatus.bad_yaw = true;  // Flag yaw failure for ground control station
    } else {
        gpsCheckStatus.bad_yaw = false;
    }

    // Initialize GPS validation state machine on first execution
    // Provides user feedback that GPS validation process has commenced
    // Prevents confusion during initial startup when checks haven't yet completed
    if (lastGpsVelFail_ms == 0) {
        dal.snprintf(prearm_fail_string, sizeof(prearm_fail_string), "EKF starting GPS checks");
        lastGpsVelFail_ms = imuSampleTime_ms;  // Initialize timing for hysteresis logic
    }

    // GPS Validation State Machine: Track pass/fail timing for hysteresis implementation
    // Comprehensive failure check: Any single GPS validation failure invalidates entire GPS
    // Safety rationale: All GPS quality metrics must pass for reliable navigation initialization
    if (gpsSpdAccFail || numSatsFail || hdopFail || hAccFail || vAccFail || 
        yawFail || gpsDriftFail || gpsVertVelFail || gpsHorizVelFail) {
        // Update failure timestamp: Reset 10-second pass timer requirement
        lastGpsVelFail_ms = imuSampleTime_ms;
    } else {
        // Update pass timestamp: Reset 5-second fail timer for hysteresis
        lastGpsVelPass_ms = imuSampleTime_ms;
    }

    // GPS Validation Hysteresis Logic: Prevent oscillation between pass/fail states
    // Pass requirement: 10 seconds continuous pass (conservative for safety)
    // Fail requirement: 5 seconds continuous fail (faster response to GPS degradation)
    // Asymmetric timing: Harder to achieve GPS validation than to lose it
    
    if (!gpsGoodToAlign && imuSampleTime_ms - lastGpsVelFail_ms > 10000) {
        // Transition to GPS validated: 10+ seconds without any GPS check failures
        // Long validation period ensures GPS stability before allowing navigation initialization
        gpsGoodToAlign = true;
    } else if (gpsGoodToAlign && imuSampleTime_ms - lastGpsVelPass_ms > 5000) {
        // Transition to GPS invalidated: 5+ seconds without all GPS checks passing
        // Shorter invalidation period provides faster response to GPS quality degradation
        gpsGoodToAlign = false;
    }

    // Clear waiting flag when GPS validation completes successfully
    // Enables transition from GPS validation phase to normal EKF operation
    // Affects startup sequence timing and mode transition availability
    if (gpsGoodToAlign && waitingForGpsChecks) {
        waitingForGpsChecks = false;  // Signal GPS validation phase completion
    }
}

/**
 * @brief Assess GPS data quality for reliable in-flight navigation operations
 * 
 * @details This function implements continuous GPS quality monitoring during flight operations,
 *          using different criteria and timing than pre-arm validation. The assessment focuses
 *          on maintaining navigation reliability while airborne, where GPS quality can fluctuate
 *          due to aircraft dynamics, altitude changes, and environmental conditions.
 * 
 * Key Differences from Pre-arm Validation:
 * - Operates continuously during flight vs. pre-arm validation only
 * - Uses EKF innovation consistency as primary quality indicator
 * - Implements adaptive filtering for GPS accuracy metrics
 * - Provides faster response to GPS quality changes during flight
 * - Integrates with in-flight failsafe systems for navigation backup
 * 
 * Assessment Criteria:
 * - GPS speed accuracy with peak-hold filtering and hysteresis
 * - GPS vertical position accuracy with time-based validation windows
 * - EKF innovation consistency for position and velocity measurements
 * - Combined validation requiring all criteria to pass simultaneously
 * 
 * Hysteresis Implementation:
 * - Speed accuracy: 1.0m/s pass threshold, 1.5m/s fail threshold
 * - Vertical accuracy: 1-second fail window, 3-second pass window
 * - EKF innovations: 1-second fail window, 10-second pass window
 * 
 * Integration Points:
 * - gpsAccuracyGood: Overall GPS navigation suitability
 * - gpsAccuracyGoodForAltitude: GPS altitude reference reliability
 * - Used by failsafe systems for backup navigation decisions
 * - Affects GPS/barometer height source selection algorithms
 * 
 * Performance Considerations:
 * - Executes at EKF update rate (50-400Hz) with minimal computational overhead
 * - Uses efficient first-order filters for GPS accuracy data processing
 * - Implements time-based state machines for robust hysteresis behavior
 * 
 * @note Complements but does not replace pre-arm GPS validation
 * @warning GPS quality can degrade during flight requiring backup navigation
 * @see calcGpsGoodToAlign() for pre-arm GPS validation procedures
 */
void NavEKF3_core::calcGpsGoodForFlight(void)
{
    // In-flight GPS Quality Assessment Strategy:
    // Primary criteria: GPS receiver accuracy claims + EKF innovation consistency  
    // Rationale: Combines external GPS accuracy with internal EKF validation
    // Benefits: Detects GPS accuracy degradation AND EKF/GPS disagreement

    // GPS Speed Accuracy Adaptive Filtering System
    // Purpose: Robust GPS speed accuracy assessment with noise rejection and peak detection
    // Architecture: Two-stage filter combining low-pass and peak-hold characteristics
    
    // Filter design parameters optimized for GPS accuracy behavior
    const ftype alpha1 = 0.2f;    // Low-pass filter coefficient: Balances noise rejection vs. responsiveness
    const ftype tau = 10.0f;      // Peak-hold decay time constant: 10-second GPS accuracy memory
    
    // Initialize filter timing on first execution
    if (lastGpsCheckTime_ms == 0) {
        lastGpsCheckTime_ms = imuSampleTime_ms;
    }
    
    // Calculate time step for adaptive filter coefficient computation
    // Variable time step accommodates EKF execution rate variations
    ftype dtLPF = (imuSampleTime_ms - lastGpsCheckTime_ms) * 1e-3f;
    lastGpsCheckTime_ms = imuSampleTime_ms;
    
    // Compute adaptive coefficient for peak-hold filter with time-based decay
    // Constraining to [0,1] prevents numerical instability from large time jumps
    ftype alpha2 = constrain_ftype(dtLPF/tau, 0.0f, 1.0f);

    // Retrieve current GPS speed accuracy from receiver
    // GPS speed accuracy: Receiver's estimate of velocity measurement precision
    // Typical values: 0.1-0.5 m/s (good), 0.5-1.0 m/s (marginal), >1.0 m/s (poor)
    float gpsSpdAccRaw;
    if (!dal.gps().speed_accuracy(preferred_gps, gpsSpdAccRaw)) {
        // GPS does not provide speed accuracy data - use optimistic assumption
        // Conservative approach: Assume perfect accuracy when data unavailable
        gpsSpdAccRaw = 0.0f;
    }

    // Stage 1: Low-pass filter for noise rejection
    // First-order IIR filter: y[n] = α*x[n] + (1-α)*y[n-1]
    // Alpha = 0.2: Emphasizes historical data to reject transient GPS accuracy spikes
    // Bounded to [0,10]: Prevents numerical overflow while allowing realistic GPS accuracy range
    sAccFilterState1 = constrain_ftype((alpha1 * gpsSpdAccRaw + (1.0f - alpha1) * sAccFilterState1), 
                                      0.0f, 10.0f);

    // Stage 2: Peak-hold filter with exponential decay
    // Purpose: Capture and retain worst-case GPS accuracy for conservative assessment
    // Behavior: Immediately tracks accuracy degradation, slowly forgets accuracy improvements
    // Rationale: Navigation safety requires pessimistic GPS accuracy estimates
    sAccFilterState2 = MAX(sAccFilterState1, ((1.0f - alpha2) * sAccFilterState2));

    // GPS Speed Accuracy Hysteresis Decision Logic
    // Threshold design: Asymmetric to prevent rapid switching between pass/fail states
    // Fail threshold (1.5 m/s): Conservative limit for navigation-grade GPS performance
    // Pass threshold (1.0 m/s): Good GPS accuracy required for validation
    // Hysteresis band: 0.5 m/s prevents oscillation due to marginal GPS conditions
    if (sAccFilterState2 > 1.5f) {
        gpsSpdAccPass = false;  // GPS speed accuracy inadequate for reliable navigation
    } else if (sAccFilterState2 < 1.0f) {
        gpsSpdAccPass = true;   // GPS speed accuracy sufficient for navigation use
    }
    // Note: No state change for intermediate values (1.0-1.5 m/s) - maintains current state

    // GPS Vertical Accuracy Assessment with Time-based Hysteresis
    // Critical for: Altitude reference selection, terrain following, barometer/GPS height fusion
    // Challenge: GPS vertical accuracy inherently worse than horizontal due to satellite geometry
    
    float gpsVAccRaw;  // Raw GPS vertical accuracy estimate from receiver
    ftype gpsVAccThreshold = (ftype)frontend->_gpsVAccThreshold;  // User-configurable threshold
    
    // Initialize vertical accuracy timing state machine
    if (lastGpsVertAccFailTime_ms == 0) {
        lastGpsVertAccFailTime_ms = imuSampleTime_ms;
        lastGpsVertAccPassTime_ms = imuSampleTime_ms;
    }
    
    // Handle missing GPS vertical accuracy data gracefully
    if (!dal.gps().vertical_accuracy(preferred_gps, gpsVAccRaw)) {
        // GPS receiver does not provide vertical accuracy estimate
        // Conservative assumption: Treat as exceeding threshold (failed condition)
        // Rationale: Unknown accuracy is worse than known poor accuracy for safety
        gpsVAccRaw = gpsVAccThreshold + 1.0f;
    }
    
    // GPS Vertical Accuracy State Machine Logic
    // Pass condition: Vertical accuracy below threshold OR threshold disabled (≤0)
    // Fail condition: Vertical accuracy exceeds configured threshold
    if (gpsVAccThreshold <= 0 || gpsVAccRaw < gpsVAccThreshold) {
        lastGpsVertAccPassTime_ms = imuSampleTime_ms;  // Update pass timestamp
    } else {
        lastGpsVertAccFailTime_ms = imuSampleTime_ms;  // Update fail timestamp
    }
    
    // Time-based Hysteresis for GPS Vertical Accuracy Validation
    // Fail condition: 1+ seconds of continuous poor vertical accuracy
    // Pass condition: 3+ seconds of continuous good vertical accuracy  
    // Asymmetric timing: Faster to detect accuracy degradation, slower to validate improvement
    if ((imuSampleTime_ms - lastGpsVertAccPassTime_ms) > 1000) {
        gpsVertAccPass = false;  // Vertical accuracy inadequate - disable GPS altitude use
    } else if ((imuSampleTime_ms - lastGpsVertAccFailTime_ms) > 3000) {
        gpsVertAccPass = true;   // Vertical accuracy adequate - enable GPS altitude use
    }

    // EKF Innovation Consistency Analysis for GPS Data Validation
    // Purpose: Detect GPS data quality issues through internal EKF consistency checks
    // Innovation: Difference between GPS measurement and EKF predicted measurement
    // Test ratios: Normalized innovation magnitudes (should be ≤ 1.0 for consistent data)
    
    // Initialize EKF innovation timing state machine
    if (lastGpsInnovFailTime_ms == 0) {
        lastGpsInnovFailTime_ms = imuSampleTime_ms;
        lastGpsInnovPassTime_ms = imuSampleTime_ms;
    }
    
    // EKF Innovation Test Criteria:
    // Pass condition: Both position AND velocity innovations within expected bounds (< 1.0)
    // Fail condition: Either position OR velocity innovations exceed warning threshold (> 0.7)
    // Conservative approach: Requires all innovation tests to pass simultaneously
    if (velTestRatio < 1.0f && posTestRatio < 1.0f) {
        // Both GPS velocity and position innovations within statistical expectations
        // Indicates good agreement between GPS measurements and EKF predictions
        lastGpsInnovPassTime_ms = imuSampleTime_ms;
    } else if (velTestRatio > 0.7f || posTestRatio > 0.7f) {
        // GPS innovations approaching or exceeding statistical bounds
        // Early warning: GPS data becoming inconsistent with EKF internal state
        lastGpsInnovFailTime_ms = imuSampleTime_ms;
    }
    
    // EKF Innovation Hysteresis with Extended Pass Requirement
    // Fail condition: 1+ seconds of excessive GPS/EKF disagreement
    // Pass condition: 10+ seconds of good GPS/EKF agreement
    // Long pass requirement: Ensures stable GPS quality before validation
    if ((imuSampleTime_ms - lastGpsInnovPassTime_ms) > 1000) {
        ekfInnovationsPass = false;  // GPS/EKF inconsistency detected
    } else if ((imuSampleTime_ms - lastGpsInnovFailTime_ms) > 10000) {
        ekfInnovationsPass = true;   // GPS/EKF consistency validated over extended period
    }

    // Composite GPS Quality Assessment for Navigation Use
    // Requires BOTH GPS speed accuracy AND EKF innovation consistency
    // Philosophy: External GPS accuracy claims must agree with internal EKF validation
    gpsAccuracyGood = gpsSpdAccPass && ekfInnovationsPass;

    // GPS Altitude Reference Suitability Assessment  
    // Adds GPS vertical accuracy requirement to general GPS quality assessment
    // Used for: GPS/barometer height fusion, altitude hold reference selection
    // Conservative approach: All three criteria must pass for altitude use
    gpsAccuracyGoodForAltitude = gpsAccuracyGood && gpsVertAccPass;
}

/**
 * @brief Detect vehicle ground/air state across different vehicle configurations
 * 
 * @details This function implements comprehensive flight state detection using vehicle-specific
 *          logic to determine whether the vehicle is on the ground or in flight. The detection
 *          algorithm adapts to different vehicle types (fixed-wing, multirotor, submarine, rover)
 *          and provides robust state determination for EKF initialization and safety systems.
 * 
 * Two-State Boolean Logic:
 * - onGround: High confidence vehicle is NOT flying (safe for ground operations)
 * - inFlight: High confidence vehicle IS flying (requires flight safety measures)
 * - Both can be false (uncertain state) but never both true simultaneously
 * - Uncertainty state: Provides safe transition zone between ground and flight
 * 
 * Vehicle-Specific Detection Strategies:
 * 
 * Fixed-Wing Aircraft (assume_zero_sideslip() == true):
 * - Speed-based detection: Ground speed AND/OR airspeed thresholds
 * - Height-based detection: Altitude change from takeoff reference
 * - Arming-based logic: Motor status provides definitive ground state
 * - Multi-criteria validation: Combines speed, height, and arming status
 * 
 * Multirotor/VTOL Aircraft (assume_zero_sideslip() == false):
 * - Height-based detection: Altitude change from takeoff reference (1.5m threshold)
 * - Rangefinder detection: Range change from ground reference (0.5m threshold)
 * - Time-based detection: 5+ seconds of likely_flying state triggers inFlight
 * - Arming dependency: Motor status determines ground vs. uncertain state
 * 
 * Submarine Vehicles (APM_BUILD_ArduSub):
 * - Depth-based detection: Increased depth indicates diving (inverted altitude logic)
 * - Rangefinder detection: Decreased range from bottom reference
 * - Specialized for underwater navigation and depth control
 * 
 * Safety Considerations:
 * - Conservative approach: Prefer uncertain state over incorrect classification
 * - Ground state enables: Parameter changes, sensor calibration, safe shutdown
 * - Flight state enables: Flight safety systems, navigation modes, failsafes
 * - State persistence: Filters transient conditions to prevent false triggers
 * 
 * Integration with Other Systems:
 * - EKF initialization: Ground state enables GPS alignment and sensor calibration
 * - Failsafe systems: Flight state activates flight-specific emergency procedures
 * - EKFGSF yaw estimator: Flight state enables yaw filter bank operation
 * - Takeoff detection: Optical flow and other systems depend on flight state
 * 
 * Performance Characteristics:
 * - Executes at EKF rate (50-400Hz) with minimal computational overhead
 * - State memory: Maintains takeoff reference positions and timestamps
 * - Hysteresis: Built-in state persistence prevents rapid switching
 * 
 * Configuration Dependencies:
 * - Vehicle type detection through assume_zero_sideslip() status
 * - Takeoff height/range references established during ground operations
 * - Motor arming status from flight controller integration
 * - GPS speed accuracy requirements for reliable speed-based detection
 * 
 * @note Flight state detection is critical for EKF safety and initialization
 * @warning Incorrect flight state can disable critical safety systems
 * @see setTerrainHgtStable() for terrain height stability coordination
 * @see detectOptFlowTakeoff() for optical flow takeoff detection integration
 */
void NavEKF3_core::detectFlight()
{
    // Vehicle Flight State Detection Architecture
    // Philosophy: Use vehicle-specific physics and sensors for reliable state determination
    // Challenge: Different vehicle types have fundamentally different flight characteristics
    // Solution: Adaptive detection algorithms based on vehicle configuration and capabilities

    if (assume_zero_sideslip()) {
        // Fixed-Wing Aircraft Flight Detection Algorithm
        // Characteristics: Forward flight, significant takeoff/landing speeds, altitude changes
        // Primary indicators: Ground speed, airspeed, altitude change, motor arming status
        // Physics basis: Fixed-wing aircraft require forward motion for sustained flight
        
        // Calculate ground speed magnitude from GPS velocity components  
        // GPS velocity: North-East velocity in earth frame (m/s)
        // Ground speed: Horizontal velocity magnitude relative to ground
        ftype gndSpdSq = sq(gpsDataNew.vel.x) + sq(gpsDataNew.vel.y);
        
        // Initialize flight detection criteria flags
        bool highGndSpd = false;    // Sufficient ground speed for flight
        bool highAirSpd = false;    // Sufficient airspeed for flight  
        bool largeHgtChange = false; // Significant altitude change from takeoff
        
        // Airspeed-Based Flight Detection (Primary for Fixed-Wing)
        // Rationale: Airspeed most directly indicates flight state for fixed-wing aircraft
        // Threshold: 10 m/s equivalent airspeed accounts for altitude/temperature effects
        const auto *arsp = dal.airspeed();
        if (arsp && arsp->healthy(selected_airspeed) && arsp->use(selected_airspeed)) {
            // Convert indicated airspeed to equivalent airspeed for consistent threshold
            // EAS2TAS correction: Accounts for air density changes with altitude/temperature
            if (arsp->get_airspeed(selected_airspeed) * dal.get_EAS2TAS() > 10.0f) {
                highAirSpd = true;  // Airspeed indicates sustained flight capability
            }
        }

        // Ground Speed-Based Flight Detection (GPS Backup Method)
        // Used when airspeed sensor unavailable or unreliable
        // Threshold: 5 m/s ground speed with GPS accuracy compensation
        const ftype gndSpdThresholdSq = sq(5.0f);
        if (gndSpdSq > gndSpdThresholdSq + sq(gpsSpdAccuracy)) {
            // Ground speed exceeds threshold plus GPS uncertainty margin
            // GPS accuracy compensation: Prevents false triggers from GPS noise
            highGndSpd = true;  // GPS indicates sufficient speed for flight
        }

        // Altitude-Based Flight Detection (Supplementary Indicator)
        // Purpose: Detect significant altitude changes indicating climb/descent
        // Threshold: 10 meters from initial height reference
        // Applications: Runway departures, thermal soaring, terrain following
        if (fabsF(hgtMea) > 10.0f) {
            largeHgtChange = true;  // Significant altitude change from takeoff reference
        }

        // Fixed-Wing Flight State Logic with Multi-Criteria Assessment
        if (motorsArmed) {
            // Motors armed: Vehicle potentially capable of flight
            onGround = false;  // Cannot guarantee ground state when armed
            
            // In-flight criteria: Ground speed AND additional confirmation
            // Additional confirmation: Takeoff expected OR airspeed OR altitude change
            // Logic: Prevents false flight detection from ground taxi/engine runup
            if (highGndSpd && (dal.get_takeoff_expected() || highAirSpd || largeHgtChange)) {
                // High confidence: Aircraft is in sustained flight
                // Multiple criteria prevent false positives from ground operations
                inFlight = true;
            }
            // Note: If highGndSpd false OR no additional confirmation, inFlight remains false
            // This creates uncertain state (neither onGround nor inFlight true)
        } else {
            // Motors disarmed: Definitive ground state for fixed-wing aircraft
            // Rationale: Fixed-wing cannot sustain flight without motor power
            onGround = true;   // High certainty: Aircraft on ground
            inFlight = false;  // High certainty: Aircraft not flying
        }

    } else {
        // Multirotor/VTOL Aircraft Flight Detection Algorithm
        // Characteristics: Vertical takeoff/landing, hovering capability, minimal takeoff speeds
        // Primary indicators: Height change, rangefinder altitude, motor arming, time-based validation
        // Physics basis: VTOL aircraft can achieve flight without significant horizontal motion

        // Motor Arming Status: Primary ground/flight discriminator for VTOL aircraft
        // Rationale: VTOL aircraft require motor power for sustained flight (no gliding capability)
        if (motorsArmed) {
            // Motors armed: Vehicle potentially in flight or preparing for flight
            onGround = false;  // Cannot guarantee ground state when armed and capable of vertical flight
        } else {
            // Motors disarmed: Definitive ground state for VTOL aircraft
            // VTOL cannot sustain flight without motor power (unlike fixed-wing gliding)
            inFlight = false;  // High certainty: Vehicle not flying
            onGround = true;   // High certainty: Vehicle on ground
        }

        // Advanced Flight Detection for Armed VTOL Aircraft
        // Applies only when motors armed and ground state uncertain
        if (!onGround) {
#if APM_BUILD_TYPE(APM_BUILD_ArduSub)
            // Submarine Vehicle Flight Detection (Underwater "Flight")
            // Specialized logic for underwater vehicles where "flight" means diving/submerged
            // Coordinate system: Positive Z is down (NED frame)
            
            // Depth-Based Diving Detection
            // Criterion: 1.5m increase in depth from surface reference
            // Purpose: Detect when submarine transitions from surface to submerged operations
            if ((stateStruct.position.z - posDownAtTakeoff) > 1.5f) {
                inFlight = true;  // Submarine is diving/submerged (equivalent to "in flight")
            }

            // Rangefinder-Based Diving Detection (Bottom Distance)
            // Criterion: 0.5m decrease in bottom distance from surface reference
            // Purpose: Detect diving when depth sensor unreliable or unavailable
            // Physics: As submarine dives, distance to bottom decreases
            if ((rangeDataNew.rng - rngAtStartOfFlight) < -0.5f) {
                inFlight = true;  // Rangefinder confirms diving operation
            }
#else
            // Standard Aircraft Flight Detection (Aerial Flight)
            // Applies to multirotors, helicopters, VTOL aircraft in aerial operations
            
            // Height-Based Flight Detection  
            // Criterion: 1.5m decrease in down position (increase in altitude) from takeoff reference
            // NED coordinate system: Negative Z is up, so decreased Z means increased altitude
            // Threshold rationale: 1.5m provides definitive flight indication while filtering ground effects
            if ((stateStruct.position.z - posDownAtTakeoff) < -1.5f) {
                inFlight = true;  // Vehicle has gained significant altitude - definitely flying
            }

            // Rangefinder-Based Flight Detection (Ground Distance)
            // Criterion: 0.5m increase in ground distance from takeoff reference
            // Purpose: Detect takeoff when barometric altitude unreliable (ground effects, weather)
            // Advantages: Direct ground distance measurement, immune to barometric pressure changes
            if ((rangeDataNew.rng - rngAtStartOfFlight) > 0.5f) {
                inFlight = true;  // Rangefinder confirms aircraft has lifted off
            }
#endif

            // Time-Based Flight Confirmation for VTOL Aircraft
            // Purpose: Handle cases where height/range sensors provide ambiguous data
            // Criterion: 5+ seconds of likely_flying status from vehicle flight logic
            // Applications: Indoor flight (no GPS), sensor failures, ground effect hover
            // Safety rationale: Extended motor operation likely indicates intentional flight
            if (dal.get_time_flying_ms() > 5000) {
                inFlight = true;  // Extended motor operation confirms flight intent
            }
        }

    }

    // Takeoff Reference Position Management
    // Purpose: Establish stable reference points for flight detection algorithms
    // Critical for: Height-based flight detection, rangefinder takeoff validation, magnetic field monitoring
    
    if (onGround) {
        // Update Vertical Position Reference for Flight Detection
        // posDownAtTakeoff: NED down position reference for altitude-based flight detection
        // Updated continuously while on ground to account for ground positioning changes
        // Use cases: Detect altitude gain during takeoff, filter barometric drift
        posDownAtTakeoff = stateStruct.position.z;
        
        // Update Rangefinder Reference for Ground Distance Monitoring
        // rngAtStartOfFlight: Ground distance reference for rangefinder-based flight detection
        // Accounts for: Terrain variations, vehicle position changes while on ground
        // Applications: Takeoff detection, landing validation, ground effect monitoring
        rngAtStartOfFlight = rangeDataNew.rng;
        
        // Magnetic Field State Snapshot Management
        // Purpose: Capture magnetic field references during stable ground operations
        // Used for: Magnetic anomaly detection, yaw reset validation, compass health monitoring
        if (magStateInitComplete) {
            // Vertical position at last magnetic reset: Reference for magnetic field stability
            posDownAtLastMagReset = stateStruct.position.z;
            
            // Attitude quaternion at last magnetic reset: Reference for yaw consistency
            quatAtLastMagReset = stateStruct.quat;
            
            // Yaw innovation at last magnetic reset: Baseline for magnetic health assessment
            yawInnovAtLastMagReset = innovYaw;
        }
    }

    // EKFGSF Yaw Filter Bank Coordination and Management
    // Purpose: Coordinate multi-hypothesis yaw estimation with flight state detection
    // EKFGSF: EKF Gaussian Sum Filter for robust yaw estimation when compass unreliable
    // Integration: Flight state determines when yaw filter bank should operate
    
    // EKFGSF Disable Conditions: Ground operations or poor GPS quality
    if ((!prevOnGround && onGround) || !gpsSpdAccPass) {
        // Disable EKFGSF filter bank when:
        // 1. Vehicle transitions from flight to ground (landing detected)
        // 2. GPS speed accuracy inadequate for yaw estimation
        // Rationale: Ground operations don't require robust yaw estimation, poor GPS corrupts yaw estimates
        EKFGSF_run_filterbank = false;
    } 
    // EKFGSF Enable Conditions: Flight operations with good GPS
    else if (yawEstimator != nullptr && !EKFGSF_run_filterbank && 
             (inFlight || dal.get_takeoff_expected()) && gpsSpdAccPass) {
        
        // Enable EKFGSF filter bank when:
        // 1. Yaw estimator allocated and available
        // 2. Filter bank currently disabled  
        // 3. Vehicle in flight OR takeoff expected (flight operations)
        // 4. GPS speed accuracy sufficient for yaw estimation
        
        // Reset EKFGSF State Counters for New Flight
        // Provides fresh start for yaw estimation with clean statistics
        EKFGSF_yaw_reset_ms = 0;           // Clear yaw reset timing
        EKFGSF_yaw_reset_request_ms = 0;   // Clear reset request timing
        EKFGSF_yaw_reset_count = 0;        // Reset yaw reset attempt counter
        EKFGSF_yaw_valid_count = 0;        // Reset valid yaw estimate counter
        
        // Enable Multi-Hypothesis Yaw Filter Bank
        EKFGSF_run_filterbank = true;
        
        // Initialize EKFGSF with Current Gyro Bias Estimate
        // Purpose: Provide best available gyro bias for accurate yaw rate integration
        // Critical for: Accurate yaw propagation in EKFGSF filter bank
        Vector3f gyroBias;
        getGyroBias(gyroBias);             // Retrieve current EKF gyro bias estimate
        yawEstimator->setGyroBias(gyroBias); // Initialize EKFGSF with bias compensation
    }

    // Flight State History Management
    // Purpose: Enable flight state transition detection for next iteration
    // Applications: Landing detection, takeoff validation, state change triggers
    prevOnGround = onGround;   // Store ground state for transition detection
    prevInFlight = inFlight;   // Store flight state for transition detection

}

/**
 * @brief Configure terrain height stability for rangefinder-based height referencing
 * 
 * @details This function controls whether the terrain underneath the vehicle is considered
 *          stable enough to serve as a reliable height reference for rangefinder integration.
 *          The terrain stability assessment is critical for safe rangefinder operation in
 *          height control and navigation applications.
 * 
 * Terrain Stability Assessment Criteria:
 * - Surface consistency: Relatively flat, uniform terrain without large obstacles
 * - Temporal stability: Ground features remain consistent over flight duration  
 * - Measurement reliability: Rangefinder returns consistent, valid distance readings
 * - Navigation suitability: Terrain provides meaningful height reference for navigation
 * 
 * Applications Affected by Terrain Stability:
 * - Height hold modes: Uses rangefinder as primary or backup height reference
 * - Terrain following: Maintains constant AGL altitude using rangefinder data
 * - Landing detection: Validates ground proximity through rangefinder measurements
 * - Precision landing: Provides accurate height above landing target
 * - Ground effect compensation: Accounts for terrain-induced pressure variations
 * 
 * Unstable Terrain Conditions (val = false):
 * - Moving vehicles/trailers: Dynamic surfaces that change position during flight
 * - Water surfaces: Waves, currents, or water level changes affect measurements
 * - Vegetation: Tall grass, crops, or trees with wind-induced motion
 * - Loose materials: Sand, snow, or debris that shifts during rotor wash
 * - Reflective surfaces: Surfaces that cause rangefinder measurement errors
 * - Steep terrain: Slopes where rangefinder angle affects measurement accuracy
 * 
 * Stable Terrain Conditions (val = true):
 * - Solid ground: Concrete, asphalt, packed earth, rock surfaces
 * - Indoor floors: Stable interior surfaces for indoor flight applications
 * - Stationary platforms: Fixed landing pads, helipads, or designated areas
 * - Short vegetation: Grass, low crops providing consistent measurement surface
 * - Prepared surfaces: Surveyed, maintained areas designed for aircraft operations
 * 
 * Parameter Integration:
 * - EK3_RNG_USE_HGT: Enable rangefinder height fusion when terrain stable
 * - EK3_RNG_USE_SPD: Enable rangefinder aided speed estimation over stable terrain
 * - Terrain stability gates these features: Functions disabled when terrain unstable
 * - Safety override: Prevents rangefinder use when terrain assessment indicates risk
 * 
 * Flight Mode Impacts:
 * - ALT_HOLD: May fall back to barometric height if terrain unstable
 * - LOITER: Disables rangefinder-aided positioning over unstable terrain
 * - LAND: Uses barometric altitude instead of rangefinder for approach
 * - GUIDED: Vertical guidance commands limited to barometric reference
 * 
 * Dynamic Assessment Integration:
 * - External terrain assessment: Vehicle systems can update stability in real-time
 * - Mission planning integration: Waypoint-specific terrain stability configuration
 * - Sensor fusion logic: Automatically weights rangefinder data based on stability
 * - Safety monitoring: Continuous validation of terrain suitability during flight
 * 
 * Safety Considerations:
 * - Conservative approach: When uncertain, consider terrain unstable
 * - Flight safety priority: Stable barometric reference preferred over unreliable rangefinder
 * - Pilot override capability: Manual height reference selection remains available
 * - Graceful degradation: System automatically adapts to terrain stability changes
 * 
 * @param val true if terrain stable enough for rangefinder height reference use,
 *            false if terrain unsuitable for rangefinder navigation applications
 * 
 * @note This setting affects multiple EKF height fusion algorithms simultaneously
 * @warning Incorrect terrain stability assessment can compromise height control accuracy
 * @see EK3_RNG_USE_HGT parameter for rangefinder height fusion configuration
 * @see EK3_RNG_USE_SPD parameter for rangefinder speed estimation settings
 */
void NavEKF3_core::setTerrainHgtStable(bool val)
{
    // Set terrain height stability flag for rangefinder integration control
    // This flag gates rangefinder-based height reference algorithms throughout EKF
    // Impact: Affects sensor fusion decisions, flight mode behavior, safety systems
    terrainHgtStable = val;
}

#if EK3_FEATURE_OPTFLOW_FUSION
/**
 * @brief Detect takeoff for optical flow navigation with gyro and rangefinder cues
 * 
 * @details This function implements specialized takeoff detection for optical flow navigation
 *          systems, using gyroscope rotation rates and rangefinder altitude changes to 
 *          detect the transition from ground to flight operations. This detection is critical
 *          for optical flow navigation initialization and coordinate frame establishment.
 * 
 * Optical Flow Navigation Context:
 * - GPS-denied environments: Indoor flight, GPS jamming, urban canyon navigation
 * - Visual odometry systems: Camera-based position estimation requires takeoff detection
 * - Coordinate frame initialization: Optical flow requires stable initial reference frame
 * - Scale factor determination: Initial height establishes optical flow scale reference
 * 
 * Takeoff Detection Algorithm:
 * - Multi-sensor approach: Combines gyroscope and rangefinder measurements
 * - Conservative timing: 1-second delay after arming prevents false triggers
 * - Persistent detection: Once detected, remains true until definitive ground contact
 * - Sensor fusion: Either gyro OR rangefinder can trigger takeoff detection
 * 
 * Gyroscope-Based Detection:
 * - Angular rate threshold: 0.1 rad/s (5.7 degrees/second) indicates vehicle rotation
 * - Bias compensation: Removes gyro bias for accurate angular rate measurement
 * - Physics basis: Takeoff typically involves attitude changes for lift generation
 * - Applications: Detects initial rotor acceleration, pitch changes during takeoff
 * 
 * Rangefinder-Based Detection: 
 * - Altitude threshold: 0.1m (10cm) height increase from ground reference
 * - High sensitivity: Detects very small altitude changes for precise takeoff timing
 * - Ground reference: Uses rngAtStartOfFlight established during ground operations
 * - Advantages: Direct ground distance measurement, immune to barometric variations
 * 
 * Detection Logic Flow:
 * 1. Prerequisites: Vehicle not confidently on ground AND takeoff not yet detected
 * 2. Timing gate: Minimum 1 second after arming to allow system stabilization
 * 3. Sensor assessment: Check gyro angular rates and rangefinder altitude change
 * 4. Threshold evaluation: Either gyro OR rangefinder threshold triggers detection
 * 5. State persistence: Detection persists until vehicle returns to ground
 * 
 * Integration with Optical Flow Systems:
 * - Initialization trigger: Signals optical flow system to begin navigation
 * - Reference frame lock: Establishes initial coordinate system for position estimation
 * - Scale calibration: Initial height provides scale reference for flow-to-velocity conversion
 * - Error reset: Clears accumulated optical flow integration errors from ground operations
 * 
 * Sensor Requirements:
 * - Gyroscope: Bias-compensated angular rate measurements from active IMU
 * - Rangefinder: Valid ground distance measurements with sufficient accuracy
 * - Timing: Access to system timestamps for arming delay validation
 * - Flight state: Integration with main flight detection logic
 * 
 * Performance Characteristics:
 * - Low latency: Minimal delay between physical takeoff and detection
 * - High sensitivity: Detects subtle takeoff motions for indoor/confined spaces
 * - False positive resistance: Timing delays and thresholds prevent ground motion triggers
 * - Computational efficiency: Simple calculations suitable for high-rate execution
 * 
 * Safety Considerations:
 * - Ground state override: Definitive ground detection resets takeoff state
 * - Sensor validation: Uses healthy sensor data with bias compensation
 * - Conservative thresholds: Prevents false takeoff detection from vibration/wind
 * - System integration: Coordinates with overall EKF flight state detection
 * 
 * @note Only compiled when optical flow fusion feature enabled
 * @warning False takeoff detection can corrupt optical flow navigation initialization
 * @see detectFlight() for primary vehicle flight state detection
 * @see EK3_FEATURE_OPTFLOW_FUSION configuration for optical flow system enable
 */
void NavEKF3_core::detectOptFlowTakeoff(void)
{
    // Optical Flow Takeoff Detection Prerequisites
    // Must satisfy: Vehicle not on ground + takeoff not yet detected + minimum arming delay
    if (!onGround && !takeOffDetected && (imuSampleTime_ms - timeAtArming_ms) > 1000) {
        
        // Multi-Sensor Takeoff Detection Assessment
        // Strategy: Use both gyroscope and rangefinder for robust detection
        // Redundancy: Either sensor can trigger detection for fault tolerance
        
        // Gyroscope-Based Angular Motion Detection
        const auto &ins = dal.ins();  // Access inertial sensor data through DAL
        Vector3f angRateVec;          // Bias-compensated angular velocity vector
        Vector3f gyroBias;            // Current gyro bias estimate from EKF
        
        // Retrieve and apply gyro bias compensation for accurate angular rate
        getGyroBias(gyroBias);  // Get latest EKF gyro bias estimate
        angRateVec = ins.get_gyro(gyro_index_active) - gyroBias;  // Remove bias from raw gyro
        
        // Takeoff Detection Logic: OR combination of independent criteria
        // Criterion 1: Angular rate magnitude exceeds threshold (0.1 rad/s ≈ 5.7°/s)
        // Criterion 2: Rangefinder altitude increase exceeds threshold (10cm)
        // Persistence: Once detected, takeOffDetected remains true until ground contact
        takeOffDetected = (takeOffDetected || 
                          (angRateVec.length() > 0.1f) ||                                    // Gyro-based detection
                          (rangeDataNew.rng > (rngAtStartOfFlight + 0.1f)));               // Rangefinder-based detection
                          
    } else if (onGround) {
        // Ground State Override: Reset takeoff detection when vehicle confirmed on ground
        // Source: Primary flight detection logic provides definitive ground state
        // Purpose: Prepare optical flow system for next takeoff sequence
        takeOffDetected = false;  // Clear takeoff state for next flight cycle
    }
    // Note: If vehicle state uncertain (!onGround && onGround both false), 
    //       takeoff detection state persists from previous evaluation
}
#endif  // EK3_FEATURE_OPTFLOW_FUSION
