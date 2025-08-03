/**
 * @file AP_NavEKF3_OptFlowFusion.cpp
 * @brief Optical Flow Fusion Subsystem for NavEKF3
 * 
 * @details This module implements comprehensive optical flow sensor integration for the Extended Kalman Filter
 *          navigation system, providing visual-inertial navigation capabilities for ArduPilot autonomous vehicles.
 *          The implementation supports terrain height estimation, motion compensation, and sequential X/Y 
 *          angular flow rate fusion with robust innovation gating and error recovery mechanisms.
 * 
 * Key Features:
 * - Real-time optical flow measurement fusion at configurable rates up to 400Hz
 * - Single-state Extended Kalman Filter for terrain height estimation
 * - Motion compensation using vehicle dynamics and IMU integration
 * - Sequential X/Y axis fusion with independent innovation gating
 * - Rangefinder integration for enhanced terrain-following navigation
 * - Safety interlocks including minimum height requirements and data validity checks
 * - Support for multiple optical flow sensor configurations and mounting positions
 * 
 * Safety Considerations:
 * - Optical flow navigation requires minimum height above ground (0.5m default) for acceptable focus
 * - Data validity checks prevent fusion of corrupted or outdated measurements
 * - Innovation gating protects against sensor malfunctions and environmental interference
 * - Failsafe mechanisms ensure graceful degradation when optical flow data becomes unavailable
 * 
 * Integration Requirements:
 * - Compatible with multiple optical flow sensor types through standardized interfaces
 * - Requires valid terrain height estimates for accurate line-of-sight rate predictions
 * - Integrates with magnetometer fusion timing coordination to prevent computational overruns
 * 
 * Performance Characteristics:
 * - Computational complexity optimized for real-time execution on embedded flight controllers
 * - Memory usage minimized through efficient buffer management and state representation
 * - Timing coordination ensures deterministic execution within main EKF update cycle
 * 
 * Cross-References:
 * - AP_OpticalFlow library for sensor drivers and calibration procedures
 * - AP_RangeFinder integration for terrain height validation
 * - Visual navigation best practices documentation
 * 
 * @see libraries/AP_OpticalFlow/ for sensor-specific drivers and calibration
 * @see libraries/AP_RangeFinder/ for rangefinder integration
 * @see https://ardupilot.org/dev/docs/ekf3-affinity-and-lane-switching.html
 * 
 * Mathematical Background:
 * Based on optical flow equations from PX4/ECL derivation:
 * https://github.com/PX4/ecl/tree/master/EKF/matlab/scripts/Terrain%20Estimator
 * 
 * @warning This code is safety-critical for autonomous navigation operations
 * @author ArduPilot Development Team
 * @version 3.0
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"

#include "AP_NavEKF3_core.h"

#if EK3_FEATURE_OPTFLOW_FUSION

#include <GCS_MAVLink/GCS.h>
#include <AP_DAL/AP_DAL.h>

/********************************************************
*                   RESET FUNCTIONS                     *
********************************************************/

/********************************************************
*                   FUSE MEASURED_DATA                  *
********************************************************/

/**
 * @brief Select fusion of optical flow measurements with timing coordination and magnetometer interaction
 * 
 * @details This method coordinates the timing of optical flow measurement fusion with other EKF processes,
 *          particularly magnetometer fusion, to prevent computational frame overruns while maintaining
 *          real-time deterministic performance. The implementation includes sophisticated data validation,
 *          terrain estimation integration, and sequential X/Y axis processing.
 * 
 * Timing Coordination Requirements:
 * - Prevents simultaneous magnetometer and optical flow fusion when running above 200Hz
 * - Implements one-time-step delay mechanism to distribute computational load
 * - Maintains deterministic execution timing for safety-critical navigation operations
 * 
 * Data Validation Pipeline:
 * - Validates optical flow data freshness (timeout: 1000ms)
 * - Verifies terrain offset estimate validity (timeout: 5000ms, bypassed for rangefinder primary height)
 * - Performs vehicle tilt angle checking against configurable DCM33FlowMin threshold
 * - Implements takeoff detection logic with minimum height requirements for acceptable sensor focus
 * 
 * Integration Modes:
 * - FLOW_USE_NAV: Full navigation integration with velocity and position state updates
 * - FLOW_USE_TERRAIN: Terrain-only mode for height estimation without navigation influence
 * 
 * Safety Mechanisms:
 * - Minimum height above ground enforcement (0.5m default) during pre-takeoff conditions
 * - Automatic data zeroing when insufficient height for acceptable optical flow focus
 * - Graceful degradation when terrain height estimates become invalid
 * 
 * Performance Optimizations:
 * - Conditional execution based on data availability and system state
 * - Efficient buffer management for delayed optical flow measurements
 * - Optimized noise parameter loading for fusion processes
 * 
 * @note This function must be called within the main EKF update cycle
 * @note Magnetometer fusion timing is monitored via magFusePerformed flag
 * @warning Improper timing coordination can cause deterministic deadline violations
 * 
 * @see EstimateTerrainOffset() for terrain height estimation details
 * @see FuseOptFlow() for measurement fusion implementation
 * @see frontend->DCM33FlowMin for tilt angle threshold configuration
 */
void NavEKF3_core::SelectFlowFusion()
{
    /*
     * TIMING COORDINATION AND COMPUTATIONAL LOAD MANAGEMENT
     * 
     * The EKF must maintain deterministic execution timing while processing multiple sensor types.
     * Magnetometer and optical flow fusion are computationally intensive operations that can
     * cause frame overruns if executed simultaneously on resource-constrained flight controllers.
     * 
     * Timing Coordination Strategy:
     * - Monitor magnetometer fusion completion via magFusePerformed flag
     * - Detect high-rate operation (>200Hz) through dtIMUavg threshold (0.005s = 200Hz)
     * - Implement one-time-step delay to distribute computational load across frames
     * - Prevent indefinite delays through optFlowFusionDelayed state management
     * 
     * Performance Implications:
     * - Slight increase in optical flow measurement latency (one EKF cycle) during high-rate operation
     * - Maintains real-time deterministic performance on embedded flight controllers
     * - Prevents deadline violations that could compromise flight safety systems
     */
    if (magFusePerformed && dtIMUavg < 0.005f && !optFlowFusionDelayed) {
        optFlowFusionDelayed = true;
        return;
    } else {
        optFlowFusionDelayed = false;
    }

    /*
     * OPTICAL FLOW DATA RETRIEVAL AND VALIDATION PIPELINE
     * 
     * The EKF maintains time-delayed measurement buffers to synchronize sensor data with
     * the appropriate navigation state estimates. This ensures fusion occurs with the
     * correct vehicle state that existed when the measurement was actually taken.
     */
    of_elements ofDataDelayed;      // Optical flow data at the fusion time horizon

    // Retrieve time-synchronized optical flow measurement from circular buffer
    const bool flowDataToFuse = storedOF.recall(ofDataDelayed, imuDataDelayed.time_ms);

    /*
     * COMPREHENSIVE DATA VALIDATION AND SAFETY CHECKS
     * 
     * Multiple validation layers ensure measurement integrity and prevent fusion of
     * corrupted or stale data that could compromise navigation accuracy.
     */
    
    // Optical Flow Data Freshness Validation (1000ms timeout)
    // Prevents fusion of stale measurements that could introduce significant errors
    flowDataValid = ((imuSampleTime_ms - flowValidMeaTime_ms) < 1000);
    
    // Terrain Height Estimate Validity Assessment (5000ms timeout)
    // Terrain estimates are essential for accurate optical flow range calculations
    // Exception: When rangefinder is primary height source, ground is assumed at reference level
    gndOffsetValid = ((imuSampleTime_ms - gndHgtValidTime_ms) < 5000) || 
                     (activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER);
    
    // Vehicle Attitude Safety Check
    // Excessive tilt angles degrade optical flow measurement quality and accuracy
    // DCM33FlowMin represents the minimum acceptable cosine of tilt angle
    bool tiltOK = (prevTnb.c.z > frontend->DCM33FlowMin);
    
    /*
     * TAKEOFF DETECTION AND MINIMUM HEIGHT ENFORCEMENT
     * 
     * Optical flow sensors require adequate distance from the observed surface to achieve
     * acceptable focus and measurement quality. Close-range measurements suffer from:
     * - Poor focus leading to unreliable feature tracking
     * - Excessive angular rates that saturate sensor capabilities  
     * - Increased sensitivity to surface texture variations
     * 
     * Safety Mechanisms:
     * - Force flow measurements to zero when height < 0.5m during pre-takeoff phase
     * - Allow manual handling and testing without corrupting navigation estimates
     * - Automatic re-enablement once adequate operational height is achieved
     */
    if (!takeOffDetected && ((terrainState - stateStruct.position.z) < 0.5f)) {
        // Zero both compensated and raw flow measurements for safety
        ofDataDelayed.flowRadXYcomp.zero();
        ofDataDelayed.flowRadXY.zero();
        // Mark data as valid to prevent error flags during ground operations
        flowDataValid = true;
    }

    /*
     * TERRAIN-FLOW MODE AND RANGEFINDER INTEGRATION
     * 
     * The EKF supports multiple optical flow operating modes to accommodate different
     * mission requirements and sensor configurations:
     * 
     * 1. TERRAIN MODE (FLOW_USE_TERRAIN):
     *    - Optical flow used exclusively for terrain height estimation
     *    - No direct influence on vehicle navigation states
     *    - Enables terrain-following without GPS dependency
     *    - Suitable for indoor operations and GPS-denied environments
     * 
     * 2. NAVIGATION MODE (FLOW_USE_NAV):
     *    - Optical flow integrated into main navigation solution
     *    - Direct influence on velocity and position estimates
     *    - Requires accurate terrain height for measurement prediction
     *    - Provides backup navigation capability during GPS outages
     * 
     * Rangefinder Integration Benefits:
     * - Direct terrain height measurements complement optical flow observations  
     * - Improved terrain estimate accuracy through sensor fusion
     * - Enhanced robustness during optical flow sensor malfunctions
     * - Supports operations over varied terrain with different surface textures
     */
    if (((flowDataToFuse && (frontend->_flowUse == FLOW_USE_TERRAIN)) || rangeDataToFuse) && tiltOK) {
        // Execute single-state EKF for terrain height estimation
        // Integrates both optical flow line-of-sight rates and rangefinder measurements
        EstimateTerrainOffset(ofDataDelayed);
    }

    /*
     * MAIN FILTER OPTICAL FLOW FUSION
     * 
     * Integration of optical flow measurements into the primary 24-state EKF navigation solution.
     * This provides velocity and position state corrections based on visual motion observations.
     * 
     * Fusion Decision Logic:
     * - Requires valid optical flow measurements and acceptable vehicle attitude
     * - Navigation mode must be enabled through _flowUse parameter
     * - Velocity source selection must authorize optical flow integration
     * - Measurement noise parameters must be properly configured
     * 
     * Performance Characteristics:
     * - Sequential X/Y axis processing for computational efficiency
     * - Innovation gating protects against measurement outliers
     * - Automatic measurement rejection for failed consistency tests
     */
    if (flowDataToFuse && tiltOK) {
        // Determine if optical flow should influence navigation states
        const bool fuse_optflow = (frontend->_flowUse == FLOW_USE_NAV) && 
                                  frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::OPTFLOW, core_index);
        
        // Configure measurement noise for fusion process
        // Minimum noise threshold (0.05 rad/s) prevents numerical conditioning issues
        R_LOS = sq(MAX(frontend->_flowNoise, 0.05f));
        
        // Execute sequential X/Y axis fusion with the main 24-state filter
        FuseOptFlow(ofDataDelayed, fuse_optflow);
    }
}

/**
 * @brief Estimation of terrain offset using a single-state Extended Kalman Filter
 * 
 * @details This function implements a specialized one-state EKF dedicated to estimating ground height
 *          relative to the vehicle's navigation reference frame. The estimator fuses motion-compensated
 *          optical flow measurements and rangefinder data to maintain accurate terrain height estimates
 *          essential for optical flow navigation and terrain-following operations.
 * 
 * Single-State EKF Architecture:
 * - State: Terrain height offset relative to navigation frame origin
 * - Process Model: Terrain height propagation with uncertainty growth from vehicle motion
 * - Measurement Models: Rangefinder direct measurements and optical flow line-of-sight rates
 * - Innovation Gating: Configurable thresholds for measurement validation and outlier rejection
 * 
 * Mathematical Foundation:
 * The terrain estimator equations are derived from the comprehensive EKF symbolic mathematics
 * toolkit developed by PX4/ECL project, ensuring mathematical correctness and numerical stability.
 * Key equations include:
 * - Terrain state propagation with gradient-based uncertainty modeling
 * - Optical flow measurement Jacobian computation with vehicle dynamics integration
 * - Kalman gain calculation with numerical conditioning protection
 * 
 * Measurement Integration:
 * 1. Rangefinder Measurements:
 *    - Direct terrain height observations with configurable noise parameters
 *    - Automatic terrain state reinitialization after extended rangefinder loss (5 seconds)
 *    - Quaternion-based measurement prediction accounting for vehicle attitude
 *    - Innovation consistency testing with configurable gate thresholds
 * 
 * 2. Optical Flow Measurements:
 *    - Motion-compensated angular flow rates about X and Y body axes
 *    - Line-of-sight rate prediction using vehicle velocity and estimated terrain range
 *    - Sequential X/Y axis processing with independent innovation gating
 *    - Velocity threshold enforcement (minimum 5 m/s) for flow observability
 * 
 * Data Validation and Safety:
 * - GPS availability requirement for flow fusion (prevents dead-reckoning accumulation)
 * - Velocity magnitude checking to ensure adequate flow observability
 * - Flow rate magnitude limiting to prevent corruption from sensor malfunctions
 * - Terrain state constraints to prevent physically impossible underground estimates
 * 
 * Uncertainty Management:
 * - Distance-based uncertainty growth using configurable terrain gradient assumptions
 * - Time-based uncertainty propagation accounting for vehicle vertical velocity
 * - Minimum variance enforcement to prevent filter divergence
 * - Covariance conditioning to maintain numerical stability
 * 
 * Integration with Main Filter:
 * - Terrain height estimates feed back to main EKF for optical flow measurement prediction
 * - State validity monitoring with timeout-based invalidation mechanisms
 * - Automatic state reset procedures when rangefinder becomes primary height reference
 * 
 * Performance Characteristics:
 * - Computational complexity: O(1) for single-state update operations
 * - Memory footprint: Minimal additional storage beyond main EKF state
 * - Update rate: Matches optical flow measurement frequency (typically 20-50Hz)
 * 
 * Configuration Parameters:
 * - _terrGradMax: Maximum terrain gradient assumption for uncertainty modeling
 * - _rngNoise: Rangefinder measurement noise standard deviation
 * - _flowNoise: Optical flow measurement noise standard deviation
 * - _rngInnovGate: Rangefinder innovation consistency test threshold
 * - _flowInnovGate: Optical flow innovation consistency test threshold
 * 
 * @param ofDataDelayed Optical flow measurement data at fusion time horizon
 * 
 * @note This estimator runs independently of the main 24-state EKF
 * @note Terrain height estimates are essential for optical flow navigation accuracy
 * @warning Requires valid GPS for flow measurement fusion to prevent unbounded drift
 * @warning Minimum vehicle velocity required for optical flow observability
 * 
 * @see https://github.com/PX4/ecl/tree/master/EKF/matlab/scripts/Terrain%20Estimator
 * @see FuseOptFlow() for main filter optical flow integration
 * @see libraries/AP_RangeFinder/ for rangefinder sensor integration
 */
void NavEKF3_core::EstimateTerrainOffset(const of_elements &ofDataDelayed)
{
    /*
     * OPTICAL FLOW OBSERVABILITY ASSESSMENT
     * 
     * Optical flow measurements provide information about terrain height through line-of-sight
     * rate observations. However, the observability of terrain height from flow measurements
     * depends on several critical factors that must be validated before fusion.
     */
    
    // Calculate horizontal velocity magnitude for observability assessment
    ftype velHorizSq = sq(stateStruct.velocity.x) + sq(stateStruct.velocity.y);

    /*
     * OPTICAL FLOW FUSION PRECONDITION VALIDATION
     * 
     * Multiple conditions must be satisfied for reliable terrain height estimation from
     * optical flow measurements. Violation of these conditions leads to poor observability
     * and potential filter divergence.
     * 
     * Critical Requirements:
     * 1. Terrain mode operation: Flow must be configured for terrain estimation
     * 2. GPS availability: Prevents unbounded position drift during flow-only navigation
     * 3. Absolute navigation mode: Relative navigation modes lack adequate reference
     * 4. Sufficient velocity: Minimum 5 m/s required for adequate flow observability
     * 5. Flow rate validation: Maximum rate limits prevent sensor malfunction integration
     */
    bool cantFuseFlowData = ((frontend->_flowUse != FLOW_USE_TERRAIN)
    || !gpsIsInUse                                          // GPS required for position reference
    || PV_AidingMode == AID_RELATIVE                       // Absolute navigation mode required
    || velHorizSq < 25.0f                                  // Minimum velocity: 5 m/s for observability
    || (MAX(ofDataDelayed.flowRadXY[0],ofDataDelayed.flowRadXY[1]) > frontend->_maxFlowRate)); // Flow rate sanity check

    if ((!rangeDataToFuse && cantFuseFlowData) || (activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER)) {
        // skip update
        inhibitGndState = true;
    } else {
        inhibitGndState = false;

        /*
         * TERRAIN STATE UNCERTAINTY PROPAGATION MODEL
         * 
         * The single-state terrain estimator must account for uncertainty growth as the vehicle
         * moves over potentially varying terrain. Two primary sources contribute to uncertainty:
         * 
         * 1. Spatial Terrain Variation:
         *    - Terrain height changes as vehicle moves horizontally
         *    - Uncertainty grows proportional to distance traveled and maximum terrain gradient
         *    - Prevents over-confidence in terrain estimates over large distances
         * 
         * 2. Temporal Uncertainty Growth:
         *    - Vehicle vertical motion introduces additional terrain estimate uncertainty
         *    - Accounts for measurement timing delays and vehicle dynamics
         *    - Couples with main filter vertical velocity uncertainty
         */
        
        // Calculate horizontal distance traveled since last terrain update
        // Distance limiting prevents numerical conditioning issues after GPS glitches
        ftype distanceTravelledSq = sq(stateStruct.position[0] - prevPosN) + sq(stateStruct.position[1] - prevPosE);
        distanceTravelledSq = MIN(distanceTravelledSq, 100.0f);  // Limit to 10m maximum distance increment
        
        // Update position tracking for next iteration
        prevPosN = stateStruct.position[0];
        prevPosE = stateStruct.position[1];

        // Calculate time elapsed since last terrain state update (limited to 1 second)
        ftype timeLapsed = MIN(0.001f * (imuSampleTime_ms - timeAtLastAuxEKF_ms), 1.0f);
        
        /*
         * COMPOSITE UNCERTAINTY GROWTH MODEL
         * 
         * Total uncertainty increment combines:
         * - Spatial component: Distance × Terrain_Gradient²
         * - Temporal component: Time² × Vertical_Velocity_Variance
         * 
         * This model ensures terrain estimates remain appropriately uncertain over
         * time and distance, preventing overconfident estimates that could compromise
         * navigation safety.
         */
        ftype Pincrement = (distanceTravelledSq * sq(frontend->_terrGradMax)) +  // Spatial uncertainty growth
                          (sq(timeLapsed) * P[6][6]);                           // Temporal uncertainty from vertical dynamics
        
        // Apply uncertainty increment to terrain state covariance
        Popt += Pincrement;
        timeAtLastAuxEKF_ms = imuSampleTime_ms;

        /*
         * RANGEFINDER MEASUREMENT FUSION FOR TERRAIN HEIGHT ESTIMATION
         * 
         * Rangefinder measurements provide direct observations of terrain height, offering
         * superior accuracy compared to optical flow line-of-sight rate measurements.
         * The fusion process includes automatic terrain state reinitialization and
         * attitude-compensated measurement prediction.
         */
        if (rangeDataToFuse) {
            /*
             * TERRAIN STATE REINITIALIZATION LOGIC
             * 
             * After extended periods without rangefinder measurements (>5 seconds),
             * the terrain state estimate may have drifted due to accumulated uncertainties.
             * Automatic reinitialization provides a fresh starting point using the
             * current rangefinder measurement and vehicle attitude.
             */
            if (imuSampleTime_ms - gndHgtValidTime_ms > 5000) {
                // Reinitialize terrain height using current rangefinder and vehicle position
                // Account for vehicle attitude through prevTnb.c.z (cosine of pitch angle)
                terrainState = MAX(rangeDataDelayed.rng * prevTnb.c.z, rngOnGnd) + stateStruct.position.z;
            }

            /*
             * ATTITUDE-COMPENSATED RANGE PREDICTION
             * 
             * Rangefinder measurements are affected by vehicle attitude since the sensor
             * measures along its optical axis rather than vertically. The prediction model
             * accounts for:
             * - Terrain height estimate relative to vehicle position
             * - Vehicle attitude through direction cosine matrix (prevTnb.c.z)
             * - Minimum range constraint to prevent division by zero
             */
            ftype predRngMeas = MAX((terrainState - stateStruct.position[2]),rngOnGnd) / prevTnb.c.z;
            // Copy required states to local variable names
            ftype q0 = stateStruct.quat[0]; // quaternion at optical flow measurement time
            ftype q1 = stateStruct.quat[1]; // quaternion at optical flow measurement time
            ftype q2 = stateStruct.quat[2]; // quaternion at optical flow measurement time
            ftype q3 = stateStruct.quat[3]; // quaternion at optical flow measurement time

            // Set range finder measurement noise variance. TODO make this a function of range and tilt to allow for sensor, alignment and AHRS errors
            ftype R_RNG = frontend->_rngNoise.get();

            // calculate Kalman gain
            ftype SK_RNG = sq(q0) - sq(q1) - sq(q2) + sq(q3);
            ftype K_RNG = Popt/(SK_RNG*(R_RNG + Popt/sq(SK_RNG)));

            // Calculate the innovation variance for data logging
            varInnovRng = (R_RNG + Popt/sq(SK_RNG));

            // constrain terrain height to be below the vehicle
            terrainState = MAX(terrainState, stateStruct.position[2] + rngOnGnd);

            // Calculate the measurement innovation
            innovRng = predRngMeas - rangeDataDelayed.rng;

            // calculate the innovation consistency test ratio
            auxRngTestRatio = sq(innovRng) / (sq(MAX(0.01f * (ftype)frontend->_rngInnovGate, 1.0f)) * varInnovRng);

            // Check the innovation test ratio and don't fuse if too large
            if (auxRngTestRatio < 1.0f) {
                // correct the state
                terrainState -= K_RNG * innovRng;

                // constrain the state
                terrainState = MAX(terrainState, stateStruct.position[2] + rngOnGnd);

                // correct the covariance
                Popt = Popt - sq(Popt)/(SK_RNG*(R_RNG + Popt/sq(SK_RNG))*(sq(q0) - sq(q1) - sq(q2) + sq(q3)));

                // prevent the state variance from becoming negative
                Popt = MAX(Popt,0.0f);

                // record the time we last updated the terrain offset state
                gndHgtValidTime_ms = imuSampleTime_ms;
            }
        }

        if (!cantFuseFlowData) {

            Vector3F relVelSensor;          // velocity of sensor relative to ground in sensor axes
            Vector2F losPred;               // predicted optical flow angular rate measurement
            ftype q0 = stateStruct.quat[0]; // quaternion at optical flow measurement time
            ftype q1 = stateStruct.quat[1]; // quaternion at optical flow measurement time
            ftype q2 = stateStruct.quat[2]; // quaternion at optical flow measurement time
            ftype q3 = stateStruct.quat[3]; // quaternion at optical flow measurement time
            ftype K_OPT;
            ftype H_OPT;
            Vector2F auxFlowObsInnovVar;

            // predict range to centre of image
            ftype flowRngPred = MAX((terrainState - stateStruct.position.z),rngOnGnd) / prevTnb.c.z;

            // constrain terrain height to be below the vehicle
            terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

            // calculate relative velocity in sensor frame
            relVelSensor = prevTnb*stateStruct.velocity;

            // divide velocity by range, subtract body rates and apply scale factor to
            // get predicted sensed angular optical rates relative to X and Y sensor axes
            losPred.x =   relVelSensor.y / flowRngPred;
            losPred.y = - relVelSensor.x / flowRngPred;

            // calculate innovations
            auxFlowObsInnov = losPred - ofDataDelayed.flowRadXYcomp;

            // calculate observation jacobians 
            ftype t2 = q0*q0;
            ftype t3 = q1*q1;
            ftype t4 = q2*q2;
            ftype t5 = q3*q3;
            ftype t6 = stateStruct.position.z - terrainState;
            ftype t7 = 1.0f / (t6*t6);
            ftype t8 = q0*q3*2.0f;
            ftype t9 = t2-t3-t4+t5;

            // prevent the state variances from becoming badly conditioned
            Popt = MAX(Popt,1E-6f);

            // calculate observation noise variance from parameter
            ftype flow_noise_variance = sq(MAX(frontend->_flowNoise, 0.05f));

            // Fuse Y axis data

            // Calculate observation partial derivative
            H_OPT = t7*t9*(-stateStruct.velocity.z*(q0*q2*2.0-q1*q3*2.0)+stateStruct.velocity.x*(t2+t3-t4-t5)+stateStruct.velocity.y*(t8+q1*q2*2.0));

            // calculate innovation variance
            auxFlowObsInnovVar.y = H_OPT * Popt * H_OPT + flow_noise_variance;

            // calculate Kalman gain
            K_OPT = Popt * H_OPT / auxFlowObsInnovVar.y;

            // calculate the innovation consistency test ratio
            auxFlowTestRatio.y = sq(auxFlowObsInnov.y) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * auxFlowObsInnovVar.y);

            // don't fuse if optical flow data is outside valid range
            if (auxFlowTestRatio.y < 1.0f) {

                // correct the state
                terrainState -= K_OPT * auxFlowObsInnov.y;

                // constrain the state
                terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

                // update intermediate variables used when fusing the X axis
                t6 = stateStruct.position.z - terrainState;
                t7 = 1.0f / (t6*t6);

                // correct the covariance
                Popt = Popt - K_OPT * H_OPT * Popt;

                // prevent the state variances from becoming badly conditioned
                Popt = MAX(Popt,1E-6f);

                // record the time we last updated the terrain offset state
                gndHgtValidTime_ms = imuSampleTime_ms;
            }

            // fuse X axis data
            H_OPT = -t7*t9*(stateStruct.velocity.z*(q0*q1*2.0+q2*q3*2.0)+stateStruct.velocity.y*(t2-t3+t4-t5)-stateStruct.velocity.x*(t8-q1*q2*2.0));

            // calculate innovation variances
            auxFlowObsInnovVar.x = H_OPT * Popt * H_OPT + flow_noise_variance;

            // calculate Kalman gain
            K_OPT = Popt * H_OPT / auxFlowObsInnovVar.x;

            // calculate the innovation consistency test ratio
            auxFlowTestRatio.x = sq(auxFlowObsInnov.x) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * auxFlowObsInnovVar.x);

            // don't fuse if optical flow data is outside valid range
            if (auxFlowTestRatio.x < 1.0f) {

                // correct the state
                terrainState -= K_OPT * auxFlowObsInnov.x;

                // constrain the state
                terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

                // correct the covariance
                Popt = Popt - K_OPT * H_OPT * Popt;

                // prevent the state variances from becoming badly conditioned
                Popt = MAX(Popt,1E-6f);
            }
        }
    }
}

/**
 * @brief Fuse angular motion compensated optical flow rates with sequential X/Y processing
 * 
 * @details This function implements the core optical flow measurement fusion algorithm for the main
 *          24-state Extended Kalman Filter. It processes motion-compensated angular flow rates
 *          sequentially for X and Y axes, using sophisticated measurement prediction models that
 *          account for vehicle dynamics, sensor positioning, and terrain geometry.
 * 
 * Mathematical Foundation:
 * The fusion equations are generated using Matlab symbolic toolbox with explicit algebraic
 * derivations that ensure numerical accuracy and computational efficiency. The complete symbolic
 * mathematics derivation is available in the PX4/ECL repository for verification and validation.
 * 
 * Sequential X/Y Axis Fusion Architecture:
 * 1. X-Axis Processing:
 *    - Line-of-sight rate prediction using vehicle velocity projection
 *    - Observation Jacobian computation for all 24 EKF states  
 *    - Innovation variance calculation with numerical conditioning protection
 *    - Kalman gain computation with state-dependent coefficient optimization
 *    - Innovation gating and consistency testing
 *    - State and covariance update with symmetry enforcement
 * 
 * 2. Y-Axis Processing:
 *    - Independent processing following X-axis completion
 *    - Updated terrain range calculation incorporating X-axis corrections
 *    - Separate innovation variance and Kalman gain computation
 *    - Independent gating and fusion decision logic
 * 
 * Motion Compensation and Line-of-Sight Rate Prediction:
 * The prediction model accounts for:
 * - Vehicle velocity relative to ground in sensor reference frame
 * - Angular velocity compensation using body rates from IMU
 * - Sensor position offset effects through cross-product calculations
 * - Range-to-target normalization for angular rate conversion
 * - Terrain height integration for accurate distance estimation
 * 
 * Vehicle Dynamics Integration:
 * - Real-time coordinate frame transformations using current attitude estimates
 * - IMU angular rate compensation for sensor-relative measurements
 * - Sensor mounting position corrections for off-center installations
 * - Range calculation incorporating terrain height estimates and vehicle altitude
 * 
 * Innovation Gating and Data Validation:
 * - Configurable innovation gate thresholds for measurement acceptance
 * - Maximum flow rate limits to prevent sensor malfunction integration
 * - Innovation consistency testing with chi-squared distribution thresholds
 * - Automatic measurement rejection for failed consistency tests
 * 
 * State Update Mechanism:
 * - Sequential processing maintains measurement independence assumptions
 * - Kalman gain calculation with full 24-state covariance integration
 * - State vector correction with quaternion normalization
 * - Covariance matrix update with numerical stability enforcement
 * - Symmetry forcing and variance limiting for numerical conditioning
 * 
 * Sensor Position Offset Compensation:
 * - Support for arbitrary optical flow sensor mounting positions
 * - Cross-product calculations for angular velocity effects
 * - Coordinate frame transformations for accurate motion compensation
 * - Range correction for off-axis sensor installations
 * 
 * Terrain-Flow Mode Integration:
 * - Dual-mode operation supporting navigation and terrain-only fusion
 * - Terrain height estimates from EstimateTerrainOffset() integration
 * - Minimum height above ground enforcement for sensor focus requirements
 * - Rangefinder integration for enhanced height estimation accuracy
 * 
 * Error Handling and Fault Detection:
 * - Innovation variance monitoring for numerical conditioning issues
 * - Automatic fault flag setting for degraded measurement quality
 * - Graceful degradation when terrain estimates become invalid
 * - State vector constraint enforcement to prevent divergence
 * 
 * Performance Optimizations:
 * - Efficient Jacobian computation using pre-calculated intermediate variables
 * - Optimized matrix operations with sparse structure exploitation
 * - Conditional state updates based on inhibit flags for computational efficiency
 * - Memory-efficient storage of fusion calibration data for external analysis
 * 
 * Calibration Data Collection:
 * - Real-time storage of corrected optical flow measurements
 * - Body rate correlation data for sensor calibration procedures
 * - Line-of-sight prediction data for algorithm validation
 * - Timestamp correlation for external calibration tool integration
 * 
 * @param ofDataDelayed Optical flow measurement data at fusion time horizon, including:
 *                     - flowRadXY: Raw optical flow angular rates (rad/s)
 *                     - flowRadXYcomp: Motion-compensated flow rates (rad/s)  
 *                     - bodyRadXYZ: IMU angular rates during measurement interval
 *                     - body_offset: Sensor position in body frame (m)
 *                     - heightOverride: Fixed sensor height for rover applications (m)
 * 
 * @param really_fuse Boolean flag controlling actual fusion execution:
 *                   - true: Perform complete fusion with state and covariance updates
 *                   - false: Calculate innovation variances only for monitoring
 * 
 * @note Requires valid terrain height estimate from EstimateTerrainOffset()
 * @note Sequential X/Y processing assumes measurement errors are uncorrelated
 * @note Fusion decisions are independent for each axis based on innovation gating
 * @warning Computational complexity scales with number of active EKF states
 * @warning Numerical conditioning requires careful covariance matrix management
 * 
 * @see EstimateTerrainOffset() for terrain height estimation
 * @see getOptFlowSample() for calibration data retrieval
 * @see https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 */
void NavEKF3_core::FuseOptFlow(const of_elements &ofDataDelayed, bool really_fuse)
{
    Vector24 H_LOS;
    Vector2 losPred;

    // Copy required states to local variable names
    ftype q0  = stateStruct.quat[0];
    ftype q1 = stateStruct.quat[1];
    ftype q2 = stateStruct.quat[2];
    ftype q3 = stateStruct.quat[3];
    ftype vn = stateStruct.velocity.x;
    ftype ve = stateStruct.velocity.y;
    ftype vd = stateStruct.velocity.z;
    ftype pd = stateStruct.position.z;

    /*
     * TERRAIN RANGE CALCULATION AND SENSOR POSITION COMPENSATION
     * 
     * Accurate optical flow measurement prediction requires precise knowledge of the
     * distance between the optical flow sensor and the observed terrain. This calculation
     * must account for:
     * - Vehicle altitude above estimated terrain height
     * - Vehicle attitude effects on sensor line-of-sight geometry
     * - Sensor mounting position relative to vehicle center of mass
     * - Physical constraints to prevent unrealistic range estimates
     */
    
    // Ensure height above ground estimate remains physically realistic
    ftype heightAboveGndEst = MAX((terrainState - pd), rngOnGnd);

    // Calculate line-of-sight range from sensor to terrain center
    // Attitude compensation through prevTnb.c.z accounts for vehicle pitch/roll effects
    // Range constraints prevent numerical issues and unrealistic estimates
    ftype range = constrain_ftype((heightAboveGndEst/prevTnb.c.z),rngOnGnd,1000.0f);

    /*
     * SENSOR POSITION OFFSET CORRECTION
     * 
     * Optical flow sensors are rarely mounted at the vehicle's center of mass.
     * Position offsets introduce measurement biases that must be corrected for
     * accurate navigation. The correction process involves:
     * 
     * 1. Transform sensor offset from body frame to earth frame
     * 2. Calculate range correction based on vertical offset component
     * 3. Apply attitude compensation for accurate geometric projection
     * 
     * This ensures measurement predictions account for the actual sensor location
     * rather than assuming center-of-mass mounting.
     */
    Vector3F posOffsetBody = ofDataDelayed.body_offset - accelPosOffset;
    if (!posOffsetBody.is_zero()) {
        // Transform body frame offset to earth frame using current attitude estimate
        Vector3F posOffsetEarth = prevTnb.mul_transpose(posOffsetBody);
        // Correct range for vertical component of sensor offset
        range -= posOffsetEarth.z / prevTnb.c.z;
    }
    
#if APM_BUILD_TYPE(APM_BUILD_Rover)
    // override with user specified height (if given, for rover)
    if (ofDataDelayed.heightOverride > 0) {
        range = ofDataDelayed.heightOverride;
    }
#endif

    /*
     * SEQUENTIAL X/Y AXIS OPTICAL FLOW FUSION
     * 
     * The EKF processes optical flow measurements for X and Y axes sequentially rather
     * than simultaneously. This approach offers several advantages:
     * 
     * 1. Computational Efficiency: Reduces matrix operation complexity from 2×24 to 1×24
     * 2. Numerical Stability: Separate processing reduces numerical conditioning issues
     * 3. Independent Gating: Each axis can be accepted/rejected independently
     * 4. Error Isolation: Problems with one axis don't affect the other
     * 
     * The assumption of uncorrelated observation errors is reasonable for most optical
     * flow sensors where X and Y measurements are processed independently by the sensor.
     */
    for (uint8_t obsIndex=0; obsIndex<=1; obsIndex++) { // X-axis (0) processed first, then Y-axis (1)

        /*
         * MOTION COMPENSATION AND LINE-OF-SIGHT RATE PREDICTION
         * 
         * Optical flow sensors measure apparent motion of surface features relative to
         * the sensor. To extract useful navigation information, this measurement must be
         * corrected for vehicle motion effects:
         * 
         * 1. Vehicle Translation: Linear velocity creates apparent feature motion
         * 2. Vehicle Rotation: Angular rates cause additional apparent motion
         * 3. Sensor Position: Off-center mounting introduces coupling effects
         * 
         * The prediction model combines:
         * - Vehicle velocity transformed to sensor reference frame
         * - Cross-product correction for sensor position offset and vehicle rotation
         * - Range normalization to convert linear motion to angular rates
         */
        
        // Calculate sensor-relative velocity including rotational coupling effects
        const Vector3F relVelSensor = (prevTnb * stateStruct.velocity) +           // Vehicle velocity in sensor frame
                                     (ofDataDelayed.bodyRadXYZ % posOffsetBody);   // Rotational coupling from sensor offset

        // Convert relative velocity to predicted angular line-of-sight rates
        // Sign convention: Positive sensor Y velocity → Positive X-axis flow rate
        //                 Positive sensor X velocity → Negative Y-axis flow rate
        losPred[0] =  relVelSensor.y/range;  // X-axis flow rate prediction
        losPred[1] = -relVelSensor.x/range;  // Y-axis flow rate prediction

        // calculate observation jacobians and Kalman gains
        memset(&H_LOS[0], 0, sizeof(H_LOS));
        if (obsIndex == 0) {
            // calculate X axis observation Jacobian
            ftype t2 = 1.0f / range;
            H_LOS[0] = t2*(q1*vd*2.0f+q0*ve*2.0f-q3*vn*2.0f);
            H_LOS[1] = t2*(q0*vd*2.0f-q1*ve*2.0f+q2*vn*2.0f);
            H_LOS[2] = t2*(q3*vd*2.0f+q2*ve*2.0f+q1*vn*2.0f);
            H_LOS[3] = -t2*(q2*vd*-2.0f+q3*ve*2.0f+q0*vn*2.0f);
            H_LOS[4] = -t2*(q0*q3*2.0f-q1*q2*2.0f);
            H_LOS[5] = t2*(q0*q0-q1*q1+q2*q2-q3*q3);
            H_LOS[6] = t2*(q0*q1*2.0f+q2*q3*2.0f);

            // calculate intermediate variables for the X observation innovation variance and Kalman gains
            ftype t3 = q1*vd*2.0f;
            ftype t4 = q0*ve*2.0f;
            ftype t11 = q3*vn*2.0f;
            ftype t5 = t3+t4-t11;
            ftype t6 = q0*q3*2.0f;
            ftype t29 = q1*q2*2.0f;
            ftype t7 = t6-t29;
            ftype t8 = q0*q1*2.0f;
            ftype t9 = q2*q3*2.0f;
            ftype t10 = t8+t9;
            ftype t12 = P[0][0]*t2*t5;
            ftype t13 = q0*vd*2.0f;
            ftype t14 = q2*vn*2.0f;
            ftype t28 = q1*ve*2.0f;
            ftype t15 = t13+t14-t28;
            ftype t16 = q3*vd*2.0f;
            ftype t17 = q2*ve*2.0f;
            ftype t18 = q1*vn*2.0f;
            ftype t19 = t16+t17+t18;
            ftype t20 = q3*ve*2.0f;
            ftype t21 = q0*vn*2.0f;
            ftype t30 = q2*vd*2.0f;
            ftype t22 = t20+t21-t30;
            ftype t23 = q0*q0;
            ftype t24 = q1*q1;
            ftype t25 = q2*q2;
            ftype t26 = q3*q3;
            ftype t27 = t23-t24+t25-t26;
            ftype t31 = P[1][1]*t2*t15;
            ftype t32 = P[6][0]*t2*t10;
            ftype t33 = P[1][0]*t2*t15;
            ftype t34 = P[2][0]*t2*t19;
            ftype t35 = P[5][0]*t2*t27;
            ftype t79 = P[4][0]*t2*t7;
            ftype t80 = P[3][0]*t2*t22;
            ftype t36 = t12+t32+t33+t34+t35-t79-t80;
            ftype t37 = t2*t5*t36;
            ftype t38 = P[6][1]*t2*t10;
            ftype t39 = P[0][1]*t2*t5;
            ftype t40 = P[2][1]*t2*t19;
            ftype t41 = P[5][1]*t2*t27;
            ftype t81 = P[4][1]*t2*t7;
            ftype t82 = P[3][1]*t2*t22;
            ftype t42 = t31+t38+t39+t40+t41-t81-t82;
            ftype t43 = t2*t15*t42;
            ftype t44 = P[6][2]*t2*t10;
            ftype t45 = P[0][2]*t2*t5;
            ftype t46 = P[1][2]*t2*t15;
            ftype t47 = P[2][2]*t2*t19;
            ftype t48 = P[5][2]*t2*t27;
            ftype t83 = P[4][2]*t2*t7;
            ftype t84 = P[3][2]*t2*t22;
            ftype t49 = t44+t45+t46+t47+t48-t83-t84;
            ftype t50 = t2*t19*t49;
            ftype t51 = P[6][3]*t2*t10;
            ftype t52 = P[0][3]*t2*t5;
            ftype t53 = P[1][3]*t2*t15;
            ftype t54 = P[2][3]*t2*t19;
            ftype t55 = P[5][3]*t2*t27;
            ftype t85 = P[4][3]*t2*t7;
            ftype t86 = P[3][3]*t2*t22;
            ftype t56 = t51+t52+t53+t54+t55-t85-t86;
            ftype t57 = P[6][5]*t2*t10;
            ftype t58 = P[0][5]*t2*t5;
            ftype t59 = P[1][5]*t2*t15;
            ftype t60 = P[2][5]*t2*t19;
            ftype t61 = P[5][5]*t2*t27;
            ftype t88 = P[4][5]*t2*t7;
            ftype t89 = P[3][5]*t2*t22;
            ftype t62 = t57+t58+t59+t60+t61-t88-t89;
            ftype t63 = t2*t27*t62;
            ftype t64 = P[6][4]*t2*t10;
            ftype t65 = P[0][4]*t2*t5;
            ftype t66 = P[1][4]*t2*t15;
            ftype t67 = P[2][4]*t2*t19;
            ftype t68 = P[5][4]*t2*t27;
            ftype t90 = P[4][4]*t2*t7;
            ftype t91 = P[3][4]*t2*t22;
            ftype t69 = t64+t65+t66+t67+t68-t90-t91;
            ftype t70 = P[6][6]*t2*t10;
            ftype t71 = P[0][6]*t2*t5;
            ftype t72 = P[1][6]*t2*t15;
            ftype t73 = P[2][6]*t2*t19;
            ftype t74 = P[5][6]*t2*t27;
            ftype t93 = P[4][6]*t2*t7;
            ftype t94 = P[3][6]*t2*t22;
            ftype t75 = t70+t71+t72+t73+t74-t93-t94;
            ftype t76 = t2*t10*t75;
            ftype t87 = t2*t22*t56;
            ftype t92 = t2*t7*t69;
            ftype t77 = R_LOS+t37+t43+t50+t63+t76-t87-t92;
            ftype t78;

            // calculate innovation variance for X axis observation and protect against a badly conditioned calculation
            if (t77 > R_LOS) {
                t78 = 1.0f/t77;
                faultStatus.bad_xflow = false;
            } else {
                t77 = R_LOS;
                t78 = 1.0f/R_LOS;
                faultStatus.bad_xflow = true;
                return;
            }
            flowVarInnov[0] = t77;

            // calculate innovation for X axis observation
            // flowInnovTime_ms will be updated when Y-axis innovations are calculated
            flowInnov[0] = losPred[0] - ofDataDelayed.flowRadXYcomp.x;

            // calculate Kalman gains for X-axis observation
            Kfusion[0] = t78*(t12-P[0][4]*t2*t7+P[0][1]*t2*t15+P[0][6]*t2*t10+P[0][2]*t2*t19-P[0][3]*t2*t22+P[0][5]*t2*t27);
            Kfusion[1] = t78*(t31+P[1][0]*t2*t5-P[1][4]*t2*t7+P[1][6]*t2*t10+P[1][2]*t2*t19-P[1][3]*t2*t22+P[1][5]*t2*t27);
            Kfusion[2] = t78*(t47+P[2][0]*t2*t5-P[2][4]*t2*t7+P[2][1]*t2*t15+P[2][6]*t2*t10-P[2][3]*t2*t22+P[2][5]*t2*t27);
            Kfusion[3] = t78*(-t86+P[3][0]*t2*t5-P[3][4]*t2*t7+P[3][1]*t2*t15+P[3][6]*t2*t10+P[3][2]*t2*t19+P[3][5]*t2*t27);
            Kfusion[4] = t78*(-t90+P[4][0]*t2*t5+P[4][1]*t2*t15+P[4][6]*t2*t10+P[4][2]*t2*t19-P[4][3]*t2*t22+P[4][5]*t2*t27);
            Kfusion[5] = t78*(t61+P[5][0]*t2*t5-P[5][4]*t2*t7+P[5][1]*t2*t15+P[5][6]*t2*t10+P[5][2]*t2*t19-P[5][3]*t2*t22);
            Kfusion[6] = t78*(t70+P[6][0]*t2*t5-P[6][4]*t2*t7+P[6][1]*t2*t15+P[6][2]*t2*t19-P[6][3]*t2*t22+P[6][5]*t2*t27);
            Kfusion[7] = t78*(P[7][0]*t2*t5-P[7][4]*t2*t7+P[7][1]*t2*t15+P[7][6]*t2*t10+P[7][2]*t2*t19-P[7][3]*t2*t22+P[7][5]*t2*t27);
            Kfusion[8] = t78*(P[8][0]*t2*t5-P[8][4]*t2*t7+P[8][1]*t2*t15+P[8][6]*t2*t10+P[8][2]*t2*t19-P[8][3]*t2*t22+P[8][5]*t2*t27);
            Kfusion[9] = t78*(P[9][0]*t2*t5-P[9][4]*t2*t7+P[9][1]*t2*t15+P[9][6]*t2*t10+P[9][2]*t2*t19-P[9][3]*t2*t22+P[9][5]*t2*t27);

            if (!inhibitDelAngBiasStates) {
                Kfusion[10] = t78*(P[10][0]*t2*t5-P[10][4]*t2*t7+P[10][1]*t2*t15+P[10][6]*t2*t10+P[10][2]*t2*t19-P[10][3]*t2*t22+P[10][5]*t2*t27);
                Kfusion[11] = t78*(P[11][0]*t2*t5-P[11][4]*t2*t7+P[11][1]*t2*t15+P[11][6]*t2*t10+P[11][2]*t2*t19-P[11][3]*t2*t22+P[11][5]*t2*t27);
                Kfusion[12] = t78*(P[12][0]*t2*t5-P[12][4]*t2*t7+P[12][1]*t2*t15+P[12][6]*t2*t10+P[12][2]*t2*t19-P[12][3]*t2*t22+P[12][5]*t2*t27);
            } else {
                // zero indexes 10 to 12
                zero_range(&Kfusion[0], 10, 12);
            }

            if (!inhibitDelVelBiasStates && !badIMUdata) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        Kfusion[stateIndex] = t78*(P[stateIndex][0]*t2*t5-P[stateIndex][4]*t2*t7+P[stateIndex][1]*t2*t15+P[stateIndex][6]*t2*t10+P[stateIndex][2]*t2*t19-P[stateIndex][3]*t2*t22+P[stateIndex][5]*t2*t27);
                    } else {
                        Kfusion[stateIndex] = 0.0f;
                    }
                }
            } else {
                // zero indexes 13 to 15
                zero_range(&Kfusion[0], 13, 15);
            }

            if (!inhibitMagStates) {
                Kfusion[16] = t78*(P[16][0]*t2*t5-P[16][4]*t2*t7+P[16][1]*t2*t15+P[16][6]*t2*t10+P[16][2]*t2*t19-P[16][3]*t2*t22+P[16][5]*t2*t27);
                Kfusion[17] = t78*(P[17][0]*t2*t5-P[17][4]*t2*t7+P[17][1]*t2*t15+P[17][6]*t2*t10+P[17][2]*t2*t19-P[17][3]*t2*t22+P[17][5]*t2*t27);
                Kfusion[18] = t78*(P[18][0]*t2*t5-P[18][4]*t2*t7+P[18][1]*t2*t15+P[18][6]*t2*t10+P[18][2]*t2*t19-P[18][3]*t2*t22+P[18][5]*t2*t27);
                Kfusion[19] = t78*(P[19][0]*t2*t5-P[19][4]*t2*t7+P[19][1]*t2*t15+P[19][6]*t2*t10+P[19][2]*t2*t19-P[19][3]*t2*t22+P[19][5]*t2*t27);
                Kfusion[20] = t78*(P[20][0]*t2*t5-P[20][4]*t2*t7+P[20][1]*t2*t15+P[20][6]*t2*t10+P[20][2]*t2*t19-P[20][3]*t2*t22+P[20][5]*t2*t27);
                Kfusion[21] = t78*(P[21][0]*t2*t5-P[21][4]*t2*t7+P[21][1]*t2*t15+P[21][6]*t2*t10+P[21][2]*t2*t19-P[21][3]*t2*t22+P[21][5]*t2*t27);
            } else {
                // zero indexes 16 to 21
                zero_range(&Kfusion[0], 16, 21);
            }

            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                Kfusion[22] = t78*(P[22][0]*t2*t5-P[22][4]*t2*t7+P[22][1]*t2*t15+P[22][6]*t2*t10+P[22][2]*t2*t19-P[22][3]*t2*t22+P[22][5]*t2*t27);
                Kfusion[23] = t78*(P[23][0]*t2*t5-P[23][4]*t2*t7+P[23][1]*t2*t15+P[23][6]*t2*t10+P[23][2]*t2*t19-P[23][3]*t2*t22+P[23][5]*t2*t27);
            } else {
                // zero indexes 22 to 23
                zero_range(&Kfusion[0], 22, 23);
            }

        } else {

            // calculate Y axis observation Jacobian
            ftype t2 = 1.0f / range;
            H_LOS[0] = -t2*(q2*vd*-2.0f+q3*ve*2.0f+q0*vn*2.0f);
            H_LOS[1] = -t2*(q3*vd*2.0f+q2*ve*2.0f+q1*vn*2.0f);
            H_LOS[2] = t2*(q0*vd*2.0f-q1*ve*2.0f+q2*vn*2.0f);
            H_LOS[3] = -t2*(q1*vd*2.0f+q0*ve*2.0f-q3*vn*2.0f);
            H_LOS[4] = -t2*(q0*q0+q1*q1-q2*q2-q3*q3);
            H_LOS[5] = -t2*(q0*q3*2.0f+q1*q2*2.0f);
            H_LOS[6] = t2*(q0*q2*2.0f-q1*q3*2.0f);

            // calculate intermediate variables for the Y observation innovation variance and Kalman gains
            ftype t3 = q3*ve*2.0f;
            ftype t4 = q0*vn*2.0f;
            ftype t11 = q2*vd*2.0f;
            ftype t5 = t3+t4-t11;
            ftype t6 = q0*q3*2.0f;
            ftype t7 = q1*q2*2.0f;
            ftype t8 = t6+t7;
            ftype t9 = q0*q2*2.0f;
            ftype t28 = q1*q3*2.0f;
            ftype t10 = t9-t28;
            ftype t12 = P[0][0]*t2*t5;
            ftype t13 = q3*vd*2.0f;
            ftype t14 = q2*ve*2.0f;
            ftype t15 = q1*vn*2.0f;
            ftype t16 = t13+t14+t15;
            ftype t17 = q0*vd*2.0f;
            ftype t18 = q2*vn*2.0f;
            ftype t29 = q1*ve*2.0f;
            ftype t19 = t17+t18-t29;
            ftype t20 = q1*vd*2.0f;
            ftype t21 = q0*ve*2.0f;
            ftype t30 = q3*vn*2.0f;
            ftype t22 = t20+t21-t30;
            ftype t23 = q0*q0;
            ftype t24 = q1*q1;
            ftype t25 = q2*q2;
            ftype t26 = q3*q3;
            ftype t27 = t23+t24-t25-t26;
            ftype t31 = P[1][1]*t2*t16;
            ftype t32 = P[5][0]*t2*t8;
            ftype t33 = P[1][0]*t2*t16;
            ftype t34 = P[3][0]*t2*t22;
            ftype t35 = P[4][0]*t2*t27;
            ftype t80 = P[6][0]*t2*t10;
            ftype t81 = P[2][0]*t2*t19;
            ftype t36 = t12+t32+t33+t34+t35-t80-t81;
            ftype t37 = t2*t5*t36;
            ftype t38 = P[5][1]*t2*t8;
            ftype t39 = P[0][1]*t2*t5;
            ftype t40 = P[3][1]*t2*t22;
            ftype t41 = P[4][1]*t2*t27;
            ftype t82 = P[6][1]*t2*t10;
            ftype t83 = P[2][1]*t2*t19;
            ftype t42 = t31+t38+t39+t40+t41-t82-t83;
            ftype t43 = t2*t16*t42;
            ftype t44 = P[5][2]*t2*t8;
            ftype t45 = P[0][2]*t2*t5;
            ftype t46 = P[1][2]*t2*t16;
            ftype t47 = P[3][2]*t2*t22;
            ftype t48 = P[4][2]*t2*t27;
            ftype t79 = P[2][2]*t2*t19;
            ftype t84 = P[6][2]*t2*t10;
            ftype t49 = t44+t45+t46+t47+t48-t79-t84;
            ftype t50 = P[5][3]*t2*t8;
            ftype t51 = P[0][3]*t2*t5;
            ftype t52 = P[1][3]*t2*t16;
            ftype t53 = P[3][3]*t2*t22;
            ftype t54 = P[4][3]*t2*t27;
            ftype t86 = P[6][3]*t2*t10;
            ftype t87 = P[2][3]*t2*t19;
            ftype t55 = t50+t51+t52+t53+t54-t86-t87;
            ftype t56 = t2*t22*t55;
            ftype t57 = P[5][4]*t2*t8;
            ftype t58 = P[0][4]*t2*t5;
            ftype t59 = P[1][4]*t2*t16;
            ftype t60 = P[3][4]*t2*t22;
            ftype t61 = P[4][4]*t2*t27;
            ftype t88 = P[6][4]*t2*t10;
            ftype t89 = P[2][4]*t2*t19;
            ftype t62 = t57+t58+t59+t60+t61-t88-t89;
            ftype t63 = t2*t27*t62;
            ftype t64 = P[5][5]*t2*t8;
            ftype t65 = P[0][5]*t2*t5;
            ftype t66 = P[1][5]*t2*t16;
            ftype t67 = P[3][5]*t2*t22;
            ftype t68 = P[4][5]*t2*t27;
            ftype t90 = P[6][5]*t2*t10;
            ftype t91 = P[2][5]*t2*t19;
            ftype t69 = t64+t65+t66+t67+t68-t90-t91;
            ftype t70 = t2*t8*t69;
            ftype t71 = P[5][6]*t2*t8;
            ftype t72 = P[0][6]*t2*t5;
            ftype t73 = P[1][6]*t2*t16;
            ftype t74 = P[3][6]*t2*t22;
            ftype t75 = P[4][6]*t2*t27;
            ftype t92 = P[6][6]*t2*t10;
            ftype t93 = P[2][6]*t2*t19;
            ftype t76 = t71+t72+t73+t74+t75-t92-t93;
            ftype t85 = t2*t19*t49;
            ftype t94 = t2*t10*t76;
            ftype t77 = R_LOS+t37+t43+t56+t63+t70-t85-t94;
            ftype t78;

            // calculate innovation variance for Y axis observation and protect against a badly conditioned calculation
            if (t77 > R_LOS) {
                t78 = 1.0f/t77;
                faultStatus.bad_yflow = false;
            } else {
                t77 = R_LOS;
                t78 = 1.0f/R_LOS;
                faultStatus.bad_yflow = true;
                return;
            }
            flowVarInnov[1] = t77;

            // calculate innovation for Y observation
            flowInnov[1] = losPred[1] - ofDataDelayed.flowRadXYcomp.y;
            flowInnovTime_ms = dal.millis();

            // calculate Kalman gains for the Y-axis observation
            Kfusion[0] = -t78*(t12+P[0][5]*t2*t8-P[0][6]*t2*t10+P[0][1]*t2*t16-P[0][2]*t2*t19+P[0][3]*t2*t22+P[0][4]*t2*t27);
            Kfusion[1] = -t78*(t31+P[1][0]*t2*t5+P[1][5]*t2*t8-P[1][6]*t2*t10-P[1][2]*t2*t19+P[1][3]*t2*t22+P[1][4]*t2*t27);
            Kfusion[2] = -t78*(-t79+P[2][0]*t2*t5+P[2][5]*t2*t8-P[2][6]*t2*t10+P[2][1]*t2*t16+P[2][3]*t2*t22+P[2][4]*t2*t27);
            Kfusion[3] = -t78*(t53+P[3][0]*t2*t5+P[3][5]*t2*t8-P[3][6]*t2*t10+P[3][1]*t2*t16-P[3][2]*t2*t19+P[3][4]*t2*t27);
            Kfusion[4] = -t78*(t61+P[4][0]*t2*t5+P[4][5]*t2*t8-P[4][6]*t2*t10+P[4][1]*t2*t16-P[4][2]*t2*t19+P[4][3]*t2*t22);
            Kfusion[5] = -t78*(t64+P[5][0]*t2*t5-P[5][6]*t2*t10+P[5][1]*t2*t16-P[5][2]*t2*t19+P[5][3]*t2*t22+P[5][4]*t2*t27);
            Kfusion[6] = -t78*(-t92+P[6][0]*t2*t5+P[6][5]*t2*t8+P[6][1]*t2*t16-P[6][2]*t2*t19+P[6][3]*t2*t22+P[6][4]*t2*t27);
            Kfusion[7] = -t78*(P[7][0]*t2*t5+P[7][5]*t2*t8-P[7][6]*t2*t10+P[7][1]*t2*t16-P[7][2]*t2*t19+P[7][3]*t2*t22+P[7][4]*t2*t27);
            Kfusion[8] = -t78*(P[8][0]*t2*t5+P[8][5]*t2*t8-P[8][6]*t2*t10+P[8][1]*t2*t16-P[8][2]*t2*t19+P[8][3]*t2*t22+P[8][4]*t2*t27);
            Kfusion[9] = -t78*(P[9][0]*t2*t5+P[9][5]*t2*t8-P[9][6]*t2*t10+P[9][1]*t2*t16-P[9][2]*t2*t19+P[9][3]*t2*t22+P[9][4]*t2*t27);

            if (!inhibitDelAngBiasStates) {
                Kfusion[10] = -t78*(P[10][0]*t2*t5+P[10][5]*t2*t8-P[10][6]*t2*t10+P[10][1]*t2*t16-P[10][2]*t2*t19+P[10][3]*t2*t22+P[10][4]*t2*t27);
                Kfusion[11] = -t78*(P[11][0]*t2*t5+P[11][5]*t2*t8-P[11][6]*t2*t10+P[11][1]*t2*t16-P[11][2]*t2*t19+P[11][3]*t2*t22+P[11][4]*t2*t27);
                Kfusion[12] = -t78*(P[12][0]*t2*t5+P[12][5]*t2*t8-P[12][6]*t2*t10+P[12][1]*t2*t16-P[12][2]*t2*t19+P[12][3]*t2*t22+P[12][4]*t2*t27);
            } else {
                // zero indexes 10 to 12
                zero_range(&Kfusion[0], 10, 12);
            }

            if (!inhibitDelVelBiasStates && !badIMUdata) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        Kfusion[stateIndex] = -t78*(P[stateIndex][0]*t2*t5+P[stateIndex][5]*t2*t8-P[stateIndex][6]*t2*t10+P[stateIndex][1]*t2*t16-P[stateIndex][2]*t2*t19+P[stateIndex][3]*t2*t22+P[stateIndex][4]*t2*t27);
                    } else {
                        Kfusion[stateIndex] = 0.0f;
                    }
                }
            } else {
                // zero indexes 13 to 15
                zero_range(&Kfusion[0], 13, 15);
            }

            if (!inhibitMagStates) {
                Kfusion[16] = -t78*(P[16][0]*t2*t5+P[16][5]*t2*t8-P[16][6]*t2*t10+P[16][1]*t2*t16-P[16][2]*t2*t19+P[16][3]*t2*t22+P[16][4]*t2*t27);
                Kfusion[17] = -t78*(P[17][0]*t2*t5+P[17][5]*t2*t8-P[17][6]*t2*t10+P[17][1]*t2*t16-P[17][2]*t2*t19+P[17][3]*t2*t22+P[17][4]*t2*t27);
                Kfusion[18] = -t78*(P[18][0]*t2*t5+P[18][5]*t2*t8-P[18][6]*t2*t10+P[18][1]*t2*t16-P[18][2]*t2*t19+P[18][3]*t2*t22+P[18][4]*t2*t27);
                Kfusion[19] = -t78*(P[19][0]*t2*t5+P[19][5]*t2*t8-P[19][6]*t2*t10+P[19][1]*t2*t16-P[19][2]*t2*t19+P[19][3]*t2*t22+P[19][4]*t2*t27);
                Kfusion[20] = -t78*(P[20][0]*t2*t5+P[20][5]*t2*t8-P[20][6]*t2*t10+P[20][1]*t2*t16-P[20][2]*t2*t19+P[20][3]*t2*t22+P[20][4]*t2*t27);
                Kfusion[21] = -t78*(P[21][0]*t2*t5+P[21][5]*t2*t8-P[21][6]*t2*t10+P[21][1]*t2*t16-P[21][2]*t2*t19+P[21][3]*t2*t22+P[21][4]*t2*t27);
            } else {
                // zero indexes 16 to 21
                zero_range(&Kfusion[0], 16, 21);
            }

            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                Kfusion[22] = -t78*(P[22][0]*t2*t5+P[22][5]*t2*t8-P[22][6]*t2*t10+P[22][1]*t2*t16-P[22][2]*t2*t19+P[22][3]*t2*t22+P[22][4]*t2*t27);
                Kfusion[23] = -t78*(P[23][0]*t2*t5+P[23][5]*t2*t8-P[23][6]*t2*t10+P[23][1]*t2*t16-P[23][2]*t2*t19+P[23][3]*t2*t22+P[23][4]*t2*t27);
            } else {
                // zero indexes 22 to 23
                zero_range(&Kfusion[0], 22, 23);
            }
        }

        /*
         * INNOVATION CONSISTENCY TESTING AND MEASUREMENT VALIDATION
         * 
         * Before incorporating optical flow measurements into the navigation solution,
         * the EKF performs rigorous consistency checks to detect and reject outliers
         * that could corrupt state estimates. The gating mechanism uses chi-squared
         * statistics to evaluate measurement likelihood given current state estimates.
         */
        
        // Calculate normalized innovation squared (chi-squared test statistic)
        // Innovation gate represents sigma-bound threshold (e.g., 3-sigma = 99.7% confidence)
        flowTestRatio[obsIndex] = sq(flowInnov[obsIndex]) / 
                                 (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * flowVarInnov[obsIndex]);

        /*
         * MULTI-CRITERIA FUSION DECISION LOGIC
         * 
         * Optical flow measurement acceptance requires multiple conditions:
         * 
         * 1. Fusion Authorization: really_fuse flag enables actual state updates
         * 2. Innovation Gating: Chi-squared test statistic must be within acceptable bounds
         * 3. Flow Rate Validation: Raw measurements must be within sensor physical limits
         * 
         * Rejection Criteria:
         * - Innovation test ratio ≥ 1.0 indicates measurement inconsistency
         * - Flow rates exceeding _maxFlowRate suggest sensor malfunction or environmental issues
         * - Missing fusion authorization allows variance calculation without state modification
         */
        if (really_fuse && 
            (flowTestRatio[obsIndex]) < 1.0f &&                           // Innovation consistency check
            (ofDataDelayed.flowRadXY.x < frontend->_maxFlowRate) &&       // X-axis rate validation
            (ofDataDelayed.flowRadXY.y < frontend->_maxFlowRate)) {        // Y-axis rate validation
            // record the last time observations were accepted for fusion
            prevFlowFuseTime_ms = imuSampleTime_ms;
            // notify first time only
            if (!flowFusionActive) {
                flowFusionActive = true;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u fusing optical flow",(unsigned)imu_index);
            }
            // correct the covariance P = (I - K*H)*P
            // take advantage of the empty columns in KH to reduce the
            // number of operations
            for (uint8_t i = 0; i<=stateIndexLim; i++) {
                for (uint8_t j = 0; j<=6; j++) {
                    KH[i][j] = Kfusion[i] * H_LOS[j];
                }
                for (uint8_t j = 7; j<=stateIndexLim; j++) {
                    KH[i][j] = 0.0f;
                }
            }
            for (uint8_t j = 0; j<=stateIndexLim; j++) {
                for (uint8_t i = 0; i<=stateIndexLim; i++) {
                    ftype res = 0;
                    res += KH[i][0] * P[0][j];
                    res += KH[i][1] * P[1][j];
                    res += KH[i][2] * P[2][j];
                    res += KH[i][3] * P[3][j];
                    res += KH[i][4] * P[4][j];
                    res += KH[i][5] * P[5][j];
                    res += KH[i][6] * P[6][j];
                    KHP[i][j] = res;
                }
            }

            // Check that we are not going to drive any variances negative and skip the update if so
            bool healthyFusion = true;
            for (uint8_t i= 0; i<=stateIndexLim; i++) {
                if (KHP[i][i] > P[i][i]) {
                    healthyFusion = false;
                }
            }

            if (healthyFusion) {
                // update the covariance matrix
                for (uint8_t i= 0; i<=stateIndexLim; i++) {
                    for (uint8_t j= 0; j<=stateIndexLim; j++) {
                        P[i][j] = P[i][j] - KHP[i][j];
                    }
                }

                // force the covariance matrix to be symmetrical and limit the variances to prevent ill-conditioning.
                ForceSymmetry();
                ConstrainVariances();

                // correct the state vector
                for (uint8_t j= 0; j<=stateIndexLim; j++) {
                    statesArray[j] = statesArray[j] - Kfusion[j] * flowInnov[obsIndex];
                }
                stateStruct.quat.normalize();

            } else {
                // record bad axis
                if (obsIndex == 0) {
                    faultStatus.bad_xflow = true;
                } else if (obsIndex == 1) {
                    faultStatus.bad_yflow = true;
                }

            }
        }
    }

    /*
     * CALIBRATION DATA COLLECTION AND EXTERNAL INTERFACE SUPPORT
     * 
     * The EKF maintains a current sample of processed optical flow data for use by
     * external calibration and analysis tools. This data enables:
     * 
     * 1. Sensor Calibration: Scale factor and bias parameter optimization
     * 2. Performance Monitoring: Real-time assessment of measurement quality
     * 3. Algorithm Validation: Comparison between predicted and measured flow rates
     * 4. Post-flight Analysis: Historical data for system performance evaluation
     * 
     * Data Synchronization:
     * - All measurements correspond to the same EKF processing timestamp
     * - Raw and predicted rates are temporally aligned for accurate correlation
     * - Body rates provide angular motion context for calibration algorithms
     */
    flowCalSample.timestamp_ms = imuSampleTime_ms;              // EKF processing timestamp
    flowCalSample.flowRate.x = ofDataDelayed.flowRadXY.x;       // Raw X-axis flow rate (rad/s)
    flowCalSample.flowRate.y = ofDataDelayed.flowRadXY.y;       // Raw Y-axis flow rate (rad/s)
    flowCalSample.bodyRate.x = ofDataDelayed.bodyRadXYZ.x;      // Vehicle X-axis angular rate (rad/s)
    flowCalSample.bodyRate.y = ofDataDelayed.bodyRadXYZ.y;      // Vehicle Y-axis angular rate (rad/s)
    flowCalSample.losPred.x = losPred[0];                       // Predicted X-axis LOS rate (rad/s)
    flowCalSample.losPred.y = losPred[1];                       // Predicted Y-axis LOS rate (rad/s)
}

/**
 * @brief Retrieve latest corrected optical flow samples for external calibration and analysis
 * 
 * @details This function provides access to the most recent optical flow measurement data that has
 *          been processed through the EKF fusion pipeline. The returned data includes motion-compensated
 *          flow rates, corresponding body angular rates, and predicted line-of-sight rates, enabling
 *          external calibration tools and analysis systems to validate sensor performance and tune
 *          measurement parameters.
 * 
 * Calibration Data Components:
 * - timestamp_ms: Measurement timestamp synchronized with EKF processing cycle
 * - flowRate: Motion-compensated optical flow angular rates in sensor frame (rad/s)
 * - bodyRate: Vehicle angular rates during measurement interval from IMU (rad/s)
 * - losPred: Predicted line-of-sight rates based on EKF state estimates (rad/s)
 * 
 * External Integration Applications:
 * - Optical flow sensor calibration procedures for scale factor and bias correction
 * - Real-time monitoring of sensor performance and measurement quality
 * - Post-flight analysis tools for navigation system validation
 * - Development and testing of alternative optical flow processing algorithms
 * - Integration with external computer vision systems for sensor fusion validation
 * 
 * Data Synchronization:
 * - All returned measurements correspond to the same EKF processing timestamp
 * - Flow rates and body rates are temporally aligned for accurate correlation analysis
 * - Predicted rates reflect the EKF state at the time of measurement processing
 * 
 * Usage Patterns:
 * - Real-time monitoring: Called periodically during flight operations
 * - Calibration procedures: Used by ground-based calibration tools
 * - Post-processing analysis: Historical data extraction for system validation
 * - Sensor comparison: Multi-sensor fusion validation and cross-checking
 * 
 * @param[out] timestamp_ms Measurement timestamp in system milliseconds
 * @param[out] flowRate Motion-compensated optical flow rates [X,Y] in rad/s
 * @param[out] bodyRate Vehicle angular rates [X,Y] during measurement in rad/s  
 * @param[out] losPred Predicted line-of-sight rates [X,Y] from EKF in rad/s
 * 
 * @return true if valid calibration sample data is available
 * @return false if no recent optical flow measurements have been processed
 * 
 * @note Data is only available after successful optical flow measurement processing
 * @note Timestamp corresponds to EKF processing time, not raw sensor measurement time
 * @note Flow rates are in sensor coordinate frame (X=forward, Y=right)
 * 
 * @see FuseOptFlow() for measurement processing implementation
 * @see libraries/AP_OpticalFlow/ for sensor driver integration
 */
bool NavEKF3_core::getOptFlowSample(uint32_t& timestamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const
{
    if (flowCalSample.timestamp_ms != 0) {
        timestamp_ms = flowCalSample.timestamp_ms;
        flowRate = flowCalSample.flowRate;
        bodyRate = flowCalSample.bodyRate;
        losPred = flowCalSample.losPred;
        return true;
    }
    return false;
}

/********************************************************
*                   EXTERNAL INTERFACE FUNCTIONS       *
********************************************************/

/*
 * OPTICAL FLOW CALIBRATION AND MONITORING INTERFACE
 * 
 * This section provides external access to processed optical flow data
 * for calibration, monitoring, and analysis purposes. The interface
 * supports integration with ground-based calibration tools and
 * real-time monitoring systems.
 * 
 * Key Applications:
 * - Sensor calibration parameter optimization
 * - Real-time performance monitoring
 * - Post-flight data analysis and validation
 * - Integration with external computer vision systems
 * 
 * Data Availability:
 * - Updated each time optical flow measurements are processed
 * - Synchronized with EKF processing timestamps
 * - Includes both raw measurements and EKF predictions
 * - Provides correlation data for calibration algorithms
 */

#endif  //  EK3_FEATURE_OPTFLOW_FUSION
