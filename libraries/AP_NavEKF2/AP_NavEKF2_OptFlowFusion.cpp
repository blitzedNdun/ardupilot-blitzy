/**
 * @file AP_NavEKF2_OptFlowFusion.cpp
 * @brief Extended Kalman Filter optical flow sensor fusion implementation
 * 
 * @details This file implements optical flow sensor fusion algorithms for the ArduPilot
 *          Navigation Extended Kalman Filter (EKF2). It provides visual odometry integration,  
 *          terrain height estimation, and coordinate transformations necessary for accurate
 *          position estimation using optical flow measurements.
 *          
 *          The implementation supports:
 *          - Motion-compensated optical flow rate fusion
 *          - Single-state terrain offset estimation using optical flow and range finder data
 *          - Gimbal compensation and vehicle dynamics integration
 *          - Flow measurement validation and quality assessment
 *          
 * @warning Optical flow sensors have significant limitations:
 *          - Require sufficient lighting and surface texture for reliable operation
 *          - Performance degrades over featureless surfaces (water, snow, plain surfaces)
 *          - Limited operational height range (typically 0.1m to 8m above ground)
 *          - Sensitive to camera focus, exposure, and lens cleanliness
 *          - Cannot provide absolute position reference without additional sensors
 *          
 * @note This implementation assumes:
 *       - Optical flow sensor mounted facing downward with known body frame offset
 *       - Flow measurements are angular rates (rad/s) about sensor X and Y axes
 *       - Gyro-compensated flow data available from sensor
 *       - Valid terrain height estimate for navigation fusion
 *       
 * @author ArduPilot Development Team
 * @date 2016-2024
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_OptFlowFusion.cpp
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

#include "AP_NavEKF2.h"
#include "AP_NavEKF2_core.h"

extern const AP_HAL::HAL& hal;

/********************************************************
*                   RESET FUNCTIONS                     *
********************************************************/

/********************************************************
*                   FUSE MEASURED_DATA                  *
********************************************************/

/**
 * @brief Select and coordinate optical flow measurement fusion into the navigation filter
 * 
 * @details This function serves as the main coordinator for optical flow data fusion,
 *          managing the timing and sequencing of flow measurements, terrain estimation,
 *          and navigation updates. It implements quality checks, timing coordination
 *          with other sensors, and determines when flow data is suitable for fusion.
 *          
 *          The function performs several critical operations:
 *          1. Timing coordination with magnetometer fusion to prevent computational overload
 *          2. Data validity checks for flow measurements and terrain estimates
 *          3. Vehicle attitude checks to ensure reliable flow measurements
 *          4. Pre-flight height validation for focus and measurement quality
 *          5. Coordination between terrain estimation and navigation fusion modes
 *          
 * @warning Flow fusion timing coordination is critical:
 *          - Delayed fusion when magnetometer fusion occurs on same timestep
 *          - Only one timing slip allowed to prevent measurement loss
 *          - Filter running faster than 200Hz may require fusion delays
 *          
 * @note Flow measurement quality constraints:
 *       - Flow data valid for 1000ms after last measurement
 *       - Terrain offset valid for 5000ms (or always valid with range finder height reference)
 *       - Minimum tilt angle required (DCM33FlowMin) for reliable measurements
 *       - Minimum height above ground (0.5m) required for acceptable focus
 *       
 * @see EstimateTerrainOffset() for terrain height estimation details
 * @see FuseOptFlow() for navigation fusion implementation
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_OptFlowFusion.cpp:SelectFlowFusion()
 */
void NavEKF2_core::SelectFlowFusion()
{
    /**
     * Timing Coordination and Computational Load Management
     * 
     * The EKF runs at high rates (up to 8kHz) and must carefully manage computational
     * load to maintain real-time performance. Optical flow fusion is computationally
     * intensive due to complex Jacobian calculations and matrix operations.
     */
    
    // Check if the magnetometer has been fused on that time step and the filter is running at faster than 200 Hz
    // If so, don't fuse measurements on this time step to reduce frame over-runs
    // Only allow one time slip to prevent high rate magnetometer data preventing fusion of other measurements
    if (magFusePerformed && dtIMUavg < 0.005f && !optFlowFusionDelayed) {
        optFlowFusionDelayed = true;
        return;
    } else {
        optFlowFusionDelayed = false;
    }

    /**
     * Optical Flow Data Validation and Quality Assessment
     * 
     * Multiple validation checks ensure flow measurements are reliable for navigation:
     * 1. Temporal validity - measurements must be recent enough to be useful
     * 2. Terrain state validity - terrain height estimate must be current
     * 3. Vehicle attitude constraints - excessive tilt degrades flow measurement accuracy
     * 4. Height above ground validation - ensures adequate focus and measurement quality
     */
    
    // Perform Data Checks
    // Check if the optical flow data is still valid (within 1 second)
    // @note: Flow measurements become unreliable after 1 second due to vehicle motion
    flowDataValid = ((imuSampleTime_ms - flowValidMeaTime_ms) < 1000);
    
    // check is the terrain offset estimate is still valid - if we are using range finder as the main height reference, the ground is assumed to be at 0
    // @note: Terrain estimates valid for 5 seconds, or always valid when using rangefinder height source
    // @warning: Invalid terrain estimates can cause significant navigation errors
    gndOffsetValid = ((imuSampleTime_ms - gndHgtValidTime_ms) < 5000) || (activeHgtSource == HGT_SOURCE_RNG);
    
    // Perform tilt check - excessive vehicle tilt reduces flow measurement accuracy
    // @param DCM33FlowMin: Minimum Z-axis cosine for reliable flow measurements (typically 0.7 = ~45° max tilt)
    // @warning: Flying at steep angles degrades optical flow accuracy due to perspective distortion
    bool tiltOK = (prevTnb.c.z > frontend->DCM33FlowMin);
    
    // Constrain measurements to zero if takeoff is not detected and the height above ground
    // is insufficient to achieve acceptable focus. This allows the vehicle to be picked up
    // and carried to test optical flow operation
    // @note: Minimum 0.5m height required for adequate camera focus and flow measurement quality
    // @warning: Close-range flow measurements may be unreliable due to focus and perspective issues
    if (!takeOffDetected && ((terrainState - stateStruct.position.z) < 0.5f)) {
        ofDataDelayed.flowRadXYcomp.zero();
        ofDataDelayed.flowRadXY.zero();
        flowDataValid = true;
    }

    /**
     * Terrain Height Estimation Using Single-State EKF
     * 
     * A separate single-state Extended Kalman Filter estimates terrain height by fusing
     * optical flow measurements and range finder data. This provides the terrain reference
     * required for converting flow angular rates to linear velocities.
     */
    
    // if have valid flow or range measurements, fuse data into a 1-state EKF to estimate terrain height
    // @note: Terrain estimation requires either flow data (FLOW_USE_TERRAIN mode) or range finder data
    // @warning: Accurate terrain estimation is critical for reliable flow-based navigation
    if (((flowDataToFuse && (frontend->_flowUse == FLOW_USE_TERRAIN)) || rangeDataToFuse) && tiltOK) {
        // Estimate the terrain offset (runs a one state EKF)
        // @see EstimateTerrainOffset() for detailed terrain height estimation algorithm
        EstimateTerrainOffset();
    }

    /**
     * Main Navigation Filter Optical Flow Fusion
     * 
     * When configured for navigation use, optical flow measurements are fused into the
     * main 24-state EKF to provide velocity and position updates. This requires a valid
     * terrain height estimate and appropriate measurement noise characterization.
     */
    
    // Fuse optical flow data into the main filter
    if (flowDataToFuse && tiltOK) {
        if (frontend->_flowUse == FLOW_USE_NAV) {
            // Set the flow noise used by the fusion processes
            // @param _flowNoise: User-configurable flow measurement noise (rad/s)
            // @note: Minimum noise floor of 0.05 rad/s prevents filter overconfidence
            // @warning: Incorrect noise tuning can cause filter instability or poor performance
            R_LOS = sq(MAX(frontend->_flowNoise, 0.05f));
            
            // Fuse the optical flow X and Y axis data into the main filter sequentially
            // @see FuseOptFlow() for detailed navigation fusion implementation
            // @note: Sequential X/Y fusion assumes uncorrelated measurement errors
            FuseOptFlow();
        }
        // reset flag to indicate that no new flow data is available for fusion
        flowDataToFuse = false;
    }
}

/**
 * @brief Estimate terrain height offset using a single-state Extended Kalman Filter
 * 
 * @details This function implements a specialized single-state EKF dedicated to estimating
 *          the terrain height relative to the navigation frame origin. The filter fuses
 *          motion-compensated optical flow rates and range finder measurements to maintain
 *          an accurate terrain height estimate required for optical flow navigation.
 *          
 *          The terrain estimator operates independently of the main navigation filter,
 *          providing robustness against main filter reset events and enabling different
 *          sensor fusion strategies for terrain versus navigation state estimation.
 *          
 *          Mathematical Foundation:
 *          - State: terrain height (m) in navigation frame
 *          - Process model: terrain height changes due to vehicle horizontal motion over varying terrain
 *          - Observation model: range measurements and optical flow rates related to terrain distance
 *          
 *          Key Features:
 *          - Motion compensation using vehicle velocity and attitude
 *          - Terrain gradient uncertainty modeling
 *          - Range finder and optical flow sensor fusion
 *          - Innovation consistency testing and outlier rejection
 *          - Automatic measurement quality assessment
 *          
 * @warning Terrain Estimation Limitations and Safety Considerations:
 *          - Assumes relatively flat terrain with gradual height changes
 *          - Performance degrades over steep terrain or cliffs
 *          - Requires sufficient vehicle horizontal velocity for flow observability
 *          - May drift without absolute height references (GPS, barometer)
 *          - Range finder measurements can be affected by vegetation, obstacles
 *          
 * @note Algorithm Requirements:
 *       - Minimum horizontal velocity (5 m/s) for reliable flow fusion
 *       - Valid attitude estimate for coordinate transformations  
 *       - Flow measurements within rate limits to prevent outlier fusion
 *       - Terrain gradient model parameterized by _terrGradMax
 *       
 * @param terrainState: Current terrain height estimate (m) - modified by this function
 * @param Popt: Terrain height estimate covariance (m²) - updated by this function
 * 
 * Equations generated using: https://github.com/PX4/ecl/tree/master/EKF/matlab/scripts/Terrain%20Estimator
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_OptFlowFusion.cpp:EstimateTerrainOffset()
 */
void NavEKF2_core::EstimateTerrainOffset()
{
    /**
     * Terrain Estimation Observability and Data Quality Checks
     * 
     * Optical flow provides range-scaled velocity information, making terrain height
     * estimation an under-constrained problem without sufficient vehicle motion.
     * Multiple conditions must be satisfied for reliable terrain estimation.
     */
    
    // horizontal velocity squared - used for observability assessment
    // @note: Flow measurements provide velocity/range ratio, requiring motion for terrain observability
    ftype velHorizSq = sq(stateStruct.velocity.x) + sq(stateStruct.velocity.y);

    // don't fuse flow data if LOS rate is misaligned, without GPS, or insufficient velocity, as it is poorly observable
    // don't fuse flow data if it exceeds validity limits
    // don't update terrain offset if ground is being used as the zero height datum in the main filter
    // @warning: Flow fusion requires minimum 5 m/s horizontal velocity (25.0 m²/s²) for reliable terrain estimation
    // @note: GPS must be available to prevent terrain estimate drift from affecting main navigation
    // @param _maxFlowRate: Maximum allowable flow rate to reject outlier measurements (typically 2.5 rad/s)
    bool cantFuseFlowData = ((frontend->_flowUse != FLOW_USE_TERRAIN)
    || gpsNotAvailable                                                      // GPS required for absolute position reference
    || PV_AidingMode == AID_RELATIVE                                       // Relative navigation mode incompatible
    || velHorizSq < 25.0f                                                  // Minimum 5 m/s horizontal velocity required
    || (MAX(ofDataDelayed.flowRadXY[0],ofDataDelayed.flowRadXY[1]) > frontend->_maxFlowRate));  // Reject excessive flow rates

    if ((!rangeDataToFuse && cantFuseFlowData) || (activeHgtSource == HGT_SOURCE_RNG)) {
        // skip update - insufficient data or range finder used as primary height source
        inhibitGndState = true;
    } else {
        inhibitGndState = false;
        // record the time we last updated the terrain offset state
        gndHgtValidTime_ms = imuSampleTime_ms;

        /**
         * Terrain State Covariance Propagation Model
         * 
         * The terrain height uncertainty grows due to two primary factors:
         * 1. Terrain gradient uncertainty as the vehicle moves horizontally
         * 2. Vehicle vertical velocity uncertainty affecting height estimates
         * 
         * This implements a random walk model for terrain height changes
         * based on distance traveled and expected terrain gradient variations.
         */
        
        // propagate ground position state noise each time this is called using the difference in position since the last observations and an RMS gradient assumption
        // limit distance to prevent initialisation after bad gps causing bad numerical conditioning
        // @note: Distance limit prevents excessive covariance growth after GPS outages
        // @param 100.0f: Maximum distance squared (100 m²) to prevent numerical issues
        ftype distanceTravelledSq = sq(stateStruct.position[0] - prevPosN) + sq(stateStruct.position[1] - prevPosE);
        distanceTravelledSq = MIN(distanceTravelledSq, 100.0f);
        prevPosN = stateStruct.position[0];
        prevPosE = stateStruct.position[1];

        // in addition to a terrain gradient error model, we also have the growth in uncertainty due to the copters vertical velocity
        // @param _terrGradMax: Maximum expected terrain gradient (typically 0.1 = 10% grade)
        // @param P[5][5]: Vertical velocity variance from main EKF state covariance
        // @note: Time limit prevents excessive covariance growth during computation delays
        ftype timeLapsed = MIN(0.001f * (imuSampleTime_ms - timeAtLastAuxEKF_ms), 1.0f);
        ftype Pincrement = (distanceTravelledSq * sq(frontend->_terrGradMax)) + sq(timeLapsed)*P[5][5];
        Popt += Pincrement;
        timeAtLastAuxEKF_ms = imuSampleTime_ms;

        /**
         * Range Finder Measurement Fusion for Terrain Estimation
         * 
         * Range finder measurements provide direct observation of distance to terrain,
         * which when combined with vehicle attitude, gives terrain height in navigation frame.
         * This measurement has low noise but limited range and can be affected by obstacles.
         */
        
        // fuse range finder data
        if (rangeDataToFuse) {
            // predict range measurement based on current terrain estimate and vehicle position/attitude
            // @note: Range = (terrain_height - vehicle_height) / cos(tilt_angle)
            // @param rngOnGnd: Minimum range when vehicle is on ground (sensor mounting height)
            // @warning: Excessive vehicle tilt can cause large range prediction errors
            ftype predRngMeas = MAX((terrainState - stateStruct.position[2]),rngOnGnd) / prevTnb.c.z;

            /**
             * Range Finder Measurement Jacobian and Kalman Gain Calculation
             * 
             * The range measurement relates to terrain height through vehicle attitude.
             * The measurement Jacobian describes how terrain height changes affect
             * the predicted range measurement.
             */
            
            // Copy required states to local variable names
            ftype q0 = stateStruct.quat[0]; // quaternion scalar component at measurement time
            ftype q1 = stateStruct.quat[1]; // quaternion vector component X at measurement time  
            ftype q2 = stateStruct.quat[2]; // quaternion vector component Y at measurement time
            ftype q3 = stateStruct.quat[3]; // quaternion vector component Z at measurement time

            // Set range finder measurement noise variance. TODO make this a function of range and tilt to allow for sensor, alignment and AHRS errors
            // @param _rngNoise: Range finder measurement standard deviation (m)
            // @note: Noise should ideally vary with range and vehicle tilt for optimal filter performance
            // @warning: Underestimating noise can cause filter overconfidence and instability
            ftype R_RNG = frontend->_rngNoise.get();

            // calculate Kalman gain for terrain height update
            // @note: SK_RNG represents the Z-axis cosine term from attitude quaternion
            // @warning: Near-vertical attitudes (SK_RNG ≈ 0) can cause numerical issues
            ftype SK_RNG = sq(q0) - sq(q1) - sq(q2) + sq(q3);  // cos(tilt) term from quaternion
            ftype K_RNG = Popt/(SK_RNG*(R_RNG + Popt/sq(SK_RNG)));

            // Calculate the innovation variance for data logging and consistency testing
            // @note: Innovation variance includes both measurement noise and state uncertainty
            varInnovRng = (R_RNG + Popt/sq(SK_RNG));

            // constrain terrain height to be below the vehicle to prevent unphysical estimates
            // @param rngOnGnd: Sensor mounting height above ground when vehicle is landed
            // @warning: This constraint may mask terrain estimation errors in some conditions
            terrainState = MAX(terrainState, stateStruct.position[2] + rngOnGnd);

            // Calculate the measurement innovation (prediction error)
            // @note: Positive innovation means measured range is less than predicted (terrain higher than expected)
            innovRng = predRngMeas - rangeDataDelayed.rng;

            /**
             * Innovation Consistency Testing for Outlier Rejection
             * 
             * The chi-squared test compares the innovation magnitude to expected variation.
             * Large innovations indicate measurement outliers or model errors that should
             * not be fused to prevent filter corruption.
             */
            
            // calculate the innovation consistency test ratio
            // @param _rngInnovGate: Innovation gate threshold (typically 5 sigma)
            // @note: Test ratio > 1.0 indicates measurement inconsistent with current estimate
            // @warning: Overly strict gates may reject valid measurements in dynamic conditions
            auxRngTestRatio = sq(innovRng) / (sq(MAX(0.01f * (ftype)frontend->_rngInnovGate, 1.0f)) * varInnovRng);

            // Check the innovation test ratio and don't fuse if too large
            if (auxRngTestRatio < 1.0f) {
                /**
                 * Terrain State and Covariance Update using Kalman Filter Equations
                 * 
                 * When the innovation consistency test passes, update both the terrain
                 * height estimate and its associated uncertainty using standard EKF equations.
                 */
                
                // correct the state using Kalman gain and innovation
                terrainState -= K_RNG * innovRng;

                // constrain the state to remain physically reasonable
                terrainState = MAX(terrainState, stateStruct.position[2] + rngOnGnd);

                // correct the covariance using standard EKF update equation: P = P - K*H*P
                // @note: This specific form exploits the scalar nature of the terrain state
                Popt = Popt - sq(Popt)/(SK_RNG*(R_RNG + Popt/sq(SK_RNG))*(sq(q0) - sq(q1) - sq(q2) + sq(q3)));

                // prevent the state variance from becoming negative due to numerical errors
                // @warning: Negative covariance indicates numerical issues or incorrect implementation
                Popt = MAX(Popt,0.0f);

            }
        }

        /**
         * Optical Flow Measurement Fusion for Terrain Height Estimation
         * 
         * Optical flow measurements provide angular velocity information that relates
         * vehicle velocity to range through the equation: flow = velocity / range.
         * By knowing vehicle velocity and measuring flow, terrain range can be estimated.
         * 
         * The measurement model accounts for:
         * - Vehicle translational velocity in sensor frame
         * - Coordinate transformation from navigation to sensor frame
         * - Range scaling from terrain height estimate
         * - Motion compensation for vehicle dynamics
         */
        
        if (!cantFuseFlowData) {

            Vector3F relVelSensor;          // velocity of sensor relative to ground in sensor axes
            Vector2F losPred;               // predicted optical flow angular rate measurement (rad/s)
            ftype q0 = stateStruct.quat[0]; // quaternion scalar component at optical flow measurement time
            ftype q1 = stateStruct.quat[1]; // quaternion vector component X at optical flow measurement time
            ftype q2 = stateStruct.quat[2]; // quaternion vector component Y at optical flow measurement time
            ftype q3 = stateStruct.quat[3]; // quaternion vector component Z at optical flow measurement time
            ftype K_OPT;                    // Kalman gain for optical flow measurement
            ftype H_OPT;                    // Measurement Jacobian (partial derivative) for terrain height
            Vector2F auxFlowObsInnovVar;    // Innovation variance for X and Y flow measurements

            /**
             * Range Prediction and Coordinate Transformation for Flow Measurements
             * 
             * The optical flow measurement model requires transforming vehicle velocity
             * from navigation frame to sensor frame, then scaling by range to predict
             * the expected flow angular rates that would be observed by the sensor.
             */
            
            // predict range to centre of image based on terrain estimate and vehicle attitude
            // @note: Range accounts for vehicle tilt using Z-axis direction cosine
            // @param rngOnGnd: Minimum range constraint when vehicle is on ground
            // @warning: Excessive vehicle tilt can cause large range prediction errors  
            ftype flowRngPred = MAX((terrainState - stateStruct.position.z),rngOnGnd) / prevTnb.c.z;

            // constrain terrain height to be below the vehicle to prevent unphysical estimates
            terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

            /**
             * Velocity Coordinate Transformation and Flow Rate Prediction
             * 
             * Transform vehicle velocity from navigation frame (North-East-Down) to
             * sensor frame, then compute expected optical flow rates using the
             * fundamental relationship: angular_rate = linear_velocity / range
             */
            
            // calculate relative velocity in sensor frame using transformation matrix
            // @param prevTnb: Transformation matrix from navigation to body frame at measurement time
            // @note: Sensor frame assumed aligned with body frame for typical downward-facing cameras
            relVelSensor = prevTnb*stateStruct.velocity;

            // divide velocity by range, subtract body rates and apply scale factor to
            // get predicted sensed angular optical rates relative to X and Y sensor axes
            // @note: Flow sensor X-axis typically aligned with body Y-axis (rightward motion = positive X flow)
            // @note: Flow sensor Y-axis typically aligned with body -X-axis (forward motion = positive Y flow)
            // @warning: Sign conventions must match sensor orientation and measurement definition
            losPred.x =   relVelSensor.y / flowRngPred;   // Lateral velocity component
            losPred.y = - relVelSensor.x / flowRngPred;   // Longitudinal velocity component (negated)

            /**
             * Innovation Calculation and Measurement Jacobian Computation
             * 
             * The innovation represents the difference between predicted and measured
             * optical flow rates. The measurement Jacobian describes how changes in
             * terrain height affect the predicted flow measurements.
             */
            
            // calculate innovations (prediction errors) for both flow axes
            // @note: Positive innovation means measured flow is greater than predicted
            // @param flowRadXYcomp: Gyro-compensated flow measurements from sensor (rad/s)
            auxFlowObsInnov = losPred - ofDataDelayed.flowRadXYcomp;

            /**
             * Observation Jacobian Calculation for Terrain Height
             * 
             * The Jacobian represents how terrain height changes affect predicted flow rates.
             * These intermediate variables are used in the symbolic math expressions
             * generated by Matlab for computational efficiency.
             */
            
            // calculate observation jacobians using symbolic math intermediate variables
            // @note: These variables correspond to quaternion components and geometric relationships
            ftype t2 = q0*q0;  // q0 squared
            ftype t3 = q1*q1;  // q1 squared  
            ftype t4 = q2*q2;  // q2 squared
            ftype t5 = q3*q3;  // q3 squared
            ftype t6 = stateStruct.position.z - terrainState;  // Height above terrain
            ftype t7 = 1.0f / (t6*t6);                        // Inverse squared range term
            ftype t8 = q0*q3*2.0f;                            // 2*q0*q3 quaternion term
            ftype t9 = t2-t3-t4+t5;                           // Z-axis direction cosine from quaternion

            // prevent the state variances from becoming badly conditioned
            // @warning: Very small covariance can cause numerical instability in Kalman gain calculation
            Popt = MAX(Popt,1E-6f);

            // calculate observation noise variance from parameter
            // @param _flowNoise: Flow measurement noise standard deviation (rad/s)
            // @note: Minimum noise floor prevents filter overconfidence with high-quality sensors
            ftype flow_noise_variance = sq(MAX(frontend->_flowNoise, 0.05f));

            /**
             * Y-Axis Optical Flow Measurement Fusion
             * 
             * The Y-axis flow measurement (typically corresponding to forward/backward motion)
             * is processed first. The Jacobian describes how terrain height changes affect
             * the predicted Y-axis flow rate through the velocity/range relationship.
             */
            
            // Fuse Y axis data

            // Calculate observation partial derivative (Jacobian) with respect to terrain height
            // @note: This complex expression relates terrain height changes to Y-axis flow predictions
            // @param: Expression includes velocity components and quaternion attitude terms
            // @warning: Jacobian accuracy is critical for proper Kalman filter performance
            H_OPT = t7*t9*(-stateStruct.velocity.z*(q0*q2*2.0-q1*q3*2.0)+stateStruct.velocity.x*(t2+t3-t4-t5)+stateStruct.velocity.y*(t8+q1*q2*2.0));

            // calculate innovation variance (measurement uncertainty + state uncertainty)
            // @note: Innovation variance determines the weighting between measurement and prediction
            auxFlowObsInnovVar.y = H_OPT * Popt * H_OPT + flow_noise_variance;

            // calculate Kalman gain for terrain height update
            // @note: Higher Kalman gain means more trust in measurement vs. current estimate
            K_OPT = Popt * H_OPT / auxFlowObsInnovVar.y;

            /**
             * Innovation Consistency Test for Y-Axis Flow Measurement
             * 
             * Chi-squared test to detect measurement outliers or model errors.
             * Only measurements passing this test are fused to maintain filter integrity.
             */
            
            // calculate the innovation consistency test ratio
            // @param _flowInnovGate: Innovation gate threshold (typically 3-5 sigma)
            // @note: Test ratio > 1.0 indicates measurement inconsistent with current estimate
            auxFlowTestRatio.y = sq(auxFlowObsInnov.y) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * auxFlowObsInnovVar.y);

            // don't fuse if optical flow data is outside valid range
            if (auxFlowTestRatio.y < 1.0f) {

                // correct the state using Kalman filter update equation
                terrainState -= K_OPT * auxFlowObsInnov.y;

                // constrain the state to remain physically reasonable
                terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

                // update intermediate variables used when fusing the X axis
                // @note: Updated terrain state affects range calculation for X-axis processing
                t6 = stateStruct.position.z - terrainState;
                t7 = 1.0f / (t6*t6);

                // correct the covariance using standard EKF update: P = P - K*H*P
                Popt = Popt - K_OPT * H_OPT * Popt;

                // prevent the state variances from becoming badly conditioned
                Popt = MAX(Popt,1E-6f);
            }

            /**
             * X-Axis Optical Flow Measurement Fusion
             * 
             * The X-axis flow measurement (typically corresponding to lateral motion)
             * is processed after the Y-axis update. The terrain state may have been
             * updated by the Y-axis fusion, affecting the X-axis Jacobian calculation.
             */
            
            // fuse X axis data
            // Calculate observation partial derivative (Jacobian) for X-axis flow measurement
            // @note: This expression is similar to Y-axis but with different velocity component relationships
            // @warning: Sign differences are critical for correct measurement fusion
            H_OPT = -t7*t9*(stateStruct.velocity.z*(q0*q1*2.0+q2*q3*2.0)+stateStruct.velocity.y*(t2-t3+t4-t5)-stateStruct.velocity.x*(t8-q1*q2*2.0));

            // calculate innovation variances using updated terrain state covariance
            auxFlowObsInnovVar.x = H_OPT * Popt * H_OPT + flow_noise_variance;

            // calculate Kalman gain for terrain height update from X-axis measurement
            K_OPT = Popt * H_OPT / auxFlowObsInnovVar.x;

            /**
             * Innovation Consistency Test for X-Axis Flow Measurement
             * 
             * Independent consistency test for X-axis measurement using the same
             * threshold as the Y-axis but with updated state estimates.
             */
            
            // calculate the innovation consistency test ratio
            auxFlowTestRatio.x = sq(auxFlowObsInnov.x) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * auxFlowObsInnovVar.x);

            // don't fuse if optical flow data is outside valid range
            if (auxFlowTestRatio.x < 1.0f) {

                // correct the state using Kalman filter update equation
                terrainState -= K_OPT * auxFlowObsInnov.x;

                // constrain the state to remain physically reasonable
                terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

                // correct the covariance using standard EKF update: P = P - K*H*P
                Popt = Popt - K_OPT * H_OPT * Popt;

                // prevent the state variances from becoming badly conditioned
                // @warning: Very small covariance values can cause numerical instability
                Popt = MAX(Popt,1E-6f);
            }
        }
    }
}

/**
 * @brief Fuse angular motion compensated optical flow measurements into main navigation filter
 * 
 * @details This function implements the fusion of gyro-compensated optical flow measurements
 *          into the main 24-state Extended Kalman Filter for navigation state estimation.
 *          It uses explicit algebraic equations derived through symbolic mathematics to
 *          update vehicle position, velocity, and attitude states based on flow observations.
 *          
 *          The implementation handles:
 *          - Motion compensation using vehicle angular rates and flow sensor offset
 *          - Coordinate transformations between navigation, body, and sensor frames
 *          - Sequential fusion of X and Y axis flow measurements
 *          - Gimbal compensation for camera mounting offsets
 *          - Range scaling using terrain height estimates
 *          - Innovation consistency testing and outlier rejection
 *          - Covariance updates for all affected EKF states
 *          
 *          Mathematical Foundation:
 *          - Observation Model: flow_rate = (velocity_sensor × range) / range²
 *          - State Vector: 24 states including position, velocity, attitude, biases
 *          - Measurement Jacobian: Partial derivatives with respect to all states
 *          - Kalman Update: Standard EKF equations with sequential measurement processing
 *          
 * @warning Critical Safety Considerations:
 *          - Requires valid terrain height estimate to prevent divergence
 *          - Flow rate limits enforced to reject sensor saturation conditions
 *          - Innovation gates prevent corruption from measurement outliers
 *          - Vehicle tilt limits ensure reliable flow measurement geometry
 *          - Covariance conditioning prevents numerical instability
 *          
 * @note Implementation Requirements:
 *       - Terrain height estimate must be current and accurate
 *       - Flow measurements must be gyro-compensated by sensor
 *       - Vehicle attitude estimate must be stable and accurate
 *       - Sensor mounting offset properly configured in body frame
 *       - Range scaling appropriate for sensor characteristics
 *       
 * @warning Failure Modes and Limitations:
 *          - Poor lighting conditions reduce flow measurement quality
 *          - Low texture surfaces provide unreliable flow measurements
 *          - Excessive vehicle motion can cause measurement saturation
 *          - Incorrect terrain height estimates cause systematic errors
 *          - Gimbal dynamics may not be fully compensated
 *          - Scale factor errors accumulate without absolute position reference
 *          
 * @param innovOptFlow[2]: Flow measurement innovations (output) - prediction errors for logging
 * @param varInnovOptFlow[2]: Innovation variances (output) - uncertainty in innovations
 * @param flowTestRatio[2]: Chi-squared test ratios (output) - consistency test results
 * 
 * Mathematical equations generated using Matlab symbolic toolbox:
 * Source: https://github.com/priseborough/InertialNav/blob/master/derivations/RotationVectorAttitudeParameterisation/GenerateNavFilterEquations.m
 * 
 * @see SelectFlowFusion() for measurement coordination and timing
 * @see EstimateTerrainOffset() for terrain height estimation
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_OptFlowFusion.cpp:FuseOptFlow()
 */
void NavEKF2_core::FuseOptFlow()
{
    /**
     * Variable Initialization and State Vector Access
     * 
     * The main navigation filter maintains a 24-state vector representing vehicle
     * position, velocity, attitude, and various bias terms. Optical flow fusion
     * requires access to attitude and velocity states for measurement prediction.
     */
    
    Vector24 H_LOS;                    // Measurement Jacobian matrix (24×1 for each measurement)
    Vector3F relVelSensor;             // Velocity of sensor relative to ground in sensor frame (m/s)
    Vector14 SH_LOS;                   // Intermediate calculation terms for symbolic math expressions
    Vector2 losPred;                   // Predicted optical flow angular rates (rad/s)

    /**
     * EKF State Vector Components for Flow Fusion
     * 
     * Extract required states from the main filter state vector for flow measurement
     * prediction and Jacobian calculation. These represent the vehicle state at the
     * delayed measurement time horizon.
     */
    
    // Copy required states to local variable names for computational efficiency
    ftype q0  = stateStruct.quat[0];   // Quaternion scalar component (attitude)
    ftype q1 = stateStruct.quat[1];    // Quaternion vector component X (attitude)
    ftype q2 = stateStruct.quat[2];    // Quaternion vector component Y (attitude)
    ftype q3 = stateStruct.quat[3];    // Quaternion vector component Z (attitude)
    ftype vn = stateStruct.velocity.x; // North velocity component (m/s)
    ftype ve = stateStruct.velocity.y; // East velocity component (m/s)
    ftype vd = stateStruct.velocity.z; // Down velocity component (m/s)
    ftype pd = stateStruct.position.z; // Down position component (m)

    /**
     * Terrain Height and Range Calculation
     * 
     * The optical flow measurement model requires accurate knowledge of the distance
     * from the sensor to the terrain. This distance is used to convert between
     * linear velocity and angular flow rates through the relationship: ω = v/r.
     */
    
    // constrain height above ground to be above range measured on ground
    // @note: Prevents negative or very small range values that would cause numerical issues
    // @param rngOnGnd: Minimum sensor-to-ground distance when vehicle is landed (typically 0.1m)
    // @warning: Inaccurate terrain estimates can cause significant flow fusion errors
    ftype heightAboveGndEst = MAX((terrainState - pd), rngOnGnd);
    ftype ptd = pd + heightAboveGndEst;  // Terrain position in navigation frame (m)

    /**
     * Symbolic Math Intermediate Calculations for Observation Jacobians
     * 
     * These intermediate terms are generated by Matlab symbolic toolbox to optimize
     * the computational efficiency of the measurement Jacobian calculations.
     * They represent common sub-expressions that appear multiple times in the
     * full Jacobian matrix derivatives.
     */
    
    // Calculate common expressions for observation jacobians
    // @note: These expressions combine quaternion attitude and velocity components
    // @warning: Division by zero protection required for SH_LOS[3] and SH_LOS[13]
    SH_LOS[0] = sq(q0) - sq(q1) - sq(q2) + sq(q3);                    // Z-axis direction cosine (cos(tilt))
    SH_LOS[1] = vn*(sq(q0) + sq(q1) - sq(q2) - sq(q3)) - vd*(2*q0*q2 - 2*q1*q3) + ve*(2*q0*q3 + 2*q1*q2); // Velocity projection term 1
    SH_LOS[2] = ve*(sq(q0) - sq(q1) + sq(q2) - sq(q3)) + vd*(2*q0*q1 + 2*q2*q3) - vn*(2*q0*q3 - 2*q1*q2); // Velocity projection term 2
    SH_LOS[3] = 1/(pd - ptd);                                          // Inverse range term (1/distance)
    SH_LOS[4] = vd*SH_LOS[0] - ve*(2*q0*q1 - 2*q2*q3) + vn*(2*q0*q2 + 2*q1*q3); // Body frame velocity combination
    SH_LOS[5] = 2.0f*q0*q2 - 2.0f*q1*q3;                             // Quaternion cross-term 1
    SH_LOS[6] = 2.0f*q0*q1 + 2.0f*q2*q3;                             // Quaternion cross-term 2
    SH_LOS[7] = q0*q0;                                                 // q0 squared
    SH_LOS[8] = q1*q1;                                                 // q1 squared
    SH_LOS[9] = q2*q2;                                                 // q2 squared
    SH_LOS[10] = q3*q3;                                                // q3 squared
    SH_LOS[11] = q0*q3*2.0f;                                          // 2*q0*q3 term
    SH_LOS[12] = pd-ptd;                                               // Range (distance to terrain)
    SH_LOS[13] = 1.0f/(SH_LOS[12]*SH_LOS[12]);                        // Inverse range squared (1/distance²)

    /**
     * Sequential X and Y Axis Optical Flow Measurement Fusion
     * 
     * The optical flow sensor provides measurements along two orthogonal axes.
     * These measurements are processed sequentially (X-axis first, then Y-axis)
     * under the assumption that measurement errors are uncorrelated between axes.
     * 
     * Sequential processing allows the X-axis update to influence the Y-axis
     * fusion through updated state estimates and covariance matrix.
     */
    
    // Fuse X and Y axis measurements sequentially assuming observation errors are uncorrelated
    // @note: obsIndex=0 processes X-axis flow, obsIndex=1 processes Y-axis flow
    // @param Sequential fusion allows state updates from first measurement to influence second
    // @warning: Assumption of uncorrelated errors may not hold for all sensor types
    for (uint8_t obsIndex=0; obsIndex<=1; obsIndex++) { // fuse X axis data first
        /**
         * Range Calculation with Geometric and Mounting Corrections
         * 
         * The range from sensor to terrain must account for vehicle attitude,
         * sensor mounting offset from vehicle CG, and geometric constraints.
         * Accurate range calculation is critical for proper flow rate scaling.
         */
        
        // calculate range from ground plane to centre of sensor fov assuming flat earth
        // @note: Division by Z-axis direction cosine accounts for vehicle tilt
        // @param heightAboveGndEst: Vertical distance from vehicle to terrain (m)
        // @param prevTnb.c.z: Z-axis direction cosine from transformation matrix
        // @warning: Range limits prevent numerical issues and unrealistic values
        ftype range = constrain_ftype((heightAboveGndEst/prevTnb.c.z),rngOnGnd,1000.0f);

        /**
         * Sensor Mounting Offset Compensation
         * 
         * Optical flow sensors are typically mounted with some offset from the
         * vehicle center of mass/navigation. This offset affects the effective
         * range to terrain and must be compensated for accurate flow measurements.
         */
        
        // correct range for flow sensor offset body frame position offset
        // the corrected value is the predicted range from the sensor focal point to the
        // centre of the image on the ground assuming flat terrain
        // @param body_offset: Sensor position relative to vehicle CG in body frame (m)
        // @param accelPosOffset: IMU mounting offset correction (m)
        // @note: Offset correction particularly important for large vehicles or external sensor mounts
        Vector3F posOffsetBody = ofDataDelayed.body_offset - accelPosOffset;
        if (!posOffsetBody.is_zero()) {
            Vector3F posOffsetEarth = prevTnb.mul_transpose(posOffsetBody);
            range -= posOffsetEarth.z / prevTnb.c.z;
        }

        /**
         * Vehicle-Specific Range Override (Rover Applications)
         * 
         * For ground vehicles, terrain height estimation may be replaced with
         * a fixed sensor height when operating on relatively flat surfaces.
         * This simplifies the measurement model for rovers.
         */
        
        // override with user specified height (if given, for rover)
        // @note: Rover applications often use fixed height assumption for simplicity
        // @param heightOverride: User-specified sensor height above ground (m)
        // @warning: Fixed height assumption invalid for operations over varying terrain
#if APM_BUILD_TYPE(APM_BUILD_Rover)
        if (ofDataDelayed.heightOverride > 0) {
            range = ofDataDelayed.heightOverride;
        }
#endif

        /**
         * Sensor Velocity Calculation with Gimbal and Rotational Motion Compensation
         * 
         * The flow measurement model requires the velocity of the sensor relative
         * to the ground. This includes both translational and rotational velocity
         * components, with compensation for sensor mounting offset and gimbal motion.
         */
        
        // calculate relative velocity in sensor frame including the relative motion due to rotation
        // @param prevTnb: Navigation-to-body transformation matrix at measurement time
        // @param stateStruct.velocity: Vehicle velocity in navigation frame (m/s)
        // @param bodyRadXYZ: Vehicle angular rates in body frame (rad/s)
        // @param posOffsetBody: Sensor offset from vehicle CG (m)
        // @note: Cross product (%) accounts for rotational velocity at sensor location
        // @warning: Gimbal dynamics may require additional compensation for accuracy
        relVelSensor = prevTnb*stateStruct.velocity + ofDataDelayed.bodyRadXYZ % posOffsetBody;

        /**
         * Optical Flow Rate Prediction Using Velocity-to-Range Scaling
         * 
         * Convert 3D sensor velocity to 2D angular flow rates using the
         * fundamental pinhole camera model: angular_rate = linear_velocity / range
         */
        
        // divide velocity by range  to get predicted angular LOS rates relative to X and Y axes
        // @note: Flow sensor coordinate system typically has X-axis rightward, Y-axis forward
        // @param losPred[0]: X-axis flow rate (rad/s) - positive for rightward motion
        // @param losPred[1]: Y-axis flow rate (rad/s) - positive for forward motion
        // @warning: Sign conventions must match sensor documentation and mounting orientation
        losPred[0] =  relVelSensor.y/range;   // Lateral velocity component
        losPred[1] = -relVelSensor.x/range;   // Longitudinal velocity component (negated)

        /**
         * Measurement Jacobian and Kalman Gain Calculation
         * 
         * The measurement Jacobian (H matrix) describes how small changes in each
         * of the 24 EKF states affect the predicted optical flow measurement.
         * This enables the Kalman filter to determine how much to adjust each
         * state based on the measurement innovation (prediction error).
         */
        
        // calculate observation jacobians and Kalman gains
        // @note: Initialize full Jacobian to zero, then populate non-zero elements
        // @warning: Only states that affect flow measurements have non-zero Jacobian elements
        memset(&H_LOS[0], 0, sizeof(H_LOS));
        
        /**
         * X-Axis Flow Measurement Processing (obsIndex == 0)
         * 
         * The X-axis typically corresponds to lateral (left-right) motion of the vehicle.
         * The Jacobian elements describe how attitude, velocity, and position states
         * affect the predicted X-axis flow measurement.
         */
        if (obsIndex == 0) {
            /**
             * X-Axis Flow Measurement Jacobian Elements
             * 
             * These Jacobian elements represent partial derivatives of the X-axis flow
             * prediction with respect to EKF states. Non-zero elements indicate which
             * states directly affect the X-axis flow measurement.
             */
            
            // Attitude error state Jacobians (states 0-2: small angle attitude errors)
            H_LOS[0] = SH_LOS[3]*SH_LOS[2]*SH_LOS[6]-SH_LOS[3]*SH_LOS[0]*SH_LOS[4];  // Roll attitude error
            H_LOS[1] = SH_LOS[3]*SH_LOS[2]*SH_LOS[5];                              // Pitch attitude error
            H_LOS[2] = SH_LOS[3]*SH_LOS[0]*SH_LOS[1];                              // Yaw attitude error
            
            // Velocity state Jacobians (states 3-5: North-East-Down velocity)
            H_LOS[3] = SH_LOS[3]*SH_LOS[0]*(SH_LOS[11]-q1*q2*2.0f);               // North velocity
            H_LOS[4] = -SH_LOS[3]*SH_LOS[0]*(SH_LOS[7]-SH_LOS[8]+SH_LOS[9]-SH_LOS[10]); // East velocity
            H_LOS[5] = -SH_LOS[3]*SH_LOS[0]*SH_LOS[6];                             // Down velocity
            
            // Position state Jacobian (state 8: Down position)
            // @note: Only Down position affects flow through range calculation
            // @warning: Horizontal position states (6,7) don't directly affect flow measurements
            H_LOS[8] = SH_LOS[2]*SH_LOS[0]*SH_LOS[13];                             // Down position

            /**
             * Innovation Variance and Kalman Gain Calculation for X-Axis Flow
             * 
             * This section implements the computationally intensive calculation of
             * innovation variance and Kalman gains using symbolic math expressions.
             * The intermediate variables (t2, t3, etc.) correspond to common terms
             * in the mathematical expressions to minimize computational overhead.
             * 
             * These calculations implement: S = H*P*H^T + R (innovation variance)
             * and K = P*H^T*S^(-1) (Kalman gain vector)
             */
            
            // Intermediate variables for symbolic math optimization
            // @note: These correspond to common sub-expressions in the Jacobian and covariance calculations
            ftype t2 = SH_LOS[3];          // Inverse range term
            ftype t3 = SH_LOS[0];          // Z-axis direction cosine
            ftype t4 = SH_LOS[2];          // Velocity projection term 2
            ftype t5 = SH_LOS[6];          // Quaternion cross-term 2
            ftype t100 = t2 * t3 * t5;     // Combined term for attitude-velocity coupling
            ftype t6 = SH_LOS[4];          // Body frame velocity combination
            ftype t7 = t2*t3*t6;           // Scaled velocity term
            ftype t9 = t2*t4*t5;           // Alternative velocity projection
            ftype t8 = t7-t9;              // Difference term for H_LOS[0]
            ftype t10 = q0*q3*2.0f;        // Quaternion cross-term
            ftype t21 = q1*q2*2.0f;        // Quaternion cross-term
            ftype t11 = t10-t21;           // Combined quaternion term
            ftype t101 = t2 * t3 * t11;    // Scaled quaternion term for H_LOS[3]
            ftype t12 = pd-ptd;            // Range (distance to terrain)
            ftype t13 = 1.0f/(t12*t12);    // Inverse range squared
            ftype t104 = t3 * t4 * t13;    // Range-scaled term for H_LOS[8]
            ftype t14 = SH_LOS[5];         // Quaternion cross-term 1
            ftype t102 = t2 * t4 * t14;    // Scaled term for H_LOS[1]
            ftype t15 = SH_LOS[1];         // Velocity projection term 1
            ftype t103 = t2 * t3 * t15;    // Scaled term for H_LOS[2]
            ftype t16 = q0*q0;             // q0 squared
            ftype t17 = q1*q1;             // q1 squared
            ftype t18 = q2*q2;             // q2 squared
            ftype t19 = q3*q3;             // q3 squared
            ftype t20 = t16-t17+t18-t19;   // Quaternion combination for East velocity
            ftype t105 = t2 * t3 * t20;    // Scaled term for H_LOS[4]
            ftype t22 = P[1][1]*t102;
            ftype t23 = P[3][0]*t101;
            ftype t24 = P[8][0]*t104;
            ftype t25 = P[1][0]*t102;
            ftype t26 = P[2][0]*t103;
            ftype t63 = P[0][0]*t8;
            ftype t64 = P[5][0]*t100;
            ftype t65 = P[4][0]*t105;
            ftype t27 = t23+t24+t25+t26-t63-t64-t65;
            ftype t28 = P[3][3]*t101;
            ftype t29 = P[8][3]*t104;
            ftype t30 = P[1][3]*t102;
            ftype t31 = P[2][3]*t103;
            ftype t67 = P[0][3]*t8;
            ftype t68 = P[5][3]*t100;
            ftype t69 = P[4][3]*t105;
            ftype t32 = t28+t29+t30+t31-t67-t68-t69;
            ftype t33 = t101*t32;
            ftype t34 = P[3][8]*t101;
            ftype t35 = P[8][8]*t104;
            ftype t36 = P[1][8]*t102;
            ftype t37 = P[2][8]*t103;
            ftype t70 = P[0][8]*t8;
            ftype t71 = P[5][8]*t100;
            ftype t72 = P[4][8]*t105;
            ftype t38 = t34+t35+t36+t37-t70-t71-t72;
            ftype t39 = t104*t38;
            ftype t40 = P[3][1]*t101;
            ftype t41 = P[8][1]*t104;
            ftype t42 = P[2][1]*t103;
            ftype t73 = P[0][1]*t8;
            ftype t74 = P[5][1]*t100;
            ftype t75 = P[4][1]*t105;
            ftype t43 = t22+t40+t41+t42-t73-t74-t75;
            ftype t44 = t102*t43;
            ftype t45 = P[3][2]*t101;
            ftype t46 = P[8][2]*t104;
            ftype t47 = P[1][2]*t102;
            ftype t48 = P[2][2]*t103;
            ftype t76 = P[0][2]*t8;
            ftype t77 = P[5][2]*t100;
            ftype t78 = P[4][2]*t105;
            ftype t49 = t45+t46+t47+t48-t76-t77-t78;
            ftype t50 = t103*t49;
            ftype t51 = P[3][5]*t101;
            ftype t52 = P[8][5]*t104;
            ftype t53 = P[1][5]*t102;
            ftype t54 = P[2][5]*t103;
            ftype t79 = P[0][5]*t8;
            ftype t80 = P[5][5]*t100;
            ftype t81 = P[4][5]*t105;
            ftype t55 = t51+t52+t53+t54-t79-t80-t81;
            ftype t56 = P[3][4]*t101;
            ftype t57 = P[8][4]*t104;
            ftype t58 = P[1][4]*t102;
            ftype t59 = P[2][4]*t103;
            ftype t83 = P[0][4]*t8;
            ftype t84 = P[5][4]*t100;
            ftype t85 = P[4][4]*t105;
            ftype t60 = t56+t57+t58+t59-t83-t84-t85;
            ftype t66 = t8*t27;
            ftype t82 = t100*t55;
            ftype t86 = t105*t60;
            ftype t61 = R_LOS+t33+t39+t44+t50-t66-t82-t86;
            ftype t62 = 1.0f/t61;

            /**
             * Innovation Variance Validation and Numerical Conditioning
             * 
             * The innovation variance must be positive and well-conditioned to ensure
             * stable Kalman filter operation. Poorly conditioned calculations can
             * cause filter divergence or numerical instability.
             */
            
            // calculate innovation variance for X axis observation and protect against a badly conditioned calculation
            // @note: Innovation variance must exceed measurement noise to be physically meaningful
            // @warning: Badly conditioned calculations indicate numerical issues or incorrect implementation
            if (t61 > R_LOS) {
                t62 = 1.0f/t61;
                faultStatus.bad_yflow = false;
            } else {
                // Reject measurement if innovation variance is too small
                t61 = 0.0f;
                t62 = 1.0f/R_LOS;
                faultStatus.bad_yflow = true;
                return;
            }
            varInnovOptFlow[0] = t61;

            /**
             * X-Axis Flow Measurement Innovation Calculation
             * 
             * The innovation represents the difference between what the filter
             * predicted the flow measurement should be versus what was actually
             * measured by the sensor.
             */
            
            // calculate innovation for X axis observation
            // @param losPred[0]: Predicted X-axis flow rate based on current state estimate (rad/s)
            // @param flowRadXYcomp.x: Actual X-axis flow measurement from sensor (rad/s)
            // @note: Positive innovation means measured flow is greater than predicted
            innovOptFlow[0] = losPred[0] - ofDataDelayed.flowRadXYcomp.x;

            // calculate Kalman gains for X-axis observation
            Kfusion[0] = t62*(-P[0][0]*t8-P[0][5]*t100+P[0][3]*t101+P[0][1]*t102+P[0][2]*t103+P[0][8]*t104-P[0][4]*t105);
            Kfusion[1] = t62*(t22-P[1][0]*t8-P[1][5]*t100+P[1][3]*t101+P[1][2]*t103+P[1][8]*t104-P[1][4]*t105);
            Kfusion[2] = t62*(t48-P[2][0]*t8-P[2][5]*t100+P[2][3]*t101+P[2][1]*t102+P[2][8]*t104-P[2][4]*t105);
            Kfusion[3] = t62*(t28-P[3][0]*t8-P[3][5]*t100+P[3][1]*t102+P[3][2]*t103+P[3][8]*t104-P[3][4]*t105);
            Kfusion[4] = t62*(-t85-P[4][0]*t8-P[4][5]*t100+P[4][3]*t101+P[4][1]*t102+P[4][2]*t103+P[4][8]*t104);
            Kfusion[5] = t62*(-t80-P[5][0]*t8+P[5][3]*t101+P[5][1]*t102+P[5][2]*t103+P[5][8]*t104-P[5][4]*t105);
            Kfusion[6] = t62*(-P[6][0]*t8-P[6][5]*t100+P[6][3]*t101+P[6][1]*t102+P[6][2]*t103+P[6][8]*t104-P[6][4]*t105);
            Kfusion[7] = t62*(-P[7][0]*t8-P[7][5]*t100+P[7][3]*t101+P[7][1]*t102+P[7][2]*t103+P[7][8]*t104-P[7][4]*t105);
            Kfusion[8] = t62*(t35-P[8][0]*t8-P[8][5]*t100+P[8][3]*t101+P[8][1]*t102+P[8][2]*t103-P[8][4]*t105);
            Kfusion[9] = t62*(-P[9][0]*t8-P[9][5]*t100+P[9][3]*t101+P[9][1]*t102+P[9][2]*t103+P[9][8]*t104-P[9][4]*t105);
            Kfusion[10] = t62*(-P[10][0]*t8-P[10][5]*t100+P[10][3]*t101+P[10][1]*t102+P[10][2]*t103+P[10][8]*t104-P[10][4]*t105);
            Kfusion[11] = t62*(-P[11][0]*t8-P[11][5]*t100+P[11][3]*t101+P[11][1]*t102+P[11][2]*t103+P[11][8]*t104-P[11][4]*t105);
            Kfusion[12] = t62*(-P[12][0]*t8-P[12][5]*t100+P[12][3]*t101+P[12][1]*t102+P[12][2]*t103+P[12][8]*t104-P[12][4]*t105);
            Kfusion[13] = t62*(-P[13][0]*t8-P[13][5]*t100+P[13][3]*t101+P[13][1]*t102+P[13][2]*t103+P[13][8]*t104-P[13][4]*t105);
            Kfusion[14] = t62*(-P[14][0]*t8-P[14][5]*t100+P[14][3]*t101+P[14][1]*t102+P[14][2]*t103+P[14][8]*t104-P[14][4]*t105);
            Kfusion[15] = t62*(-P[15][0]*t8-P[15][5]*t100+P[15][3]*t101+P[15][1]*t102+P[15][2]*t103+P[15][8]*t104-P[15][4]*t105);
            if (!inhibitWindStates) {
                Kfusion[22] = t62*(-P[22][0]*t8-P[22][5]*t100+P[22][3]*t101+P[22][1]*t102+P[22][2]*t103+P[22][8]*t104-P[22][4]*t105);
                Kfusion[23] = t62*(-P[23][0]*t8-P[23][5]*t100+P[23][3]*t101+P[23][1]*t102+P[23][2]*t103+P[23][8]*t104-P[23][4]*t105);
            } else {
                Kfusion[22] = 0.0f;
                Kfusion[23] = 0.0f;
            }
            if (!inhibitMagStates) {
                Kfusion[16] = t62*(-P[16][0]*t8-P[16][5]*t100+P[16][3]*t101+P[16][1]*t102+P[16][2]*t103+P[16][8]*t104-P[16][4]*t105);
                Kfusion[17] = t62*(-P[17][0]*t8-P[17][5]*t100+P[17][3]*t101+P[17][1]*t102+P[17][2]*t103+P[17][8]*t104-P[17][4]*t105);
                Kfusion[18] = t62*(-P[18][0]*t8-P[18][5]*t100+P[18][3]*t101+P[18][1]*t102+P[18][2]*t103+P[18][8]*t104-P[18][4]*t105);
                Kfusion[19] = t62*(-P[19][0]*t8-P[19][5]*t100+P[19][3]*t101+P[19][1]*t102+P[19][2]*t103+P[19][8]*t104-P[19][4]*t105);
                Kfusion[20] = t62*(-P[20][0]*t8-P[20][5]*t100+P[20][3]*t101+P[20][1]*t102+P[20][2]*t103+P[20][8]*t104-P[20][4]*t105);
                Kfusion[21] = t62*(-P[21][0]*t8-P[21][5]*t100+P[21][3]*t101+P[21][1]*t102+P[21][2]*t103+P[21][8]*t104-P[21][4]*t105);
            } else {
                for (uint8_t i = 16; i <= 21; i++) {
                    Kfusion[i] = 0.0f;
                }
            }

        } else {

            H_LOS[0] = -SH_LOS[3]*SH_LOS[6]*SH_LOS[1];
            H_LOS[1] = -SH_LOS[3]*SH_LOS[0]*SH_LOS[4]-SH_LOS[3]*SH_LOS[1]*SH_LOS[5];
            H_LOS[2] = SH_LOS[3]*SH_LOS[2]*SH_LOS[0];
            H_LOS[3] = SH_LOS[3]*SH_LOS[0]*(SH_LOS[7]+SH_LOS[8]-SH_LOS[9]-SH_LOS[10]);
            H_LOS[4] = SH_LOS[3]*SH_LOS[0]*(SH_LOS[11]+q1*q2*2.0f);
            H_LOS[5] = -SH_LOS[3]*SH_LOS[0]*SH_LOS[5];
            H_LOS[8] = -SH_LOS[0]*SH_LOS[1]*SH_LOS[13];

            ftype t2 = SH_LOS[3];
            ftype t3 = SH_LOS[0];
            ftype t4 = SH_LOS[1];
            ftype t5 = SH_LOS[5];
            ftype t100 = t2 * t3 * t5;
            ftype t6 = SH_LOS[4];
            ftype t7 = t2*t3*t6;
            ftype t8 = t2*t4*t5;
            ftype t9 = t7+t8;
            ftype t10 = q0*q3*2.0f;
            ftype t11 = q1*q2*2.0f;
            ftype t12 = t10+t11;
            ftype t101 = t2 * t3 * t12;
            ftype t13 = pd-ptd;
            ftype t14 = 1.0f/(t13*t13);
            ftype t104 = t3 * t4 * t14;
            ftype t15 = SH_LOS[6];
            ftype t105 = t2 * t4 * t15;
            ftype t16 = SH_LOS[2];
            ftype t102 = t2 * t3 * t16;
            ftype t17 = q0*q0;
            ftype t18 = q1*q1;
            ftype t19 = q2*q2;
            ftype t20 = q3*q3;
            ftype t21 = t17+t18-t19-t20;
            ftype t103 = t2 * t3 * t21;
            ftype t22 = P[0][0]*t105;
            ftype t23 = P[1][1]*t9;
            ftype t24 = P[8][1]*t104;
            ftype t25 = P[0][1]*t105;
            ftype t26 = P[5][1]*t100;
            ftype t64 = P[4][1]*t101;
            ftype t65 = P[2][1]*t102;
            ftype t66 = P[3][1]*t103;
            ftype t27 = t23+t24+t25+t26-t64-t65-t66;
            ftype t28 = t9*t27;
            ftype t29 = P[1][4]*t9;
            ftype t30 = P[8][4]*t104;
            ftype t31 = P[0][4]*t105;
            ftype t32 = P[5][4]*t100;
            ftype t67 = P[4][4]*t101;
            ftype t68 = P[2][4]*t102;
            ftype t69 = P[3][4]*t103;
            ftype t33 = t29+t30+t31+t32-t67-t68-t69;
            ftype t34 = P[1][8]*t9;
            ftype t35 = P[8][8]*t104;
            ftype t36 = P[0][8]*t105;
            ftype t37 = P[5][8]*t100;
            ftype t71 = P[4][8]*t101;
            ftype t72 = P[2][8]*t102;
            ftype t73 = P[3][8]*t103;
            ftype t38 = t34+t35+t36+t37-t71-t72-t73;
            ftype t39 = t104*t38;
            ftype t40 = P[1][0]*t9;
            ftype t41 = P[8][0]*t104;
            ftype t42 = P[5][0]*t100;
            ftype t74 = P[4][0]*t101;
            ftype t75 = P[2][0]*t102;
            ftype t76 = P[3][0]*t103;
            ftype t43 = t22+t40+t41+t42-t74-t75-t76;
            ftype t44 = t105*t43;
            ftype t45 = P[1][2]*t9;
            ftype t46 = P[8][2]*t104;
            ftype t47 = P[0][2]*t105;
            ftype t48 = P[5][2]*t100;
            ftype t63 = P[2][2]*t102;
            ftype t77 = P[4][2]*t101;
            ftype t78 = P[3][2]*t103;
            ftype t49 = t45+t46+t47+t48-t63-t77-t78;
            ftype t50 = P[1][5]*t9;
            ftype t51 = P[8][5]*t104;
            ftype t52 = P[0][5]*t105;
            ftype t53 = P[5][5]*t100;
            ftype t80 = P[4][5]*t101;
            ftype t81 = P[2][5]*t102;
            ftype t82 = P[3][5]*t103;
            ftype t54 = t50+t51+t52+t53-t80-t81-t82;
            ftype t55 = t100*t54;
            ftype t56 = P[1][3]*t9;
            ftype t57 = P[8][3]*t104;
            ftype t58 = P[0][3]*t105;
            ftype t59 = P[5][3]*t100;
            ftype t83 = P[4][3]*t101;
            ftype t84 = P[2][3]*t102;
            ftype t85 = P[3][3]*t103;
            ftype t60 = t56+t57+t58+t59-t83-t84-t85;
            ftype t70 = t101*t33;
            ftype t79 = t102*t49;
            ftype t86 = t103*t60;
            ftype t61 = R_LOS+t28+t39+t44+t55-t70-t79-t86;
            ftype t62 = 1.0f/t61;

            // calculate innovation variance for Y axis observation and protect against a badly conditioned calculation
            if (t61 > R_LOS) {
                t62 = 1.0f/t61;
                faultStatus.bad_yflow = false;
            } else {
                t61 = 0.0f;
                t62 = 1.0f/R_LOS;
                faultStatus.bad_yflow = true;
                return;
            }
            varInnovOptFlow[1] = t61;

            // calculate innovation for Y observation
            innovOptFlow[1] = losPred[1] - ofDataDelayed.flowRadXYcomp.y;

            // calculate Kalman gains for the Y-axis observation
            Kfusion[0] = -t62*(t22+P[0][1]*t9+P[0][5]*t100-P[0][4]*t101-P[0][2]*t102-P[0][3]*t103+P[0][8]*t104);
            Kfusion[1] = -t62*(t23+P[1][5]*t100+P[1][0]*t105-P[1][4]*t101-P[1][2]*t102-P[1][3]*t103+P[1][8]*t104);
            Kfusion[2] = -t62*(-t63+P[2][1]*t9+P[2][5]*t100+P[2][0]*t105-P[2][4]*t101-P[2][3]*t103+P[2][8]*t104);
            Kfusion[3] = -t62*(-t85+P[3][1]*t9+P[3][5]*t100+P[3][0]*t105-P[3][4]*t101-P[3][2]*t102+P[3][8]*t104);
            Kfusion[4] = -t62*(-t67+P[4][1]*t9+P[4][5]*t100+P[4][0]*t105-P[4][2]*t102-P[4][3]*t103+P[4][8]*t104);
            Kfusion[5] = -t62*(t53+P[5][1]*t9+P[5][0]*t105-P[5][4]*t101-P[5][2]*t102-P[5][3]*t103+P[5][8]*t104);
            Kfusion[6] = -t62*(P[6][1]*t9+P[6][5]*t100+P[6][0]*t105-P[6][4]*t101-P[6][2]*t102-P[6][3]*t103+P[6][8]*t104);
            Kfusion[7] = -t62*(P[7][1]*t9+P[7][5]*t100+P[7][0]*t105-P[7][4]*t101-P[7][2]*t102-P[7][3]*t103+P[7][8]*t104);
            Kfusion[8] = -t62*(t35+P[8][1]*t9+P[8][5]*t100+P[8][0]*t105-P[8][4]*t101-P[8][2]*t102-P[8][3]*t103);
            Kfusion[9] = -t62*(P[9][1]*t9+P[9][5]*t100+P[9][0]*t105-P[9][4]*t101-P[9][2]*t102-P[9][3]*t103+P[9][8]*t104);
            Kfusion[10] = -t62*(P[10][1]*t9+P[10][5]*t100+P[10][0]*t105-P[10][4]*t101-P[10][2]*t102-P[10][3]*t103+P[10][8]*t104);
            Kfusion[11] = -t62*(P[11][1]*t9+P[11][5]*t100+P[11][0]*t105-P[11][4]*t101-P[11][2]*t102-P[11][3]*t103+P[11][8]*t104);
            Kfusion[12] = -t62*(P[12][1]*t9+P[12][5]*t100+P[12][0]*t105-P[12][4]*t101-P[12][2]*t102-P[12][3]*t103+P[12][8]*t104);
            Kfusion[13] = -t62*(P[13][1]*t9+P[13][5]*t100+P[13][0]*t105-P[13][4]*t101-P[13][2]*t102-P[13][3]*t103+P[13][8]*t104);
            Kfusion[14] = -t62*(P[14][1]*t9+P[14][5]*t100+P[14][0]*t105-P[14][4]*t101-P[14][2]*t102-P[14][3]*t103+P[14][8]*t104);
            Kfusion[15] = -t62*(P[15][1]*t9+P[15][5]*t100+P[15][0]*t105-P[15][4]*t101-P[15][2]*t102-P[15][3]*t103+P[15][8]*t104);
            if (!inhibitWindStates) {
                Kfusion[22] = -t62*(P[22][1]*t9+P[22][5]*t100+P[22][0]*t105-P[22][4]*t101-P[22][2]*t102-P[22][3]*t103+P[22][8]*t104);
                Kfusion[23] = -t62*(P[23][1]*t9+P[23][5]*t100+P[23][0]*t105-P[23][4]*t101-P[23][2]*t102-P[23][3]*t103+P[23][8]*t104);
            } else {
                Kfusion[22] = 0.0f;
                Kfusion[23] = 0.0f;
            }
            if (!inhibitMagStates) {
                Kfusion[16] = -t62*(P[16][1]*t9+P[16][5]*t100+P[16][0]*t105-P[16][4]*t101-P[16][2]*t102-P[16][3]*t103+P[16][8]*t104);
                Kfusion[17] = -t62*(P[17][1]*t9+P[17][5]*t100+P[17][0]*t105-P[17][4]*t101-P[17][2]*t102-P[17][3]*t103+P[17][8]*t104);
                Kfusion[18] = -t62*(P[18][1]*t9+P[18][5]*t100+P[18][0]*t105-P[18][4]*t101-P[18][2]*t102-P[18][3]*t103+P[18][8]*t104);
                Kfusion[19] = -t62*(P[19][1]*t9+P[19][5]*t100+P[19][0]*t105-P[19][4]*t101-P[19][2]*t102-P[19][3]*t103+P[19][8]*t104);
                Kfusion[20] = -t62*(P[20][1]*t9+P[20][5]*t100+P[20][0]*t105-P[20][4]*t101-P[20][2]*t102-P[20][3]*t103+P[20][8]*t104);
                Kfusion[21] = -t62*(P[21][1]*t9+P[21][5]*t100+P[21][0]*t105-P[21][4]*t101-P[21][2]*t102-P[21][3]*t103+P[21][8]*t104);
            } else {
                for (uint8_t i = 16; i <= 21; i++) {
                    Kfusion[i] = 0.0f;
                }
            }
        }

        /**
         * Innovation Consistency Test and Measurement Quality Assessment
         * 
         * The chi-squared test verifies that the measurement innovation is consistent
         * with the expected statistical variation. Additional checks ensure the flow
         * measurements are within physical limits for the sensor.
         */
        
        // calculate the innovation consistency test ratio
        // @param _flowInnovGate: Innovation gate threshold (typically 3-5 sigma)
        // @note: Test ratio > 1.0 indicates measurement is inconsistent with current state estimate
        // @warning: Overly restrictive gates may reject valid measurements in dynamic conditions
        flowTestRatio[obsIndex] = sq(innovOptFlow[obsIndex]) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * varInnovOptFlow[obsIndex]);

        /**
         * Measurement Acceptance Criteria and Safety Limits
         * 
         * Multiple criteria must be satisfied before fusing optical flow measurements:
         * 1. Innovation consistency test must pass (reasonable prediction error)
         * 2. Flow rates must be within sensor saturation limits
         * 3. Measurement quality indicators must be acceptable
         */
        
        // Check the innovation for consistency and don't fuse if out of bounds or flow is too fast to be reliable
        // @param _maxFlowRate: Maximum allowable flow rate (typically 2.5 rad/s) to prevent sensor saturation
        // @note: High flow rates often indicate measurement errors or sensor limitations
        // @warning: Fusing saturated measurements can cause significant navigation errors
        if ((flowTestRatio[obsIndex]) < 1.0f && (ofDataDelayed.flowRadXY.x < frontend->_maxFlowRate) && (ofDataDelayed.flowRadXY.y < frontend->_maxFlowRate)) {
            /**
             * Measurement Acceptance and Timing Record Update
             * 
             * When measurements pass all quality checks, record the acceptance time
             * for future measurement timing coordination and sensor health monitoring.
             */
            
            // record the last time observations were accepted for fusion
            // @note: Used for measurement timing coordination and sensor health assessment
            prevFlowFuseTime_ms = imuSampleTime_ms;

            /**
             * EKF Covariance Matrix Update Using Joseph Form
             * 
             * The covariance update implements P = (I - K*H)*P using the computationally
             * efficient approach of calculating K*H first, then updating P. This form
             * maintains numerical stability and positive definiteness of the covariance matrix.
             * 
             * The sparse structure of the optical flow Jacobian (H_LOS) is exploited to
             * reduce computational overhead by only calculating non-zero K*H elements.
             */
            
            // correct the covariance P = (I - K*H)*P
            // take advantage of the empty columns in KH to reduce the
            // number of operations
            // @note: Only attitude (0-2), velocity (3-5), and position_z (8) states have non-zero Jacobians
            // @warning: Sparse matrix operations must account for all non-zero elements
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                // Attitude error states (0-2) and velocity states (3-5)
                for (unsigned j = 0; j<=5; j++) {
                    KH[i][j] = Kfusion[i] * H_LOS[j];
                }
                // Position North and East states (6-7) have zero Jacobians
                for (unsigned j = 6; j<=7; j++) {
                    KH[i][j] = 0.0f;
                }
                // Position Down state (8) has non-zero Jacobian
                KH[i][8] = Kfusion[i] * H_LOS[8];
                // Bias and other states (9-23) have zero Jacobians for optical flow
                for (unsigned j = 9; j<=23; j++) {
                    KH[i][j] = 0.0f;
                }
            }
            /**
             * Sparse Matrix Multiplication: (K*H)*P
             * 
             * Calculate the product (K*H)*P efficiently by exploiting the sparse
             * structure of the optical flow Jacobian. Only non-zero KH elements
             * contribute to the matrix multiplication.
             */
            
            for (unsigned j = 0; j<=stateIndexLim; j++) {
                for (unsigned i = 0; i<=stateIndexLim; i++) {
                    ftype res = 0;
                    // Sum only non-zero KH contributions (sparse matrix multiplication)
                    res += KH[i][0] * P[0][j];  // Attitude error contribution
                    res += KH[i][1] * P[1][j];  // Attitude error contribution
                    res += KH[i][2] * P[2][j];  // Attitude error contribution
                    res += KH[i][3] * P[3][j];  // Velocity contribution
                    res += KH[i][4] * P[4][j];  // Velocity contribution
                    res += KH[i][5] * P[5][j];  // Velocity contribution
                    res += KH[i][8] * P[8][j];  // Position Down contribution
                    KHP[i][j] = res;
                }
            }

            /**
             * Covariance Update Health Check
             * 
             * Verify that the covariance update will not drive any state variances
             * negative, which would indicate numerical issues or incorrect implementation.
             * Negative variances are mathematically invalid and cause filter instability.
             */
            
            // Check that we are not going to drive any variances negative and skip the update if so
            // @note: Diagonal elements of KHP represent variance reductions for each state
            // @warning: KHP[i][i] > P[i][i] would result in negative variance after update
            bool healthyFusion = true;
            for (uint8_t i= 0; i<=stateIndexLim; i++) {
                if (KHP[i][i] > P[i][i]) {
                    healthyFusion = false;
                }
            }

            if (healthyFusion) {
                /**
                 * EKF State and Covariance Update Implementation
                 * 
                 * When the covariance health check passes, perform the complete
                 * Kalman filter update including covariance matrix update,
                 * numerical conditioning, and state vector correction.
                 */
                
                // update the covariance matrix using Joseph form: P = P - (K*H)*P
                // @note: This form maintains positive definiteness better than P = (I-K*H)*P
                for (uint8_t i= 0; i<=stateIndexLim; i++) {
                    for (uint8_t j= 0; j<=stateIndexLim; j++) {
                        P[i][j] = P[i][j] - KHP[i][j];
                    }
                }

                /**
                 * Numerical Conditioning and Matrix Health Maintenance
                 * 
                 * Ensure the covariance matrix remains mathematically valid and
                 * numerically stable through symmetry enforcement and variance constraints.
                 */
                
                // force the covariance matrix to be symmetrical and limit the variances to prevent ill-conditioning.
                // @note: Numerical errors can cause slight asymmetry in floating-point calculations
                // @warning: Asymmetric covariance matrices are mathematically invalid
                ForceSymmetry();
                ConstrainVariances();

                /**
                 * Attitude Error State Reset and Quaternion Update
                 * 
                 * The attitude error states (0-2) represent small angle deviations from
                 * the current attitude estimate. After fusion, these errors are applied
                 * to the quaternion and then reset to zero.
                 */
                
                // zero the attitude error state - by definition it is assumed to be zero before each observation fusion
                // @note: Attitude errors are applied to quaternion, then reset for next measurement cycle
                stateStruct.angErr.zero();

                /**
                 * EKF State Vector Update Using Kalman Gain
                 * 
                 * Apply the measurement innovation to all EKF states using their
                 * respective Kalman gains. This corrects the state estimates based
                 * on the difference between predicted and measured optical flow.
                 */
                
                // correct the state vector using standard EKF update: x = x - K * innovation
                // @param Kfusion[j]: Kalman gain for state j
                // @param innovOptFlow[obsIndex]: Innovation (prediction error) for current measurement axis
                // @note: Negative sign because innovation = prediction - measurement
                for (uint8_t j= 0; j<=stateIndexLim; j++) {
                    statesArray[j] = statesArray[j] - Kfusion[j] * innovOptFlow[obsIndex];
                }

                /**
                 * Quaternion Attitude Update Using Small Angle Approximation
                 * 
                 * The attitude error states computed during the update represent small
                 * angular corrections to the current attitude estimate. These are applied
                 * to the quaternion using the small angle rotation method.
                 */
                
                // the first 3 states represent the angular misalignment vector.
                // This is used to correct the estimated quaternion on the current time step
                // @note: Small angle approximation valid for typical EKF update magnitudes
                // @warning: Large attitude errors may violate small angle assumptions
                stateStruct.quat.rotate(stateStruct.angErr);

            } else {
                /**
                 * Measurement Rejection and Fault Status Recording
                 * 
                 * When covariance health checks fail, reject the measurement and
                 * record fault status for diagnostic purposes. This prevents
                 * corrupting the filter with numerically unstable updates.
                 */
                
                // record bad axis for diagnostic purposes
                // @note: Fault flags help identify problematic sensors or measurement conditions
                // @warning: Persistent faults may indicate sensor failure or misconfiguration
                if (obsIndex == 0) {
                    faultStatus.bad_xflow = true;
                } else if (obsIndex == 1) {
                    faultStatus.bad_yflow = true;
                }

            }
        }
    }
}

/********************************************************
*                   MISC FUNCTIONS                      *
********************************************************/

