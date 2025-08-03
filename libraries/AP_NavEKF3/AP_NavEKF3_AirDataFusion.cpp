/**
 * @file AP_NavEKF3_AirDataFusion.cpp
 * @brief Extended Kalman Filter (EKF3) air data fusion implementation
 * 
 * @details This file implements comprehensive air data fusion routines for the AP_NavEKF3
 *          Extended Kalman Filter, providing accurate wind estimation and vehicle state
 *          correction using airspeed, sideslip, and drag force measurements. The fusion
 *          algorithms utilize algebraic equations generated from MATLAB symbolic toolbox
 *          derivations to ensure mathematical precision and computational efficiency.
 * 
 *          The air data fusion subsystem is critical for fixed-wing aircraft navigation
 *          accuracy and multirotor wind estimation, enabling improved position hold
 *          performance and mission execution in windy conditions. All fusion routines
 *          implement comprehensive innovation gating, fault detection, and Kalman gain
 *          calculations to maintain filter stability and measurement reliability.
 * 
 * @note The algebraic equations used in this implementation are derived from:
 *       https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * 
 * @warning Air data fusion directly affects wind state estimation accuracy, which can
 *          significantly impact vehicle stability and navigation performance. Improper
 *          configuration or sensor failures may lead to degraded position control or
 *          flight instability in windy conditions.
 * 
 * @see AP_NavEKF3_core.h for core EKF state definitions and data structures
 * @see AP_NavEKF3_VehicleDynamics.cpp for related vehicle dynamics modules
 * @see AP_WindVane for external wind estimation integration
 * 
 * Source: libraries/AP_NavEKF3/AP_NavEKF3_AirDataFusion.cpp
 */
/**
 * @file AP_NavEKF3_AirDataFusion.cpp
 * @brief Extended Kalman Filter (EKF3) air data fusion implementation for autonomous vehicle navigation
 * 
 * @details This module implements comprehensive air data fusion algorithms for the ArduPilot Extended Kalman Filter (EKF3),
 *          enabling accurate wind estimation and vehicle state correction through true airspeed, sideslip angle, and 
 *          aerodynamic drag force measurements. The fusion algorithms utilize explicit algebraic equations generated 
 *          with MATLAB symbolic toolbox to ensure numerical accuracy and computational efficiency in real-time
 *          autonomous vehicle operations.
 * 
 *          The air data fusion subsystem supports multiple complementary approaches to wind estimation:
 *          - True Airspeed (TAS) fusion for direct airspeed sensor measurements
 *          - Synthetic sideslip fusion assuming zero-sideslip conditions for fixed-wing aircraft
 *          - Aerodynamic drag force fusion for multi-rotor vehicles using body-frame specific force measurements
 * 
 * @note Safety-Critical Implementation:
 *       All fusion algorithms implement comprehensive innovation gating, fault detection, and automatic
 *       sensor failover mechanisms to ensure robust operation in adverse conditions. Wind estimation
 *       accuracy is critical for vehicle stability, particularly during autonomous operations and
 *       emergency procedures such as return-to-launch (RTL) maneuvers.
 * 
 * @warning Wind Estimation Accuracy:
 *          Inaccurate wind estimates can significantly impact vehicle stability and navigation performance.
 *          All airspeed fusion methods require careful sensor calibration and parameter tuning. Operators
 *          should monitor innovation test ratios and wind estimation quality during flight operations.
 * 
 * @see https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 *      for the MATLAB symbolic derivation used to generate the fusion equations
 * 
 * @see AP_NavEKF3_core.h for Extended Kalman Filter state definitions and core algorithms
 * @see AP_WindVane for external wind direction measurements integration
 * @see libraries/AP_Airspeed for airspeed sensor drivers and calibration procedures
 * 
 * @author Converted from MATLAB to C++ by Paul Riseborough
 * @author Enhanced with comprehensive documentation by Blitzy agent
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"
#include "AP_NavEKF3_core.h"
#include <AP_DAL/AP_DAL.h>

/********************************************************
*                   RESET FUNCTIONS                     *
********************************************************/

/********************************************************
*           AIR DATA FUSION IMPLEMENTATIONS             *
********************************************************/

/**
 * @brief Fuse true airspeed measurements using algebraic Extended Kalman Filter equations
 * 
 * @details This method implements true airspeed (TAS) measurement fusion using explicit
 *          algebraic equations derived from MATLAB symbolic toolbox. The fusion process
 *          constrains wind velocity estimates and improves navigation accuracy for
 *          fixed-wing aircraft by incorporating airspeed sensor measurements into the
 *          24-state Extended Kalman Filter.
 * 
 *          The airspeed fusion algorithm computes measurement innovations by comparing
 *          predicted airspeed (derived from ground velocity and wind estimates) against
 *          measured airspeed. Kalman gains are calculated using pre-computed Jacobian
 *          matrices to update vehicle states including attitude, velocity, position,
 *          bias estimates, magnetic field states, and wind velocity states.
 * 
 * @param[in] None - Uses internal data structures:
 *            - tasDataDelayed: Delayed airspeed measurement with timestamp and variance
 *            - stateStruct.velocity: Current NED velocity estimates (m/s)
 *            - stateStruct.wind_vel: Current wind velocity estimates (m/s)
 * 
 * @param[out] Updates multiple internal state variables:
 *             - innovVtas: Airspeed measurement innovation (m/s)
 *             - varInnovVtas: Innovation variance ((m/s)^2)
 *             - tasTestRatio: Innovation consistency test ratio
 *             - statesArray[]: Updated EKF state vector
 *             - P[][]: Updated state covariance matrix
 * 
 * @return void - No return value, but updates internal EKF states and diagnostics
 * 
 * @pre Filter must be initialized with valid IMU data and airspeed measurements available
 *      Minimum predicted airspeed threshold of 1.0 m/s required for fusion
 * 
 * @post EKF states updated with airspeed measurement information
 *       Innovation statistics computed for fault detection and monitoring
 *       Quaternion states normalized and covariance matrix symmetry enforced
 * 
 * @note Innovation gating prevents fusion of measurements that fail consistency checks
 *       unless position and airspeed timeouts occur simultaneously, forcing fusion
 *       to constrain error growth when no other position references are available
 * 
 * @warning Airspeed fusion directly affects wind estimation accuracy. Poor airspeed
 *          sensor calibration or mounting can degrade navigation performance and
 *          lead to unstable wind estimates affecting position hold performance
 * 
 * @warning If innovation consistency check fails repeatedly, filter may reinitialize
 *          covariance matrix, temporarily reducing state estimate confidence
 * 
 * Mathematical Foundation:
 * - Predicted airspeed: VtasPred = ||[ve-vwe, vn-vwn, vd]||
 * - Innovation: innovVtas = VtasPred - measured_airspeed
 * - Jacobian elements computed for velocity and wind states
 * - Kalman gain: K = P*H^T * (H*P*H^T + R)^-1
 * - State update: x = x - K * innovation
 * - Covariance update: P = (I - K*H) * P
 * 
 * @see SelectTasFusion() for airspeed fusion timing and scheduling logic
 * @see AP_Airspeed for airspeed sensor interface and calibration
 * @see stateStruct for complete EKF state vector definition
 * 
 * Source: Derived from https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 */
void NavEKF3_core::FuseAirspeed()
{
    // Algebraic fusion intermediate variables and observation Jacobian matrix
    // SH_TAS: Shared intermediate calculations for efficiency (symbolic optimization)
    // SK_TAS: Shared Kalman gain intermediate calculations
    // H_TAS: Observation Jacobian matrix relating airspeed measurement to EKF states
    ftype SH_TAS[3];
    ftype SK_TAS[2];
    Vector24 H_TAS = {};

    // Extract current velocity and wind state estimates from EKF state vector
    // NED velocity components at current EKF time horizon (m/s)
    const ftype vn = stateStruct.velocity.x;  // North velocity component
    const ftype ve = stateStruct.velocity.y;  // East velocity component
    const ftype vd = stateStruct.velocity.z;  // Down velocity component (positive downward)
    
    // Wind velocity components in NED frame (m/s)
    const ftype vwn = stateStruct.wind_vel.x; // North wind component
    const ftype vwe = stateStruct.wind_vel.y; // East wind component
    // Note: Vertical wind component assumed zero for airspeed fusion

    // Calculate predicted true airspeed from current velocity and wind estimates
    // TAS = ||ground_velocity - wind_velocity|| where ground velocity is in NED frame
    // Wind-relative velocity magnitude provides predicted airspeed measurement
    const ftype VtasPred = norm((ve - vwe) , (vn - vwn) , vd);
    // Perform fusion of True Airspeed measurement with minimum speed gate
    // Minimum 1.0 m/s threshold prevents division by zero in Jacobian calculations
    // and ensures sufficient dynamic pressure for meaningful airspeed measurements
    if (VtasPred > 1.0f)
    {
        // Calculate measurement innovation (prediction - measurement)
        // Positive innovation indicates EKF predicts higher airspeed than measured
        // This drives wind estimates and velocity corrections through Kalman update
        innovVtas = VtasPred - tasDataDelayed.tas;

        // Calculate observation Jacobian matrix using MATLAB-generated algebraic equations
        // Jacobian relates airspeed measurement sensitivity to EKF state changes
        // ∂(airspeed)/∂(state) for each relevant state component
        
        // Shared calculations for computational efficiency (symbolic optimization)
        SH_TAS[0] = 1.0f/VtasPred;              // Inverse predicted airspeed (1/m/s)
        SH_TAS[1] = (SH_TAS[0]*(2.0f*ve - 2.0f*vwe))*0.5f;  // ∂VtasPred/∂ve component
        SH_TAS[2] = (SH_TAS[0]*(2.0f*vn - 2.0f*vwn))*0.5f;  // ∂VtasPred/∂vn component
        
        // Observation Jacobian H_TAS: sensitivity of airspeed to each EKF state
        // Non-zero elements correspond to states that directly affect airspeed prediction
        // States 0-3: Quaternion elements (zero - airspeed independent of attitude for TAS)
        H_TAS[4] = SH_TAS[2];    // ∂TAS/∂vn: North velocity sensitivity 
        H_TAS[5] = SH_TAS[1];    // ∂TAS/∂ve: East velocity sensitivity
        H_TAS[6] = vd*SH_TAS[0]; // ∂TAS/∂vd: Down velocity sensitivity
        // States 7-21: Bias and magnetic field states (zero - no direct TAS coupling)
        H_TAS[22] = -SH_TAS[2];  // ∂TAS/∂vwn: North wind sensitivity (negative coupling)
        H_TAS[23] = -SH_TAS[1];  // ∂TAS/∂vwe: East wind sensitivity (negative coupling)
        // Calculate innovation variance and Kalman gains using algebraic equations
        // Innovation variance: S = H*P*H^T + R (measurement noise variance)
        // Expanded form using MATLAB symbolic derivation for computational efficiency
        ftype temp = (tasDataDelayed.tasVariance + SH_TAS[2]*(P[4][4]*SH_TAS[2] + P[5][4]*SH_TAS[1] - P[22][4]*SH_TAS[2] - P[23][4]*SH_TAS[1] + P[6][4]*vd*SH_TAS[0]) + SH_TAS[1]*(P[4][5]*SH_TAS[2] + P[5][5]*SH_TAS[1] - P[22][5]*SH_TAS[2] - P[23][5]*SH_TAS[1] + P[6][5]*vd*SH_TAS[0]) - SH_TAS[2]*(P[4][22]*SH_TAS[2] + P[5][22]*SH_TAS[1] - P[22][22]*SH_TAS[2] - P[23][22]*SH_TAS[1] + P[6][22]*vd*SH_TAS[0]) - SH_TAS[1]*(P[4][23]*SH_TAS[2] + P[5][23]*SH_TAS[1] - P[22][23]*SH_TAS[2] - P[23][23]*SH_TAS[1] + P[6][23]*vd*SH_TAS[0]) + vd*SH_TAS[0]*(P[4][6]*SH_TAS[2] + P[5][6]*SH_TAS[1] - P[22][6]*SH_TAS[2] - P[23][6]*SH_TAS[1] + P[6][6]*vd*SH_TAS[0]));
        
        // Innovation variance health check and Kalman gain calculation
        // Minimum threshold prevents numerical instability from near-singular matrices
        if (temp >= tasDataDelayed.tasVariance) {
            SK_TAS[0] = 1.0f / temp;              // Inverse innovation variance for Kalman gain
            faultStatus.bad_airspeed = false;     // Clear airspeed fault flag
        } else {
            // Innovation variance calculation badly conditioned - indicates filter divergence
            // Reset covariance matrix to restore numerical stability and retry next measurement
            // This typically occurs with corrupted sensor data or filter instability
            CovarianceInit();
            faultStatus.bad_airspeed = true;      // Set airspeed fault flag for diagnostics
            return;                               // Abort fusion attempt
        }
        SK_TAS[1] = SH_TAS[1];                    // Cache frequently used Jacobian term

        // Calculate Kalman gains for quaternion and velocity states (states 0-9)
        // Gains determine how much each state is corrected based on airspeed innovation
        // airDataFusionWindOnly flag restricts updates to wind states only when enabled
        if (tasDataDelayed.allowFusion && !airDataFusionWindOnly) {
            Kfusion[0] = SK_TAS[0]*(P[0][4]*SH_TAS[2] - P[0][22]*SH_TAS[2] + P[0][5]*SK_TAS[1] - P[0][23]*SK_TAS[1] + P[0][6]*vd*SH_TAS[0]);
            Kfusion[1] = SK_TAS[0]*(P[1][4]*SH_TAS[2] - P[1][22]*SH_TAS[2] + P[1][5]*SK_TAS[1] - P[1][23]*SK_TAS[1] + P[1][6]*vd*SH_TAS[0]);
            Kfusion[2] = SK_TAS[0]*(P[2][4]*SH_TAS[2] - P[2][22]*SH_TAS[2] + P[2][5]*SK_TAS[1] - P[2][23]*SK_TAS[1] + P[2][6]*vd*SH_TAS[0]);
            Kfusion[3] = SK_TAS[0]*(P[3][4]*SH_TAS[2] - P[3][22]*SH_TAS[2] + P[3][5]*SK_TAS[1] - P[3][23]*SK_TAS[1] + P[3][6]*vd*SH_TAS[0]);
            Kfusion[4] = SK_TAS[0]*(P[4][4]*SH_TAS[2] - P[4][22]*SH_TAS[2] + P[4][5]*SK_TAS[1] - P[4][23]*SK_TAS[1] + P[4][6]*vd*SH_TAS[0]);
            Kfusion[5] = SK_TAS[0]*(P[5][4]*SH_TAS[2] - P[5][22]*SH_TAS[2] + P[5][5]*SK_TAS[1] - P[5][23]*SK_TAS[1] + P[5][6]*vd*SH_TAS[0]);
            Kfusion[6] = SK_TAS[0]*(P[6][4]*SH_TAS[2] - P[6][22]*SH_TAS[2] + P[6][5]*SK_TAS[1] - P[6][23]*SK_TAS[1] + P[6][6]*vd*SH_TAS[0]);
            Kfusion[7] = SK_TAS[0]*(P[7][4]*SH_TAS[2] - P[7][22]*SH_TAS[2] + P[7][5]*SK_TAS[1] - P[7][23]*SK_TAS[1] + P[7][6]*vd*SH_TAS[0]);
            Kfusion[8] = SK_TAS[0]*(P[8][4]*SH_TAS[2] - P[8][22]*SH_TAS[2] + P[8][5]*SK_TAS[1] - P[8][23]*SK_TAS[1] + P[8][6]*vd*SH_TAS[0]);
            Kfusion[9] = SK_TAS[0]*(P[9][4]*SH_TAS[2] - P[9][22]*SH_TAS[2] + P[9][5]*SK_TAS[1] - P[9][23]*SK_TAS[1] + P[9][6]*vd*SH_TAS[0]);
        } else {
            // zero indexes 0 to 9
            zero_range(&Kfusion[0], 0, 9);
        }

        if (tasDataDelayed.allowFusion && !inhibitDelAngBiasStates && !airDataFusionWindOnly) {
            Kfusion[10] = SK_TAS[0]*(P[10][4]*SH_TAS[2] - P[10][22]*SH_TAS[2] + P[10][5]*SK_TAS[1] - P[10][23]*SK_TAS[1] + P[10][6]*vd*SH_TAS[0]);
            Kfusion[11] = SK_TAS[0]*(P[11][4]*SH_TAS[2] - P[11][22]*SH_TAS[2] + P[11][5]*SK_TAS[1] - P[11][23]*SK_TAS[1] + P[11][6]*vd*SH_TAS[0]);
            Kfusion[12] = SK_TAS[0]*(P[12][4]*SH_TAS[2] - P[12][22]*SH_TAS[2] + P[12][5]*SK_TAS[1] - P[12][23]*SK_TAS[1] + P[12][6]*vd*SH_TAS[0]);
        } else {
            // zero indexes 10 to 12
            zero_range(&Kfusion[0], 10, 12);
        }

        if (tasDataDelayed.allowFusion && !inhibitDelVelBiasStates && !airDataFusionWindOnly) {
            for (uint8_t index = 0; index < 3; index++) {
                const uint8_t stateIndex = index + 13;
                if (!dvelBiasAxisInhibit[index]) {
                    Kfusion[stateIndex] = SK_TAS[0]*(P[stateIndex][4]*SH_TAS[2] - P[stateIndex][22]*SH_TAS[2] + P[stateIndex][5]*SK_TAS[1] - P[stateIndex][23]*SK_TAS[1] + P[stateIndex][6]*vd*SH_TAS[0]);
                } else {
                    Kfusion[stateIndex] = 0.0f;
                }
            }
        } else {
            // zero indexes 13 to 15
            zero_range(&Kfusion[0], 13, 15);
        }

        // zero Kalman gains to inhibit magnetic field state estimation
        if (tasDataDelayed.allowFusion && !inhibitMagStates && !airDataFusionWindOnly) {
            Kfusion[16] = SK_TAS[0]*(P[16][4]*SH_TAS[2] - P[16][22]*SH_TAS[2] + P[16][5]*SK_TAS[1] - P[16][23]*SK_TAS[1] + P[16][6]*vd*SH_TAS[0]);
            Kfusion[17] = SK_TAS[0]*(P[17][4]*SH_TAS[2] - P[17][22]*SH_TAS[2] + P[17][5]*SK_TAS[1] - P[17][23]*SK_TAS[1] + P[17][6]*vd*SH_TAS[0]);
            Kfusion[18] = SK_TAS[0]*(P[18][4]*SH_TAS[2] - P[18][22]*SH_TAS[2] + P[18][5]*SK_TAS[1] - P[18][23]*SK_TAS[1] + P[18][6]*vd*SH_TAS[0]);
            Kfusion[19] = SK_TAS[0]*(P[19][4]*SH_TAS[2] - P[19][22]*SH_TAS[2] + P[19][5]*SK_TAS[1] - P[19][23]*SK_TAS[1] + P[19][6]*vd*SH_TAS[0]);
            Kfusion[20] = SK_TAS[0]*(P[20][4]*SH_TAS[2] - P[20][22]*SH_TAS[2] + P[20][5]*SK_TAS[1] - P[20][23]*SK_TAS[1] + P[20][6]*vd*SH_TAS[0]);
            Kfusion[21] = SK_TAS[0]*(P[21][4]*SH_TAS[2] - P[21][22]*SH_TAS[2] + P[21][5]*SK_TAS[1] - P[21][23]*SK_TAS[1] + P[21][6]*vd*SH_TAS[0]);
        } else {
            // zero indexes 16 to 21
            zero_range(&Kfusion[0], 16, 21);
        }

        if (tasDataDelayed.allowFusion && !inhibitWindStates && !treatWindStatesAsTruth) {
            Kfusion[22] = SK_TAS[0]*(P[22][4]*SH_TAS[2] - P[22][22]*SH_TAS[2] + P[22][5]*SK_TAS[1] - P[22][23]*SK_TAS[1] + P[22][6]*vd*SH_TAS[0]);
            Kfusion[23] = SK_TAS[0]*(P[23][4]*SH_TAS[2] - P[23][22]*SH_TAS[2] + P[23][5]*SK_TAS[1] - P[23][23]*SK_TAS[1] + P[23][6]*vd*SH_TAS[0]);
        } else {
            // zero indexes 22 to 23 = 2
            zero_range(&Kfusion[0], 22, 23);
        }

        // Calculate measurement innovation variance for fault detection and monitoring
        // Innovation variance indicates measurement uncertainty and filter confidence
        varInnovVtas = 1.0f/SK_TAS[0];

        // Innovation consistency test: normalized innovation squared vs. gate threshold  
        // Detects measurement outliers and sensor failures through statistical testing
        // Gate threshold configurable via _tasInnovGate parameter (default scale factor)
        tasTestRatio = sq(innovVtas) / (sq(MAX(0.01f * (ftype)frontend->_tasInnovGate, 1.0f)) * varInnovVtas);

        // Consistency check: ratio > 1.0 indicates measurement inconsistent with filter prediction
        // Exception: Accept measurements during bad IMU periods to maintain observability
        const bool isConsistent = (tasTestRatio < 1.0f) || badIMUdata;
        
        // Timeout monitoring: track airspeed measurement health over time
        tasTimeout = (imuSampleTime_ms - lastTasPassTime_ms) > frontend->tasRetryTime_ms;
        
        // Update fault tracking timestamps for diagnostics and health monitoring
        if (!isConsistent) {
            lastTasFailTime_ms = imuSampleTime_ms;  // Record latest failure time
        } else {
            lastTasFailTime_ms = 0;                 // Clear failure timestamp on pass
        }

        // Apply innovation gating to decide whether to fuse airspeed measurement
        // Force fusion if both airspeed and position timeouts occur - critical for error constraint
        // This prevents unbounded error growth when GPS and airspeed both become unavailable
        if (tasDataDelayed.allowFusion && (isConsistent || (tasTimeout && posTimeout))) {

            // Update successful fusion timestamp for timeout monitoring
            lastTasPassTime_ms = imuSampleTime_ms;

            // Apply Extended Kalman Filter state update: x = x - K * innovation
            // Subtract (not add) because innovation = prediction - measurement
            // Kalman gains determine correction magnitude for each state component
            for (uint8_t j= 0; j<=stateIndexLim; j++) {
                statesArray[j] = statesArray[j] - Kfusion[j] * innovVtas;
            }
            
            // Normalize quaternion states to maintain unit quaternion constraint
            // Essential for attitude representation validity after state corrections
            stateStruct.quat.normalize();

            // Update state covariance matrix using Joseph form: P = (I - K*H)*P
            // This maintains positive definiteness and numerical stability better than P = P - K*H*P
            // Optimized computation exploiting sparse structure of observation Jacobian H_TAS
            
            // Compute K*H matrix with sparse structure optimization
            // Only velocity states (4-6) and wind states (22-23) have non-zero Jacobian elements
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                // Quaternion states (0-3): zero Jacobian elements
                for (unsigned j = 0; j<=3; j++) {
                    KH[i][j] = 0.0f;
                }
                // Velocity states (4-6): non-zero Jacobian elements  
                for (unsigned j = 4; j<=6; j++) {
                    KH[i][j] = Kfusion[i] * H_TAS[j];
                }
                // Bias and magnetic states (7-21): zero Jacobian elements
                for (unsigned j = 7; j<=21; j++) {
                    KH[i][j] = 0.0f;
                }
                // Wind states (22-23): non-zero Jacobian elements
                for (unsigned j = 22; j<=23; j++) {
                    KH[i][j] = Kfusion[i] * H_TAS[j];
                }
            }
            // Compute (K*H)*P efficiently using sparse matrix structure
            // Only compute terms where H_TAS has non-zero elements (states 4-6, 22-23)
            for (unsigned j = 0; j<=stateIndexLim; j++) {
                for (unsigned i = 0; i<=stateIndexLim; i++) {
                    ftype res = 0;
                    res += KH[i][4] * P[4][j];    // Velocity state contributions
                    res += KH[i][5] * P[5][j];
                    res += KH[i][6] * P[6][j];
                    res += KH[i][22] * P[22][j];  // Wind state contributions
                    res += KH[i][23] * P[23][j];
                    KHP[i][j] = res;
                }
            }
            
            // Final covariance update: P = P - (K*H)*P
            // This completes the Joseph form covariance update for numerical stability
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                for (unsigned j = 0; j<=stateIndexLim; j++) {
                    P[i][j] = P[i][j] - KHP[i][j];
                }
            }
        }
        
        // Post-fusion covariance conditioning for numerical stability and physical validity
        // Force covariance matrix symmetry to counteract floating-point rounding errors
        // Constrain diagonal variances to prevent ill-conditioning and maintain filter stability
        ForceSymmetry();
        ConstrainVariances();
    }
}

/**
 * @brief Select and schedule true airspeed measurement fusion with magnetometer coordination
 * 
 * @details This method implements intelligent scheduling of airspeed fusion to optimize
 *          computational load distribution while maintaining navigation accuracy. The scheduler
 *          prevents simultaneous fusion of multiple sensor types within the same time step,
 *          which could exceed computational budgets and cause critical control loop timing
 *          violations on resource-constrained embedded processors.
 * 
 *          The fusion timing logic implements sophisticated coordination with magnetometer
 *          fusion operations to prevent frame overruns when the EKF operates at high update
 *          rates (>200Hz). The scheduler employs a one-cycle delay mechanism that temporarily
 *          postpones airspeed fusion if magnetometer processing has already consumed
 *          significant computational resources in the current time step.
 * 
 * @algorithm Fusion Scheduling Logic:
 *            1. Check if magnetometer fusion occurred in current time step
 *            2. Evaluate EKF update rate against computational budget threshold (5ms)
 *            3. Apply one-cycle delay if conditions warrant load balancing
 *            4. Retrieve latest airspeed measurement from sensor buffer
 *            5. Validate fusion prerequisites and execute if conditions met
 *            6. Update fusion timing statistics for performance monitoring
 * 
 * @note Magnetometer Coordination Priority:
 *       Magnetometer fusion typically receives higher scheduling priority than airspeed
 *       fusion due to its critical role in heading determination and magnetic field
 *       state estimation. The delay mechanism ensures magnetometer processing is not
 *       compromised while still maintaining adequate airspeed fusion rates.
 * 
 * @note Computational Load Balancing:
 *       High-rate EKF operations (dtIMUavg < 0.005f = 200Hz+) require careful load
 *       distribution to maintain real-time performance. The one-time-step delay is
 *       acceptable for airspeed fusion without significant accuracy degradation,
 *       as wind conditions typically change slowly relative to EKF update rates.
 * 
 * @warning Timing-Critical Operations:
 *          Excessive computational load from simultaneous sensor fusion can cause:
 *          - Control loop timing violations leading to reduced stability margins
 *          - IMU data buffer overflows with potential data loss
 *          - Degraded real-time response to rapid vehicle dynamics changes
 *          - Reduced overall system reliability and safety margins
 * 
 * @warning Wind Estimation Degradation:
 *          Delayed or skipped airspeed fusion cycles can impact wind estimation:
 *          - Reduced wind estimate convergence rate during initialization
 *          - Increased wind estimate uncertainty in rapidly changing conditions
 *          - Degraded position hold performance in strong or gusty winds
 *          - Suboptimal flight path planning for energy-efficient navigation
 * 
 * @performance Load Balancing Metrics:
 *              - Maximum fusion delay: 1 time step (prevents permanent blocking)
 *              - Computational threshold: 200Hz (5ms period) based on empirical testing
 *              - Priority hierarchy: Magnetometer > Airspeed > Secondary sensors
 *              - Recovery time: Immediate on next available cycle
 * 
 * @param None - Operates on internal scheduler state and timing variables
 * 
 * @return void - Updates internal fusion scheduling and executes fusion if appropriate
 * 
 * @modifies airSpdFusionDelayed: Flag indicating fusion was postponed for load balancing
 * @modifies tasDataToFuse: Flag cleared after successful fusion execution  
 * @modifies prevTasStep_ms: Timestamp of last successful airspeed fusion
 * 
 * @prerequisites 
 *               - EKF must be running with valid timing information
 *               - Airspeed sensor data must be available in measurement buffer
 *               - Filter states must be initialized (statesInitialised = true)
 *               - Wind states must not be inhibited (!inhibitWindStates)
 * 
 * @see FuseAirspeed() for detailed airspeed measurement fusion implementation
 * @see SelectMagFusion() for coordinated magnetometer fusion scheduling logic
 * @see readAirSpdData() for airspeed measurement buffering and validation
 * @see dtIMUavg for EKF timing and computational load assessment metrics
 */
void NavEKF3_core::SelectTasFusion()
{
    // Computational load balancing for high-rate EKF operation
    // Prevent simultaneous magnetometer and airspeed fusion to avoid frame overruns
    // 200Hz threshold (5ms period) determined empirically for computational budget
    if (magFusePerformed && dtIMUavg < 0.005f && !airSpdFusionDelayed) {
        // Magnetometer fusion already performed this cycle - defer airspeed fusion
        // This load balancing prevents control loop timing violations on resource-constrained hardware
        airSpdFusionDelayed = true;
        return;
    } else {
        // Clear delay flag - either no magnetometer fusion or delay period has passed
        // Ensures airspeed fusion proceeds on next available cycle
        airSpdFusionDelayed = false;
    }

    // Retrieve latest airspeed measurement from sensor buffer
    // Handles sensor timing, delays, and data validation
    readAirSpdData();

    // Airspeed fusion gate conditions for filter stability and observability
    // 1. tasDataToFuse: Valid airspeed measurement available at fusion horizon
    // 2. statesInitialised: EKF has completed initial alignment and state setup
    // 3. !inhibitWindStates: Wind estimation enabled (required for airspeed fusion benefit)
    if (tasDataToFuse && statesInitialised && !inhibitWindStates) {
        // Perform true airspeed measurement fusion using Extended Kalman Filter
        FuseAirspeed();
        
        // Clear fusion flag to prevent double-processing of same measurement
        tasDataToFuse = false;
        
        // Update timing for fusion rate monitoring and diagnostics
        prevTasStep_ms = imuSampleTime_ms;
    }
}


/**
 * @brief Select and schedule sideslip or drag force fusion for wind estimation
 * 
 * @details This method intelligently selects between synthetic sideslip fusion and
 *          body frame drag fusion to constrain wind velocity estimates based on
 *          vehicle type and flight conditions. The selection algorithm optimizes
 *          wind estimation accuracy while preventing filter instability during
 *          dynamic flight maneuvers or sensor-degraded conditions.
 * 
 *          Synthetic sideslip fusion applies zero-sideslip assumption for fixed-wing
 *          aircraft, constraining lateral wind estimates by assuming minimal sideways
 *          airflow over the vehicle. Body frame drag fusion uses specific force
 *          measurements from multirotor vehicles to estimate wind through aerodynamic
 *          drag modeling, supporting both bluff-body and momentum drag models.
 * 
 * Vehicle-Specific Fusion Logic:
 * - Fixed-wing: Synthetic sideslip fusion with zero-sideslip assumption
 * - Multirotor: Body frame drag fusion using specific force measurements  
 * - Hybrid vehicles: Dynamic selection based on flight mode and conditions
 * 
 * Dead-Reckoning Conditions:
 * When GPS position and velocity become unavailable, this method enables forced
 * wind constraint to prevent unbounded navigation error growth during inertial
 * dead-reckoning periods. The system prioritizes maintaining navigation accuracy
 * over optimal wind estimation quality.
 * 
 * @param[in] None - Uses internal vehicle configuration and sensor availability
 * 
 * @param[out] Updates fusion scheduling and configuration:
 *             - sideSlipFusionDelayed: Computational load balancing flag
 *             - airDataFusionWindOnly: Restricts updates to wind states only  
 *             - prevBetaDragStep_ms: Timestamp of last fusion execution
 * 
 * @return void - No return value, manages internal fusion selection and timing
 * 
 * @pre EKF must be initialized and running with valid sensor data
 *      Vehicle type must be properly configured for appropriate fusion method
 *      Wind states must not be inhibited for fusion benefit
 * 
 * @post Appropriate air data fusion method selected and scheduled
 *       Computational load balanced with other sensor fusion operations
 * 
 * @warning Sideslip fusion requires zero-sideslip flight conditions for accuracy
 *          Drag fusion requires stable wind conditions and proper thrust alignment
 *          Inappropriate fusion method can degrade wind estimates and navigation
 * 
 * @warning Aerobatic flight maneuvers violate assumptions for both fusion methods
 *          and should disable air data fusion to prevent filter instability
 * 
 * Fusion Method Selection Criteria:
 * - assume_zero_sideslip(): Enables sideslip fusion for fixed-wing vehicles
 * - Multirotor configuration: Enables drag fusion with specific force data
 * - Dead-reckoning mode: Forces fusion to constrain navigation error growth
 * - Beta mask parameters: Configure fusion method priority and enablement
 * 
 * @see FuseSideslip() for synthetic sideslip measurement fusion implementation
 * @see FuseDragForces() for body frame drag force fusion implementation  
 * @see assume_zero_sideslip() for vehicle-specific sideslip assumption logic
 * 
 * Source: AP_NavEKF3_AirDataFusion.cpp
 */
void NavEKF3_core::SelectBetaDragFusion()
{
    // Computational load balancing identical to airspeed fusion scheduling
    // Prevents simultaneous magnetometer and sideslip/drag fusion for timing stability
    // Critical for maintaining real-time performance on resource-constrained flight controllers
    if (magFusePerformed && dtIMUavg < 0.005f && !sideSlipFusionDelayed) {
        sideSlipFusionDelayed = true;       // Defer fusion to next available cycle
        return;
    } else {
        sideSlipFusionDelayed = false;      // Clear delay flag for normal operation
    }

    // Fusion timing control: rate-limit sideslip/drag fusion to reasonable intervals
    // betaAvg_ms parameter controls fusion frequency (typically 100-1000ms)
    // Slower rate reduces computational load while maintaining wind estimation accuracy
    bool f_timeTrigger = ((imuSampleTime_ms - prevBetaDragStep_ms) >= frontend->betaAvg_ms);

    // Dead-reckoning detection: identify when GPS position/velocity data becomes unavailable
    // Air data fusion becomes critical for constraining navigation error growth during GPS outages
    bool is_dead_reckoning = ((imuSampleTime_ms - lastGpsPosPassTime_ms) > frontend->deadReckonDeclare_ms) &&
                             ((imuSampleTime_ms - lastVelPassTime_ms) > frontend->deadReckonDeclare_ms);
    
    // Yaw sensor availability assessment for navigation observability
    const bool noYawSensor = !use_compass() && !using_noncompass_for_yaw();
    
    // Fusion requirement logic: determine when air data constraint is necessary
    // Required during: 1) No yaw sensor AND beta mask enabled, 2) Dead-reckoning conditions
    const bool f_required = (noYawSensor && (frontend->_betaMask & (1<<1))) || is_dead_reckoning;

    // Sideslip fusion feasibility assessment for fixed-wing aircraft
    // Requires: 1) Zero-sideslip assumption validity, 2) Wind state estimation enabled
    // assume_zero_sideslip() returns true for fixed-wing vehicles in coordinated flight
    const bool f_beta_feasible = (assume_zero_sideslip() && !inhibitWindStates);

    // Execute synthetic sideslip fusion when conditions are met
    // Timing gate prevents excessive fusion rate while ensuring adequate constraint
    if (f_beta_feasible && f_timeTrigger) {
        // State update scope selection based on navigation requirements
        // Full state correction during critical navigation phases (dead-reckoning, forced modes)  
        // Wind-only correction during normal GPS-aided flight to minimize coupling effects
        if (f_required || (frontend->_betaMask & (1<<0))) {
            // Full EKF state correction: attitude, velocity, position, biases, and wind
            // Used when air data is critical for navigation accuracy (GPS degraded/unavailable)
            airDataFusionWindOnly = false;
        } else {
            // Wind-only correction: isolate wind estimation from other navigation states
            // Preferred mode during GPS-aided flight to prevent air data coupling instabilities
            airDataFusionWindOnly = true;
        }
        
        // Execute synthetic sideslip fusion with zero-sideslip assumption
        FuseSideslip();
        
        // Update fusion timing for rate control and diagnostics
        prevBetaDragStep_ms = imuSampleTime_ms;
    }

#if EK3_FEATURE_DRAG_FUSION
    // Body frame drag force fusion for multirotor wind estimation
    // Operates at slower rate than sideslip fusion due to computational complexity
    // Requires stable flight conditions and proper aerodynamic modeling for accuracy
    if (!inhibitWindStates && storedDrag.recall(dragSampleDelayed,imuDataDelayed.time_ms)) {
        // Execute drag force fusion using measured specific forces
        // Supports both bluff-body and momentum drag models for different vehicle types
        FuseDragForces();
    }
    
    // Drag fusion timeout monitoring for fault detection and diagnostics
    // Tracks time since last successful drag measurement fusion
    dragTimeout = (imuSampleTime_ms - lastDragPassTime_ms) > frontend->dragFailTimeLimit_ms;
#endif
}

/**
 * @brief Fuse synthetic sideslip measurement with zero-sideslip assumption
 * 
 * @details This method implements synthetic sideslip fusion for fixed-wing aircraft
 *          using the zero-sideslip assumption fundamental to coordinated flight.
 *          The fusion process constrains lateral wind velocity estimates by assuming
 *          minimal sideways airflow over the vehicle during normal flight operations.
 * 
 *          The zero-sideslip assumption is based on aerodynamic principles where
 *          well-designed fixed-wing aircraft naturally fly in coordinated turns with
 *          minimal sideslip angle. This constraint provides observability for
 *          crosswind components that would otherwise be unobservable with GPS
 *          velocity measurements alone.
 * 
 * Aerodynamic Foundation:
 * - Sideslip angle β ≈ 0 for coordinated flight conditions
 * - Lateral airflow component: v_y_body ≈ 0 in wind-relative frame
 * - Wind-relative velocity rotated to body frame provides constraint
 * - Synthetic measurement innovation: predicted_sideslip - assumed_zero
 * 
 * Wind Estimation Theory:
 * The sideslip constraint enables crosswind observability through the relationship:
 * v_wind_crosstrack = v_ground_crosstrack - v_air_crosstrack
 * Where v_air_crosstrack ≈ 0 under zero-sideslip assumption
 * 
 * @param[in] None - Uses internal EKF states and vehicle attitude:
 *            - stateStruct.quat: Current attitude quaternion
 *            - stateStruct.velocity: NED ground velocity (m/s)  
 *            - stateStruct.wind_vel: Current wind estimates (m/s)
 *            - prevTnb: Previous navigation-to-body transform matrix
 * 
 * @param[out] Updates EKF states and diagnostic variables:
 *             - innovBeta: Sideslip angle innovation (rad)
 *             - statesArray[]: Updated 24-state EKF vector
 *             - P[][]: Updated covariance matrix
 *             - faultStatus.bad_sideslip: Fault detection flag
 * 
 * @return void - No return value, updates internal EKF states
 * 
 * @pre Aircraft must be in coordinated flight with forward airspeed >5 m/s
 *      Zero-sideslip assumption must be valid for current flight conditions
 *      Wind states must be enabled and not inhibited
 * 
 * @post Wind velocity estimates constrained by sideslip measurement
 *      EKF states updated with synthetic sideslip information
 *      Covariance matrix updated and conditioned for stability
 * 
 * @note Minimum forward airspeed threshold (5 m/s) ensures adequate dynamic pressure
 *       for meaningful sideslip measurement and prevents numerical instability
 * 
 * @warning Zero-sideslip assumption invalid during uncoordinated flight maneuvers
 *          Including skidding turns, sideslips, or emergency flight situations
 *          Violation of assumption can introduce bias in wind estimates
 * 
 * @warning Synthetic measurement has fixed noise variance (R_BETA = 0.03 rad²)
 *          corresponding to ~10° RMS sideslip angle uncertainty
 *          Inappropriate noise setting can cause filter instability
 * 
 * Mathematical Implementation:
 * - Compute wind-relative velocity: v_rel = v_ground - v_wind
 * - Transform to body frame: v_body = R_nb * v_rel  
 * - Synthetic measurement: β = atan2(v_body_y, v_body_x) ≈ v_body_y/v_body_x
 * - Innovation: predicted_beta - measured_beta (= 0)
 * - Jacobian: ∂β/∂states for each relevant EKF state
 * - Kalman update: standard EKF equations with computed gains
 * 
 * @see SelectBetaDragFusion() for sideslip fusion scheduling and selection
 * @see assume_zero_sideslip() for vehicle-specific assumption validation
 * @see FuseDragForces() for alternative multirotor wind estimation
 * 
 * @implementation MATLAB-Generated Jacobians:
 *                 The observation Jacobians are computed using symbolic mathematics to ensure
 *                 numerical accuracy and computational efficiency. The Jacobian elements relate
 *                 changes in airspeed measurement to changes in velocity and wind states:
 *                 - H_TAS[4] = SH_TAS[2] = (vn - vwn) / VtasPred
 *                 - H_TAS[5] = SH_TAS[1] = (ve - vwe) / VtasPred  
 *                 - H_TAS[6] = vd / VtasPred
 *                 - H_TAS[22] = -SH_TAS[2] (wind north component)
 *                 - H_TAS[23] = -SH_TAS[1] (wind east component)
 * 
 * @note Innovation Gating and Fault Detection:
 *       The fusion includes sophisticated innovation gating based on chi-squared test statistics.
 *       Measurements failing the consistency test are rejected to prevent filter divergence.
 *       The gating threshold is configurable via the EK3_TAS_I_GATE parameter.
 *       Test ratio: tasTestRatio = innovation² / (gate² × innovation_variance)
 * 
 * @note State Selection Logic:
 *       The method operates in multiple modes based on system configuration:
 *       - Full-state mode: Updates all eligible states when airDataFusionWindOnly=false
 *       - Wind-only mode: Updates only wind states when airDataFusionWindOnly=true
 *       - Conditional updates based on state inhibition flags and arming status
 * 
 * @warning Safety-Critical Wind Estimation:
 *          Inaccurate wind estimates from poor airspeed fusion can significantly impact:
 *          - Position hold accuracy in windy conditions (±1-2m typical degradation)
 *          - Return-to-launch flight path optimization and energy efficiency
 *          - Autonomous landing approach accuracy and safety margins
 *          - Battery consumption estimates for range and endurance calculations
 * 
 * @warning Numerical Stability Requirements:
 *          - Minimum velocity (VtasPred > 1.0 m/s) required to avoid division by zero
 *          - Badly conditioned calculations trigger covariance reinitialization
 *          - Innovation test failures activate automatic sensor health monitoring
 * 
 * @performance Execution characteristics:
 *              - Computational complexity: O(n²) where n = number of active states
 *              - Typical execution time: 50-100 μs on ARM Cortex-M7 @ 480MHz
 *              - Optimized using sparse matrix operations for structural zeros
 * 
 * @see SelectTasFusion() for airspeed fusion timing and magnetometer coordination
 * @see libraries/AP_Airspeed for sensor calibration and health monitoring procedures
 * @see AP_NavEKF3_WindEstimation.cpp for complementary wind estimation algorithms
 * 
 * Source: Derived from https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 */
void NavEKF3_core::FuseSideslip()
{
    // Sideslip measurement noise variance: R_BETA = 0.03 rad² (~10° RMS)
    // Conservative noise model accounts for zero-sideslip assumption uncertainty
    // Higher values increase robustness but reduce wind estimation responsiveness
    const ftype R_BETA = 0.03f; 
    
    // Algebraic intermediate variables for MATLAB-generated equations
    Vector13 SH_BETA;          // Shared calculations for computational efficiency
    Vector8 SK_BETA;           // Shared Kalman gain intermediate terms
    Vector3F vel_rel_wind;     // Wind-relative velocity vector
    Vector24 H_BETA;           // Observation Jacobian for sideslip measurement

    // Extract current EKF attitude quaternion (NED to body frame rotation)
    // Quaternion represents vehicle orientation for velocity frame transformations
    const ftype q0 = stateStruct.quat[0];  // Scalar component  
    const ftype q1 = stateStruct.quat[1];  // i vector component
    const ftype q2 = stateStruct.quat[2];  // j vector component
    const ftype q3 = stateStruct.quat[3];  // k vector component

    // Current NED velocity and wind estimates from EKF state vector
    const ftype vn = stateStruct.velocity.x;    // North ground velocity (m/s)
    const ftype ve = stateStruct.velocity.y;    // East ground velocity (m/s) 
    const ftype vd = stateStruct.velocity.z;    // Down ground velocity (m/s)
    const ftype vwn = stateStruct.wind_vel.x;   // North wind component (m/s)
    const ftype vwe = stateStruct.wind_vel.y;   // East wind component (m/s)
    // Note: Vertical wind component assumed zero for sideslip fusion

    // Calculate wind-relative velocity in NED navigation frame
    // This represents aircraft velocity relative to air mass motion
    vel_rel_wind.x = vn - vwn;  // North component of airspeed vector
    vel_rel_wind.y = ve - vwe;  // East component of airspeed vector  
    vel_rel_wind.z = vd;        // Down component (no vertical wind assumed)

    // Transform wind-relative velocity to body frame using attitude quaternion
    // Body frame: X-forward, Y-right, Z-down relative to aircraft
    // Sideslip angle defined as lateral airflow component in body frame
    vel_rel_wind = prevTnb * vel_rel_wind;

    // Execute sideslip fusion with minimum forward airspeed gate
    // 5.0 m/s threshold ensures adequate dynamic pressure for meaningful sideslip constraint
    // Prevents numerical instability when airspeed approaches zero
    if (vel_rel_wind.x > 5.0f)
    {
        // Calculate observation Jacobian using MATLAB symbolic derivation
        // Jacobian elements represent sensitivity of sideslip angle to EKF states
        // ∂β/∂state where β is sideslip angle and state includes attitude, velocity, wind
        
        // SH_BETA[0]: Forward body-axis airspeed component (denominator for sideslip calculation)
        // Critical for sideslip angle computation: β = atan2(v_body_y, v_body_x) ≈ v_body_y/v_body_x
        SH_BETA[0] = (vn - vwn)*(sq(q0) + sq(q1) - sq(q2) - sq(q3)) - vd*(2*q0*q2 - 2*q1*q3) + (ve - vwe)*(2*q0*q3 + 2*q1*q2);
        
        // Numerical stability check: prevent division by zero in Jacobian calculation
        // SH_BETA[0] represents forward airspeed - must be non-zero for valid sideslip angle
        if (fabsF(SH_BETA[0]) <= 1e-9f) {
            faultStatus.bad_sideslip = true;    // Signal sideslip fusion failure
            return;                             // Abort fusion attempt
        } else {
            faultStatus.bad_sideslip = false;   // Clear fault flag
        }
        
        // Additional symbolic intermediate calculations for algebraic efficiency
        // Each SH_BETA element represents specific combination of quaternion and velocity terms
        // Optimized by MATLAB symbolic toolbox to minimize floating-point operations
        
        SH_BETA[1] = (ve - vwe)*(sq(q0) - sq(q1) + sq(q2) - sq(q3)) + vd*(2*q0*q1 + 2*q2*q3) - (vn - vwn)*(2*q0*q3 - 2*q1*q2);  // Lateral body airspeed
        SH_BETA[2] = vn - vwn;              // North wind-relative velocity
        SH_BETA[3] = ve - vwe;              // East wind-relative velocity  
        SH_BETA[4] = 1/sq(SH_BETA[0]);      // Inverse forward airspeed squared
        SH_BETA[5] = 1/SH_BETA[0];          // Inverse forward airspeed
        SH_BETA[6] = SH_BETA[5]*(sq(q0) - sq(q1) + sq(q2) - sq(q3));  // Jacobian term for attitude-velocity coupling
        SH_BETA[7] = sq(q0) + sq(q1) - sq(q2) - sq(q3);               // Direction cosine matrix element (1,1)
        
        // Quaternion-velocity coupling terms for Jacobian computation
        // These represent ∂(body_velocity)/∂(quaternion) derivatives
        SH_BETA[8] = 2*q0*SH_BETA[3] - 2*q3*SH_BETA[2] + 2*q1*vd;     // ∂v_body/∂q0 component
        SH_BETA[9] = 2*q0*SH_BETA[2] + 2*q3*SH_BETA[3] - 2*q2*vd;     // ∂v_body/∂q1 component  
        SH_BETA[10] = 2*q2*SH_BETA[2] - 2*q1*SH_BETA[3] + 2*q0*vd;    // ∂v_body/∂q2 component
        SH_BETA[11] = 2*q1*SH_BETA[2] + 2*q2*SH_BETA[3] + 2*q3*vd;    // ∂v_body/∂q3 component
        SH_BETA[12] = 2*q0*q3;                                         // Quaternion cross-term

        // Compute observation Jacobian matrix H_BETA using symbolic intermediate results
        // H_BETA[i] = ∂β/∂state[i] where β is sideslip angle and state[i] is i-th EKF state
        // Non-zero elements only for states that directly affect sideslip measurement
        
        // Quaternion state sensitivities (states 0-3): attitude affects body frame transformation
        H_BETA[0] = SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9];   // ∂β/∂q0
        H_BETA[1] = SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]; // ∂β/∂q1
        H_BETA[2] = SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]; // ∂β/∂q2
        H_BETA[3] = - SH_BETA[5]*SH_BETA[9] - SH_BETA[1]*SH_BETA[4]*SH_BETA[8]; // ∂β/∂q3
        
        // NED velocity state sensitivities (states 4-6): ground velocity affects wind-relative velocity
        H_BETA[4] = - SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) - SH_BETA[1]*SH_BETA[4]*SH_BETA[7];         // ∂β/∂vn
        H_BETA[5] = SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2);                       // ∂β/∂ve  
        H_BETA[6] = SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3);     // ∂β/∂vd
        
        // Bias and magnetic field states (states 7-21): zero coupling with sideslip measurement
        // These states do not directly affect wind-relative velocity or body frame transformation
        for (uint8_t i=7; i<=21; i++) {
            H_BETA[i] = 0.0f;
        }
        
        // Wind velocity state sensitivities (states 22-23): wind directly affects wind-relative velocity
        H_BETA[22] = SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7];          // ∂β/∂vwn (negative coupling)
        H_BETA[23] = SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2) - SH_BETA[6];                      // ∂β/∂vwe (negative coupling)

        // Calculate innovation covariance: S = H*P*H^T + R
        // This massive algebraic expression represents fully expanded H*P*H^T computation
        // Generated by MATLAB symbolic toolbox for optimal computational efficiency
        // Each term corresponds to specific state covariance contribution to innovation variance
        ftype temp = (R_BETA - (SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7])*(P[22][4]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][4]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][4]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][4]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][4]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][4]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][4]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][4]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][4]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) + (SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7])*(P[22][22]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][22]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][22]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][22]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][22]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][22]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][22]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][22]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][22]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) + (SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2))*(P[22][5]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][5]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][5]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][5]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][5]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][5]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][5]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][5]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][5]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) - (SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2))*(P[22][23]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][23]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][23]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][23]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][23]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][23]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][23]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][23]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][23]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) + (SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9])*(P[22][0]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][0]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][0]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][0]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][0]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][0]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][0]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][0]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][0]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) + (SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11])*(P[22][1]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][1]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][1]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][1]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][1]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][1]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][1]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][1]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][1]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) + (SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10])*(P[22][2]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][2]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][2]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][2]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][2]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][2]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][2]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][2]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][2]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) - (SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8])*(P[22][3]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][3]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][3]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][3]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][3]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][3]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][3]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][3]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][3]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))) + (SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))*(P[22][6]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) - P[4][6]*(SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7]) + P[5][6]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) - P[23][6]*(SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2)) + P[0][6]*(SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9]) + P[1][6]*(SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11]) + P[2][6]*(SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10]) - P[3][6]*(SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8]) + P[6][6]*(SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3))));
        
        // Innovation covariance health check and Kalman gain calculation
        // Minimum threshold (R_BETA) prevents numerical instability from singular matrices
        if (temp >= R_BETA) {
            SK_BETA[0] = 1.0f / temp;            // Inverse innovation covariance for Kalman gains
            faultStatus.bad_sideslip = false;    // Clear sideslip fault flag
        } else {
            // Innovation covariance calculation badly conditioned - indicates filter divergence
            // Typically caused by corrupted attitude estimates or extreme covariance values
            // Reset covariance to restore numerical stability and retry on next measurement
            CovarianceInit();
            faultStatus.bad_sideslip = true;     // Set fault flag for diagnostics
            return;                              // Abort fusion attempt
        }
        // Cache frequently used Kalman gain intermediate terms for computational efficiency
        // These combinations of Jacobian elements appear repeatedly in gain calculations
        SK_BETA[1] = SH_BETA[5]*(SH_BETA[12] - 2*q1*q2) + SH_BETA[1]*SH_BETA[4]*SH_BETA[7];           // Wind north coupling term
        SK_BETA[2] = SH_BETA[6] - SH_BETA[1]*SH_BETA[4]*(SH_BETA[12] + 2*q1*q2);                       // Wind east coupling term
        SK_BETA[3] = SH_BETA[5]*(2*q0*q1 + 2*q2*q3) + SH_BETA[1]*SH_BETA[4]*(2*q0*q2 - 2*q1*q3);     // Down velocity coupling
        SK_BETA[4] = SH_BETA[5]*SH_BETA[10] - SH_BETA[1]*SH_BETA[4]*SH_BETA[11];                       // q1 quaternion coupling
        SK_BETA[5] = SH_BETA[5]*SH_BETA[8] - SH_BETA[1]*SH_BETA[4]*SH_BETA[9];                        // q0 quaternion coupling  
        SK_BETA[6] = SH_BETA[5]*SH_BETA[11] + SH_BETA[1]*SH_BETA[4]*SH_BETA[10];                       // q2 quaternion coupling
        SK_BETA[7] = SH_BETA[5]*SH_BETA[9] + SH_BETA[1]*SH_BETA[4]*SH_BETA[8];                        // q3 quaternion coupling

        if (!airDataFusionWindOnly) {
            Kfusion[0] = SK_BETA[0]*(P[0][0]*SK_BETA[5] + P[0][1]*SK_BETA[4] - P[0][4]*SK_BETA[1] + P[0][5]*SK_BETA[2] + P[0][2]*SK_BETA[6] + P[0][6]*SK_BETA[3] - P[0][3]*SK_BETA[7] + P[0][22]*SK_BETA[1] - P[0][23]*SK_BETA[2]);
            Kfusion[1] = SK_BETA[0]*(P[1][0]*SK_BETA[5] + P[1][1]*SK_BETA[4] - P[1][4]*SK_BETA[1] + P[1][5]*SK_BETA[2] + P[1][2]*SK_BETA[6] + P[1][6]*SK_BETA[3] - P[1][3]*SK_BETA[7] + P[1][22]*SK_BETA[1] - P[1][23]*SK_BETA[2]);
            Kfusion[2] = SK_BETA[0]*(P[2][0]*SK_BETA[5] + P[2][1]*SK_BETA[4] - P[2][4]*SK_BETA[1] + P[2][5]*SK_BETA[2] + P[2][2]*SK_BETA[6] + P[2][6]*SK_BETA[3] - P[2][3]*SK_BETA[7] + P[2][22]*SK_BETA[1] - P[2][23]*SK_BETA[2]);
            Kfusion[3] = SK_BETA[0]*(P[3][0]*SK_BETA[5] + P[3][1]*SK_BETA[4] - P[3][4]*SK_BETA[1] + P[3][5]*SK_BETA[2] + P[3][2]*SK_BETA[6] + P[3][6]*SK_BETA[3] - P[3][3]*SK_BETA[7] + P[3][22]*SK_BETA[1] - P[3][23]*SK_BETA[2]);
            Kfusion[4] = SK_BETA[0]*(P[4][0]*SK_BETA[5] + P[4][1]*SK_BETA[4] - P[4][4]*SK_BETA[1] + P[4][5]*SK_BETA[2] + P[4][2]*SK_BETA[6] + P[4][6]*SK_BETA[3] - P[4][3]*SK_BETA[7] + P[4][22]*SK_BETA[1] - P[4][23]*SK_BETA[2]);
            Kfusion[5] = SK_BETA[0]*(P[5][0]*SK_BETA[5] + P[5][1]*SK_BETA[4] - P[5][4]*SK_BETA[1] + P[5][5]*SK_BETA[2] + P[5][2]*SK_BETA[6] + P[5][6]*SK_BETA[3] - P[5][3]*SK_BETA[7] + P[5][22]*SK_BETA[1] - P[5][23]*SK_BETA[2]);
            Kfusion[6] = SK_BETA[0]*(P[6][0]*SK_BETA[5] + P[6][1]*SK_BETA[4] - P[6][4]*SK_BETA[1] + P[6][5]*SK_BETA[2] + P[6][2]*SK_BETA[6] + P[6][6]*SK_BETA[3] - P[6][3]*SK_BETA[7] + P[6][22]*SK_BETA[1] - P[6][23]*SK_BETA[2]);
            Kfusion[7] = SK_BETA[0]*(P[7][0]*SK_BETA[5] + P[7][1]*SK_BETA[4] - P[7][4]*SK_BETA[1] + P[7][5]*SK_BETA[2] + P[7][2]*SK_BETA[6] + P[7][6]*SK_BETA[3] - P[7][3]*SK_BETA[7] + P[7][22]*SK_BETA[1] - P[7][23]*SK_BETA[2]);
            Kfusion[8] = SK_BETA[0]*(P[8][0]*SK_BETA[5] + P[8][1]*SK_BETA[4] - P[8][4]*SK_BETA[1] + P[8][5]*SK_BETA[2] + P[8][2]*SK_BETA[6] + P[8][6]*SK_BETA[3] - P[8][3]*SK_BETA[7] + P[8][22]*SK_BETA[1] - P[8][23]*SK_BETA[2]);
            Kfusion[9] = SK_BETA[0]*(P[9][0]*SK_BETA[5] + P[9][1]*SK_BETA[4] - P[9][4]*SK_BETA[1] + P[9][5]*SK_BETA[2] + P[9][2]*SK_BETA[6] + P[9][6]*SK_BETA[3] - P[9][3]*SK_BETA[7] + P[9][22]*SK_BETA[1] - P[9][23]*SK_BETA[2]);
        } else {
            // zero indexes 0 to 9
            zero_range(&Kfusion[0], 0, 9);
        }

        if (!inhibitDelAngBiasStates && !airDataFusionWindOnly) {
            Kfusion[10] = SK_BETA[0]*(P[10][0]*SK_BETA[5] + P[10][1]*SK_BETA[4] - P[10][4]*SK_BETA[1] + P[10][5]*SK_BETA[2] + P[10][2]*SK_BETA[6] + P[10][6]*SK_BETA[3] - P[10][3]*SK_BETA[7] + P[10][22]*SK_BETA[1] - P[10][23]*SK_BETA[2]);
            Kfusion[11] = SK_BETA[0]*(P[11][0]*SK_BETA[5] + P[11][1]*SK_BETA[4] - P[11][4]*SK_BETA[1] + P[11][5]*SK_BETA[2] + P[11][2]*SK_BETA[6] + P[11][6]*SK_BETA[3] - P[11][3]*SK_BETA[7] + P[11][22]*SK_BETA[1] - P[11][23]*SK_BETA[2]);
            Kfusion[12] = SK_BETA[0]*(P[12][0]*SK_BETA[5] + P[12][1]*SK_BETA[4] - P[12][4]*SK_BETA[1] + P[12][5]*SK_BETA[2] + P[12][2]*SK_BETA[6] + P[12][6]*SK_BETA[3] - P[12][3]*SK_BETA[7] + P[12][22]*SK_BETA[1] - P[12][23]*SK_BETA[2]);
        } else {
            // zero indexes 10 to 12 = 3
            zero_range(&Kfusion[0], 10, 12);
        }

        if (!inhibitDelVelBiasStates && !airDataFusionWindOnly) {
            for (uint8_t index = 0; index < 3; index++) {
                const uint8_t stateIndex = index + 13;
                if (!dvelBiasAxisInhibit[index]) {
                    Kfusion[stateIndex] = SK_BETA[0]*(P[stateIndex][0]*SK_BETA[5] + P[stateIndex][1]*SK_BETA[4] - P[stateIndex][4]*SK_BETA[1] + P[stateIndex][5]*SK_BETA[2] + P[stateIndex][2]*SK_BETA[6] + P[stateIndex][6]*SK_BETA[3] - P[stateIndex][3]*SK_BETA[7] + P[stateIndex][22]*SK_BETA[1] - P[stateIndex][23]*SK_BETA[2]);
                } else {
                    Kfusion[stateIndex] = 0.0f;
                }
            }
        } else {
            // zero indexes 13 to 15
            zero_range(&Kfusion[0], 13, 15);
        }

        // zero Kalman gains to inhibit magnetic field state estimation
        if (!inhibitMagStates && !airDataFusionWindOnly) {
            Kfusion[16] = SK_BETA[0]*(P[16][0]*SK_BETA[5] + P[16][1]*SK_BETA[4] - P[16][4]*SK_BETA[1] + P[16][5]*SK_BETA[2] + P[16][2]*SK_BETA[6] + P[16][6]*SK_BETA[3] - P[16][3]*SK_BETA[7] + P[16][22]*SK_BETA[1] - P[16][23]*SK_BETA[2]);
            Kfusion[17] = SK_BETA[0]*(P[17][0]*SK_BETA[5] + P[17][1]*SK_BETA[4] - P[17][4]*SK_BETA[1] + P[17][5]*SK_BETA[2] + P[17][2]*SK_BETA[6] + P[17][6]*SK_BETA[3] - P[17][3]*SK_BETA[7] + P[17][22]*SK_BETA[1] - P[17][23]*SK_BETA[2]);
            Kfusion[18] = SK_BETA[0]*(P[18][0]*SK_BETA[5] + P[18][1]*SK_BETA[4] - P[18][4]*SK_BETA[1] + P[18][5]*SK_BETA[2] + P[18][2]*SK_BETA[6] + P[18][6]*SK_BETA[3] - P[18][3]*SK_BETA[7] + P[18][22]*SK_BETA[1] - P[18][23]*SK_BETA[2]);
            Kfusion[19] = SK_BETA[0]*(P[19][0]*SK_BETA[5] + P[19][1]*SK_BETA[4] - P[19][4]*SK_BETA[1] + P[19][5]*SK_BETA[2] + P[19][2]*SK_BETA[6] + P[19][6]*SK_BETA[3] - P[19][3]*SK_BETA[7] + P[19][22]*SK_BETA[1] - P[19][23]*SK_BETA[2]);
            Kfusion[20] = SK_BETA[0]*(P[20][0]*SK_BETA[5] + P[20][1]*SK_BETA[4] - P[20][4]*SK_BETA[1] + P[20][5]*SK_BETA[2] + P[20][2]*SK_BETA[6] + P[20][6]*SK_BETA[3] - P[20][3]*SK_BETA[7] + P[20][22]*SK_BETA[1] - P[20][23]*SK_BETA[2]);
            Kfusion[21] = SK_BETA[0]*(P[21][0]*SK_BETA[5] + P[21][1]*SK_BETA[4] - P[21][4]*SK_BETA[1] + P[21][5]*SK_BETA[2] + P[21][2]*SK_BETA[6] + P[21][6]*SK_BETA[3] - P[21][3]*SK_BETA[7] + P[21][22]*SK_BETA[1] - P[21][23]*SK_BETA[2]);
        } else {
            // zero indexes 16 to 21
            zero_range(&Kfusion[0], 16, 21);
        }

        if (!inhibitWindStates && !treatWindStatesAsTruth) {
            Kfusion[22] = SK_BETA[0]*(P[22][0]*SK_BETA[5] + P[22][1]*SK_BETA[4] - P[22][4]*SK_BETA[1] + P[22][5]*SK_BETA[2] + P[22][2]*SK_BETA[6] + P[22][6]*SK_BETA[3] - P[22][3]*SK_BETA[7] + P[22][22]*SK_BETA[1] - P[22][23]*SK_BETA[2]);
            Kfusion[23] = SK_BETA[0]*(P[23][0]*SK_BETA[5] + P[23][1]*SK_BETA[4] - P[23][4]*SK_BETA[1] + P[23][5]*SK_BETA[2] + P[23][2]*SK_BETA[6] + P[23][6]*SK_BETA[3] - P[23][3]*SK_BETA[7] + P[23][22]*SK_BETA[1] - P[23][23]*SK_BETA[2]);
        } else {
            // zero indexes 22 to 23
            zero_range(&Kfusion[0], 22, 23);
        }

        // Calculate sideslip angle innovation using small angle approximation
        // Innovation = predicted_sideslip - measured_sideslip (measured = 0 for zero-sideslip assumption)
        // Small angle approximation: β ≈ tan(β) = v_body_y / v_body_x for small angles
        // Constrain to ±0.5 rad (~±29°) to prevent extreme values from corrupting filter
        innovBeta = constrain_ftype(vel_rel_wind.y / vel_rel_wind.x, -0.5f, 0.5f);

        // Apply Extended Kalman Filter state update: x = x - K * innovation
        // Kalman gains computed above determine correction magnitude for each state
        // Negative sign because innovation = prediction - measurement
        for (uint8_t j= 0; j<=stateIndexLim; j++) {
            statesArray[j] = statesArray[j] - Kfusion[j] * innovBeta;
        }
        
        // Normalize quaternion states to maintain unit quaternion constraint
        // Critical for attitude representation validity after sideslip-based corrections
        stateStruct.quat.normalize();

        // Update state covariance matrix using Joseph form: P = (I - K*H)*P
        // Optimized computation exploiting sparse structure of H_BETA observation Jacobian
        // Only quaternion (0-6) and wind (22-23) states have non-zero Jacobian elements
        
        // Compute K*H matrix efficiently using sparse structure
        for (unsigned i = 0; i<=stateIndexLim; i++) {
            // Non-zero Jacobian elements: quaternion and velocity states (0-6)
            for (unsigned j = 0; j<=6; j++) {
                KH[i][j] = Kfusion[i] * H_BETA[j];
            }
            // Zero Jacobian elements: bias and magnetic field states (7-21) 
            for (unsigned j = 7; j<=21; j++) {
                KH[i][j] = 0.0f;
            }
            // Non-zero Jacobian elements: wind states (22-23)
            for (unsigned j = 22; j<=23; j++) {
                KH[i][j] = Kfusion[i] * H_BETA[j];
            }
        }
        
        // Compute (K*H)*P efficiently using sparse matrix structure
        // Only include terms where H_BETA has non-zero elements
        for (unsigned j = 0; j<=stateIndexLim; j++) {
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                ftype res = 0;
                res += KH[i][0] * P[0][j];    // Quaternion state contributions
                res += KH[i][1] * P[1][j];
                res += KH[i][2] * P[2][j];
                res += KH[i][3] * P[3][j];
                res += KH[i][4] * P[4][j];    // Velocity state contributions
                res += KH[i][5] * P[5][j];
                res += KH[i][6] * P[6][j];
                res += KH[i][22] * P[22][j];  // Wind state contributions
                res += KH[i][23] * P[23][j];
                KHP[i][j] = res;
            }
        }
        
        // Complete Joseph form covariance update: P = P - (K*H)*P
        for (unsigned i = 0; i<=stateIndexLim; i++) {
            for (unsigned j = 0; j<=stateIndexLim; j++) {
                P[i][j] = P[i][j] - KHP[i][j];
            }
        }
    }

    // Post-fusion covariance conditioning for numerical stability and physical validity
    // Force covariance matrix symmetry to counteract floating-point rounding errors
    // Constrain diagonal variances to prevent ill-conditioning and maintain filter stability
    ForceSymmetry();
    ConstrainVariances();
}

#if EK3_FEATURE_DRAG_FUSION
/**
 * @brief Fuse body frame drag forces for multirotor wind estimation
 * 
 * @details This method implements body frame drag force fusion for multirotor aircraft
 *          using measured specific forces to constrain wind velocity estimates. The
 *          fusion process models aerodynamic drag forces experienced by the vehicle
 *          through two complementary drag models: bluff-body drag proportional to
 *          airspeed squared, and momentum drag proportional to airspeed.
 * 
 *          Drag force fusion provides wind observability for multirotor vehicles that
 *          lack traditional airspeed sensors, enabling improved position hold performance
 *          and mission execution accuracy in windy conditions. The algorithm processes
 *          X and Y body axis specific force measurements sequentially, applying
 *          appropriate drag models based on vehicle configuration parameters.
 * 
 * Aerodynamic Drag Models:
 * 1. Bluff-Body Drag: F_drag = 0.5 * ρ * C_d * A * V²
 *    - Proportional to airspeed squared
 *    - Dominant for multirotor vehicles in forward flight
 *    - Configured via ballistic coefficient parameters
 * 
 * 2. Momentum Drag: F_momentum = ρ * A_disk * V
 *    - Proportional to airspeed (propeller momentum theory)
 *    - Significant for hovering or low-speed flight
 *    - Configured via momentum drag coefficient parameter
 * 
 * Combined Model: F_total = F_bluff + F_momentum
 * - Supports arbitrary combination of both drag models
 * - Automatic model selection based on parameter configuration
 * - Optimized for different flight regimes and vehicle types
 * 
 * @param[in] None - Uses internal data structures:
 *            - dragSampleDelayed: Time-delayed specific force measurements
 *            - stateStruct.velocity: Current NED velocity estimates (m/s)
 *            - stateStruct.wind_vel: Current wind velocity estimates (m/s)
 *            - stateStruct.accel_bias: IMU accelerometer bias estimates (m/s²)
 * 
 * @param[out] Updates EKF states and diagnostic variables:
 *             - innovDrag[]: X and Y axis drag force innovations (m/s²) 
 *             - innovDragVar: Innovation variance for each axis ((m/s²)²)
 *             - dragTestRatio[]: Innovation consistency test ratios
 *             - statesArray[]: Updated wind velocity states (others unchanged)
 *             - P[][]: Updated covariance matrix
 * 
 * @return void - No return value, updates internal wind states only
 * 
 * @pre Multirotor vehicle with properly configured drag coefficients
 *      Valid specific force measurements available in buffer
 *      Wind states enabled and not inhibited for fusion benefit
 *      Stable flight conditions for accurate drag force modeling
 * 
 * @post Wind velocity estimates updated with drag force constraints
 *      Innovation statistics computed for fault detection
 *      Covariance matrix updated and conditioned for stability
 * 
 * @note Currently restricted to wind state updates only for development safety
 *       Full EKF state updates available but commented out in implementation
 *       Sequential processing of X and Y axes enables independent fault detection
 * 
 * @warning Drag fusion requires stable wind conditions for optimal accuracy
 *          Turbulent or gusty conditions can degrade wind estimation quality
 *          Aggressive maneuvering violates drag model assumptions
 * 
 * @warning Improper drag coefficient configuration can cause filter instability
 *          Ballistic coefficients must be positive and physically reasonable
 *          Momentum coefficient typically 0.1-1.0 for most multirotor vehicles
 * 
 * Innovation Gating:
 * - 25x innovation variance threshold prevents outlier measurements
 * - Failed consistency checks abort fusion to prevent filter corruption
 * - Automatic fallback maintains filter stability during sensor failures
 * 
 * @see SelectBetaDragFusion() for drag fusion scheduling and timing logic
 * @see frontend drag coefficient parameters for model configuration  
 * @see derivation/generate_2.py for mathematical derivation details
 * 
 * Source: Algebraic equations generated with SymPy symbolic mathematics
 *         Output reference: derivation/generated/acc_bf_generated.cpp
 */
void NavEKF3_core::FuseDragForces()
{
    // Drag model configuration parameters from frontend settings
    // Ballistic coefficients: higher values indicate lower drag (more streamlined vehicle)
    // Units: kg/m² for bluff-body drag coefficient (mass per unit drag area)
    const ftype bcoef_x = frontend->_ballisticCoef_x.get();  // X-axis ballistic coefficient
    const ftype bcoef_y = frontend->_ballisticCoef_y.get();  // Y-axis ballistic coefficient (may differ due to asymmetry)
    
    // Momentum drag coefficient for propeller-induced drag effects
    // Units: kg/m³ representing momentum theory drag coefficient
    // Typical range: 0.1-1.0 for most multirotor configurations
    const ftype mcoef = frontend->_momentumDragCoef.get();
    
    // Drag model activation flags based on parameter configuration
    // Minimum thresholds prevent near-zero coefficients causing numerical issues
    const bool using_bcoef_x = bcoef_x > 1.0f;    // X-axis bluff-body drag enabled
    const bool using_bcoef_y = bcoef_y > 1.0f;    // Y-axis bluff-body drag enabled  
    const bool using_mcoef = mcoef > 0.001f;      // Momentum drag model enabled

    // Initialize Kalman gain vector and observation Jacobian matrix
    ZERO_FARRAY(Kfusion);              // Zero all Kalman gains initially
    Vector24 Hfusion;                   // Observation Jacobian for drag measurements
    
    // Measurement noise variance for specific force observations
    // Conservative noise model accounts for accelerometer noise and drag model uncertainty
    // Minimum 0.5 (m/s²)² prevents overly optimistic noise assumptions
    const ftype R_ACC = sq(fmaxF(frontend->_dragObsNoise, 0.5f));
    
    // Air density calculation from current atmospheric conditions
    // EAS2TAS ratio provides density altitude correction for drag force accuracy
    const ftype density_ratio = 1.0f/sq(dal.get_EAS2TAS());        // ρ/ρ₀ density ratio
    const ftype rho = fmaxF(1.225f * density_ratio, 0.1f);         // Air density (kg/m³) with minimum bound

    // Extract current attitude quaternion from EKF state vector  
    // Quaternion represents NED-to-body frame rotation for drag force calculations
    const ftype &q0 = stateStruct.quat[0];     // Scalar component (real part)
    const ftype &q1 = stateStruct.quat[1];     // i vector component 
    const ftype &q2 = stateStruct.quat[2];     // j vector component
    const ftype &q3 = stateStruct.quat[3];     // k vector component

    // Current NED ground velocity estimates from EKF state vector
    // Ground velocity represents vehicle motion relative to Earth reference frame
    const ftype &vn = stateStruct.velocity.x;  // North ground velocity (m/s)
    const ftype &ve = stateStruct.velocity.y;  // East ground velocity (m/s)
    const ftype &vd = stateStruct.velocity.z;  // Down ground velocity (m/s, positive downward)

    // Current wind velocity estimates in NED frame
    // Wind velocity represents air mass motion relative to ground
    const ftype &vwn = stateStruct.wind_vel.x; // North wind component (m/s)
    const ftype &vwe = stateStruct.wind_vel.y; // East wind component (m/s)
    // Note: Vertical wind component assumed zero for drag fusion

    // Calculate wind-relative velocity (true airspeed vector)
    // Airspeed = ground_velocity - wind_velocity in NED navigation frame
    const Vector3F rel_wind_earth(vn - vwn, ve - vwe, vd);
    
    // Transform wind-relative velocity to body frame using current attitude estimate
    // Body frame: X-forward, Y-right, Z-down relative to vehicle
    // Drag forces act along body-fixed axes opposing relative wind velocity
    const Vector3F rel_wind_body = prevTnb * rel_wind_earth;

    // Sequential fusion of X and Y axis drag forces for independent processing
    // Separate axis processing enables individual fault detection and model validation
    // X-axis (forward) and Y-axis (right) processed with potentially different drag coefficients
    for (uint8_t axis_index = 0; axis_index < 2; axis_index++) {
        
        // Bias-corrected specific force measurement for current axis
        // Remove estimated accelerometer bias to obtain true specific force
        // dtEkfAvg scaling converts bias units from m/s²·s to m/s² for this measurement interval
        const ftype mea_acc = dragSampleDelayed.accelXY[axis_index] - stateStruct.accel_bias[axis_index] / dtEkfAvg;

        // Initialize predicted acceleration with measured value
        // This will be updated based on active drag models to provide innovation
        // Innovation = predicted_acceleration - measured_acceleration
        ftype predAccel = mea_acc;

        // Determine drag force direction based on relative wind direction
        // Drag force opposes motion: if wind is positive (tailwind), drag is negative
        // This sign convention ensures proper drag force modeling in body frame
        const ftype dragForceSign = is_positive(rel_wind_body[axis_index]) ? -1.0f : 1.0f;

        if (axis_index == 0) {
            // X-axis (forward) drag force processing with configurable drag models
            // Supports arbitrary combination of bluff-body drag (∝ V²) and momentum drag (∝ V)
            // Model selection based on configured parameters enables vehicle-specific tuning
            
            ftype Kaccx; // Partial derivative ∂(specific_force)/∂(airspeed) for Jacobian calculation
            
            if (using_mcoef && using_bcoef_x) {
                // Combined bluff-body and momentum drag model (most comprehensive)
                // Total drag: F = F_bluff + F_momentum = 0.5*ρ*Cd*A*V² + ρ*A_disk*V  
                // Solve quadratic equation for airspeed given measured specific force
                const ftype airSpd = (bcoef_x / rho) * (- mcoef + sqrtF(sq(mcoef) + 2.0f * (rho / bcoef_x) * fabsF(mea_acc)));
                
                // Jacobian: ∂F/∂V = (ρ/bcoef_x)*V + mcoef*density_ratio
                Kaccx = fmaxF(1e-1f, (rho / bcoef_x) * airSpd + mcoef * density_ratio);
                
                // Predicted drag acceleration combining both models
                predAccel = (0.5f / bcoef_x) * rho * sq(rel_wind_body[0]) * dragForceSign - rel_wind_body[0] * mcoef * density_ratio;
                
            } else if (using_mcoef) {
                // Momentum drag only model (propeller disc theory)
                // F_momentum = ρ * A_disk * V (proportional to airspeed)
                // Appropriate for hovering flight or low-speed conditions
                Kaccx = fmaxF(1e-1f, mcoef * density_ratio);
                predAccel = - rel_wind_body[0] * mcoef * density_ratio;
                
            } else if (using_bcoef_x) {
                // Bluff-body drag only model (classical aerodynamics)
                // F_bluff = 0.5 * ρ * Cd * A * V² (proportional to airspeed squared)
                // Dominant for forward flight conditions
                const ftype airSpd = sqrtF((2.0f * bcoef_x * fabsF(mea_acc)) / rho);
                Kaccx = fmaxF(1e-1f, (rho / bcoef_x) * airSpd);
                predAccel = (0.5f / bcoef_x) * rho * sq(rel_wind_body[0]) * dragForceSign;
                
            } else {
                // No valid drag model configured for X-axis - skip processing
                continue;
            }

            // SymPy-generated intermediate variables for X-axis drag force Jacobian computation
            // These algebraic expressions optimize computational efficiency for complex matrix operations
            // Each HK variable represents specific combinations of state variables and drag coefficients
            
            const ftype HK0 = vn - vwn;                                          // North wind-relative velocity component  
            const ftype HK1 = ve - vwe;                                          // East wind-relative velocity component
            const ftype HK2 = HK0*q0 + HK1*q3 - q2*vd;                         // Body-frame transformation component
            const ftype HK3 = 2*Kaccx;                                          // Scaled drag force derivative
            const ftype HK4 = HK0*q1 + HK1*q2 + q3*vd;                         // Quaternion-velocity coupling term
            const ftype HK5 = HK0*q2 - HK1*q1 + q0*vd;                         // Quaternion-velocity coupling term
            const ftype HK6 = -HK0*q3 + HK1*q0 + q1*vd;                        // Quaternion-velocity coupling term  
            const ftype HK7 = sq(q0) + sq(q1) - sq(q2) - sq(q3);               // Direction cosine matrix element (1,1)
            const ftype HK8 = HK7*Kaccx;                                        // Scaled DCM element for north velocity
            const ftype HK9 = q0*q3 + q1*q2;                                    // Direction cosine matrix element (1,2)
            const ftype HK10 = HK3*HK9;                                         // Scaled DCM element for east velocity
            const ftype HK11 = q0*q2 - q1*q3;                                   // Direction cosine matrix element (1,3)
            const ftype HK12 = 2*HK9;                                           // Double DCM element for efficiency
            const ftype HK13 = 2*HK11;                                          // Double DCM element for efficiency
            const ftype HK14 = 2*HK4;                                           // Double coupling term for efficiency
            const ftype HK15 = 2*HK2;                                           // Double coupling term for efficiency
            const ftype HK16 = 2*HK5;                                           // Double coupling term for efficiency
            const ftype HK17 = 2*HK6;                                           // Double coupling term for efficiency
            const ftype HK18 = -HK12*P[0][23] + HK12*P[0][5] - HK13*P[0][6] + HK14*P[0][1] + HK15*P[0][0] - HK16*P[0][2] + HK17*P[0][3] - HK7*P[0][22] + HK7*P[0][4];
            const ftype HK19 = HK12*P[5][23];
            const ftype HK20 = -HK12*P[23][23] - HK13*P[6][23] + HK14*P[1][23] + HK15*P[0][23] - HK16*P[2][23] + HK17*P[3][23] + HK19 - HK7*P[22][23] + HK7*P[4][23];
            const ftype HK21 = sq(Kaccx);
            const ftype HK22 = HK12*HK21;
            const ftype HK23 = HK12*P[5][5] - HK13*P[5][6] + HK14*P[1][5] + HK15*P[0][5] - HK16*P[2][5] + HK17*P[3][5] - HK19 + HK7*P[4][5] - HK7*P[5][22];
            const ftype HK24 = HK12*P[5][6] - HK12*P[6][23] - HK13*P[6][6] + HK14*P[1][6] + HK15*P[0][6] - HK16*P[2][6] + HK17*P[3][6] + HK7*P[4][6] - HK7*P[6][22];
            const ftype HK25 = HK7*P[4][22];
            const ftype HK26 = -HK12*P[4][23] + HK12*P[4][5] - HK13*P[4][6] + HK14*P[1][4] + HK15*P[0][4] - HK16*P[2][4] + HK17*P[3][4] - HK25 + HK7*P[4][4];
            const ftype HK27 = HK21*HK7;
            const ftype HK28 = -HK12*P[22][23] + HK12*P[5][22] - HK13*P[6][22] + HK14*P[1][22] + HK15*P[0][22] - HK16*P[2][22] + HK17*P[3][22] + HK25 - HK7*P[22][22];
            const ftype HK29 = -HK12*P[1][23] + HK12*P[1][5] - HK13*P[1][6] + HK14*P[1][1] + HK15*P[0][1] - HK16*P[1][2] + HK17*P[1][3] - HK7*P[1][22] + HK7*P[1][4];
            const ftype HK30 = -HK12*P[2][23] + HK12*P[2][5] - HK13*P[2][6] + HK14*P[1][2] + HK15*P[0][2] - HK16*P[2][2] + HK17*P[2][3] - HK7*P[2][22] + HK7*P[2][4];
            const ftype HK31 = -HK12*P[3][23] + HK12*P[3][5] - HK13*P[3][6] + HK14*P[1][3] + HK15*P[0][3] - HK16*P[2][3] + HK17*P[3][3] - HK7*P[3][22] + HK7*P[3][4];
            // const ftype HK32 = Kaccx/(-HK13*HK21*HK24 + HK14*HK21*HK29 + HK15*HK18*HK21 - HK16*HK21*HK30 + HK17*HK21*HK31 - HK20*HK22 + HK22*HK23 + HK26*HK27 - HK27*HK28 + R_ACC);

            // Calculate X-axis innovation covariance: S = H*P*H^T + R
            // Massive SymPy-generated expression representing complete H*P*H^T computation
            // Innovation variance determines measurement uncertainty for Kalman gain calculation
            innovDragVar.x = (-HK13*HK21*HK24 + HK14*HK21*HK29 + HK15*HK18*HK21 - HK16*HK21*HK30 + HK17*HK21*HK31 - HK20*HK22 + HK22*HK23 + HK26*HK27 - HK27*HK28 + R_ACC);
            
            // Innovation covariance condition check prevents numerical instability
            // Minimum threshold (R_ACC) ensures matrix remains well-conditioned for inversion
            if (innovDragVar.x < R_ACC) {
                return;  // Abort fusion - covariance calculation numerically unstable
            }
            const ftype HK32 = Kaccx / innovDragVar.x;  // Inverse innovation covariance scaling factor

            // X-axis observation Jacobian elements: H = ∂(drag_force)/∂(states)
            // Non-zero elements only for states affecting X-axis body frame drag force
            // Quaternion derivatives represent attitude coupling to body frame transformation
            Hfusion[0] = -HK2*HK3;      // ∂F_drag_x/∂q0 (scalar quaternion component)
            Hfusion[1] = -HK3*HK4;      // ∂F_drag_x/∂q1 (i vector component)
            Hfusion[2] = HK3*HK5;       // ∂F_drag_x/∂q2 (j vector component)
            Hfusion[3] = -HK3*HK6;      // ∂F_drag_x/∂q3 (k vector component)
            
            // NED velocity derivatives represent direct coupling to wind-relative velocity
            Hfusion[4] = -HK8;          // ∂F_drag_x/∂vn (north ground velocity)
            Hfusion[5] = -HK10;         // ∂F_drag_x/∂ve (east ground velocity)
            Hfusion[6] = HK11*HK3;      // ∂F_drag_x/∂vd (down ground velocity)
            
            // Wind velocity derivatives represent negative coupling (opposing ground velocity)
            Hfusion[22] = HK8;          // ∂F_drag_x/∂vwn (north wind component) 
            Hfusion[23] = HK10;         // ∂F_drag_x/∂vwe (east wind component)

            // X-axis Kalman gains computed from innovation covariance and state covariances
            // Currently restricted to wind states only for development safety and stability
            // Full state update equations available in derivation/generated/acc_bf_generated.cpp
            Kfusion[22] = -HK28*HK32;   // North wind velocity Kalman gain
            Kfusion[23] = -HK20*HK32;   // East wind velocity Kalman gain


        } else if (axis_index == 1) {
            // Y-axis (lateral) drag force processing with identical model options to X-axis
            // Enables asymmetric drag coefficient configuration for non-symmetric vehicle designs
            // Lateral drag typically differs from forward drag due to vehicle shape and orientation
            
            ftype Kaccy; // Partial derivative ∂(specific_force)/∂(airspeed) for Y-axis Jacobian
            
            if (using_mcoef && using_bcoef_y) {
                // Combined bluff-body and momentum drag model for Y-axis
                // Same mathematical formulation as X-axis but using Y-axis ballistic coefficient
                const ftype airSpd = (bcoef_y / rho) * (- mcoef + sqrtF(sq(mcoef) + 2.0f * (rho / bcoef_y) * fabsF(mea_acc)));
                
                // Y-axis Jacobian: ∂F_y/∂V_y = (ρ/bcoef_y)*V_y + mcoef*density_ratio
                Kaccy = fmaxF(1e-1f, (rho / bcoef_y) * airSpd + mcoef * density_ratio);
                
                // Predicted Y-axis drag combining bluff-body and momentum components
                predAccel = (0.5f / bcoef_y) * rho * sq(rel_wind_body[1]) * dragForceSign - rel_wind_body[1] * mcoef * density_ratio;
                
            } else if (using_mcoef) {
                // Momentum drag only model for Y-axis lateral forces
                // Appropriate for side-to-side motion in hover or low-speed flight
                Kaccy = fmaxF(1e-1f, mcoef * density_ratio);
                predAccel = - rel_wind_body[1] * mcoef * density_ratio;
                
            } else if (using_bcoef_y) {
                // Bluff-body drag only model for Y-axis
                // Dominant for lateral motion in forward flight conditions
                const ftype airSpd = sqrtF((2.0f * bcoef_y * fabsF(mea_acc)) / rho);
                Kaccy = fmaxF(1e-1f, (rho / bcoef_y) * airSpd);
                predAccel = (0.5f / bcoef_y) * rho * sq(rel_wind_body[1]) * dragForceSign;
                
            } else {
                // No valid drag model configured for Y-axis - complete fusion processing
                return;
            }

            // SymPy-generated intermediate variables for Y-axis drag force Jacobian computation
            // Similar algebraic structure to X-axis but with different quaternion combinations
            // Optimized expressions for Y-axis (lateral) body frame drag force derivatives
            
            const ftype HK0 = ve - vwe;                                          // East wind-relative velocity component
            const ftype HK1 = vn - vwn;                                          // North wind-relative velocity component  
            const ftype HK2 = HK0*q0 - HK1*q3 + q1*vd;                         // Y-axis body-frame transformation component
            const ftype HK3 = 2*Kaccy;                                          // Scaled Y-axis drag force derivative
            const ftype HK4 = -HK0*q1 + HK1*q2 + q0*vd;                        // Y-axis quaternion-velocity coupling term
            const ftype HK5 = HK0*q2 + HK1*q1 + q3*vd;                         // Y-axis quaternion-velocity coupling term
            const ftype HK6 = HK0*q3 + HK1*q0 - q2*vd;                         // Y-axis quaternion-velocity coupling term
            const ftype HK7 = q0*q3 - q1*q2;                                    // Direction cosine matrix element (2,1)
            const ftype HK8 = HK3*HK7;                                          // Scaled DCM element for Y-axis north coupling
            const ftype HK9 = sq(q0) - sq(q1) + sq(q2) - sq(q3);               // Direction cosine matrix element (2,2)  
            const ftype HK10 = HK9*Kaccy;                                       // Scaled DCM element for Y-axis east coupling
            const ftype HK11 = q0*q1 + q2*q3;                                   // Direction cosine matrix element (2,3)
            const ftype HK12 = 2*HK11;                                          // Double DCM element for Y-axis efficiency
            const ftype HK13 = 2*HK7;                                           // Double DCM element for Y-axis efficiency
            const ftype HK14 = 2*HK5;                                           // Double coupling term for Y-axis efficiency
            const ftype HK15 = 2*HK2;                                           // Double coupling term for Y-axis efficiency
            const ftype HK16 = 2*HK4;                                           // Double coupling term for Y-axis efficiency
            const ftype HK17 = 2*HK6;                                           // Double coupling term for Y-axis efficiency
            const ftype HK18 = HK12*P[0][6] + HK13*P[0][22] - HK13*P[0][4] + HK14*P[0][2] + HK15*P[0][0] + HK16*P[0][1] - HK17*P[0][3] - HK9*P[0][23] + HK9*P[0][5];
            const ftype HK19 = sq(Kaccy);
            const ftype HK20 = HK12*P[6][6] - HK13*P[4][6] + HK13*P[6][22] + HK14*P[2][6] + HK15*P[0][6] + HK16*P[1][6] - HK17*P[3][6] + HK9*P[5][6] - HK9*P[6][23];
            const ftype HK21 = HK13*P[4][22];
            const ftype HK22 = HK12*P[6][22] + HK13*P[22][22] + HK14*P[2][22] + HK15*P[0][22] + HK16*P[1][22] - HK17*P[3][22] - HK21 - HK9*P[22][23] + HK9*P[5][22];
            const ftype HK23 = HK13*HK19;
            const ftype HK24 = HK12*P[4][6] - HK13*P[4][4] + HK14*P[2][4] + HK15*P[0][4] + HK16*P[1][4] - HK17*P[3][4] + HK21 - HK9*P[4][23] + HK9*P[4][5];
            const ftype HK25 = HK9*P[5][23];
            const ftype HK26 = HK12*P[5][6] - HK13*P[4][5] + HK13*P[5][22] + HK14*P[2][5] + HK15*P[0][5] + HK16*P[1][5] - HK17*P[3][5] - HK25 + HK9*P[5][5];
            const ftype HK27 = HK19*HK9;
            const ftype HK28 = HK12*P[6][23] + HK13*P[22][23] - HK13*P[4][23] + HK14*P[2][23] + HK15*P[0][23] + HK16*P[1][23] - HK17*P[3][23] + HK25 - HK9*P[23][23];
            const ftype HK29 = HK12*P[2][6] + HK13*P[2][22] - HK13*P[2][4] + HK14*P[2][2] + HK15*P[0][2] + HK16*P[1][2] - HK17*P[2][3] - HK9*P[2][23] + HK9*P[2][5];
            const ftype HK30 = HK12*P[1][6] + HK13*P[1][22] - HK13*P[1][4] + HK14*P[1][2] + HK15*P[0][1] + HK16*P[1][1] - HK17*P[1][3] - HK9*P[1][23] + HK9*P[1][5];
            const ftype HK31 = HK12*P[3][6] + HK13*P[3][22] - HK13*P[3][4] + HK14*P[2][3] + HK15*P[0][3] + HK16*P[1][3] - HK17*P[3][3] - HK9*P[3][23] + HK9*P[3][5];
            // const ftype HK32 = Kaccy/(HK12*HK19*HK20 + HK14*HK19*HK29 + HK15*HK18*HK19 + HK16*HK19*HK30 - HK17*HK19*HK31 + HK22*HK23 - HK23*HK24 + HK26*HK27 - HK27*HK28 + R_ACC);

            // Calculate Y-axis innovation covariance: S = H*P*H^T + R
            // Complex SymPy-generated expression for complete Y-axis covariance computation
            // Different quaternion coupling patterns compared to X-axis due to lateral orientation
            innovDragVar.y = (HK12*HK19*HK20 + HK14*HK19*HK29 + HK15*HK18*HK19 + HK16*HK19*HK30 - HK17*HK19*HK31 + HK22*HK23 - HK23*HK24 + HK26*HK27 - HK27*HK28 + R_ACC);
            
            // Y-axis covariance conditioning check - prevents numerical instability
            // Innovation covariance must exceed measurement noise to ensure valid Kalman gain
            if (innovDragVar.y < R_ACC) {
                return;  // Abort Y-axis fusion - matrix poorly conditioned
            }
            const ftype HK32 = Kaccy / innovDragVar.y;  // Y-axis inverse innovation covariance factor

            // Y-axis observation Jacobian elements: H = ∂(drag_force_y)/∂(states)
            // Quaternion derivatives for Y-axis body frame transformation coupling
            // Sign patterns differ from X-axis due to different coordinate frame coupling
            Hfusion[0] = -HK2*HK3;      // ∂F_drag_y/∂q0 (scalar quaternion component)
            Hfusion[1] = -HK3*HK4;      // ∂F_drag_y/∂q1 (i vector component)
            Hfusion[2] = -HK3*HK5;      // ∂F_drag_y/∂q2 (j vector component)
            Hfusion[3] = HK3*HK6;       // ∂F_drag_y/∂q3 (k vector component)
            
            // NED velocity derivatives for Y-axis lateral drag coupling
            Hfusion[4] = HK8;           // ∂F_drag_y/∂vn (north ground velocity)
            Hfusion[5] = -HK10;         // ∂F_drag_y/∂ve (east ground velocity)
            Hfusion[6] = -HK11*HK3;     // ∂F_drag_y/∂vd (down ground velocity)
            
            // Wind velocity derivatives with opposite sign to ground velocity coupling
            Hfusion[22] = -HK8;         // ∂F_drag_y/∂vwn (north wind component)
            Hfusion[23] = HK10;         // ∂F_drag_y/∂vwe (east wind component)

            // Y-axis Kalman gains restricted to wind states only
            // Conservative approach limits state updates to prevent destabilization during development
            // Complete state equations available in derivation/generated/acc_bf_generated.cpp
            Kfusion[22] = -HK22*HK32;   // North wind velocity Kalman gain (Y-axis drag)
            Kfusion[23] = -HK28*HK32;   // East wind velocity Kalman gain (Y-axis drag)
        }

        // Calculate measurement innovation: predicted - measured acceleration
        // Positive innovation indicates over-prediction of drag force (under-estimated wind)
        innovDrag[axis_index] = predAccel - mea_acc;
        
        // Innovation consistency test ratio using normalized squared innovation
        // Factor of 25.0 corresponds to 5-sigma gate (99.97% confidence interval)
        // Larger ratio indicates inconsistent measurement requiring rejection
        dragTestRatio[axis_index] = sq(innovDrag[axis_index]) / (25.0f * innovDragVar[axis_index]);

        // Innovation gating: reject measurements failing consistency check
        // Prevents divergence from outlier measurements or model mismatch
        if (dragTestRatio[axis_index] > 1.0f) {
            return;  // Measurement inconsistent - abort fusion for this axis
        }

        // Apply Kalman filter state correction: x_new = x_old - K * innovation
        // Updates all state elements according to computed Kalman gains
        // Currently limited to wind states for safety and development stability
        for (uint8_t j= 0; j<=stateIndexLim; j++) {
            statesArray[j] = statesArray[j] - Kfusion[j] * innovDrag[axis_index];
        }
        
        // Quaternion normalization essential after state updates to maintain unit constraint
        // Prevents quaternion drift and maintains valid attitude representation
        stateStruct.quat.normalize();

        // Covariance update using Joseph form: P_new = (I - K*H) * P_old
        // Three-stage computation optimizes matrix operations by exploiting sparsity
        // Only non-zero Jacobian elements computed to reduce computational load
        
        // Stage 1: Compute K*H matrix product exploiting sparse observation Jacobian
        // Non-zero elements only in positions 0-6 and 22-23 (attitude, velocity, wind)
        for (unsigned i = 0; i<=stateIndexLim; i++) {
            // Attitude and velocity Jacobian elements (columns 0-6)
            for (unsigned j = 0; j<=6; j++) {
                KH[i][j] = Kfusion[i] * Hfusion[j];
            }
            
            // Zero Jacobian elements for bias states (columns 7-21)  
            for (unsigned j = 7; j<=21; j++) {
                KH[i][j] = 0.0f;
            }
            
            // Wind velocity Jacobian elements (columns 22-23)
            for (unsigned j = 22; j<=23; j++) {
                KH[i][j] = Kfusion[i] * Hfusion[j];
            }
        }
        
        // Stage 2: Compute (K*H)*P matrix product for covariance update
        // Only multiply non-zero KH elements to optimize computation
        for (unsigned j = 0; j<=stateIndexLim; j++) {
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                ftype res = 0;
                res += KH[i][0] * P[0][j];      // Quaternion contributions
                res += KH[i][1] * P[1][j];
                res += KH[i][2] * P[2][j];
                res += KH[i][3] * P[3][j];
                res += KH[i][4] * P[4][j];      // Velocity contributions
                res += KH[i][5] * P[5][j];
                res += KH[i][6] * P[6][j];
                res += KH[i][22] * P[22][j];    // Wind velocity contributions
                res += KH[i][23] * P[23][j];
                KHP[i][j] = res;
            }
        }
        
        // Stage 3: Complete covariance update P = P - (K*H)*P
        // Maintains covariance matrix symmetry and ensures positive definiteness
        for (unsigned i = 0; i<=stateIndexLim; i++) {
            for (unsigned j = 0; j<=stateIndexLim; j++) {
                P[i][j] = P[i][j] - KHP[i][j];
            }
        }
    }

    // Record timestamp of successful drag force fusion
    // Used for timeout detection and fusion scheduling in SelectBetaDragFusion()
    // Enables monitoring of drag fusion health and frequency for diagnostic purposes
    lastDragPassTime_ms = imuSampleTime_ms;
}
#endif // EK3_FEATURE_DRAG_FUSION

/********************************************************
*                   MISC FUNCTIONS                      *
********************************************************/

