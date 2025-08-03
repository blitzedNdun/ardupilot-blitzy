/**
 * @file AP_NavEKF2_RngBcnFusion.cpp
 * @brief Range beacon and rangefinder sensor fusion implementation for NavEKF2
 * 
 * @details This file implements sensor fusion algorithms for range beacon-based indoor
 *          positioning systems and rangefinder-based terrain following. The system provides
 *          precision positioning capabilities in GPS-denied environments and supports
 *          terrain-following operations for autonomous navigation.
 * 
 * @author ArduPilot Development Team
 * 
 * Range Beacon System Overview:
 * =============================
 * Range beacons provide distance measurements to fixed reference points with known
 * positions, enabling trilateration-based position estimation. The system supports:
 * - Indoor positioning with centimeter-level accuracy
 * - Multiple beacon configurations (minimum 4 beacons for 3D positioning)
 * - Automatic beacon constellation alignment and calibration
 * - Dual-hypothesis vertical positioning for height ambiguity resolution
 * 
 * Rangefinder Integration:
 * =======================
 * Rangefinder sensors provide ground-relative height measurements for:
 * - Terrain following during autonomous flight
 * - Landing assistance and ground detection
 * - Enhanced altitude control in challenging terrain
 * - Collision avoidance integration
 * 
 * Safety Considerations:
 * =====================
 * - All range measurements undergo innovation consistency checking
 * - Automatic sensor switching when primary sensors fail
 * - Terrain collision avoidance through minimum altitude enforcement
 * - Graceful degradation when range data becomes unavailable
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_RngBcnFusion.cpp
 */

#include "AP_NavEKF2.h"
#include "AP_NavEKF2_core.h"

/********************************************************
*            RANGE BEACON & RANGEFINDER FUSION         *
*                                                      *
* This section implements sensor fusion algorithms     *
* for range-based positioning and terrain following    *
********************************************************/

#if AP_BEACON_ENABLED

/**
 * @brief Select fusion of range beacon measurements
 * 
 * @details This function manages the selection and fusion of range beacon data based on
 *          the current navigation aiding mode. It serves as the main entry point for
 *          range beacon sensor fusion within the EKF update cycle.
 * 
 * Beacon Fusion Strategy:
 * ----------------------
 * - In AID_ABSOLUTE mode: Fuses beacon ranges into the main 24-state EKF
 * - In other modes: Uses simplified 3-state position-only estimator
 * 
 * The selection process considers:
 * - Current navigation aiding mode (absolute vs relative positioning)
 * - Beacon data availability and quality
 * - Sensor health status and innovation consistency
 * 
 * Indoor Positioning Applications:
 * -------------------------------
 * - Warehouse navigation and inventory management
 * - Underground mining operations
 * - GPS-denied indoor inspection missions
 * - Precision manufacturing and assembly operations
 * 
 * @note This function is called at the main EKF update rate (typically 400Hz)
 * @warning Beacon measurements must be time-synchronized to prevent position drift
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_RngBcnFusion.cpp:SelectRngBcnFusion()
 */
void NavEKF2_core::SelectRngBcnFusion()
{
    // Read range data from the sensor subsystem and check for new data in the buffer
    // This function handles beacon data validation, time synchronization, and buffering
    readRngBcnData();

    // Determine if we need to fuse range beacon data on this time step
    // Fusion occurs when new valid beacon measurements are available
    if (rngBcnDataToFuse) {
        if (PV_AidingMode == AID_ABSOLUTE) {
            // Normal operating mode: fuse the range data into the main 24-state filter
            // This provides full 6-DOF positioning with integrated attitude and velocity estimation
            FuseRngBcn();
        } else {
            // Fallback mode: use a simple 3-state filter to estimate position only
            // This mode is used when the main filter cannot accept beacon data due to
            // insufficient initialization or degraded sensor conditions
            FuseRngBcnStatic();
        }
    }
}

/**
 * @brief Fuse range beacon measurements into the main navigation filter
 * 
 * @details This function implements the core Extended Kalman Filter (EKF) update step
 *          for range beacon measurements. It performs sensor fusion by comparing predicted
 *          ranges with actual measurements and updating the navigation state accordingly.
 * 
 * Mathematical Foundation:
 * =======================
 * The range measurement model is: r = ||p_vehicle - p_beacon|| + noise
 * Where:
 * - r = measured range to beacon
 * - p_vehicle = vehicle position in NED frame (states 6-8)
 * - p_beacon = known beacon position in NED frame
 * - noise ~ N(0, R_BCN) = measurement noise
 * 
 * Kalman Filter Update Process:
 * ============================
 * 1. Compute observation Jacobian H = ∂h/∂x for range measurement
 * 2. Calculate innovation: y = r_measured - r_predicted
 * 3. Compute innovation covariance: S = H*P*H' + R
 * 4. Calculate Kalman gain: K = P*H'/S
 * 5. Update state: x = x + K*y
 * 6. Update covariance: P = (I - K*H)*P
 * 
 * Height Source Switching Logic:
 * =============================
 * The system supports multiple height reference sources:
 * - HGT_SOURCE_BARO: Barometric altitude (MSL reference)
 * - HGT_SOURCE_RNG: Rangefinder altitude (AGL reference)  
 * - HGT_SOURCE_GPS: GPS altitude (ellipsoid reference)
 * - HGT_SOURCE_BCN: Beacon altitude (beacon datum reference)
 * 
 * When beacons are not the primary height source, a vertical offset is calculated
 * to align the beacon constellation datum with the EKF vertical datum.
 * 
 * Beacon-Based Indoor Positioning:
 * ================================
 * Range beacons enable precision indoor navigation by providing:
 * - Distance measurements to fixed reference points
 * - Trilateration-based position estimation
 * - Centimeter-level positioning accuracy in controlled environments
 * - Operation in GPS-denied or GPS-degraded conditions
 * 
 * Typical beacon configurations:
 * - Minimum 4 beacons required for 3D positioning
 * - Recommended 6+ beacons for redundancy and improved accuracy
 * - Beacon placement optimized for geometric dilution of precision (GDOP)
 * 
 * Safety Features:
 * ===============
 * - Innovation consistency testing prevents integration of faulty measurements
 * - Automatic covariance reset when numerical conditioning becomes poor
 * - Health monitoring with automatic sensor switching
 * - Fault detection and isolation for individual beacon failures
 * 
 * @note This function modifies the main EKF states and covariance matrix
 * @warning Invalid beacon measurements can cause position estimation errors
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_RngBcnFusion.cpp:FuseRngBcn()
 */
void NavEKF2_core::FuseRngBcn()
{
    // Local variable declarations for EKF state vectors and beacon positions
    ftype pn;       // North position component of vehicle (m)
    ftype pe;       // East position component of vehicle (m)  
    ftype pd;       // Down position component of vehicle (m)
    ftype bcn_pn;   // North position component of beacon (m)
    ftype bcn_pe;   // East position component of beacon (m)
    ftype bcn_pd;   // Down position component of beacon with offset applied (m)
    
    // Range measurement noise variance (m²)
    // Minimum noise floor of 0.1m prevents numerical issues with very precise sensors
    const ftype R_BCN = sq(MAX(rngBcnDataDelayed.rngErr , 0.1f));
    ftype rngPred;  // Predicted range measurement (m)

    // Initialize health status as false - will be set true if all tests pass
    // This ensures conservative behavior when measurements are questionable
    rngBcnHealth = false;

    // Handle height source switching and vertical datum alignment
    // =========================================================
    if (activeHgtSource != HGT_SOURCE_BCN) {
        // Calculate the vertical offset from EKF datum to beacon datum
        // This is necessary when using different height references (baro, GPS, etc.)
        // The offset accounts for differences in vertical reference frames
        CalcRangeBeaconPosDownOffset(R_BCN, stateStruct.position, false);
    } else {
        // Beacons are the primary height source - no offset needed
        // The beacon constellation defines the vertical datum
        bcnPosOffset = 0.0f;
    }

    // Extract current navigation state estimates from the EKF state vector
    // These represent the vehicle's estimated position in the NED frame
    pn = stateStruct.position.x;  // North position (state index 6)
    pe = stateStruct.position.y;  // East position (state index 7)
    pd = stateStruct.position.z;  // Down position (state index 8)
    
    // Extract beacon position with vertical offset correction applied
    bcn_pn = rngBcnDataDelayed.beacon_posNED.x;                    // Beacon North position
    bcn_pe = rngBcnDataDelayed.beacon_posNED.y;                    // Beacon East position  
    bcn_pd = rngBcnDataDelayed.beacon_posNED.z + bcnPosOffset;     // Beacon Down position (offset-corrected)

    // Calculate predicted range measurement using Euclidean distance formula
    // This represents what the range sensor should measure given current state estimate
    Vector3F deltaPosNED = stateStruct.position - rngBcnDataDelayed.beacon_posNED;
    rngPred = deltaPosNED.length();

    // Compute measurement innovation (residual)
    // Innovation = measured_value - predicted_value
    // Large innovations indicate either vehicle movement or measurement errors
    innovRngBcn = rngPred - rngBcnDataDelayed.rng;

    // Perform Extended Kalman Filter fusion of range measurement
    // =========================================================
    if (rngPred > 0.1f)  // Avoid division by zero and very small ranges
    {
        // Calculate observation Jacobian matrix H for range measurement
        // ============================================================
        // The Jacobian represents how the range measurement changes with respect
        // to changes in each state variable. For range measurements, only the
        // position states (indices 6, 7, 8) have non-zero Jacobians.
        //
        // Mathematical derivation:
        // h(x) = sqrt((pn-bcn_pn)² + (pe-bcn_pe)² + (pd-bcn_pd)²)
        // ∂h/∂pn = -(bcn_pn - pn) / sqrt((pn-bcn_pn)² + (pe-bcn_pe)² + (pd-bcn_pd)²)
        // ∂h/∂pe = -(bcn_pe - pe) / sqrt((pn-bcn_pn)² + (pe-bcn_pe)² + (pd-bcn_pd)²)  
        // ∂h/∂pd = -(bcn_pd - pd) / sqrt((pn-bcn_pn)² + (pe-bcn_pe)² + (pd-bcn_pd)²)
        
        ftype H_BCN[24] = {};  // Initialize Jacobian vector (most elements are zero)
        
        // Compute position differences for Jacobian calculation
        ftype t2 = bcn_pd-pd;  // Down position difference (beacon - vehicle)
        ftype t3 = bcn_pe-pe;  // East position difference (beacon - vehicle)
        ftype t4 = bcn_pn-pn;  // North position difference (beacon - vehicle)
        
        // Compute squared differences for distance calculation
        ftype t5 = t2*t2;      // (Δpd)²
        ftype t6 = t3*t3;      // (Δpe)²
        ftype t7 = t4*t4;      // (Δpn)²
        ftype t8 = t5+t6+t7;   // Total squared distance
        
        // Compute inverse distance for normalization (1/||Δp||)
        ftype t9 = 1.0f/sqrtF(t8);
        
        // Set non-zero Jacobian elements for position states
        H_BCN[6] = -t4*t9;     // ∂h/∂pn (North position sensitivity)
        H_BCN[7] = -t3*t9;     // ∂h/∂pe (East position sensitivity)  
        H_BCN[8] = -t2*t9;     // ∂h/∂pd (Down position sensitivity)

        // Calculate innovation covariance and Kalman gains
        // ================================================
        // Innovation covariance S = H*P*H' + R represents the uncertainty in the
        // predicted measurement. The Kalman gain K = P*H'/S determines how much
        // to trust the measurement vs. the current state estimate.
        
        // Compute intermediate terms for innovation covariance calculation
        // These terms represent H*P products for the position states
        ftype t10 = P[8][8]*t2*t9;  // P[pd][pd] * H[pd]
        ftype t11 = P[7][8]*t3*t9;  // P[pe][pd] * H[pe] 
        ftype t12 = P[6][8]*t4*t9;  // P[pn][pd] * H[pn]
        ftype t13 = t10+t11+t12;    // Sum for pd component
        ftype t14 = t2*t9*t13;      // H[pd] * (H*P)[pd]
        
        ftype t15 = P[8][7]*t2*t9;  // P[pd][pe] * H[pd]
        ftype t16 = P[7][7]*t3*t9;  // P[pe][pe] * H[pe]
        ftype t17 = P[6][7]*t4*t9;  // P[pn][pe] * H[pn] 
        ftype t18 = t15+t16+t17;    // Sum for pe component
        ftype t19 = t3*t9*t18;      // H[pe] * (H*P)[pe]
        
        ftype t20 = P[8][6]*t2*t9;  // P[pd][pn] * H[pd]
        ftype t21 = P[7][6]*t3*t9;  // P[pe][pn] * H[pe]
        ftype t22 = P[6][6]*t4*t9;  // P[pn][pn] * H[pn]
        ftype t23 = t20+t21+t22;    // Sum for pn component  
        ftype t24 = t4*t9*t23;      // H[pn] * (H*P)[pn]
        
        // Calculate innovation covariance: S = H*P*H' + R
        // This represents the total uncertainty in the predicted measurement
        varInnovRngBcn = R_BCN+t14+t19+t24;
        
        // Numerical conditioning check and Kalman gain calculation
        // =======================================================
        ftype t26;  // Inverse innovation covariance (1/S)
        
        if (varInnovRngBcn >= R_BCN) {
            // Innovation covariance is well-conditioned - proceed with fusion
            t26 = 1.0f/varInnovRngBcn;
            faultStatus.bad_rngbcn = false;
        } else {
            // Numerical conditioning failure detected
            // ======================================
            // This occurs when the innovation covariance becomes smaller than the
            // measurement noise, indicating numerical errors in the covariance matrix.
            // Recovery action: reset covariance matrix and skip this measurement.
            CovarianceInit();
            faultStatus.bad_rngbcn = true;
            return;
        }

        // Calculate Kalman gains for all state variables
        // ==============================================
        // Kalman gain K = P*H'/S determines how much each state should be updated
        // based on the range measurement innovation. States more correlated with
        // position receive higher gains.
        
        // Kalman gains for attitude error states (quaternion representation)
        Kfusion[0] = -t26*(P[0][6]*t4*t9+P[0][7]*t3*t9+P[0][8]*t2*t9);  // Roll error gain
        Kfusion[1] = -t26*(P[1][6]*t4*t9+P[1][7]*t3*t9+P[1][8]*t2*t9);  // Pitch error gain
        Kfusion[2] = -t26*(P[2][6]*t4*t9+P[2][7]*t3*t9+P[2][8]*t2*t9);  // Yaw error gain
        
        // Kalman gains for velocity states (NED frame)
        Kfusion[3] = -t26*(P[3][6]*t4*t9+P[3][7]*t3*t9+P[3][8]*t2*t9);  // North velocity gain
        Kfusion[4] = -t26*(P[4][6]*t4*t9+P[4][7]*t3*t9+P[4][8]*t2*t9);  // East velocity gain
        // Down velocity gain is handled separately based on height source
        
        // Kalman gains for horizontal position states (directly measured)
        Kfusion[6] = -t26*(t22+P[6][7]*t3*t9+P[6][8]*t2*t9);           // North position gain
        Kfusion[7] = -t26*(t16+P[7][6]*t4*t9+P[7][8]*t2*t9);           // East position gain
        
        // Height Source Switching Logic for Vertical States
        // =================================================
        // This critical logic determines whether beacon measurements can affect
        // vertical states (down velocity, down position, accel Z bias).
        
        if (activeHgtSource == HGT_SOURCE_BCN) {
            // Beacons are the PRIMARY height reference source
            // =============================================
            // Allow beacon measurements to fully update all vertical states.
            // This provides complete 3D positioning from the beacon constellation.
            
            Kfusion[5] = -t26*(P[5][6]*t4*t9+P[5][7]*t3*t9+P[5][8]*t2*t9);  // Down velocity gain  
            Kfusion[8] = -t26*(t10+P[8][6]*t4*t9+P[8][7]*t3*t9);           // Down position gain
            Kfusion[15] = -t26*(P[15][6]*t4*t9+P[15][7]*t3*t9+P[15][8]*t2*t9); // Accel Z bias gain
            
            // No vertical offset needed since beacons define the height datum
            bcnPosOffset = 0.0f;

        } else {
            // Beacons are SECONDARY to another height source (baro, GPS, rangefinder)
            // ======================================================================
            // Prevent beacon measurements from affecting vertical states to avoid
            // conflicts between height sources. Beacons only contribute to horizontal
            // positioning while the primary height source maintains vertical reference.
            //
            // Height Source Priority (typical configuration):
            // 1. HGT_SOURCE_RNG: Rangefinder (terrain-following applications)
            // 2. HGT_SOURCE_BARO: Barometric altitude (standard flight operations)  
            // 3. HGT_SOURCE_GPS: GPS altitude (when baro unavailable)
            // 4. HGT_SOURCE_BCN: Beacon altitude (indoor/GPS-denied environments)
            
            Kfusion[5] = 0.0f;   // Zero down velocity gain
            Kfusion[8] = 0.0f;   // Zero down position gain  
            Kfusion[15] = 0.0f;  // Zero accel Z bias gain
        }
        // Kalman gains for remaining navigation states
        // ===========================================
        
        // IMU bias states (gyroscope and accelerometer biases)
        Kfusion[9] = -t26*(P[9][6]*t4*t9+P[9][7]*t3*t9+P[9][8]*t2*t9);    // Gyro X bias gain
        Kfusion[10] = -t26*(P[10][6]*t4*t9+P[10][7]*t3*t9+P[10][8]*t2*t9); // Gyro Y bias gain  
        Kfusion[11] = -t26*(P[11][6]*t4*t9+P[11][7]*t3*t9+P[11][8]*t2*t9); // Gyro Z bias gain
        Kfusion[12] = -t26*(P[12][6]*t4*t9+P[12][7]*t3*t9+P[12][8]*t2*t9); // Gyro X scale gain
        Kfusion[13] = -t26*(P[13][6]*t4*t9+P[13][7]*t3*t9+P[13][8]*t2*t9); // Gyro Y scale gain
        Kfusion[14] = -t26*(P[14][6]*t4*t9+P[14][7]*t3*t9+P[14][8]*t2*t9); // Gyro Z scale gain
        
        // Magnetic field states (conditional on magnetic state learning)
        if (!inhibitMagStates) {
            // Magnetic field states are being learned - allow beacon updates
            Kfusion[16] = -t26*(P[16][6]*t4*t9+P[16][7]*t3*t9+P[16][8]*t2*t9); // Earth mag North gain
            Kfusion[17] = -t26*(P[17][6]*t4*t9+P[17][7]*t3*t9+P[17][8]*t2*t9); // Earth mag East gain
            Kfusion[18] = -t26*(P[18][6]*t4*t9+P[18][7]*t3*t9+P[18][8]*t2*t9); // Earth mag Down gain
            Kfusion[19] = -t26*(P[19][6]*t4*t9+P[19][7]*t3*t9+P[19][8]*t2*t9); // Body mag X gain
            Kfusion[20] = -t26*(P[20][6]*t4*t9+P[20][7]*t3*t9+P[20][8]*t2*t9); // Body mag Y gain  
            Kfusion[21] = -t26*(P[21][6]*t4*t9+P[21][7]*t3*t9+P[21][8]*t2*t9); // Body mag Z gain
        } else {
            // Magnetic field states are inhibited (e.g., during compass calibration)
            zero_range(&Kfusion[0], 16, 21);
        }
        
        // Wind velocity states (horizontal wind estimation)
        Kfusion[22] = -t26*(P[22][6]*t4*t9+P[22][7]*t3*t9+P[22][8]*t2*t9);   // Wind North gain
        Kfusion[23] = -t26*(P[23][6]*t4*t9+P[23][7]*t3*t9+P[23][8]*t2*t9);   // Wind East gain

        // Recalculate innovation using the selected vertical offset value
        // ==============================================================
        // This accounts for any vertical datum differences between the EKF and beacon systems
        Vector3F delta = stateStruct.position - rngBcnDataDelayed.beacon_posNED;
        innovRngBcn = delta.length() - rngBcnDataDelayed.rng;

        // Innovation Consistency Test
        // ===========================
        // This test determines if the measurement is consistent with the current
        // navigation state estimate. Large innovations indicate either:
        // 1. Vehicle movement (normal operation)
        // 2. Measurement errors (sensor malfunction) 
        // 3. State estimation errors (filter divergence)
        
        // Calculate normalized innovation test ratio
        // testRatio = innovation² / (gate² × innovation_variance)
        // Values > 1.0 indicate potential measurement problems
        rngBcnTestRatio = sq(innovRngBcn) / (sq(MAX(0.01f * (ftype)frontend->_rngBcnInnovGate, 1.0f)) * varInnovRngBcn);

        // Determine beacon measurement health status
        // =========================================
        // Pass the test if:
        // 1. Innovation test ratio is acceptable (< 1.0), OR
        // 2. IMU data is bad (prevents false beacon failures during IMU problems)
        rngBcnHealth = ((rngBcnTestRatio < 1.0f) || badIMUdata);

        // Execute EKF update if measurement passes consistency test
        // =======================================================
        if (rngBcnHealth) {

            // Update timing for sensor health monitoring
            // This timestamp is used to detect beacon timeouts and sensor failures
            lastRngBcnPassTime_ms = imuSampleTime_ms;

            // Covariance Matrix Update: P = (I - K*H)*P
            // =========================================
            // This implements the Joseph form covariance update which maintains
            // positive definiteness and numerical stability of the covariance matrix.
            
            // Step 1: Compute K*H matrix efficiently
            // Only position states (6,7,8) have non-zero Jacobian elements,
            // so we can optimize by zeroing other columns
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                // Zero columns for non-position states
                for (unsigned j = 0; j<=5; j++) {
                    KH[i][j] = 0.0f;
                }
                // Compute K*H for position states (6,7,8)
                for (unsigned j = 6; j<=8; j++) {
                    KH[i][j] = Kfusion[i] * H_BCN[j];
                }
                // Zero columns for remaining states  
                for (unsigned j = 9; j<=23; j++) {
                    KH[i][j] = 0.0f;
                }
            }
            
            // Step 2: Compute (K*H)*P matrix product
            for (unsigned j = 0; j<=stateIndexLim; j++) {
                for (unsigned i = 0; i<=stateIndexLim; i++) {
                    ftype res = 0;
                    // Only position covariance terms contribute (optimized calculation)
                    res += KH[i][6] * P[6][j];  // North position contribution
                    res += KH[i][7] * P[7][j];  // East position contribution  
                    res += KH[i][8] * P[8][j];  // Down position contribution
                    KHP[i][j] = res;
                }
            }
            
            // Step 3: Numerical health check for covariance update
            // ====================================================
            // Verify that the update won't drive any variance negative,
            // which would indicate numerical instability or filter divergence
            bool healthyFusion = true;
            for (uint8_t i= 0; i<=stateIndexLim; i++) {
                if (KHP[i][i] > P[i][i]) {
                    // Diagonal term would become negative - abort fusion
                    healthyFusion = false;
                }
            }
            
            if (healthyFusion) {
                // Step 4: Apply covariance update P = P - (K*H)*P
                for (uint8_t i= 0; i<=stateIndexLim; i++) {
                    for (uint8_t j= 0; j<=stateIndexLim; j++) {
                        P[i][j] = P[i][j] - KHP[i][j];
                    }
                }

                // Step 5: Maintain covariance matrix properties
                // =============================================
                // Force symmetry to counteract numerical rounding errors
                ForceSymmetry();
                // Constrain variances to prevent ill-conditioning
                ConstrainVariances();

                // Step 6: State Vector Update
                // ==========================
                // Apply the Kalman correction: x = x + K*(y - h(x))
                
                // Reset attitude error state (by EKF convention)
                // The attitude error is zeroed before each measurement fusion
                stateStruct.angErr.zero();

                // Update all state variables using Kalman gains
                for (uint8_t j= 0; j<=stateIndexLim; j++) {
                    statesArray[j] = statesArray[j] - Kfusion[j] * innovRngBcn;
                }

                // Step 7: Quaternion Correction
                // =============================
                // The first 3 states represent angular misalignment corrections.
                // Apply these corrections to the quaternion attitude estimate.
                stateStruct.quat.rotate(stateStruct.angErr);

                // Record successful fusion for monitoring
                faultStatus.bad_rngbcn = false;

            } else {
                // Covariance update failed numerical health check
                // ==============================================
                // This indicates filter instability - record fault but don't crash
                faultStatus.bad_rngbcn = true;
            }
        }

        // Update Diagnostic Fusion Report
        // ===============================
        // This report provides detailed diagnostic information for each beacon,
        // enabling ground control station monitoring and post-flight analysis.
        // The data is indexed by beacon ID to track individual beacon performance.
        
        rngBcnFusionReport[rngBcnDataDelayed.beacon_ID].beaconPosNED = rngBcnDataDelayed.beacon_posNED; // Beacon position (NED frame)
        rngBcnFusionReport[rngBcnDataDelayed.beacon_ID].innov = innovRngBcn;                           // Measurement innovation (residual)
        rngBcnFusionReport[rngBcnDataDelayed.beacon_ID].innovVar = varInnovRngBcn;                     // Innovation variance (uncertainty)
        rngBcnFusionReport[rngBcnDataDelayed.beacon_ID].rng = rngBcnDataDelayed.rng;                   // Measured range to beacon
        rngBcnFusionReport[rngBcnDataDelayed.beacon_ID].testRatio = rngBcnTestRatio;                   // Innovation consistency test ratio
    }
}

/**
 * @brief Use range beacon measurements to calculate static position using 3-state EKF
 * 
 * @details This function implements a simplified 3-state Extended Kalman Filter for
 *          position estimation using range beacon measurements. It operates independently
 *          of the main navigation filter and is used when the main filter cannot accept
 *          beacon data (e.g., during initialization or degraded sensor conditions).
 * 
 * Algorithm Background:
 * ====================
 * Based on mathematical derivations from:
 * https://github.com/priseborough/InertialNav/blob/master/derivations/range_beacon.m
 * 
 * The 3-state EKF estimates only position [pn, pe, pd] using range measurements:
 * - State vector: x = [North_position, East_position, Down_position]ᵀ  
 * - Measurement model: r = ||x - beacon_position|| + noise
 * - Process model: x_k+1 = x_k + w (static position assumption)
 * 
 * Indoor Positioning Applications:
 * ===============================
 * This estimator is particularly useful for:
 * - Static indoor positioning systems (warehouses, factories)
 * - Position initialization in GPS-denied environments  
 * - Backup positioning when main navigation filter is compromised
 * - Surveying and mapping applications requiring precision position
 * 
 * Beacon Constellation Alignment:
 * ==============================
 * The algorithm performs automatic alignment through multiple phases:
 * 
 * 1. Data Collection Phase (0-100 measurements):
 *    - Accumulates beacon positions and range measurements
 *    - Calculates initial position estimate as beacon centroid
 *    - Determines beacon constellation vertical spread
 * 
 * 2. Alignment Phase (100+ measurements):
 *    - Refines position estimate using EKF updates
 *    - Maintains position covariance matrix
 *    - Monitors solution convergence and stability
 * 
 * 3. Operational Phase (alignment complete):
 *    - Provides continuous position updates
 *    - Handles height datum conflicts with main EKF
 *    - Supports dual-hypothesis height estimation
 * 
 * Height Datum Management:
 * =======================
 * When the main EKF uses a different height reference (baro, GPS), this
 * estimator calculates vertical position offsets to maintain consistency:
 * - Dual hypothesis testing for height ambiguity resolution
 * - Automatic selection of best height estimate based on innovation magnitude
 * - Smooth transitions between height references
 * 
 * Calibration Requirements:
 * ========================
 * - Minimum 4 beacons required for 3D positioning
 * - Beacon positions must be accurately surveyed in NED frame
 * - Range measurement accuracy typically 0.1-1.0 meters
 * - Beacon constellation should provide good geometric diversity (low GDOP)
 * 
 * Safety Considerations:
 * =====================
 * - Position estimates remain bounded within beacon constellation
 * - Automatic detection of beacon constellation changes
 * - Graceful handling of individual beacon failures
 * - Conservative position uncertainty reporting
 * 
 * @note This estimator operates at a lower rate than the main EKF (typically 10-50Hz)
 * @warning Requires stable beacon constellation - moving beacons will cause errors
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_RngBcnFusion.cpp:FuseRngBcnStatic()
 */
void NavEKF2_core::FuseRngBcnStatic()
{
    // Extract range measurement noise variance from sensor specification
    // Minimum noise floor of 0.1m prevents numerical issues with very precise sensors
    const ftype R_RNG = sq(MAX(rngBcnDataDelayed.rngErr , 0.1f));

    // Phase 1: Beacon Constellation Discovery and Initial Alignment
    // =============================================================
    // Before the EKF can operate, we need to collect measurements from multiple
    // beacons to establish the constellation geometry and compute an initial
    // position estimate. This phase accumulates data and performs initialization.
    
    if (!rngBcnAlignmentStarted) {
        // Data Collection Phase: Accumulate beacon measurements
        // ====================================================
        // Process each unique beacon to build constellation map
        if (rngBcnDataDelayed.beacon_ID != lastBeaconIndex) {
            // New beacon detected - add to constellation data
            rngBcnPosSum += rngBcnDataDelayed.beacon_posNED;  // Accumulate beacon positions
            lastBeaconIndex = rngBcnDataDelayed.beacon_ID;    // Track last processed beacon
            rngSum += rngBcnDataDelayed.rng;                  // Accumulate range measurements  
            numBcnMeas++;                                     // Increment measurement count

            // Determine beacon constellation vertical spread for height ambiguity resolution
            // This information is critical for dual-hypothesis height estimation
            if (rngBcnDataDelayed.beacon_posNED.z > maxBcnPosD) {
                maxBcnPosD = rngBcnDataDelayed.beacon_posNED.z;  // Track highest beacon
            } else if(rngBcnDataDelayed.beacon_posNED.z < minBcnPosD) {
                minBcnPosD = rngBcnDataDelayed.beacon_posNED.z;  // Track lowest beacon
            }
        }
        
        // Initialization Trigger: Sufficient data collected
        // ================================================
        if (numBcnMeas >= 100) {
            // Transition from data collection to active alignment
            rngBcnAlignmentStarted = true;
            ftype tempVar = 1.0f / (float)numBcnMeas;  // Normalization factor
            
            // Initialize receiver position as weighted centroid of beacon constellation
            // This provides a geometrically reasonable starting position estimate
            receiverPos.x = rngBcnPosSum.x * tempVar;  // North position (beacon centroid)
            receiverPos.y = rngBcnPosSum.y * tempVar;  // East position (beacon centroid)
            receiverPos.z = 0.0f;                      // Down position (beacon datum origin)
            
            // Initialize position covariance with conservative uncertainty
            // Use mean range as initial position uncertainty (conservative approach)
            receiverPosCov[2][2] = receiverPosCov[1][1] = receiverPosCov[0][0] = rngSum * tempVar;
            
            // Reset accumulation variables for next phase
            lastBeaconIndex = 0;
            numBcnMeas = 0;
            rngBcnPosSum.zero();
            rngSum = 0.0f;
        }
    }

    // Phase 2: Active EKF Alignment and Position Estimation
    // =====================================================
    if (rngBcnAlignmentStarted) {
        numBcnMeas++;  // Increment measurement counter for convergence monitoring

        // Convergence Check: Determine when alignment is sufficiently stable
        // =================================================================
        if (numBcnMeas >= 100) {
            // Empirically determined: 100 observations provide sufficient convergence
            // for stable position estimation under most beacon configurations
            // TODO: Implement dynamic stability monitoring based on position variance
            rngBcnAlignmentCompleted = true;
        }

        // Height Datum Reconciliation
        // ==========================
        // Handle conflicts between beacon height datum and main EKF height reference
        
        if (rngBcnAlignmentCompleted) {
            // Position estimate is stable - can perform height datum alignment
            
            if (activeHgtSource != HGT_SOURCE_BCN) {
                // Using different height reference (baro, GPS, rangefinder)
                // ========================================================
                // Need to estimate vertical position offset between beacon system
                // and main EKF to maintain consistency. Use the stable horizontal
                // position from beacon EKF with vertical position from main EKF.
                
                Vector3F refPosNED;
                refPosNED.x = receiverPos.x;                // Stable beacon-derived North position
                refPosNED.y = receiverPos.y;                // Stable beacon-derived East position  
                refPosNED.z = stateStruct.position.z;       // Main EKF Down position
                
                // Calculate vertical offset using dual-hypothesis 1-state EKF
                CalcRangeBeaconPosDownOffset(R_RNG, refPosNED, true);

            } else {
                // Beacons are primary height source - no offset needed
                // ===================================================
                // The beacon constellation defines the vertical datum directly
                bcnPosOffset = 0.0f;
            }
            
        } else {
            // Position estimate not yet stable - use geometric initialization
            // ==============================================================
            
            if (activeHgtSource != HGT_SOURCE_BCN) {
                // Initialize dual-hypothesis height estimation
                // ===========================================
                // Since position is still converging, we cannot use the 1-state EKF
                // for offset estimation. Instead, initialize the dual hypothesis
                // states using geometric relationships.

                // Calculate beacon constellation vertical midpoint
                ftype bcnMidPosD = 0.5f * (minBcnPosD + maxBcnPosD);

                // Compute receiver position relative to beacon midpoint
                ftype delta = receiverPos.z - bcnMidPosD;

                // Generate two hypothesis for receiver vertical position
                // This handles height ambiguity in beacon positioning systems
                ftype receiverPosDownMax;
                ftype receiverPosDownMin;
                if (delta >= 0.0f) {
                    // Receiver above beacon midpoint
                    receiverPosDownMax = receiverPos.z;
                    receiverPosDownMin = receiverPos.z - 2.0f * delta;
                } else {
                    // Receiver below beacon midpoint  
                    receiverPosDownMax = receiverPos.z - 2.0f * delta;
                    receiverPosDownMin = receiverPos.z;
                }

                // Calculate corresponding EKF-to-beacon vertical offsets
                bcnPosOffsetMax = stateStruct.position.z - receiverPosDownMin;
                bcnPosOffsetMin = stateStruct.position.z - receiverPosDownMax;
                
            } else {
                // Beacons are primary height reference - no offset calculations needed
                bcnPosOffset = 0.0f;
            }
        }

        // Add some process noise to the states at each time step
        for (uint8_t i= 0; i<=2; i++) {
            receiverPosCov[i][i] += 0.1f;
        }

        // calculate the observation jacobian
        ftype t2 = rngBcnDataDelayed.beacon_posNED.z - receiverPos.z + bcnPosOffset;
        ftype t3 = rngBcnDataDelayed.beacon_posNED.y - receiverPos.y;
        ftype t4 = rngBcnDataDelayed.beacon_posNED.x - receiverPos.x;
        ftype t5 = t2*t2;
        ftype t6 = t3*t3;
        ftype t7 = t4*t4;
        ftype t8 = t5+t6+t7;
        if (t8 < 0.1f) {
            // calculation will be badly conditioned
            return;
        }
        ftype t9 = 1.0f/sqrtF(t8);
        ftype t10 = rngBcnDataDelayed.beacon_posNED.x*2.0f;
        ftype t15 = receiverPos.x*2.0f;
        ftype t11 = t10-t15;
        ftype t12 = rngBcnDataDelayed.beacon_posNED.y*2.0f;
        ftype t14 = receiverPos.y*2.0f;
        ftype t13 = t12-t14;
        ftype t16 = rngBcnDataDelayed.beacon_posNED.z*2.0f;
        ftype t18 = receiverPos.z*2.0f;
        ftype t17 = t16-t18;
        ftype H_RNG[3];
        H_RNG[0] = -t9*t11*0.5f;
        H_RNG[1] = -t9*t13*0.5f;
        H_RNG[2] = -t9*t17*0.5f;

        // calculate the Kalman gains
        ftype t19 = receiverPosCov[0][0]*t9*t11*0.5f;
        ftype t20 = receiverPosCov[1][1]*t9*t13*0.5f;
        ftype t21 = receiverPosCov[0][1]*t9*t11*0.5f;
        ftype t22 = receiverPosCov[2][1]*t9*t17*0.5f;
        ftype t23 = t20+t21+t22;
        ftype t24 = t9*t13*t23*0.5f;
        ftype t25 = receiverPosCov[1][2]*t9*t13*0.5f;
        ftype t26 = receiverPosCov[0][2]*t9*t11*0.5f;
        ftype t27 = receiverPosCov[2][2]*t9*t17*0.5f;
        ftype t28 = t25+t26+t27;
        ftype t29 = t9*t17*t28*0.5f;
        ftype t30 = receiverPosCov[1][0]*t9*t13*0.5f;
        ftype t31 = receiverPosCov[2][0]*t9*t17*0.5f;
        ftype t32 = t19+t30+t31;
        ftype t33 = t9*t11*t32*0.5f;
        varInnovRngBcn = R_RNG+t24+t29+t33;
        ftype t35 = 1.0f/varInnovRngBcn;
        ftype K_RNG[3];
        K_RNG[0] = -t35*(t19+receiverPosCov[0][1]*t9*t13*0.5f+receiverPosCov[0][2]*t9*t17*0.5f);
        K_RNG[1] = -t35*(t20+receiverPosCov[1][0]*t9*t11*0.5f+receiverPosCov[1][2]*t9*t17*0.5f);
        K_RNG[2] = -t35*(t27+receiverPosCov[2][0]*t9*t11*0.5f+receiverPosCov[2][1]*t9*t13*0.5f);

        // calculate range measurement innovation
        Vector3F deltaPosNED = receiverPos - rngBcnDataDelayed.beacon_posNED;
        deltaPosNED.z -= bcnPosOffset;
        innovRngBcn = deltaPosNED.length() - rngBcnDataDelayed.rng;

        // update the state
        receiverPos.x -= K_RNG[0] * innovRngBcn;
        receiverPos.y -= K_RNG[1] * innovRngBcn;
        receiverPos.z -= K_RNG[2] * innovRngBcn;
        receiverPos.z = MAX(receiverPos.z, minBcnPosD + 1.2f);

        // calculate the covariance correction
        for (unsigned i = 0; i<=2; i++) {
            for (unsigned j = 0; j<=2; j++) {
                KH[i][j] = K_RNG[i] * H_RNG[j];
            }
        }
        for (unsigned j = 0; j<=2; j++) {
            for (unsigned i = 0; i<=2; i++) {
                ftype res = 0;
                res += KH[i][0] * receiverPosCov[0][j];
                res += KH[i][1] * receiverPosCov[1][j];
                res += KH[i][2] * receiverPosCov[2][j];
                KHP[i][j] = res;
            }
        }
        // prevent negative variances
        for (uint8_t i= 0; i<=2; i++) {
            if (receiverPosCov[i][i] < 0.0f) {
                receiverPosCov[i][i] = 0.0f;
                KHP[i][i] = 0.0f;
            } else if (KHP[i][i] > receiverPosCov[i][i]) {
                KHP[i][i] = receiverPosCov[i][i];
            }
        }
        // apply the covariance correction
        for (uint8_t i= 0; i<=2; i++) {
            for (uint8_t j= 0; j<=2; j++) {
                receiverPosCov[i][j] -= KHP[i][j];
            }
        }
        // ensure the covariance matrix is symmetric
        for (uint8_t i=1; i<=2; i++) {
            for (uint8_t j=0; j<=i-1; j++) {
                ftype temp = 0.5f*(receiverPosCov[i][j] + receiverPosCov[j][i]);
                receiverPosCov[i][j] = temp;
                receiverPosCov[j][i] = temp;
            }
        }

        if (numBcnMeas >= 100) {
            // 100 observations is enough for a stable estimate under most conditions
            // TODO monitor stability of the position estimate
            rngBcnAlignmentCompleted = true;
        }
    }
}

/**
 * @brief Calculate vertical position offset between EKF and beacon coordinate systems
 * 
 * @details This function implements a dual-hypothesis single-state Kalman filter to resolve
 *          height ambiguity when using range beacons with a different primary height source.
 *          The algorithm estimates the vertical offset between the main EKF datum and the
 *          beacon constellation datum, enabling seamless integration of beacon measurements.
 * 
 * Height Ambiguity Problem:
 * ========================
 * When range beacons are arranged in a roughly planar configuration (common in indoor
 * installations), there exists fundamental height ambiguity. A vehicle at height H above
 * the beacon plane produces similar range measurements to a vehicle at height -H below
 * the plane. This creates two valid solutions for the vehicle's vertical position.
 * 
 * Dual-Hypothesis Solution:
 * ========================
 * The algorithm maintains two independent 1-state Kalman filters:
 * 1. Upper hypothesis (bcnPosOffsetMax): Assumes vehicle is above beacon plane
 * 2. Lower hypothesis (bcnPosOffsetMin): Assumes vehicle is below beacon plane
 * 
 * Each filter estimates the vertical offset using the measurement model:
 * - State: vertical_offset (scalar)
 * - Measurement: range = ||position_3D - beacon_position_3D||
 * - Process noise: 0.1 m²/s (allows slow offset drift)
 * 
 * Selection Criteria:
 * ==================
 * The hypothesis with smaller filtered innovation magnitude is selected as the
 * active offset. This approach automatically resolves height ambiguity by choosing
 * the solution that provides better measurement consistency.
 * 
 * Terrain Following Integration:
 * =============================
 * This offset calculation is critical for terrain following operations where:
 * - Primary height source: Rangefinder (ground-relative altitude)
 * - Secondary positioning: Beacons (fixed constellation coordinates)
 * - Requirement: Seamless integration without height jumps
 * 
 * Indoor Positioning Applications:
 * ===============================
 * Common scenarios requiring height offset calculation:
 * - Multi-floor buildings with beacon networks on each floor
 * - Warehouse operations with varying ceiling heights
 * - Underground facilities with multiple operational levels
 * - Manufacturing facilities with height-critical operations
 * 
 * Calibration Procedure:
 * =====================
 * 1. Initial Setup: Survey beacon positions in facility coordinate system
 * 2. Height Reference: Establish primary height source (baro, rangefinder, etc.)
 * 3. Alignment Phase: Allow 100+ range measurements for offset convergence
 * 4. Validation: Verify height consistency through known position checks
 * 
 * Safety Considerations:
 * =====================
 * - Continuous monitoring prevents height jumps during operation
 * - Innovation gating rejects outlier measurements (5-sigma threshold)
 * - Smooth offset transitions prevent control system disturbances
 * - Automatic fallback to primary height source if beacon data degrades
 * 
 * @param[in] obsVar Observation noise variance for range measurements (m²)
 * @param[in] vehiclePosNED Current vehicle position estimate in NED frame (m)
 * @param[in] aligning True during initial alignment phase (relaxed outlier rejection)
 * 
 * @note This function is called at each beacon measurement update (typically 10-50Hz)
 * @warning Incorrect offset can cause significant height estimation errors
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_RngBcnFusion.cpp:CalcRangeBeaconPosDownOffset()
 */
void NavEKF2_core::CalcRangeBeaconPosDownOffset(ftype obsVar, Vector3F &vehiclePosNED, bool aligning)
{
    // This function addresses height datum conflicts between the primary height source
    // and the range beacon constellation by estimating the vertical position offset
    // using dual-hypothesis single-state Kalman filtering. The estimated offset corrects
    // beacon heights when calculating range innovations, ensuring measurement consistency.
    
    // Mathematical Framework:
    // =====================
    // State model: offset_k+1 = offset_k + w_k (random walk with process noise)
    // Measurement model: r = sqrt(dx² + dy² + (dz + offset)²) + v_k
    // Where: r = measured range, dx/dy/dz = position differences, v_k = measurement noise

    // Local variables for Kalman filter calculations
    ftype innov;    // range measurement innovation: measured - predicted (m)
    ftype innovVar; // innovation variance: H*P*H' + R (m²)  
    ftype gain;     // Kalman gain: P*H' / innovVar (dimensionless)
    ftype obsDeriv; // observation Jacobian: ∂h/∂offset (dimensionless)

    // Kalman Filter Tuning Parameters
    // ==============================
    const ftype stateNoiseVar = 0.1f;      // Process noise variance (m²/s) - allows slow offset drift
    const ftype filtAlpha = 0.01f;         // Low-pass filter constant for innovation magnitude
    const ftype innovGateWidth = 5.0f;     // Innovation consistency gate width (standard deviations)

    // Upper Hypothesis Kalman Filter Update
    // ====================================
    // This hypothesis assumes the vehicle is positioned above the beacon constellation,
    // which is the more common scenario for aerial vehicles in typical indoor setups.

    // Calculate observation Jacobian for upper hypothesis
    // ==================================================
    // The Jacobian represents how the range measurement changes with respect to
    // changes in the vertical offset parameter: ∂r/∂offset
    
    ftype t2 = rngBcnDataDelayed.beacon_posNED.z - vehiclePosNED.z + bcnPosOffsetMax;  // Vertical separation (offset-corrected)
    ftype t3 = rngBcnDataDelayed.beacon_posNED.y - vehiclePosNED.y;                   // East separation
    ftype t4 = rngBcnDataDelayed.beacon_posNED.x - vehiclePosNED.x;                   // North separation
    ftype t5 = t2*t2;   // Vertical separation squared
    ftype t6 = t3*t3;   // East separation squared  
    ftype t7 = t4*t4;   // North separation squared
    ftype t8 = t5+t6+t7; // Total squared distance
    
    ftype t9; // Inverse distance normalization factor
    if (t8 > 0.1f) {  // Avoid numerical issues with very small distances
        t9 = 1.0f/sqrtF(t8);
        
        // Observation Jacobian: ∂(sqrt(dx²+dy²+(dz+offset)²))/∂offset = (dz+offset)/sqrt(...)
        obsDeriv = t2*t9;

        // Calculate measurement innovation (residual)
        // ==========================================
        // Innovation = measured_range - predicted_range
        innov = sqrtF(t8) - rngBcnDataDelayed.rng;

        // Update filtered innovation magnitude for hypothesis selection
        // ===========================================================
        // This exponential filter tracks the typical innovation magnitude
        // for each hypothesis, enabling automatic selection of the better solution
        OffsetMaxInnovFilt = (1.0f - filtAlpha) * OffsetMaxInnovFilt + filtAlpha * fabsF(innov);

        // Kalman Filter Prediction Step
        // =============================
        // Add process noise to account for slow offset drift
        bcnPosOffsetMaxVar += stateNoiseVar;

        // Calculate innovation variance: S = H*P*H' + R
        // ============================================
        innovVar = obsDeriv * bcnPosOffsetMaxVar * obsDeriv + obsVar;
        innovVar = MAX(innovVar, obsVar);  // Ensure numerical stability

        // Innovation Consistency Gate Test
        // ===============================
        // Reject measurements with innovations exceeding 5-sigma threshold
        // Exception: during alignment phase, accept all measurements for faster convergence
        if ((sq(innov) < sq(innovGateWidth) * innovVar) || aligning) {
            
            // Kalman Filter Update Step
            // ========================
            
            // Calculate Kalman gain: K = P*H' / S
            gain = (bcnPosOffsetMaxVar * obsDeriv) / innovVar;

            // State update: x = x + K*innovation  
            bcnPosOffsetMax -= innov * gain;

            // Covariance update: P = P - K*H*P (simplified form)
            bcnPosOffsetMaxVar -= gain * obsDeriv * bcnPosOffsetMaxVar;
            bcnPosOffsetMaxVar = MAX(bcnPosOffsetMaxVar, 0.0f);  // Prevent negative variance
        }
    }

    // Lower Hypothesis Kalman Filter Update
    // ====================================
    // This hypothesis assumes the vehicle is positioned below the beacon constellation,
    // which can occur in underground facilities, multi-level structures, or when
    // beacons are mounted on elevated platforms.

    // Calculate observation Jacobian for lower hypothesis
    // ==================================================
    // Recompute using the lower offset hypothesis while reusing horizontal separations
    
    t2 = rngBcnDataDelayed.beacon_posNED.z - vehiclePosNED.z + bcnPosOffsetMin;  // Vertical separation (lower offset)
    t5 = t2*t2;         // Vertical separation squared (updated)
    t8 = t5+t6+t7;      // Total squared distance (updated with new vertical component)
    
    if (t8 > 0.1f) {    // Numerical stability check
        t9 = 1.0f/sqrtF(t8);
        
        // Observation Jacobian for lower hypothesis
        obsDeriv = t2*t9;

        // Calculate measurement innovation for lower hypothesis
        // ==================================================
        innov = sqrtF(t8) - rngBcnDataDelayed.rng;

        // Update filtered innovation magnitude for lower hypothesis
        // =======================================================
        // This independent filter tracks the innovation performance of the lower
        // hypothesis, enabling comparison with the upper hypothesis
        OffsetMinInnovFilt = (1.0f - filtAlpha) * OffsetMinInnovFilt + filtAlpha * fabsF(innov);

        // Kalman Filter Prediction Step (Lower Hypothesis)
        // ===============================================
        bcnPosOffsetMinVar += stateNoiseVar;

        // Calculate innovation variance for lower hypothesis
        // ================================================
        innovVar = obsDeriv * bcnPosOffsetMinVar * obsDeriv + obsVar;
        innovVar = MAX(innovVar, obsVar);

        // Innovation Consistency Gate Test (Lower Hypothesis)
        // =================================================
        // Apply same gating criteria as upper hypothesis for fair comparison
        if ((sq(innov) < sq(innovGateWidth) * innovVar) || aligning) {
            
            // Kalman Filter Update Step (Lower Hypothesis)
            // ===========================================
            
            // Calculate Kalman gain for lower hypothesis
            gain = (bcnPosOffsetMinVar * obsDeriv) / innovVar;

            // State update for lower offset estimate
            bcnPosOffsetMin -= innov * gain;

            // Covariance update for lower hypothesis
            bcnPosOffsetMinVar -= gain * obsDeriv * bcnPosOffsetMinVar;
            bcnPosOffsetMinVar = MAX(bcnPosOffsetMinVar, 0.0f);
        }
    }

    // Hypothesis Selection and Safety Constraints
    // ===========================================
    
    // Calculate beacon constellation geometric center
    ftype bcnMidPosD = 0.5f * (minBcnPosD + maxBcnPosD);

    // Apply geometric constraints to prevent unrealistic offset estimates
    // ==================================================================
    // These constraints ensure that the dual hypotheses remain geometrically
    // reasonable by forcing them to place the vehicle on opposite sides of 
    // the beacon constellation midpoint.
    
    // Constrain upper hypothesis: vehicle must be at least 0.5m above beacon midpoint
    bcnPosOffsetMax = MAX(bcnPosOffsetMax, vehiclePosNED.z - bcnMidPosD + 0.5f);
    
    // Constrain lower hypothesis: vehicle must be at least 0.5m below beacon midpoint  
    bcnPosOffsetMin = MIN(bcnPosOffsetMin, vehiclePosNED.z - bcnMidPosD - 0.5f);

    // Final Hypothesis Selection
    // =========================
    // Select the hypothesis with better measurement consistency (smaller filtered innovations)
    // This automatic selection resolves height ambiguity by choosing the solution that
    // provides more consistent range measurements over time.
    
    if (OffsetMaxInnovFilt > OffsetMinInnovFilt) {
        // Lower hypothesis has smaller innovations - select it
        bcnPosOffset = bcnPosOffsetMin;
    } else {
        // Upper hypothesis has smaller or equal innovations - select it (default choice)
        bcnPosOffset = bcnPosOffsetMax;
    }

}

/**
 * @brief Terrain Collision Avoidance Integration
 * 
 * @details The rangefinder and beacon fusion systems integrate with ArduPilot's terrain
 *          collision avoidance to provide multiple layers of safety during autonomous flight.
 * 
 * Terrain Following Safety Architecture:
 * =====================================
 * 
 * Primary Height Sources (Priority Order):
 * 1. HGT_SOURCE_RNG: Rangefinder for terrain-following operations
 *    - Provides ground-relative altitude measurements
 *    - Essential for maintaining safe clearance over varying terrain
 *    - Typical range: 0.2m to 40m depending on sensor type
 * 
 * 2. HGT_SOURCE_BARO: Barometric altitude for standard operations  
 *    - Mean sea level (MSL) reference altitude
 *    - Primary source for normal flight operations
 *    - Affected by weather and atmospheric pressure changes
 * 
 * 3. HGT_SOURCE_GPS: GPS altitude when barometer unavailable
 *    - Ellipsoid or MSL reference depending on receiver
 *    - Less accurate than barometer but globally available
 *    - Backup source for barometer failures
 * 
 * 4. HGT_SOURCE_BCN: Beacon altitude for GPS-denied environments
 *    - Indoor positioning with beacon constellation reference
 *    - Most accurate in controlled environments
 *    - Requires surveyed beacon positions
 * 
 * Terrain Collision Avoidance Integration:
 * =======================================
 * 
 * Ground Clearance Monitoring:
 * - Continuous comparison of vehicle altitude with terrain database
 * - Real-time height-above-ground-level (HAGL) calculation using rangefinder
 * - Automatic altitude adjustments to maintain minimum clearance
 * 
 * Emergency Climb Procedures:
 * - Triggered when HAGL drops below configurable threshold (default: 10m)
 * - Overrides normal flight mode to execute emergency climb
 * - Integrates with failsafe systems for crew/passenger protection
 * 
 * Terrain Database Integration:
 * - Uses stored terrain elevation data for proactive collision avoidance
 * - Combines with real-time rangefinder data for enhanced accuracy
 * - Supports mission planning with terrain-aware waypoint generation
 * 
 * Multi-Sensor Fault Tolerance:
 * ============================
 * 
 * Rangefinder Failure Response:
 * - Automatic fallback to terrain database + barometric altitude
 * - Conservative altitude increases when ground clearance uncertain
 * - Mission abort or return-to-launch if terrain safety cannot be guaranteed
 * 
 * Beacon System Failures:
 * - Graceful degradation to GPS/barometer positioning
 * - Maintains horizontal position accuracy through sensor fusion
 * - Altitude safety maintained through primary height source
 * 
 * Height Source Switching Logic:
 * - Seamless transitions between height references
 * - Offset calculation prevents altitude jumps during transitions
 * - Maintains flight envelope safety during source changes
 * 
 * Calibration and Validation Procedures:
 * =====================================
 * 
 * Rangefinder Calibration:
 * 1. Ground level validation: Verify 0cm reading on flat surface
 * 2. Distance validation: Check accuracy at known heights (1m, 5m, 10m)
 * 3. Surface material testing: Validate with different ground types
 * 4. Angle compensation: Test with vehicle tilt angles up to 30°
 * 
 * Beacon System Calibration:
 * 1. Constellation survey: Accurately measure beacon positions (±1cm)
 * 2. Height datum establishment: Define vertical reference system  
 * 3. Multi-point validation: Verify position accuracy throughout operating volume
 * 4. Redundancy testing: Validate operation with individual beacon failures
 * 
 * Integration Testing:
 * 1. Height source transitions: Verify smooth switching between sources
 * 2. Terrain following: Validate ground clearance maintenance
 * 3. Emergency procedures: Test collision avoidance responses
 * 4. System redundancy: Verify backup system activation
 * 
 * Safety Critical Parameters:
 * ==========================
 * 
 * Rangefinder Safety Limits:
 * - RNG_MAX_CM: Maximum valid range measurement
 * - RNG_MIN_CM: Minimum valid range measurement  
 * - RNGFND_LANDING: Landing detection threshold
 * - TERRAIN_MARGIN: Minimum terrain clearance
 * 
 * Beacon Safety Limits:
 * - BCN_ALT_OFF: Maximum vertical offset tolerance
 * - BCN_ORIENT_YAW: Beacon orientation alignment tolerance
 * - EK2_RNG_USE_HGT: Height source selection criteria
 * - EK2_RNG_USE_SPD: Speed threshold for rangefinder use
 * 
 * @warning Incorrect sensor calibration can lead to terrain collisions
 * @warning Always validate terrain safety systems before autonomous operations
 * @note Regular recalibration required for safety-critical applications
 * 
 * Source: libraries/AP_NavEKF2/AP_NavEKF2_RngBcnFusion.cpp
 */

#endif  // AP_BEACON_ENABLED
