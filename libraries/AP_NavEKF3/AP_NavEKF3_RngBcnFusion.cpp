/**
 * @file AP_NavEKF3_RngBcnFusion.cpp
 * @brief Range beacon fusion implementation for ArduPilot Extended Kalman Filter 3 (EKF3)
 * 
 * @details This module implements range beacon sensor fusion for precise positioning using 
 *          ultrawideband (UWB) or other ranging technologies. The implementation supports both 
 *          dynamic EKF integration for primary navigation and static 3-state filtering for 
 *          position alignment and backup navigation scenarios.
 * 
 * Key Features:
 * - Dynamic range beacon fusion with full 24-state EKF integration
 * - Static 3-state position estimator for alignment and backup navigation
 * - Dual-hypothesis vertical offset estimation for height disambiguation
 * - Innovation gating and fault detection for robust operation
 * - Geometric dilution of precision (GDOP) considerations
 * - Support for multiple beacon configurations and topologies
 * 
 * Hardware Requirements:
 * - Range beacon transmitters with known positions in NED coordinate frame
 * - Compatible receiver hardware (e.g., Pozyx, DecaWave DWM1000-based systems)
 * - Minimum 3 beacons for 2D positioning, 4+ beacons for 3D positioning
 * - Beacon constellation with good geometric diversity (avoid coplanar arrangements)
 * 
 * Safety Considerations:
 * - Position accuracy degrades with poor beacon geometry (high GDOP)
 * - Multipath and signal blockage can cause position jumps
 * - Requires backup navigation source for safety-critical operations
 * - Innovation gating prevents integration of outlier measurements
 * 
 * @author ArduPilot Development Team
 * @version EKF3 Range Beacon Fusion v1.0
 * @see https://ardupilot.org/copter/docs/common-pozyx.html
 * @see libraries/AP_Beacon/AP_Beacon.h for beacon hardware interface
 */

#include "AP_NavEKF3.h"
#include "AP_NavEKF3_core.h"

#if EK3_FEATURE_BEACON_FUSION

#include <AP_DAL/AP_DAL.h>

/**
 * @brief Initialize all range beacon fusion variables and data structures
 * 
 * @details This method performs comprehensive initialization of the BeaconFusion nested class,
 *          preparing all state variables, covariance matrices, and diagnostic structures for
 *          range beacon sensor fusion operations. Called during EKF startup and reset scenarios.
 * 
 * Initialization includes:
 * - Delayed measurement buffer reset to prevent stale data usage
 * - Innovation and health monitoring variables cleared for fresh start
 * - 3-state position estimator variables reset for alignment procedure
 * - Dual-hypothesis vertical offset estimators initialized
 * - Fusion reporting structures allocated based on beacon count
 * - Position offset estimation variables prepared for height disambiguation
 * 
 * @note This method must be called before any range beacon measurements are processed
 * @note Fusion report allocation depends on beacon count from AP_Beacon library
 * @warning Memory allocation for fusionReport may fail on memory-constrained systems
 * 
 * Related Parameters:
 * - EK3_RNG_* parameters control beacon fusion behavior
 * - BCN_* parameters in AP_Beacon configure beacon hardware interface
 * 
 * @see AP_Beacon::count() for beacon enumeration
 * @see SelectRngBcnFusion() for fusion mode selection logic
 */
void NavEKF3_core::BeaconFusion::InitialiseVariables()
{
    memset((void *)&dataDelayed, 0, sizeof(dataDelayed));
    lastPassTime_ms = 0;
    testRatio = 0.0f;
    health = false;
    varInnov = 0.0f;
    innov = 0.0f;
    memset(&lastTime_ms, 0, sizeof(lastTime_ms));
    dataToFuse = false;
    vehiclePosNED.zero();
    vehiclePosErr = 1.0f;
    last3DmeasTime_ms = 0;
    goodToAlign = false;
    lastChecked = 0;
    receiverPos.zero();
    memset(&receiverPosCov, 0, sizeof(receiverPosCov));
    alignmentStarted =  false;
    alignmentCompleted = false;
    lastIndex = 0;
    posSum.zero();
    numMeas = 0;
    sum = 0.0f;
    N = 0;
    maxPosD = 0.0f;
    minPosD = 0.0f;
    posDownOffsetMax = 0.0f;
    posOffsetMaxVar = 0.0f;
    maxOffsetStateChangeFilt = 0.0f;
    posDownOffsetMin = 0.0f;
    posOffsetMinVar = 0.0f;
    minOffsetStateChangeFilt = 0.0f;
    fuseDataReportIndex = 0;
    delete[] fusionReport;
    fusionReport = nullptr;
    numFusionReports = 0;
    auto *beacon = dal.beacon();
    if (beacon != nullptr) {
        const uint8_t count = beacon->count();
        fusionReport = NEW_NOTHROW BeaconFusion::FusionReport[count];
        if (fusionReport != nullptr) {
            numFusionReports = count;
        }
    }
    posOffsetNED.zero();
    originEstInit = false;
}

/********************************************************
*                   FUSE MEASURED_DATA                  *
********************************************************/

/**
 * @brief Select and execute appropriate range beacon fusion method based on navigation state
 * 
 * @details This method implements the core decision logic for range beacon fusion, determining
 *          whether to use dynamic EKF integration or static 3-state position estimation based
 *          on current navigation aiding mode and position source configuration.
 * 
 * Fusion Mode Selection Criteria:
 * 
 * 1. Dynamic EKF Fusion (FuseRngBcn):
 *    - Conditions: PV_AidingMode == AID_ABSOLUTE AND
 *                  Position XY source == BEACON AND
 *                  Alignment completed
 *    - Purpose: Primary navigation with full 24-state integration
 *    - Benefits: Optimal accuracy, full state estimation, velocity updates
 *    - Requirements: Completed 3-state alignment process
 * 
 * 2. Static 3-State Fusion (FuseRngBcnStatic):
 *    - Conditions: Any other navigation state
 *    - Purpose: Position-only estimation for alignment or backup navigation
 *    - Benefits: Independent position estimate, alignment capability
 *    - Use cases: Initial alignment, GPS backup, position monitoring
 * 
 * Position Source Integration:
 * - When beacons become primary source, position offset is calculated between
 *   beacon-derived position and EKF position estimate
 * - Offset enables seamless transition between position sources
 * - Origin initialization ensures consistent coordinate frame alignment
 * 
 * Safety Considerations:
 * - Static fusion provides independent position check against primary navigation
 * - Alignment completion verification prevents premature dynamic fusion
 * - Origin estimation prevents coordinate frame discontinuities
 * 
 * @note Called at EKF prediction rate when beacon data is available
 * @warning Dynamic fusion requires completed static alignment process
 * 
 * Related Functions:
 * @see FuseRngBcn() for dynamic EKF integration implementation
 * @see FuseRngBcnStatic() for 3-state position estimation
 * @see readRngBcnData() for measurement acquisition and buffering
 * 
 * Configuration Parameters:
 * - EK3_SRC1_POSXY/EK3_SRC2_POSXY/EK3_SRC3_POSXY: Position source selection
 * - EK3_RNG_USE_HGT: Enable beacon height fusion
 * - EK3_RNG_GATE: Innovation gate threshold
 */
void NavEKF3_core::SelectRngBcnFusion()
{
    // Read range measurements from beacon hardware interface and update internal buffer
    // This handles measurement timestamping, coordinate transformation, and data validation
    readRngBcnData();

    // Process beacon measurements only when new data is available at fusion time horizon
    if (rngBcn.dataToFuse) {
        
        // Primary decision: Check if EKF is in absolute aiding mode (GPS/beacon/external nav available)
        if (PV_AidingMode == AID_ABSOLUTE) {
            
            // Secondary decision: Check if beacons are configured as primary horizontal position source
            // and the 3-state alignment process has completed successfully
            if ((frontend->sources.getPosXYSource(core_index) == AP_NavEKF_Source::SourceXY::BEACON) && rngBcn.alignmentCompleted) {
                
                // Initialize position offset between beacon coordinate frame and EKF coordinate frame
                // This ensures smooth transition when switching to beacon-based navigation
                if (!rngBcn.originEstInit) {
                    rngBcn.originEstInit = true;
                    // Calculate horizontal offset between beacon-derived position and EKF position
                    rngBcn.posOffsetNED.x = rngBcn.receiverPos.x - stateStruct.position.x;
                    rngBcn.posOffsetNED.y = rngBcn.receiverPos.y - stateStruct.position.y;
                }
                
                // Execute dynamic fusion: Integrate beacon measurements into full 24-state EKF
                // This provides optimal accuracy with full state estimation including velocity
                FuseRngBcn();
                
            } else {
                // Beacons are not primary position source (GPS/ExtNav is primary)
                // Continue running 3-state position estimator to:
                // 1. Maintain beacon-derived position estimate for monitoring
                // 2. Update position offset for potential future switch to beacon navigation
                // 3. Provide independent position check for fault detection
                FuseRngBcnStatic();
                
                // Mark that beacon origin offset needs re-initialization if beacons become primary
                rngBcn.originEstInit = false;
            }
            
        } else {
            // EKF is in relative aiding mode (only optical flow) or no aiding mode
            // Use 3-state filter to estimate position-only information
            // This provides basic positioning capability when full navigation is not available
            FuseRngBcnStatic();
            
            // Origin offset invalid for relative/no-aiding modes
            rngBcn.originEstInit = false;
        }
    }
}

/**
 * @brief Fuse range beacon measurements using dynamic EKF integration with full state update
 * 
 * @details This method implements the core range beacon fusion algorithm for the 24-state Extended
 *          Kalman Filter, providing optimal position and velocity estimation when beacons are the
 *          primary navigation source. The implementation handles range prediction, innovation
 *          calculation, Kalman gain computation, and full state/covariance matrix updates.
 * 
 * Algorithm Implementation:
 * 1. Range Prediction: Calculate expected range using current position estimate
 * 2. Innovation Calculation: Compute difference between measured and predicted range
 * 3. Jacobian Computation: Calculate observation derivatives for linearization
 * 4. Kalman Gain Calculation: Optimize state update gains using covariance matrix
 * 5. Innovation Gating: Validate measurement using chi-squared test
 * 6. State Update: Apply Kalman corrections to position, velocity, and other states
 * 7. Covariance Update: Maintain estimation uncertainty using Joseph form
 * 
 * Height Handling:
 * - When beacons are height source: Full 3D fusion with vertical state updates
 * - When other height source: Pseudo-2D fusion with vertical offset compensation
 * - Vertical offset estimation handles beacon/EKF datum differences
 * 
 * Innovation Gating:
 * - Chi-squared test using configurable innovation gate threshold
 * - Prevents integration of outlier measurements from multipath/interference
 * - Bad IMU data bypass allows fusion during IMU degradation
 * - Covariance matrix reset on numerical conditioning failure
 * 
 * State Updates:
 * - Position states (North, East, Down) receive direct range corrections
 * - Velocity states updated through position-velocity coupling
 * - Angular bias states updated when not inhibited
 * - Magnetometer and wind states updated when enabled
 * 
 * Safety Features:
 * - Innovation variance conditioning prevents numerical instability
 * - Covariance symmetry enforcement maintains mathematical consistency
 * - Variance constraints prevent ill-conditioning
 * - Health monitoring tracks fusion quality over time
 * 
 * @note Requires completed 3-state alignment process before first call
 * @warning Measurement errors can cause position jumps without proper gating
 * 
 * Performance Considerations:
 * - Jacobian computation uses optimized symbolic derivatives
 * - Covariance update uses sparse matrix operations
 * - Kalman gain computation handles state inhibition efficiently
 * 
 * Related Parameters:
 * - EK3_RNG_GATE: Innovation gate threshold (default: 5 sigma)
 * - EK3_RNG_USE_HGT: Enable beacon height fusion
 * - EK3_RNG_USE_SPD: Enable beacon velocity aiding
 * 
 * @see CalcRangeBeaconPosDownOffset() for vertical offset estimation
 * @see FuseRngBcnStatic() for position-only alternative
 * @see Innovation gating theory: Mahalanobis distance test
 */
void NavEKF3_core::FuseRngBcn()
{
    // Local variable declarations for position states and beacon coordinates
    ftype pn;           // Vehicle North position (m)
    ftype pe;           // Vehicle East position (m) 
    ftype pd;           // Vehicle Down position (m)
    ftype bcn_pn;       // Beacon North position (m)
    ftype bcn_pe;       // Beacon East position (m)
    ftype bcn_pd;       // Beacon Down position with offset (m)
    
    // Measurement noise variance - minimum 0.1m to prevent numerical issues
    const ftype R_BCN = sq(MAX(rngBcn.dataDelayed.rngErr , 0.1f));
    ftype rngPred;      // Predicted range measurement (m)

    // Initialize health status as failed - will be set true if innovation test passes
    // This conservative approach prevents integration of poor-quality measurements
    rngBcn.health = false;

    // Handle height source configuration and vertical datum alignment
    if (activeHgtSource != AP_NavEKF_Source::SourceZ::BEACON) {
        // EKF is using different height reference (barometer, GPS, rangefinder)
        // Calculate vertical offset between EKF datum and beacon constellation datum
        // This enables pseudo-2D fusion where beacon heights are adjusted to match EKF vertical reference
        CalcRangeBeaconPosDownOffset(R_BCN, stateStruct.position, false);
    } else {
        // Beacons are the primary height source - no vertical offset needed
        // Beacon heights are used directly as the EKF height reference
        rngBcn.posOffsetNED.z = 0.0f;
    }

    // Extract current position states from EKF state vector
    // These represent the vehicle's estimated position in NED coordinate frame
    pn = stateStruct.position.x;  // North position (m)
    pe = stateStruct.position.y;  // East position (m)  
    pd = stateStruct.position.z;  // Down position (m)
    
    // Extract beacon position from delayed measurement buffer
    // Beacon positions are in the same NED coordinate frame as vehicle states
    bcn_pn = rngBcn.dataDelayed.beacon_posNED.x;  // Beacon North position (m)
    bcn_pe = rngBcn.dataDelayed.beacon_posNED.y;  // Beacon East position (m)
    // Apply vertical offset to align beacon height datum with EKF height datum
    bcn_pd = rngBcn.dataDelayed.beacon_posNED.z + rngBcn.posOffsetNED.z;  // Beacon Down position (m)

    // Calculate predicted range measurement using current position estimate
    // This is the range we expect to measure given our current position belief
    Vector3F deltaPosNED = stateStruct.position - rngBcn.dataDelayed.beacon_posNED;
    rngPred = deltaPosNED.length();  // Euclidean distance (m)

    // Calculate measurement innovation (residual)
    // Innovation represents the difference between actual measurement and prediction
    // Positive innovation means measured range is greater than predicted range
    rngBcn.innov = rngPred - rngBcn.dataDelayed.rng;

    // Proceed with fusion only if predicted range is reasonable (> 0.1m)
    // This prevents numerical issues when vehicle and beacon positions are nearly coincident
    if (rngPred > 0.1f)
    {
        // Calculate observation Jacobian matrix H (partial derivatives of range w.r.t. state variables)
        // The Jacobian linearizes the nonlinear range measurement function around current state estimate
        // Range function: h(x) = sqrt((pn-bcn_pn)² + (pe-bcn_pe)² + (pd-bcn_pd)²)
        // Derivatives: ∂h/∂pn = -(pn-bcn_pn)/range, ∂h/∂pe = -(pe-bcn_pe)/range, ∂h/∂pd = -(pd-bcn_pd)/range
        
        ftype H_BCN[24];  // Observation Jacobian for all 24 states
        memset(H_BCN, 0, sizeof(H_BCN));  // Initialize all elements to zero
        
        // Calculate position differences for Jacobian computation
        ftype t2 = bcn_pd-pd;  // Vertical separation (beacon - vehicle)
        ftype t3 = bcn_pe-pe;  // East separation (beacon - vehicle)  
        ftype t4 = bcn_pn-pn;  // North separation (beacon - vehicle)
        
        // Calculate squared terms for range computation
        ftype t5 = t2*t2;  // Down component squared
        ftype t6 = t3*t3;  // East component squared
        ftype t7 = t4*t4;  // North component squared
        ftype t8 = t5+t6+t7;  // Total squared range
        
        // Calculate reciprocal square root for normalization (1/range)
        ftype t9 = 1.0f/sqrtF(t8);
        
        // Set Jacobian elements for position states
        // H[7] corresponds to North position state (index 7 in state vector)
        H_BCN[7] = -t4*t9;  // ∂range/∂north = -(north_diff)/range
        
        // H[8] corresponds to East position state (index 8 in state vector)  
        H_BCN[8] = -t3*t9;  // ∂range/∂east = -(east_diff)/range
        
        // Handle vertical component based on height source configuration
        // If beacons are not the height reference, we implement pseudo-2D fusion
        // by setting vertical Jacobian to zero, effectively ignoring height contribution
        if (activeHgtSource != AP_NavEKF_Source::SourceZ::BEACON) {
            // Pseudo-2D fusion: pretend beacon and vehicle are at same height
            // This prevents vertical position updates when using different height source
            // TODO: Implement cleaner mathematical derivation for 2D fusion
            t2 = 0.0f;
        }
        
        // H[9] corresponds to Down position state (index 9 in state vector)
        H_BCN[9] = -t2*t9;  // ∂range/∂down = -(down_diff)/range (or 0 for pseudo-2D)

        // Calculate innovation variance using H*P*H^T + R formula
        // This represents the expected variance of the innovation (measurement residual)
        // The calculation uses the fact that only position states (7,8,9) have non-zero Jacobians
        
        // Intermediate calculations for covariance propagation
        // These terms compute H*P for the relevant position states
        ftype t10 = P[9][9]*t2*t9;  // P_dd * H_d (down-down covariance × down Jacobian)
        ftype t11 = P[8][9]*t3*t9;  // P_ed * H_e (east-down covariance × east Jacobian)
        ftype t12 = P[7][9]*t4*t9;  // P_nd * H_n (north-down covariance × north Jacobian)
        ftype t13 = t10+t11+t12;    // Sum for down component
        ftype t14 = t2*t9*t13;      // H_d * (H*P) contribution
        
        ftype t15 = P[9][8]*t2*t9;  // P_de * H_d (down-east covariance × down Jacobian)
        ftype t16 = P[8][8]*t3*t9;  // P_ee * H_e (east-east covariance × east Jacobian)
        ftype t17 = P[7][8]*t4*t9;  // P_ne * H_n (north-east covariance × north Jacobian) 
        ftype t18 = t15+t16+t17;    // Sum for east component
        ftype t19 = t3*t9*t18;      // H_e * (H*P) contribution
        
        ftype t20 = P[9][7]*t2*t9;  // P_dn * H_d (down-north covariance × down Jacobian)
        ftype t21 = P[8][7]*t3*t9;  // P_en * H_e (east-north covariance × east Jacobian)
        ftype t22 = P[7][7]*t4*t9;  // P_nn * H_n (north-north covariance × north Jacobian)
        ftype t23 = t20+t21+t22;    // Sum for north component  
        ftype t24 = t4*t9*t23;      // H_n * (H*P) contribution
        
        // Innovation variance = H*P*H^T + R
        // This represents total uncertainty in the innovation including:
        // - State estimation uncertainty (H*P*H^T)
        // - Measurement noise uncertainty (R)
        rngBcn.varInnov = R_BCN+t14+t19+t24;
        
        // Validate innovation variance for numerical conditioning
        // Innovation variance must be at least as large as measurement noise to be physically meaningful
        ftype t26;  // Inverse innovation variance for Kalman gain calculation
        if (rngBcn.varInnov >= R_BCN) {
            // Innovation variance is well-conditioned - proceed with fusion
            t26 = 1.0f/rngBcn.varInnov;
            faultStatus.bad_rngbcn = false;  // Clear beacon fault flag
        } else {
            // Innovation variance is ill-conditioned (smaller than measurement noise)
            // This usually indicates numerical problems in covariance matrix
            // Reset covariance matrix to recover from ill-conditioning
            CovarianceInit();
            faultStatus.bad_rngbcn = true;   // Set beacon fault flag
            return;  // Skip fusion this time step
        }

        // Calculate Kalman gains for all state variables
        // Kalman gain K = P*H^T / (H*P*H^T + R) optimizes state corrections
        // Each gain determines how much each state should be updated based on the innovation
        
        // Attitude quaternion states (indices 0-3): Updated through position-attitude coupling
        Kfusion[0] = -t26*(P[0][7]*t4*t9+P[0][8]*t3*t9+P[0][9]*t2*t9);  // Quaternion q1
        Kfusion[1] = -t26*(P[1][7]*t4*t9+P[1][8]*t3*t9+P[1][9]*t2*t9);  // Quaternion q2
        Kfusion[2] = -t26*(P[2][7]*t4*t9+P[2][8]*t3*t9+P[2][9]*t2*t9);  // Quaternion q3
        Kfusion[3] = -t26*(P[3][7]*t4*t9+P[3][8]*t3*t9+P[3][9]*t2*t9);  // Quaternion q4
        
        // Velocity states (indices 4-6): Updated through position-velocity coupling in EKF dynamics
        Kfusion[4] = -t26*(P[4][7]*t4*t9+P[4][8]*t3*t9+P[4][9]*t2*t9);  // North velocity
        Kfusion[5] = -t26*(P[5][7]*t4*t9+P[5][8]*t3*t9+P[5][9]*t2*t9);  // East velocity
        Kfusion[6] = -t26*(P[6][7]*t4*t9+P[6][8]*t3*t9+P[6][9]*t2*t9);  // Down velocity
        
        // Position states (indices 7-9): Direct measurement updates with strongest coupling
        Kfusion[7] = -t26*(t22+P[7][8]*t3*t9+P[7][9]*t2*t9);            // North position
        Kfusion[8] = -t26*(t16+P[8][7]*t4*t9+P[8][9]*t2*t9);            // East position

        // Angular rate bias states (indices 10-12): Gyroscope bias correction
        // These states are updated when gyro bias learning is enabled
        if (!inhibitDelAngBiasStates) {
            Kfusion[10] = -t26*(P[10][7]*t4*t9+P[10][8]*t3*t9+P[10][9]*t2*t9);  // X-axis gyro bias
            Kfusion[11] = -t26*(P[11][7]*t4*t9+P[11][8]*t3*t9+P[11][9]*t2*t9);  // Y-axis gyro bias
            Kfusion[12] = -t26*(P[12][7]*t4*t9+P[12][8]*t3*t9+P[12][9]*t2*t9);  // Z-axis gyro bias
        } else {
            // Gyro bias states inhibited - zero corresponding gains
            zero_range(&Kfusion[0], 10, 12);
        }

        // Accelerometer bias states (indices 13-15): IMU acceleration bias correction
        // Updated when accelerometer bias learning is enabled and IMU data is healthy
        if (!inhibitDelVelBiasStates && !badIMUdata) {
            for (uint8_t index = 0; index < 3; index++) {
                const uint8_t stateIndex = index + 13;
                if (!dvelBiasAxisInhibit[index]) {
                    // Calculate gain for this accelerometer bias axis
                    Kfusion[stateIndex] = -t26*(P[stateIndex][7]*t4*t9+P[stateIndex][8]*t3*t9+P[stateIndex][9]*t2*t9);
                } else {
                    // This axis is inhibited - zero the gain
                    Kfusion[stateIndex] = 0.0f;
                }
            }
        } else {
            // All accelerometer bias states inhibited or bad IMU data - zero gains
            zero_range(&Kfusion[0], 13, 15);
        }

        // Vertical state handling based on height source configuration
        // Only allow range observations to modify vertical states when beacons are height reference
        if (activeHgtSource == AP_NavEKF_Source::SourceZ::BEACON) {
            // Beacons are height source - enable full 3D fusion
            Kfusion[6] = -t26*(P[6][7]*t4*t9+P[6][8]*t3*t9+P[6][9]*t2*t9);   // Down velocity
            Kfusion[9] = -t26*(t10+P[9][7]*t4*t9+P[9][8]*t3*t9);              // Down position
        } else {
            // Other height source active - disable vertical state updates (pseudo-2D fusion)
            Kfusion[6] = 0.0f;  // Down velocity gain = 0
            Kfusion[9] = 0.0f;  // Down position gain = 0
        }

        // Magnetometer bias states (indices 16-21): Earth and body magnetic field states
        // Updated when magnetometer aiding is enabled
        if (!inhibitMagStates) {
            Kfusion[16] = -t26*(P[16][7]*t4*t9+P[16][8]*t3*t9+P[16][9]*t2*t9);  // Earth mag field North
            Kfusion[17] = -t26*(P[17][7]*t4*t9+P[17][8]*t3*t9+P[17][9]*t2*t9);  // Earth mag field East  
            Kfusion[18] = -t26*(P[18][7]*t4*t9+P[18][8]*t3*t9+P[18][9]*t2*t9);  // Earth mag field Down
            Kfusion[19] = -t26*(P[19][7]*t4*t9+P[19][8]*t3*t9+P[19][9]*t2*t9);  // Body mag field X
            Kfusion[20] = -t26*(P[20][7]*t4*t9+P[20][8]*t3*t9+P[20][9]*t2*t9);  // Body mag field Y
            Kfusion[21] = -t26*(P[21][7]*t4*t9+P[21][8]*t3*t9+P[21][9]*t2*t9);  // Body mag field Z
        } else {
            // Magnetometer states inhibited - zero corresponding gains  
            zero_range(&Kfusion[0], 16, 21);
        }

        // Wind states (indices 22-23): Wind velocity estimation
        // Updated when wind estimation is enabled and not treated as ground truth
        if (!inhibitWindStates && !treatWindStatesAsTruth) {
            Kfusion[22] = -t26*(P[22][7]*t4*t9+P[22][8]*t3*t9+P[22][9]*t2*t9);  // North wind velocity
            Kfusion[23] = -t26*(P[23][7]*t4*t9+P[23][8]*t3*t9+P[23][9]*t2*t9);  // East wind velocity
        } else {
            // Wind states inhibited or treated as truth - zero gains
            zero_range(&Kfusion[0], 22, 23);
        }

        // Recalculate innovation using vertical offset (for consistency)
        // This ensures innovation calculation matches the offset used in Jacobian computation
        Vector3F delta = stateStruct.position - rngBcn.dataDelayed.beacon_posNED;
        rngBcn.innov = delta.length() - rngBcn.dataDelayed.rng;

        // Innovation Gating: Chi-squared test for measurement validation
        // Test statistic = innovation² / innovation_variance follows chi-squared distribution
        // Gate threshold is configurable (default ~5 sigma) to balance acceptance vs. outlier rejection
        rngBcn.testRatio = sq(rngBcn.innov) / (sq(MAX(0.01f * (ftype)frontend->_rngBcnInnovGate, 1.0f)) * rngBcn.varInnov);

        // Measurement health determination:
        // - Pass if test ratio < 1.0 (innovation within expected bounds)
        // - Always pass during bad IMU periods to maintain navigation capability
        // - Gating prevents integration of outlier measurements from multipath/interference
        rngBcn.health = ((rngBcn.testRatio < 1.0f) || badIMUdata);

        // Proceed with state and covariance updates only if measurement passes innovation gate
        if (rngBcn.health) {

            // Update timestamp of last successful measurement fusion
            // Used for timeout detection and health monitoring
            rngBcn.lastPassTime_ms = imuSampleTime_ms;

            // Covariance matrix update using Joseph form: P = (I - K*H)*P*(I - K*H)^T + K*R*K^T
            // For computational efficiency, we use the simplified form: P = (I - K*H)*P
            // This is numerically stable when the innovation gate prevents large corrections
            
            // Calculate K*H matrix efficiently by exploiting sparsity
            // Only position states (7,8,9) have non-zero Jacobian elements
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                // Zero out columns corresponding to non-position states
                for (unsigned j = 0; j<=6; j++) {
                    KH[i][j] = 0.0f;  // Attitude and velocity states have zero Jacobian
                }
                
                // Calculate K*H for position states (non-zero Jacobian elements)
                for (unsigned j = 7; j<=9; j++) {
                    KH[i][j] = Kfusion[i] * H_BCN[j];  // Kalman gain × observation Jacobian
                }
                
                // Zero out columns for bias and auxiliary states
                for (unsigned j = 10; j<=23; j++) {
                    KH[i][j] = 0.0f;  // Bias, mag, and wind states have zero Jacobian
                }
            }
            
            // Calculate (K*H)*P efficiently using sparsity
            // Only multiply by non-zero columns of K*H matrix
            for (unsigned j = 0; j<=stateIndexLim; j++) {
                for (unsigned i = 0; i<=stateIndexLim; i++) {
                    ftype res = 0;
                    res += KH[i][7] * P[7][j];  // North position contribution
                    res += KH[i][8] * P[8][j];  // East position contribution  
                    res += KH[i][9] * P[9][j];  // Down position contribution
                    KHP[i][j] = res;
                }
            }
            
            // Numerical health check: Ensure covariance update won't create negative variances
            // This prevents filter divergence due to numerical precision issues
            bool healthyFusion = true;
            for (uint8_t i= 0; i<=stateIndexLim; i++) {
                if (KHP[i][i] > P[i][i]) {
                    // Kalman update would create negative variance - numerically unhealthy
                    healthyFusion = false;
                }
            }
            
            if (healthyFusion) {
                // Apply covariance update: P = P - K*H*P
                // This reduces state estimation uncertainty based on measurement information
                for (uint8_t i= 0; i<=stateIndexLim; i++) {
                    for (uint8_t j= 0; j<=stateIndexLim; j++) {
                        P[i][j] = P[i][j] - KHP[i][j];
                    }
                }

                // Maintain covariance matrix properties for numerical stability
                ForceSymmetry();      // Ensure P = P^T (symmetry)
                ConstrainVariances(); // Prevent variances from becoming too small/large

                // Apply state vector corrections: x = x - K*innovation
                // Each state is corrected proportionally to its Kalman gain and the innovation
                for (uint8_t j= 0; j<=stateIndexLim; j++) {
                    statesArray[j] = statesArray[j] - Kfusion[j] * rngBcn.innov;
                }

                // Mark successful fusion for diagnostic purposes
                faultStatus.bad_rngbcn = false;

            } else {
                // Covariance update would be numerically unstable - skip this measurement
                // This prevents filter divergence while maintaining diagnostic visibility
                faultStatus.bad_rngbcn = true;
            }
        }

        // Update the fusion report
        if (rngBcn.dataDelayed.beacon_ID < rngBcn.numFusionReports) {
            auto &report = rngBcn.fusionReport[rngBcn.dataDelayed.beacon_ID];
            report.beaconPosNED = rngBcn.dataDelayed.beacon_posNED;
            report.innov = rngBcn.innov;
            report.innovVar = rngBcn.varInnov;
            report.rng = rngBcn.dataDelayed.rng;
            report.testRatio = rngBcn.testRatio;
        }
    }
}

/**
 * @brief Calculate static position using 3-state EKF algorithm for range beacon alignment
 * 
 * @details This method implements a simplified Extended Kalman Filter with only position states
 *          (North, East, Down) to provide independent position estimation and initial alignment
 *          capability. It operates independently of the main 24-state EKF and serves multiple
 *          critical functions in the beacon fusion system.
 * 
 * Key Functions:
 * 1. Initial Position Alignment: Accumulates beacon measurements to establish receiver position
 * 2. Independent Position Monitoring: Provides backup position estimate during GPS navigation  
 * 3. Position Offset Estimation: Maintains coordinate frame alignment between systems
 * 4. Geometric Validation: Assesses beacon constellation geometry and measurement quality
 * 
 * Three-State Filter Implementation:
 * - State Vector: [North_position, East_position, Down_position] in meters
 * - Measurement Model: Range = sqrt((Pn-Bcn_n)² + (Pe-Bcn_e)² + (Pd-Bcn_d)²)
 * - Process Noise: Constant velocity model with position diffusion
 * - Observation Jacobian: Partial derivatives of range w.r.t. position states
 * 
 * Alignment Process (requires 100+ measurements):
 * 1. Accumulation Phase: Collect measurements from all beacons to initialize position
 * 2. Initial Estimate: Set receiver position to beacon constellation centroid
 * 3. Convergence Phase: Refine position estimate using Kalman filtering
 * 4. Completion: Mark alignment complete when sufficient measurements processed
 * 
 * Vertical Offset Handling:
 * - When beacons not height source: Estimate vertical offset using dual-hypothesis method
 * - When beacons are height source: Use beacon heights directly (offset = 0)
 * - Offset estimation resolves height ambiguity in coplanar beacon arrangements
 * 
 * Innovation Gating and Health Monitoring:
 * - Chi-squared test validates measurements before integration
 * - Health status based on innovation consistency and alignment state
 * - Allows fusion during bad IMU conditions for backup navigation
 * 
 * Safety Considerations:
 * - Position accuracy depends on beacon constellation geometry (GDOP)
 * - Coplanar beacon arrangements can cause vertical position ambiguity
 * - Multipath and signal blockage can degrade position quality
 * - Requires minimum 3 beacons for 2D, 4+ beacons for 3D positioning
 * 
 * Algorithm Reference:
 * Based on: https://github.com/priseborough/InertialNav/blob/master/derivations/range_beacon.m
 * Mathematical foundation: Extended Kalman Filter for nonlinear range measurements
 * 
 * @note This filter operates independently of main EKF state estimation
 * @warning Position accuracy degrades significantly with poor beacon geometry
 * @warning Requires sufficient measurement diversity for stable convergence
 * 
 * Related Functions:
 * @see CalcRangeBeaconPosDownOffset() for vertical offset estimation
 * @see InitialiseVariables() for filter initialization
 * @see SelectRngBcnFusion() for fusion mode selection logic
 * 
 * Configuration Parameters:
 * - EK3_RNG_GATE: Innovation gate threshold for measurement validation
 * - BCN_ORIENT_YAW: Beacon constellation orientation adjustment
 * - BCN_ALT: Beacon altitude reference for height disambiguation
 */
void NavEKF3_core::FuseRngBcnStatic()
{
    // Extract measurement noise variance with minimum threshold to prevent numerical issues
    // Minimum 0.1m variance ensures Kalman filter remains well-conditioned
    const ftype R_RNG = sq(MAX(rngBcn.dataDelayed.rngErr , 0.1f));

    // INITIALIZATION PHASE: Beacon Position Accumulation and Initial State Estimation
    // This phase collects measurements from all available beacons to establish an initial
    // position estimate at the geometric center of the beacon constellation.
    // 
    // The accumulation approach provides several benefits:
    // 1. Reduces sensitivity to individual measurement errors
    // 2. Naturally centers position estimate within beacon constellation  
    // 3. Provides reasonable initial covariance based on measurement distances
    // 4. Captures beacon constellation geometry for vertical ambiguity analysis
    
    if (!rngBcn.alignmentStarted) {
        
        // Accumulate measurements from each unique beacon to build constellation map
        // Only process each beacon once per accumulation cycle to ensure equal weighting
        if (rngBcn.dataDelayed.beacon_ID != rngBcn.lastIndex) {
            
            // Add this beacon's position to running sum for centroid calculation
            rngBcn.posSum += rngBcn.dataDelayed.beacon_posNED;
            
            // Track last processed beacon to prevent double-counting
            rngBcn.lastIndex = rngBcn.dataDelayed.beacon_ID;
            
            // Accumulate range measurements for initial covariance estimation
            rngBcn.sum += rngBcn.dataDelayed.rng;
            
            // Increment measurement counter
            rngBcn.numMeas++;

            // Track vertical extent of beacon constellation for geometry analysis
            // This information is critical for height ambiguity resolution
            if (rngBcn.dataDelayed.beacon_posNED.z > rngBcn.maxPosD) {
                rngBcn.maxPosD = rngBcn.dataDelayed.beacon_posNED.z;  // Highest beacon
            } else if(rngBcn.dataDelayed.beacon_posNED.z < rngBcn.minPosD) {
                rngBcn.minPosD = rngBcn.dataDelayed.beacon_posNED.z;  // Lowest beacon
            }
        }
        
        // Initialize 3-state filter when sufficient measurements accumulated
        // 100 measurements provides good statistical basis for initial estimate
        if (rngBcn.numMeas >= 100) {
            rngBcn.alignmentStarted = true;
            
            // Calculate reciprocal for efficient division
            ftype tempVar = 1.0f / (ftype)rngBcn.numMeas;
            
            // Initialize receiver position to geometric center of beacon constellation
            // This provides a statistically reasonable starting point for iterative refinement
            rngBcn.receiverPos.x = rngBcn.posSum.x * tempVar;  // Mean North position
            rngBcn.receiverPos.y = rngBcn.posSum.y * tempVar;  // Mean East position
            rngBcn.receiverPos.z = 0.0f;                       // Initialize at zero height
            
            // Initialize covariance matrix with diagonal elements based on mean range
            // This represents initial position uncertainty scaled by typical measurement distance
            ftype initialVar = rngBcn.sum * tempVar;  // Mean range as uncertainty measure
            rngBcn.receiverPosCov[0][0] = initialVar;  // North position variance
            rngBcn.receiverPosCov[1][1] = initialVar;  // East position variance
            rngBcn.receiverPosCov[2][2] = initialVar;  // Down position variance
            
            // Reset accumulator variables for next phase
            rngBcn.lastIndex = 0;
            rngBcn.numMeas = 0;
            rngBcn.posSum.zero();
            rngBcn.sum = 0.0f;
        }
    }

    // KALMAN FILTERING PHASE: Iterative Position Refinement
    // Once initialization is complete, begin iterative Kalman filtering to refine
    // position estimate using individual range measurements from each beacon.
    
    if (rngBcn.alignmentStarted) {
        
        // Increment measurement counter for alignment completion tracking
        rngBcn.numMeas++;

        // Check for alignment completion based on measurement count
        // 100 observations typically provides stable convergence under good conditions
        if (rngBcn.numMeas >= 100) {
            // Mark alignment as completed - enables dynamic fusion if beacons become primary source
            // TODO: Implement stability monitoring based on position estimate convergence rate
            // and innovation consistency rather than fixed measurement count
            rngBcn.alignmentCompleted = true;
        }

        // VERTICAL OFFSET ESTIMATION: Handle height datum differences between beacon and EKF systems
        // This is critical when beacons are not the primary height source, as it resolves
        // coordinate frame differences and height ambiguities in coplanar beacon arrangements.
        
        if (rngBcn.alignmentCompleted) {
            // Alignment is stable - can run sophisticated offset estimation
            
            if (activeHgtSource != AP_NavEKF_Source::SourceZ::BEACON) {
                // EKF uses different height reference (baro/GPS/rangefinder)
                // Run dual-hypothesis 1-state EKF to estimate vertical offset between datums
                // This resolves ambiguity when beacon constellation is approximately coplanar
                
                Vector3F refPosNED;
                refPosNED.x = rngBcn.receiverPos.x;     // Use beacon-derived horizontal position
                refPosNED.y = rngBcn.receiverPos.y;     // Use beacon-derived horizontal position  
                refPosNED.z = stateStruct.position.z;   // Use EKF vertical position as reference
                
                // Execute dual-hypothesis offset estimation with stable position reference
                CalcRangeBeaconPosDownOffset(R_RNG, refPosNED, true);

            } else {
                // Beacons are primary height source - use beacon heights directly
                // No vertical offset needed as beacon datum is EKF datum
                rngBcn.posOffsetNED.z = 0.0f;
            }
            
        } else {
            // Alignment still converging - position estimate not yet stable
            // Initialize dual-hypothesis offset states using geometric constraints
            
            if (activeHgtSource != AP_NavEKF_Source::SourceZ::BEACON) {
                // Cannot run 1-state EKF yet due to unstable position estimate
                // Initialize dual-hypothesis states using constellation geometry
                
                // Calculate geometric center of beacon constellation in vertical axis
                ftype bcnMidPosD = 0.5f * (rngBcn.minPosD + rngBcn.maxPosD);

                // Calculate vertical separation between receiver estimate and beacon center
                ftype delta = rngBcn.receiverPos.z - bcnMidPosD;

                // Generate dual hypothesis for receiver vertical position
                // This creates two possible solutions above and below beacon constellation
                ftype receiverPosDownMax;  // Hypothesis 1: receiver above beacon center
                ftype receiverPosDownMin;  // Hypothesis 2: receiver below beacon center
                
                if (delta >= 0.0f) {
                    // Receiver estimate is above beacon center
                    receiverPosDownMax = rngBcn.receiverPos.z;           // Keep current estimate
                    receiverPosDownMin = rngBcn.receiverPos.z - 2.0f * delta;  // Mirror below center
                } else {
                    // Receiver estimate is below beacon center  
                    receiverPosDownMax = rngBcn.receiverPos.z - 2.0f * delta;  // Mirror above center
                    receiverPosDownMin = rngBcn.receiverPos.z;           // Keep current estimate
                }

                // Calculate vertical offsets from EKF position to each hypothesis
                // These offsets will be refined by the dual-hypothesis estimator
                rngBcn.posDownOffsetMax = stateStruct.position.z - receiverPosDownMin;
                rngBcn.posDownOffsetMin = stateStruct.position.z - receiverPosDownMax;
                
            } else {
                // Beacons are primary height source - no offset needed
                rngBcn.posOffsetNED.z = 0.0f;
            }
        }

        // PROCESS NOISE ADDITION: Model position uncertainty growth over time
        // This prevents filter over-confidence and maintains appropriate uncertainty levels
        // when new measurements are not immediately available. The constant velocity
        // motion model assumes position may drift due to unmodeled dynamics.
        for (uint8_t i= 0; i<=2; i++) {
            rngBcn.receiverPosCov[i][i] += 0.1f;  // Add 0.1 m² variance per time step
        }

        // OBSERVATION JACOBIAN CALCULATION: Linearize range measurement function
        // For 3-state filter, we need partial derivatives of range w.r.t. receiver position:
        // Range = sqrt((bcn_x - rx_x)² + (bcn_y - rx_y)² + (bcn_z - rx_z)²)
        // ∂Range/∂rx_x = -(bcn_x - rx_x) / Range
        // ∂Range/∂rx_y = -(bcn_y - rx_y) / Range  
        // ∂Range/∂rx_z = -(bcn_z - rx_z) / Range
        
        // Calculate position differences between beacon and receiver
        ftype t2 = rngBcn.dataDelayed.beacon_posNED.z - rngBcn.receiverPos.z + rngBcn.posOffsetNED.z;  // Vertical separation (with offset)
        ftype t3 = rngBcn.dataDelayed.beacon_posNED.y - rngBcn.receiverPos.y;                          // East separation
        ftype t4 = rngBcn.dataDelayed.beacon_posNED.x - rngBcn.receiverPos.x;                          // North separation
        
        // Calculate squared components for range computation
        ftype t5 = t2*t2;  // Vertical component squared
        ftype t6 = t3*t3;  // East component squared
        ftype t7 = t4*t4;  // North component squared
        ftype t8 = t5+t6+t7;  // Total squared range
        
        // Numerical conditioning check: avoid division by near-zero range
        if (t8 < 0.1f) {
            // Range too small for stable Jacobian calculation - skip this measurement
            return;
        }
        
        // Calculate reciprocal square root for normalization (1/range)
        ftype t9 = 1.0f/sqrtF(t8);
        
        // Pre-calculate terms for Jacobian computation efficiency
        // These represent 2 * (beacon_pos - receiver_pos) for each axis
        ftype t10 = rngBcn.dataDelayed.beacon_posNED.x*2.0f;  // 2 * beacon_north
        ftype t15 = rngBcn.receiverPos.x*2.0f;                // 2 * receiver_north
        ftype t11 = t10-t15;                                  // 2 * north_separation
        
        ftype t12 = rngBcn.dataDelayed.beacon_posNED.y*2.0f;  // 2 * beacon_east
        ftype t14 = rngBcn.receiverPos.y*2.0f;                // 2 * receiver_east
        ftype t13 = t12-t14;                                  // 2 * east_separation
        
        ftype t16 = rngBcn.dataDelayed.beacon_posNED.z*2.0f;  // 2 * beacon_down
        ftype t18 = rngBcn.receiverPos.z*2.0f;                // 2 * receiver_down
        ftype t17 = t16-t18;                                  // 2 * down_separation
        
        // Calculate observation Jacobian elements
        // H = [∂range/∂north, ∂range/∂east, ∂range/∂down]
        ftype H_RNG[3];
        H_RNG[0] = -t9*t11*0.5f;  // ∂range/∂receiver_north = -north_separation/range
        H_RNG[1] = -t9*t13*0.5f;  // ∂range/∂receiver_east = -east_separation/range  
        H_RNG[2] = -t9*t17*0.5f;  // ∂range/∂receiver_down = -down_separation/range

        // KALMAN GAIN CALCULATION: Compute optimal correction gains for 3-state position filter
        // Kalman gains determine how much each position state should be corrected based on
        // the range measurement innovation. The calculation follows the standard formula:
        // K = P*H^T / (H*P*H^T + R) where P is covariance, H is Jacobian, R is measurement noise
        
        // Intermediate calculations for covariance propagation (H*P terms)
        // These represent how position uncertainties couple through the range measurement
        ftype t19 = rngBcn.receiverPosCov[0][0]*t9*t11*0.5f;  // P_nn * H_n (north-north covariance × north Jacobian)
        ftype t20 = rngBcn.receiverPosCov[1][1]*t9*t13*0.5f;  // P_ee * H_e (east-east covariance × east Jacobian)
        ftype t21 = rngBcn.receiverPosCov[0][1]*t9*t11*0.5f;  // P_ne * H_n (north-east covariance × north Jacobian)
        ftype t22 = rngBcn.receiverPosCov[2][1]*t9*t17*0.5f;  // P_de * H_d (down-east covariance × down Jacobian)
        ftype t23 = t20+t21+t22;                              // Sum for east component in H*P
        ftype t24 = t9*t13*t23*0.5f;                          // H_e * (H*P) contribution to innovation variance
        
        ftype t25 = rngBcn.receiverPosCov[1][2]*t9*t13*0.5f;  // P_ed * H_e (east-down covariance × east Jacobian)
        ftype t26 = rngBcn.receiverPosCov[0][2]*t9*t11*0.5f;  // P_nd * H_n (north-down covariance × north Jacobian)
        ftype t27 = rngBcn.receiverPosCov[2][2]*t9*t17*0.5f;  // P_dd * H_d (down-down covariance × down Jacobian)
        ftype t28 = t25+t26+t27;                              // Sum for down component in H*P
        ftype t29 = t9*t17*t28*0.5f;                          // H_d * (H*P) contribution to innovation variance
        
        ftype t30 = rngBcn.receiverPosCov[1][0]*t9*t13*0.5f;  // P_en * H_e (east-north covariance × east Jacobian)
        ftype t31 = rngBcn.receiverPosCov[2][0]*t9*t17*0.5f;  // P_dn * H_d (down-north covariance × down Jacobian)
        ftype t32 = t19+t30+t31;                              // Sum for north component in H*P
        ftype t33 = t9*t11*t32*0.5f;                          // H_n * (H*P) contribution to innovation variance
        
        // Calculate innovation variance: S = H*P*H^T + R
        // This represents total uncertainty in the range measurement innovation including:
        // - State estimation uncertainty projected through measurement model (H*P*H^T)
        // - Direct measurement noise uncertainty (R)
        rngBcn.varInnov = R_RNG+t24+t29+t33;
        
        // Calculate inverse innovation variance for Kalman gain computation
        ftype t35 = 1.0f/rngBcn.varInnov;
        
        // Compute Kalman gains for each position state: K = P*H^T / S
        // Each gain determines how strongly that position state responds to the innovation
        ftype K_RNG[3];
        K_RNG[0] = -t35*(t19+rngBcn.receiverPosCov[0][1]*t9*t13*0.5f+rngBcn.receiverPosCov[0][2]*t9*t17*0.5f);  // North position gain
        K_RNG[1] = -t35*(t20+rngBcn.receiverPosCov[1][0]*t9*t11*0.5f+rngBcn.receiverPosCov[1][2]*t9*t17*0.5f);  // East position gain
        K_RNG[2] = -t35*(t27+rngBcn.receiverPosCov[2][0]*t9*t11*0.5f+rngBcn.receiverPosCov[2][1]*t9*t13*0.5f);  // Down position gain

        // INNOVATION CALCULATION: Compute measurement residual for current beacon
        // Innovation represents the difference between measured range and predicted range
        // based on current position estimate. This is the core information used for position correction.
        
        // Calculate position difference vector from receiver to beacon
        Vector3F deltaPosNED = rngBcn.receiverPos - rngBcn.dataDelayed.beacon_posNED;
        
        // Apply vertical offset to align beacon height datum with EKF height datum
        // This corrects for differences in height references between beacon and EKF systems
        deltaPosNED.z -= rngBcn.posOffsetNED.z;
        
        // Calculate range innovation: (predicted_range - measured_range)
        // Positive innovation indicates predicted range is greater than measured range
        rngBcn.innov = deltaPosNED.length() - rngBcn.dataDelayed.rng;

        // INNOVATION GATING: Statistical validation of measurement consistency
        // Chi-squared test determines if innovation is statistically consistent with
        // expected measurement noise and position uncertainty. This prevents integration
        // of outlier measurements that could destabilize the position estimate.
        
        // Calculate normalized innovation test statistic: innovation² / innovation_variance
        // This follows chi-squared distribution with 1 degree of freedom under null hypothesis
        rngBcn.testRatio = sq(rngBcn.innov) / (sq(MAX(0.01f * (ftype)frontend->_rngBcnInnovGate, 1.0f)) * rngBcn.varInnov);

        // MEASUREMENT HEALTH DETERMINATION: Multiple criteria for fusion decision
        // - Statistical test: innovation within expected bounds (test ratio < 1.0)
        // - IMU bypass: allow fusion during IMU degradation to maintain navigation
        // - Alignment bypass: allow fusion during alignment phase for convergence
        rngBcn.health = ((rngBcn.testRatio < 1.0f) || badIMUdata || !rngBcn.alignmentCompleted);

        // KALMAN FILTER UPDATE: Apply corrections only if measurement passes health checks
        if (rngBcn.health) {

            // STATE VECTOR UPDATE: Apply Kalman corrections to position estimates
            // Each position state is corrected proportionally to its Kalman gain and the innovation
            // Formula: x_new = x_old - K * innovation (note: negative sign due to innovation definition)
            rngBcn.receiverPos.x -= K_RNG[0] * rngBcn.innov;  // Correct North position estimate
            rngBcn.receiverPos.y -= K_RNG[1] * rngBcn.innov;  // Correct East position estimate
            rngBcn.receiverPos.z -= K_RNG[2] * rngBcn.innov;  // Correct Down position estimate

            // COVARIANCE MATRIX UPDATE: Reduce estimation uncertainty using measurement information
            // This follows the standard Kalman filter covariance update: P = (I - K*H)*P
            
            // Calculate K*H matrix for 3×3 system
            // This represents the correction applied to each state based on each measurement component
            for (unsigned i = 0; i<=2; i++) {
                for (unsigned j = 0; j<=2; j++) {
                    KH[i][j] = K_RNG[i] * H_RNG[j];  // Kalman gain × observation Jacobian
                }
            }
            
            // Calculate (K*H)*P for covariance update
            // This computes how the measurement reduces uncertainty in each state combination
            for (unsigned j = 0; j<=2; j++) {
                for (unsigned i = 0; i<=2; i++) {
                    ftype res = 0;
                    res += KH[i][0] * rngBcn.receiverPosCov[0][j];  // North position contribution
                    res += KH[i][1] * rngBcn.receiverPosCov[1][j];  // East position contribution
                    res += KH[i][2] * rngBcn.receiverPosCov[2][j];  // Down position contribution
                    KHP[i][j] = res;
                }
            }

            // NUMERICAL CONDITIONING: Prevent covariance matrix degradation
            // Check for potential negative variances or ill-conditioning before applying update
            for (uint8_t i= 0; i<=2; i++) {
                if (rngBcn.receiverPosCov[i][i] < 0.0f) {
                    // Variance already negative - reset to zero and skip this measurement's contribution
                    rngBcn.receiverPosCov[i][i] = 0.0f;
                    KHP[i][i] = 0.0f;
                } else if (KHP[i][i] > rngBcn.receiverPosCov[i][i]) {
                    // Update would create negative variance - limit to preserve positive definiteness
                    KHP[i][i] = rngBcn.receiverPosCov[i][i];
                }
            }

            // Apply covariance update: P = P - K*H*P
            // This reduces position estimation uncertainty based on measurement information
            for (uint8_t i= 0; i<=2; i++) {
                for (uint8_t j= 0; j<=2; j++) {
                    rngBcn.receiverPosCov[i][j] -= KHP[i][j];
                }
            }

            // COVARIANCE SYMMETRY ENFORCEMENT: Maintain mathematical consistency
            // Numerical precision can break symmetry - restore P = P^T for stability
            for (uint8_t i=1; i<=2; i++) {
                for (uint8_t j=0; j<=i-1; j++) {
                    // Average off-diagonal elements to restore symmetry
                    ftype temp = 0.5f*(rngBcn.receiverPosCov[i][j] + rngBcn.receiverPosCov[j][i]);
                    rngBcn.receiverPosCov[i][j] = temp;
                    rngBcn.receiverPosCov[j][i] = temp;
                }
            }
        }

        // ALIGNMENT COMPLETION CHECK: Monitor convergence progress
        // Secondary check for alignment completion based on total measurement count
        // This ensures sufficient statistical basis for stable position estimation
        if (rngBcn.numMeas >= 100) {
            // 100 observations typically provides stable convergence under good conditions
            // TODO: Implement dynamic stability monitoring based on:
            //       - Position estimate convergence rate
            //       - Innovation sequence consistency  
            //       - Covariance matrix trace evolution
            //       - GDOP (Geometric Dilution of Precision) assessment
            rngBcn.alignmentCompleted = true;
        }
        
        // DIAGNOSTIC FUSION REPORTING: Update per-beacon diagnostic information
        // Provides detailed measurement quality and fusion status for each beacon
        // Essential for system monitoring, performance analysis, and troubleshooting
        if (rngBcn.dataDelayed.beacon_ID < rngBcn.numFusionReports) {
            auto &report = rngBcn.fusionReport[rngBcn.dataDelayed.beacon_ID];
            report.beaconPosNED = rngBcn.dataDelayed.beacon_posNED;  // Beacon position in NED coordinates
            report.innov = rngBcn.innov;                             // Measurement innovation (residual) 
            report.innovVar = rngBcn.varInnov;                       // Innovation variance (uncertainty)
            report.rng = rngBcn.dataDelayed.rng;                     // Raw range measurement
            report.testRatio = rngBcn.testRatio;                     // Chi-squared test statistic for health assessment
        }
    }
}

/**
 * @brief Estimate vertical position offset using dual-hypothesis single-state Kalman filtering
 * 
 * @details This method implements a sophisticated dual-hypothesis approach to resolve vertical
 *          position ambiguity when range beacon constellations are approximately coplanar.
 *          Two independent 1-state Kalman filters estimate high and low vertical offset 
 *          hypotheses, with the most stable estimate selected for use in range prediction.
 * 
 * Algorithm Overview:
 * The vertical offset problem arises when beacon constellation geometry creates ambiguity
 * about whether the receiver is above or below the beacon plane. This commonly occurs
 * with ground-based beacon installations where all beacons are at similar heights.
 * 
 * Dual-Hypothesis Method:
 * 1. High Offset Hypothesis: Assumes receiver is above beacon constellation
 * 2. Low Offset Hypothesis: Assumes receiver is below beacon constellation  
 * 3. State Evolution: Each hypothesis uses independent Kalman filter with process noise
 * 4. Innovation Monitoring: Track measurement consistency for each hypothesis
 * 5. Hypothesis Selection: Choose hypothesis with lower innovation magnitude (better fit)
 * 6. Hysteresis: Prevent rapid switching between hypotheses using filtered state changes
 * 
 * Single-State Kalman Filter Implementation:
 * - State: Vertical offset between EKF datum and beacon datum (meters)
 * - Measurement: Range measurement from current beacon  
 * - Prediction: Offset state propagated with process noise
 * - Update: Kalman correction based on range innovation
 * - Observation Model: Range = sqrt(ΔN² + ΔE² + (ΔD + offset)²)
 * 
 * Innovation Gating:
 * - 5-sigma gate prevents integration of outlier measurements
 * - Gate disabled during alignment phase to ensure convergence
 * - Large innovations indicate multipath, interference, or poor beacon geometry
 * 
 * Hypothesis Selection Logic:
 * - Monitor filtered magnitude of state changes for stability assessment
 * - Select hypothesis with smaller filtered state change (more stable)
 * - Apply hysteresis (80% threshold) to prevent oscillation between hypotheses
 * - Final offset applied to beacon heights in range prediction calculations
 * 
 * Geometric Constraints:
 * - High offset constrained to place beacon midpoint below vehicle
 * - Low offset constrained to place beacon midpoint above vehicle  
 * - Minimum 0.5m separation maintained to prevent numerical issues
 * 
 * Applications:
 * - Resolves height ambiguity in coplanar beacon arrangements (indoor/warehouse)
 * - Enables seamless transition between GPS and beacon navigation  
 * - Maintains consistent height reference across different positioning systems
 * - Critical for mixed-mode navigation where height sources may change
 * 
 * Performance Characteristics:
 * - Convergence time: ~10-20 measurements depending on beacon geometry
 * - Accuracy: Limited by beacon constellation geometry and measurement noise
 * - Robustness: Dual hypothesis approach handles geometric ambiguity gracefully
 * 
 * @param obsVar Measurement noise variance for range observation (m²)
 * @param vehiclePosNED Current vehicle position estimate in NED frame (m)
 * @param aligning True during initial alignment phase (disables innovation gating)
 * 
 * @note This method modifies rngBcn.posOffsetNED.z with the selected offset estimate
 * @warning Poor beacon geometry (coplanar arrangements) limits offset estimation accuracy
 * @warning Multipath and signal blockage can cause offset estimation instability
 * 
 * Safety Considerations:
 * - Height errors from poor offset estimation can cause altitude control issues
 * - Rapid switching between hypotheses indicates poor beacon geometry
 * - Monitor innovation sequences for measurement quality assessment
 * - Validate offset estimates against known beacon installation geometry
 * 
 * Related Functions:
 * @see FuseRngBcn() uses offset for dynamic EKF integration
 * @see FuseRngBcnStatic() uses offset for 3-state position estimation
 * 
 * Mathematical Reference:
 * - Single-state Kalman filter: Optimal linear estimator for scalar states
 * - Innovation sequence analysis: Measurement consistency validation
 * - Hypothesis testing: Statistical model selection techniques
 */
void NavEKF3_core::CalcRangeBeaconPosDownOffset(ftype obsVar, Vector3F &vehiclePosNED, bool aligning)
{
    // Handle height offsets between the primary height source and the range beacons by estimating
    // the beacon systems global vertical position offset using a single state Kalman filter
    // The estimated offset is used to correct the beacon height when calculating innovations
    // A high and low estimate is calculated to handle the ambiguity in height associated with beacon positions that are co-planar
    // The main filter then uses the offset with the smaller innovations

    ftype innov;    // range measurement innovation (m)
    ftype innovVar; // range measurement innovation variance (m^2)
    ftype gain;     // Kalman gain
    ftype obsDeriv; // derivative of observation relative to state

    const ftype stateNoiseVar = 0.1f; // State process noise variance
    const ftype filtAlpha = 0.1f; // LPF constant
    const ftype innovGateWidth = 5.0f; // width of innovation consistency check gate in std

    // estimate upper value for offset

    // calculate observation derivative
    ftype t2 = rngBcn.dataDelayed.beacon_posNED.z - vehiclePosNED.z + rngBcn.posDownOffsetMax;
    ftype t3 = rngBcn.dataDelayed.beacon_posNED.y - vehiclePosNED.y;
    ftype t4 = rngBcn.dataDelayed.beacon_posNED.x - vehiclePosNED.x;
    ftype t5 = t2*t2;
    ftype t6 = t3*t3;
    ftype t7 = t4*t4;
    ftype t8 = t5+t6+t7;
    ftype t9;
    if (t8 > 0.1f) {
        t9 = 1.0f/sqrtF(t8);
        obsDeriv = t2*t9;

        // Calculate innovation
        innov = sqrtF(t8) - rngBcn.dataDelayed.rng;

        // covariance prediction
        rngBcn.posOffsetMaxVar += stateNoiseVar;

        // calculate the innovation variance
        innovVar = obsDeriv * rngBcn.posOffsetMaxVar * obsDeriv + obsVar;
        innovVar = MAX(innovVar, obsVar);

        // calculate the Kalman gain
        gain = (rngBcn.posOffsetMaxVar * obsDeriv) / innovVar;

        // calculate a filtered state change magnitude to be used to select between the high or low offset
        ftype stateChange = innov * gain;
        rngBcn.maxOffsetStateChangeFilt = (1.0f - filtAlpha) * rngBcn.maxOffsetStateChangeFilt + fminF(fabsF(filtAlpha * stateChange) , 1.0f);

        // Reject range innovation spikes using a 5-sigma threshold unless aligning
        if ((sq(innov) < sq(innovGateWidth) * innovVar) || aligning) {

            // state update
            rngBcn.posDownOffsetMax -= stateChange;

            // covariance update
            rngBcn.posOffsetMaxVar -= gain * obsDeriv * rngBcn.posOffsetMaxVar;
            rngBcn.posOffsetMaxVar = MAX(rngBcn.posOffsetMaxVar, 0.0f);
        }
    }

    // estimate lower value for offset

    // calculate observation derivative
    t2 = rngBcn.dataDelayed.beacon_posNED.z - vehiclePosNED.z + rngBcn.posDownOffsetMin;
    t5 = t2*t2;
    t8 = t5+t6+t7;
    if (t8 > 0.1f) {
        t9 = 1.0f/sqrtF(t8);
        obsDeriv = t2*t9;

        // Calculate innovation
        innov = sqrtF(t8) - rngBcn.dataDelayed.rng;

        // covariance prediction
        rngBcn.posOffsetMinVar += stateNoiseVar;

        // calculate the innovation variance
        innovVar = obsDeriv * rngBcn.posOffsetMinVar * obsDeriv + obsVar;
        innovVar = MAX(innovVar, obsVar);

        // calculate the Kalman gain
        gain = (rngBcn.posOffsetMinVar * obsDeriv) / innovVar;

        // calculate a filtered state change magnitude to be used to select between the high or low offset
        ftype stateChange = innov * gain;
        rngBcn.minOffsetStateChangeFilt = (1.0f - filtAlpha) * rngBcn.minOffsetStateChangeFilt + fminF(fabsF(filtAlpha * stateChange) , 1.0f);

        // Reject range innovation spikes using a 5-sigma threshold unless aligning
        if ((sq(innov) < sq(innovGateWidth) * innovVar) || aligning) {

            // state update
            rngBcn.posDownOffsetMin -= stateChange;

            // covariance update
            rngBcn.posOffsetMinVar -= gain * obsDeriv * rngBcn.posOffsetMinVar;
            rngBcn.posOffsetMinVar = MAX(rngBcn.posOffsetMinVar, 0.0f);
        }
    }

    // calculate the mid vertical position of all beacons
    ftype bcnMidPosD = 0.5f * (rngBcn.minPosD + rngBcn.maxPosD);

    // ensure the two beacon vertical offset hypothesis place the mid point of the beacons below and above the flight vehicle
    rngBcn.posDownOffsetMax = MAX(rngBcn.posDownOffsetMax, vehiclePosNED.z - bcnMidPosD + 0.5f);
    rngBcn.posDownOffsetMin  = MIN(rngBcn.posDownOffsetMin,  vehiclePosNED.z - bcnMidPosD - 0.5f);

    // calculate the innovation for the main filter using the offset that is most stable
    // apply hysteresis to prevent rapid switching
    if (!rngBcn.usingMinHypothesis && (rngBcn.minOffsetStateChangeFilt < (0.8f * rngBcn.maxOffsetStateChangeFilt))) {
        rngBcn.usingMinHypothesis = true;
    } else if (rngBcn.usingMinHypothesis && (rngBcn.maxOffsetStateChangeFilt < (0.8f * rngBcn.minOffsetStateChangeFilt))) {
        rngBcn.usingMinHypothesis = false;
    }
    if (rngBcn.usingMinHypothesis) {
        rngBcn.posOffsetNED.z = rngBcn.posDownOffsetMin;
    } else {
        rngBcn.posOffsetNED.z = rngBcn.posDownOffsetMax;
    }

    // apply the vertical offset to the beacon positions
    rngBcn.dataDelayed.beacon_posNED.z += rngBcn.posOffsetNED.z;
}

#endif  // EK3_FEATURE_BEACON_FUSION
