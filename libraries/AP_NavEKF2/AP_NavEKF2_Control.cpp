/**
 * @file AP_NavEKF2_Control.cpp
 * @brief Extended Kalman Filter Control Logic and State Management
 *
 * @details This module implements the core control logic for the ArduPilot EKF2
 *          state estimation system. It manages filter mode transitions, sensor
 *          selection, health monitoring, and failure recovery mechanisms that
 *          ensure robust navigation state estimation across diverse vehicle types.
 *
 *          The EKF2 control system operates as a state machine with multiple modes:
 *          - AID_NONE: No absolute position reference (gyro/accel only)
 *          - AID_RELATIVE: Relative positioning using optical flow
 *          - AID_ABSOLUTE: Absolute positioning using GPS/rangefinder/external nav
 *
 *          Key safety features include:
 *          - Automatic sensor failover and redundancy management
 *          - Continuous health monitoring and diagnostic reporting
 *          - Graceful degradation during sensor failures
 *          - Real-time performance monitoring and load balancing
 *
 * @author ArduPilot Development Team
 * @version EKF2 - 24 state implementation
 * @note This code is safety-critical and requires comprehensive testing
 * @warning Modifications to control logic may affect vehicle stability
 */

#include "AP_NavEKF2_core.h"

#include <GCS_MAVLink/GCS.h>
#include <AP_DAL/AP_DAL.h>

#include "AP_NavEKF2.h"

/**
 * @brief Main EKF control loop managing filter mode transitions and state updates
 *
 * @details This function orchestrates the primary control logic executed at each
 *          EKF update cycle (typically 10-50Hz). It manages the overall filter
 *          state machine, coordinates sensor input processing, and ensures proper
 *          mode transitions based on sensor availability and vehicle state.
 *
 *          The control sequence follows this execution order:
 *          1. Monitor vehicle arming status changes
 *          2. Detect flight state (ground/air) for mode-specific logic
 *          3. Configure wind and magnetic field learning modes
 *          4. Validate attitude alignment during bootstrap phase
 *          5. Set appropriate aiding mode based on sensor availability
 *
 * @note Called from the main EKF prediction loop at configured update rate
 * @warning This function must maintain deterministic execution time for real-time performance
 * 
 * @see setAidingMode() For aiding mode state machine implementation
 * @see detectFlight() For flight detection algorithm details
 * @see checkAttitudeAlignmentStatus() For alignment validation logic
 */
void NavEKF2_core::controlFilterModes()
{
    // **Phase 1: Vehicle Arming State Monitoring**
    // Track arming transitions to trigger filter initialization and reset procedures
    prevMotorsArmed = motorsArmed;
    motorsArmed = dal.get_armed();
    if (motorsArmed && !prevMotorsArmed) {
        // Record arming timestamp for timeout calculations and health monitoring
        // This timestamp is used for:
        // - Sensor fusion startup delays (prevent premature failure detection)
        // - Attitude alignment validation timeouts
        // - Ground effect mitigation timing
        timeAtArming_ms = imuSampleTime_ms;
    }

    // **Phase 2: Flight State Detection**
    // Determine current flight phase for mode-specific algorithm behavior
    // Flight detection affects:
    // - Wind state learning (disabled on ground)
    // - Magnetic field calibration permissions
    // - Sensor noise models and thresholds
    detectFlight();

    // **Phase 3: Sensor Learning Configuration**
    // Configure which states can be learned based on flight conditions
    // This optimizes computational load by disabling unnecessary state estimation
    // and sets appropriate variance limits for state vector indexing
    setWindMagStateLearningMode();

    // **Phase 4: Bootstrap Alignment Validation**
    // Monitor attitude alignment convergence during filter initialization
    // This is critical for ensuring stable navigation before enabling position aiding
    checkAttitudeAlignmentStatus();

    // **Phase 5: Navigation Aiding Mode Selection**
    // Determine the primary navigation reference source based on:
    // - Sensor availability and health status
    // - Filter convergence state (alignment completion)
    // - User configuration parameters
    // - Environmental conditions and safety constraints
    setAidingMode();
}

/**
 * @brief Determine effective magnetic calibration mode for this EKF core instance
 *
 * @details This function resolves the magnetic field calibration strategy for the
 *          current EKF core, considering both global configuration and core-specific
 *          overrides. The magnetic calibration mode controls how the EKF estimates
 *          and learns earth and body magnetic field parameters.
 *
 *          Calibration modes:
 *          - 0: Learn when flying (full 3D magnetic field estimation)
 *          - 1: Learn when maneuvering (enhanced calibration during turns)
 *          - 2: Never learn (use simple magnetic heading, no field learning)
 *          - 3: Learn after initial yaw/mag reset (calibration after convergence)
 *          - 4: Always learn (continuous calibration - use with caution)
 *
 * @return uint8_t Effective magnetic calibration mode (0-4)
 *
 * @note The _magMask parameter allows forcing simple heading fusion for specific
 *       cores when running multiple EKF instances with different magnetic strategies
 * @warning Simple heading mode (2) disables magnetic field learning and may reduce
 *          heading accuracy in areas with magnetic anomalies
 *
 * @see setWindMagStateLearningMode() For implementation of calibration mode logic
 * @see frontend->_magCal Global magnetic calibration configuration parameter
 * @see frontend->_magMask Core-specific magnetic calibration override mask
 */
uint8_t NavEKF2_core::effective_magCal(void) const
{
    // Apply core-specific override: force simple magnetic heading fusion
    // for cores specified in the _magMask bitmask parameter
    if (frontend->_magMask & core_index) {
        return 2;  // Never learn magnetic field parameters - use simple heading
    } else {
        return frontend->_magCal;  // Use global magnetic calibration setting
    }
}

/**
 * @brief Configure wind and magnetic field state learning based on flight conditions
 *
 * @details This function implements the adaptive state learning algorithm that determines
 *          when the EKF should estimate wind velocity and magnetic field parameters.
 *          The learning modes are dynamically adjusted based on vehicle state, sensor
 *          availability, and flight conditions to optimize estimation accuracy while
 *          minimizing computational load.
 *
 *          Wind State Learning Logic:
 *          - Enabled when: vehicle has airspeed sensor OR assumes zero sideslip
 *          - Disabled when: on ground, no position aiding, insufficient sensors
 *          - Initial conditions: set to reciprocal of heading (launch into wind assumption)
 *
 *          Magnetic Field Learning Logic:
 *          - Mode 0: Learn when flying (standard airborne calibration)
 *          - Mode 1: Learn when maneuvering (turn-based calibration)
 *          - Mode 2: Never learn (use pre-set declination)
 *          - Mode 3: Learn after initial convergence (post-bootstrap calibration)
 *          - Mode 4: Always learn (continuous calibration)
 *
 *          State Vector Optimization:
 *          - Adjusts stateIndexLim to reduce computational overhead
 *          - Skips covariance operations for unused states
 *          - Maintains memory efficiency on resource-constrained platforms
 *
 * @note This function is called every control cycle to adapt to changing conditions
 * @warning Wind learning requires either airspeed sensor or zero sideslip assumption
 * @warning Magnetic learning is inhibited when compass is not used or on ground
 *
 * @see effective_magCal() For magnetic calibration mode determination
 * @see useAirspeed() For airspeed sensor availability check
 * @see assume_zero_sideslip() For zero sideslip flight model check
 * @see use_compass() For compass availability and health validation
 */
void NavEKF2_core::setWindMagStateLearningMode()
{
    // **WIND STATE LEARNING CONTROL**
    // Determine conditions that inhibit wind state estimation:
    // 1. No airspeed sensor AND vehicle doesn't assume zero sideslip (e.g., multirotor)
    // 2. Vehicle is on ground (no relative wind measurement)
    // 3. No position aiding available (AID_NONE mode - insufficient navigation reference)
    bool setWindInhibit = (!useAirspeed() && !assume_zero_sideslip()) || onGround || (PV_AidingMode == AID_NONE);
    
    if (!inhibitWindStates && setWindInhibit) {
        // **DISABLE WIND LEARNING**
        // Transition from enabled to disabled wind state estimation
        // States 22-23 (wind_vel.x, wind_vel.y) will be excluded from updates
        inhibitWindStates = true;
        
    } else if (inhibitWindStates && !setWindInhibit) {
        // **ENABLE WIND LEARNING**
        // Transition from disabled to enabled wind state estimation
        inhibitWindStates = false;
        
        // Initialize wind states and covariance based on available sensor data
        if (yawAlignComplete && useAirspeed()) {
            // **AIRSPEED-BASED WIND INITIALIZATION**
            // Use "launch into wind" assumption: initial wind opposite to vehicle velocity
            // This heuristic works well for conventional takeoffs where aircraft launch upwind
            
            Vector3F tempEuler;
            stateStruct.quat.to_euler(tempEuler.x, tempEuler.y, tempEuler.z);
            
            // Calculate initial wind estimate:
            // Wind speed = ground speed - airspeed (simplified for headwind case)
            ftype windSpeed = sqrtF(sq(stateStruct.velocity.x) + sq(stateStruct.velocity.y)) - tasDataDelayed.tas;
            
            // Set wind vector opposite to vehicle heading (launch into wind assumption)
            stateStruct.wind_vel.x = windSpeed * cosF(tempEuler.z);
            stateStruct.wind_vel.y = windSpeed * sinF(tempEuler.z);

            // **AIRSPEED-BASED WIND VARIANCE INITIALIZATION**
            // Set wind state variances based on airspeed sensor noise characteristics
            // Accounts for both sensor noise and air density correction uncertainty
            for (uint8_t index = 22; index <= 23; index++) {
                P[index][index] = sq(constrain_ftype(frontend->_easNoise, 0.5f, 5.0f) * 
                                   constrain_ftype(dal.get_EAS2TAS(), 0.9f, 10.0f));
            }
        } else {
            // **DEFAULT WIND VARIANCE INITIALIZATION**
            // No airspeed or heading available - use typical wind speed uncertainty
            // 5 m/s represents reasonable wind speed uncertainty for most environments
            for (uint8_t index = 22; index <= 23; index++) {
                P[index][index] = sq(5.0f);  // 5 m/s wind speed uncertainty
            }
        }
    }

    // **VEHICLE MANEUVERING DETECTION**
    // Monitor horizontal acceleration magnitude to detect dynamic flight conditions
    // Maneuvering detection affects magnetic field learning permissions and sensor fusion behavior
    // Threshold of 0.5 m/s² balances sensitivity with noise rejection
    if (accNavMagHoriz > 0.5f) {
        manoeuvring = true;   // Vehicle is in dynamic flight (turning, accelerating)
    } else {
        manoeuvring = false;  // Vehicle in steady flight or hover
    }

    // **MAGNETIC FIELD LEARNING PERMISSION LOGIC**
    // Evaluate user-configured magnetic calibration mode and current flight conditions
    uint8_t magCal = effective_magCal();
    bool magCalRequested =
            ((magCal == 0) && inFlight) ||                                      // Mode 0: Learn when flying (standard airborne cal)
            ((magCal == 1) && manoeuvring) ||                                   // Mode 1: Learn when maneuvering (turn-based cal)
            ((magCal == 3) && finalInflightYawInit && finalInflightMagInit) ||  // Mode 3: Learn after initial convergence
            (magCal == 4);                                                      // Mode 4: Always learn (continuous cal)

    // **MAGNETIC FIELD LEARNING DENIAL CONDITIONS**
    // Safety checks that override learning requests to prevent incorrect calibration:
    // 1. Compass not available or failed (no compass data to calibrate against)
    // 2. User explicitly disabled learning (magCal == 2)
    // 3. Vehicle on ground (unless continuous learning mode 4 is explicitly set)
    bool magCalDenied = !use_compass() || (magCal == 2) || (onGround && magCal != 4);

    // **MAGNETIC FIELD STATE INHIBITION LOGIC**
    // Final decision on magnetic field learning based on request and denial conditions
    bool setMagInhibit = !magCalRequested || magCalDenied;
    
    if (!inhibitMagStates && setMagInhibit) {
        // **DISABLE MAGNETIC FIELD LEARNING**
        // Transition from enabled to disabled magnetic field state estimation
        // States 16-21 (earth_magfield, body_magfield) excluded from updates
        inhibitMagStates = true;
        // Note: Variances will be reset in CovariancePrediction to prevent stale values
        
    } else if (inhibitMagStates && !setMagInhibit) {
        // **ENABLE MAGNETIC FIELD LEARNING**
        // Transition from disabled to enabled magnetic field state estimation
        inhibitMagStates = false;
        
        if (magFieldLearned) {
            // **RESTORE PREVIOUSLY LEARNED MAGNETIC FIELD VARIANCES**
            // If magnetic field has been successfully learned before, restore the
            // converged variance values to maintain estimation accuracy
            P[16][16] = earthMagFieldVar.x;  // Earth field North variance
            P[17][17] = earthMagFieldVar.y;  // Earth field East variance
            P[18][18] = earthMagFieldVar.z;  // Earth field Down variance
            P[19][19] = bodyMagFieldVar.x;   // Body field X variance
            P[20][20] = bodyMagFieldVar.y;   // Body field Y variance
            P[21][21] = bodyMagFieldVar.z;   // Body field Z variance
        } else {
            // **INITIALIZE MAGNETIC FIELD VARIANCES FOR FIRST LEARNING**
            // Set initial variances based on magnetometer measurement noise
            // This represents uncertainty before any magnetic field learning occurs
            for (uint8_t index = 16; index <= 21; index++) {
                P[index][index] = sq(frontend->_magNoise);
            }

            // **INITIALIZE EARTH MAGNETIC FIELD USING DECLINATION**
            // Set initial earth magnetic field states using published magnetic declination
            // This provides a reasonable starting point for magnetic field learning
            // and aligns the initial estimate with known magnetic field characteristics
            alignMagStateDeclination();
        }
        
        // **REQUEST MAGNETIC FIELD AND YAW RESET**
        // Trigger a reset sequence when:
        // 1. Magnetic field learning has never been completed (first initialization)
        // 2. In-flight and final magnetic initialization hasn't been completed yet
        if (!magStateInitComplete || (!finalInflightMagInit && inFlight)) {
            magYawResetRequest = true;  // Request yaw and magnetic field reset
        }
    }

    // **IN-FLIGHT INITIALIZATION FLAG MANAGEMENT**
    // Reset in-flight initialization flags when vehicle returns to ground
    // This ensures fresh calibration for each flight and prevents using
    // potentially stale magnetic field estimates from previous flights
    if (onGround) {
        finalInflightYawInit = false;  // Clear yaw initialization completion flag
        finalInflightMagInit = false;  // Clear magnetic field initialization completion flag
    }

    // **STATE VECTOR OPTIMIZATION**
    // Dynamically adjust the state vector indexing limits to optimize computational
    // efficiency by excluding unused states from covariance predictions and updates
    // This provides significant performance benefits on resource-constrained platforms
    
    if (inhibitMagStates && inhibitWindStates) {
        // **MINIMAL STATE VECTOR (16 states)**
        // Only attitude, velocity, position, gyro biases, gyro scale, and accel bias
        // States 0-15: [ang_err(3), velocity(3), position(3), gyro_bias(3), gyro_scale(3), accel_zbias(1)]
        stateIndexLim = 15;
        
    } else if (inhibitWindStates) {
        // **NO WIND STATES (22 states)**
        // Includes magnetic field states but excludes wind velocity
        // States 0-21: [basic(16), earth_magfield(3), body_magfield(3)]
        stateIndexLim = 21;
        
    } else {
        // **FULL STATE VECTOR (24 states)**
        // All states including wind velocity estimation
        // States 0-23: [basic(16), magnetic(6), wind_vel(2)]
        stateIndexLim = 23;
    }
}

/**
 * @brief EKF aiding mode state machine - manages navigation reference source selection
 *
 * @details This function implements the core EKF mode state machine that determines
 *          the primary navigation reference source based on sensor availability,
 *          filter convergence state, and user configuration. The three main modes are:
 *
 *          **AID_NONE (No Aiding Mode):**
 *          - Uses only IMU data with synthetic position/velocity constraints
 *          - Entered when no absolute or relative position reference is available
 *          - Attitude estimation only, position drift is unbounded
 *          - Safe mode for sensor failures but requires manual control
 *
 *          **AID_RELATIVE (Relative Position Mode):**
 *          - Uses optical flow for relative position estimation
 *          - Provides stable hover capability without absolute position reference
 *          - Limited operational range due to optical flow sensor constraints
 *          - Automatic transition to AID_ABSOLUTE when GPS becomes available
 *
 *          **AID_ABSOLUTE (Absolute Position Mode):**
 *          - Uses GPS, range beacons, or external navigation for absolute positioning
 *          - Full autonomous navigation capability with global position reference
 *          - Monitors sensor health and automatically degrades on failures
 *          - Primary mode for autonomous missions and waypoint navigation
 *
 * @note This function manages critical safety transitions and must maintain vehicle
 *       controllability during all mode changes
 * @warning Mode transitions reset position and velocity estimates - ensure smooth
 *          handover to prevent control discontinuities
 *
 * @see controlFilterModes() For the main control loop that calls this function
 * @see readyToUseGPS() For GPS availability and health validation
 * @see readyToUseRangeBeacon() For range beacon system validation
 * @see readyToUseExtNav() For external navigation system validation
 */
void NavEKF2_core::setAidingMode()
{
    // Store previous aiding mode to detect transitions and trigger reset procedures
    PV_AidingModePrev = PV_AidingMode;

    // **AIDING MODE STATE MACHINE**
    // Evaluate current mode and determine if conditions permit transitioning to a higher mode
    switch (PV_AidingMode) {
    case AID_NONE: {
        // **NO AIDING MODE - BOOTSTRAP AND SENSOR WAITING STATE**
        // In this mode, the EKF operates using only IMU data with synthetic position constraints
        // This is the initial state after startup and fallback state during sensor failures
        
        // **FILTER STABILITY PREREQUISITES**
        // Before enabling any position aiding, ensure fundamental filter convergence:
        // 1. Tilt alignment complete (horizon reference established)
        // 2. Yaw alignment complete (heading reference established) 
        // 3. Gyroscope bias estimates stable (removes drift from rate integration)
        bool filterIsStable = tiltAlignComplete && yawAlignComplete && checkGyroCalStatus();
        
        // **ABSOLUTE POSITIONING SENSOR AVAILABILITY**
        // Check for sensors that provide global position reference
        // GPS aiding is preferred due to its global accuracy and long-term stability
        bool canUseGPS = ((frontend->_fusionModeGPS) != 3 && readyToUseGPS() && filterIsStable);
        bool canUseRangeBeacon = readyToUseRangeBeacon() && filterIsStable;
        bool canUseExtNav = readyToUseExtNav();  // External nav doesn't require filter stability (assumed pre-aligned)
        
        // **MODE TRANSITION PRIORITY LOGIC**
        if (canUseGPS || canUseRangeBeacon || canUseExtNav) {
            // **TRANSITION TO ABSOLUTE POSITIONING**
            // Absolute positioning provides the highest navigation accuracy
            // Priority: GPS > Range Beacons > External Navigation
            PV_AidingMode = AID_ABSOLUTE;
            
        } else if (optFlowDataPresent() && (frontend->_flowUse == FLOW_USE_NAV) && filterIsStable) {
            // **TRANSITION TO RELATIVE POSITIONING**
            // Use optical flow when absolute positioning unavailable but filter is stable
            // Provides position hold capability without global reference
            PV_AidingMode = AID_RELATIVE;
        }
        // If no sensors available, remain in AID_NONE mode
        }
        break;

    case AID_RELATIVE: {
        // **RELATIVE POSITIONING MODE - OPTICAL FLOW NAVIGATION**
        // This mode uses optical flow sensors to maintain relative position without absolute reference
        // Suitable for indoor flight, GPS-denied environments, or as backup to absolute positioning
        
        // **OPTICAL FLOW HEALTH MONITORING**
        // Monitor both sensor data availability and fusion algorithm performance
        
        // Check if optical flow sensor data is still being received
        // 5-second timeout allows for temporary sensor interruptions
        bool flowSensorTimeout = ((imuSampleTime_ms - flowValidMeaTime_ms) > 5000);
        
        // Check if flow fusion algorithm is successfully processing measurements
        // This can fail due to poor lighting, excessive altitude, or high velocity
        bool flowFusionTimeout = ((imuSampleTime_ms - prevFlowFuseTime_ms) > 5000);
        
        // **MODE TRANSITION LOGIC**
        if ((frontend->_fusionModeGPS) != 3 && readyToUseGPS()) {
            // **UPGRADE TO ABSOLUTE POSITIONING**
            // GPS becomes available - transition to higher accuracy mode
            // GPS provides superior long-term accuracy compared to optical flow
            PV_AidingMode = AID_ABSOLUTE;
            
        } else if (flowSensorTimeout || flowFusionTimeout) {
            // **DEGRADE TO NO AIDING**
            // Optical flow system has failed - fall back to inertial-only navigation
            // This prevents continued use of stale or invalid flow data
            PV_AidingMode = AID_NONE;
        }
        // Otherwise remain in relative positioning mode
        }
        break;

    case AID_ABSOLUTE: {
        // **ABSOLUTE POSITIONING MODE - COMPREHENSIVE SENSOR MONITORING**
        // This mode uses GPS, range beacons, or external navigation for absolute positioning
        // Requires continuous monitoring of all aiding sensors to detect failures and maintain accuracy
        
        // **FAILURE DETECTION TIMEOUT CONFIGURATION**
        // Calculate the most restrictive timeout to ensure early failure detection
        // Uses the minimum of tilt drift, position retry timeouts to maintain safety margins
        uint16_t minTestTime_ms = MIN(frontend->tiltDriftTimeMax_ms, 
                                     MIN(frontend->posRetryTimeNoVel_ms, frontend->posRetryTimeUseVel_ms));

        // **SENSOR USAGE MONITORING**
        // Track which aiding sensors are actively contributing to the navigation solution
        // This enables differentiated failure detection and graceful degradation
        
        // Optical flow usage (relative positioning backup)
        bool optFlowUsed = (imuSampleTime_ms - prevFlowFuseTime_ms <= minTestTime_ms);

        // Airspeed sensor usage (attitude constraint for fixed-wing)
        bool airSpdUsed = (imuSampleTime_ms - lastTasPassTime_ms <= minTestTime_ms);

        // Range beacon usage (alternative absolute positioning)
        bool rngBcnUsed = (imuSampleTime_ms - lastRngBcnPassTime_ms <= minTestTime_ms);

        // GPS positioning and velocity usage (primary absolute reference)
        bool posUsed = (imuSampleTime_ms - lastPosPassTime_ms <= minTestTime_ms);
        bool gpsVelUsed = (imuSampleTime_ms - lastVelPassTime_ms <= minTestTime_ms);

        // External navigation usage (vision/mocap systems)
        bool extNavUsed = (imuSampleTime_ms - lastExtNavPassTime_ms <= minTestTime_ms);

        // **CONSTRAINT AVAILABILITY ANALYSIS**
        // Determine which fundamental navigation constraints are available
        // This drives the failure detection logic and mode transition decisions
        
        // Attitude drift constraint (prevents attitude divergence)
        // Any positioning sensor can constrain attitude through velocity coupling
        bool attAiding = posUsed || gpsVelUsed || optFlowUsed || airSpdUsed || rngBcnUsed || extNavUsed;

        // Velocity drift constraint (prevents velocity integration errors)
        // Requires direct velocity measurement or flow-derived velocity
        bool velAiding = gpsVelUsed || airSpdUsed || optFlowUsed;

        // Position drift constraint (prevents position integration errors)  
        // Requires absolute position reference (GPS, beacons, external nav)
        bool posAiding = posUsed || rngBcnUsed || extNavUsed;

        // **CRITICAL ATTITUDE AIDING LOSS DETECTION**
        // Attitude constraints prevent tilt angle divergence that could lead to navigation failure
        // Loss of attitude aiding is critical for vehicle safety and must trigger immediate action
        bool attAidLossCritical = false;
        if (!attAiding) {
            // **COMPREHENSIVE ATTITUDE SENSOR TIMEOUT CHECK**
            // Verify that ALL potential attitude-constraining sensors have exceeded timeout
            // This prevents false alarms when one sensor fails but others remain available
            attAidLossCritical = (imuSampleTime_ms - prevFlowFuseTime_ms > frontend->tiltDriftTimeMax_ms) &&
                                (imuSampleTime_ms - lastTasPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                                (imuSampleTime_ms - lastRngBcnPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                                (imuSampleTime_ms - lastPosPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                                (imuSampleTime_ms - lastExtNavPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                                (imuSampleTime_ms - lastVelPassTime_ms > frontend->tiltDriftTimeMax_ms);
        }

        // **CRITICAL POSITION AIDING LOSS DETECTION**
        // Position constraints prevent unbounded drift in horizontal position
        // The timeout strategy varies based on velocity aiding availability
        bool posAidLossCritical = false;
        if (!posAiding) {
            // **ADAPTIVE TIMEOUT BASED ON VELOCITY AIDING**
            // Velocity aiding allows longer position timeouts due to improved short-term accuracy
            uint16_t maxLossTime_ms;
            if (!velAiding) {
                // **NO VELOCITY AIDING**: Shorter timeout due to rapid position drift
                maxLossTime_ms = frontend->posRetryTimeNoVel_ms;  // Typically 7-10 seconds
            } else {
                // **VELOCITY AIDING AVAILABLE**: Longer timeout allows for GPS handover
                maxLossTime_ms = frontend->posRetryTimeUseVel_ms;  // Typically 15-30 seconds
            }
            
            // **ABSOLUTE POSITION SOURCE TIMEOUT VERIFICATION**
            // Check all absolute positioning sources have exceeded the calculated timeout
            posAidLossCritical = (imuSampleTime_ms - lastRngBcnPassTime_ms > maxLossTime_ms) &&
                                (imuSampleTime_ms - lastExtNavPassTime_ms > maxLossTime_ms) &&
                                (imuSampleTime_ms - lastPosPassTime_ms > maxLossTime_ms);
        }

        // **CRITICAL FAILURE RESPONSE LOGIC**
        // Implement hierarchical failure response based on the severity and type of sensor loss
        
        if (attAidLossCritical) {
            // **ATTITUDE AIDING LOSS - MOST CRITICAL FAILURE**
            // Loss of attitude constraints can lead to rapid navigation divergence
            // Immediate transition to AID_NONE with complete sensor isolation
            PV_AidingMode = AID_NONE;
            
            // **COMPREHENSIVE SENSOR TIMEOUT FLAGS**
            // Mark all position and velocity sources as failed to prevent false recovery
            posTimeout = true;          // GPS position unusable
            velTimeout = true;          // GPS velocity unusable  
            rngBcnTimeout = true;       // Range beacons unusable
            tasTimeout = true;          // True airspeed unusable
            gpsNotAvailable = true;     // Complete GPS system failure
            
        } else if (posAidLossCritical) {
            // **POSITION AIDING LOSS - SECONDARY CRITICAL FAILURE**
            // Position reference lost but attitude constraints may still be available
            
            // **OPTICAL FLOW AVAILABILITY CHECK**
            // If optical flow is available and range finder is working, consider relative mode
            // This provides limited position hold capability as a backup
            if ((frontend->_flowUse == FLOW_USE_NAV) && optFlowDataPresent() && 
                (imuSampleTime_ms - rngValidMeaTime_ms < 500)) {
                // Optical flow + rangefinder available - could transition to AID_RELATIVE
                // However, currently transitions to AID_NONE for safety (conservative approach)
                PV_AidingMode = AID_NONE;
            }
            
            // **POSITION SOURCE TIMEOUT DECLARATION**
            // Mark position-related sensors as failed while preserving attitude constraints
            posTimeout = true;          // GPS position unusable
            velTimeout = true;          // GPS velocity unusable
            rngBcnTimeout = true;       // Range beacons unusable
            gpsNotAvailable = true;     // GPS system unavailable
            // Note: tasTimeout not set - airspeed may still provide attitude constraint
        }
        break;
    }
    }

    // **MODE TRANSITION DETECTION AND HANDLING**
    // Execute transition procedures when aiding mode changes to ensure smooth handover
    if (PV_AidingMode != PV_AidingModePrev) {
        // **MODE-SPECIFIC INITIALIZATION PROCEDURES**
        // Each mode requires specific initialization to ensure stable navigation
        switch (PV_AidingMode) {
        case AID_NONE:
            // **TRANSITION TO NO AIDING MODE**
            // This is typically a degradation from a higher mode due to sensor failure
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF2 IMU%u has stopped aiding", (unsigned)imu_index);
            
            // **SENSOR TIMEOUT STATE CONFIGURATION**
            // Mark position and velocity sources as unavailable
            posTimeout = true;      // Disable position fusion
            velTimeout = true;      // Disable velocity fusion
            
            // **INNOVATION TEST RATIO RESET**
            // Clear test ratios to prevent false failures during mode transition
            // This prevents triggering additional failures due to discontinuities
            velTestRatio = 0.0f;    // Reset velocity innovation test
            posTestRatio = 0.0f;    // Reset position innovation test
            
            // **LAST KNOWN POSITION STORAGE**
            // Preserve the last valid position estimate for reporting and reference
            // This allows ground stations to display last known location
            lastKnownPositionNE.x = stateStruct.position.x;
            lastKnownPositionNE.y = stateStruct.position.y;
            
            // **ALTITUDE REFERENCE INITIALIZATION**
            // Set up barometric altitude reference for future takeoff detection
            // This reduces initialization time when aiding is later restored
            meaHgtAtTakeOff = baroDataDelayed.hgt;
            
            // **VERTICAL POSITION STATE RESET**
            // Reset altitude to current barometric reading to minimize discontinuity
            // This helps recover quickly from barometric errors during landing
            stateStruct.position.z = -meaHgtAtTakeOff;
            break;

        case AID_RELATIVE:
            // **TRANSITION TO RELATIVE POSITIONING MODE**
            // Enable optical flow-based navigation for position hold without absolute reference
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u is using optical flow", (unsigned)imu_index);
            
            // **ABSOLUTE REFERENCE TIMEOUT CONFIGURATION**
            // Disable GPS position and velocity fusion while maintaining flow-based navigation
            posTimeout = true;      // No absolute position reference available
            velTimeout = true;      // No GPS velocity reference available
            
            // **OPTICAL FLOW TIMING RESET**
            // Initialize flow measurement timestamps to current time to prevent immediate timeouts
            // This ensures the flow system has time to establish stable tracking
            flowValidMeaTime_ms = imuSampleTime_ms;   // Reset flow data reception timestamp
            prevFlowFuseTime_ms = imuSampleTime_ms;   // Reset flow fusion timestamp
            break;

        case AID_ABSOLUTE: {
            // **TRANSITION TO ABSOLUTE POSITIONING MODE**
            // Enable high-accuracy navigation using global position references
            
            // **SENSOR AVAILABILITY RE-EVALUATION**
            // Re-check sensor availability at mode transition to ensure proper initialization
            bool canUseGPS = ((frontend->_fusionModeGPS) != 3 && readyToUseGPS());
            bool canUseRangeBeacon = readyToUseRangeBeacon();
            bool canUseExtNav = readyToUseExtNav();
            
            // **GPS INITIALIZATION**
            if (canUseGPS) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u is using GPS", (unsigned)imu_index);
                // GPS provides both position and velocity references
            }
            
            // **ENABLE ABSOLUTE POSITIONING FUSION**
            // Clear timeout flags to enable position and velocity fusion
            posTimeout = false;     // Enable position fusion algorithms
            velTimeout = false;     // Enable velocity fusion algorithms
            
            // **RANGE BEACON SYSTEM INITIALIZATION**
            if (canUseRangeBeacon) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u is using range beacons", (unsigned)imu_index);
                // Report initial position estimate for operational awareness
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u initial pos NE = %3.1f,%3.1f (m)", 
                             (unsigned)imu_index, (double)receiverPos.x, (double)receiverPos.y);
                // Report beacon altitude offset for system validation
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u initial beacon pos D offset = %3.1f (m)", 
                             (unsigned)imu_index, (double)bcnPosOffset);
            }
            
            // **EXTERNAL NAVIGATION SYSTEM INITIALIZATION**
            if (canUseExtNav) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u is using external nav data", (unsigned)imu_index);
                // Report initial 3D position from external navigation system
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u initial pos NED = %3.1f,%3.1f,%3.1f (m)", 
                             (unsigned)imu_index, (double)extNavDataDelayed.pos.x, 
                             (double)extNavDataDelayed.pos.y, (double)extNavDataDelayed.pos.z);
                
                // **EXTERNAL NAV YAW HANDLING**
                // Special case: when compass is disabled, use external nav for yaw reference
                if (!use_compass()) {
                    extNavYawResetRequest = true;    // Request yaw reset to external nav heading
                    controlMagYawReset();            // Execute the reset immediately
                }
                
                // **EXTERNAL NAV HEIGHT INITIALIZATION**
                // Initialize height measurement from external navigation system
                hgtMea = -extNavDataDelayed.pos.z;  // Convert NED down to height above origin
                // Set height observation noise based on external nav position error
                posDownObsNoise = sq(constrain_ftype(extNavDataDelayed.posErr, 0.1f, 10.0f));
                ResetHeight();  // Reset height estimate to external nav reference
            }
            
            // **FUSION TIMING RESET**
            // Initialize all fusion timestamps to prevent immediate timeout detection
            // This gives each sensor system time to establish stable operation
            lastPosPassTime_ms = imuSampleTime_ms;      // Reset GPS position fusion timer
            lastVelPassTime_ms = imuSampleTime_ms;      // Reset GPS velocity fusion timer  
            lastRngBcnPassTime_ms = imuSampleTime_ms;   // Reset range beacon fusion timer
            lastExtNavPassTime_ms = imuSampleTime_ms;   // Reset external nav fusion timer
            }
            break;
        }

        // **MANDATORY STATE RESET ON MODE TRANSITIONS**
        // Always reset position and velocity estimates when changing aiding modes
        // This prevents discontinuities and ensures clean initialization of the new mode
        ResetVelocity();  // Reset velocity estimates and covariances
        ResetPosition();  // Reset position estimates and covariances
    }
}

/**
 * @brief Monitor and validate attitude alignment convergence during EKF bootstrap
 *
 * @details This function implements the critical bootstrap alignment monitoring that
 *          ensures the EKF has established accurate attitude references before enabling
 *          position aiding. The alignment process occurs in two phases:
 *
 *          **Phase 1 - Tilt Alignment:**
 *          - Uses accelerometer data to establish local gravity vector reference
 *          - Monitors tilt error vector convergence using exponential filtering
 *          - Requires error magnitude < 0.005 radians (~0.3 degrees) for completion
 *          - Typically completes within 5-15 seconds on stable ground
 *
 *          **Phase 2 - Yaw Alignment:**
 *          - Uses compass or GPS course data to establish heading reference
 *          - Triggered automatically after tilt alignment completion
 *          - Selection prioritizes compass over GPS for heading accuracy
 *          - Required for absolute position aiding mode entry
 *
 *          **Alignment Failure Conditions:**
 *          - Excessive vehicle motion during initialization
 *          - Magnetic interference affecting compass readings
 *          - Poor GPS signal quality preventing course determination
 *          - Accelerometer bias or calibration errors
 *
 * @note This function is called every control cycle during filter initialization
 * @warning Vehicle must remain stationary during alignment for optimal convergence
 * @warning Magnetic interference can significantly delay yaw alignment completion
 *
 * @see controlFilterModes() For alignment status usage in mode transitions
 * @see setAidingMode() For alignment requirements in AID_NONE mode
 * @see recordYawReset() For yaw alignment completion handling
 */
void NavEKF2_core::checkAttitudeAlignmentStatus()
{
    // **TILT ALIGNMENT CONVERGENCE MONITORING**
    // Use exponential filter to track tilt error magnitude convergence
    
    // Calculate filter coefficient based on IMU sample rate
    // Higher sample rates require smaller alpha for equivalent time constant
    ftype alpha = 1.0f * imuDataDelayed.delAngDT;
    
    // Calculate instantaneous tilt error magnitude
    ftype temp = tiltErrVec.length();
    
    // Apply exponential smoothing to reduce noise in convergence detection
    tiltErrFilt = alpha * temp + (1.0f - alpha) * tiltErrFilt;
    
    // **TILT ALIGNMENT COMPLETION DETECTION**
    // Threshold of 0.005 radians (0.29 degrees) ensures sufficient accuracy
    // for position aiding without being overly restrictive
    if (tiltErrFilt < 0.005f && !tiltAlignComplete) {
        tiltAlignComplete = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u tilt alignment complete", (unsigned)imu_index);
    }

    // **YAW ALIGNMENT REQUEST LOGIC**
    // Initiate yaw alignment after tilt convergence using best available heading source
    if (tiltAlignComplete && !yawAlignComplete) {
        
        if (use_compass()) {
            // **COMPASS-BASED YAW ALIGNMENT (Preferred)**
            // Compass provides immediate heading reference without requiring motion
            // Generally more accurate than GPS course, especially at low speeds
            magYawResetRequest = true;      // Request magnetic yaw reset
            gpsYawResetRequest = false;     // Disable GPS yaw reset
            
        } else {
            // **GPS COURSE-BASED YAW ALIGNMENT (Fallback)**
            // Use GPS course over ground when compass unavailable or failed
            // Requires vehicle motion to establish accurate course reference
            magYawResetRequest = false;     // Disable magnetic yaw reset
            gpsYawResetRequest = true;      // Request GPS yaw reset
        }
    }
}

/**
 * @brief Check if airspeed sensor should be used for wind estimation and flight control
 *
 * @details Determines airspeed sensor availability for true airspeed measurements used in:
 *          - Wind velocity state estimation (required for fixed-wing aircraft)
 *          - Attitude constraint through velocity triangulation
 *          - Flight envelope monitoring and stall prevention
 *
 * @return bool True if airspeed sensor is enabled and should be used
 *
 * @note Fixed-wing aircraft typically require airspeed for proper navigation
 * @see setWindMagStateLearningMode() For wind state learning logic
 */
bool NavEKF2_core::useAirspeed(void) const
{
    return dal.airspeed_sensor_enabled();
}

/**
 * @brief Check if range finder sensor should be used for terrain height estimation  
 *
 * @details Currently returns true for all cases, but intended to be configured
 *          based on optical flow usage parameters and sensor presence. Range finders
 *          provide ground clearance data essential for:
 *          - Terrain following flight modes
 *          - Automatic landing altitude control  
 *          - Ground effect detection and mitigation
 *          - Optical flow height scaling
 *
 * @return bool True if range finder should be used (currently always true)
 *
 * @todo Implement parameter-based logic for range finder usage control
 * @warning Always returning true may cause issues if range finder not present
 */
bool NavEKF2_core::useRngFinder(void) const
{
    // TODO: Implement parameter-based control:
    // - Check optical flow usage parameter settings  
    // - Verify range finder hardware presence and health
    // - Consider terrain stability requirements
    return true;
}

/**
 * @brief Check if optical flow sensor data is currently available and recent
 *
 * @details Validates optical flow data freshness for relative positioning navigation.
 *          Fresh data is required for AID_RELATIVE mode entry and sustained operation.
 *          200ms timeout balances responsiveness with sensor frame rate limitations.
 *
 * @return bool True if optical flow data received within last 200ms
 *
 * @note 200ms timeout accommodates flow sensors with 5-20Hz update rates
 * @see setAidingMode() For optical flow availability requirements in mode transitions
 */
bool NavEKF2_core::optFlowDataPresent(void) const
{
    return (imuSampleTime_ms - flowMeaTime_ms < 200);
}

/**
 * @brief Comprehensive GPS readiness validation for absolute positioning
 *
 * @details Evaluates all prerequisites for GPS-based navigation including filter
 *          convergence, origin establishment, and data availability. All conditions
 *          must be satisfied before enabling AID_ABSOLUTE mode with GPS.
 *
 *          **GPS Readiness Requirements:**
 *          1. Valid navigation origin established (reference point set)
 *          2. Tilt alignment complete (gravity vector accurate)
 *          3. Yaw alignment complete (heading reference established)
 *          4. GPS data quality acceptable (HDOP, satellite count, etc.)
 *          5. GPS fusion not disabled by user configuration
 *          6. Recent GPS data available for fusion
 *
 * @return bool True if all GPS readiness conditions are satisfied
 *
 * @note GPS readiness is the primary gate for absolute positioning mode
 * @see setAidingMode() For GPS readiness usage in mode transition logic
 */
bool NavEKF2_core::readyToUseGPS(void) const
{
    return validOrigin &&           // Navigation origin must be established
           tiltAlignComplete &&     // Tilt reference must be converged
           yawAlignComplete &&      // Yaw reference must be established  
           gpsGoodToAlign &&        // GPS quality must be acceptable
           (frontend->_fusionModeGPS != 3) &&  // GPS fusion not disabled by user
           gpsDataToFuse;           // Recent GPS data must be available
}

/**
 * @brief Range beacon system readiness validation for absolute positioning
 *
 * @details Checks prerequisites for range beacon-based navigation. Range beacons
 *          provide absolute positioning through trilateration from known beacon
 *          positions, offering GPS-independent navigation capability.
 *
 * @return bool True if range beacon system is ready for navigation use
 *
 * @note Range beacons require attitude alignment but not origin (establishes own reference)
 */
bool NavEKF2_core::readyToUseRangeBeacon(void) const
{
    return tiltAlignComplete &&     // Attitude reference must be established
           yawAlignComplete &&      // Heading reference must be established
           rngBcnGoodToAlign &&     // Beacon geometry and quality acceptable
           rngBcnDataToFuse;        // Recent beacon data must be available
}

/**
 * @brief External navigation system readiness validation
 *
 * @details Validates external navigation data (vision/mocap/etc.) for absolute
 *          positioning. External nav systems provide pre-processed position and
 *          attitude estimates, requiring minimal filter preprocessing.
 *
 * @return bool True if external navigation data is ready for use
 *
 * @note External nav requires only tilt alignment (often provides own yaw reference)
 */
bool NavEKF2_core::readyToUseExtNav(void) const
{
    return tiltAlignComplete &&     // Basic attitude reference required
           extNavDataToFuse;        // Recent external nav data must be available
}

/**
 * @brief Compass availability and health validation for yaw estimation
 *
 * @details Determines if compass should be used for yaw/heading estimation based on:
 *          - Hardware presence and configuration
 *          - Compass health status and calibration
 *          - Magnetic interference detection
 *          - User configuration preferences
 *
 * @return bool True if compass is available and should be used for yaw
 *
 * @note Compass availability affects yaw alignment strategy and magnetic field learning
 * @see checkAttitudeAlignmentStatus() For compass-based yaw alignment logic
 */
bool NavEKF2_core::use_compass(void) const
{
    return dal.compass().use_for_yaw(magSelectIndex) &&  // Compass configured for yaw use
           !allMagSensorsFailed;                         // No complete magnetic sensor failure
}

/**
 * @brief Determine if zero sideslip flight model should be assumed for wind estimation
 *
 * @details The zero sideslip assumption enables wind state estimation for aircraft
 *          without airspeed sensors by assuming the aircraft maintains coordinated
 *          flight with minimal side-slip angle. This is valid for:
 *          - Fixed-wing aircraft in normal flight (coordinated turns)
 *          - Helicopters and multirotors in forward flight
 *          - VTOL aircraft in forward flight mode
 *
 *          **Ground Vehicle Exception:**
 *          Ground vehicles are excluded because rapid direction changes (spinning)
 *          can occur during loss of traction, violating the zero sideslip assumption
 *          and potentially causing filter divergence.
 *
 * @return bool True if zero sideslip assumption is valid for this vehicle type
 *
 * @note This assumption enables wind learning without airspeed sensor
 * @warning Invalid for ground vehicles due to potential rapid heading changes
 * @see setWindMagStateLearningMode() For wind state learning logic using this assumption
 */
bool NavEKF2_core::assume_zero_sideslip(void) const
{
    // Enable zero sideslip assumption for forward-flying aerial vehicles
    // Exclude ground vehicles due to potential for rapid direction changes
    return dal.get_fly_forward() && dal.get_vehicle_class() != AP_DAL::VehicleClass::GROUND;
}

/**
 * @brief Set navigation origin with GPS interference protection
 *
 * @details Attempts to set the local NED navigation origin using WGS-84 coordinates.
 *          Includes safety checks to prevent origin changes during active GPS navigation
 *          which could cause dangerous position discontinuities.
 *
 *          **Origin Setting Restrictions:**
 *          - Rejected if currently using GPS for absolute positioning (safety protection)
 *          - Allowed if using external navigation for positioning (external nav sets own origin)
 *          - Allowed during AID_NONE or AID_RELATIVE modes (no position conflicts)
 *
 * @param[in] loc WGS-84 location (latitude, longitude, altitude) for origin
 * @return bool True if origin was successfully set, false if rejected
 *
 * @note This is the external interface for origin setting with safety checks
 * @warning Changing origin during GPS navigation can cause position jumps
 * @see setOrigin() For the internal origin setting implementation
 */
bool NavEKF2_core::setOriginLLH(const Location &loc)
{
    // **GPS INTERFERENCE PROTECTION**
    // Prevent origin changes when GPS is actively providing absolute positioning
    // Exception: Allow if external navigation is being used for positioning
    if (PV_AidingMode == AID_ABSOLUTE && !extNavUsedForPos) {
        // Reject origin change during GPS-based absolute positioning
        // This prevents dangerous position discontinuities mid-flight
        return false;
    }

    // Safe to set origin - forward to internal implementation
    return setOrigin(loc);
}

/**
 * @brief Internal navigation origin establishment and coordinate system initialization
 *
 * @details Sets the local NED (North-East-Down) navigation frame origin and initializes
 *          all coordinate transformations and Earth rotation parameters. The origin
 *          serves as the reference point for all EKF position estimates.
 *
 *          **Origin Initialization Process:**
 *          1. Store WGS-84 coordinates as navigation reference
 *          2. Calculate GPS height reference for altitude conversions
 *          3. Compute Earth rotation vector for Coriolis corrections
 *          4. Synchronize origin across all EKF core instances
 *          5. Mark origin as valid to enable absolute positioning
 *
 * @param[in] loc WGS-84 location for the navigation origin
 * @return bool True if origin was set, false if already established
 *
 * @note Once set, origin cannot be changed (prevents navigation discontinuities)
 * @see calcEarthRateNED() For Earth rotation calculation details
 */
bool NavEKF2_core::setOrigin(const Location &loc)
{
    // **ORIGIN UNIQUENESS ENFORCEMENT**
    // Prevent multiple origin settings which would cause coordinate system confusion
    if (validOrigin) {
        return false;  // Origin already established - cannot be changed
    }

    // **NAVIGATION FRAME INITIALIZATION**
    EKF_origin = loc;  // Store WGS-84 origin coordinates
    
    // **GPS HEIGHT REFERENCE CALCULATION**
    // Convert altitude to GPS reference height in meters
    // Factor of 0.01 converts centimeters to meters for altitude units
    ekfGpsRefHgt = (double)0.01 * (double)EKF_origin.alt;
    
    // **EARTH ROTATION COMPENSATION**
    // Calculate Earth rotation vector for Coriolis effect corrections
    // Required for accurate inertial navigation over long distances/times
    calcEarthRateNED(earthRateNED, EKF_origin.lat);
    
    // **ORIGIN VALIDATION AND NOTIFICATION**
    validOrigin = true;  // Enable origin-dependent navigation functions
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF2 IMU%u origin set", (unsigned)imu_index);

    // **MULTI-CORE SYNCHRONIZATION**
    // Ensure all EKF cores use the same origin for consistency
    // This prevents conflicts when switching between EKF cores
    frontend->common_EKF_origin = EKF_origin;
    frontend->common_origin_valid = true;

    return true;  // Origin successfully established
}

/**
 * @brief Record successful yaw alignment completion and set initialization flags
 *
 * @details Marks yaw alignment as complete and updates in-flight initialization
 *          status. This function is called after successful magnetic or GPS-based
 *          yaw reset procedures complete successfully.
 *
 *          **Completion Effects:**
 *          - Enables transition to higher aiding modes (AID_ABSOLUTE)
 *          - Allows position-based navigation to commence
 *          - Sets in-flight initialization flag if airborne
 *          - Permits magnetic field learning if configured
 *
 * @note Called automatically by yaw reset procedures upon successful completion
 * @see checkAttitudeAlignmentStatus() For yaw alignment initiation logic
 */
void NavEKF2_core::recordYawReset()
{
    yawAlignComplete = true;        // Mark yaw alignment as successfully completed
    if (inFlight) {
        finalInflightYawInit = true; // Mark in-flight yaw initialization complete
    }
}

/**
 * @brief Validate gyroscope bias estimate convergence for stable navigation
 *
 * @details Monitors gyroscope bias estimate uncertainty to determine when the
 *          estimates have converged sufficiently for reliable navigation. Stable
 *          gyro bias estimates are essential before enabling position aiding to
 *          prevent attitude drift from corrupting position estimates.
 *
 *          **Convergence Criteria:**
 *          - Bias variance must be below 0.15°/sample threshold
 *          - With compass: All three axes must meet criteria
 *          - Without compass: Only horizontal axes checked (yaw poorly observable)
 *
 *          **Compass vs Non-Compass Behavior:**
 *          When compass unavailable, yaw bias is poorly observable leading to
 *          artificially high variance. The check rotates variances to Earth frame
 *          and evaluates only horizontal components to avoid false failures.
 *
 * @return bool True if gyro bias estimates have converged adequately
 * @retval delAngBiasLearned Also sets this class member variable
 *
 * @note Convergence typically takes 30-60 seconds after startup
 * @warning Premature position aiding can cause attitude-induced position errors
 * @see setAidingMode() For gyro calibration status usage in mode transitions
 */
bool NavEKF2_core::checkGyroCalStatus(void)
{
    // **BIAS VARIANCE THRESHOLD CALCULATION**
    // 0.15 degrees per sample represents acceptable gyro bias uncertainty
    // Squared for direct comparison with variance values
    const ftype delAngBiasVarMax = sq(radians(0.15f * dtEkfAvg));
    
    if (!use_compass()) {
        // **NO COMPASS: HORIZONTAL-ONLY VALIDATION**
        // When compass unavailable, yaw axis bias is poorly observable due to
        // limited yaw constraint. Rotate variances to Earth frame and check
        // only horizontal components to avoid false failure due to yaw uncertainty.
        
        // Extract gyro bias variances from covariance diagonal
        Vector3F delAngBiasVarVec = Vector3F(P[9][9], P[10][10], P[11][11]);
        
        // Rotate to Earth frame using previous body-to-nav transformation
        Vector3F temp = prevTnb * delAngBiasVarVec;
        
        // Check only horizontal (North-East) components
        delAngBiasLearned = (fabsF(temp.x) < delAngBiasVarMax) &&
                           (fabsF(temp.y) < delAngBiasVarMax);
        
    } else {
        // **WITH COMPASS: FULL THREE-AXIS VALIDATION**
        // Compass provides yaw constraint making all axes well-observable
        // Check all three gyro bias variances directly
        delAngBiasLearned = (P[9][9] <= delAngBiasVarMax) &&   // Roll axis bias variance
                           (P[10][10] <= delAngBiasVarMax) &&  // Pitch axis bias variance  
                           (P[11][11] <= delAngBiasVarMax);    // Yaw axis bias variance
    }
    
    return delAngBiasLearned;
}

/**
 * @brief Comprehensive filter status evaluation and flag setting for external monitoring
 *
 * @details Updates the complete filter status structure that reports navigation
 *          system health and capabilities to flight control systems, ground stations,
 *          and logging systems. This function provides the primary interface for
 *          external systems to understand EKF operational status and make control decisions.
 *
 *          **Status Categories:**
 *          - Estimate Validity: Current navigation estimate reliability
 *          - Capability Flags: Available navigation modes and sensors
 *          - Health Indicators: System health and failure detection
 *          - Operational Modes: Current and predicted operation modes
 *
 * @note Called every control cycle to maintain current status reporting
 * @warning Status flags directly affect flight control authority and safety systems
 * @see getFilterStatus() For external access to filter status information
 */
void NavEKF2_core::updateFilterStatus(void)
{
    // **INITIALIZE STATUS STRUCTURE**
    // Clear all flags to ensure clean state evaluation
    filterStatus.value = 0;
    
    // **NAVIGATION MODE CAPABILITY ASSESSMENT**
    // Determine which navigation modes are currently active and providing valid data
    
    bool doingFlowNav = (PV_AidingMode == AID_RELATIVE) && flowDataValid;          // Optical flow navigation active
    bool doingWindRelNav = !tasTimeout && assume_zero_sideslip();                  // Wind-relative navigation available  
    bool doingNormalGpsNav = !posTimeout && (PV_AidingMode == AID_ABSOLUTE);       // GPS-based absolute navigation active
    
    // **REFERENCE DATA AVAILABILITY ANALYSIS**
    // Evaluate availability of fundamental navigation references
    
    // Vertical reference data (altitude control capability)
    bool someVertRefData = (!velTimeout && (useGpsVertVel || useExtNavVel)) || !hgtTimeout;
    
    // Horizontal reference data (position/velocity control capability) 
    bool someHorizRefData = !(velTimeout && posTimeout && tasTimeout) || doingFlowNav;
    
    // **PREDICTIVE CAPABILITY ASSESSMENT**
    // Determine navigation capabilities that should be available when armed/flying
    
    bool optFlowNavPossible = flowDataValid && delAngBiasLearned;                  // Optical flow nav ready
    bool gpsNavPossible = !gpsNotAvailable && gpsGoodToAlign && delAngBiasLearned; // GPS nav ready
    
    // **OVERALL FILTER HEALTH EVALUATION**
    // Composite health check combining convergence status and basic functionality
    bool filterHealthy = healthy() && tiltAlignComplete && 
                        (yawAlignComplete || (!use_compass() && (PV_AidingMode == AID_NONE)));

    // **GPS HEIGHT ACCURACY SPECIAL CASE**
    // When GPS altitude is primary source, accuracy depends on origin establishment
    bool hgtNotAccurate = (frontend->_altSource == 2) && !validOrigin;

    // **INDIVIDUAL STATUS FLAG SETTING**
    // Set each status flag based on the comprehensive analysis above
    
    // **ATTITUDE ESTIMATE VALIDITY**
    // Attitude valid when quaternion is not NaN and filter is healthy
    filterStatus.flags.attitude = !stateStruct.quat.is_nan() && filterHealthy;
    
    // **VELOCITY ESTIMATE VALIDITY**
    filterStatus.flags.horiz_vel = someHorizRefData && filterHealthy;   // Horizontal velocity estimate valid
    filterStatus.flags.vert_vel = someVertRefData && filterHealthy;     // Vertical velocity estimate valid
    
    // **POSITION ESTIMATE VALIDITY**
    // Relative position valid with flow nav, wind-relative nav, or GPS nav
    filterStatus.flags.horiz_pos_rel = ((doingFlowNav && gndOffsetValid) || 
                                        doingWindRelNav || doingNormalGpsNav) && filterHealthy;
    
    // Absolute position valid only with GPS or external nav in absolute mode
    filterStatus.flags.horiz_pos_abs = doingNormalGpsNav && filterHealthy;
    
    // Vertical position valid when height reference available and accurate
    filterStatus.flags.vert_pos = !hgtTimeout && filterHealthy && !hgtNotAccurate;
    
    // **TERRAIN AND SPECIAL MODE FLAGS**
    filterStatus.flags.terrain_alt = gndOffsetValid && filterHealthy;              // Terrain height estimate valid
    filterStatus.flags.const_pos_mode = (PV_AidingMode == AID_NONE) && filterHealthy; // Constant position mode active
    
    // **PREDICTIVE CAPABILITY FLAGS**
    // Indicate navigation capabilities expected when armed/flying
    filterStatus.flags.pred_horiz_pos_rel = ((optFlowNavPossible || gpsNavPossible) && 
                                             filterHealthy) || filterStatus.flags.horiz_pos_rel;
    filterStatus.flags.pred_horiz_pos_abs = (gpsNavPossible && filterHealthy) || 
                                           filterStatus.flags.horiz_pos_abs;
    
    // **FLIGHT PHASE AND SENSOR STATUS FLAGS**
    filterStatus.flags.takeoff_detected = takeOffDetected;                        // Takeoff detection for optical flow
    filterStatus.flags.takeoff = dal.get_takeoff_expected();                      // Ground effect mitigation mode
    filterStatus.flags.touchdown = dal.get_touchdown_expected();                  // Landing detection mode
    
    // **GPS-SPECIFIC STATUS FLAGS**
    // GPS currently providing position updates (within 4 second timeout)
    filterStatus.flags.using_gps = ((imuSampleTime_ms - lastPosPassTime_ms) < 4000) && 
                                   (PV_AidingMode == AID_ABSOLUTE);
    
    // GPS experiencing glitches affecting navigation accuracy
    filterStatus.flags.gps_glitching = !gpsAccuracyGood && (PV_AidingMode == AID_ABSOLUTE) && !extNavUsedForPos;
    
    // GPS quality suitable for navigation alignment
    filterStatus.flags.gps_quality_good = gpsGoodToAlign;
    
    // **AIRSPEED SENSOR STATUS**
    // Report airspeed rejection when fusion fails for extended period
    filterStatus.flags.rejecting_airspeed = lastTasFailTime_ms != 0 &&
                                           (imuSampleTime_ms - lastTasFailTime_ms) < 1000 &&
                                           (imuSampleTime_ms - lastTasPassTime_ms) > 3000;
    
    // **INITIALIZATION STATUS**
    // Filter has completed basic initialization (persistent flag)
    filterStatus.flags.initalized = filterStatus.flags.initalized || healthy();
}

/**
 * @brief Execute yaw estimator prediction step using IMU data and airspeed
 *
 * @details Runs the Gaussian Sum Filter (GSF) yaw estimator prediction step that
 *          maintains multiple yaw hypotheses for robust heading estimation when
 *          compass is unreliable. The GSF approach is particularly valuable during:
 *          - Compass calibration periods
 *          - Magnetic interference conditions  
 *          - GPS-denied navigation scenarios
 *          - Emergency compass failure recovery
 *
 *          **Airspeed Integration:**
 *          When available, true airspeed data improves yaw observability by
 *          constraining the relationship between ground speed and heading.
 *
 * @note Called during each EKF prediction cycle when GSF is active
 * @see runYawEstimatorCorrection() For GPS velocity correction implementation
 * @see EKFGSF_requestYawReset() For yaw reset request mechanism
 */
void NavEKF2_core::runYawEstimatorPrediction()
{
    // **GSF YAW ESTIMATOR AVAILABILITY CHECK**
    // Ensure GSF yaw estimator is available and GPS fusion mode permits its use
    if (yawEstimator != nullptr && frontend->_fusionModeGPS <= 1) {
        
        // **TRUE AIRSPEED DETERMINATION**
        // Determine best available airspeed estimate for GSF prediction
        ftype trueAirspeed;
        
        if (is_positive(defaultAirSpeed) && assume_zero_sideslip()) {
            // **AIRSPEED SENSOR DATA AVAILABLE**
            if (imuDataDelayed.time_ms - tasDataDelayed.time_ms < 5000) {
                // Recent airspeed sensor data - use measured true airspeed
                trueAirspeed = tasDataDelayed.tas;
            } else {
                // Airspeed sensor timeout - use default airspeed with air density correction
                trueAirspeed = defaultAirSpeed * dal.get_EAS2TAS();
            }
        } else {
            // **NO AIRSPEED REFERENCE AVAILABLE**
            // Zero airspeed disables airspeed-based yaw constraints in GSF
            trueAirspeed = 0.0f;
        }

        // **GSF PREDICTION STEP EXECUTION**
        // Update all GSF hypothesis filters with IMU data and airspeed
        yawEstimator->update(imuDataDelayed.delAng,      // Angular velocity increments
                            imuDataDelayed.delVel,       // Velocity increments  
                            imuDataDelayed.delAngDT,     // Angular integration time
                            imuDataDelayed.delVelDT,     // Velocity integration time
                            EKFGSF_run_filterbank,       // Enable/disable flag
                            trueAirspeed);               // True airspeed constraint
    }
}

/**
 * @brief Execute yaw estimator correction step using GPS velocity measurements
 *
 * @details Applies GPS velocity corrections to the GSF yaw estimator and processes
 *          any pending yaw reset requests. GPS velocity provides yaw observability
 *          by constraining the relationship between vehicle heading and ground track.
 *
 *          **GPS Velocity Fusion:**
 *          - Uses horizontal GPS velocity (North-East components)
 *          - Accounts for GPS velocity accuracy and noise characteristics
 *          - Enables yaw estimation during straight-line flight
 *
 *          **Yaw Reset Processing:**
 *          - Monitors for external yaw reset requests
 *          - Executes reset within configured timeout period
 *          - Provides fallback yaw estimation when main EKF struggles
 *
 * @note Called during GPS data processing when GSF is active
 * @warning GSF reset requests timeout after YAW_RESET_TO_GSF_TIMEOUT_MS
 */
void NavEKF2_core::runYawEstimatorCorrection()
{
    // **GSF CORRECTION AVAILABILITY CHECK**
    // Ensure GSF is available, GPS fusion enabled, and filter bank is running
    if (yawEstimator != nullptr && frontend->_fusionModeGPS <= 1 && EKFGSF_run_filterbank) {
        
        // **GPS VELOCITY FUSION**
        if (gpsDataToFuse) {
            // Extract horizontal GPS velocity components (North-East)
            Vector2F gpsVelNE = Vector2F(gpsDataDelayed.vel.x, gpsDataDelayed.vel.y);
            
            // Determine GPS velocity accuracy from either:
            // - Reported GPS speed accuracy (preferred)
            // - Configured horizontal velocity noise floor
            ftype gpsVelAcc = fmaxF(gpsSpdAccuracy, ftype(frontend->_gpsHorizVelNoise));
            
            // Apply GPS velocity correction to all GSF hypothesis filters
            yawEstimator->fuseVelData(gpsVelNE, gpsVelAcc);
        }

        // **YAW RESET REQUEST PROCESSING**
        // Check for active yaw reset request within timeout period
        if (EKFGSF_yaw_reset_request_ms > 0 && 
            imuSampleTime_ms - EKFGSF_yaw_reset_request_ms < YAW_RESET_TO_GSF_TIMEOUT_MS) {
            // Execute yaw reset using GSF best estimate
            EKFGSF_resetMainFilterYaw();
        }
    }
}

/**
 * @brief Request emergency yaw reset using GSF estimate
 *
 * @details Initiates a request to reset the main EKF yaw state using the best
 *          available estimate from the Gaussian Sum Filter. This provides a
 *          recovery mechanism when the main EKF yaw estimate becomes unreliable
 *          due to compass failures or magnetic interference.
 *
 *          **Reset Request Timeout:**
 *          The request automatically expires after YAW_RESET_TO_GSF_TIMEOUT_MS
 *          (typically 5 seconds) if it cannot be executed due to system state.
 *
 * @note Request will be processed during next runYawEstimatorCorrection() call
 * @warning Should only be used when main EKF yaw estimate is known to be unreliable
 * @see runYawEstimatorCorrection() For reset request processing implementation
 */
void NavEKF2_core::EKFGSF_requestYawReset()
{
    // **YAW RESET REQUEST TIMESTAMP**
    // Record current time for timeout processing in correction step
    EKFGSF_yaw_reset_request_ms = imuSampleTime_ms;
}
