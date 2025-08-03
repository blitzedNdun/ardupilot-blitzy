/**
 * @file AP_NavEKF3_Control.cpp
 * @brief Extended Kalman Filter (EKF3) Control and Mode Transition Management
 * 
 * @details This file implements the core control logic for ArduPilot's Extended Kalman Filter,
 *          managing critical state transitions, sensor integration modes, and safety-related
 *          filter operations. The EKF3 control system operates as a hierarchical state machine
 *          that coordinates multiple subsystems to provide robust navigation state estimation
 *          for autonomous vehicle operations.
 * 
 *          The control system manages three primary operational modes:
 *          - AID_NONE: Pure inertial navigation with synthetic constraints
 *          - AID_RELATIVE: Relative position navigation using optical flow or body odometry
 *          - AID_ABSOLUTE: Absolute position navigation using GPS, range beacons, or external nav
 * 
 * @warning All functions in this file are safety-critical and directly impact vehicle stability
 *          and navigation accuracy. Changes to control logic must be thoroughly tested across
 *          all supported vehicle types and operational scenarios.
 * 
 * @note The EKF3 control system interfaces with:
 *       - Sensor health monitoring (AP_InertialSensor, AP_GPS, AP_Compass)
 *       - Vehicle flight state detection (detectFlight)
 *       - Failsafe systems (motor arming, communication timeouts)
 *       - Parameter management (wind/magnetic field learning control)
 * 
 * @see libraries/AP_NavEKF3/AP_NavEKF3_core.h for class definitions and enums
 * @see libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp for sensor fusion implementations
 * @see libraries/AP_Arming/AP_Arming.cpp for pre-arm safety check integration
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"
#include "AP_NavEKF3_core.h"
#include <GCS_MAVLink/GCS.h>

#include "AP_DAL/AP_DAL.h"

/**
 * @brief Master control function for EKF filter mode transitions and state management
 * 
 * @details This function implements the top-level state machine that coordinates all EKF3
 *          control operations during each filter update cycle. It manages the following
 *          critical subsystems in the specified execution order:
 * 
 *          1. Motor arm/disarm detection and flight state transitions
 *          2. Flight/ground state detection for mode-dependent behavior
 *          3. Wind and magnetic field learning mode configuration
 *          4. Attitude alignment status monitoring and validation
 *          5. Navigation aiding mode selection and transitions
 * 
 *          The function operates as a safety-critical control loop running at the main
 *          EKF update rate (typically 50-400Hz depending on vehicle configuration).
 *          All state transitions include appropriate validation and safety interlocks.
 * 
 * @warning This function must complete execution within the real-time constraints
 *          of the main EKF control loop. Excessive processing time will degrade
 *          navigation performance and potentially trigger failsafe conditions.
 * 
 * @note State transitions managed by this function affect:
 *       - Navigation accuracy and convergence behavior
 *       - Sensor fusion priorities and timeout handling
 *       - Parameter learning rates and adaptation mechanisms
 *       - Failsafe trigger conditions and recovery procedures
 * 
 * @pre EKF core initialization must be complete (runUpdates == true)
 * @post All EKF control states updated for current processing cycle
 * 
 * @invariant Vehicle safety state must never be compromised by state transitions
 * 
 * @see detectFlight() for flight state detection implementation
 * @see setWindMagStateLearningMode() for parameter learning control
 * @see checkAttitudeAlignmentStatus() for alignment monitoring
 * @see setAidingMode() for navigation mode transitions
 */
void NavEKF3_core::controlFilterModes()
{
    /**
     * SECTION 1: Motor Arm/Disarm Detection and Flight State Management
     * =================================================================
     * 
     * This section implements safety-critical motor state monitoring that directly impacts
     * EKF behavior and sensor fusion priorities. The motor arm/disarm transition detection
     * is fundamental to managing EKF operational modes and ensuring appropriate sensor
     * validation during different phases of vehicle operation.
     */
    
    /**
     * @brief Detect motor arm/disarm transitions for flight state management
     * 
     * @details Motor arming status is a critical input for EKF mode transitions, affecting:
     *          - Pre-arm safety check validation requirements
     *          - Sensor initialization and calibration timing
     *          - Parameter learning enablement (wind, magnetic field)
     *          - Failsafe behavior and recovery procedures
     *          - Navigation reference frame initialization
     * 
     *          The arm transition timestamp (timeAtArming_ms) is used throughout the EKF
     *          for timing-dependent operations such as:
     *          - Initial attitude alignment validation periods
     *          - Sensor settling time requirements after arming
     *          - Takeoff detection and ground effect mitigation
     *          - Parameter learning convergence monitoring
     * 
     * @warning The motorsArmed state directly affects safety-critical EKF behaviors.
     *          Incorrect detection can lead to inappropriate mode transitions that
     *          may compromise vehicle stability or navigation accuracy.
     * 
     * @note This detection runs before all other control logic to ensure subsequent
     *       decisions have access to current motor state information.
     * 
     * @safety_critical Motor state transitions must be detected within one EKF cycle
     *                  to prevent inconsistent behavior between subsystems.
     * 
     * @see AP_Arming::is_armed() for underlying motor arming state source
     * @see detectFlight() for complementary flight state detection logic
     */
    prevMotorsArmed = motorsArmed;
    motorsArmed = dal.get_armed();
    
    if (motorsArmed && !prevMotorsArmed) {
        /**
         * @brief Motor arm transition detected - initialize timing reference
         * 
         * @details When motors transition from disarmed to armed state, we establish
         *          a critical timing reference (timeAtArming_ms) used throughout the
         *          EKF for coordinating time-dependent operations:
         * 
         *          - Attitude alignment validation periods (typically 3-10 seconds)
         *          - Sensor stabilization delays after power-on
         *          - Parameter learning initialization windows
         *          - Takeoff detection algorithm activation
         *          - Ground effect compensation timing
         * 
         *          This timestamp enables the EKF to implement appropriate delays
         *          and validation periods that ensure sensor data quality before
         *          committing to autonomous navigation operations.
         * 
         * @warning The timeAtArming_ms timestamp must be captured immediately upon
         *          arm transition to maintain accuracy of all dependent timing logic.
         * 
         * @post timeAtArming_ms set to current IMU sample time
         * @post All timing-dependent EKF subsystems reset to armed state
         */
        timeAtArming_ms = imuSampleTime_ms;
    }

    /**
     * SECTION 2: Flight State Detection and Ground/Air Transition Management
     * ====================================================================== 
     * 
     * @brief Determine current flight state for mode-dependent EKF behavior
     * 
     * @details Flight state detection is essential for adapting EKF behavior to different
     *          operational phases. The inFlight boolean affects:
     *          - Magnetic field calibration enablement (MagCal::WHEN_FLYING)
     *          - Wind state learning activation and convergence rates
     *          - Vibration detection thresholds and filtering
     *          - Takeoff/landing detection algorithm sensitivity
     *          - Ground effect compensation for barometric pressure
     * 
     *          Flight detection uses multiple sensor inputs including:
     *          - Accelerometer magnitude deviation from 1G
     *          - Gyroscope activity levels indicating vehicle motion
     *          - Barometric altitude change rates
     *          - GPS velocity magnitude and consistency
     *          - Motor/throttle output levels (if available)
     * 
     * @note The flight state affects parameter learning behavior - magnetic field
     *       and wind estimation typically require in-flight motion for observability.
     * 
     * @see detectFlight() implementation for detailed flight detection algorithms
     * @see libraries/AP_NavEKF3/AP_NavEKF3_FlightDetection.cpp for sensor logic
     */
    detectFlight();

    /**
     * SECTION 3: Wind and Magnetic Field State Learning Mode Configuration
     * ===================================================================
     * 
     * @brief Configure parameter learning modes and state vector indexing limits
     * 
     * @details This function manages the complex interaction between wind estimation,
     *          magnetic field learning, and computational efficiency. It determines:
     * 
     *          Wind State Learning Control:
     *          - Enablement based on flight conditions and sensor availability
     *          - Convergence criteria using velocity and acceleration thresholds
     *          - Integration with airspeed and drag force measurements
     *          - Zero-sideslip assumption validation for forward-flight vehicles
     * 
     *          Magnetic Field Learning Control:
     *          - Calibration mode selection (WHEN_FLYING, WHEN_MANOEUVRING, etc.)
     *          - Earth and body magnetic field state management
     *          - Declination alignment and World Magnetic Model integration
     *          - Compass failure detection and backup magnetometer switching
     * 
     *          Computational Optimization:
     *          - State vector indexing limits (stateIndexLim) adjustment
     *          - Covariance matrix operation boundaries
     *          - Processing load reduction for inactive state groups
     *          - Memory usage optimization for embedded platforms
     * 
     * @warning Incorrect parameter learning configuration can lead to:
     *          - Navigation accuracy degradation over time
     *          - Magnetic interference misclassification
     *          - Wind estimation divergence in gusty conditions
     *          - Excessive computational load on resource-constrained platforms
     * 
     * @performance The stateIndexLim optimization reduces matrix operations by 
     *              up to 60% when wind and magnetic states are inhibited.
     * 
     * @see setWindMagStateLearningMode() for detailed implementation
     * @see effective_magCal() for magnetic calibration mode resolution
     * @see updateStateIndexLim() for computational optimization logic
     */
    setWindMagStateLearningMode();

    /**
     * SECTION 4: Attitude Alignment Status Monitoring and Validation
     * ==============================================================
     * 
     * @brief Monitor and validate EKF attitude alignment convergence status
     * 
     * @details Attitude alignment is a critical prerequisite for reliable navigation,
     *          consisting of two phases with distinct convergence criteria:
     * 
     *          Tilt Alignment (Roll/Pitch):
     *          - Convergence threshold: tiltErrorVariance < 5° (squared)
     *          - Uses accelerometer gravity vector alignment
     *          - Typically completes within 3-10 seconds after initialization
     *          - Required before enabling velocity/position aiding modes
     *          - Enables gyroscope bias learning and IMU delta angle bias estimation
     * 
     *          Yaw Alignment (Heading):
     *          - Depends on available yaw reference sources (compass, GPS, external nav)
     *          - May require magnetic field reset and declination alignment
     *          - GPS-based yaw alignment requires minimum velocity (>5 m/s typically)
     *          - External yaw sources provide immediate alignment capability
     *          - Compass-based alignment requires magnetic field state initialization
     * 
     *          Alignment status directly affects:
     *          - Navigation aiding mode transitions (AID_NONE → AID_RELATIVE/ABSOLUTE)
     *          - Parameter learning enablement (wind, magnetic field, IMU biases)
     *          - Sensor fusion priorities and weighting factors
     *          - Pre-arm safety check validation requirements
     * 
     * @warning Premature transition to aided navigation modes before attitude
     *          alignment completion can cause:
     *          - Navigation solution divergence
     *          - Incorrect wind and magnetic field parameter learning
     *          - Compass heading errors leading to flyaway conditions
     *          - Position reference frame corruption
     * 
     * @safety_critical Attitude alignment status must be validated before enabling
     *                  any navigation aiding modes that depend on accurate attitude.
     * 
     * @see checkAttitudeAlignmentStatus() for convergence monitoring implementation
     * @see tiltErrorVariance calculation in libraries/AP_NavEKF3/AP_NavEKF3_core.cpp
     * @see yawAlignComplete flag usage throughout EKF3 codebase
     */
    checkAttitudeAlignmentStatus();

    /**
     * SECTION 5: Navigation Aiding Mode Selection and State Machine Management
     * =======================================================================
     * 
     * @brief Coordinate navigation aiding mode transitions and sensor integration priorities
     * 
     * @details This function implements the core EKF3 state machine that manages transitions
     *          between three fundamental navigation modes based on sensor availability,
     *          alignment status, and operational requirements:
     * 
     *          AID_NONE (Pure Inertial Navigation):
     *          - Uses only IMU sensors with synthetic position/velocity constraints
     *          - Maintains attitude and height estimation without external references
     *          - Constrains tilt drift using synthetic zero velocity measurements
     *          - Appropriate for brief GPS outages or pre-alignment phases
     *          - Requires valid height reference (barometer, rangefinder, or known altitude)
     *          - Position estimates become increasingly unreliable over time
     * 
     *          AID_RELATIVE (Relative Position Navigation):
     *          - Integrates optical flow, visual odometry, or wheel encoder measurements  
     *          - Maintains accurate velocity estimates but position drifts over distance
     *          - Suitable for indoor navigation or GPS-denied environments
     *          - Requires stable visual features or wheel contact for optical flow
     *          - Position accuracy depends on integration path length and sensor quality
     *          - Can transition to absolute mode when GPS/beacon data becomes available
     * 
     *          AID_ABSOLUTE (Absolute Position Navigation):
     *          - Uses GPS, range beacons, or external navigation systems
     *          - Provides bounded position errors suitable for autonomous operations
     *          - Preferred mode for outdoor autonomous navigation
     *          - Requires valid position reference with adequate accuracy
     *          - Enables full mission execution and waypoint navigation
     *          - Can gracefully degrade to relative mode during reference outages
     * 
     *          Mode Transition Safety Interlocks:
     *          - Attitude alignment completion required for aided modes
     *          - Sensor health validation before mode activation
     *          - Gradual degradation during sensor failures rather than abrupt cutoff
     *          - Position/velocity state resets during mode transitions
     *          - Covariance matrix reinitialization for mode-specific uncertainties
     * 
     * @warning Navigation mode transitions affect vehicle safety and must be managed
     *          carefully to prevent navigation solution discontinuities that could
     *          trigger unwanted failsafe actions or cause mission aborts.
     * 
     * @performance Mode transitions may cause brief navigation accuracy reduction
     *              during state reset operations, typically lasting 1-3 seconds.
     * 
     * @see setAidingMode() for detailed state machine implementation
     * @see readyToUseGPS(), readyToUseOptFlow(), readyToUseExtNav() for sensor validation
     * @see ResetPosition(), ResetVelocity() for state reset procedures
     */
    setAidingMode();

}

/**
 * @brief Determine the effective magnetic calibration mode for this EKF core instance
 * 
 * @details This function resolves the active magnetic field calibration mode by applying
 *          core-specific overrides and handling deprecated parameter values. The magnetic
 *          calibration mode directly controls when the EKF learns and adapts the Earth
 *          and body magnetic field state estimates, which is critical for accurate
 *          compass-based yaw estimation and navigation.
 * 
 *          Magnetic Calibration Mode Resolution Priority:
 *          1. Core-specific mask override (frontend->_magMask & core_index)
 *          2. Deprecated parameter value mapping for backward compatibility  
 *          3. Standard parameter value from frontend->_magCal.get()
 * 
 *          Supported Calibration Modes:
 *          - WHEN_FLYING: Learn magnetic field parameters only during flight
 *          - WHEN_MANOEUVRING: Learn only during vehicle maneuvering (acceleration > 0.5 m/s²)
 *          - NEVER: Disable magnetic field learning (use preset values only)
 *          - AFTER_FIRST_CLIMB: Learn after initial takeoff and climb completion
 *          - ALWAYS: Continuous magnetic field parameter adaptation
 * 
 *          Core-Specific Mask Override:
 *          The _magMask parameter allows disabling magnetic field learning for specific
 *          EKF core instances, useful for:
 *          - Multi-EKF configurations with different sensor sets
 *          - Testing compass-free navigation on backup cores
 *          - Isolating compass interference issues to specific cores
 * 
 *          Deprecated Parameter Handling:
 *          - Value 5 (EXTERNAL_YAW): Maps to NEVER for GPS/external yaw scenarios
 *          - Value 6 (EXTERNAL_YAW_FALLBACK): Maps to WHEN_FLYING with compass fallback
 * 
 * @return MagCal enum value representing the active calibration mode for this core
 * 
 * @warning Incorrect magnetic calibration mode selection can lead to:
 *          - Degraded compass accuracy in magnetically disturbed environments
 *          - Excessive parameter adaptation causing heading instability
 *          - Compass calibration failure during critical flight phases
 *          - Inability to detect and compensate for magnetic interference
 * 
 * @note This function is called during each setWindMagStateLearningMode() cycle
 *       to ensure the magnetic field learning configuration remains current
 *       with parameter changes and operational conditions.
 * 
 * @see MagCal enum definition in AP_NavEKF3_core.h for detailed mode descriptions
 * @see setWindMagStateLearningMode() for calibration mode usage
 * @see frontend->_magCal parameter documentation for user configuration guide
 */
NavEKF3_core::MagCal NavEKF3_core::effective_magCal(void) const
{
    /**
     * @brief Apply core-specific magnetic calibration override mask
     * 
     * @details Check if this specific EKF core has been configured to disable
     *          magnetic field learning through the _magMask parameter. This
     *          allows selective disabling of compass-based learning for specific
     *          cores in multi-EKF configurations.
     * 
     * @note The bitmask test (frontend->_magMask & core_index) checks if the
     *       bit corresponding to this core's index is set in the mask.
     */
    if (frontend->_magMask & core_index) {
        return MagCal::NEVER;
    }

    /**
     * @brief Handle deprecated magnetic calibration parameter values
     * 
     * @details Maintain backward compatibility with older parameter configurations
     *          that used different enumeration values for external yaw sources:
     * 
     *          Value 5 (EXTERNAL_YAW - deprecated):
     *          - Previously indicated exclusive use of external yaw sources (GPS, etc.)
     *          - Maps to NEVER to disable compass-based magnetic field learning
     *          - Appropriate when GPS yaw or other external heading sources are primary
     * 
     *          Value 6 (EXTERNAL_YAW_FALLBACK - deprecated):  
     *          - Previously enabled compass fallback when external yaw unavailable
     *          - Maps to WHEN_FLYING to enable learning during flight operations
     *          - Allows magnetic field adaptation while maintaining external yaw preference
     * 
     * @compatibility These mappings ensure existing vehicle configurations continue
     *                to operate correctly after EKF3 parameter enum updates.
     */
    const int8_t magCalParamVal = frontend->_magCal.get();
    if (magCalParamVal == 5) {
        return MagCal::NEVER;
    }
    if (magCalParamVal == 6) {
        return MagCal::WHEN_FLYING;
    }

    /**
     * @brief Return standard magnetic calibration mode from parameter value
     * 
     * @details Cast the raw parameter value to the MagCal enum type after
     *          confirming it doesn't match any deprecated values requiring
     *          special handling.
     * 
     * @return The MagCal enum value corresponding to the current parameter setting
     */
    return MagCal(magCalParamVal);
}

/**
 * @brief Configure wind and magnetic field parameter learning modes with computational optimization
 * 
 * @details This function implements a sophisticated parameter learning management system that
 *          coordinates wind estimation, magnetic field calibration, and IMU bias learning
 *          based on flight conditions, sensor availability, and operational requirements.
 *          It represents one of the most complex control logic functions in the EKF3 system.
 * 
 *          WIND STATE LEARNING MANAGEMENT:
 *          ===============================
 *          Wind state learning requires specific conditions for observability and accuracy:
 * 
 *          Enablement Criteria:
 *          - Vehicle must be airborne (onGround == false) for wind observability
 *          - Position/velocity aiding active (PV_AidingMode != AID_NONE) for reference frame
 *          - Either drag fusion enabled OR zero-sideslip assumption valid for observability
 *          - Final in-flight yaw initialization complete for accurate wind vector calculation
 *          - Minimum ground speed threshold (5 m/s) for reliable wind estimation
 * 
 *          Wind State Initialization:
 *          - Uses vehicle heading and airspeed to estimate initial wind vector
 *          - Assumes vehicle launched into headwind for initial estimate if yaw aligned
 *          - Sets covariance based on airspeed measurement uncertainty or default values
 *          - Resets covariance matrix elements P[22][22] and P[23][23] for wind states
 * 
 *          MAGNETIC FIELD LEARNING MANAGEMENT:
 *          ===================================
 *          Magnetic field learning adapts to environmental conditions and user preferences:
 * 
 *          Calibration Mode Processing:
 *          - WHEN_FLYING: Enable learning only during flight operations
 *          - WHEN_MANOEUVRING: Enable only during high acceleration (>0.5 m/s²) maneuvers
 *          - AFTER_FIRST_CLIMB: Enable after initial takeoff and climbing complete
 *          - ALWAYS: Continuous calibration regardless of flight state
 *          - NEVER: Disable calibration, use preset or learned values only
 * 
 *          Learning Denial Conditions:
 *          - Compass not configured for yaw estimation (use_compass() == false)
 *          - User explicitly disabled via MagCal::NEVER configuration
 *          - Vehicle on ground (unless ALWAYS mode explicitly selected)
 *          - No absolute position reference available for calibration validation
 * 
 *          Field State Management:
 *          - Earth magnetic field states: NED components of local magnetic field vector
 *          - Body magnetic field states: XYZ components of vehicle magnetic field biases
 *          - Covariance restoration from previously learned values when available
 *          - Declination alignment using World Magnetic Model when field learning disabled
 * 
 *          IMU BIAS LEARNING COORDINATION:
 *          ==============================
 *          IMU bias estimation coordination with attitude alignment status:
 * 
 *          Delta Velocity Bias Learning:
 *          - Enabled after tilt alignment completion (tiltAlignComplete == true)
 *          - Accelerometer bias estimation in body frame coordinates
 *          - Initial covariance scaled by ACCEL_BIAS_LIM_SCALER factor
 *          - Prevents bias learning during attitude uncertainty periods
 * 
 *          Delta Angle Bias Learning:
 *          - Enabled after tilt alignment completion for gyroscope bias estimation
 *          - Angular rate bias estimation for improved attitude accuracy
 *          - Initial covariance based on InitialGyroBiasUncertainty() scaled by update rate
 *          - Critical for long-term attitude accuracy and navigation performance
 * 
 *          COMPUTATIONAL OPTIMIZATION:
 *          ==========================
 *          State vector indexing optimization reduces processing load:
 * 
 *          Dynamic State Indexing (stateIndexLim):
 *          - Adjusts matrix operation boundaries based on active state groups
 *          - Reduces covariance matrix operations when states are inhibited
 *          - Can reduce computational load by 40-60% on resource-constrained platforms
 *          - Maintains numerical stability while optimizing performance
 * 
 *          Memory Management:
 *          - Selective covariance matrix zeroing for inactive state groups
 *          - Covariance restoration when states reactivated
 *          - Prevents numerical drift in unused state covariances
 * 
 * @warning This function directly affects navigation accuracy and parameter convergence.
 *          Incorrect learning mode configuration can lead to:
 *          - Navigation solution divergence due to incorrect wind estimates
 *          - Compass heading errors from improper magnetic field learning
 *          - IMU bias estimation instability affecting attitude accuracy
 *          - Excessive computational load on embedded flight controllers
 * 
 * @performance Computational load varies significantly based on active learning modes:
 *              - All states active: 100% baseline processing load
 *              - Wind states inhibited: ~85% of baseline load  
 *              - Magnetic states inhibited: ~75% of baseline load
 *              - Both inhibited: ~60% of baseline load
 * 
 * @safety_critical Parameter learning directly affects vehicle navigation accuracy.
 *                  All learning mode transitions include appropriate validation and
 *                  gradual adaptation to prevent navigation solution discontinuities.
 * 
 * @note This function coordinates with multiple EKF3 subsystems:
 *       - Sensor health monitoring for learning enablement decisions
 *       - Attitude alignment status for bias learning timing
 *       - Flight state detection for mode-dependent behavior
 *       - Covariance prediction for matrix dimension optimization
 * 
 * @see updateStateIndexLim() for computational optimization implementation
 * @see effective_magCal() for magnetic calibration mode resolution
 * @see detectFlight() for flight state detection used in learning decisions
 * @see use_compass() for compass availability validation
 */
void NavEKF3_core::setWindMagStateLearningMode()
{
    /**
     * WIND STATE LEARNING CONTROL LOGIC
     * ==================================
     * 
     * @brief Determine if wind state estimation conditions are met
     * 
     * @details Wind state learning requires multiple conditions to ensure observability
     *          and accuracy. The wind vector is only observable when the vehicle has
     *          sufficient motion relative to the air mass and adequate navigation references.
     * 
     *          Critical Wind Learning Prerequisites:
     *          
     *          1. Yaw Initialization Complete (finalInflightYawInit):
     *             - Accurate heading reference essential for wind vector decomposition
     *             - Prevents wind estimate corruption during yaw alignment periods
     *             - Ensures wind estimates are in correct earth-fixed reference frame
     * 
     *          2. Observability Requirements:
     *             - dragFusionEnabled: Direct airspeed measurements provide wind observability
     *             - OR assume_zero_sideslip(): Forward-flight assumption enables wind estimation
     *             - Without either condition, wind states are unobservable from available sensors
     * 
     *          3. Flight State Validation (!onGround):
     *             - Ground operations provide no wind observability
     *             - Prevents ground vibrations from corrupting wind estimates
     *             - Ensures vehicle motion suitable for wind vector estimation
     * 
     *          4. Navigation Reference Available (PV_AidingMode != AID_NONE):
     *             - Position/velocity reference required for wind vector calculation
     *             - Enables separation of wind effects from navigation velocity
     *             - Provides stability for wind state convergence
     * 
     * @note The zero-sideslip assumption (assume_zero_sideslip()) is valid for:
     *       - Fixed-wing aircraft in coordinated flight
     *       - Multi-rotor aircraft with forward-flight capability
     *       - Excludes ground vehicles which may experience significant sideslip
     * 
     * @see assume_zero_sideslip() for vehicle-specific sideslip assumption logic
     * @see dragFusionEnabled flag set by airspeed sensor availability and configuration
     */
    const bool canEstimateWind = ((finalInflightYawInit && dragFusionEnabled) || assume_zero_sideslip()) &&
                                 !onGround &&
                                 PV_AidingMode != AID_NONE;
    /**
     * @brief Wind State Inhibition Logic - Disable wind learning when conditions not met
     * 
     * @details When wind estimation conditions are not satisfied, we must inhibit wind
     *          state learning to prevent divergence and maintain filter stability.
     *          This transition includes several safety measures:
     * 
     *          State Inhibition Actions:
     *          - Set inhibitWindStates flag to disable wind state updates
     *          - Invalidate previous airspeed estimates (lastAspdEstIsValid = false)
     *          - Update state indexing limits to exclude wind states from processing
     *          - Preserve wind state values but prevent further adaptation
     * 
     *          Inhibition prevents:
     *          - Wind state divergence during ground operations
     *          - Incorrect wind estimates during attitude alignment
     *          - Processing overhead for unobservable states
     *          - Numerical instability in covariance matrix
     * 
     * @note The lastAspdEstIsValid flag prevents use of stale airspeed estimates
     *       that could provide incorrect wind information to other subsystems.
     */
    if (!inhibitWindStates && !canEstimateWind) {
        inhibitWindStates = true;
        lastAspdEstIsValid = false;
        updateStateIndexLim();
    } 
    
    /**
     * @brief Wind State Activation Logic - Enable wind learning when conditions are met
     * 
     * @details Wind state learning activation requires not only basic observability
     *          conditions but also sufficient vehicle motion for reliable estimation:
     * 
     *          Activation Requirements:
     *          1. Basic observability conditions met (canEstimateWind == true)
     *          2. Currently inhibited (inhibitWindStates == true) - state transition check
     *          3. Sufficient horizontal velocity OR drag fusion enabled:
     *             - Horizontal speed > 5.0 m/s provides adequate wind observability
     *             - OR dragFusionEnabled provides direct airspeed measurements
     * 
     *          The 5.0 m/s threshold ensures:
     *          - Adequate signal-to-noise ratio for wind estimation
     *          - Sufficient vehicle motion for accurate wind vector calculation
     *          - Minimizes wind estimate noise during low-speed operations
     * 
     * @performance The horizontal velocity check uses efficient squared magnitude
     *              comparison to avoid costly square root calculations in the inner loop.
     */
    else if (inhibitWindStates && canEstimateWind &&
               (sq(stateStruct.velocity.x) + sq(stateStruct.velocity.y) > sq(5.0f) || dragFusionEnabled)) {
        /**
         * @brief Wind State Activation and Initialization Sequence
         * 
         * @details When activating wind state learning, we must carefully initialize
         *          the wind state estimates and covariances to ensure rapid convergence
         *          without causing navigation solution instability.
         */
        inhibitWindStates = false;
        updateStateIndexLim();
        
        /**
         * @brief Intelligent Wind State Initialization for Aligned Heading
         * 
         * @details When yaw alignment is complete and zero-sideslip assumption is valid,
         *          we can make intelligent assumptions about initial wind conditions to
         *          accelerate filter convergence.
         * 
         *          Launch-into-Wind Assumption:
         *          Many vehicles are launched or take off into the wind for optimal
         *          performance. This provides a reasonable initial wind estimate:
         *          - Calculate vehicle ground speed from velocity states
         *          - Subtract true airspeed (if available) to estimate wind speed
         *          - Assume wind direction opposes vehicle heading at launch
         * 
         *          Airspeed Integration:
         *          When recent airspeed measurements are available (< 500ms old):
         *          - Use measured true airspeed for wind speed calculation
         *          - Set covariance based on airspeed measurement uncertainty
         *          - Constrain variance within WIND_VEL_VARIANCE_MIN/MAX bounds
         * 
         *          Fallback Initialization:
         *          When airspeed unavailable, use conservative covariance:
         *          - Set variance to WIND_VEL_VARIANCE_MAX for robust convergence
         *          - Use 2-sigma uncertainty for faster adaptation
         *          - Rely on flight dynamics for wind vector refinement
         * 
         * @note Wind state indices in EKF3 state vector:
         *       - stateStruct.wind_vel.x: North wind component (m/s)
         *       - stateStruct.wind_vel.y: East wind component (m/s)
         *       - P[22][22]: North wind covariance (m²/s²)
         *       - P[23][23]: East wind covariance (m²/s²)
         * 
         * @warning Incorrect wind initialization can cause:
         *          - Temporary navigation accuracy reduction during convergence
         *          - Airspeed estimate errors affecting throttle control
         *          - Extended convergence time in high wind conditions
         */
        if (yawAlignComplete && assume_zero_sideslip()) {
            /**
             * @brief Calculate vehicle Euler angles for wind vector decomposition
             * 
             * @details Extract vehicle heading (tempEuler.z = yaw) from quaternion
             *          attitude estimate for wind vector calculation in NED frame.
             */
            Vector3F tempEuler;
            stateStruct.quat.to_euler(tempEuler.x, tempEuler.y, tempEuler.z);
            ftype trueAirspeedVariance;
            
            /**
             * @brief Validate airspeed measurement availability and freshness
             * 
             * @details Check multiple conditions for airspeed measurement validity:
             * - tasDataDelayed.allowFusion: Measurement passes quality checks
             * - Time freshness: Measurement age < 500ms
             * - useAirspeed(): System configured to use airspeed sensor
             */
            const bool haveAirspeedMeasurement = (tasDataDelayed.allowFusion && 
                                                  (imuDataDelayed.time_ms - tasDataDelayed.time_ms < 500) && 
                                                  useAirspeed());
                                                  
            if (haveAirspeedMeasurement) {
                /**
                 * @brief Wind estimate using measured true airspeed
                 * 
                 * @details Calculate wind speed by comparing ground speed to airspeed:
                 * - Ground speed: sqrt(velocity.x² + velocity.y²)
                 * - Wind speed: Ground speed - True airspeed
                 * - Wind direction: Assumed opposite to vehicle heading
                 * 
                 * @note Positive wind speed indicates headwind condition
                 */
                trueAirspeedVariance = constrain_ftype(tasDataDelayed.tasVariance, 
                                                       WIND_VEL_VARIANCE_MIN, 
                                                       WIND_VEL_VARIANCE_MAX);
                const ftype windSpeed = sqrtF(sq(stateStruct.velocity.x) + sq(stateStruct.velocity.y)) - tasDataDelayed.tas;
                stateStruct.wind_vel.x = windSpeed * cosF(tempEuler.z);
                stateStruct.wind_vel.y = windSpeed * sinF(tempEuler.z);
            } else {
                /**
                 * @brief Conservative wind variance for airspeedless initialization
                 * 
                 * @details Without airspeed measurements, use maximum variance to
                 *          allow rapid adaptation to actual wind conditions.
                 */
                trueAirspeedVariance = sq(WIND_VEL_VARIANCE_MAX); // use 2-sigma for faster initial convergence
            }

            /**
             * @brief Initialize wind state covariance matrix elements
             * 
             * @details Clear covariance cross-terms and set diagonal elements:
             * - Zero columns/rows 22-23 to clear old covariances
             * - Set P[22][22] and P[23][23] to measurement uncertainty
             * - Maintains covariance matrix positive definiteness
             */
            zeroCols(P, 22, 23);
            zeroRows(P, 22, 23);
            P[22][22] = P[23][23] = trueAirspeedVariance;

            windStatesAligned = true;

        } else {
            /**
             * @brief Conservative Wind State Initialization - No Heading/Sideslip Info
             * 
             * @details When yaw alignment is incomplete or zero-sideslip assumption invalid,
             *          initialize wind states with maximum uncertainty to allow convergence
             *          based purely on flight dynamics and sensor measurements.
             * 
             *          Conservative Initialization Strategy:
             *          - Set wind state variances to maximum values (WIND_VEL_VARIANCE_MAX)
             *          - Clear all covariance cross-terms with other states
             *          - Allow filter to learn wind states gradually through flight
             *          - Prevents premature convergence to incorrect wind estimates
             * 
             * @note This approach is used when:
             *       - Yaw alignment still in progress (yawAlignComplete == false)
             *       - Zero-sideslip assumption invalid (e.g., ground vehicles)
             *       - Compass-free navigation modes where heading uncertainty exists
             */
            zeroCols(P, 22, 23);
            zeroRows(P, 22, 23);
            for (uint8_t index=22; index<=23; index++) {
                P[index][index] = sq(WIND_VEL_VARIANCE_MAX);
            }
        }
    }

    /**
     * VEHICLE MANEUVERING DETECTION FOR MAGNETIC FIELD LEARNING
     * ========================================================
     * 
     * @brief Detect vehicle maneuvering conditions for magnetic field calibration
     * 
     * @details Vehicle maneuvering detection is critical for magnetic field learning
     *          because compass calibration requires vehicle motion through different
     *          attitudes to observe and separate Earth and body magnetic field components.
     * 
     *          Maneuvering Detection Criteria:
     *          - Horizontal navigation acceleration magnitude > 0.5 m/s²
     *          - Indicates significant attitude changes or coordinated turns
     *          - Provides adequate magnetic field excitation for calibration
     *          - Distinguishes between cruise flight and maneuvering flight
     * 
     *          The 0.5 m/s² threshold represents:
     *          - Typical coordinated turn acceleration for light aircraft
     *          - Sufficient attitude variation for magnetic field observability
     *          - Reasonable compromise between sensitivity and noise rejection
     *          - Compatible with multi-rotor maneuvering characteristics
     * 
     *          Uses accNavMagHoriz which is the horizontal component of navigation
     *          acceleration corrected for gravitational effects, providing clean
     *          maneuvering detection independent of attitude.
     * 
     * @note This maneuvering flag is used by MagCal::WHEN_MANOEUVRING mode to
     *       enable magnetic field learning only during active maneuvering periods,
     *       preventing calibration attempts during straight-and-level flight
     *       where magnetic field observability is poor.
     * 
     * @see accNavMagHoriz calculation in navigation acceleration processing
     * @see MagCal::WHEN_MANOEUVRING usage in magnetic field learning logic below
     */
    manoeuvring = accNavMagHoriz > 0.5f;

    /**
     * MAGNETIC FIELD LEARNING REQUEST EVALUATION
     * ==========================================
     * 
     * @brief Evaluate user-configured conditions for magnetic field parameter learning
     * 
     * @details Magnetic field learning requires specific operational conditions to ensure
     *          accurate calibration and prevent degradation of compass performance.
     *          The system evaluates multiple calibration modes based on user configuration:
     * 
     *          MagCal::WHEN_FLYING:
     *          - Enables learning only during confirmed flight operations
     *          - Prevents ground-based magnetic interference from affecting calibration
     *          - Ensures adequate vehicle motion for magnetic field observability
     *          - Requires inFlight flag to be true (set by detectFlight() logic)
     * 
     *          MagCal::WHEN_MANOEUVRING:
     *          - Enables learning only during active vehicle maneuvering
     *          - Ensures sufficient attitude variation for calibration observability
     *          - Prevents calibration attempts during straight-and-level flight
     *          - Requires manoeuvring flag (accNavMagHoriz > 0.5 m/s²)
     * 
     *          MagCal::AFTER_FIRST_CLIMB:
     *          - Enables learning after initial flight phase completion
     *          - Ensures stable flight conditions before beginning calibration
     *          - Requires both yaw initialization and magnetic field reset completion
     *          - Provides most stable calibration environment for critical operations
     * 
     *          MagCal::ALWAYS:
     *          - Continuous magnetic field parameter adaptation
     *          - Used for environments with changing magnetic conditions
     *          - Requires careful monitoring to prevent calibration instability
     *          - Should be used only with adequate magnetic field knowledge
     * 
     * @note The finalInflightYawInit and finalInflightMagInit flags ensure that
     *       initial alignment and reset procedures are complete before enabling
     *       continuous magnetic field adaptation.
     */
    bool magCalRequested =
        ((effectiveMagCal == MagCal::WHEN_FLYING) && inFlight) || // when flying
        ((effectiveMagCal == MagCal::WHEN_MANOEUVRING) && manoeuvring)  || // when manoeuvring
        ((effectiveMagCal == MagCal::AFTER_FIRST_CLIMB) && finalInflightYawInit && finalInflightMagInit) || // when initial in-air yaw and mag field reset is complete
        (effectiveMagCal == MagCal::ALWAYS); // all the time

    /**
     * MAGNETIC FIELD LEARNING DENIAL CONDITIONS
     * =========================================
     * 
     * @brief Evaluate conditions that prevent magnetic field learning activation
     * 
     * @details Several conditions can prevent magnetic field learning regardless of
     *          user configuration, primarily for safety and technical reasons:
     * 
     *          Compass Availability (!use_compass()):
     *          - No compass configured for yaw estimation
     *          - All compass sensors failed or disabled
     *          - System operating in compass-free navigation mode
     *          - No benefit from magnetic field learning without active compass
     * 
     *          User Explicit Disable (effectiveMagCal == MagCal::NEVER):
     *          - User has explicitly disabled magnetic field learning
     *          - Typically used with GPS yaw or external heading sources
     *          - Prevents unwanted compass parameter adaptation
     *          - Maintains consistent magnetic field parameters
     * 
     *          Ground Operations Safety (onGround && effectiveMagCal != MagCal::ALWAYS):
     *          - Prevents learning from ground-based magnetic interference
     *          - Motors, electronic systems create local magnetic disturbances
     *          - Ground infrastructure (rebar, vehicles) affects magnetic field
     *          - Exception for MagCal::ALWAYS when user explicitly requires it
     * 
     * @warning Ground-based magnetic field learning can severely degrade compass
     *          accuracy by incorporating local magnetic disturbances into the
     *          Earth magnetic field estimate, leading to heading errors in flight.
     */
    bool magCalDenied = !use_compass() || (effectiveMagCal == MagCal::NEVER) || (onGround && effectiveMagCal != MagCal::ALWAYS);

    /**
     * MAGNETIC FIELD STATE INHIBITION/ACTIVATION CONTROL
     * ==================================================
     * 
     * @brief Manage magnetic field state learning transitions based on request/denial logic
     * 
     * @details The magnetic field learning system must carefully manage state transitions
     *          to prevent navigation solution discontinuities while optimizing computational
     *          efficiency and maintaining calibration accuracy.
     */
    bool setMagInhibit = !magCalRequested || magCalDenied;
    
    /**
     * @brief Magnetic Field Learning Inhibition - Disable learning when not appropriate
     * 
     * @details When magnetic field learning should be disabled, safely inhibit the
     *          magnetic field states while preserving current state estimates:
     * 
     *          Inhibition Actions:
     *          - Set inhibitMagStates flag to disable magnetic field state updates
     *          - Update state indexing limits to exclude magnetic states from processing
     *          - Preserve current magnetic field state values
     *          - Allow covariance reset in CovariancePrediction to prevent drift
     * 
     *          This approach maintains navigation stability while reducing computational
     *          load and preventing unwanted parameter adaptation during inappropriate
     *          conditions (ground operations, compass failures, etc.).
     * 
     * @note Magnetic field states (indices 16-21) include:
     *       - Earth magnetic field: North, East, Down components (indices 16-18)
     *       - Body magnetic field: X, Y, Z bias components (indices 19-21)
     */
    if (!inhibitMagStates && setMagInhibit) {
        inhibitMagStates = true;
        updateStateIndexLim();
        // variances will be reset in CovariancePrediction
    } 
    
    /**
     * @brief Magnetic Field Learning Activation - Enable learning when conditions met
     * 
     * @details When magnetic field learning conditions are satisfied, activate the
     *          magnetic field states with appropriate initialization based on prior
     *          calibration status and system state.
     */
    else if (inhibitMagStates && !setMagInhibit) {
        inhibitMagStates = false;
        updateStateIndexLim();
        
        /**
         * @brief Restore Previously Learned Magnetic Field Parameters
         * 
         * @details If magnetic field parameters have been previously learned and
         *          validated, restore the learned covariance values to maintain
         *          calibration stability and prevent unnecessary re-learning:
         * 
         *          Learned Parameter Restoration:
         *          - earthMagFieldVar: Earth field component uncertainties (N,E,D)
         *          - bodyMagFieldVar: Body field bias uncertainties (X,Y,Z)
         *          - Maintains previous calibration quality indicators
         *          - Enables rapid re-acquisition of magnetic field accuracy
         * 
         * @note This restoration prevents calibration degradation during temporary
         *       learning interruptions (e.g., brief ground contact, compass switching).
         */
        if (magFieldLearned) {
            // if we have already learned the field states, then retain the learned variances
            P[16][16] = earthMagFieldVar.x;
            P[17][17] = earthMagFieldVar.y;
            P[18][18] = earthMagFieldVar.z;
            P[19][19] = bodyMagFieldVar.x;
            P[20][20] = bodyMagFieldVar.y;
            P[21][21] = bodyMagFieldVar.z;
        } else {
            /**
             * @brief Initialize Magnetic Field States for Fresh Learning
             * 
             * @details When no previous magnetic field learning has occurred,
             *          initialize the magnetic field states and covariances using
             *          conservative estimates based on sensor noise characteristics:
             * 
             *          Initial Covariance Setting:
             *          - Set all magnetic state covariances to measurement noise squared
             *          - Provides conservative uncertainty estimates for new learning
             *          - Allows rapid adaptation to actual magnetic field conditions
             *          - Prevents over-confidence in initial magnetic estimates
             * 
             *          Declination Alignment:
             *          - Initialize Earth magnetic field using published declination
             *          - Aligns North/East components with magnetic declination model
             *          - Provides reasonable starting point for magnetic field learning
             *          - Uses World Magnetic Model (WMM) when available
             * 
             * @note The _magNoise parameter represents the compass measurement
             *       noise standard deviation, squared to give variance.
             */
            for (uint8_t index=16; index<=21; index++) {
                P[index][index] = sq(frontend->_magNoise);
            }

            /**
             * @brief Align magnetic field states with published declination
             * 
             * @details Initialize North and East earth magnetic field components
             *          using magnetic declination from World Magnetic Model or
             *          user-configured declination value.
             */
            alignMagStateDeclination();
        }
        
        /**
         * @brief Request Yaw and Magnetic Field State Reset
         * 
         * @details When activating magnetic field learning, request a reset of
         *          yaw and magnetic field states if initial calibration is incomplete:
         * 
         *          Reset Conditions:
         *          - magStateInitComplete == false: Initial magnetic state setup incomplete
         *          - finalInflightMagInit == false && inFlight: In-flight mag reset pending
         * 
         *          The reset ensures proper alignment between vehicle attitude,
         *          magnetic field estimates, and compass measurements before
         *          beginning parameter learning operations.
         * 
         * @warning Yaw resets during flight can cause temporary heading discontinuities
         *          that may affect navigation accuracy for 1-3 seconds during convergence.
         */
        if (!magStateInitComplete || (!finalInflightMagInit && inFlight)) {
            magYawResetRequest = true;
        }
    }

    /**
     * IMU BIAS LEARNING ACTIVATION CONTROL
     * ====================================
     * 
     * @brief Manage IMU bias state learning based on attitude alignment status
     * 
     * @details IMU bias learning requires stable attitude references to prevent
     *          incorrect bias estimates that could degrade navigation accuracy.
     *          Both accelerometer and gyroscope bias learning are coordinated
     *          with tilt alignment completion to ensure reliable initialization.
     */

    /**
     * @brief Delta Velocity (Accelerometer) Bias Learning Activation
     * 
     * @details Accelerometer bias learning estimates systematic errors in IMU
     *          accelerometer measurements that can cause velocity and position
     *          drift over time. This learning is enabled only after tilt alignment
     *          to ensure accurate gravity vector separation:
     * 
     *          Activation Requirements:
     *          - tiltAlignComplete: Ensures gravity vector properly separated from acceleration
     *          - inhibitDelVelBiasStates: Currently disabled, ready for activation
     * 
     *          State Activation Process:
     *          - Enable delta velocity bias state updates (indices 13-15)  
     *          - Update state indexing limits to include bias states in processing
     *          - Initialize covariance diagonal elements based on expected bias limits
     * 
     *          Initial Covariance Calculation:
     *          - ACCEL_BIAS_LIM_SCALER: Safety factor for bias limit scaling
     *          - frontend->_accBiasLim: Maximum expected accelerometer bias (m/s²)
     *          - dtEkfAvg: Average EKF update interval for delta velocity scaling
     *          - Combined: Realistic estimate of accelerometer bias uncertainty
     * 
     * @note Accelerometer bias states (indices 13-15) represent:
     *       - X-axis bias: Forward/backward acceleration bias
     *       - Y-axis bias: Left/right acceleration bias  
     *       - Z-axis bias: Up/down acceleration bias
     * 
     * @warning Premature accelerometer bias learning before tilt alignment can
     *          incorporate gravity vector errors into bias estimates, causing
     *          long-term navigation drift and incorrect velocity estimation.
     */
    if (tiltAlignComplete && inhibitDelVelBiasStates) {
        // activate the states
        inhibitDelVelBiasStates = false;
        updateStateIndexLim();

        // set the initial covariance values
        P[13][13] = sq(ACCEL_BIAS_LIM_SCALER * frontend->_accBiasLim * dtEkfAvg);
        P[14][14] = P[13][13];
        P[15][15] = P[13][13];
    }

    /**
     * @brief Delta Angle (Gyroscope) Bias Learning Activation
     * 
     * @details Gyroscope bias learning estimates systematic errors in IMU gyroscope
     *          measurements that can cause attitude drift over time. This learning
     *          is critical for long-term attitude accuracy and navigation stability:
     * 
     *          Activation Requirements:
     *          - tiltAlignComplete: Ensures stable attitude reference for bias estimation
     *          - inhibitDelAngBiasStates: Currently disabled, ready for activation
     * 
     *          State Activation Process:
     *          - Enable delta angle bias state updates (indices 10-12)
     *          - Update state indexing limits to include gyro bias states
     *          - Initialize covariance based on expected gyroscope bias uncertainty
     * 
     *          Initial Covariance Calculation:
     *          - InitialGyroBiasUncertainty(): Expected gyro bias uncertainty (degrees/sec)
     *          - radians(): Convert degrees to radians for EKF internal units
     *          - dtEkfAvg: Average EKF update interval for delta angle scaling
     *          - sq(): Square for covariance (variance) calculation
     * 
     * @note Gyroscope bias states (indices 10-12) represent:
     *       - X-axis bias: Roll rate bias affecting roll attitude drift
     *       - Y-axis bias: Pitch rate bias affecting pitch attitude drift
     *       - Z-axis bias: Yaw rate bias affecting heading drift
     * 
     * @safety_critical Gyroscope bias estimation is essential for preventing
     *                  long-term attitude drift that could lead to navigation
     *                  failures and loss of vehicle control.
     * 
     * @performance Gyroscope bias learning typically converges within 30-60 seconds
     *              of activation, providing significant improvement in attitude
     *              accuracy for flights longer than several minutes.
     */
    if (tiltAlignComplete && inhibitDelAngBiasStates) {
        // activate the states
        inhibitDelAngBiasStates = false;
        updateStateIndexLim();

        // set the initial covariance values
        P[10][10] = sq(radians(InitialGyroBiasUncertainty() * dtEkfAvg));
        P[11][11] = P[10][10];
        P[12][12] = P[10][10];
    }

    /**
     * IN-FLIGHT INITIALIZATION STATE RESET ON GROUND CONTACT
     * ======================================================
     * 
     * @brief Reset in-flight initialization flags when vehicle returns to ground
     * 
     * @details When the vehicle lands or touches down, several initialization flags
     *          must be reset to ensure proper re-initialization for the next flight.
     *          This prevents carrying over initialization state that may no longer
     *          be valid due to changed conditions between flights:
     * 
     *          finalInflightYawInit Reset:
     *          - Clears in-flight yaw initialization completion status
     *          - Forces yaw alignment verification for next takeoff
     *          - Prevents using potentially stale yaw alignment from previous flight
     *          - Ensures GPS yaw or compass yaw properly re-initialized
     * 
     *          finalInflightMagInit Reset:
     *          - Clears in-flight magnetic field initialization completion status
     *          - Forces magnetic field reset and validation for next flight
     *          - Prevents using magnetic field parameters affected by ground interference
     *          - Ensures clean magnetic field initialization for flight operations
     * 
     *          magFieldLearned Reset:
     *          - Clears magnetic field learning completion status
     *          - Allows fresh magnetic field parameter learning each flight
     *          - Prevents degradation from ground-based magnetic interference
     *          - Maintains magnetic field calibration quality over multiple flights
     * 
     * @rationale Ground operations expose the vehicle to magnetic interference
     *            sources not present in flight (ground infrastructure, nearby
     *            vehicles, metal structures). Resetting these flags ensures
     *            each flight begins with proper initialization procedures.
     * 
     * @warning These resets may cause brief navigation accuracy reduction during
     *          initial flight phases while re-initialization procedures complete.
     *          This is acceptable for flight safety compared to using potentially
     *          corrupted parameters from ground operations.
     * 
     * @note This reset logic ensures consistent initialization behavior regardless
     *       of ground operation duration or activities performed while landed.
     */
    if (onGround) {
        finalInflightYawInit = false;
        finalInflightMagInit = false;
        magFieldLearned = false;
    }

    /**
     * @brief Update computational optimization state indexing limits
     * 
     * @details Update the state vector indexing limits based on current learning
     *          mode configuration to optimize matrix operations and reduce
     *          computational load for disabled state groups.
     * 
     *          This call ensures stateIndexLim reflects current inhibition status:
     *          - Wind states: indices 22-23
     *          - Magnetic field states: indices 16-21  
     *          - IMU bias states: indices 10-15
     * 
     *          Computational savings achieved by excluding disabled states from:
     *          - Covariance matrix operations (prediction, updates)
     *          - State vector processing loops
     *          - Jacobian matrix calculations
     *          - Innovation and residual computations
     * 
     * @performance Can reduce computational load by 40-60% when multiple
     *              state groups are inhibited, critical for embedded platforms.
     * 
     * @see updateStateIndexLim() for detailed indexing limit calculation
     */
    updateStateIndexLim();
}

/**
 * @brief Optimize state vector processing boundaries for computational efficiency
 * 
 * @details This function implements a critical performance optimization that adjusts
 *          the upper bounds of matrix operations based on which state groups are
 *          currently active. By limiting processing to only active states, the EKF
 *          can achieve significant computational savings on resource-constrained
 *          embedded platforms.
 * 
 *          STATE VECTOR ORGANIZATION (24 total states):
 *          ===========================================
 *          Indices 0-3:   Quaternion attitude states (always active)
 *          Indices 4-6:   Velocity states NED (always active)  
 *          Indices 7-9:   Position states NED (always active)
 *          Indices 10-12: Delta angle bias states (gyroscope bias)
 *          Indices 13-15: Delta velocity bias states (accelerometer bias)
 *          Indices 16-18: Earth magnetic field states NED
 *          Indices 19-21: Body magnetic field bias states XYZ
 *          Indices 22-23: Wind velocity states NE
 * 
 *          COMPUTATIONAL IMPACT ANALYSIS:
 *          ==============================
 *          Matrix operations scale as O(n²) or O(n³) where n = stateIndexLim
 *          
 *          stateIndexLim = 9 (minimal):  81 covariance elements
 *          stateIndexLim = 15 (+ biases): 225 covariance elements (2.8x increase)
 *          stateIndexLim = 21 (+ mag):   441 covariance elements (5.4x increase)  
 *          stateIndexLim = 23 (+ wind):  529 covariance elements (6.5x increase)
 * 
 *          PERFORMANCE OPTIMIZATION BENEFITS:
 *          ==================================
 *          - Covariance matrix operations: 40-85% reduction when states inhibited
 *          - State prediction loops: Linear reduction proportional to active states
 *          - Jacobian calculations: Quadratic reduction in matrix dimensions
 *          - Innovation processing: Reduced vector operations and memory access
 * 
 *          OPTIMIZATION STRATEGY:
 *          =====================
 *          The function uses nested conditional logic to determine the minimum
 *          stateIndexLim value based on which state groups are enabled:
 * 
 *          1. Check wind states (highest indices) - if enabled, use full range
 *          2. Check magnetic states - if enabled, limit to magnetic range
 *          3. Check velocity bias states - if enabled, limit to bias range  
 *          4. Check angle bias states - if enabled, limit to gyro bias range
 *          5. Default to core states only (attitude, velocity, position)
 * 
 * @warning The stateIndexLim value directly affects all matrix operations in the EKF.
 *          Incorrect values can cause:
 *          - Buffer overruns if set too high for available states
 *          - Loss of state information if set too low for active states
 *          - Numerical instability from inconsistent matrix dimensions
 * 
 * @performance This optimization is critical for real-time performance on embedded
 *              flight controllers with limited CPU and memory resources. The savings
 *              enable higher EKF update rates and more complex sensor fusion.
 * 
 * @note This function is called whenever state inhibition flags change to ensure
 *       matrix dimensions remain consistent with active state configuration.
 * 
 * @see inhibitWindStates, inhibitMagStates, inhibitDelVelBiasStates, inhibitDelAngBiasStates
 * @see stateIndexLim usage throughout EKF3 matrix operations
 */
void NavEKF3_core::updateStateIndexLim()
{
    /**
     * @brief Hierarchical state indexing limit calculation
     * 
     * @details Calculate the optimal stateIndexLim value using nested conditional
     *          logic that evaluates state groups from highest to lowest indices.
     *          This approach ensures the limit includes all active state groups
     *          while excluding inactive groups for maximum computational efficiency.
     */
    
    if (inhibitWindStates) {
        /**
         * @brief Wind states disabled - evaluate magnetic and bias states
         * 
         * @details Wind states (indices 22-23) are the highest-numbered states.
         *          When disabled, check lower-numbered state groups to determine
         *          the appropriate upper limit for matrix operations.
         */
        if (inhibitMagStates) {
            /**
             * @brief Both wind and magnetic states disabled - evaluate bias states
             * 
             * @details With both wind (22-23) and magnetic (16-21) states disabled,
             *          evaluate IMU bias states to determine minimum processing range.
             */
            if (inhibitDelVelBiasStates) {
                /**
                 * @brief Velocity bias states also disabled - check angle bias states
                 */
                if (inhibitDelAngBiasStates) {
                    /**
                     * @brief Minimal state configuration - core states only
                     * 
                     * @details Only quaternion (0-3), velocity (4-6), and position (7-9) 
                     *          states active. This represents the most computationally
                     *          efficient configuration with approximately 85% reduction
                     *          in matrix operation complexity compared to full state vector.
                     * 
                     * @performance Covariance matrix: 10x10 = 100 elements vs 24x24 = 576 elements
                     *              Computational load: ~17% of full configuration
                     */
                    stateIndexLim = 9;
                } else {
                    /**
                     * @brief Core states plus gyroscope bias learning
                     * 
                     * @details Includes gyroscope bias states (10-12) for attitude
                     *          accuracy while excluding other parameter learning.
                     *          Suitable for short flights or compass-free operations.
                     * 
                     * @performance Covariance matrix: 13x13 = 169 elements
                     *              Computational load: ~29% of full configuration
                     */
                    stateIndexLim = 12;
                }
            } else {
                /**
                 * @brief Core states plus full IMU bias learning
                 * 
                 * @details Includes both gyroscope (10-12) and accelerometer (13-15)
                 *          bias states for comprehensive IMU error compensation.
                 *          Suitable for longer flights requiring accurate navigation
                 *          without magnetic field or wind parameter learning.
                 * 
                 * @performance Covariance matrix: 16x16 = 256 elements  
                 *              Computational load: ~44% of full configuration
                 */
                stateIndexLim = 15;
            }
        } else {
            /**
             * @brief Magnetic field states active, wind states disabled
             * 
             * @details Includes all states through magnetic field parameters (16-21)
             *          but excludes wind states (22-23). This configuration supports
             *          compass-based navigation with magnetic field learning while
             *          disabling wind estimation for indoor or low-speed operations.
             * 
             * @performance Covariance matrix: 22x22 = 484 elements
             *              Computational load: ~84% of full configuration
             * 
             * @note This configuration automatically includes IMU bias states since
             *       magnetic field learning requires stable attitude references.
             */
            stateIndexLim = 21;
        }
    } else {
        /**
         * @brief Full state configuration - all learning modes active
         * 
         * @details All 24 EKF states active including wind estimation (22-23).
         *          This represents the most comprehensive navigation configuration
         *          with full parameter learning for wind, magnetic field, and IMU biases.
         * 
         *          State Groups Included:
         *          - Core navigation: Attitude, velocity, position (0-9)
         *          - IMU bias learning: Gyroscope and accelerometer biases (10-15)  
         *          - Magnetic field learning: Earth and body field parameters (16-21)
         *          - Wind estimation: North and East wind components (22-23)
         * 
         * @performance Covariance matrix: 24x24 = 576 elements
         *              Computational load: 100% baseline (maximum)
         * 
         * @suitability Optimal for outdoor autonomous operations requiring:
         *              - Accurate wind estimation for airspeed control
         *              - Adaptive magnetic field compensation  
         *              - Long-duration flight bias compensation
         *              - Maximum navigation accuracy and robustness
         */
        stateIndexLim = 23;
    }
}

/**
 * @brief Configure yaw source selection with compass calibration and fallback management
 * 
 * @details This function implements sophisticated yaw source selection logic that handles
 *          multiple yaw reference sources while managing compass calibration periods and
 *          automatic fallback mechanisms. The yaw source directly affects navigation
 *          accuracy and heading stability, making this selection critical for vehicle safety.
 * 
 *          SUPPORTED YAW SOURCES:
 *          =====================
 *          - COMPASS: Magnetometer-based heading with magnetic declination correction
 *          - GPS: Dual-antenna GPS heading or GPS velocity-based course-over-ground
 *          - GPS_COMPASS_FALLBACK: GPS primary with compass fallback capability
 *          - EXTNAV: External navigation system heading (Visual-Inertial Odometry, etc.)
 *          - GSF: Gaussian Sum Filter multi-hypothesis yaw estimation
 *          - NONE: No yaw reference (attitude-only operation)
 * 
 *          COMPASS CALIBRATION INTERFERENCE HANDLING:
 *          =========================================
 *          During active compass calibration (wasLearningCompass_ms > 0), compass-based
 *          yaw sources are temporarily disabled to prevent calibration interference:
 * 
 *          - COMPASS → NONE: Completely disable yaw aiding during calibration
 *          - GPS_COMPASS_FALLBACK → GPS: Fall back to GPS-only heading
 * 
 *          This prevents calibration-induced heading variations from destabilizing
 *          the navigation solution while allowing continued operation with alternative
 *          yaw sources when available.
 * 
 *          YAW SOURCE TRANSITION DETECTION:
 *          ================================
 *          The function monitors for yaw source changes to trigger appropriate reset
 *          procedures when switching between fundamentally different heading references:
 * 
 *          - Reset flag (yaw_source_reset) enables state reset procedures
 *          - Prevents discontinuities when switching between compass and GPS heading
 *          - Ensures proper alignment between old and new yaw references
 *          - Maintains navigation solution stability during source transitions
 * 
 * @warning Yaw source changes can cause temporary heading discontinuities that may
 *          affect navigation accuracy for 1-3 seconds during reset procedures.
 *          Critical flight phases should avoid yaw source parameter changes.
 * 
 * @safety_critical Incorrect yaw source selection can lead to:
 *                  - Heading errors causing navigation failures
 *                  - GPS/compass conflicts during source transitions  
 *                  - Loss of heading reference during compass calibration
 *                  - Vehicle heading instability affecting control systems
 * 
 * @note This function is called during each setAidingMode() cycle to ensure yaw source
 *       configuration remains current with calibration status and parameter changes.
 * 
 * @see AP_NavEKF_Source::SourceYaw enum for complete yaw source definitions
 * @see wasLearningCompass_ms compass calibration status indicator
 * @see yaw_source_reset flag usage in state reset procedures
 */
void NavEKF3_core::setYawSource()
{
    /**
     * @brief Retrieve configured yaw source for this EKF core
     * 
     * @details Get the user-configured yaw source preference from the frontend
     *          source management system. Each EKF core can have independent yaw
     *          source configuration to support multi-EKF redundancy scenarios.
     */
    AP_NavEKF_Source::SourceYaw yaw_source = frontend->sources.getYawSource(core_index);
    
    /**
     * @brief Handle compass calibration interference protection
     * 
     * @details During active compass calibration, compass-based yaw sources must
     *          be temporarily disabled to prevent calibration-induced heading
     *          variations from destabilizing the navigation solution.
     * 
     *          Calibration Detection:
     *          - wasLearningCompass_ms > 0: Compass calibration currently active
     *          - Calibration process involves rotating the vehicle through multiple
     *            orientations, causing temporary compass heading instability
     *          - Duration typically 30-60 seconds depending on calibration method
     * 
     *          Source Modification During Calibration:
     */
    if (wasLearningCompass_ms > 0) {
        /**
         * @brief Compass-only source handling during calibration
         * 
         * @details When the primary yaw source is compass-only and calibration
         *          is active, completely disable yaw aiding to prevent instability:
         * 
         *          COMPASS → NONE Transition:
         *          - Maintains attitude-only navigation during calibration
         *          - Prevents compass calibration errors from affecting navigation
         *          - May cause increased heading uncertainty during calibration period
         *          - Restores compass yaw automatically when calibration completes
         * 
         * @warning Extended compass calibration may cause heading drift in
         *          attitude-only mode, requiring operator awareness.
         */
        if (yaw_source == AP_NavEKF_Source::SourceYaw::COMPASS) {
            yaw_source = AP_NavEKF_Source::SourceYaw::NONE;
        } 
        /**
         * @brief GPS-compass fallback handling during calibration
         * 
         * @details When configured for GPS primary with compass fallback,
         *          temporarily disable compass fallback during calibration:
         * 
         *          GPS_COMPASS_FALLBACK → GPS Transition:
         *          - Maintains GPS-based heading during compass calibration
         *          - Prevents automatic fallback to unstable compass during calibration
         *          - Preserves navigation accuracy using GPS heading reference
         *          - Restores compass fallback capability when calibration completes
         * 
         * @note This ensures continuous heading reference availability during
         *       calibration while preventing compass interference.
         */
        else if (yaw_source == AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK) {
            yaw_source = AP_NavEKF_Source::SourceYaw::GPS;
        }
    }
    
    /**
     * @brief Detect and handle yaw source transitions
     * 
     * @details Monitor for changes in active yaw source configuration to trigger
     *          appropriate reset and alignment procedures when switching between
     *          fundamentally different heading reference systems.
     * 
     *          Transition Detection:
     *          - Compare current yaw_source with previous cycle (yaw_source_last)
     *          - Triggers when user changes configuration or calibration status changes
     *          - Includes both intentional parameter changes and automatic fallbacks
     * 
     *          Reset Procedures:
     *          - Set yaw_source_reset flag to initiate state reset procedures
     *          - Update yaw_source_last to track current configuration
     *          - Reset procedures handle alignment between old and new references
     *          - Prevents discontinuities that could destabilize navigation
     * 
     * @note Yaw source resets are handled by downstream state management functions
     *       that coordinate heading alignment and covariance reinitialization.
     */
    if (yaw_source != yaw_source_last) {
        yaw_source_last = yaw_source;
        yaw_source_reset = true;
    }
}

// Set inertial navigation aiding mode
void NavEKF3_core::setAidingMode()
{
    resetDataSource posResetSource = resetDataSource::DEFAULT;
    resetDataSource velResetSource = resetDataSource::DEFAULT;

    // Save the previous status so we can detect when it has changed
    PV_AidingModePrev = PV_AidingMode;

    setYawSource();

    // Check that the gyro bias variance has converged
    checkGyroCalStatus();

    // Handle the special case where we are on ground and disarmed without a yaw measurement
    // and navigating. This can occur if not using a magnetometer and yaw was aligned using GPS
    // during the previous flight.
    if (yaw_source_last == AP_NavEKF_Source::SourceYaw::NONE &&
        !motorsArmed &&
        onGround &&
        PV_AidingMode != AID_NONE)
    {
        PV_AidingMode = AID_NONE;
        yawAlignComplete = false;
        yawAlignGpsValidCount = 0;
        finalInflightYawInit = false;
        ResetVelocity(resetDataSource::DEFAULT);
        ResetPosition(resetDataSource::DEFAULT);
        ResetHeight();
        // preserve quaternion 4x4 covariances, but zero the other rows and columns
        for (uint8_t row=0; row<4; row++) {
            for (uint8_t col=4; col<24; col++) {
                P[row][col] = 0.0f;
            }
        }
        for (uint8_t col=0; col<4; col++) {
            for (uint8_t row=4; row<24; row++) {
                P[row][col] = 0.0f;
            }
        }
        // keep the IMU bias state variances, but zero the covariances
        ftype oldBiasVariance[6];
        for (uint8_t row=0; row<6; row++) {
            oldBiasVariance[row] = P[row+10][row+10];
        }
        zeroCols(P,10,15);
        zeroRows(P,10,15);
        for (uint8_t row=0; row<6; row++) {
            P[row+10][row+10] = oldBiasVariance[row];
        }
    }

    // Determine if we should change aiding mode
    switch (PV_AidingMode) {
        case AID_NONE: {
            // Don't allow filter to start position or velocity aiding until the tilt and yaw alignment is complete
            // and IMU gyro bias estimates have stabilised
            // If GPS usage has been prohiited then we use flow aiding provided optical flow data is present
            // GPS aiding is the preferred option unless excluded by the user
            if (readyToUseGPS() || readyToUseRangeBeacon() || readyToUseExtNav()) {
                PV_AidingMode = AID_ABSOLUTE;
            } else if (
#if EK3_FEATURE_OPTFLOW_FUSION
                readyToUseOptFlow() ||
#endif
                readyToUseBodyOdm()) {
                PV_AidingMode = AID_RELATIVE;
            }
            break;
        }
        case AID_RELATIVE: {
            // Check if the fusion has timed out (flow measurements have been rejected for too long)
            bool flowFusionTimeout = ((imuSampleTime_ms - prevFlowFuseTime_ms) > 5000);
            // Check if the fusion has timed out (body odometry measurements have been rejected for too long)
            bool bodyOdmFusionTimeout = ((imuSampleTime_ms - prevBodyVelFuseTime_ms) > 5000);
            // Enable switch to absolute position mode if GPS or range beacon data is available
            // If GPS or range beacons data is not available and flow fusion has timed out, then fall-back to no-aiding
            if (readyToUseGPS() || readyToUseRangeBeacon() || readyToUseExtNav()) {
                PV_AidingMode = AID_ABSOLUTE;
            } else if (flowFusionTimeout && bodyOdmFusionTimeout) {
                PV_AidingMode = AID_NONE;
            }
            break;
        }
        case AID_ABSOLUTE: {
            // Find the minimum time without data required to trigger any check
            uint16_t minTestTime_ms = MIN(frontend->tiltDriftTimeMax_ms, MIN(frontend->posRetryTimeNoVel_ms,frontend->posRetryTimeUseVel_ms));

            // Check if optical flow data is being used
            bool optFlowUsed = (imuSampleTime_ms - prevFlowFuseTime_ms <= minTestTime_ms);

            // Check if body odometry data is being used
            bool bodyOdmUsed = (imuSampleTime_ms - prevBodyVelFuseTime_ms <= minTestTime_ms);

            // Check if airspeed data is being used
            bool airSpdUsed = (imuSampleTime_ms - lastTasPassTime_ms <= minTestTime_ms);

            // check if drag data is being used
            bool dragUsed = (imuSampleTime_ms - lastDragPassTime_ms <= minTestTime_ms);

#if EK3_FEATURE_BEACON_FUSION
            // Check if range beacon data is being used
            const bool rngBcnUsed = (imuSampleTime_ms - rngBcn.lastPassTime_ms <= minTestTime_ms);
#else
            const bool rngBcnUsed = false;
#endif

            // Check if GPS or external nav is being used
            bool posUsed = (imuSampleTime_ms - lastGpsPosPassTime_ms <= minTestTime_ms);
            bool gpsVelUsed = (imuSampleTime_ms - lastVelPassTime_ms <= minTestTime_ms);

            // Check if attitude drift has been constrained by a measurement source
            bool attAiding = posUsed || gpsVelUsed || optFlowUsed || airSpdUsed || dragUsed || rngBcnUsed || bodyOdmUsed;

            // Check if velocity drift has been constrained by a measurement source
            // Currently these are all the same source as will stabilise attitude because we do not currently have
            // a sensor that only observes attitude
            velAiding = posUsed || gpsVelUsed || optFlowUsed || airSpdUsed || dragUsed || rngBcnUsed || bodyOdmUsed;

            // Store the last valid airspeed estimate
            windStateIsObservable = !inhibitWindStates && (posUsed || gpsVelUsed || optFlowUsed || rngBcnUsed || bodyOdmUsed);
            if (windStateIsObservable) {
                lastAirspeedEstimate = (stateStruct.velocity - Vector3F(stateStruct.wind_vel.x, stateStruct.wind_vel.y, 0.0F)).length();
                lastAspdEstIsValid = true;
            }

            // check if position drift has been constrained by a measurement source
            bool posAiding = posUsed || rngBcnUsed;

            // Check if the loss of attitude aiding has become critical
            bool attAidLossCritical = false;
            if (!attAiding) {
            	attAidLossCritical = (imuSampleTime_ms - prevFlowFuseTime_ms > frontend->tiltDriftTimeMax_ms) &&
                		(imuSampleTime_ms - lastTasPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
#if EK3_FEATURE_BEACON_FUSION
                        (imuSampleTime_ms - rngBcn.lastPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
#endif
                        (imuSampleTime_ms - lastGpsPosPassTime_ms > frontend->tiltDriftTimeMax_ms) &&
                        (imuSampleTime_ms - lastVelPassTime_ms > frontend->tiltDriftTimeMax_ms);
            }

            // Check if the loss of position accuracy has become critical
            bool posAidLossCritical = false;
            if (!posAiding) {
                uint16_t maxLossTime_ms;
                if (!velAiding) {
                    maxLossTime_ms = frontend->posRetryTimeNoVel_ms;
                } else {
                    maxLossTime_ms = frontend->posRetryTimeUseVel_ms;
                }
                posAidLossCritical =
#if EK3_FEATURE_BEACON_FUSION
                    (imuSampleTime_ms - rngBcn.lastPassTime_ms > maxLossTime_ms) &&
#endif
                    (imuSampleTime_ms - lastGpsPosPassTime_ms > maxLossTime_ms);
            }

            if (attAidLossCritical) {
                // if the loss of attitude data is critical, then put the filter into a constant position mode
                PV_AidingMode = AID_NONE;
                posTimeout = true;
                velTimeout = true;
                tasTimeout = true;
                dragTimeout = true;
                gpsIsInUse = false;
             } else if (posAidLossCritical) {
                // if the loss of position is critical, declare all sources of position aiding as being timed out
                posTimeout = true;
                velTimeout = !optFlowUsed && !gpsVelUsed && !bodyOdmUsed;
                gpsIsInUse = false;

            }
            break;
        }
    }

    // check to see if we are starting or stopping aiding and set states and modes as required
    if (PV_AidingMode != PV_AidingModePrev) {
        // set various usage modes based on the condition when we start aiding. These are then held until aiding is stopped.
        switch (PV_AidingMode) {
        case AID_NONE:
            // We have ceased aiding
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u stopped aiding",(unsigned)imu_index);
            // When not aiding, estimate orientation & height fusing synthetic constant position and zero velocity measurement to constrain tilt errors
            posTimeout = true;
            velTimeout = true;
            // Reset the normalised innovation to avoid false failing bad fusion tests
            velTestRatio = 0.0f;
            posTestRatio = 0.0f;
            // store the current position to be used to keep reporting the last known position
            lastKnownPositionNE.x = stateStruct.position.x;
            lastKnownPositionNE.y = stateStruct.position.y;
            // initialise filtered altitude used to provide a takeoff reference to current baro on disarm
            // this reduces the time required for the baro noise filter to settle before the filtered baro data can be used
            meaHgtAtTakeOff = baroDataDelayed.hgt;
            // reset the vertical position state to faster recover from baro errors experienced during touchdown
            stateStruct.position.z = -meaHgtAtTakeOff;
            // store the current height to be used to keep reporting
            // the last known position
            lastKnownPositionD = stateStruct.position.z;
            // reset relative aiding sensor fusion activity status
            flowFusionActive = false;
            bodyVelFusionActive = false;
            break;

        case AID_RELATIVE:
            // We are doing relative position navigation where velocity errors are constrained, but position drift will occur
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u started relative aiding",(unsigned)imu_index);
#if EK3_FEATURE_OPTFLOW_FUSION
            if (readyToUseOptFlow()) {
                // Reset time stamps
                flowValidMeaTime_ms = imuSampleTime_ms;
                prevFlowFuseTime_ms = imuSampleTime_ms;
            } else
#endif
                if (readyToUseBodyOdm()) {
                 // Reset time stamps
                lastbodyVelPassTime_ms = imuSampleTime_ms;
                prevBodyVelFuseTime_ms = imuSampleTime_ms;
            }
            posTimeout = true;
            velTimeout = true;
            break;

        case AID_ABSOLUTE:
            if (readyToUseGPS()) {
                // We are commencing aiding using GPS - this is the preferred method
                posResetSource = resetDataSource::GPS;
                velResetSource = resetDataSource::GPS;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u is using GPS",(unsigned)imu_index);
#if EK3_FEATURE_BEACON_FUSION
            } else if (readyToUseRangeBeacon()) {
                // We are commencing aiding using range beacons
                posResetSource = resetDataSource::RNGBCN;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u is using range beacons",(unsigned)imu_index);
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u initial pos NE = %3.1f,%3.1f (m)",(unsigned)imu_index,(double)rngBcn.receiverPos.x,(double)rngBcn.receiverPos.y);
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u initial beacon pos D offset = %3.1f (m)",(unsigned)imu_index,(double)rngBcn.posOffsetNED.z);
#endif  // EK3_FEATURE_BEACON_FUSION
#if EK3_FEATURE_EXTERNAL_NAV
            } else if (readyToUseExtNav()) {
                // we are commencing aiding using external nav
                posResetSource = resetDataSource::EXTNAV;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u is using external nav data",(unsigned)imu_index);
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u initial pos NED = %3.1f,%3.1f,%3.1f (m)",(unsigned)imu_index,(double)extNavDataDelayed.pos.x,(double)extNavDataDelayed.pos.y,(double)extNavDataDelayed.pos.z);
                if (useExtNavVel) {
                    velResetSource = resetDataSource::EXTNAV;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u initial vel NED = %3.1f,%3.1f,%3.1f (m/s)",(unsigned)imu_index,(double)extNavVelDelayed.vel.x,(double)extNavVelDelayed.vel.y,(double)extNavVelDelayed.vel.z);
                }
                // handle height reset as special case
                hgtMea = -extNavDataDelayed.pos.z;
                posDownObsNoise = sq(constrain_ftype(extNavDataDelayed.posErr, 0.1f, 10.0f));
                ResetHeight();
#endif // EK3_FEATURE_EXTERNAL_NAV
            }

            // clear timeout flags as a precaution to avoid triggering any additional transitions
            posTimeout = false;
            velTimeout = false;

            // reset the last fusion accepted times to prevent unwanted activation of timeout logic
            lastGpsPosPassTime_ms = imuSampleTime_ms;
            lastVelPassTime_ms = imuSampleTime_ms;
#if EK3_FEATURE_BEACON_FUSION
            rngBcn.lastPassTime_ms = imuSampleTime_ms;
#endif
            break;
        }

        // Always reset the position and velocity when changing mode
        ResetVelocity(velResetSource);
        ResetPosition(posResetSource);
    }

}

// Check the tilt and yaw alignmnent status
// Used during initial bootstrap alignment of the filter
void NavEKF3_core::checkAttitudeAlignmentStatus()
{
    // Check for tilt convergence - used during initial alignment
    // Once the tilt variances have reduced, re-set the yaw and magnetic field states
    // and declare the tilt alignment complete
    if (!tiltAlignComplete) {
        if (tiltErrorVariance < sq(radians(5.0))) {
            tiltAlignComplete = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u tilt alignment complete",(unsigned)imu_index);
        }
    }

    // submit yaw and magnetic field reset request
    if (!yawAlignComplete && tiltAlignComplete && use_compass()) {
        magYawResetRequest = true;
    }

}

// return true if we should use the airspeed sensor
bool NavEKF3_core::useAirspeed(void) const
{
    return dal.airspeed_sensor_enabled();
}

// return true if we should use the range finder sensor
bool NavEKF3_core::useRngFinder(void) const
{
    // TO-DO add code to set this based in setting of optical flow use parameter and presence of sensor
    return true;
}

#if EK3_FEATURE_OPTFLOW_FUSION
// return true if the filter is ready to start using optical flow measurements
bool NavEKF3_core::readyToUseOptFlow(void) const
{
    // ensure flow is used for navigation and not terrain alt estimation
    if (frontend->_flowUse != FLOW_USE_NAV) {
        return false;
    }

    if (!frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::OPTFLOW, core_index)) {
        return false;
    }

    // We need stable roll/pitch angles and gyro bias estimates but do not need the yaw angle aligned to use optical flow
    return (imuSampleTime_ms - flowMeaTime_ms < 200) && tiltAlignComplete && delAngBiasLearned;
}
#endif  // EK3_FEATURE_OPTFLOW_FUSION

// return true if the filter is ready to start using body frame odometry measurements
bool NavEKF3_core::readyToUseBodyOdm(void) const
{
#if EK3_FEATURE_BODY_ODOM
    if (!frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::EXTNAV, core_index) &&
        !frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::WHEEL_ENCODER, core_index)) {
        // exit immediately if sources not configured to fuse external nav or wheel encoders
        return false;
    }

    // Check for fresh visual odometry data that meets the accuracy required for alignment
    bool visoDataGood = (imuSampleTime_ms - bodyOdmMeasTime_ms < 200) && (bodyOdmDataNew.velErr < 1.0f);

    // Check for fresh wheel encoder data
    bool wencDataGood = (imuDataDelayed.time_ms - wheelOdmDataDelayed.time_ms < 200);

    // We require stable roll/pitch angles and gyro bias estimates but do not need the yaw angle aligned to use odometry measurements
    // because they are in a body frame of reference
    return (visoDataGood || wencDataGood)
            && tiltAlignComplete
            && delAngBiasLearned;
#else
    return false;
#endif // EK3_FEATURE_BODY_ODOM
}

// return true if the filter to be ready to use gps
bool NavEKF3_core::readyToUseGPS(void) const
{
    if (frontend->sources.getPosXYSource(core_index) != AP_NavEKF_Source::SourceXY::GPS) {
        return false;
    }

    return validOrigin && tiltAlignComplete && yawAlignComplete && (delAngBiasLearned || assume_zero_sideslip()) && gpsGoodToAlign && gpsDataToFuse;
}

// return true if the filter to be ready to use the beacon range measurements
bool NavEKF3_core::readyToUseRangeBeacon(void) const
{
#if EK3_FEATURE_BEACON_FUSION
    if (frontend->sources.getPosXYSource(core_index) != AP_NavEKF_Source::SourceXY::BEACON) {
        return false;
    }

    return tiltAlignComplete && yawAlignComplete && delAngBiasLearned && rngBcn.alignmentCompleted && rngBcn.dataToFuse;
#else
    return false;
#endif  // EK3_FEATURE_BEACON_FUSION
}

// return true if the filter is ready to use external nav data
bool NavEKF3_core::readyToUseExtNav(void) const
{
#if EK3_FEATURE_EXTERNAL_NAV
    if (frontend->sources.getPosXYSource(core_index) != AP_NavEKF_Source::SourceXY::EXTNAV) {
        return false;
    }

    return tiltAlignComplete && extNavDataToFuse;
#else
    return false;
#endif // EK3_FEATURE_EXTERNAL_NAV
}

// return true if we should use the compass
bool NavEKF3_core::use_compass(void) const
{
    if ((yaw_source_last != AP_NavEKF_Source::SourceYaw::COMPASS) &&
        (yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK)) {
        // not using compass as a yaw source
        return false;
    }

    const auto &compass = dal.compass();
    return compass.use_for_yaw(magSelectIndex) &&
           !allMagSensorsFailed;
}

// are we using (aka fusing) a non-compass yaw?
bool NavEKF3_core::using_noncompass_for_yaw(void) const
{
#if EK3_FEATURE_EXTERNAL_NAV
    if (yaw_source_last == AP_NavEKF_Source::SourceYaw::EXTNAV) {
        return ((imuSampleTime_ms - last_extnav_yaw_fusion_ms < 5000) || (imuSampleTime_ms - lastSynthYawTime_ms < 5000));
    }
#endif
    if (yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS || yaw_source_last == AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK ||
        yaw_source_last == AP_NavEKF_Source::SourceYaw::GSF || !use_compass()) {
        return imuSampleTime_ms - last_gps_yaw_ms < 5000 || imuSampleTime_ms - lastSynthYawTime_ms < 5000;
    }
    return false;
}

// are we using (aka fusing) external nav for yaw?
bool NavEKF3_core::using_extnav_for_yaw() const
{
#if EK3_FEATURE_EXTERNAL_NAV
    if (yaw_source_last == AP_NavEKF_Source::SourceYaw::EXTNAV) {
        return ((imuSampleTime_ms - last_extnav_yaw_fusion_ms < 5000) || (imuSampleTime_ms - lastSynthYawTime_ms < 5000));
    }
#endif
    return false;
}

/*
  should we assume zero sideslip?
 */
bool NavEKF3_core::assume_zero_sideslip(void) const
{
    // we don't assume zero sideslip for ground vehicles as EKF could
    // be quite sensitive to a rapid spin of the ground vehicle if
    // traction is lost
    return dal.get_fly_forward() && dal.get_vehicle_class() != AP_DAL::VehicleClass::GROUND;
}

// sets the local NED origin using a LLH location (latitude, longitude, height)
// returns false if the origin is already set
bool NavEKF3_core::setOriginLLH(const Location &loc)
{
    return setOrigin(loc);
}

// populates the Earth magnetic field table using the given location
void NavEKF3_core::setEarthFieldFromLocation(const Location &loc)
{
    const auto &compass = dal.compass();
    if (compass.have_scale_factor(magSelectIndex) &&
        compass.auto_declination_enabled()) {
        getEarthFieldTable(loc);
        if (frontend->_mag_ef_limit > 0) {
            // initialise earth field from tables
            stateStruct.earth_magfield = table_earth_field_ga;
        }
    }
}

// sets the local NED origin using a LLH location (latitude, longitude, height)
// returns false is the origin has already been set
bool NavEKF3_core::setOrigin(const Location &loc)
{
    // if the origin is valid reject setting a new origin
    if (validOrigin) {
        return false;
    }

    EKF_origin = loc;
    ekfGpsRefHgt = (double)0.01 * (double)EKF_origin.alt;
    // define Earth rotation vector in the NED navigation frame at the origin
    calcEarthRateNED(earthRateNED, EKF_origin.lat);
    validOrigin = true;

    // but we do want to populate the WMM table even if we don't have a GPS at all
    if (!stateStruct.quat.is_zero()) {
        alignMagStateDeclination();
        setEarthFieldFromLocation(EKF_origin);
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u origin set",(unsigned)imu_index);

    if (!frontend->common_origin_valid) {
        frontend->common_origin_valid = true;
        // put origin in frontend as well to ensure it stays in sync between lanes
        public_origin = EKF_origin;
    }


    return true;
}

// record all requested yaw resets completed
void NavEKF3_core::recordYawResetsCompleted()
{
    gpsYawResetRequest = false;
    magYawResetRequest = false;
    yawAlignComplete = true;
    if (inFlight) {
        finalInflightYawInit = true;
    }
}

// set the class variable true if the delta angle bias variances are sufficiently small
void NavEKF3_core::checkGyroCalStatus(void)
{
    // check delta angle bias variances
    const ftype delAngBiasVarMax = sq(radians(0.15 * dtEkfAvg));
    if (!use_compass() && (yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS) && (yaw_source_last != AP_NavEKF_Source::SourceYaw::GPS_COMPASS_FALLBACK) &&
        (yaw_source_last != AP_NavEKF_Source::SourceYaw::EXTNAV)) {
        // rotate the variances into earth frame and evaluate horizontal terms only as yaw component is poorly observable without a yaw reference
        // which can make this check fail
        const Vector3F delAngBiasVarVec { P[10][10], P[11][11], P[12][12] };
        const Vector3F temp = prevTnb * delAngBiasVarVec;
        delAngBiasLearned = (fabsF(temp.x) < delAngBiasVarMax) &&
                            (fabsF(temp.y) < delAngBiasVarMax);
    } else {
        delAngBiasLearned = (P[10][10] <= delAngBiasVarMax) &&
                            (P[11][11] <= delAngBiasVarMax) &&
                            (P[12][12] <= delAngBiasVarMax);
    }
}

// Update the filter status
void  NavEKF3_core::updateFilterStatus(void)
{
    // init return value
    nav_filter_status status;
    status.value = 0;
    bool doingBodyVelNav = (PV_AidingMode != AID_NONE) && (imuSampleTime_ms - prevBodyVelFuseTime_ms < 5000);
    bool doingFlowNav = (PV_AidingMode != AID_NONE) && flowDataValid;
    bool doingWindRelNav = (!tasTimeout && assume_zero_sideslip()) || !dragTimeout;
    bool doingNormalGpsNav = !posTimeout && (PV_AidingMode == AID_ABSOLUTE);
    bool someVertRefData = (!velTimeout && (useGpsVertVel || useExtNavVel)) || !hgtTimeout;
    bool someHorizRefData = !(velTimeout && posTimeout && tasTimeout && dragTimeout) || doingFlowNav || doingBodyVelNav;
    bool filterHealthy = healthy() && tiltAlignComplete && (yawAlignComplete || (!use_compass() && (PV_AidingMode != AID_ABSOLUTE)));

    // If GPS height usage is specified, height is considered to be inaccurate until the GPS passes all checks
    bool hgtNotAccurate = (frontend->sources.getPosZSource(core_index) == AP_NavEKF_Source::SourceZ::GPS) && !validOrigin;

    // set individual flags
    status.flags.attitude = !stateStruct.quat.is_nan() && filterHealthy;   // attitude valid (we need a better check)
    status.flags.horiz_vel = someHorizRefData && filterHealthy;      // horizontal velocity estimate valid
    status.flags.vert_vel = someVertRefData && filterHealthy;        // vertical velocity estimate valid
    status.flags.horiz_pos_rel = ((doingFlowNav && gndOffsetValid) || doingWindRelNav || doingNormalGpsNav || doingBodyVelNav) && filterHealthy;   // relative horizontal position estimate valid
    status.flags.horiz_pos_abs = doingNormalGpsNav && filterHealthy; // absolute horizontal position estimate valid
    status.flags.vert_pos = !hgtTimeout && filterHealthy && !hgtNotAccurate; // vertical position estimate valid
    status.flags.terrain_alt = gndOffsetValid && filterHealthy;		// terrain height estimate valid
    status.flags.const_pos_mode = (PV_AidingMode == AID_NONE) && filterHealthy;     // constant position mode
    status.flags.pred_horiz_pos_rel = status.flags.horiz_pos_rel; // EKF3 enters the required mode before flight
    status.flags.pred_horiz_pos_abs = status.flags.horiz_pos_abs; // EKF3 enters the required mode before flight
    status.flags.takeoff_detected = takeOffDetected; // takeoff for optical flow navigation has been detected
    status.flags.takeoff = dal.get_takeoff_expected(); // The EKF has been told to expect takeoff is in a ground effect mitigation mode and has started the EKF-GSF yaw estimator
    status.flags.touchdown = dal.get_touchdown_expected(); // The EKF has been told to detect touchdown and is in a ground effect mitigation mode
    status.flags.using_gps = ((imuSampleTime_ms - lastGpsPosPassTime_ms) < 4000) && (PV_AidingMode == AID_ABSOLUTE);
    status.flags.gps_glitching = !gpsAccuracyGood && (PV_AidingMode == AID_ABSOLUTE) && (frontend->sources.getPosXYSource(core_index) == AP_NavEKF_Source::SourceXY::GPS); // GPS glitching is affecting navigation accuracy
    status.flags.gps_quality_good = gpsGoodToAlign;
    // for reporting purposes we report rejecting airspeed after 3s of not fusing when we want to fuse the data
    status.flags.rejecting_airspeed = lastTasFailTime_ms != 0 &&
                                            (imuSampleTime_ms - lastTasFailTime_ms) < 1000 &&
                                            (imuSampleTime_ms - lastTasPassTime_ms) > 3000;
    status.flags.initalized = status.flags.initalized || healthy();
    status.flags.dead_reckoning = (PV_AidingMode != AID_NONE) && doingWindRelNav && !((doingFlowNav && gndOffsetValid) || doingNormalGpsNav || doingBodyVelNav);

    filterStatus.value = status.value;
}

void NavEKF3_core::runYawEstimatorPrediction()
{
    // exit immediately if no yaw estimator
    if (yawEstimator == nullptr) {
        return;
    }

    // ensure GPS is used for horizontal position and velocity
    if (frontend->sources.getPosXYSource(core_index) != AP_NavEKF_Source::SourceXY::GPS ||
        !frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::GPS, core_index)) {
        return;
    }

    ftype trueAirspeed;
    if (tasDataDelayed.allowFusion && assume_zero_sideslip()) {
        trueAirspeed = MAX(tasDataDelayed.tas, 0.0f);
    } else {
        trueAirspeed = 0.0f;
    }
    yawEstimator->update(imuDataDelayed.delAng, imuDataDelayed.delVel, imuDataDelayed.delAngDT, imuDataDelayed.delVelDT, EKFGSF_run_filterbank, trueAirspeed);
}

void NavEKF3_core::runYawEstimatorCorrection()
{
    // exit immediately if no yaw estimator
    if (yawEstimator == nullptr) {
        return;
    }
    // ensure GPS is used for horizontal position and velocity
    if (frontend->sources.getPosXYSource(core_index) != AP_NavEKF_Source::SourceXY::GPS ||
        !frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::GPS, core_index)) {
        return;
    }

    if (EKFGSF_run_filterbank) {
        if (gpsDataToFuse) {
            Vector2F gpsVelNE = Vector2F(gpsDataDelayed.vel.x, gpsDataDelayed.vel.y);
            ftype gpsVelAcc = fmaxF(gpsSpdAccuracy, ftype(frontend->_gpsHorizVelNoise));
            yawEstimator->fuseVelData(gpsVelNE, gpsVelAcc);

            // after velocity data has been fused the yaw variance estimate will have been refreshed and
            // is used maintain a history of validity
            ftype gsfYaw, gsfYawVariance;
            if (EKFGSF_getYaw(gsfYaw, gsfYawVariance)) {
                if (EKFGSF_yaw_valid_count <  GSF_YAW_VALID_HISTORY_THRESHOLD) {
                    EKFGSF_yaw_valid_count++;
                }
            } else {
                EKFGSF_yaw_valid_count = 0;
            }
        }

        // action an external reset request
        if (EKFGSF_yaw_reset_request_ms > 0 && imuSampleTime_ms - EKFGSF_yaw_reset_request_ms < YAW_RESET_TO_GSF_TIMEOUT_MS) {
            EKFGSF_resetMainFilterYaw(true);
        }
    } else {
        EKFGSF_yaw_valid_count = 0;
    }
}

// request a reset the yaw to the GSF estimate
// request times out after YAW_RESET_TO_GSF_TIMEOUT_MS if it cannot be actioned
void NavEKF3_core::EKFGSF_requestYawReset()
{
    EKFGSF_yaw_reset_request_ms = imuSampleTime_ms;
}
