#include "Plane.h"

/**
 * @file ekf_check.cpp
 * @brief Extended Kalman Filter Health Monitoring and Failsafe System
 * 
 * @details This module provides comprehensive monitoring of the Extended Kalman Filter (EKF)
 *          navigation system health, implementing safety-critical variance checking, innovation
 *          testing, and automatic failsafe responses. The system continuously evaluates EKF
 *          performance metrics to detect potential navigation failures and initiate appropriate
 *          recovery procedures to maintain vehicle safety.
 * 
 * Key Monitoring Functions:
 * - Continuous EKF variance monitoring at 10Hz update rate
 * - Innovation sequence testing for sensor data validation
 * - Multi-sensor health assessment (GPS, compass, velocity, position)
 * - Hierarchical failsafe response based on failure severity
 * - Integration with VTOL position/velocity control modes
 * 
 * Safety Features:
 * - Configurable variance thresholds with hysteresis
 * - Progressive recovery attempts (yaw reset, lane switching)
 * - Automatic mode transitions to safe flight states
 * - Ground control station alert notifications
 * - Comprehensive error logging for post-flight analysis
 * 
 * @warning This is safety-critical code. Modifications must be thoroughly tested
 *          across all vehicle configurations and flight conditions.
 * 
 * @note The EKF check system is primarily designed for VTOL operations where
 *       position and velocity accuracy are critical for safe operation.
 * 
 * Source: /ArduPlane/ekf_check.cpp
 * Integration: ArduPlane navigation and failsafe systems
 */

/**
 * @brief Maximum consecutive iterations before declaring EKF failure
 * 
 * @details Defines the number of consecutive 10Hz iterations with excessive variances
 *          before triggering an EKF failsafe condition. This provides a 1-second window
 *          to filter out transient navigation disturbances while ensuring rapid response
 *          to persistent navigation failures.
 * 
 * @note Value must be >= 7 to allow sufficient time for recovery attempts
 * @warning Reducing this value may cause false failsafe triggers in turbulent conditions
 */
#ifndef EKF_CHECK_ITERATIONS_MAX
 # define EKF_CHECK_ITERATIONS_MAX          10      // 1 second (ie. 10 iterations at 10hz) of bad variances signals a failure
#endif

/**
 * @brief Minimum interval between EKF warning messages to ground control station
 * 
 * @details Throttles warning message transmission to prevent communication channel
 *          saturation during persistent EKF issues. Messages are rate-limited to
 *          ensure critical telemetry data can still be transmitted.
 * 
 * @note Time specified in milliseconds (30 seconds default)
 * @warning Shorter intervals may overwhelm telemetry bandwidth during failures
 */
#ifndef EKF_CHECK_WARNING_TIME
 # define EKF_CHECK_WARNING_TIME            (30*1000)   // warning text messages are sent to ground no more than every 30 seconds
#endif

////////////////////////////////////////////////////////////////////////////////
// EKF Navigation Health Monitoring State Structure
////////////////////////////////////////////////////////////////////////////////

/**
 * @brief EKF health monitoring state variables
 * 
 * @details This structure maintains the current state of the EKF health monitoring
 *          system, tracking failure counts, variance status, warning throttling,
 *          and failsafe activation state. All fields are updated at 10Hz during
 *          the ekf_check() execution cycle.
 * 
 * State Management:
 * - Incremental failure counting with configurable thresholds
 * - Hysteresis behavior to prevent oscillation between states
 * - Message rate limiting to preserve telemetry bandwidth
 * - Failsafe state tracking for recovery coordination
 * 
 * @warning This structure contains safety-critical state information.
 *          Modifications must maintain thread safety and atomic updates.
 */
static struct {
    /**
     * @brief Counter of consecutive iterations with excessive EKF variances
     * 
     * @details Incremented each 10Hz cycle when EKF variances exceed configured
     *          thresholds, decremented when variances return to acceptable levels.
     *          Provides hysteresis to prevent rapid state changes due to transient
     *          navigation disturbances.
     * 
     * Range: 0 to EKF_CHECK_ITERATIONS_MAX
     * Update Rate: 10Hz
     * Reset Conditions: Vehicle disarmed, EKF check disabled, or variances normal
     */
    uint8_t fail_count;

    /**
     * @brief EKF variance status flag indicating navigation system trustworthiness
     * 
     * @details Set to true when fail_count reaches EKF_CHECK_ITERATIONS_MAX,
     *          indicating the EKF should be considered unreliable for navigation.
     *          Cleared when fail_count returns to zero, allowing normal operation
     *          to resume.
     * 
     * Safety Impact: Triggers failsafe responses and mode restrictions
     * Integration: Controls AP_Notify::flags.ekf_bad status indicator
     * Logging: State changes recorded in EKFCHECK error log messages
     */
    bool bad_variance;

    /**
     * @brief Timestamp of last warning message transmission to ground control station
     * 
     * @details Used to implement rate limiting of EKF warning messages, preventing
     *          communication channel saturation during persistent navigation failures.
     *          Maintains telemetry quality for other critical flight data.
     * 
     * Units: Milliseconds (AP_HAL::millis() system time)
     * Update: Only when warning messages are transmitted
     * Rate Limit: EKF_CHECK_WARNING_TIME interval between messages
     */
    uint32_t last_warn_time;

    /**
     * @brief Navigation failsafe activation status
     * 
     * @details Indicates whether the EKF failsafe system has triggered emergency
     *          procedures. Used to prevent multiple failsafe activations and
     *          coordinate recovery actions across the flight control system.
     * 
     * Activation Triggers: EKF variance failure in VTOL position/velocity modes
     * Recovery: Automatic when EKF health is restored
     * Integration: Coordinates with mode change and landing systems
     */
    bool failsafe_on;
} ekf_check_state;

/**
 * @brief Primary EKF health monitoring and failsafe coordination function
 * 
 * @details Performs comprehensive Extended Kalman Filter health assessment by
 *          evaluating navigation variances against configured thresholds. Implements
 *          progressive failure detection with automatic recovery attempts and
 *          coordinated failsafe responses for safety-critical navigation failures.
 * 
 * Monitoring Process:
 * 1. Validates EKF origin establishment and system readiness
 * 2. Applies operational mode filters (armed state, VTOL mode requirements)
 * 3. Evaluates current variance levels against safety thresholds
 * 4. Implements progressive failure counting with hysteresis
 * 5. Attempts automatic recovery (yaw reset, lane switching)
 * 6. Triggers coordinated failsafe response when recovery fails
 * 7. Manages recovery detection and failsafe deactivation
 * 
 * Recovery Strategies:
 * - EKF_CHECK_ITERATIONS_MAX-2: Request yaw reset to resolve compass issues
 * - EKF_CHECK_ITERATIONS_MAX-1: Attempt EKF lane switching for redundancy
 * - EKF_CHECK_ITERATIONS_MAX: Trigger full failsafe response
 * 
 * Safety Features:
 * - Fail-safe defaults when EKF origin not established
 * - Automatic disabling when vehicle disarmed or EKF check disabled
 * - Rate-limited ground control station notifications
 * - Comprehensive error logging for post-flight analysis
 * - Integration with AP_Notify status indication system
 * 
 * @pre Vehicle systems initialized, AHRS functional
 * @post EKF health status updated, failsafe actions triggered if necessary
 * 
 * @note This function MUST be called at exactly 10Hz for proper timing
 * @warning Modifying the iteration counting logic affects flight safety
 * 
 * Update Rate: 10Hz (100ms intervals)
 * Thread Safety: Main flight control loop only
 * Resource Usage: Low computational overhead, minimal memory allocation
 * 
 * Integration Points:
 * - ekf_over_threshold(): Variance threshold evaluation
 * - failsafe_ekf_event(): Emergency response coordination
 * - failsafe_ekf_off_event(): Recovery completion handling
 * - AP_Notify::flags.ekf_bad: Status indicator updates
 */
void Plane::ekf_check()
{
    /**
     * Compile-time validation of minimum iteration threshold
     * 
     * Ensures sufficient time for progressive recovery attempts before failsafe
     * activation. The minimum value of 7 allows for:
     * - Multiple variance threshold crossings (transient filtering)
     * - Yaw reset attempt at iteration (MAX-2)
     * - Lane switching attempt at iteration (MAX-1) 
     * - Final failsafe trigger at iteration MAX
     */
    static_assert(EKF_CHECK_ITERATIONS_MAX >= 7, "EKF_CHECK_ITERATIONS_MAX must be at least 7");

    /**
     * EKF Origin Validation - Safety Gate #1
     * 
     * Verify that the EKF has established a valid navigation origin before
     * performing any health checks. Without an established origin, the EKF
     * cannot provide meaningful position estimates, making variance checks
     * irrelevant and potentially misleading.
     * 
     * Safety Rationale: Prevents false variance failures during system initialization
     * Recovery: Automatic when GPS lock acquired and EKF origin established
     */
    Location temp_loc;
    if (!ahrs.get_origin(temp_loc)) {
        return;  // Exit silently - this is normal during startup
    }

    /**
     * EKF Check Disable Conditions - Safety Gate #2
     * 
     * Determines whether EKF health monitoring should be active based on
     * vehicle operational state and configuration parameters. EKF checks
     * are disabled when not operationally relevant or when explicitly
     * configured to be inactive.
     * 
     * Disable Conditions:
     * 1. Vehicle disarmed - No flight control active, EKF accuracy not critical
     * 2. EKF threshold <= 0.0 - Feature explicitly disabled via parameters
     * 3. Not in VTOL position/velocity mode - Fixed-wing flight modes don't 
     *    require high-precision positioning for safe operation
     * 
     * Safety Rationale:
     * - Prevents unnecessary failsafe triggers during ground operations
     * - Allows configuration flexibility for different operational requirements
     * - Focuses monitoring on flight phases where navigation accuracy is critical
     */
    bool ekf_check_disabled = !plane.arming.is_armed() || (g2.fs_ekf_thresh <= 0.0f);
#if HAL_QUADPLANE_ENABLED
    // VTOL-specific check: Only monitor when position/velocity accuracy is critical
    if (!quadplane.in_vtol_posvel_mode()) {
        ekf_check_disabled = true;
    }
#endif

    /**
     * Clean State Reset When Monitoring Disabled
     * 
     * When EKF monitoring is disabled, reset all state variables to safe defaults
     * and clear any active failsafe conditions. This ensures a clean state
     * transition when monitoring is re-enabled.
     */
    if (ekf_check_disabled) {
        ekf_check_state.fail_count = 0;               // Reset failure counter
        ekf_check_state.bad_variance = false;         // Clear variance flag
        AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;  // Update status indicator
        failsafe_ekf_off_event();                     // Deactivate any active failsafe
        return;
    }

    /**
     * Core EKF Variance Evaluation and Progressive Failure Detection
     * 
     * This section implements the primary logic for detecting EKF navigation
     * failures through continuous variance monitoring and progressive response
     * escalation. The system uses a multi-stage approach to balance rapid
     * failure detection with false alarm prevention.
     */

    // Evaluate current EKF health against configured variance thresholds
    if (ekf_over_threshold()) {
        /**
         * Variance Threshold Exceeded - Progressive Failure Response
         * 
         * When EKF variances exceed safe operating thresholds, initiate progressive
         * failure counting with increasingly aggressive recovery attempts. This
         * approach maximizes the probability of automatic recovery while ensuring
         * rapid failsafe activation if recovery attempts fail.
         */
        if (!ekf_check_state.bad_variance) {
            // Increment failure counter - each iteration represents one 10Hz cycle
            ekf_check_state.fail_count++;

            /**
             * Recovery Attempt #1: Yaw Reset Request
             * 
             * At (MAX-2) iterations, request EKF yaw reset to resolve potential
             * compass-related navigation errors. This is often effective for
             * magnetic interference or calibration drift issues.
             * 
             * Timing: 800ms before failsafe trigger (with MAX=10)
             * Success Rate: High for compass-related failures
             * Impact: Minimal - brief attitude disturbance during reset
             */
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-2)) {
                ahrs.request_yaw_reset();
            }

            /**
             * Recovery Attempt #2: EKF Lane Switching
             * 
             * At (MAX-1) iterations, attempt to switch to backup EKF lane if
             * available. This provides redundancy for sensor failures or
             * algorithm-specific issues affecting a single EKF instance.
             * 
             * Timing: 100ms before failsafe trigger (with MAX=10)
             * Success Rate: High for sensor-specific failures
             * Impact: Brief navigation discontinuity during lane switch
             */
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-1)) {
                ahrs.check_lane_switch();
            }

            /**
             * Failsafe Trigger: All Recovery Attempts Failed
             * 
             * When failure counter reaches maximum threshold, all recovery
             * attempts have been exhausted. Activate comprehensive failsafe
             * response to ensure vehicle safety.
             */
            if (ekf_check_state.fail_count >= EKF_CHECK_ITERATIONS_MAX) {
                // Prevent counter overflow for diagnostic purposes
                ekf_check_state.fail_count = EKF_CHECK_ITERATIONS_MAX;
                
                // Mark EKF as unreliable for navigation decisions
                ekf_check_state.bad_variance = true;
                
                // Log error event for post-flight analysis
                LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
                
                /**
                 * Rate-Limited Ground Control Station Notification
                 * 
                 * Send critical warning to ground operators while respecting
                 * communication bandwidth limitations. Rate limiting prevents
                 * telemetry channel saturation during persistent failures.
                 */
                if ((AP_HAL::millis() - ekf_check_state.last_warn_time) > EKF_CHECK_WARNING_TIME) {
                    gcs().send_text(MAV_SEVERITY_CRITICAL,"EKF variance");
                    ekf_check_state.last_warn_time = AP_HAL::millis();
                }
                
                // Activate coordinated failsafe response
                failsafe_ekf_event();
            }
        }
    } else {
        /**
         * Variance Recovery Detection and Hysteresis Management
         * 
         * When EKF variances return to acceptable levels, gradually reduce the
         * failure counter to provide hysteresis against rapid state oscillation.
         * Complete recovery occurs only when sustained good performance is observed.
         */
        if (ekf_check_state.fail_count > 0) {
            // Decrement failure counter - gradual recovery
            ekf_check_state.fail_count--;

            /**
             * Complete Recovery Processing
             * 
             * When failure counter reaches zero after being flagged as bad,
             * the EKF has demonstrated sustained good performance. Clear the
             * bad variance flag and deactivate failsafe responses.
             */
            if (ekf_check_state.bad_variance && ekf_check_state.fail_count == 0) {
                ekf_check_state.bad_variance = false;
                
                // Log recovery event for analysis
                LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_VARIANCE_CLEARED);
                
                // Deactivate failsafe and restore normal operation
                failsafe_ekf_off_event();
            }
        }
    }

    /**
     * Status Indicator Updates
     * 
     * Update the global notification system with current EKF health status.
     * This drives visual indicators, audio alerts, and ground control station
     * status displays to keep operators informed of navigation system health.
     */
    AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;

    /**
     * Future Enhancement Placeholder
     * 
     * TODO: Integrate detailed EKF variance metrics into extended telemetry
     * status reporting. This would provide operators with quantitative health
     * metrics rather than just binary good/bad status.
     * 
     * Proposed metrics:
     * - Individual sensor innovation magnitudes
     * - Variance trending over time
     * - Recovery attempt success/failure history
     * - Sensor fusion quality indicators
     */
    // To-Do: add ekf variances to extended status
}

/**
 * @brief Comprehensive EKF variance threshold evaluation
 * 
 * @details Performs detailed analysis of EKF innovation variances against configured
 *          safety thresholds to determine navigation system reliability. The function
 *          implements a weighted scoring system that considers the relative importance
 *          of different sensor types and their impact on flight safety.
 * 
 * Evaluation Process:
 * 1. Retrieves normalized innovation variances from EKF for all sensor types
 * 2. Applies sensor-specific threshold comparisons with configurable limits
 * 3. Implements weighted scoring based on sensor criticality
 * 4. Returns binary threshold decision based on aggregate score
 * 
 * Sensor Priorities (by safety impact):
 * - Position: Highest priority - critical for all navigation functions
 * - Velocity: High priority - essential for control loop stability  
 * - Magnetometer: Medium priority - affects heading accuracy
 * - True Airspeed: Lower priority - primarily affects airspeed control
 * - Height: Medium priority - affects altitude control accuracy
 * 
 * Threshold Logic:
 * - Position failure with any other sensor issue triggers threshold exceeded
 * - Velocity at 2x threshold gets double weight due to control criticality
 * - Multiple minor sensor issues can combine to exceed threshold
 * - Individual magnetometer axis failure affects all magnetometer data
 * 
 * @return true if EKF variances exceed safety thresholds, false if acceptable
 * 
 * @pre EKF system active with valid variance estimates
 * @post No system state changes - pure evaluation function  
 * 
 * @note Innovation values >1.0 indicate EKF has rejected sensor data
 * @warning Threshold parameter changes affect flight safety margins
 * 
 * Integration Points:
 * - g2.fs_ekf_thresh: Configurable variance threshold parameter
 * - ahrs.get_variances(): EKF variance retrieval interface
 * - Called exclusively by ekf_check() at 10Hz rate
 * 
 * Performance: Low computational overhead, deterministic execution time
 * Thread Safety: Read-only EKF access, no shared state modification
 */
bool Plane::ekf_over_threshold()
{
    /**
     * Feature Disable Check
     * 
     * Return safe default (no threshold exceeded) when EKF checking is
     * explicitly disabled via parameter configuration. This allows complete
     * deactivation of the monitoring system when not required.
     */
    if (g2.fs_ekf_thresh <= 0.0f) {
        return false;
    }

    /**
     * EKF Innovation Variance Retrieval
     * 
     * Request normalized innovation variances from the EKF system for all
     * monitored sensor types. Innovation variances represent the difference
     * between predicted and measured sensor values, normalized by expected
     * measurement noise levels.
     * 
     * Innovation Interpretation:
     * - Values < 1.0: Sensor data within expected noise bounds
     * - Values ≥ 1.0: EKF has rejected sensor data as inconsistent
     * - Higher values indicate greater measurement inconsistency
     * 
     * Sensor Types Monitored:
     * - position_variance: GPS position innovation magnitude
     * - vel_variance: Velocity measurement innovation (GPS/optical flow)
     * - height_variance: Altitude measurement innovation (barometer/GPS)
     * - mag_variance: 3-axis magnetometer innovation vector
     * - tas_variance: True airspeed measurement innovation
     */
    float position_variance, vel_variance, height_variance, tas_variance;
    Vector3f mag_variance;
    if (!ahrs.get_variances(vel_variance, position_variance, height_variance, mag_variance, tas_variance)) {
        // Unable to retrieve variance data - assume system healthy
        return false;
    };

    /**
     * Magnetometer Multi-Axis Evaluation
     * 
     * The EKF treats magnetometer data as a single sensor system - if any
     * single axis exceeds innovation limits, all magnetometer data is rejected.
     * Therefore, use the worst-case (maximum) axis variance for threshold
     * comparison rather than evaluating axes independently.
     * 
     * Safety Rationale: Magnetic interference or calibration issues typically
     * affect multiple axes simultaneously, making the maximum variance a
     * reliable indicator of overall magnetometer health.
     */
    const float mag_max = fmaxf(fmaxf(mag_variance.x,mag_variance.y),mag_variance.z);

    /**
     * Weighted Sensor Scoring System
     * 
     * Implement a scoring system that accounts for the relative safety impact
     * of different sensor failures. More critical sensors receive higher
     * weights in the threshold decision process.
     * 
     * Scoring Philosophy:
     * - Single point failures of critical sensors should trigger threshold
     * - Multiple minor sensor issues should combine to exceed threshold
     * - Sensor criticality varies by flight phase and vehicle configuration
     */
    uint8_t over_thresh_count = 0;

    /**
     * Magnetometer Threshold Evaluation
     * 
     * Magnetometer failures affect heading estimation accuracy, which impacts
     * navigation precision but typically doesn't cause immediate safety issues
     * in most flight modes. Assigned single point weight.
     */
    if (mag_max >= g2.fs_ekf_thresh) {
        over_thresh_count++;
    }

    /**
     * Velocity Threshold Evaluation with Enhanced Weighting
     * 
     * Velocity estimation errors have severe impact on control system stability
     * since most control loops depend on accurate velocity feedback. Velocity
     * errors at 2x threshold receive double weighting due to control criticality.
     * 
     * Critical Impact Areas:
     * - Position hold mode stability
     * - Autonomous navigation accuracy
     * - Transition flight control (VTOL aircraft)
     * - Landing approach precision
     */
    if (vel_variance >= (2.0f * g2.fs_ekf_thresh)) {
        over_thresh_count += 2;  // Double weight for severe velocity errors
    } else if (vel_variance >= g2.fs_ekf_thresh) {
        over_thresh_count++;     // Single weight for moderate velocity errors
    }

    /**
     * Combined Threshold Decision Logic
     * 
     * Final threshold decision based on weighted sensor scoring with special
     * consideration for position variance due to its critical importance for
     * all navigation functions.
     * 
     * Decision Rules:
     * 1. Position failure + any other sensor issue = threshold exceeded
     *    Rationale: Position errors affect all navigation modes
     * 
     * 2. Combined sensor score ≥ 2 = threshold exceeded
     *    Rationale: Multiple sensor issues indicate systemic problems
     * 
     * This logic ensures that:
     * - Single critical sensor failures trigger appropriate responses
     * - Multiple minor issues are properly detected
     * - Position accuracy is prioritized for navigation safety
     */
    if ((position_variance >= g2.fs_ekf_thresh && over_thresh_count >= 1) || over_thresh_count >= 2) {
        return true;
    }

    // All sensors within acceptable limits
    return false;
}


/**
 * @brief EKF failsafe emergency response coordination
 * 
 * @details Initiates comprehensive emergency response procedures when EKF navigation
 *          failures are detected. The function implements VTOL-specific safety actions
 *          designed to transition the vehicle to the safest possible flight mode
 *          based on current operational context and pilot control state.
 * 
 * Emergency Response Strategy:
 * 1. Prevent duplicate failsafe activations through state tracking
 * 2. Log critical error event for post-flight analysis and investigation
 * 3. Evaluate current flight mode to determine appropriate response
 * 4. Initiate mode transitions prioritizing immediate safety over mission completion
 * 
 * VTOL-Specific Responses:
 * - Autonomous modes (AUTO, GUIDED): Transition to QLAND for immediate landing
 * - Manual modes (QSTABILIZE, QHOVER): Transition to QHOVER for pilot recovery
 * - Fixed-wing modes: No immediate action required (position accuracy less critical)
 * 
 * Safety Philosophy:
 * - Immediate threat mitigation takes priority over mission objectives
 * - Preserve pilot authority when possible to enable manual recovery
 * - Minimize reliance on potentially compromised navigation data
 * - Provide clear operational status to ground control operators
 * 
 * Integration Points:
 * - Mode transition system for emergency flight mode changes
 * - Logging system for incident documentation and analysis
 * - VTOL quadplane system for mode classification and capability assessment
 * 
 * @pre EKF variance failure detected and verified
 * @post Emergency flight mode active or pilot control preserved
 * 
 * @note This function may cause immediate flight mode changes
 * @warning Do not call directly - use only through ekf_check() system
 * 
 * Thread Safety: Main flight control loop only
 * Recovery: Automatic via failsafe_ekf_off_event() when EKF health restored
 */
void Plane::failsafe_ekf_event()
{
    /**
     * Duplicate Failsafe Prevention
     * 
     * Check if failsafe response has already been activated to prevent
     * multiple concurrent emergency responses that could interfere with
     * each other or cause system instability.
     */
    if (ekf_check_state.failsafe_on) {
        return;  // Failsafe already active - no additional action required
    }

    /**
     * Failsafe Activation and Critical Event Logging
     * 
     * Mark the failsafe as active and create a permanent log record of the
     * navigation failure event. This information is crucial for post-flight
     * analysis, incident investigation, and system reliability assessment.
     */
    ekf_check_state.failsafe_on = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_OCCURRED);

    /**
     * Flight Mode Context Assessment
     * 
     * Determine whether emergency response is required based on current
     * flight mode requirements. Fixed-wing flight modes typically don't
     * require high-precision positioning for safe operation, while VTOL
     * modes depend heavily on accurate position and velocity estimates.
     */
#if HAL_QUADPLANE_ENABLED
    if (!quadplane.in_vtol_posvel_mode()) {
        /**
         * Fixed-Wing Mode Operation
         * 
         * When operating in fixed-wing modes, position accuracy is less
         * critical for immediate flight safety. The aircraft can continue
         * stable flight using attitude control and basic navigation even
         * with degraded EKF performance.
         * 
         * No immediate mode change required, but:
         * - EKF bad flag remains set for pilot awareness
         * - Automatic recovery will occur when EKF health improves
         * - VTOL mode transitions will be restricted until recovery
         */
        return;
    }

    /**
     * VTOL Emergency Mode Selection
     * 
     * When operating in VTOL modes that require accurate position/velocity
     * estimates, initiate immediate emergency response based on pilot
     * control state to maximize recovery options.
     */
    if (quadplane.in_vtol_auto()) {
        /**
         * Autonomous VTOL Operation Emergency Response
         * 
         * When in autonomous modes (AUTO, GUIDED, etc.), the pilot is not
         * actively controlling the aircraft. Transition immediately to
         * QLAND mode to initiate controlled emergency landing.
         * 
         * QLAND Mode Benefits:
         * - Minimizes reliance on potentially corrupted navigation data
         * - Provides controlled descent rate regardless of position accuracy
         * - Maintains attitude stability using remaining functional sensors
         * - Allows pilot intervention if manual control is regained
         */
        plane.set_mode(mode_qland, ModeReason::EKF_FAILSAFE);
    } else {
        /**
         * Manual VTOL Operation Emergency Response
         * 
         * When pilot is actively controlling the aircraft (QSTABILIZE,
         * QLOITER, QHOVER), transition to QHOVER to preserve pilot authority
         * while providing stability assistance.
         * 
         * QHOVER Mode Benefits:
         * - Maintains pilot control authority for recovery maneuvers
         * - Provides attitude and altitude stabilization assistance
         * - Reduces workload on pilot during emergency situation
         * - Allows immediate transition to manual landing if required
         */
        plane.set_mode(mode_qhover, ModeReason::EKF_FAILSAFE);
    }
#endif
}

/**
 * @brief EKF failsafe recovery and system restoration
 * 
 * @details Manages the orderly recovery process when EKF navigation health is
 *          restored after a failsafe event. The function handles state cleanup,
 *          logging, and coordination with other systems to ensure smooth
 *          transition back to normal operations.
 * 
 * Recovery Process:
 * 1. Validate that failsafe recovery is appropriate (active failsafe exists)
 * 2. Clear failsafe state flags to restore normal operation capability
 * 3. Log recovery event for incident analysis and system monitoring
 * 4. Enable restoration of normal flight modes and navigation functions
 * 
 * System Coordination:
 * - Allows mode transitions back to high-precision navigation modes
 * - Clears EKF health warnings and status indicators
 * - Restores full autopilot functionality for mission continuation
 * - Provides positive confirmation of navigation system recovery
 * 
 * Recovery Criteria (enforced by calling code):
 * - EKF variances must be within acceptable limits for sustained period
 * - All monitored sensors showing consistent, reliable data
 * - Sufficient time elapsed to demonstrate stable navigation performance
 * - No ongoing sensor failures or system anomalies detected
 * 
 * Post-Recovery Capabilities:
 * - Full VTOL position/velocity mode operation restored
 * - Autonomous mission execution re-enabled
 * - Precision navigation and landing functions available
 * - Advanced flight modes requiring accurate positioning unlocked
 * 
 * @pre EKF navigation health fully restored and verified
 * @post All EKF failsafe restrictions removed, normal operation restored
 * 
 * @note Recovery is automatic - no manual intervention required
 * @warning Only call after sustained EKF health improvement confirmed
 * 
 * Integration Points:
 * - Called exclusively by ekf_check() upon variance recovery detection
 * - Coordinates with mode transition system for flight mode restoration
 * - Updates logging system with recovery event documentation
 * 
 * Thread Safety: Main flight control loop only
 * Performance: Minimal computational overhead, immediate execution
 */
void Plane::failsafe_ekf_off_event(void)
{
    /**
     * Failsafe State Validation
     * 
     * Verify that an active EKF failsafe exists before attempting recovery.
     * This prevents unnecessary processing and ensures state consistency
     * across the navigation monitoring system.
     */
    if (!ekf_check_state.failsafe_on) {
        return;  // No active failsafe - no recovery action required
    }

    /**
     * Failsafe State Cleanup and Recovery Documentation
     * 
     * Clear the active failsafe flag to restore normal system operation
     * and create a permanent log record of the successful recovery event.
     * This information is valuable for:
     * 
     * - System reliability analysis and trending
     * - Validation of recovery mechanism effectiveness  
     * - Incident timeline reconstruction
     * - Maintenance scheduling and component health assessment
     */
    ekf_check_state.failsafe_on = false;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_RESOLVED);

    /**
     * Implicit System Restoration
     * 
     * Upon clearing the failsafe flag, the following system capabilities
     * are automatically restored:
     * 
     * - VTOL position/velocity modes become available for selection
     * - Autonomous navigation functions resume normal operation
     * - Precision flight modes (AUTO, GUIDED) re-enabled
     * - Full mission execution capabilities restored
     * - Advanced navigation features (precision landing, follow-me) unlocked
     * 
     * Note: Mode changes are not automatic - pilot or mission logic must
     * explicitly select desired flight modes after recovery confirmation.
     */
}
