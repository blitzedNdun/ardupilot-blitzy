#include "Blimp.h"

/**
 * @file ekf_check.cpp
 * @brief Extended Kalman Filter (EKF) Health Monitoring and Failsafe System
 * 
 * @details This module implements comprehensive EKF health monitoring for the ArduPilot 
 *          Blimp autopilot system. The Extended Kalman Filter is the primary navigation 
 *          state estimator, fusing data from multiple sensors (GPS, IMU, barometer, 
 *          magnetometer) to provide accurate position, velocity, and attitude estimates.
 * 
 *          The EKF health monitoring system continuously validates the integrity of the
 *          navigation solution by monitoring innovation variances, position accuracy,
 *          and sensor consistency. When EKF performance degrades below acceptable 
 *          thresholds, the system triggers appropriate failsafe actions to maintain
 *          flight safety.
 * 
 * @warning This is a safety-critical system. EKF failures can lead to loss of position
 *          control, navigation errors, and potential flyaways. All modifications must
 *          be thoroughly tested in SITL and Hardware-in-the-Loop (HIL) environments.
 * 
 * @note The EKF health check runs at 10Hz to balance computational load with adequate
 *       response time for detecting navigation anomalies.
 * 
 * Source: /Blimp/ekf_check.cpp
 * Integration: Links with AP_AHRS (ahrs), AP_Logger, GCS_MAVLink, failsafe system
 */

/**
 * @brief EKF Health Check Configuration Constants
 * 
 * These constants define the timing and thresholds for EKF health monitoring.
 * Values are calibrated based on extensive flight testing to balance responsiveness
 * with false positive prevention.
 */

#ifndef EKF_CHECK_ITERATIONS_MAX
/**
 * @def EKF_CHECK_ITERATIONS_MAX
 * @brief Maximum consecutive iterations of poor EKF performance before triggering failsafe
 * 
 * @details This defines how many consecutive 10Hz iterations (100ms each) of poor
 *          EKF variance must occur before declaring an EKF failure. Default of 10
 *          iterations = 1 second of sustained poor navigation performance.
 * 
 * @warning Reducing this value below 7 iterations may cause false failsafe triggers
 *          due to temporary sensor noise or vibration. The static_assert in ekf_check()
 *          enforces this minimum.
 * 
 * @note This threshold balances rapid failsafe response with tolerance for brief
 *       navigation disruptions caused by environmental factors.
 */
# define EKF_CHECK_ITERATIONS_MAX          10      // 1 second (ie. 10 iterations at 10hz) of bad variances signals a failure
#endif

#ifndef EKF_CHECK_WARNING_TIME
/**
 * @def EKF_CHECK_WARNING_TIME
 * @brief Minimum interval between EKF warning messages to ground control station
 * 
 * @details Rate limiting for "EKF variance" warning messages prevents communication
 *          channel saturation during sustained EKF problems. Messages are throttled
 *          to maximum one every 30 seconds (30,000 milliseconds).
 * 
 * @note This prevents spam while ensuring operators receive periodic updates about
 *       ongoing navigation issues.
 */
# define EKF_CHECK_WARNING_TIME            (30*1000)   // warning text messages are sent to ground no more than every 30 seconds
#endif

////////////////////////////////////////////////////////////////////////////////
/**
 * @brief EKF Health Monitoring State Structure
 * 
 * @details This static structure maintains the persistent state for EKF health monitoring
 *          across multiple iterations of the health check function. The state tracks
 *          failure progression and implements rate limiting for operator notifications.
 * 
 * @note Static storage ensures state persistence between function calls while keeping
 *       the data localized to this module for encapsulation.
 */
////////////////////////////////////////////////////////////////////////////////
static struct {
    /**
     * @brief Counter tracking consecutive iterations of poor EKF performance
     * 
     * @details Incremented each 10Hz iteration when EKF variances exceed thresholds
     *          or navigation capability is lost. Reset to zero when EKF performance
     *          returns to acceptable levels. When this counter reaches 
     *          EKF_CHECK_ITERATIONS_MAX, EKF failsafe is triggered.
     * 
     * @warning Critical safety parameter - modifications affect failsafe timing
     * 
     * @range 0 to EKF_CHECK_ITERATIONS_MAX (typically 0-10)
     */
    uint8_t fail_count;         // number of iterations ekf or dcm have been out of tolerances
    
    /**
     * @brief Boolean flag indicating EKF is currently considered unreliable
     * 
     * @details Set to true when fail_count exceeds EKF_CHECK_ITERATIONS_MAX,
     *          indicating sustained navigation problems. This triggers EKF
     *          failsafe actions and restricts flight modes requiring GPS.
     *          Cleared when EKF performance improves and fail_count returns to zero.
     * 
     * @warning When true, vehicle navigation accuracy is compromised and autonomous
     *          flight modes may be restricted or terminated for safety.
     * 
     * @note Bit field used to optimize memory usage in embedded systems
     */
    uint8_t bad_variance : 1;   // true if ekf should be considered untrusted (fail_count has exceeded EKF_CHECK_ITERATIONS_MAX)
    
    /**
     * @brief Timestamp of last warning message sent to ground control station
     * 
     * @details Used for rate limiting EKF warning messages to prevent communication
     *          channel saturation. Measured in milliseconds since system boot using
     *          AP_HAL::millis(). Warning messages are suppressed if sent within
     *          EKF_CHECK_WARNING_TIME of the last warning.
     * 
     * @note Rate limiting balances operator awareness with communication efficiency
     */
    uint32_t last_warn_time;    // system time of last warning in milliseconds.  Used to throttle text warnings sent to GCS
} ekf_check_state;

/**
 * @brief Main EKF health monitoring function - detects navigation failures and triggers failsafes
 * 
 * @details This function implements the core EKF health monitoring logic, running at 10Hz
 *          to continuously assess the Extended Kalman Filter's navigation performance.
 *          It monitors innovation variances from multiple sensors (GPS, compass, IMU)
 *          and triggers appropriate recovery actions when navigation degrades.
 * 
 *          The monitoring process includes:
 *          - Validation of EKF origin establishment
 *          - Assessment of sensor fusion health via innovation variances  
 *          - Progressive recovery attempts (yaw reset, lane switching)
 *          - Failsafe activation for sustained navigation failures
 *          - Integration with vehicle arming and flight mode systems
 * 
 * @warning This is a safety-critical function. EKF failures can lead to:
 *          - Loss of position control and potential flyaways
 *          - Incorrect altitude estimates causing ground collisions
 *          - Navigation errors during autonomous missions
 *          All modifications must be thoroughly tested.
 * 
 * @note Called from the main scheduler loop at 10Hz (every 100ms) to balance
 *       computational load with adequate response time for navigation anomalies.
 * 
 * @warning The function includes automatic recovery mechanisms (yaw reset, lane switching)
 *          that may temporarily disrupt navigation during recovery attempts.
 * 
 * Integration Points:
 * - ahrs: Interface to Extended Kalman Filter and sensor fusion system
 * - motors: Vehicle arming state affects EKF monitoring behavior
 * - failsafe: Links to vehicle failsafe management system
 * - AP_Notify: Provides pilot alerts via LEDs, buzzers, and telemetry
 * - LOGGER: Records EKF events for post-flight analysis
 * - gcs(): Ground control station communication for operator warnings
 * 
 * Source: Blimp/ekf_check.cpp:ekf_check()
 */
void Blimp::ekf_check()
{
    /**
     * @brief Compile-time safety check for minimum EKF check iterations
     * 
     * @details Ensures EKF_CHECK_ITERATIONS_MAX is at least 7 iterations to prevent
     *          false positive failsafe triggers from brief sensor noise or vibration.
     *          This minimum threshold is based on extensive flight testing.
     * 
     * @warning Reducing below 7 iterations can cause nuisance failsafes during
     *          normal turbulence or temporary sensor disruptions.
     */
    static_assert(EKF_CHECK_ITERATIONS_MAX >= 7, "EKF_CHECK_ITERATIONS_MAX must be at least 7");

    /**
     * @brief Verify EKF has established a navigation origin before performing health checks
     * 
     * @details The EKF requires a valid origin (home position) to compute position estimates.
     *          Without an origin, position variances are meaningless and health monitoring
     *          should be disabled. The origin is typically set when GPS achieves good fix
     *          or when the vehicle is manually positioned at a known location.
     * 
     * @note This assumes the origin can never become unset once established, which is
     *       true for the current EKF implementation. If the origin is lost, it indicates
     *       a fundamental navigation system failure requiring restart.
     * 
     * @warning Navigation is not possible without a valid origin - vehicle should remain
     *          in manual flight modes until origin is re-established.
     */
    // exit immediately if ekf has no origin yet - this assumes the origin can never become unset
    Location temp_loc;
    if (!ahrs.get_origin(temp_loc)) {
        return;
    }

    /**
     * @brief Skip EKF monitoring when disarmed or EKF checking is disabled
     * 
     * @details EKF health monitoring is only critical when the vehicle is armed and
     *          capable of autonomous flight. When disarmed, brief EKF issues are
     *          acceptable since the vehicle poses no safety risk. Additionally,
     *          users can disable EKF checking by setting g.fs_ekf_thresh to 0.
     * 
     *          When monitoring is disabled, the function:
     *          - Resets the failure counter to prevent stale failure states
     *          - Clears the bad variance flag to restore normal operation
     *          - Updates pilot notification systems (LEDs, audio alerts)
     *          - Clears any active EKF failsafe state
     * 
     * @note g.fs_ekf_thresh is the FS_EKF_THRESH parameter, allowing users to
     *       adjust EKF failure sensitivity or disable checking entirely.
     * 
     * @warning Setting threshold to 0 disables critical safety monitoring.
     *          Only recommended for experienced users in controlled environments.
     */
    // return immediately if motors are not armed, or ekf check is disabled
    if (!motors->armed() || (g.fs_ekf_thresh <= 0.0f)) {
        ekf_check_state.fail_count = 0;
        ekf_check_state.bad_variance = false;
        AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;
        failsafe_ekf_off_event();   // clear failsafe
        return;
    }

    /**
     * @brief Core EKF health assessment combining variance analysis and navigation capability
     * 
     * @details This section implements the primary EKF health evaluation by examining:
     *          1. Innovation variances from sensor fusion (via ekf_over_threshold())
     *          2. Overall navigation capability (position estimation availability)
     * 
     *          Navigation capability is determined by checking if the EKF can provide
     *          either relative position (from visual odometry, optical flow) or 
     *          absolute position (from GPS, external positioning systems).
     * 
     * @warning Loss of navigation capability is as critical as high variances since
     *          the vehicle cannot safely navigate without position estimates.
     * 
     * @note The EKF may maintain navigation through different sensor combinations:
     *       - Absolute: GPS, RTK, external positioning beacons
     *       - Relative: Visual odometry, optical flow, wheel encoders
     *       Both types enable controlled flight, though with different accuracy
     */
    // compare compass and velocity variance vs threshold and also check
    // if we are still navigating
    bool is_navigating = ekf_has_relative_position() || ekf_has_absolute_position();
    if (ekf_over_threshold() || !is_navigating) {
        /**
         * @brief Progressive EKF failure handling with automatic recovery attempts
         * 
         * @details When EKF performance degrades, this implements a staged recovery
         *          approach before triggering failsafe. The progression provides
         *          multiple opportunities for automatic recovery while maintaining
         *          safety through escalating interventions.
         * 
         * @warning Each recovery method temporarily disrupts navigation estimates
         *          and may cause brief attitude or position jumps during recovery.
         */
        // if compass is not yet flagged as bad
        if (!ekf_check_state.bad_variance) {
            // increase counter
            ekf_check_state.fail_count++;
            
            /**
             * @brief Stage 1 Recovery: Yaw reset attempt (EKF_CHECK_ITERATIONS_MAX-2)
             * 
             * @details At 2 iterations before failsafe (typically 8th of 10), attempt
             *          to resolve EKF issues by requesting a yaw angle reset. This is
             *          effective for magnetic compass interference or initialization errors.
             * 
             * @warning Yaw reset causes temporary heading discontinuity that may affect
             *          vehicle control. Only attempted when variance issues detected.
             * 
             * @note Double-checks ekf_over_threshold() to ensure variance issues still
             *       exist, preventing unnecessary resets for navigation-only failures.
             */
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-2) && ekf_over_threshold()) {
                // we are two iterations away from declaring an EKF failsafe, ask the EKF if we can reset
                // yaw to resolve the issue
                ahrs.request_yaw_reset();
            }
            
            /**
             * @brief Stage 2 Recovery: EKF lane switching (EKF_CHECK_ITERATIONS_MAX-1)
             * 
             * @details At 1 iteration before failsafe (typically 9th of 10), attempt
             *          to switch to an alternative EKF instance/lane. Modern EKF 
             *          implementations run multiple parallel filters that can be
             *          compared for consistency.
             * 
             * @warning Lane switching may cause position/velocity estimate jumps
             *          as the system transitions to a different filter state.
             * 
             * @note This is the final automated recovery attempt before failsafe activation.
             */
            if (ekf_check_state.fail_count == (EKF_CHECK_ITERATIONS_MAX-1)) {
                // we are just about to declare a EKF failsafe, ask the EKF if we can
                // change lanes to resolve the issue
                ahrs.check_lane_switch();
            }
            
            /**
             * @brief Stage 3: EKF Failsafe Activation
             * 
             * @details When fail_count reaches EKF_CHECK_ITERATIONS_MAX, all automatic
             *          recovery attempts have failed and the EKF is declared unreliable.
             *          This triggers comprehensive failsafe actions to maintain flight safety.
             * 
             * @warning EKF failsafe may force vehicle into emergency landing or return-to-launch
             *          mode depending on configuration. Pilot override may be required.
             * 
             * Actions performed:
             * - Set bad_variance flag to prevent further recovery attempts
             * - Log critical error for post-flight analysis  
             * - Send rate-limited warning to ground control station
             * - Trigger vehicle-specific failsafe response
             */
            // if counter above max then trigger failsafe
            if (ekf_check_state.fail_count >= EKF_CHECK_ITERATIONS_MAX) {
                // limit count from climbing too high
                ekf_check_state.fail_count = EKF_CHECK_ITERATIONS_MAX;
                ekf_check_state.bad_variance = true;
                LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
                // send message to gcs
                if ((AP_HAL::millis() - ekf_check_state.last_warn_time) > EKF_CHECK_WARNING_TIME) {
                    gcs().send_text(MAV_SEVERITY_CRITICAL,"EKF variance");
                    ekf_check_state.last_warn_time = AP_HAL::millis();
                }
                failsafe_ekf_event();
            }
        }
    } else {
        /**
         * @brief EKF Recovery: Gradual restoration when performance improves
         * 
         * @details When EKF variances return to acceptable levels and navigation capability
         *          is restored, this section implements gradual recovery by decrementing
         *          the failure counter. This prevents rapid oscillation between failure
         *          and recovery states during marginal EKF performance.
         * 
         * @note The gradual recovery approach (decrementing by 1 each iteration) provides
         *       hysteresis to prevent chattering between normal and failed states when
         *       EKF performance is borderline.
         */
        // reduce counter
        if (ekf_check_state.fail_count > 0) {
            ekf_check_state.fail_count--;

            /**
             * @brief Complete EKF recovery when failure counter reaches zero
             * 
             * @details When the failure counter decrements to zero after a period of
             *          sustained EKF failure, this indicates the navigation system has
             *          fully recovered and normal operation can resume.
             * 
             * @warning Only clears the failsafe when both conditions are met:
             *          1. EKF was previously flagged as failed (bad_variance == true)
             *          2. Failure counter has completely decremented to zero
             * 
             * Recovery actions:
             * - Clear the bad_variance flag to restore normal navigation
             * - Log the recovery event for flight analysis
             * - Clear vehicle failsafe state to restore normal flight modes
             * 
             * @note The recovery is only logged when transitioning from failed to good
             *       state, preventing excessive log entries during normal operation.
             */
            // if compass is flagged as bad and the counter reaches zero then clear flag
            if (ekf_check_state.bad_variance && ekf_check_state.fail_count == 0) {
                ekf_check_state.bad_variance = false;
                LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_VARIANCE_CLEARED);
                // clear failsafe
                failsafe_ekf_off_event();
            }
        }
    }

    /**
     * @brief Update pilot notification systems with current EKF health status
     * 
     * @details The AP_Notify system provides visual and audible alerts to pilots
     *          through LEDs, buzzers, and ground control station displays. The
     *          ekf_bad flag triggers appropriate pilot warnings when navigation
     *          is compromised.
     * 
     * @note This notification runs every iteration to ensure immediate pilot
     *       awareness of EKF status changes.
     */
    // set AP_Notify flags
    AP_Notify::flags.ekf_bad = ekf_check_state.bad_variance;

    /**
     * @todo Add EKF variance values to extended status telemetry
     * 
     * @details Future enhancement to include actual variance values in telemetry
     *          streams for advanced ground control station displays and analysis.
     *          This would provide operators with detailed EKF health metrics
     *          beyond the binary good/bad status.
     * 
     * @note Implementation would need to balance telemetry bandwidth with
     *       diagnostic value, possibly using configurable message rates.
     */
    // To-Do: add ekf variances to extended status
}

/**
 * @brief Evaluate EKF innovation variances against configured thresholds
 * 
 * @details This function implements the core threshold comparison logic for EKF
 *          health assessment. It examines innovation variances from multiple sensor
 *          types to determine if the Extended Kalman Filter's sensor fusion is
 *          performing within acceptable parameters.
 * 
 *          Innovation variances represent the disagreement between sensor measurements
 *          and EKF predictions. High variances indicate either sensor failures,
 *          model errors, or environmental conditions that degrade sensor performance.
 * 
 *          The threshold logic implements a "2 out of 3" voting system where EKF
 *          is considered failed if multiple sensor types simultaneously show high
 *          variance, or if velocity variance is extremely high (2x threshold).
 * 
 * @return true if EKF variances exceed safety thresholds, false if within tolerance
 * 
 * @warning High variances indicate compromised navigation accuracy that could lead to:
 *          - Position control instability and potential flyaways
 *          - Incorrect altitude estimates causing ground strikes
 *          - Mission execution errors due to navigation uncertainty
 * 
 * @note The multi-sensor voting approach prevents false alarms from single sensor
 *       issues while maintaining sensitivity to systemic navigation problems.
 * 
 * Variance Types Monitored:
 * - Magnetometer (compass): Indicates magnetic interference or calibration issues
 * - Velocity: Shows disagreement between IMU integration and external velocity sources
 * - Position: Represents uncertainty in absolute position estimates
 * 
 * Source: Blimp/ekf_check.cpp:ekf_over_threshold()
 */
bool Blimp::ekf_over_threshold()
{
    /**
     * @brief Early exit if EKF threshold checking is disabled
     * 
     * @details When g.fs_ekf_thresh (FS_EKF_THRESH parameter) is set to 0 or negative,
     *          EKF variance checking is completely disabled. This allows experienced
     *          users to bypass EKF monitoring in controlled environments or when
     *          using alternative navigation strategies.
     * 
     * @warning Disabling EKF checking removes critical safety monitoring and should
     *          only be used by experienced operators who understand the risks.
     */
    // return false immediately if disabled
    if (g.fs_ekf_thresh <= 0.0f) {
        return false;
    }

    /**
     * @brief Retrieve current EKF innovation variances from AHRS system
     * 
     * @details The AHRS (Attitude and Heading Reference System) interface provides
     *          access to the Extended Kalman Filter's internal variance estimates.
     *          These variances represent the uncertainty in different navigation
     *          parameters based on sensor fusion performance.
     * 
     * Variance Parameters:
     * @param vel_variance 3D velocity estimate uncertainty (m/s)²
     * @param position_variance Horizontal position uncertainty (m)²  
     * @param height_variance Vertical position uncertainty (m)²
     * @param mag_variance 3-axis magnetometer variance (Gauss)²
     * @param tas_variance True airspeed variance (m/s)² - not used in blimps
     * 
     * @note Higher variances indicate greater uncertainty and potential sensor issues.
     *       The threshold comparison uses these values to assess navigation health.
     */
    // use EKF to get variance
    float position_variance, vel_variance, height_variance, tas_variance;
    Vector3f mag_variance;
    ahrs.get_variances(vel_variance, position_variance, height_variance, mag_variance, tas_variance);

    /**
     * @brief Calculate maximum magnetometer variance across all three axes
     * 
     * @details The magnetometer provides 3-axis magnetic field measurements (X, Y, Z).
     *          The maximum variance across all axes is used for threshold comparison
     *          since magnetic interference or calibration errors can affect any axis.
     * 
     * @note Using the maximum variance provides sensitivity to magnetic anomalies
     *       in any direction while avoiding false alarms from normal field variations.
     */
    const float mag_max = fmaxf(fmaxf(mag_variance.x,mag_variance.y),mag_variance.z);

    /**
     * @brief Multi-sensor voting algorithm to determine EKF health status
     * 
     * @details Implements a sophisticated threshold evaluation using a weighted voting
     *          system across multiple sensor types. This approach prevents false alarms
     *          from individual sensor issues while maintaining sensitivity to systemic
     *          navigation problems that affect multiple sensors simultaneously.
     * 
     * Voting Logic:
     * - Each sensor type contributes 1 vote if variance exceeds threshold
     * - Velocity gets 2 votes if variance exceeds 2x threshold (critical failure)
     * - Position variance requires at least 1 other vote to trigger failure
     * - Total of 2+ votes indicates EKF failure requiring failsafe action
     * 
     * @warning This logic is calibrated based on extensive flight testing and should
     *          not be modified without thorough validation across multiple platforms.
     */
    // return true if two of compass, velocity and position variances are over the threshold OR velocity variance is twice the threshold
    uint8_t over_thresh_count = 0;
    
    /**
     * @brief Evaluate magnetometer (compass) variance against threshold
     * 
     * @details High compass variance indicates magnetic interference, poor calibration,
     *          or metallic objects affecting the magnetometer. Contributes 1 vote to
     *          the failure detection algorithm.
     * 
     * @note Magnetometer issues are common near power lines, metal structures,
     *       or when the vehicle carries magnetic cargo.
     */
    if (mag_max >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    /**
     * @brief Evaluate velocity variance with enhanced weighting for critical failures
     * 
     * @details Velocity estimation is crucial for vehicle control and safety. The
     *          evaluation includes special handling for optical flow sensors:
     * 
     * - If optical flow is unhealthy AND velocity variance >= 2x threshold:
     *   Contributes 2 votes (immediate failure trigger)
     * - If velocity variance >= 1x threshold:
     *   Contributes 1 vote to the failure detection
     * 
     * @warning Extremely high velocity variance (2x threshold) can cause immediate
     *          loss of position control and is treated as a critical failure.
     * 
     * @note For blimps, optical flow is typically not available, so the first
     *       condition (2x threshold) usually applies when velocity estimates fail.
     */
    bool optflow_healthy = false;
    if (!optflow_healthy && (vel_variance >= (2.0f * g.fs_ekf_thresh))) {
        over_thresh_count += 2;
    } else if (vel_variance >= g.fs_ekf_thresh) {
        over_thresh_count++;
    }

    /**
     * @brief Final threshold evaluation using position variance and vote counting
     * 
     * @details The final failure determination uses two criteria:
     * 
     * 1. Position variance exceeds threshold AND at least 1 other sensor failed:
     *    Indicates correlated failures affecting both position and other sensors
     * 
     * 2. Total vote count >= 2:
     *    Indicates multiple independent sensor issues or critical velocity failure
     * 
     * @warning Position variance alone is insufficient for failure detection since
     *          GPS can have temporary accuracy degradation without affecting safety.
     *          However, when combined with other sensor issues, it indicates a
     *          systemic navigation problem requiring immediate attention.
     * 
     * @return true if EKF is considered failed and requires failsafe action
     * @return false if EKF performance is within acceptable parameters
     * 
     * @note This voting algorithm balances sensitivity (detecting real failures)
     *       with specificity (avoiding false alarms) based on extensive flight data.
     */
    if ((position_variance >= g.fs_ekf_thresh && over_thresh_count >= 1) || over_thresh_count >= 2) {
        return true;
    }

    return false;
}


/**
 * @brief Execute EKF failsafe response when navigation system is compromised
 * 
 * @details This function implements the vehicle's response to Extended Kalman Filter
 *          failures, transitioning the blimp to a safe flight mode when navigation
 *          accuracy is compromised. The failsafe system prioritizes flight safety
 *          by limiting or terminating autonomous operations that depend on reliable
 *          position and velocity estimates.
 * 
 *          EKF failures can result from:
 *          - GPS signal loss or multipath interference
 *          - Magnetometer interference from magnetic fields or metal objects
 *          - IMU sensor failures or excessive vibration
 *          - Sensor calibration errors or aging
 *          - Environmental conditions affecting sensor performance
 * 
 * @warning EKF failsafe may force immediate mode changes that override pilot
 *          intentions. However, this is necessary to prevent potentially dangerous
 *          autonomous operations with unreliable navigation data.
 * 
 * @note The failsafe response is configurable via the FS_EKF_ACTION parameter,
 *       allowing operators to customize behavior for different mission profiles.
 * 
 * Integration with Flight Modes:
 * - GPS-dependent modes (Loiter, RTL, Auto) may be terminated
 * - Manual modes typically remain available for pilot control
 * - Failsafe actions respect current flight mode capabilities
 * 
 * Source: Blimp/ekf_check.cpp:failsafe_ekf_event()
 */
void Blimp::failsafe_ekf_event()
{
    /**
     * @brief Prevent duplicate failsafe triggering
     * 
     * @details Ensures EKF failsafe actions are only executed once per failure event.
     *          Multiple calls to this function during a sustained EKF failure should
     *          not trigger repeated failsafe actions, which could cause erratic
     *          behavior or mode oscillations.
     * 
     * @note The failsafe.ekf flag remains true until cleared by failsafe_ekf_off_event()
     *       when EKF performance recovers.
     */
    // return immediately if ekf failsafe already triggered
    if (failsafe.ekf) {
        return;
    }

    /**
     * @brief Activate EKF failsafe state and log the critical event
     * 
     * @details Sets the global failsafe flag and creates a permanent log entry for
     *          post-flight analysis. The log entry enables operators and engineers
     *          to correlate EKF failures with flight conditions, sensor data, and
     *          environmental factors.
     * 
     * @warning This is a critical safety event that should be thoroughly investigated
     *          to prevent future occurrences and identify potential system issues.
     * 
     * @note The log entry uses FAILSAFE_EKFINAV subsystem to distinguish from other
     *       failsafe types and facilitate analysis of navigation-specific issues.
     */
    // EKF failsafe event has occurred
    failsafe.ekf = true;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_OCCURRED);

    /**
     * @brief Evaluate flight mode requirements before taking failsafe action
     * 
     * @details Not all flight modes require GPS/EKF for safe operation. Manual modes
     *          typically rely only on pilot input and basic stabilization, making
     *          them safe to continue even with EKF failures. This check prevents
     *          unnecessary failsafe actions in modes that don't depend on navigation.
     * 
     *          The evaluation considers:
     *          - Current flight mode's GPS dependency (requires_GPS())
     *          - User configuration for forced landing (FS_EKF_ACTION_LAND_EVEN_MANUAL)
     * 
     * @note FS_EKF_ACTION_LAND_EVEN_MANUAL forces landing regardless of flight mode,
     *       useful for operations requiring strict navigation integrity.
     * 
     * @warning Manual modes may still be affected by EKF failures if they use
     *          altitude hold or position assistance features.
     */
    // does this mode require position?
    if (!blimp.flightmode->requires_GPS() && (g.fs_ekf_action != FS_EKF_ACTION_LAND_EVEN_MANUAL)) {
        return;
    }

    /**
     * @brief Execute configured failsafe action based on FS_EKF_ACTION parameter
     * 
     * @details The failsafe response is configurable to accommodate different operational
     *          requirements and mission profiles. Currently implemented actions:
     * 
     * - FS_EKF_ACTION_LAND: Force emergency landing to ensure vehicle safety
     * - FS_EKF_ACTION_LAND_EVEN_MANUAL: Force landing regardless of flight mode
     * 
     * @warning All current actions result in emergency landing since blimps require
     *          reliable position estimates for most operations. Future implementations
     *          might include RTL (Return to Launch) or position hold options.
     * 
     * @note The ModeReason::EKF_FAILSAFE reason code enables flight mode handlers
     *       to adjust their behavior for emergency situations.
     */
    // take action based on fs_ekf_action parameter
    switch (g.fs_ekf_action) {
    case FS_EKF_ACTION_LAND:
    case FS_EKF_ACTION_LAND_EVEN_MANUAL:
    default:
        set_mode_land_failsafe(ModeReason::EKF_FAILSAFE);
        break;
    }
}

/**
 * @brief Clear EKF failsafe state when navigation system recovers
 * 
 * @details This function handles the transition from EKF failsafe back to normal
 *          operation when the Extended Kalman Filter performance returns to
 *          acceptable levels. Recovery allows the vehicle to resume GPS-dependent
 *          flight modes and autonomous operations.
 * 
 *          EKF recovery typically occurs when:
 *          - GPS signal quality improves or satellite count increases
 *          - Magnetic interference clears or vehicle moves away from interference sources
 *          - Sensor calibration stabilizes after initialization period
 *          - Environmental conditions improve (reduced vibration, temperature stability)
 *          - Automatic recovery mechanisms (yaw reset, lane switching) succeed
 * 
 * @warning Recovery does not automatically restore the previous flight mode.
 *          The pilot must manually select appropriate modes after ensuring
 *          navigation performance is stable.
 * 
 * @note This function only clears the failsafe flag - it does not change flight
 *       modes or control behavior. Flight mode restoration typically requires
 *       explicit pilot action for safety.
 * 
 * Source: Blimp/ekf_check.cpp:failsafe_ekf_off_event()
 */
void Blimp::failsafe_ekf_off_event(void)
{
    /**
     * @brief Prevent redundant failsafe clearing operations
     * 
     * @details Only execute recovery actions if the vehicle is currently in EKF
     *          failsafe state. This prevents unnecessary log entries and ensures
     *          clean state management.
     * 
     * @note Multiple calls during normal operation (when failsafe.ekf is already false)
     *       are silently ignored to prevent log spam.
     */
    // return immediately if not in ekf failsafe
    if (!failsafe.ekf) {
        return;
    }

    /**
     * @brief Clear EKF failsafe flag and log successful recovery
     * 
     * @details Restores the global EKF failsafe state to normal and creates a log
     *          entry documenting the recovery event. This information is valuable
     *          for analyzing EKF performance patterns and validating automatic
     *          recovery mechanisms.
     * 
     * @note The recovery log entry enables correlation with the original failure
     *       to understand failure duration and recovery effectiveness.
     * 
     * @warning After this function executes, GPS-dependent flight modes become
     *          available again, but the vehicle remains in whatever safe mode
     *          was activated during the failsafe (typically Land mode).
     */
    failsafe.ekf = false;
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_EKFINAV, LogErrorCode::FAILSAFE_RESOLVED);
}

/**
 * @brief Monitor and respond to EKF state resets and core switching events
 * 
 * @details This function monitors the Extended Kalman Filter for significant state
 *          changes that require vehicle control system adjustments. EKF resets can
 *          occur during automatic recovery attempts or when the filter detects
 *          inconsistencies requiring state corrections.
 * 
 *          The function handles two critical EKF events:
 *          1. Yaw angle resets - corrections to heading estimates
 *          2. Primary core changes - switching between parallel EKF instances
 * 
 *          Both events can cause discontinuities in navigation estimates that must
 *          be properly handled by the vehicle control systems to maintain stability.
 * 
 * @warning EKF resets cause temporary discontinuities in navigation estimates that
 *          may affect vehicle control. The vehicle may experience brief attitude or
 *          position jumps during reset events.
 * 
 * @note This function should be called regularly (typically at the main loop rate)
 *       to ensure prompt detection and handling of EKF state changes.
 * 
 * Integration Points:
 * - ahrs: Provides access to EKF reset detection and core status
 * - Position control: May need target adjustments after resets (handled by AC_PosControl)
 * - Attitude control: May require heading target updates after yaw resets
 * - Logging: Records reset events for post-flight analysis
 * 
 * Source: Blimp/ekf_check.cpp:check_ekf_reset()
 */
void Blimp::check_ekf_reset()
{
    /**
     * @brief Monitor for EKF yaw angle reset events and log occurrences
     * 
     * @details The Extended Kalman Filter may reset its yaw (heading) estimate when
     *          it detects significant inconsistencies between compass readings and
     *          other navigation sensors. This can occur due to:
     *          
     *          - Magnetic interference affecting compass readings
     *          - Large discrepancies between GPS course and compass heading
     *          - Calibration errors discovered during flight
     *          - Automatic recovery attempts triggered by ekf_check()
     * 
     *          When a yaw reset occurs, the EKF applies a discontinuous correction
     *          to align the heading estimate with the most reliable sensor data.
     * 
     * @warning Yaw resets cause instantaneous heading changes that may temporarily
     *          affect vehicle orientation control. The attitude controller must
     *          adapt to the new heading reference to maintain stable flight.
     * 
     * @note The reset angle (yaw_angle_change_rad) contains the magnitude of the
     *       correction, which can be analyzed to understand the severity of the
     *       navigation inconsistency that triggered the reset.
     */
    // check for yaw reset
    float yaw_angle_change_rad;
    uint32_t new_ekfYawReset_ms = ahrs.getLastYawResetAngle(yaw_angle_change_rad);
    if (new_ekfYawReset_ms != ekfYawReset_ms) {
        ekfYawReset_ms = new_ekfYawReset_ms;
        LOGGER_WRITE_EVENT(LogEvent::EKF_YAW_RESET);
    }

    /**
     * @brief Monitor for EKF primary core changes and handle control system updates
     * 
     * @details Modern EKF implementations run multiple parallel filter instances
     *          (cores or lanes) that can be compared for consistency. The AHRS system
     *          automatically selects the most reliable core as the primary source for
     *          navigation data. When the primary core changes, it indicates:
     * 
     *          - The previously selected core developed problems
     *          - An alternative core now provides better navigation performance
     *          - Automatic lane switching (triggered by ekf_check) succeeded
     * 
     *          Core switching can cause discontinuities in navigation estimates as
     *          different filter instances may have slightly different state estimates.
     * 
     * @warning Primary core changes may cause small jumps in position, velocity, or
     *          attitude estimates as the control system adapts to the new filter.
     *          These discontinuities are typically much smaller than full EKF resets.
     * 
     * @note AC_PosControl automatically handles position target adjustments after
     *       core changes, so this function focuses on attitude control updates and
     *       operator notifications.
     * 
     * @warning Core index -1 indicates no valid EKF core is available, which represents
     *          a critical navigation failure requiring immediate failsafe action.
     */
    // check for change in primary EKF, reset attitude target and log.  AC_PosControl handles position target adjustment
    if ((ahrs.get_primary_core_index() != ekf_primary_core) && (ahrs.get_primary_core_index() != -1)) {
        ekf_primary_core = ahrs.get_primary_core_index();
        LOGGER_WRITE_ERROR(LogErrorSubsystem::EKF_PRIMARY, LogErrorCode(ekf_primary_core));
        gcs().send_text(MAV_SEVERITY_WARNING, "EKF primary changed:%d", (unsigned)ekf_primary_core);
    }
}

/**
 * @brief Monitor vehicle vibrations and adjust EKF parameters for degraded sensor performance
 * 
 * @details This function implements a vibration compensation system that detects when
 *          mechanical vibrations are degrading IMU sensor performance and affecting
 *          the Extended Kalman Filter's ability to maintain accurate navigation estimates.
 * 
 *          High vibrations can cause:
 *          - Accelerometer and gyroscope measurement noise
 *          - Increased EKF innovation variances
 *          - Altitude control instability
 *          - False velocity estimates from vibration-induced acceleration noise
 * 
 *          When problematic vibrations are detected, the system automatically adjusts
 *          EKF tuning parameters to use more robust gain settings that are less
 *          sensitive to high-frequency sensor noise.
 * 
 * @warning Vibration compensation is a temporary mitigation that degrades navigation
 *          performance. The root cause of excessive vibrations should be addressed
 *          through mechanical fixes (balance, damping, secure mounting).
 * 
 * @note This function requires the vibration failsafe to be enabled via the
 *       VIBE_ENABLE parameter (g2.fs_vibe_enabled). Disabled by default since
 *       compensation may mask underlying mechanical problems.
 * 
 * Vibration Detection Criteria:
 * - Positive vertical velocity and position innovations (upward bias)
 * - Vertical velocity variance >= 1.0 m²/s² (indicating significant noise)
 * - Sustained conditions for > 1 second to avoid false triggers
 * 
 * Recovery Criteria:
 * - Vibration indicators return to normal levels
 * - Sustained improvement for > 15 seconds to ensure stability
 * 
 * Source: Blimp/ekf_check.cpp:check_vibration()
 */
void Blimp::check_vibration()
{
    /**
     * @brief Initialize timing reference for vibration detection algorithms
     * 
     * @details Uses system millisecond timer for precise timing of vibration
     *          detection and recovery phases. Consistent timing is critical for
     *          avoiding false triggers from brief vibration spikes.
     */
    uint32_t now = AP_HAL::millis();

    /**
     * @brief Initialize health check status - assume success until proven otherwise
     * 
     * @details This conservative approach ensures that sensor data retrieval failures
     *          are treated as inability to assess vibration rather than evidence of
     *          vibration problems. Failed sensor queries disable vibration compensation.
     */
    // assume checks will succeed
    bool checks_succeeded = true;

    /**
     * @brief Retrieve EKF innovation values for vibration signature analysis
     * 
     * @details EKF innovations represent the difference between sensor measurements
     *          and filter predictions. During high vibration conditions, these
     *          innovations show characteristic patterns:
     * 
     *          - vel_innovation.z: Vertical velocity measurement vs. prediction difference
     *          - pos_innovation.z: Vertical position measurement vs. prediction difference
     *          - mag_innovation: Magnetometer measurement inconsistencies
     *          - tas_innovation: True airspeed discrepancies (not used for blimps)
     *          - yaw_innovation: Heading estimate inconsistencies
     * 
     * @warning If AHRS cannot provide innovation data, vibration assessment is
     *          disabled to prevent false compensations based on incomplete information.
     * 
     * @note The innovation data corresponds to NavEKF log messages (NKF3) that can
     *       be analyzed post-flight to understand sensor fusion performance.
     */
    // check if vertical velocity and position innovations are positive (NKF3.IVD & NKF3.IPD are both positive)
    Vector3f vel_innovation;
    Vector3f pos_innovation;
    Vector3f mag_innovation;
    float tas_innovation;
    float yaw_innovation;
    if (!ahrs.get_innovations(vel_innovation, pos_innovation, mag_innovation, tas_innovation, yaw_innovation)) {
        checks_succeeded = false;
    }
    
    /**
     * @brief Detect vibration signature in vertical axis innovations
     * 
     * @details High-frequency vibrations typically cause upward bias in both vertical
     *          velocity and position innovations due to:
     *          
     *          - Accelerometer noise creating false upward acceleration readings
     *          - Integration of noisy acceleration data leading to velocity errors
     *          - Cumulative position drift from corrupted velocity estimates
     * 
     *          The requirement for BOTH innovations to be positive reduces false
     *          triggers from normal flight dynamics or sensor noise.
     * 
     * @note This detection method is specifically tuned for vibration-induced
     *       navigation errors and may not detect other types of EKF problems.
     */
    const bool innov_velD_posD_positive = is_positive(vel_innovation.z) && is_positive(pos_innovation.z);

    /**
     * @brief Retrieve EKF variance estimates for vibration severity assessment
     * 
     * @details EKF variances quantify the uncertainty in navigation estimates.
     *          During high vibration conditions, the velocity variance increases
     *          significantly as the filter struggles to distinguish real motion
     *          from vibration-induced sensor noise.
     * 
     *          The velocity variance threshold of 1.0 m²/s² represents the point
     *          where vibration noise begins to significantly degrade navigation
     *          accuracy and requires compensation through adjusted filter gains.
     * 
     * @warning Variance data is essential for vibration assessment. If AHRS cannot
     *          provide variance information, vibration compensation is disabled.
     * 
     * @note The variance data corresponds to NavEKF log messages (NK4) that track
     *       filter uncertainty over time.
     */
    // check if vertical velocity variance is at least 1 (NK4.SV >= 1.0)
    float position_variance, vel_variance, height_variance, tas_variance;
    Vector3f mag_variance;
    if (!ahrs.get_variances(vel_variance, position_variance, height_variance, mag_variance, tas_variance)) {
        checks_succeeded = false;
    }

    /**
     * @brief Evaluate conditions for vibration compensation activation/deactivation
     * 
     * @details Vibration compensation is bypassed when any of these conditions are true:
     * 
     * 1. Feature disabled (g2.fs_vibe_enabled == 0): User has disabled vibration monitoring
     * 2. Sensor data unavailable (!checks_succeeded): Cannot reliably assess vibration
     * 3. Vehicle disarmed (!motors->armed()): Vibration irrelevant when not flying
     * 4. Innovation pattern absent (!innov_velD_posD_positive): No vibration signature detected
     * 5. Low velocity variance (vel_variance < 1.0f): Vibration not affecting navigation
     * 
     * @warning Setting VIBE_ENABLE to 0 disables automatic vibration compensation,
     *          which may result in degraded navigation performance in high-vibration
     *          conditions. Only disable if causing false activations.
     * 
     * @note The 1.0 m²/s² threshold for velocity variance is calibrated based on
     *       flight testing to balance sensitivity with false alarm prevention.
     */
    // if no failure
    if ((g2.fs_vibe_enabled == 0) || !checks_succeeded || !motors->armed() || !innov_velD_posD_positive || (vel_variance < 1.0f)) {
        /**
         * @brief Handle vibration compensation recovery when conditions improve
         * 
         * @details When vibration indicators return to normal levels, the system
         *          begins a recovery process to restore standard EKF parameters.
         *          The recovery includes a 15-second stabilization period to ensure
         *          the improvement is sustained before disabling compensation.
         * 
         * @warning Premature recovery can cause navigation performance oscillations
         *          if vibration conditions are intermittent. The 15-second delay
         *          ensures stable conditions before parameter restoration.
         */
        if (vibration_check.high_vibes) {
            /**
             * @brief Initialize recovery timer when vibration conditions first improve
             * 
             * @details Sets the clear_ms timestamp to begin the 15-second recovery
             *          countdown. This ensures compensation remains active during
             *          the stabilization period.
             * 
             * @note Returns immediately to continue compensation during the recovery
             *       evaluation period.
             */
            // start clear time
            if (vibration_check.clear_ms == 0) {
                vibration_check.clear_ms = now;
                return;
            }
            
            /**
             * @brief Complete vibration compensation recovery after sustained improvement
             * 
             * @details After 15 seconds of improved vibration conditions, restore
             *          normal EKF parameters and notify operators of the change.
             *          This represents full recovery to standard navigation performance.
             * 
             * @warning The transition from resistant to normal EKF gains may cause
             *          brief navigation estimate changes as the filter adapts to
             *          the new parameter set.
             * 
             * Recovery Actions:
             * - Restore standard EKF gains for optimal navigation performance
             * - Reset all vibration monitoring timers
             * - Log successful recovery for post-flight analysis
             * - Notify ground control station of status change
             */
            // turn off vibration compensation after 15 seconds  
            if (now - vibration_check.clear_ms > 15000) {
                // restore ekf gains, reset timers and update user
                vibration_check.high_vibes = false;
                vibration_check.clear_ms = 0;
                LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_VIBE, LogErrorCode::FAILSAFE_RESOLVED);
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation OFF");
            }
        }
        
        /**
         * @brief Reset vibration detection timer when conditions are normal
         * 
         * @details Clears the start timer to ensure fresh evaluation when
         *          vibration conditions next occur. This prevents stale timing
         *          from affecting future vibration detection cycles.
         */
        vibration_check.start_ms = 0;
        return;
    }

    /**
     * @brief Initialize vibration detection timer when problematic conditions first appear
     * 
     * @details When vibration indicators first exceed thresholds, start the timing
     *          process for vibration confirmation. The system requires sustained
     *          vibration conditions before activating compensation to prevent false
     *          triggers from brief disturbances.
     * 
     * @note Clears any existing recovery timer to ensure clean state management
     *       when transitioning from recovery back to vibration detection.
     */
    // start timer
    if (vibration_check.start_ms == 0) {
        vibration_check.start_ms = now;
        vibration_check.clear_ms = 0;
        return;
    }

    /**
     * @brief Activate vibration compensation after sustained problematic conditions
     * 
     * @details After 1 second of sustained vibration indicators, activate EKF
     *          parameter adjustments to improve navigation robustness. The 1-second
     *          delay prevents activation from brief vibration spikes during normal
     *          flight maneuvers.
     * 
     * @warning Vibration compensation degrades navigation precision in favor of
     *          robustness. While necessary for maintaining basic navigation during
     *          high vibration, it is not a substitute for addressing the underlying
     *          mechanical vibration sources.
     * 
     * Activation Actions:
     * - Switch EKF to vibration-resistant gain settings
     * - Log the vibration compensation activation event
     * - Notify ground control station of the mode change
     * 
     * @note The compensation remains active until vibration conditions improve
     *       for a sustained period (15 seconds) as handled by the recovery logic.
     */
    // check if failure has persisted for at least 1 second
    if (now - vibration_check.start_ms > 1000) {
        if (!vibration_check.high_vibes) {
            // switch ekf to use resistant gains
            vibration_check.high_vibes = true;
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_VIBE, LogErrorCode::FAILSAFE_OCCURRED);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Vibration compensation ON");
        }
    }
}
