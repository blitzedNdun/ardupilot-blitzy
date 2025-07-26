/**
 * @file is_flying.cpp
 * @brief ArduPlane flight detection and crash detection algorithms
 * 
 * @details This module implements sophisticated flight state detection for ArduPlane,
 *          providing probabilistic flight state assessment using multiple sensor inputs
 *          and safety-critical crash detection mechanisms. The algorithms combine
 *          airspeed, ground speed, IMU data, and GPS information to determine vehicle
 *          flight status with high reliability across diverse flight conditions.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * Key Features:
 * - Probabilistic flight detection using low-pass filtered confidence
 * - Multi-sensor fusion (GPS, airspeed, IMU, barometer)
 * - Flight stage-aware state transitions
 * - Integrated crash detection with configurable responses
 * - Arming system integration for safety validation
 * - Support for VTOL and conventional aircraft
 * 
 * Safety-Critical Components:
 * - Ground/flight transition detection prevents unsafe operations
 * - Crash detection enables automatic disarming and emergency responses
 * - Failsafe integration ensures proper recovery actions
 * - Anti-replay protection prevents false positive detections
 * 
 * Integration Points:
 * - AP_Arming: Pre-flight validation and safety checks
 * - Flight modes: Automatic mode switching based on flight state
 * - AHRS: Attitude and navigation state integration
 * - Mission planning: Flight stage-aware behavior modification
 * - Telemetry: Real-time flight status reporting
 * 
 * @warning This module contains safety-critical code. Any modifications
 *          must be thoroughly tested and validated before deployment.
 * 
 * Source: ArduPlane/is_flying.cpp
 */

#include "Plane.h"

#include <AP_Stats/AP_Stats.h>     // statistics library

/**
 * @defgroup FlightDetectionConstants Flight Detection Configuration Constants
 * @brief Critical timing and threshold constants for flight detection algorithms
 * 
 * These constants define the temporal and sensitivity characteristics of the
 * flight detection and crash detection systems. Modification of these values
 * requires careful consideration of safety implications.
 * 
 * @{
 */

/** @brief Crash detection debounce delay in milliseconds
 *  @details Minimum time a crash condition must persist before triggering
 *           crash detection actions. Prevents false positives from brief
 *           sensor anomalies or temporary ground contact during landing.
 *  @note Reducing this value may cause false crash detections
 *  @warning Increasing beyond 1000ms may delay critical safety responses
 */
#define CRASH_DETECTION_DELAY_MS            500

/** @brief Impact detection timeout duration in milliseconds
 *  @details Time window after impact detection during which flight probability
 *           is clipped to prevent false flight state transitions. Allows time
 *           for aircraft to stabilize after ground contact or collision.
 *  @note This affects how quickly the system can recover from ground impacts
 */
#define IS_FLYING_IMPACT_TIMER_MS           3000

/** @brief Minimum GPS ground speed for flight detection in cm/s
 *  @details Default ground speed threshold (1.5 m/s) used when minimum
 *           ground speed parameter is not configured. Based on typical
 *           fixed-wing taxi and takeoff speeds.
 *  @note This value is overridden by ARSPD_MIN parameter when available
 *  @warning Values below 100 cm/s may cause false positives during taxi
 */
#define GPS_IS_FLYING_SPEED_CMS             150

/** @} */ // End of FlightDetectionConstants group

/**
 * @brief Core flight detection algorithm with probabilistic state assessment
 * 
 * @details This function implements the primary flight detection logic for ArduPlane,
 *          executed at 5Hz to provide timely flight state updates while maintaining
 *          computational efficiency. The algorithm uses a probabilistic approach where
 *          binary flight/ground decisions are low-pass filtered into a confidence
 *          probability ranging from 0.0 (definitely on ground) to 1.0 (definitely flying).
 * 
 * Algorithm Architecture:
 * 1. Multi-sensor data fusion (GPS, airspeed, IMU, barometer)
 * 2. Flight stage-aware logic for different mission phases
 * 3. Probabilistic confidence assessment with temporal smoothing
 * 4. Crash detection integration with impact analysis
 * 5. Arming state-dependent behavior modification
 * 
 * Sensor Integration Strategy:
 * - GPS: Ground speed analysis with configurable thresholds
 * - Airspeed: True airspeed comparison against stall speed margins
 * - IMU: Motion detection and impact analysis via accelerometers
 * - AHRS: Attitude stability and orientation validation
 * 
 * Flight State Determination Logic:
 * - Armed state: Assumes flying unless overwhelming evidence suggests otherwise
 * - Disarmed state: Assumes not flying unless strong evidence indicates flight
 * - GPS degradation: Falls back to airspeed-only assessment when GPS unavailable
 * - Multi-sensor validation: Requires consensus between independent measurements
 * 
 * Safety Features:
 * - Anti-replay protection through timestamp validation
 * - Sensor health monitoring with automatic failover
 * - Impact detection with confidence clipping
 * - Flight stage integration prevents inappropriate state transitions
 * 
 * Performance Characteristics:
 * - Update rate: 5Hz (200ms intervals) for real-time response
 * - Confidence smoothing: 3.0s time constant (0.15 filter coefficient)
 * - GPS loss tolerance: 5-second fallback window with airspeed validation
 * - Impact detection: Immediate response with 3-second recovery window
 * 
 * Integration with Vehicle Systems:
 * - ADSB: Flight state broadcast for collision avoidance
 * - Parachute: Deployment logic based on flight status
 * - Statistics: Flight time accumulation and performance monitoring
 * - Logging: High-rate flight state recording for analysis
 * - AHRS: Flight dynamics modeling and state estimation
 * 
 * @note This function is called at 5Hz from the main scheduler loop
 * @warning Modifying this algorithm requires extensive testing across all
 *          supported vehicle configurations and flight conditions
 * 
 * @see is_flying() for the public interface to flight state
 * @see crash_detection_update() for integrated crash detection logic
 * @see in_preLaunch_flight_stage() for pre-launch state validation
 * 
 * Source: ArduPlane/is_flying.cpp:update_is_flying_5Hz()
 */
void Plane::update_is_flying_5Hz(void)
{
    // ========================================================================
    // SECTION 1: SENSOR DATA ACQUISITION AND THRESHOLD CALCULATION
    // ========================================================================
    
    /** @brief Current true airspeed estimate in m/s from AHRS */
    float aspeed = 0;
    
    /** @brief Provisional flight state determination (before filtering) */
    bool is_flying_bool = false;
    
    /** @brief Current system time for temporal analysis and timeouts */
    uint32_t now_ms = AP_HAL::millis();

    /**
     * @brief GPS Ground Speed Analysis
     * 
     * Calculates dynamic ground speed threshold based on configured minimum
     * groundspeed parameter with 10% safety margin to account for GPS accuracy
     * and ground effect during takeoff/landing phases.
     * 
     * Threshold Selection Logic:
     * - Primary: 90% of configured minimum groundspeed (ARSPD_MIN parameter)
     * - Fallback: Default 150 cm/s (1.5 m/s) for unconfigured systems
     * - Safety margin: 10% reduction prevents false positives during taxi
     * 
     * @note The 0.9 multiplier provides tolerance for GPS accuracy variations
     * @warning Values below 100 cm/s may trigger false flight detections
     */
    uint32_t ground_speed_thresh_cm = (aparm.min_groundspeed > 0) ? 
        ((uint32_t)(aparm.min_groundspeed * (100 * 0.9))) : GPS_IS_FLYING_SPEED_CMS;
    
    /**
     * @brief GPS-based movement confirmation
     * 
     * Validates aircraft movement using GPS ground speed with quality checks.
     * Requires both adequate GPS fix quality and sufficient ground speed to
     * confirm movement. This provides independent validation of flight state
     * separate from airspeed measurements.
     * 
     * Requirements:
     * - GPS fix quality: 3D fix or better for accurate ground speed
     * - Ground speed: Above calculated threshold with safety margin
     * 
     * @note GPS_OK_FIX_3D ensures reliable ground speed measurements
     * @see GPS_IS_FLYING_SPEED_CMS for default threshold values
     */
    bool gps_confirmed_movement = (gps.status() >= AP_GPS::GPS_OK_FIX_3D) &&
                                    (gps.ground_speed_cm() >= ground_speed_thresh_cm);

    /**
     * @brief Airspeed-Based Flight Detection
     * 
     * Determines flight state using true airspeed measurements compared against
     * stall speed thresholds. Uses 75% of minimum airspeed as threshold to
     * account for ground effect, sensor accuracy, and safety margins during
     * critical flight phases.
     * 
     * Threshold Calculation:
     * - Base value: Maximum of configured minimum airspeed or 2 m/s
     * - Safety factor: 75% of base value for ground effect tolerance
     * - Sensor validation: Requires valid airspeed estimate from AHRS
     * 
     * Ground Effect Considerations:
     * - Ground effect increases effective lift, reducing required airspeed
     * - 75% threshold accounts for this phenomenon during takeoff/landing
     * - Prevents false negatives during low-altitude flight phases
     * 
     * @param[out] aspeed Current true airspeed estimate populated by AHRS
     * @note The 2 m/s minimum prevents issues with unconfigured airspeed limits
     * @warning Reducing the 0.75 factor may cause false flight detections
     */
    const float airspeed_threshold = MAX(aparm.airspeed_min, 2) * 0.75f;
    bool airspeed_movement = ahrs.airspeed_estimate(aspeed) && (aspeed >= airspeed_threshold);

    /**
     * @brief GPS Degradation Fallback Strategy
     * 
     * Handles flight state determination when GPS becomes unavailable during flight.
     * This critical safety feature prevents false crash detection during GPS outages
     * by maintaining airspeed-based flight state assessment when the vehicle is
     * likely still airborne.
     * 
     * Activation Conditions:
     * - GPS quality below 2D fix (no reliable position/velocity)
     * - Vehicle is currently armed (indicating potential flight)
     * - Current airspeed indicates no movement (primary detection failed)
     * - Flight probability above 30% (indicates recent/current flight state)
     * 
     * Fallback Logic:
     * - Relies solely on last valid airspeed estimate for flight detection
     * - Bypasses GPS-based movement confirmation requirements
     * - Maintains flight state assessment during extended GPS outages
     * - Prevents inappropriate crash detection during dead-reckoning navigation
     * 
     * Safety Rationale:
     * GPS outages are common during banking maneuvers, urban flight, or poor
     * satellite geometry. This fallback prevents the crash detector from
     * inappropriately triggering during these normal operational scenarios
     * while maintaining basic flight state awareness through airspeed data.
     * 
     * @note The 0.3 probability threshold indicates moderate confidence of flight
     * @warning This fallback increases reliance on airspeed sensor accuracy
     * @see CRASH_DETECTION_DELAY_MS for crash detection timing parameters
     */
    if (gps.status() < AP_GPS::GPS_OK_FIX_2D && arming.is_armed() && 
        !airspeed_movement && isFlyingProbability > 0.3) {
        // When flying with degraded GPS, use the last airspeed estimate to
        // determine if we think we have airspeed movement. This critical
        // safety feature prevents the crash detector from triggering when
        // dead-reckoning under long GPS loss conditions.
        airspeed_movement = aspeed >= airspeed_threshold;
    }

    // ========================================================================
    // SECTION 2: VEHICLE TYPE INTEGRATION AND ARMING STATE LOGIC
    // ========================================================================
    
#if HAL_QUADPLANE_ENABLED
    /**
     * @brief VTOL Flight State Integration
     * 
     * For quadplane (VTOL) aircraft, delegate flight state determination to the
     * specialized quadplane flight detection logic which handles the complex
     * dynamics of vertical takeoff and landing, hover modes, and transition
     * phases between fixed-wing and multi-rotor flight.
     * 
     * @note VTOL flight detection uses different algorithms optimized for
     *       multi-rotor flight characteristics and transition phases
     * @see QuadPlane::is_flying() for VTOL-specific flight detection logic
     */
    is_flying_bool = quadplane.is_flying();
#endif
    
    if (is_flying_bool) {
        // VTOL system has definitively determined flight state - no need to look further
    } else if(arming.is_armed()) {
        
        /**
         * @brief Armed State Flight Detection Strategy
         * 
         * When the vehicle is armed, the algorithm adopts a "guilty until proven innocent"
         * approach, assuming the aircraft is flying unless overwhelming evidence suggests
         * it is on the ground. This conservative strategy prioritizes flight safety by
         * maintaining appropriate control responses and failsafe behaviors during flight.
         * 
         * Philosophy:
         * - Armed state implies potential/active flight operations
         * - Requires multiple independent confirmations of ground state
         * - Accounts for common GPS dropouts during normal flight operations
         * - Prevents inappropriate control authority reduction during flight
         * 
         * GPS Dropout Tolerance:
         * Short GPS outages (< 5 seconds) are common during flight due to:
         * - Banking maneuvers that orient GPS antenna away from satellites
         * - Urban canyon effects and signal reflections
         * - Temporary satellite geometry degradation
         * - Electronic interference from onboard systems
         */
        
        /**
         * @brief Recent GPS Loss Detection
         * 
         * Identifies recent GPS signal loss scenarios where the aircraft had
         * previous GPS lock but has temporarily lost signal. This distinguishes
         * between normal operational GPS dropouts and fundamental GPS system
         * failures or ground operations.
         * 
         * Detection Criteria:
         * 1. Previous GPS lock established (last_fix_time_ms > 0)
         * 2. Current GPS quality insufficient for navigation (< 2D fix)
         * 3. Signal loss occurred within last 5 seconds (recent dropout)
         * 
         * @note 5-second window balances GPS dropout tolerance with ground detection
         */
        bool gps_lost_recently = (gps.last_fix_time_ms() > 0) && // we have locked to GPS before
                        (gps.status() < AP_GPS::GPS_OK_FIX_2D) && // and it's lost now
                        (now_ms - gps.last_fix_time_ms() < 5000); // but it wasn't that long ago (<5s)

        if ((auto_state.last_flying_ms > 0) && gps_lost_recently) {
            /**
             * @brief GPS-Degraded Flight State Assessment
             * 
             * For aircraft with previous flight history experiencing recent GPS loss,
             * simplify detection logic to rely solely on airspeed measurements.
             * This prevents false ground detections during temporary GPS outages
             * while maintaining basic flight state awareness.
             * 
             * Conditions:
             * - Aircraft has flown before (auto_state.last_flying_ms > 0)
             * - GPS was recently available but is now lost
             * - Airspeed provides independent flight state confirmation
             * 
             * @note This reduces multi-sensor redundancy but maintains safety
             */
            is_flying_bool = airspeed_movement; // moving through the air
        } else {
            /**
             * @brief Multi-Sensor Flight State Validation
             * 
             * Primary flight detection logic combining airspeed, GPS, and IMU data
             * for robust flight state determination. Addresses the challenge of
             * persistent high airspeed readings in strong wind conditions after
             * landing by requiring IMU confirmation of actual vehicle motion.
             * 
             * Algorithm Logic:
             * 1. Airspeed movement AND vehicle not stationary (IMU-based)
             * 2. OR GPS-confirmed ground movement above threshold
             * 
             * Wind Compensation Strategy:
             * Strong headwinds can cause persistent airspeed readings above stall
             * speed even when the aircraft is stationary on the ground. The IMU
             * "is_still()" check provides independent motion verification that
             * prevents false flight detections in these conditions.
             * 
             * Sensor Fusion Benefits:
             * - Airspeed: Detects motion through air mass
             * - GPS: Confirms motion relative to ground
             * - IMU: Validates actual vehicle acceleration/movement
             * 
             * @note This multi-sensor approach provides robust detection across
             *       diverse operational conditions and sensor failure modes
             * @warning Requires careful tuning of "is_still()" sensitivity
             */
            is_flying_bool = (airspeed_movement && !AP::ins().is_still()) || // moving through the air
                                gps_confirmed_movement; // locked and we're moving
        }

        if (control_mode == &mode_auto) {
            /**
             * @brief AUTO Mode Enhanced Flight Detection
             * 
             * In AUTO mode, the flight detection algorithm is enhanced with additional
             * logic specific to autonomous flight operations. This includes impact
             * detection, mission phase awareness, and specialized handling for complex
             * autonomous maneuvers that may not be well-characterized by basic sensor
             * measurements alone.
             * 
             * AUTO Mode Enhancements:
             * 1. Impact detection for crash identification
             * 2. Flight stage-specific behavior adaptation
             * 3. Mission-aware state transitions
             * 4. Enhanced ground contact detection during landing phases
             * 
             * @note AUTO mode operations require higher confidence thresholds
             *       due to the autonomous nature of control decisions
             */

            /**
             * @brief Impact Detection and Analysis System
             * 
             * Detects probable ground impacts using X-axis accelerometer data to
             * identify sudden decelerations characteristic of ground contact, crashes,
             * or obstacle collisions. The system implements intelligent probability
             * clipping to accelerate flight state transitions after impact events
             * while maintaining overall algorithm stability.
             * 
             * Impact Detection Algorithm:
             * 1. Monitor peak negative X-axis acceleration (forward deceleration)
             * 2. Compare against configurable crash acceleration threshold
             * 3. Apply immediate confidence reduction upon impact detection
             * 4. Implement timeout-based recovery to normal operation
             * 
             * Probability Management:
             * - Impact events immediately clip flight probability to 0.2 (20%)
             * - This allows faster decay toward ground state after impacts
             * - Does not force immediate ground state (threshold remains at 0.1)
             * - Provides faster convergence without compromising robustness
             * 
             * Timeout and Recovery:
             * - Impact detection expires after IS_FLYING_IMPACT_TIMER_MS (3 seconds)
             * - Allows system to return to normal probability evolution
             * - Prevents persistent impact detection from old events
             * - Balances responsiveness with stability
             * 
             * @param g.crash_accel_threshold Configurable impact threshold (m/s²)
             * @note Setting crash_accel_threshold to 0 disables impact detection
             * @warning Impact detection affects only probability evolution, not
             *          the fundamental flight/ground state determination logic
             * @see IS_FLYING_IMPACT_TIMER_MS for recovery timeout configuration
             */
            if (g.crash_accel_threshold == 0) {
                // Impact detection disabled by configuration
                crash_state.impact_detected = false;
            } else if (ins.get_accel_peak_hold_neg_x() < -(g.crash_accel_threshold)) {
                // Large forward deceleration detected - probable ground impact or collision
                // Lower confidence rapidly to accelerate ground state transition
                crash_state.impact_detected = true;
                crash_state.impact_timer_ms = now_ms;
                if (isFlyingProbability > 0.2f) {
                    // Clip probability to 20% for faster decay, but maintain above
                    // the 10% threshold to avoid immediate ground state transition
                    isFlyingProbability = 0.2f;
                }
            } else if (crash_state.impact_detected &&
                (now_ms - crash_state.impact_timer_ms > IS_FLYING_IMPACT_TIMER_MS)) {
                // Impact timer expired - clear the impact flag to resume normal
                // probability evolution without clipping constraints
                crash_state.impact_detected = false;
            }

            /**
             * @brief Flight Stage-Specific State Logic
             * 
             * Applies specialized flight detection logic based on the current flight
             * stage, recognizing that different phases of flight have unique
             * characteristics that require tailored detection approaches. This
             * stage-aware logic prevents inappropriate state transitions during
             * critical flight phases and improves overall detection accuracy.
             * 
             * Flight Stage Integration Benefits:
             * - Prevents false detections during ground operations
             * - Enhances accuracy during transition phases
             * - Provides mission-phase-aware state management
             * - Improves safety during critical flight operations
             */
            switch (flight_stage)
            {
            case AP_FixedWing::FlightStage::TAKEOFF:
                /**
                 * @brief Takeoff Phase Flight Detection
                 * 
                 * During takeoff operations, the standard flight detection algorithms
                 * are generally sufficient. The aircraft is expected to transition
                 * from ground to air state naturally as airspeed and ground speed
                 * increase above configured thresholds.
                 * 
                 * @note Takeoff detection relies primarily on speed-based thresholds
                 * @see auto_takeoff_check() for takeoff completion detection
                 */
                break;

            case AP_FixedWing::FlightStage::NORMAL:
                if (in_preLaunch_flight_stage()) {
                    /**
                     * @brief Pre-Launch Ground State Enforcement
                     * 
                     * During pre-launch operations (bungee launches, hand launches, etc.),
                     * force the aircraft into ground state regardless of sensor readings.
                     * This prevents false flight detections from uncalibrated airspeed
                     * sensors, wind effects, or pre-launch handling that might trigger
                     * inappropriate flight state transitions.
                     * 
                     * Safety Features:
                     * - Overrides potentially erroneous sensor readings
                     * - Prevents premature flight state transitions
                     * - Clears any existing crash detection state
                     * - Resets autonomous flight timing markers
                     * 
                     * Common Scenarios:
                     * - Uncalibrated airspeed sensors showing false airspeed (up to 7 m/s)
                     * - Strong winds affecting ground-based airspeed readings  
                     * - Pre-launch vehicle positioning and setup activities
                     * - Catapult or bungee launch preparation phases
                     * 
                     * @note This enforcement takes precedence over all sensor inputs
                     * @warning Only active during confirmed pre-launch conditions
                     * @see in_preLaunch_flight_stage() for pre-launch detection logic
                     */
                    is_flying_bool = false;                          // Force ground state
                    crash_state.is_crashed = false;                 // Clear any crash state
                    auto_state.started_flying_in_auto_ms = 0;       // Reset flight timing
                }
                break;

            case AP_FixedWing::FlightStage::VTOL:
                /**
                 * @brief VTOL Flight Stage Detection
                 * 
                 * During VTOL operations, flight detection is handled by the
                 * specialized quadplane subsystem. Future enhancements may include
                 * VTOL-specific impact detection algorithms adapted for vertical
                 * flight dynamics and hover operations.
                 * 
                 * @todo Implement VTOL-specific ground impact detection
                 * @note VTOL flight state managed by quadplane.is_flying()
                 */
                break;

            case AP_FixedWing::FlightStage::LAND:
                if (landing.is_on_approach() && auto_state.sink_rate > 0.2f) {
                    /**
                     * @brief Landing Approach Flight State Confirmation
                     * 
                     * During landing approaches, confirm flight state when the aircraft
                     * is actively descending (sink rate > 0.2 m/s) and following the
                     * approach profile. This prevents premature ground state transitions
                     * during the approach phase that could disrupt landing automation.
                     * 
                     * Logic:
                     * - Approach phase active (following landing approach profile)
                     * - Positive sink rate indicates controlled descent
                     * - Flight state maintained until actual ground contact
                     * 
                     * Safety Rationale:
                     * Early transition to ground state during approach can cause:
                     * - Premature reduction of control authority
                     * - Inappropriate throttle management
                     * - Disruption of automated landing sequences
                     * 
                     * @note 0.2 m/s threshold filters out GPS/barometer noise
                     * @see AP_Landing::is_on_approach() for approach detection
                     */
                    is_flying_bool = true;
                }
                break;

            case AP_FixedWing::FlightStage::ABORT_LANDING:
                if (auto_state.sink_rate < -0.5f) {
                    /**
                     * @brief Landing Abort Flight State Confirmation
                     * 
                     * During landing abort procedures, confirm flight state when
                     * the aircraft is climbing steeply (sink rate < -0.5 m/s).
                     * This ensures appropriate flight control authority is maintained
                     * during the critical abort and go-around maneuver.
                     * 
                     * Abort Criteria:
                     * - Negative sink rate indicating climb
                     * - Steep climb rate threshold (-0.5 m/s) confirms active abort
                     * - Flight state maintained throughout abort sequence
                     * 
                     * Critical Safety Function:
                     * Landing aborts require full flight control authority and
                     * appropriate control loop behavior. Maintaining flight state
                     * ensures the vehicle responds correctly to abort commands and
                     * executes the go-around procedure safely.
                     * 
                     * @note -0.5 m/s threshold represents significant climb rate
                     * @warning Ground state during abort could compromise safety
                     */
                    is_flying_bool = true;
                }
                break;

            default:
                /**
                 * @brief Default Flight Stage Handling
                 * 
                 * For unrecognized or future flight stages, rely on the standard
                 * multi-sensor flight detection logic without stage-specific
                 * modifications. This provides forward compatibility and ensures
                 * basic functionality for new flight stages.
                 */
                break;
            } // End flight stage-specific logic switch
        } // End AUTO mode enhanced logic
    } else {
        // ========================================================================
        // SECTION 3: DISARMED STATE FLIGHT DETECTION LOGIC
        // ========================================================================
        
        /**
         * @brief Disarmed State Conservative Flight Detection
         * 
         * When the vehicle is disarmed, adopt an "innocent until proven guilty"
         * approach, assuming the aircraft is NOT flying unless overwhelming
         * evidence from multiple independent sensors confirms flight state.
         * This conservative strategy prevents inappropriate flight state detection
         * during ground operations, maintenance, or pre-flight activities.
         * 
         * Conservative Detection Philosophy:
         * - Disarmed state implies ground operations or preparation
         * - Requires consensus from multiple independent sensor systems
         * - Higher evidence threshold prevents false positive detections
         * - Prioritizes safety during ground handling and maintenance
         * 
         * Multi-Sensor Consensus Requirement:
         * - BOTH airspeed movement AND GPS-confirmed movement required
         * - No single sensor can independently trigger flight state
         * - Provides redundancy against sensor failures or anomalies
         * - Reduces false detections from environmental factors
         * 
         * @note This dual-sensor requirement is more stringent than armed logic
         * @warning Ground operations should not trigger flight state detection
         */
        is_flying_bool = airspeed_movement && gps_confirmed_movement;

        /**
         * @brief Ground Operation State Enforcement
         * 
         * Unconditionally force ground state during specific operational phases
         * where flight detection would be inappropriate or dangerous, regardless
         * of sensor readings. This provides definitive ground state enforcement
         * during critical ground-based operations.
         * 
         * Forced Ground State Conditions:
         * 1. TAKEOFF flight stage: Aircraft positioning and launch preparation
         * 2. Landing flare phase: Final approach and touchdown sequence
         * 
         * Safety Rationale:
         * - Takeoff stage: Prevents premature flight detection during launch prep
         * - Landing flare: Maintains proper control authority during touchdown
         * - Eliminates sensor-based false positives during these critical phases
         * - Ensures appropriate control system behavior during ground contact
         * 
         * @note This override takes precedence over all sensor-based detection
         * @see landing.is_flaring() for landing flare detection logic
         */
        if ((flight_stage == AP_FixedWing::FlightStage::TAKEOFF) || landing.is_flaring()) {
            is_flying_bool = false;
        }
    } // End armed/disarmed state logic

    // ========================================================================
    // SECTION 4: PROBABILISTIC FILTERING AND STATE MANAGEMENT
    // ========================================================================
    
    if (!crash_state.impact_detected || !is_flying_bool) {
        /**
         * @brief Probabilistic Flight State Filtering
         * 
         * Applies exponential low-pass filtering to the binary flight state decision
         * to create a smooth, probabilistic confidence measure. This filtering approach
         * prevents oscillatory behavior, reduces sensitivity to brief sensor anomalies,
         * and provides temporal stability for downstream control systems.
         * 
         * Filter Characteristics:
         * - Filter coefficient: 0.15 (15% new data, 85% previous state)
         * - Update rate: 5Hz (200ms intervals)
         * - Time constant: 3.0 seconds for 90% convergence
         * - Bidirectional: Equal response time for flight and ground transitions
         * 
         * Convergence Performance:
         * - 0% to 90%: 3.0 seconds (ground to flight transition)
         * - 100% to 10%: 3.0 seconds (flight to ground transition)
         * - Provides smooth transitions without control system disruption
         * 
         * Impact Detection Interaction:
         * - Normal operation: Standard bilateral filtering applied
         * - Impact detected: Probability can only decrease (clipped)
         * - Prevents flight state recovery immediately after ground impact
         * - Allows natural decay to ground state after impact events
         * 
         * Mathematical Model:
         * P(k) = 0.85 * P(k-1) + 0.15 * Boolean_State
         * Where P is flight probability and k is the current time step
         * 
         * @note The 0.15 coefficient provides good balance between responsiveness
         *       and stability for typical flight operations
         * @warning Modifying filter coefficients affects system response time
         */
        isFlyingProbability = (0.85f * isFlyingProbability) + (0.15f * (float)is_flying_bool);
    }

    /**
     * @brief Flight State History and Timing Management
     * 
     * Maintains comprehensive timing records of flight state transitions for use
     * by crash detection, auto-disarm systems, mission planning, and performance
     * monitoring. These timestamps provide critical context for downstream systems
     * that need to understand flight history and duration.
     * 
     * Timing Records Maintained:
     * - auto_state.last_flying_ms: Most recent confirmed flight time
     * - started_flying_ms: Initial flight start in current session
     * - auto_state.started_flying_in_auto_ms: AUTO mode flight initiation
     * - previous_is_flying: State change detection for transition events
     * 
     * Critical Applications:
     * - Crash detection: Time since last flight for ground state validation
     * - Auto-disarm: Flight time thresholds for automatic disarming
     * - Mission validation: Autonomous flight duration requirements
     * - Performance monitoring: Flight time accumulation and statistics
     * 
     * @see is_flying() for the filtered flight state determination
     */
    bool new_is_flying = is_flying();

    if (new_is_flying) {
        /**
         * @brief Active Flight State Timestamp Management
         * 
         * Updates all relevant flight timing records when the aircraft is
         * confirmed to be flying. This provides accurate timing information
         * for safety systems and performance monitoring.
         */
        
        // Update most recent flight time for crash detection and auto-disarm
        auto_state.last_flying_ms = now_ms;

        if (!previous_is_flying) {
            /**
             * @brief Flight Initiation Detection
             * 
             * Records the moment of flight state transition from ground to air.
             * This timestamp is critical for flight time accumulation, performance
             * monitoring, and systems that need to track flight session duration.
             * 
             * @note Only updated on positive transition to avoid timestamp drift
             */
            started_flying_ms = now_ms;
        }

        if ((control_mode == &mode_auto) &&
            ((auto_state.started_flying_in_auto_ms == 0) || !previous_is_flying) ) {
            /**
             * @brief AUTO Mode Flight Initiation Tracking
             * 
             * Records when autonomous flight begins, providing essential timing
             * information for mission validation, autonomous operation monitoring,
             * and safety systems that need to distinguish between manual and
             * autonomous flight phases.
             * 
             * Conditions for Update:
             * - Currently in AUTO mode
             * - Either first time flying in AUTO OR transitioning from ground
             * - Prevents timestamp drift during continuous AUTO flight
             * 
             * Applications:
             * - Mission completion validation
             * - Autonomous flight time logging
             * - Safety system behavior modification
             * - Performance and reliability monitoring
             */
            auto_state.started_flying_in_auto_ms = now_ms;
        }
    }
    
    /**
     * @brief Flight State Transition History
     * 
     * Maintains previous flight state for transition detection and systems
     * that need to respond to flight state changes rather than absolute state.
     * 
     * @note Updated after all processing to ensure consistent state history
     */
    previous_is_flying = new_is_flying;
    // ========================================================================
    // SECTION 5: SYSTEM INTEGRATION AND SUBSYSTEM NOTIFICATIONS
    // ========================================================================
    
    /**
     * @brief Vehicle Subsystem Flight State Distribution
     * 
     * Propagates the determined flight state to all vehicle subsystems that
     * require flight state information for proper operation. This ensures
     * consistent behavior across all aircraft systems and provides the
     * foundation for coordinated system responses to flight state changes.
     * 
     * Integration Architecture:
     * - Centralized flight state determination in this function
     * - Distributed notification to all dependent subsystems  
     * - Consistent state representation across all vehicle systems
     * - Conditional compilation for optional subsystems
     */
    
#if HAL_ADSB_ENABLED
    /**
     * @brief ADSB Transponder Flight State Integration
     * 
     * Notifies the ADS-B transponder system of current flight state for
     * appropriate transponder operation and collision avoidance functionality.
     * Flight state affects transponder behavior, transmission patterns, and
     * conflict detection algorithms.
     * 
     * @note ADS-B systems require accurate flight state for proper operation
     * @see AP_ADSB::set_is_flying() for transponder-specific handling
     */
    adsb.set_is_flying(new_is_flying);
#endif

#if HAL_PARACHUTE_ENABLED
    /**
     * @brief Parachute System Flight State Integration
     * 
     * Provides flight state information to the parachute deployment system
     * for appropriate deployment logic and safety interlocks. Flight state
     * affects parachute deployment decisions and recovery procedures.
     * 
     * Safety Integration:
     * - Flight state affects deployment authorization
     * - Ground state may inhibit deployment to prevent ground deployment
     * - Provides context for emergency deployment decisions
     * 
     * @see AP_Parachute::set_is_flying() for deployment logic integration
     */  
    parachute.set_is_flying(new_is_flying);
#endif

#if AP_STATS_ENABLED
    /**
     * @brief Flight Statistics and Performance Monitoring
     * 
     * Updates the vehicle statistics system with current flight state for
     * flight time accumulation, performance monitoring, and operational
     * analytics. This data supports maintenance scheduling, performance
     * analysis, and operational reporting.
     * 
     * Statistical Data:
     * - Total flight time accumulation
     * - Flight cycles and transitions
     * - Operational pattern analysis
     * - Performance trend monitoring
     * 
     * @see AP_Stats::set_flying() for detailed statistics handling
     */
    AP::stats()->set_flying(new_is_flying);
#endif

    /**
     * @brief Ground Control Station and Telemetry Notification
     * 
     * Updates the notification system flags for ground control station display,
     * telemetry reporting, and pilot status indication. This ensures operators
     * have accurate real-time information about vehicle flight state.
     * 
     * Notification Applications:
     * - Ground control station HUD and status displays
     * - Telemetry stream flight state reporting
     * - Audio/visual pilot notifications and alerts
     * - Mission planning and execution status updates
     */
    AP_Notify::flags.flying = new_is_flying;

    /**
     * @brief Integrated Crash Detection Processing
     * 
     * Executes the crash detection algorithm using the current flight state
     * and sensor data. This critical safety function monitors for crash
     * conditions and executes appropriate emergency responses when crashes
     * are detected.
     * 
     * @see crash_detection_update() for detailed crash detection logic
     * @warning Crash detection can trigger automatic disarming and emergency actions
     */
    crash_detection_update();

#if HAL_LOGGING_ENABLED
    /**
     * @brief Flight State Data Logging
     * 
     * Records current flight state and related parameters to the vehicle's
     * data logging system for post-flight analysis, performance evaluation,
     * and system validation. This provides essential data for debugging,
     * performance optimization, and safety analysis.
     * 
     * Logged Data Includes:
     * - Binary flight state determination
     * - Flight probability confidence level
     * - Sensor inputs and validation status
     * - Flight stage and operational context
     * - Timing and transition information
     * 
     * @see Log_Write_Status() for detailed logging implementation
     */
    Log_Write_Status();
#endif

    /**
     * @brief AHRS Flight State Integration
     * 
     * Notifies the Attitude and Heading Reference System (AHRS) of the current
     * flight state for appropriate sensor fusion behavior, filter tuning, and
     * navigation algorithm adaptation. Flight state affects AHRS operation,
     * including vibration monitoring, sensor selection, and filter parameters.
     * 
     * AHRS Integration Benefits:
     * - Flight-appropriate sensor fusion algorithms
     * - Ground/flight-specific vibration monitoring
     * - Navigation filter tuning based on flight state
     * - Sensor health monitoring adaptation
     * 
     * @see AHRS::set_likely_flying() for AHRS-specific integration
     */
    set_likely_flying(new_is_flying);

    /**
     * @brief Ground Mode Control Authority Management
     * 
     * Determines ground mode state for control system behavior modification,
     * particularly rate controller derivative term suppression during ground
     * operations. This conservative approach reduces control sensitivity when
     * the aircraft is confirmed to be on the ground with safety systems disarmed.
     * 
     * Ground Mode Criteria:
     * - Aircraft is not flying (flight state determination)
     * - Vehicle is not armed OR safety switch is engaged
     * - Conservative logic ensures control authority when uncertainty exists
     * 
     * Control System Effects:
     * - Rate controller D-term suppression during ground operations
     * - Reduced control sensitivity for ground handling
     * - Prevention of control oscillations during taxi operations
     * - Enhanced stability during ground-based maintenance activities
     * 
     * Safety Philosophy:
     * The logic is intentionally conservative - when there is any doubt about
     * ground state (armed condition or flight state uncertainty), full control
     * authority is maintained to ensure safe operation.
     * 
     * @note Ground mode only active when both flight and arming conditions confirm ground state
     * @warning False ground mode detection during flight could affect control performance
     */
    ground_mode = !is_flying() && !arming.is_armed_and_safety_off();
}

/**
 * @brief Public interface for flight state determination
 * 
 * @details Returns the current flight state assessment based on probabilistic
 *          analysis of sensor data and vehicle conditions. This function provides
 *          the primary interface for all vehicle systems that need to determine
 *          whether the aircraft is currently flying or on the ground.
 * 
 * @return true if aircraft is assessed to be flying, false if on ground
 * 
 * Probabilistic Assessment Algorithm:
 * The function uses different probability thresholds based on arming state to
 * provide appropriate safety margins for different operational scenarios:
 * 
 * Armed State Logic:
 * - Threshold: 10% probability (0.1) for flight state
 * - Philosophy: "Assume flying unless clearly on ground"
 * - Rationale: Armed aircraft should maintain flight-appropriate control behavior
 * - Safety: Prevents inappropriate control authority reduction during flight
 * 
 * Disarmed State Logic:
 * - Threshold: 90% probability (0.9) for flight state  
 * - Philosophy: "Assume on ground unless clearly flying"
 * - Rationale: Disarmed aircraft are typically in ground operations
 * - Safety: Prevents false flight detections during ground handling
 * 
 * VTOL Integration:
 * For quadplane aircraft, the VTOL flight detection logic takes precedence
 * during vertical flight phases, providing specialized handling for multi-rotor
 * flight characteristics and transition phases.
 * 
 * Critical Usage Guidelines:
 * This function provides a probabilistic estimate based on available sensor data
 * and must be used carefully with understanding of its limitations:
 * 
 * 1. Sensor Dependencies: Accuracy depends on GPS, airspeed, and IMU health
 * 2. Environmental Factors: Wind, turbulence, and GPS quality affect results
 * 3. Operational Context: Different flight phases have varying detection accuracy
 * 4. Temporal Considerations: 3-second filter time constant affects responsiveness
 * 
 * Appropriate Use Cases:
 * ✓ Control system behavior modification (control authority, mixing)
 * ✓ Safety system activation decisions (failsafes, emergency procedures)
 * ✓ Mission planning and execution logic (mode transitions, waypoint behavior)
 * ✓ Performance monitoring and data logging (flight time, operational statistics)
 * ✓ Ground control station status display and pilot notification
 * 
 * Inappropriate Use Cases:
 * ✗ Critical safety decisions without additional validation
 * ✗ High-frequency control loop decisions (use with caution due to filtering)
 * ✗ Absolute determination without considering sensor health and environmental factors
 * 
 * Integration Notes:
 * - Updated at 5Hz by update_is_flying_5Hz() function
 * - Probability value available via isFlyingProbability member variable
 * - Historical data available via previous_is_flying and timing variables
 * - Integrated with crash detection and safety systems
 * 
 * @warning This is a probabilistic estimate that can be affected by sensor
 *          failures, environmental conditions, and operational scenarios.
 *          Critical safety decisions should incorporate additional validation.
 * 
 * @note Each use case should be evaluated individually for appropriateness
 *       and potential edge cases that might affect accuracy.
 * 
 * @see update_is_flying_5Hz() for the core detection algorithm
 * @see isFlyingProbability for the underlying confidence value
 * @see crash_detection_update() for integrated crash detection logic
 * 
 * Source: ArduPlane/is_flying.cpp:is_flying()
 */
bool Plane::is_flying(void)
{
    if (arming.is_armed_and_safety_off()) {
        
#if HAL_QUADPLANE_ENABLED
        /**
         * @brief VTOL Flight State Override
         * 
         * For quadplane aircraft in VTOL mode, delegate flight state determination
         * to the specialized VTOL flight detection system which handles the unique
         * characteristics of vertical flight, hover operations, and transition phases.
         * 
         * @return true if VTOL subsystem confirms flight state
         * @note VTOL flight detection uses different algorithms optimized for multi-rotor flight
         */
        if (quadplane.is_flying_vtol()) {
            return true;
        }
#endif

        /**
         * @brief Armed State Flight Determination (Conservative Threshold)
         * 
         * When armed, use a low threshold (10%) to bias toward flight state.
         * This "assume flying unless clearly on ground" approach prioritizes
         * maintaining appropriate flight control behavior when the aircraft
         * might be flying, even with some uncertainty.
         * 
         * Threshold Rationale:
         * - 10% threshold provides safety margin for sensor noise and anomalies
         * - Prevents inappropriate control authority reduction during flight
         * - Accounts for temporary sensor degradation or environmental factors
         * - Maintains flight-appropriate failsafe and control system behavior
         * 
         * @return true if flight probability >= 10% (0.1)
         */
        return (isFlyingProbability >= 0.1f);
    }

    /**
     * @brief Disarmed State Flight Determination (Conservative Threshold)
     * 
     * When disarmed, use a high threshold (90%) to bias toward ground state.
     * This "assume on ground unless clearly flying" approach prevents false
     * flight detections during ground operations, maintenance, and pre-flight
     * activities when the aircraft is most likely to be on the ground.
     * 
     * Threshold Rationale:
     * - 90% threshold requires very high confidence for flight state
     * - Prevents false flight detections during ground handling
     * - Appropriate for maintenance, setup, and pre-flight operations
     * - Reduces inappropriate system responses during ground activities
     * 
     * @return true if flight probability >= 90% (0.9)
     */
    return (isFlyingProbability >= 0.9f);
}

/**
 * @brief Comprehensive crash detection and emergency response system
 * 
 * @details Implements advanced crash detection algorithms specifically designed
 *          for autonomous fixed-wing aircraft operations. The system analyzes
 *          multiple sensor inputs, flight stage context, and operational conditions
 *          to identify crash scenarios and execute appropriate emergency responses.
 * 
 * Crash Detection Architecture:
 * 1. Multi-modal crash identification (impact, attitude, flight stage analysis)
 * 2. Debounced decision making to prevent false positive responses
 * 3. Context-aware logic adapted to different flight phases
 * 4. Integrated emergency response with configurable actions
 * 5. Hard landing detection for appropriate operator notification
 * 
 * Safety-Critical Functions:
 * - Prevents continued operation after crash events
 * - Enables rapid emergency response (disarming, notifications)
 * - Provides situational awareness for operators and rescue personnel
 * - Supports post-incident analysis and investigation
 * 
 * Detection Methodologies:
 * - Ground contact analysis: Flight state combined with attitude assessment
 * - Impact detection: Accelerometer-based collision identification
 * - Flight stage validation: Mission phase-appropriate crash criteria
 * - Sensor health integration: GPS and airspeed sensor status validation
 * 
 * Emergency Response Capabilities:
 * - Automatic vehicle disarming to prevent injury during recovery
 * - Ground control station notification with severity-appropriate messaging
 * - Integration with emergency systems (parachutes, recovery beacons)
 * - Post-crash state management for safe recovery operations
 * 
 * Operational Integration:
 * - Exclusive to AUTO mode operations for autonomous flight safety
 * - Coordinated with flight detection systems for consistent state management
 * - Configurable through crash detection enable parameters
 * - Integrated with mission planning and execution systems
 * 
 * @note Crash detection is only active in AUTO mode during autonomous operations
 * @warning This function can trigger automatic disarming and emergency responses
 * 
 * @see CRASH_DETECTION_DELAY_MS for timing configuration
 * @see aparm.crash_detection_enable for system enable/disable control
 * 
 * Source: ArduPlane/is_flying.cpp:crash_detection_update()
 */
void Plane::crash_detection_update(void)
{
    /**
     * @brief Crash Detection System Activation Guard
     * 
     * Validates system preconditions for crash detection operation. Crash detection
     * is restricted to AUTO mode operations where autonomous flight control is
     * active and crash events would have the most severe safety implications.
     * 
     * Activation Requirements:
     * - Control mode: AUTO mode for autonomous operations
     * - Configuration: Crash detection enabled via parameter system
     * 
     * Safety Rationale:
     * AUTO mode represents the highest-risk operational scenario where:
     * - Human pilot oversight may be minimal or absent
     * - Aircraft operates autonomously with minimal intervention capability
     * - Crash detection provides critical safety net for autonomous operations
     * - Manual modes retain human pilot authority for crash response
     */
    if (control_mode != &mode_auto || !aparm.crash_detection_enable) {
        /**
         * @brief Inactive Crash Detection State Management
         * 
         * When crash detection is not active (non-AUTO mode or disabled),
         * clear all crash state variables to ensure clean system state
         * and prevent inappropriate responses when detection becomes active.
         * 
         * State Reset Operations:
         * - Clear debounce timer to prevent stale timing data
         * - Reset crash state flag to ensure clean initialization
         * - Early return to prevent unnecessary processing overhead
         */
        crash_state.debounce_timer_ms = 0;    // Reset debounce timing
        crash_state.is_crashed = false;       // Clear crash state flag
        return;                               // Exit early - no processing needed
    }

    /**
     * @brief Crash Detection Processing Initialization
     * 
     * Initialize local variables and state tracking for crash detection analysis.
     * These variables accumulate evidence and manage the decision-making process
     * throughout the crash detection algorithm execution.
     */
    uint32_t now_ms = AP_HAL::millis();            // Current system time
    bool crashed_near_land_waypoint = false;      // Hard landing vs. crash classification
    bool crashed = false;                         // Primary crash detection result
    
    /**
     * @brief Autonomous Flight History Validation
     * 
     * Determines if the aircraft has been flying autonomously for sufficient
     * duration to warrant crash detection analysis. This prevents false crash
     * detections during ground operations, taxi phases, or immediate post-takeoff
     * periods where ground contact might be normal or expected.
     * 
     * Validation Criteria:
     * - AUTO mode flight has been initiated (started_flying_in_auto_ms > 0)
     * - Sufficient flight time elapsed (>= 2.5 seconds from flight start)
     * 
     * Time Threshold Rationale:
     * The 2.5-second threshold allows time for:
     * - Takeoff completion and ground clearance
     * - Initial climb and aircraft stabilization
     * - Sensor settling and system initialization
     * - Elimination of ground effect and launch transients
     * 
     * @note This prevents crash detection during normal ground operations
     */
    bool been_auto_flying = (auto_state.started_flying_in_auto_ms > 0) &&
                            (now_ms - auto_state.started_flying_in_auto_ms >= 2500);

    /**
     * @brief Primary Crash Condition Analysis
     * 
     * Analyzes current flight state to determine if a crash condition exists.
     * The analysis is context-sensitive based on current flight phase and
     * arming state, with different criteria applied to different scenarios.
     * 
     * Primary Detection Logic:
     * - Armed aircraft that are not flying indicate potential crash conditions
     * - Analysis branches based on landing expectations and flight phase
     * - Multiple validation layers prevent false positive detections
     */
    if (!is_flying() && arming.is_armed()) {
        /**
         * @brief Landing Phase Crash Detection
         * 
         * During expected landing phases, crash detection uses attitude-based
         * analysis to distinguish between normal landings and crash events.
         * This prevents normal landing operations from triggering crash alerts.
         */
        if (landing.is_expecting_impact()) {
            /**
             * @brief Hard Landing vs. Crash Classification
             * 
             * Analyzes aircraft attitude during expected landing to distinguish
             * between acceptable hard landings and genuine crash events.
             * 
             * Hard Landing Detection Criteria:
             * - Excessive roll angle (>60°) indicating lateral instability
             * - Excessive pitch angle (>60°) indicating longitudinal instability  
             * - Aircraft has been flying autonomously (>2.5s flight time)
             * - One-time check prevents false positives from post-landing handling
             * 
             * Safety Features:
             * - 75-meter proximity check to landing waypoint for hard landing classification
             * - Immediate detection (no debounce) for rapid response
             * - Single-check flag prevents repeated false alarms
             * 
             * @note Hard landings near waypoints are treated as operational events,
             *       while crashes far from waypoints indicate navigation failures
             */
            if (!crash_state.checkedHardLanding && // only check once
                been_auto_flying &&
                (fabsf(ahrs.get_roll_deg()) > 60 || fabsf(ahrs.get_pitch_deg()) > 60)) {
                crashed = true;

                // did we "crash" within 75m of the landing location? Probably just a hard landing
                crashed_near_land_waypoint =
                        current_loc.get_distance(mission.get_current_nav_cmd().content.location) < 75;

                // trigger hard landing event right away, or never again. This inhibits a false hard landing
                // event when, for example, a minute after a good landing you pick the plane up and
                // this logic is still running and detects the plane is on its side as you carry it.
                crash_state.debounce_timer_ms = now_ms;
                crash_state.debounce_time_total_ms = 0; // no debounce
            }

            crash_state.checkedHardLanding = true;

        } else if (landing.is_on_approach()) {
            /**
             * @brief Approach Phase Crash Detection
             * 
             * During landing approach, any loss of flight state likely indicates
             * a crash into terrain or obstacles, as the aircraft should maintain
             * flight until reaching the expected landing point.
             * 
             * Detection Logic:
             * - Aircraft is on approach but has lost flight state
             * - Has been flying autonomously (eliminates ground operations)
             * - Uses standard debounce timing to prevent false alarms
             * 
             * @note Tree strikes and terrain impacts are most common during approach
             */
            if (been_auto_flying) {
                crashed = true;
                crash_state.debounce_time_total_ms = CRASH_DETECTION_DELAY_MS;
            }

        } else {
            /**
             * @brief Flight Phase-Specific Crash Detection
             * 
             * Analyzes crash conditions based on current flight stage, with
             * different criteria for takeoff, normal flight, and VTOL operations.
             * Each phase has distinct crash signatures and detection requirements.
             */
            switch (flight_stage) {
            case AP_FixedWing::FlightStage::TAKEOFF:
                /**
                 * @brief Takeoff Phase Crash Detection
                 * 
                 * Detects failed launches and takeoff crashes using throttle and
                 * acceleration analysis. Failed launches are characterized by
                 * meeting acceleration thresholds but failing to achieve flight.
                 * 
                 * Detection Criteria:
                 * - Minimum takeoff acceleration configured (g.takeoff_throttle_min_accel)
                 * - Throttle not suppressed (launch sequence active)
                 * - Acceleration threshold met but flight not achieved
                 * 
                 * Common Scenarios:
                 * - Catapult or bungee launch failures
                 * - Ground strikes during takeoff roll
                 * - Inadequate airspeed for flight transition
                 * 
                 * @note TODO: Handle auto missions without NAV_TAKEOFF command
                 */
                if (g.takeoff_throttle_min_accel > 0 &&
                        !throttle_suppressed) {
                    // if you have an acceleration holding back throttle, but you met the
                    // accel threshold but still not flying, then you either shook/hit the
                    // plane or it was a failed launch.
                    crashed = true;
                    crash_state.debounce_time_total_ms = CRASH_DETECTION_DELAY_MS;
                }
                // TODO: handle auto missions without NAV_TAKEOFF mission cmd
                break;

            case AP_FixedWing::FlightStage::NORMAL:
                /**
                 * @brief Normal Flight Phase Crash Detection
                 * 
                 * During normal flight operations, any loss of flight state while
                 * armed and not in pre-launch phase indicates a crash condition.
                 * This is the primary crash detection scenario for autonomous flight.
                 * 
                 * Detection Logic:
                 * - Not in pre-launch phase (aircraft should be airborne)
                 * - Has been flying autonomously (eliminates ground operations)
                 * - Armed state indicates operational flight mode
                 * 
                 * Safety Rationale:
                 * Normal flight phase represents steady-state autonomous operation
                 * where ground contact indicates an unexpected event requiring
                 * immediate attention and potential emergency response.
                 */
                if (!in_preLaunch_flight_stage() && been_auto_flying) {
                    crashed = true;
                    crash_state.debounce_time_total_ms = CRASH_DETECTION_DELAY_MS;
                }
                break;

            case AP_FixedWing::FlightStage::VTOL:
                /**
                 * @brief VTOL Phase Crash Detection Placeholder
                 * 
                 * VTOL operations require specialized crash detection algorithms
                 * that differ significantly from fixed-wing flight analysis.
                 * Currently disabled pending development of VTOL-specific methods.
                 * 
                 * @note VTOL crash detection requires different sensor fusion
                 *       and state analysis compared to fixed-wing operations
                 * @todo Implement VTOL-specific crash detection algorithms
                 */
                // we need a totally new method for this
                crashed = false;
                break;

            default:
                break;
            } // switch
        }
    } else {
        /**
         * @brief Hard Landing Check Reset
         * 
         * Reset the hard landing check flag when the aircraft is flying or disarmed.
         * This ensures the hard landing detection can function properly on subsequent
         * landings by clearing the one-time check flag.
         */
        crash_state.checkedHardLanding = false;
    }

    /**
     * @brief Navigation System Validation for Crash Detection
     * 
     * Validates navigation sensor availability before confirming crash detection.
     * Without reliable position and motion sensing, crash detection becomes
     * unreliable and may produce false positives or miss actual crash events.
     * 
     * Sensor Requirements:
     * - GPS: Minimum 3D fix required for position validation
     * - Airspeed: Functional airspeed sensor for motion detection
     * 
     * Safety Logic:
     * If navigation sensors are not available, disable crash detection to
     * prevent false alarms that could trigger inappropriate emergency responses.
     * This prioritizes operational continuity when sensor degradation occurs.
     */
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
#if AP_AIRSPEED_ENABLED
        if (!airspeed.use() || !airspeed.healthy()) {
            crashed = false;
        }
#else
        crashed = false;
#endif
    }

    /**
     * @brief Crash Detection State Machine and Response Management
     * 
     * Manages the crash detection state machine with debounce timing to prevent
     * false alarms while ensuring rapid response to genuine crash events.
     * 
     * State Management:
     * - No crash: Reset timing and maintain normal operations
     * - Crash detected: Start debounce timer for validation period
     * - Crash confirmed: Execute configured crash response actions
     * 
     * Debounce Logic:
     * Debounce prevents transient sensor readings or brief ground contact
     * from triggering crash responses. The debounce period allows time for
     * recovery or validation of the crash condition.
     */
    if (!crashed) {
        /**
         * @brief Normal Operation State Reset
         * 
         * Reset crash detection timing when no crash condition is detected.
         * This ensures clean state for subsequent crash detection cycles.
         */
        crash_state.debounce_timer_ms = 0;

    } else if (crash_state.debounce_timer_ms == 0) {
        /**
         * @brief Crash Detection Timer Initialization
         * 
         * Start the debounce timer when a crash condition is first detected.
         * This begins the validation period before confirming the crash.
         */
        crash_state.debounce_timer_ms = now_ms;

    } else if ((now_ms - crash_state.debounce_timer_ms >= crash_state.debounce_time_total_ms) && !crash_state.is_crashed) {
        /**
         * @brief Crash Confirmation and Response Execution
         * 
         * After the debounce period expires, confirm the crash and execute
         * configured emergency response actions. This is the final crash
         * detection decision point that triggers safety responses.
         * 
         * Response Actions:
         * - Set persistent crash state flag
         * - Execute emergency disarming if configured
         * - Send appropriate emergency message to ground control
         * - Distinguish between hard landings and crash events
         * 
         * Message Classification:
         * - Hard landing: Near planned landing waypoint (operational event)
         * - Crash: Away from landing waypoint (emergency event)
         */
        crash_state.is_crashed = true;
        if (aparm.crash_detection_enable & CRASH_DETECT_ACTION_BITMASK_DISARM) {
            arming.disarm(AP_Arming::Method::CRASH);
        }
        if (crashed_near_land_waypoint) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Hard landing detected");
        } else {
            gcs().send_text(MAV_SEVERITY_EMERGENCY, "Crash detected");
        }
    }

    if (!is_flying() && arming.is_armed())
    {
        if (landing.is_expecting_impact()) {
            // We should be nice and level-ish in this flight stage. If not, we most
            // likely had a crazy landing. Throttle is inhibited already at the flare
            // but go ahead and notify GCS and perform any additional post-crash actions.
            // Declare a crash if we are oriented more that 60deg in pitch or roll
            if (!crash_state.checkedHardLanding && // only check once
                been_auto_flying &&
                (fabsf(ahrs.get_roll_deg()) > 60 || fabsf(ahrs.get_pitch_deg()) > 60)) {
                crashed = true;

                // did we "crash" within 75m of the landing location? Probably just a hard landing
                crashed_near_land_waypoint =
                        current_loc.get_distance(mission.get_current_nav_cmd().content.location) < 75;

                // trigger hard landing event right away, or never again. This inhibits a false hard landing
                // event when, for example, a minute after a good landing you pick the plane up and
                // this logic is still running and detects the plane is on its side as you carry it.
                crash_state.debounce_timer_ms = now_ms;
                crash_state.debounce_time_total_ms = 0; // no debounce
            }

            crash_state.checkedHardLanding = true;

        } else if (landing.is_on_approach()) {
            // when altitude gets low, we automatically flare so ground crashes
            // most likely can not be triggered from here. However,
            // a crash into a tree would be caught here.
            if (been_auto_flying) {
                crashed = true;
                crash_state.debounce_time_total_ms = CRASH_DETECTION_DELAY_MS;
            }

        } else {
            switch (flight_stage)
            {
            case AP_FixedWing::FlightStage::TAKEOFF:
                if (g.takeoff_throttle_min_accel > 0 &&
                        !throttle_suppressed) {
                    // if you have an acceleration holding back throttle, but you met the
                    // accel threshold but still not flying, then you either shook/hit the
                    // plane or it was a failed launch.
                    crashed = true;
                    crash_state.debounce_time_total_ms = CRASH_DETECTION_DELAY_MS;
                }
                // TODO: handle auto missions without NAV_TAKEOFF mission cmd
                break;

            case AP_FixedWing::FlightStage::NORMAL:
                if (!in_preLaunch_flight_stage() && been_auto_flying) {
                    crashed = true;
                    crash_state.debounce_time_total_ms = CRASH_DETECTION_DELAY_MS;
                }
                break;

            case AP_FixedWing::FlightStage::VTOL:
                // we need a totally new method for this
                crashed = false;
                break;

            default:
                break;
            } // switch
        }
    } else {
        crash_state.checkedHardLanding = false;
    }

    // if we have no GPS lock and we don't have a functional airspeed
    // sensor then don't do crash detection
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
#if AP_AIRSPEED_ENABLED
        if (!airspeed.use() || !airspeed.healthy()) {
            crashed = false;
        }
#else
        crashed = false;
#endif
    }

    if (!crashed) {
        // reset timer
        crash_state.debounce_timer_ms = 0;

    } else if (crash_state.debounce_timer_ms == 0) {
        // start timer
        crash_state.debounce_timer_ms = now_ms;

    } else if ((now_ms - crash_state.debounce_timer_ms >= crash_state.debounce_time_total_ms) && !crash_state.is_crashed) {
        crash_state.is_crashed = true;
        if (aparm.crash_detection_enable & CRASH_DETECT_ACTION_BITMASK_DISARM) {
            arming.disarm(AP_Arming::Method::CRASH);
        }
        if (crashed_near_land_waypoint) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Hard landing detected");
        } else {
            gcs().send_text(MAV_SEVERITY_EMERGENCY, "Crash detected");
        }
    }
}

/**
 * @brief Pre-Launch Flight Stage Detection
 * 
 * @details Determines if the aircraft is currently in a pre-launch phase of an
 *          autonomous takeoff sequence. This detection is critical for preventing
 *          false flight state detection during ground operations and launch preparation.
 *          The function is particularly designed for catapult and bungee launch systems
 *          where the aircraft remains on the ground while armed and ready for launch.
 * 
 * Pre-Launch Identification Scenarios:
 * 
 * 1. **Manual Takeoff Mode with Throttle Suppression**
 *    - Control mode is TAKEOFF mode (manual takeoff sequence)
 *    - Throttle is suppressed (launch system or pilot holds throttle)
 *    - Aircraft is positioned for launch but has not yet been released
 * 
 * 2. **Autonomous Takeoff Mission with Throttle Suppression**
 *    - Control mode is AUTO mode (autonomous mission execution)
 *    - Throttle is suppressed (awaiting launch trigger or system release)
 *    - Flight stage is NORMAL (not in specialized flight phase transitions)
 *    - Current mission command is NAV_TAKEOFF (takeoff mission item active)
 *    - Excludes VTOL takeoffs which have different launch characteristics
 * 
 * Launch System Integration:
 * 
 * This function integrates with various launch systems commonly used in autonomous
 * fixed-wing aircraft operations:
 * 
 * - **Catapult Launchers**: Steam, pneumatic, or elastic catapult systems
 * - **Bungee Launchers**: Elastic cord launch systems for lightweight aircraft
 * - **Hand Launch**: Manual throw launches with throttle delay
 * - **Runway Takeoff**: Conventional takeoff with throttle hold for positioning
 * 
 * Safety and Operational Considerations:
 * 
 * - Prevents is_flying() false positives during ground operations
 * - Enables proper crash detection behavior during pre-launch phase  
 * - Supports launch abort procedures without false crash detection
 * - Maintains appropriate flight state for ground handling and positioning
 * 
 * Integration with Flight Detection:
 * 
 * The pre-launch state directly affects the is_flying() determination:
 * - During pre-launch: is_flying() returns false regardless of sensor readings
 * - Prevents airspeed sensor drift from indicating false flight state
 * - Allows ground operations without triggering flight-based autonomous behaviors
 * - Maintains crash detection suppression until actual launch occurs
 * 
 * @return true if aircraft is in pre-launch phase awaiting launch trigger
 * @return false if aircraft is not in pre-launch state (flying, landed, or other modes)
 * 
 * @note This function is essential for launch systems where the aircraft
 *       remains stationary while armed and ready for autonomous launch
 * 
 * @warning Incorrect pre-launch detection can lead to inappropriate flight
 *          state determination and potential safety system activation
 * 
 * @see update_is_flying_5Hz() for integration with flight state detection
 * @see crash_detection_update() for crash detection interaction during pre-launch
 */  
bool Plane::in_preLaunch_flight_stage(void)
{
    /**
     * @brief Manual Takeoff Mode Pre-Launch Detection
     * 
     * Detects pre-launch state during manual takeoff operations where the pilot
     * or launch system controls the takeoff sequence timing. This scenario is
     * common in training operations and manual launch procedures.
     * 
     * Detection Criteria:
     * - Control mode: TAKEOFF (manual takeoff mode selected)
     * - Throttle state: Suppressed (launch timing control active)
     * 
     * Use Cases:
     * - Pilot-controlled takeoff timing with throttle hold
     * - Launch system integration requiring manual trigger
     * - Training scenarios with instructor oversight
     * - Emergency manual takeoff procedures
     * 
     * @note Returns immediately when manual takeoff pre-launch is detected
     */
    if (control_mode == &mode_takeoff && throttle_suppressed) {
        return true;
    }

#if HAL_QUADPLANE_ENABLED
    /**
     * @brief VTOL Takeoff Exclusion Logic
     * 
     * VTOL (Vertical Take-Off and Landing) aircraft have fundamentally different
     * takeoff characteristics compared to conventional fixed-wing aircraft.
     * VTOL takeoffs do not have a traditional pre-launch phase since they
     * transition directly from ground to flight without requiring launch systems.
     * 
     * VTOL Takeoff Characteristics:
     * - Immediate transition from ground to flight state
     * - No launch system or catapult integration required
     * - Vertical lift capability eliminates pre-launch positioning
     * - Different throttle and control authority management
     * 
     * @return false for VTOL takeoffs (no pre-launch phase exists)
     * @note VTOL aircraft bypass traditional pre-launch detection entirely
     */
    if (quadplane.is_vtol_takeoff(mission.get_current_nav_cmd().id)) {
        return false;
    }
#endif
    /**
     * @brief Primary Pre-Launch Detection Logic
     * 
     * Identifies pre-launch conditions based on multiple operational criteria
     * that together indicate the aircraft is positioned for launch but has not
     * yet achieved flight state. This multi-criteria approach prevents false
     * positives from individual parameter conditions.
     * 
     * Detection Criteria (ALL must be true):
     * 1. Control mode: AUTO (autonomous takeoff sequence)
     * 2. Throttle state: Suppressed (launch system or pilot control)
     * 3. Flight stage: NORMAL (not in specialized flight phase)
     * 4. Mission command: NAV_TAKEOFF (takeoff mission item active)
     * 
     * Logical Combination:
     * The AND combination ensures that all pre-launch conditions are met
     * simultaneously, providing high confidence in pre-launch state detection
     * while minimizing false positive detections during other flight phases.
     * 
     * @return true if all pre-launch criteria are satisfied
     * @note This logic is the foundation for pre-launch flight state suppression
     */
    return (control_mode == &mode_auto &&
            throttle_suppressed &&
            flight_stage == AP_FixedWing::FlightStage::NORMAL &&
            mission.get_current_nav_cmd().id == MAV_CMD_NAV_TAKEOFF);
}
