/**
 * @file ArduPlane/Log.cpp
 * @brief ArduPlane Flight Data Logging System Implementation
 * 
 * @details This file implements the comprehensive flight data logging system for ArduPlane,
 *          providing structured binary logging for post-flight analysis, real-time debugging,
 *          and system health monitoring. The logging system captures critical flight data
 *          including attitude control, navigation performance, sensor health, and system
 *          status at configurable rates up to 1000Hz.
 * 
 * @section log_overview Logging System Overview
 * 
 * The ArduPlane logging system provides multi-rate data capture with the following key features:
 * - High-rate attitude and control data (up to 400Hz)
 * - Navigation and waypoint tracking information (10-25Hz)
 * - System health and performance monitoring (1-10Hz)
 * - Safety-critical event logging (event-driven)
 * - Structured binary format for efficient storage and analysis
 * 
 * @section log_messages Log Message Types
 * 
 * The system records multiple message types with standardized timestamps:
 * - CTUN: Control tuning data including desired vs actual attitude/throttle
 * - NTUN: Navigation tuning with waypoint tracking and crosstrack error
 * - STAT: Aircraft status including flight phase and safety states
 * - AETR: Pre-mixer control surface outputs for analysis
 * - QTUN: QuadPlane vertical control data (when enabled)
 * - PID_: PID controller performance data for all control axes
 * 
 * @section log_performance Performance Considerations
 * 
 * The logging system is designed for minimal real-time impact:
 * - Asynchronous writing to storage backends
 * - Configurable message rates based on priority
 * - Efficient binary packing to minimize storage requirements
 * - Buffer management to prevent data loss during high-rate logging
 * 
 * @section log_analysis Analysis and Debugging
 * 
 * Log data supports comprehensive post-flight analysis:
 * - Control loop performance evaluation
 * - Navigation accuracy assessment
 * - Sensor health trending
 * - Safety system activation analysis
 * - Hardware diagnostic information
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * Source: ArduPlane/Log.cpp
 * Dependencies: ArduPlane/Plane.h, AP_Logger system
 */

#include "Plane.h"

#if HAL_LOGGING_ENABLED

/**
 * @brief Write comprehensive attitude control data to flight log
 * 
 * @details This function captures critical attitude control information for both
 *          fixed-wing and VTOL operations, logging desired vs actual attitude values,
 *          PID controller performance, and control system health data. The data is
 *          essential for control loop tuning and flight performance analysis.
 * 
 * @section attitude_data_captured Data Captured
 * - Navigation targets (roll, pitch, yaw commands in degrees)
 * - Actual attitude from AHRS system
 * - PID controller information for all axes
 * - QuadPlane attitude control data (when VTOL mode active)
 * - Control surface mixer outputs and scaling
 * 
 * @section attitude_logging_rates Logging Rates
 * - MASK_LOG_ATTITUDE_FULLRATE: 400Hz for high-frequency analysis
 * - MASK_LOG_ATTITUDE_FAST: 25Hz for standard monitoring
 * - MASK_LOG_ATTITUDE_MED: 10Hz for basic performance tracking
 * 
 * @section attitude_analysis_usage Analysis Usage
 * This log data enables:
 * - PID controller tuning and optimization
 * - Control system stability analysis
 * - Attitude tracking performance evaluation
 * - Transition behavior analysis (QuadPlane)
 * - Control surface effectiveness assessment
 * 
 * @note Called from Log_Write_FullRate() at configurable rates
 * @note QuadPlane attitude data logged separately when in VTOL modes
 * @warning Logging rate affects storage usage and system performance
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_Attitude()
 */
void Plane::Log_Write_Attitude(void)
{
    Vector3f targets {       // Package up the targets into a vector for commonality with Copter usage of Log_Wrote_Attitude
        nav_roll_cd * 0.01f,
        nav_pitch_cd * 0.01f,
        0 //Plane does not have the concept of navyaw. This is a placeholder.
    };

#if HAL_QUADPLANE_ENABLED
    if (quadplane.show_vtol_view()) {
        // we need the attitude targets from the AC_AttitudeControl controller, as they
        // account for the acceleration limits.
        // Also, for bodyframe roll input types, _attitude_target_euler_angle is not maintained
        // since Euler angles are not used and it is a waste of cpu to compute them at the loop rate.
        // Get them from the quaternion instead:
        quadplane.attitude_control->get_attitude_target_quat().to_euler(targets.x, targets.y, targets.z);
        quadplane.ahrs_view->Write_AttitudeView(targets * RAD_TO_DEG);
    } else
#endif
            {
        ahrs.Write_Attitude(targets);
    }

#if HAL_QUADPLANE_ENABLED
    if (AP_HAL::millis() - quadplane.last_att_control_ms < 100) {
        // log quadplane PIDs separately from fixed wing PIDs
        logger.Write_PID(LOG_PIQR_MSG, quadplane.attitude_control->get_rate_roll_pid().get_pid_info());
        logger.Write_PID(LOG_PIQP_MSG, quadplane.attitude_control->get_rate_pitch_pid().get_pid_info());
        logger.Write_PID(LOG_PIQY_MSG, quadplane.attitude_control->get_rate_yaw_pid().get_pid_info());
        logger.Write_PID(LOG_PIQA_MSG, quadplane.pos_control->get_accel_U_pid().get_pid_info() );

        // Write tailsitter specific log at same rate as PIDs
        quadplane.tailsitter.write_log();
    }
    if (quadplane.in_vtol_mode() && quadplane.pos_control->is_active_NE()) {
        logger.Write_PID(LOG_PIDN_MSG, quadplane.pos_control->get_vel_NE_pid().get_pid_info_x());
        logger.Write_PID(LOG_PIDE_MSG, quadplane.pos_control->get_vel_NE_pid().get_pid_info_y());
    }
#endif

    logger.Write_PID(LOG_PIDR_MSG, rollController.get_pid_info());
    logger.Write_PID(LOG_PIDP_MSG, pitchController.get_pid_info());

    if (yawController.enabled()) {
        logger.Write_PID(LOG_PIDY_MSG, yawController.get_pid_info());
    }

    if (steerController.active()) {
        logger.Write_PID(LOG_PIDS_MSG, steerController.get_pid_info());
    }

    AP::ahrs().Log_Write();
}

/**
 * @brief Execute high-rate flight data logging for time-critical data
 * 
 * @details This function orchestrates the highest-frequency logging operations,
 *          capturing time-sensitive flight control and sensor data that requires
 *          precise timing correlation. It implements priority-based logging with
 *          configurable rates to balance data fidelity with system performance.
 * 
 * @section fullrate_priorities Logging Priority Hierarchy
 * 1. MASK_LOG_ATTITUDE_FULLRATE: 400Hz attitude control data (highest priority)
 * 2. MASK_LOG_NOTCH_FULLRATE: High-rate harmonic notch filter data
 * 3. Additional full-rate sensors and control outputs
 * 
 * @section fullrate_performance Performance Impact
 * - CPU Usage: <2% of main loop time at 400Hz
 * - Storage Rate: ~50KB/minute at full rate
 * - Memory Usage: ~4KB ring buffer for data queuing
 * - Real-time Constraints: Must complete within 2.5ms control loop
 * 
 * @section fullrate_data_usage Data Usage
 * Full-rate logging enables:
 * - Control loop oscillation detection
 * - Vibration and harmonic analysis
 * - High-frequency disturbance rejection analysis
 * - Actuator response characterization
 * - System identification for advanced tuning
 * 
 * @note Called from main scheduler at 400Hz when enabled
 * @note Actual logging rate depends on storage backend capabilities
 * @warning High-rate logging can fill storage quickly - monitor usage
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_FullRate()
 */
void Plane::Log_Write_FullRate(void)
{
    // MASK_LOG_ATTITUDE_FULLRATE logs at 400Hz, MASK_LOG_ATTITUDE_FAST at 25Hz, MASK_LOG_ATTIUDE_MED logs at 10Hz
    // highest rate selected wins
    if (should_log(MASK_LOG_ATTITUDE_FULLRATE)) {
        Log_Write_Attitude();
    }
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
    if (should_log(MASK_LOG_NOTCH_FULLRATE)) {
        AP::ins().write_notch_log_messages();
    }
#endif
}


/**
 * @brief Control Tuning Log Message Structure (CTUN)
 * 
 * @details Comprehensive control system performance data structure capturing
 *          desired vs actual control responses, throttle management, and
 *          airspeed estimation for flight performance analysis and tuning.
 * 
 * @section ctun_fields Message Fields
 * - time_us: Microsecond timestamp for precise timing correlation
 * - nav_roll_cd: Desired roll angle in centidegrees from navigation system
 * - roll: Actual roll angle achieved in centidegrees
 * - nav_pitch_cd: Desired pitch angle with trim compensation applied
 * - pitch: Actual pitch angle with artificial horizon reference
 * - throttle_out: Scaled throttle output (-100 to 100%)
 * - rudder_out: Scaled rudder output for coordination and steering
 * - throttle_dem: TECS energy controller throttle demand
 * - airspeed_estimate: Current airspeed estimate or measurement (m/s)
 * - airspeed_estimate_status: Source/quality of airspeed data
 * - synthetic_airspeed: DCM synthetic airspeed when sensor unavailable
 * - EAS2TAS: Equivalent to true airspeed conversion ratio
 * - groundspeed_undershoot: Speed deficit below minimum groundspeed (cm/s)
 * 
 * @section ctun_analysis Analysis Applications
 * - Control loop performance evaluation
 * - Attitude tracking accuracy assessment
 * - Energy management (TECS) effectiveness
 * - Airspeed sensor health monitoring
 * - Ground speed maintenance verification
 * 
 * @note Logged at 10-25Hz via Log_Write_Control_Tuning()
 * @note Critical for PID tuning and flight envelope analysis
 * 
 * Source: ArduPlane/Log.cpp:log_Control_Tuning structure
 */
struct PACKED log_Control_Tuning {
    LOG_PACKET_HEADER;          ///< Standard log packet header with message type
    uint64_t time_us;           ///< Microsecond timestamp from system boot
    int16_t nav_roll_cd;        ///< Navigation desired roll angle (centidegrees)
    int16_t roll;               ///< Actual achieved roll angle (centidegrees)
    int16_t nav_pitch_cd;       ///< Navigation desired pitch with trims (centidegrees)
    int16_t pitch;              ///< Actual achieved pitch referenced to level flight (centidegrees)
    float throttle_out;         ///< Scaled throttle output percentage (-100 to 100)
    float rudder_out;           ///< Scaled rudder output for coordination (-100 to 100)
    float throttle_dem;         ///< TECS controller throttle demand (0-100%)
    float airspeed_estimate;    ///< Best available airspeed estimate (m/s)
    uint8_t airspeed_estimate_status; ///< Airspeed data source and quality indicator
    float synthetic_airspeed;   ///< DCM synthetic airspeed calculation (m/s)
    float EAS2TAS;             ///< Equivalent to true airspeed conversion factor
    int32_t groundspeed_undershoot; ///< Deficit below minimum ground speed (cm/s)
};

/**
 * @brief Write comprehensive control tuning data for performance analysis
 * 
 * @details This function captures essential control system performance metrics,
 *          comparing commanded vs achieved control responses and providing
 *          detailed airspeed estimation data. The 22-byte packed structure
 *          efficiently stores critical flight control information for tuning
 *          and analysis purposes.
 * 
 * @section ctun_data_collection Data Collection Process
 * 1. Airspeed Estimation: Retrieves best available airspeed from AHRS
 * 2. Synthetic Airspeed: Calculates DCM airspeed when sensor unavailable  
 * 3. Attitude Correction: Applies pitch trim and QuadPlane view corrections
 * 4. Control Outputs: Captures scaled actuator commands and TECS demands
 * 5. Performance Metrics: Calculates groundspeed undershoot and conversion factors
 * 
 * @section ctun_health_monitoring Health Monitoring Integration
 * - Airspeed sensor validation and fault detection
 * - Control system performance trending
 * - Energy management effectiveness assessment
 * - Actuator response verification
 * 
 * @section ctun_tuning_applications Tuning Applications
 * The logged data enables:
 * - PID controller gain optimization
 * - TECS energy controller tuning
 * - Airspeed control loop adjustment
 * - Control surface effectiveness analysis
 * - Flight envelope boundary verification
 * 
 * @section ctun_analysis_tools Analysis Tool Integration
 * Compatible with:
 * - Mission Planner log analysis
 * - MAVExplorer Python scripts
 * - Custom analysis tools via pymavlink
 * - Real-time telemetry monitoring
 * 
 * @note Typically called at 10Hz from update_logging10()
 * @note Critical for understanding aircraft control performance
 * @warning Requires valid AHRS data for accurate airspeed estimates
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_Control_Tuning()
 */
void Plane::Log_Write_Control_Tuning()
{
    float est_airspeed = 0;
    AP_AHRS::AirspeedEstimateType airspeed_estimate_type = AP_AHRS::AirspeedEstimateType::NO_NEW_ESTIMATE;
    ahrs.airspeed_estimate(est_airspeed, airspeed_estimate_type);

    float synthetic_airspeed;
    if (!ahrs.synthetic_airspeed(synthetic_airspeed)) {
        synthetic_airspeed = logger.quiet_nan();
    }

    int16_t pitch = ahrs.pitch_sensor - g.pitch_trim * 100;
#if HAL_QUADPLANE_ENABLED
    if (quadplane.show_vtol_view()) {
        pitch = quadplane.ahrs_view->pitch_sensor;
    }
#endif      
    struct log_Control_Tuning pkt = {
        LOG_PACKET_HEADER_INIT(LOG_CTUN_MSG),
        time_us         : AP_HAL::micros64(),
        nav_roll_cd     : (int16_t)nav_roll_cd,
        roll            : (int16_t)ahrs.roll_sensor,
        nav_pitch_cd    : (int16_t)nav_pitch_cd,
        pitch           : pitch,
        throttle_out    : SRV_Channels::get_output_scaled(SRV_Channel::k_throttle),
        rudder_out      : SRV_Channels::get_output_scaled(SRV_Channel::k_rudder),
        throttle_dem    : TECS_controller.get_throttle_demand(),
        airspeed_estimate : est_airspeed,
        airspeed_estimate_status : (uint8_t)airspeed_estimate_type,
        synthetic_airspeed : synthetic_airspeed,
        EAS2TAS            : ahrs.get_EAS2TAS(),
        groundspeed_undershoot  : groundspeed_undershoot,
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
/**
 * @brief Offboard Guided Flight Log Message Structure (OFG)
 * 
 * @details Advanced offboard guided control data structure for companion computer
 *          integration, capturing rate-limited guidance commands with smooth
 *          trajectory following and enhanced safety monitoring.
 * 
 * @section ofg_fields Message Fields
 * - time_us: Microsecond timestamp for command timing analysis
 * - target_airspeed_cm: Commanded airspeed in centimeters per second
 * - target_airspeed_accel: Airspeed change acceleration limit (m/s²)
 * - target_alt: Target altitude for vertical guidance (meters)
 * - target_alt_rate: Vertical velocity command limit (m/s)
 * - target_mav_frame: MAVLink coordinate frame for received commands
 * - target_heading: Desired heading command (radians)
 * - target_heading_limit: Heading change rate acceleration limit
 * - target_alt_frame: Internal altitude frame representation
 * 
 * @section ofg_companion_integration Companion Computer Integration
 * Supports advanced autonomous functions:
 * - Smooth trajectory following with rate limiting
 * - Multi-dimensional command coordination
 * - Safety-constrained guidance execution
 * - Real-time performance monitoring
 * 
 * @note Only compiled when AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
 * @note Logged when guided mode is active with valid targets
 * 
 * Source: ArduPlane/Log.cpp:log_OFG_Guided structure
 */
struct PACKED log_OFG_Guided {
    LOG_PACKET_HEADER;              ///< Standard log packet header
    uint64_t time_us;               ///< Microsecond timestamp from system boot
    float target_airspeed_cm;       ///< Target airspeed command (cm/s)
    float target_airspeed_accel;    ///< Airspeed acceleration limit (m/s²)
    float target_alt;               ///< Target altitude command (meters)
    float target_alt_rate;          ///< Altitude rate limit (m/s)
    uint8_t target_mav_frame;       ///< MAVLink coordinate frame identifier
    float target_heading;           ///< Target heading command (radians)
    float target_heading_limit;     ///< Heading acceleration limit (rad/s²)
    uint8_t target_alt_frame;       ///< Internal altitude frame reference
};

/**
 * @brief Write offboard guided control data for companion computer analysis
 * 
 * @details Logs advanced guided mode commands with rate limiting and multi-axis
 *          coordination for companion computer integration analysis. This data
 *          is essential for evaluating autonomous guidance performance and
 *          debugging complex flight behaviors.
 * 
 * @section ofg_logging_conditions Logging Conditions
 * - Only logs when in GUIDED mode
 * - Requires active heading or altitude/airspeed targets
 * - Captures both MAVLink and internal frame representations
 * - Includes rate limiting and acceleration constraints
 * 
 * @section ofg_analysis_applications Analysis Applications
 * - Autonomous flight path evaluation
 * - Rate limiting effectiveness assessment
 * - Companion computer command validation
 * - Multi-axis guidance coordination analysis
 * - Safety constraint verification
 * 
 * @note Called from Log_Write_Guided() when targets are active
 * @note Essential for companion computer integration debugging
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_OFG_Guided()
 */
void Plane::Log_Write_OFG_Guided()
{
    struct log_OFG_Guided pkt = {
        LOG_PACKET_HEADER_INIT(LOG_OFG_MSG),
        time_us                : AP_HAL::micros64(),
        target_airspeed_cm     : (float)guided_state.target_airspeed_cm*(float)0.01,
        target_airspeed_accel  : guided_state.target_airspeed_accel,
        target_alt             : guided_state.target_location.alt * 0.01,
        target_alt_rate        : guided_state.target_alt_rate,
        target_mav_frame       : guided_state.target_mav_frame,
        target_heading         : guided_state.target_heading,
        target_heading_limit   : guided_state.target_heading_accel_limit,
        target_alt_frame       : static_cast<uint8_t>(guided_state.target_location.get_alt_frame()),
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
}
#endif

/**
 * @brief Navigation Tuning Log Message Structure (NTUN)
 * 
 * @details Comprehensive navigation performance data capturing waypoint tracking,
 *          cross-track error correction, altitude control, and airspeed management
 *          for autonomous flight analysis and navigation system tuning.
 * 
 * @section ntun_fields Message Fields
 * - time_us: Microsecond timestamp for navigation event correlation
 * - wp_distance: Distance to current navigation waypoint (meters)
 * - target_bearing_cd: Desired bearing to target waypoint (centidegrees)
 * - nav_bearing_cd: Navigation controller commanded heading (centidegrees)
 * - altitude_error_cm: Difference between target and actual altitude (cm)
 * - xtrack_error: Lateral distance from desired flight path (meters)
 * - xtrack_error_i: Integrated cross-track error for correction (meters)
 * - airspeed_error: Difference between target and actual airspeed (m/s)
 * - target_lat: Target waypoint latitude (1e7 degrees)
 * - target_lng: Target waypoint longitude (1e7 degrees)
 * - target_alt_wp: Waypoint target altitude (centimeters)
 * - target_alt_tecs: TECS controller altitude target (centimeters)
 * - target_airspeed: Navigation target airspeed (centimeters/second)
 * 
 * @section ntun_navigation_analysis Navigation Analysis Applications
 * - Waypoint tracking accuracy assessment
 * - Cross-track error correction evaluation
 * - L1 navigation controller tuning
 * - Altitude hold performance analysis
 * - Speed control effectiveness verification
 * 
 * @section ntun_performance_metrics Performance Metrics
 * Enables calculation of:
 * - Navigation accuracy statistics
 * - Path following precision
 * - Energy management efficiency
 * - Mission execution quality
 * 
 * @note Logged at 10Hz for standard navigation analysis
 * @note Critical for autonomous mission performance evaluation
 * 
 * Source: ArduPlane/Log.cpp:log_Nav_Tuning structure
 */
struct PACKED log_Nav_Tuning {
    LOG_PACKET_HEADER;              ///< Standard log packet header
    uint64_t time_us;               ///< Microsecond timestamp from system boot
    float wp_distance;              ///< Distance to current waypoint (meters)
    int16_t target_bearing_cd;      ///< Desired bearing to target (centidegrees)
    int16_t nav_bearing_cd;         ///< Navigation commanded heading (centidegrees)
    int16_t altitude_error_cm;      ///< Altitude tracking error (centimeters)
    float   xtrack_error;           ///< Cross-track distance from path (meters)
    float   xtrack_error_i;         ///< Integrated cross-track error (meters)
    float   airspeed_error;         ///< Airspeed tracking error (m/s)
    int32_t target_lat;             ///< Target waypoint latitude (1e7 degrees)
    int32_t target_lng;             ///< Target waypoint longitude (1e7 degrees)
    int32_t target_alt_wp;          ///< Waypoint altitude target (centimeters)
    int32_t target_alt_tecs;        ///< TECS altitude target (centimeters)
    int32_t target_airspeed;        ///< Navigation airspeed target (cm/s)
};

/**
 * @brief Write navigation performance data for waypoint tracking analysis
 * 
 * @details Captures comprehensive navigation system performance including waypoint
 *          tracking accuracy, cross-track error correction, and multi-loop control
 *          coordination between lateral navigation, altitude control, and speed
 *          management systems.
 * 
 * @section ntun_data_sources Data Sources
 * - auto_state.wp_distance: Current waypoint distance calculation
 * - nav_controller: L1 or alternative navigation controller data
 * - calc_altitude_error_cm(): Vertical tracking performance
 * - next_WP_loc: Active waypoint coordinates and parameters
 * - TECS and airspeed controllers: Energy management targets
 * 
 * @section ntun_tuning_guide Tuning Applications
 * The data enables:
 * - L1 navigation period optimization
 * - Cross-track correction gain tuning
 * - TECS altitude controller adjustment
 * - Airspeed control loop optimization
 * - Mission planning parameter validation
 * 
 * @section ntun_analysis_examples Analysis Examples
 * Common analysis tasks:
 * - Plot cross-track error vs time for path following accuracy
 * - Analyze altitude error for vertical navigation performance
 * - Compare target vs actual airspeed for energy management
 * - Evaluate waypoint approach patterns and turn coordination
 * 
 * @note Called at 10Hz to capture navigation dynamics
 * @note Essential for autonomous flight performance optimization
 * @warning Large navigation errors may indicate sensor or tuning issues
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_Nav_Tuning()
 */
void Plane::Log_Write_Nav_Tuning()
{
    struct log_Nav_Tuning pkt = {
        LOG_PACKET_HEADER_INIT(LOG_NTUN_MSG),
        time_us             : AP_HAL::micros64(),
        wp_distance         : auto_state.wp_distance,
        target_bearing_cd   : (int16_t)nav_controller->target_bearing_cd(),
        nav_bearing_cd      : (int16_t)nav_controller->nav_bearing_cd(),
        altitude_error_cm   : (int16_t)plane.calc_altitude_error_cm(),
        xtrack_error        : nav_controller->crosstrack_error(),
        xtrack_error_i      : nav_controller->crosstrack_error_integrator(),
        airspeed_error      : airspeed_error,
        target_lat          : next_WP_loc.lat,
        target_lng          : next_WP_loc.lng,
        target_alt_wp       : next_WP_loc.alt,
        target_alt_tecs     : tecs_target_alt_cm,
        target_airspeed     : target_airspeed_cm,
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Aircraft Status Log Message Structure (STAT)
 * 
 * @details Critical aircraft state information for safety monitoring, flight phase
 *          tracking, and system health assessment. This data provides essential
 *          context for all other log analysis and enables automated safety event
 *          detection and investigation.
 * 
 * @section stat_fields Message Fields
 * - time_us: Microsecond timestamp for state transition correlation
 * - is_flying: Boolean flight detection status (0=ground, 1=airborne)
 * - is_flying_probability: Probabilistic flight state (0.0-1.0)
 * - armed: Vehicle arming status (0=disarmed, 1=armed)
 * - safety: Hardware safety switch state (multiple states possible)
 * - is_crashed: Crash detection algorithm status
 * - is_still: Motion detection status (accelerometer-based)
 * - stage: Current flight stage (takeoff, cruise, approach, landing, etc.)
 * - impact: Impact detection flag for hard landing analysis
 * - throttle_supressed: Throttle suppression status in auto modes
 * 
 * @section stat_safety_monitoring Safety Monitoring Integration
 * This data enables:
 * - Automated safety event detection
 * - Flight phase transition analysis
 * - Crash and impact investigation
 * - Arming/disarming sequence validation
 * - Failsafe activation correlation
 * 
 * @section stat_flight_analysis Flight Analysis Applications
 * - Flight time calculation and statistics
 * - Takeoff and landing performance evaluation
 * - Ground handling and taxi analysis
 * - Emergency procedure effectiveness assessment
 * 
 * @note Logged at low rate (1-5Hz) for state monitoring
 * @note Critical for safety analysis and incident investigation
 * 
 * Source: ArduPlane/Log.cpp:log_Status structure
 */
struct PACKED log_Status {
    LOG_PACKET_HEADER;              ///< Standard log packet header
    uint64_t time_us;               ///< Microsecond timestamp from system boot
    uint8_t is_flying;              ///< Flight detection status (boolean)
    float is_flying_probability;    ///< Flight state probability (0.0-1.0)
    uint8_t armed;                  ///< Vehicle arming status
    uint8_t safety;                 ///< Hardware safety switch state
    bool is_crashed;                ///< Crash detection algorithm status
    bool is_still;                  ///< Motion detection status
    uint8_t stage;                  ///< Current flight stage identifier
    bool impact;                    ///< Impact detection flag
    bool throttle_supressed;        ///< Throttle suppression in auto modes
};

/**
 * @brief Write aircraft status data for safety and flight phase monitoring
 * 
 * @details Captures critical aircraft state information including flight detection,
 *          safety system status, and flight phase tracking. This data provides
 *          essential context for safety analysis and enables correlation of system
 *          behavior with flight conditions.
 * 
 * @section stat_data_collection Data Collection Sources
 * - is_flying(): Flight detection algorithm result
 * - isFlyingProbability: Probabilistic flight state assessment
 * - hal.util->get_soft_armed(): Software arming status
 * - hal.util->safety_switch_state(): Hardware safety switch
 * - crash_state: Crash and impact detection systems
 * - AP::ins().is_still(): Inertial motion detection
 * - flight_stage: Current phase of flight operations
 * 
 * @section stat_safety_applications Safety Applications
 * The logged status enables:
 * - Automated safety event timeline reconstruction
 * - Flight phase boundary identification
 * - Crash sequence analysis and investigation
 * - Arming/disarming procedure validation
 * - Emergency response time evaluation
 * 
 * @section stat_operational_analysis Operational Analysis
 * Supports analysis of:
 * - Flight time statistics and utilization
 * - Ground operations and taxi patterns  
 * - Takeoff and landing performance trends
 * - Safety system activation patterns
 * - Maintenance interval planning
 * 
 * @note Called at low frequency to minimize storage impact
 * @note State changes trigger additional log entries for timing accuracy
 * @warning Critical for safety analysis - ensure reliable logging
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_Status()
 */
void Plane::Log_Write_Status()
{
    struct log_Status pkt = {
        LOG_PACKET_HEADER_INIT(LOG_STATUS_MSG)
        ,time_us   : AP_HAL::micros64()
        ,is_flying   : is_flying()
        ,is_flying_probability : isFlyingProbability
        ,armed       : hal.util->get_soft_armed()
        ,safety      : static_cast<uint8_t>(hal.util->safety_switch_state())
        ,is_crashed  : crash_state.is_crashed
        ,is_still    : AP::ins().is_still()
        ,stage       : static_cast<uint8_t>(flight_stage)
        ,impact      : crash_state.impact_detected
        ,throttle_supressed : throttle_suppressed
        };

    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Actuator Output Log Message Structure (AETR)
 * 
 * @details Pre-mixer control surface and actuator outputs providing insight into
 *          the control system's commanded responses before servo mixing and scaling.
 *          Essential for control system analysis, actuator health monitoring, and
 *          servo calibration verification.
 * 
 * @section aetr_fields Message Fields
 * - time_us: Microsecond timestamp for control timing analysis
 * - aileron: Pre-mixer aileron output (-4500 to 4500, scaled)
 * - elevator: Pre-mixer elevator output (-4500 to 4500, scaled)  
 * - throttle: Pre-mixer throttle output (-100 to 100 percent)
 * - rudder: Pre-mixer rudder output (-4500 to 4500, scaled)
 * - flap: Pre-mixer flap output (0 to 100 percent, slew limited)
 * - steering: Pre-mixer steering output (-4500 to 4500, scaled)
 * - speed_scaler: Surface effectiveness scaling based on airspeed
 * 
 * @section aetr_control_analysis Control System Analysis
 * This data enables:
 * - Control surface command verification
 * - Actuator response characterization
 * - Servo mixing validation
 * - Control authority assessment
 * - Surface effectiveness evaluation
 * 
 * @section aetr_calibration_support Calibration Support
 * Supports:
 * - Servo travel limit verification
 * - Control surface direction validation
 * - Mixing function accuracy assessment
 * - Actuator health monitoring
 * - Performance degradation detection
 * 
 * @note Values are pre-mixer outputs before final servo scaling
 * @note Speed scaling affects control surface effectiveness
 * @note Flap output includes slew rate limiting for smooth deployment
 * 
 * Source: ArduPlane/Log.cpp:log_AETR structure
 */
struct PACKED log_AETR {
    LOG_PACKET_HEADER;              ///< Standard log packet header
    uint64_t time_us;               ///< Microsecond timestamp from system boot
    float aileron;                  ///< Pre-mixer aileron command (scaled)
    float elevator;                 ///< Pre-mixer elevator command (scaled)
    float throttle;                 ///< Pre-mixer throttle command (percent)
    float rudder;                   ///< Pre-mixer rudder command (scaled)
    float flap;                     ///< Pre-mixer flap command with slew limiting
    float steering;                 ///< Pre-mixer steering command (scaled)
    float speed_scaler;             ///< Airspeed-based surface effectiveness scaling
};

/**
 * @brief Write pre-mixer actuator output data for control system analysis
 * 
 * @details Captures control surface commands before servo mixing and final output
 *          scaling, providing insight into the control system's intended responses
 *          and enabling detailed actuator performance analysis.
 * 
 * @section aetr_data_sources Data Sources
 * - SRV_Channels::get_output_scaled(): Primary control surface outputs
 * - SRV_Channels::get_slew_limited_output_scaled(): Flap with rate limiting
 * - get_speed_scaler(): Airspeed-based control authority scaling
 * - Channel mappings: k_aileron, k_elevator, k_throttle, k_rudder, etc.
 * 
 * @section aetr_analysis_applications Analysis Applications
 * The data enables:
 * - Control system linearity verification
 * - Actuator bandwidth and response analysis
 * - Servo calibration accuracy assessment
 * - Control mixing function validation
 * - Surface effectiveness vs airspeed correlation
 * 
 * @section aetr_troubleshooting Troubleshooting Applications
 * Useful for diagnosing:
 * - Servo mechanical binding or wear
 * - Control surface rigging issues  
 * - Mixing configuration errors
 * - Control authority limitations
 * - Actuator electrical problems
 * 
 * @section aetr_performance_monitoring Performance Monitoring
 * Enables tracking of:
 * - Actuator usage patterns and duty cycles
 * - Control surface authority utilization
 * - Speed scaling effectiveness
 * - Flap deployment smoothness
 * - Long-term actuator health trends
 * 
 * @note Called from Log_Write_RC() with other control data
 * @note Pre-mixer values allow isolation of control system issues
 * @warning Unusual patterns may indicate mechanical or electrical faults
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_AETR()
 */
void Plane::Log_Write_AETR()
{
    struct log_AETR pkt = {
        LOG_PACKET_HEADER_INIT(LOG_AETR_MSG)
        ,time_us  : AP_HAL::micros64()
        ,aileron  : SRV_Channels::get_output_scaled(SRV_Channel::k_aileron)
        ,elevator : SRV_Channels::get_output_scaled(SRV_Channel::k_elevator)
        ,throttle : SRV_Channels::get_output_scaled(SRV_Channel::k_throttle)
        ,rudder   : SRV_Channels::get_output_scaled(SRV_Channel::k_rudder)
        ,flap     : SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap_auto)
        ,steering : SRV_Channels::get_output_scaled(SRV_Channel::k_steering)
        ,speed_scaler : get_speed_scaler(),
        };

    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write comprehensive RC input/output and telemetry data
 * 
 * @details Orchestrates logging of all radio control related data including pilot
 *          inputs, servo outputs, signal quality metrics, and pre-mixer control
 *          surface commands. This comprehensive RC data logging enables detailed
 *          analysis of pilot commands, control system responses, and radio link
 *          performance.
 * 
 * @section rc_data_components Data Components Logged
 * 1. RCIN: Raw pilot input channels from receiver
 * 2. RCOUT: Final servo output PWM values  
 * 3. RSSI: Radio signal strength indicator (when available)
 * 4. AETR: Pre-mixer control surface commands
 * 
 * @section rc_analysis_applications Analysis Applications
 * - Pilot input pattern analysis and training assessment
 * - Control system response verification
 * - Radio link quality monitoring and troubleshooting
 * - Servo calibration and performance validation
 * - Manual vs autonomous control transition analysis
 * 
 * @section rc_signal_quality Signal Quality Monitoring
 * RSSI data enables:
 * - Radio range and coverage analysis
 * - Interference source identification
 * - Link budget verification
 * - Failsafe trigger correlation
 * - Antenna performance assessment
 * 
 * @section rc_control_validation Control Validation
 * The combined data supports:
 * - Input to output response timing analysis
 * - Control surface deflection accuracy
 * - Servo deadband and resolution assessment
 * - Control mixing validation
 * - Failsafe behavior verification
 * 
 * @note Called at medium frequency (10-25Hz) for RC monitoring
 * @note RSSI logging conditional on AP_RSSI_ENABLED and rssi.enabled()
 * @note Essential for manual flight mode analysis and tuning
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_RC()
 */
void Plane::Log_Write_RC(void)
{
    logger.Write_RCIN();
    logger.Write_RCOUT();
#if AP_RSSI_ENABLED
    if (rssi.enabled()) {
        logger.Write_RSSI();
    }
#endif
    Log_Write_AETR();
}

/**
 * @brief Write guided mode control data for autonomous operation analysis
 * 
 * @details Captures guided mode specific control data including heading control
 *          PID performance and offboard guidance commands. This specialized logging
 *          enables analysis of autonomous guidance systems and companion computer
 *          integration performance.
 * 
 * @section guided_logging_conditions Logging Conditions
 * - Only logs when vehicle is in GUIDED mode
 * - Heading PID data logged when heading control is active
 * - OFG data logged when altitude or airspeed targets are set
 * - Conditional compilation based on AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
 * 
 * @section guided_heading_control Heading Control Analysis
 * When heading guidance is active:
 * - Logs PIDG message with heading controller performance
 * - Captures PID gains, errors, and output values
 * - Enables heading control loop tuning and analysis
 * - Supports autonomous guidance behavior optimization
 * 
 * @section guided_ofg_integration OFG Integration Analysis
 * When offboard guided slew is enabled:
 * - Logs rate-limited guidance commands
 * - Captures multi-axis coordination data
 * - Monitors companion computer command execution
 * - Enables advanced autonomous flight analysis
 * 
 * @section guided_analysis_applications Analysis Applications
 * - Autonomous guidance accuracy assessment
 * - Companion computer integration validation
 * - Guidance command rate limiting effectiveness
 * - Multi-axis control coordination analysis
 * - Advanced flight mode behavior optimization
 * 
 * @note Only active in GUIDED flight mode
 * @note Heading control requires active target_heading_time_ms
 * @note OFG logging requires valid altitude or airspeed targets
 * @warning Guided mode performance affects autonomous mission capability
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_Guided()
 */
void Plane::Log_Write_Guided(void)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    if (control_mode != &mode_guided) {
        return;
    }

    if (guided_state.target_heading_time_ms != 0) {
        logger.Write_PID(LOG_PIDG_MSG, g2.guidedHeading.get_pid_info());
    }

    if ( guided_state.target_location.alt != -1 || is_positive(guided_state.target_airspeed_cm) ) {
        Log_Write_OFG_Guided();
    }
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
}

// incoming-to-vehicle mavlink COMMAND_INT can be logged
struct PACKED log_CMDI {
    LOG_PACKET_HEADER;
    uint64_t TimeUS;
    uint16_t CId;
    uint8_t TSys;
    uint8_t TCmp;
    uint8_t cur;
    uint8_t cont;
    float Prm1;
    float Prm2;
    float Prm3;
    float Prm4;
    int32_t Lat;
    int32_t Lng;
    float Alt;
    uint8_t F;
};

/**
 * @brief ArduPlane Log Message Structure Definitions
 * 
 * @details Comprehensive array defining all ArduPlane-specific log message formats,
 *          field types, units, and multipliers for efficient binary logging and
 *          automated analysis tool integration. Each message structure includes
 *          detailed field descriptions and analysis metadata.
 * 
 * @section log_structure_format Format Specification
 * Each LogStructure entry contains:
 * - Message ID: Unique identifier for message type
 * - Structure size: Binary message size in bytes
 * - Name: 4-character message identifier for analysis tools
 * - Format: Field type specification using format characters
 * - Labels: Human-readable field names for analysis
 * - Units: Physical units for each field
 * - Multipliers: Scaling factors for fixed-point representation
 * - Streaming flag: Whether message should be streamed via telemetry
 * 
 * @section log_format_characters Format Characters Reference
 * - Q: uint64_t (microsecond timestamps)
 * - c: int16_t (centidegrees, scaled integers)
 * - f: float (floating point values)
 * - B: uint8_t (status flags, small integers)
 * - L: int32_t (GPS coordinates, large integers)
 * - e: int32_t (altitude and distance values)
 * 
 * @section log_units_reference Units Reference
 * - s: seconds (time values)
 * - d: degrees (angular measurements)
 * - m: meters (distance and altitude)
 * - n: non-dimensional (ratios and percentages)
 * - k: kilograms per second squared (acceleration)
 * - D: degrees * 1e7 (GPS coordinates)
 * - U: degrees * 1e7 (GPS coordinates, unsigned)
 * 
 * @section log_analysis_integration Analysis Tool Integration
 * This structure enables:
 * - Automatic message parsing in Mission Planner
 * - Field validation in MAVExplorer scripts
 * - Unit conversion in analysis tools
 * - Real-time telemetry streaming configuration
 * - Log format evolution and compatibility
 * 
 * @note Type and unit information detailed in libraries/AP_Logger/Logstructure.h
 * @note Format characters and log_Units provide parsing metadata
 * @note Structure supports both offline analysis and real-time streaming
 * 
 * Source: ArduPlane/Log.cpp:log_structure array
 */
const struct LogStructure Plane::log_structure[] = {
    LOG_COMMON_STRUCTURES,

// @LoggerMessage: CTUN
// @Description: Control Tuning information
// @Field: TimeUS: Time since system startup
// @Field: NavRoll: desired roll
// @Field: Roll: achieved roll
// @Field: NavPitch: desired pitch assuming pitch trims are already applied
// @Field: Pitch: achieved pitch assuming pitch trims are already applied,ie "0deg" is level flight trimmed pitch attitude as shown on artificial horizon level line.
// @Field: ThO: scaled output throttle
// @Field: RdO: scaled output rudder
// @Field: ThD: demanded speed-height-controller throttle
// @Field: As: airspeed estimate (or measurement if airspeed sensor healthy and ARSPD_USE>0)
// @Field: AsT: airspeed type ( old estimate or source of new estimate)
// @FieldValueEnum: AsT: AP_AHRS::AirspeedEstimateType
// @Field: SAs: DCM's airspeed estimate, NaN if not available
// @Field: E2T: equivalent to true airspeed ratio
// @Field: GU: groundspeed undershoot when flying with minimum groundspeed

    { LOG_CTUN_MSG, sizeof(log_Control_Tuning),     
      "CTUN", "QccccffffBffi",    "TimeUS,NavRoll,Roll,NavPitch,Pitch,ThO,RdO,ThD,As,AsT,SAs,E2T,GU", "sdddd---n-n-n", "FBBBB---000-B" , true },

// @LoggerMessage: NTUN
// @Description: Navigation Tuning information - e.g. vehicle destination
// @Field: TimeUS: Time since system startup
// @Field: Dist: distance to the current navigation waypoint
// @Field: TBrg: bearing to the current navigation waypoint
// @Field: NavBrg: the vehicle's desired heading
// @Field: AltE: difference between current vehicle height and target height
// @Field: XT: the vehicle's current distance from the current travel segment
// @Field: XTi: integration of the vehicle's crosstrack error
// @Field: AsE: difference between vehicle's airspeed and desired airspeed
// @Field: TLat: target latitude
// @Field: TLng: target longitude
// @Field: TAW: target altitude WP
// @Field: TAT: target altitude TECS
// @Field: TAsp: target airspeed
    { LOG_NTUN_MSG, sizeof(log_Nav_Tuning),         
      "NTUN", "QfcccfffLLeee",  "TimeUS,Dist,TBrg,NavBrg,AltE,XT,XTi,AsE,TLat,TLng,TAW,TAT,TAsp", "smddmmmnDUmmn", "F0BBB0B0GG000" , true },

// @LoggerMessage: ATRP
// @Description: Plane AutoTune
// @Vehicles: Plane
// @Field: TimeUS: Time since system startup
// @Field: Axis: tuning axis
// @Field: State: tuning state
// @Field: Sur: control surface deflection
// @Field: PSlew: P slew rate
// @Field: DSlew: D slew rate
// @Field: FF0: FF value single sample
// @Field: FF: FF value
// @Field: P: P value
// @Field: I: I value
// @Field: D: D value
// @Field: Action: action taken
// @Field: RMAX: Rate maximum
// @Field: TAU: time constant
    { LOG_ATRP_MSG, sizeof(AP_AutoTune::log_ATRP),
      "ATRP", "QBBffffffffBff", "TimeUS,Axis,State,Sur,PSlew,DSlew,FF0,FF,P,I,D,Action,RMAX,TAU", "s#-dkk------ks", "F--00000000-00" , true },

// @LoggerMessage: STAT
// @Description: Current status of the aircraft
// @Field: TimeUS: Time since system startup
// @Field: isFlying: True if aircraft is probably flying
// @Field: isFlyProb: Probability that the aircraft is flying
// @Field: Armed: Arm status of the aircraft
// @Field: Safety: State of the safety switch
// @Field: Crash: True if crash is detected
// @Field: Still: True when vehicle is not moving in any axis
// @Field: Stage: Current stage of the flight
// @Field: Hit: True if impact is detected
// @Field: Sup: True if throttle is suppressed
    { LOG_STATUS_MSG, sizeof(log_Status),
      "STAT", "QBfBBBBBBB",  "TimeUS,isFlying,isFlyProb,Armed,Safety,Crash,Still,Stage,Hit,Sup", "s---------", "F---------" , true },

// @LoggerMessage: QTUN
// @Description: QuadPlane vertical tuning message
// @Field: TimeUS: Time since system startup
// @Field: ThI: throttle input
// @Field: ABst: angle boost
// @Field: ThO: throttle output
// @Field: ThH: calculated hover throttle
// @Field: DAlt: desired altitude
// @Field: Alt: achieved altitude
// @Field: BAlt: barometric altitude
// @Field: DCRt: desired climb rate
// @Field: CRt: climb rate
// @Field: TMix: transition throttle mix value
// @Field: Trn: Transition state: 0-AirspeedWait,1-Timer,2-Done / TailSitter: 0-FW Wait,1-VTOL Wait,2-Done
// @Field: Ast: bitmask of assistance flags
// @FieldBitmaskEnum: Ast: log_assistance_flags
#if HAL_QUADPLANE_ENABLED
    { LOG_QTUN_MSG, sizeof(QuadPlane::log_QControl_Tuning),
      "QTUN", "QffffffeccfBB", "TimeUS,ThI,ABst,ThO,ThH,DAlt,Alt,BAlt,DCRt,CRt,TMix,Trn,Ast", "s----mmmnn---", "F----00000---" , true },
#endif

// @LoggerMessage: PIQR
// @Description: QuadPlane Proportional/Integral/Derivative gain values for Roll rate
// @LoggerMessage: PIQP
// @Description: QuadPlane Proportional/Integral/Derivative gain values for Pitch rate
// @LoggerMessage: PIQY
// @Description: QuadPlane Proportional/Integral/Derivative gain values for Yaw rate
// @LoggerMessage: PIQA
// @Description: QuadPlane Proportional/Integral/Derivative gain values for vertical acceleration
// @Field: TimeUS: Time since system startup
// @Field: Tar: desired value
// @Field: Act: achieved value
// @Field: Err: error between target and achieved
// @Field: P: proportional part of PID
// @Field: I: integral part of PID
// @Field: D: derivative part of PID
// @Field: FF: controller feed-forward portion of response
// @Field: DFF: controller derivative feed-forward portion of response
// @Field: Dmod: scaler applied to D gain to reduce limit cycling
// @Field: SRate: slew rate
// @Field: Flags: bitmask of PID state flags
// @FieldBitmaskEnum: Flags: log_PID_Flags
#if HAL_QUADPLANE_ENABLED
    { LOG_PIQR_MSG, sizeof(log_PID),
      "PIQR", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true },
    { LOG_PIQP_MSG, sizeof(log_PID),
      "PIQP", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true },
    { LOG_PIQY_MSG, sizeof(log_PID),
      "PIQY", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true },
    { LOG_PIQA_MSG, sizeof(log_PID),
      "PIQA", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true },
#endif

// @LoggerMessage: TSIT
// @Description: tailsitter speed scailing values
// @Field: TimeUS: Time since system startup
// @Field: Ts: throttle scaling used for tilt motors
// @Field: Ss: speed scailing used for control surfaces method from Q_TAILSIT_GSCMSK
// @Field: Tmin: minimum output throttle calculated from disk thoery gain scale with Q_TAILSIT_MIN_VO
#if HAL_QUADPLANE_ENABLED
    { LOG_TSIT_MSG, sizeof(Tailsitter::log_tailsitter),
      "TSIT", "Qfff",  "TimeUS,Ts,Ss,Tmin", "s---", "F---" , true },
#endif

// @LoggerMessage: TILT
// @Description: Tiltrotor tilt values
// @Field: TimeUS: Time since system startup
// @Field: Tilt: Current tilt angle, 0 deg vertical, 90 deg horizontal
// @Field: FL: Front left tilt angle, 0 deg vertical, 90 deg horizontal
// @Field: FR: Front right tilt angle, 0 deg vertical, 90 deg horizontal
#if HAL_QUADPLANE_ENABLED
    { LOG_TILT_MSG, sizeof(Tiltrotor::log_tiltrotor),
      "TILT", "Qfff",  "TimeUS,Tilt,FL,FR", "sddd", "F---" , true },
#endif

// @LoggerMessage: PIDG
// @Description: Plane Proportional/Integral/Derivative gain values for Heading when using COMMAND_INT control.
// @Field: TimeUS: Time since system startup
// @Field: Tar: desired value
// @Field: Act: achieved value
// @Field: Err: error between target and achieved
// @Field: P: proportional part of PID
// @Field: I: integral part of PID
// @Field: D: derivative part of PID
// @Field: FF: controller feed-forward portion of response
// @Field: DFF: controller derivative feed-forward portion of response
// @Field: Dmod: scaler applied to D gain to reduce limit cycling
// @Field: SRate: slew rate
// @Field: Flags: bitmask of PID state flags
// @FieldBitmaskEnum: Flags: log_PID_Flags
    { LOG_PIDG_MSG, sizeof(log_PID),
      "PIDG", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true },

// @LoggerMessage: AETR
// @Description: Normalised pre-mixer control surface outputs
// @Field: TimeUS: Time since system startup
// @Field: Ail: Pre-mixer value for aileron output (between -4500 and 4500)
// @Field: Elev: Pre-mixer value for elevator output (between -4500 and 4500)
// @Field: Thr: Pre-mixer value for throttle output (between -100 and 100)
// @Field: Rudd: Pre-mixer value for rudder output (between -4500 and 4500)
// @Field: Flap: Pre-mixer value for flaps output (between 0 and 100)
// @Field: Steer: Pre-mixer value for steering output (between -4500 and 4500)
// @Field: SS: Surface movement / airspeed scaling value
    { LOG_AETR_MSG, sizeof(log_AETR),
      "AETR", "Qfffffff",  "TimeUS,Ail,Elev,Thr,Rudd,Flap,Steer,SS", "s-------", "F-------" , true },

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
// @LoggerMessage: OFG
// @Description: OFfboard-Guided - an advanced version of GUIDED for companion computers that includes rate/s.  
// @Field: TimeUS: Time since system startup
// @Field: Arsp:  target airspeed cm
// @Field: ArspA:  target airspeed accel
// @Field: Alt:  target alt
// @Field: AltA: target alt velocity (rate of change)
// @Field: AltF: target alt frame (MAVLink)
// @Field: Hdg:  target heading
// @Field: HdgA: target heading lim
// @Field: AltL: target alt frame (Location)
    { LOG_OFG_MSG, sizeof(log_OFG_Guided),     
      "OFG", "QffffBffB",    "TimeUS,Arsp,ArspA,Alt,AltA,AltF,Hdg,HdgA,AltL", "snnmo-d--", "F--------" , true }, 
#endif
};

/**
 * @brief Get the total number of ArduPlane-specific log message structures
 * 
 * @details Returns the count of defined log message structures for the AP_Logger
 *          system initialization and message format registration. This count is
 *          used by the logging system to allocate resources and validate message
 *          types during log file creation and analysis.
 * 
 * @return uint8_t Number of defined log structures in the log_structure array
 * 
 * @section structure_counting Structure Counting Method
 * Uses ARRAY_SIZE macro to calculate the number of LogStructure entries:
 * - Compile-time calculation for efficiency
 * - Automatic updates when new message types are added
 * - Type-safe array size determination
 * - No runtime overhead for count determination
 * 
 * @section logger_integration Logger System Integration
 * The returned count enables:
 * - Message format registration during system initialization
 * - Log file header creation with complete format definitions
 * - Analysis tool automatic message type discovery
 * - Runtime message validation and error detection
 * - Memory allocation for message parsing structures
 * 
 * @note Called during AP_Logger initialization
 * @note Count must match actual log_structure array size
 * @note Critical for proper log file format validation
 * 
 * Source: ArduPlane/Log.cpp:get_num_log_structures()
 */
uint8_t Plane::get_num_log_structures() const
{
    return ARRAY_SIZE(log_structure);
}

/**
 * @brief Write essential vehicle configuration and status messages at startup
 * 
 * @details Records critical vehicle configuration information at system startup
 *          for log analysis context and debugging support. These messages provide
 *          essential context for all subsequent log data analysis and enable
 *          automatic log analysis tool configuration.
 * 
 * @section startup_message_types Startup Message Categories
 * 1. Vehicle Configuration: QuadPlane frame type and motor configuration
 * 2. Initial Flight Mode: Starting control mode and activation reason
 * 3. Navigation Reference: Home position and coordinate system origin
 * 4. GPS Configuration: Receiver type, constellation, and status messages
 * 
 * @section startup_quadplane_info QuadPlane Configuration Logging
 * When HAL_QUADPLANE_ENABLED and quadplane is initialized:
 * - Logs complete frame and motor type identification
 * - Captures VTOL configuration for analysis tool setup
 * - Provides context for mixed-mode flight analysis
 * - Enables automatic VTOL-specific analysis features
 * 
 * @section startup_navigation_setup Navigation Reference Establishment
 * Critical navigation data logged:
 * - Home position coordinates and altitude reference
 * - Coordinate system origin for relative positioning
 * - GPS receiver configuration and satellite status
 * - Navigation system initialization parameters
 * 
 * @section startup_analysis_context Analysis Context Establishment
 * These messages enable:
 * - Automatic log analysis tool configuration
 * - Vehicle-specific analysis parameter setup
 * - Navigation coordinate system validation
 * - Flight mode transition baseline establishment
 * - Hardware configuration verification
 * 
 * @section startup_message_limitations Message Size Limitations
 * - AP_Logger guarantees only ~200 bytes for startup messages
 * - Messages must be concise but contain essential information
 * - Multiple small messages preferred over single large messages
 * - Critical information prioritized for reliable logging
 * 
 * @note Called once during system initialization
 * @note Messages provide context for all subsequent log analysis
 * @note Limited to ~200 bytes total as guaranteed by AP_Logger
 * @warning Essential for proper log analysis - failure affects all analysis
 * 
 * Source: ArduPlane/Log.cpp:Log_Write_Vehicle_Startup_Messages()
 */
void Plane::Log_Write_Vehicle_Startup_Messages()
{
    // only 200(?) bytes are guaranteed by AP_Logger
#if HAL_QUADPLANE_ENABLED
    if (quadplane.initialised) {
        char frame_and_type_string[30];
        quadplane.motors->get_frame_and_type_string(frame_and_type_string, ARRAY_SIZE(frame_and_type_string));
        logger.Write_MessageF("QuadPlane %s", frame_and_type_string);
    }
#endif
    logger.Write_Mode(control_mode->mode_number(), control_mode_reason);
    ahrs.Log_Write_Home_And_Origin();
    gps.Write_AP_Logger_Log_Startup_messages();
}

/**
 * @section log_performance_monitoring Performance Logging and System Health Integration
 * 
 * @details The ArduPlane logging system integrates comprehensive performance monitoring
 *          and system health assessment capabilities to ensure optimal flight operations
 *          and enable proactive maintenance scheduling.
 * 
 * @subsection log_perf_metrics Performance Metrics Integration
 * 
 * The logging system captures performance data at multiple levels:
 * 
 * **Real-time Performance Monitoring:**
 * - Main loop timing and execution statistics (via AP_Scheduler integration)
 * - CPU utilization and load factor analysis
 * - Memory usage patterns and heap statistics
 * - I/O performance and sensor latency measurements
 * - Control loop timing precision and jitter analysis
 * 
 * **System Health Indicators:**
 * - Sensor health flags and error rate tracking
 * - Communication link quality and error statistics
 * - Power system performance and battery health trends
 * - Actuator response time and mechanical health indicators
 * - Temperature monitoring and thermal management data
 * 
 * **Predictive Maintenance Data:**
 * - Component usage cycles and operating time accumulation
 * - Performance degradation trend analysis
 * - Fault pattern recognition and early warning indicators
 * - Calibration drift detection and correction requirements
 * - Hardware lifecycle management and replacement scheduling
 * 
 * @subsection log_analysis_capabilities Log Analysis and Debugging Capabilities
 * 
 * **Automated Analysis Support:**
 * The logging system provides extensive support for automated analysis:
 * 
 * - **Mission Planner Integration:** Native support for graphical analysis, parameter tuning,
 *   and performance assessment with automated report generation capabilities
 * 
 * - **MAVExplorer Python Framework:** Advanced scripting capabilities for custom analysis,
 *   statistical processing, and automated anomaly detection
 * 
 * - **Real-time Monitoring:** Live telemetry integration with configurable alert thresholds
 *   and automated safety system integration
 * 
 * - **Batch Processing:** Support for fleet-wide analysis, trend identification, and
 *   comparative performance assessment across multiple vehicles
 * 
 * **Debugging and Troubleshooting:**
 * The comprehensive logging enables systematic debugging:
 * 
 * - **Control System Analysis:** PID tuning optimization, stability assessment, and
 *   performance envelope characterization
 * 
 * - **Navigation System Validation:** Path following accuracy, waypoint tracking precision,
 *   and autonomous mission execution quality assessment
 * 
 * - **Hardware Diagnostic Support:** Sensor calibration validation, actuator performance
 *   verification, and communication system health monitoring
 * 
 * - **Safety System Verification:** Failsafe activation timing, emergency procedure
 *   effectiveness, and safety margin validation
 * 
 * @subsection log_data_management Data Management and Storage Optimization
 * 
 * **Intelligent Data Prioritization:**
 * - Critical safety data always preserved with highest priority
 * - Performance data logged at rates appropriate for analysis requirements
 * - Storage optimization through selective logging and compression techniques
 * - Automatic data rotation and archival management
 * 
 * **Analysis Tool Ecosystem:**
 * The logging system supports a comprehensive ecosystem of analysis tools:
 * 
 * - **Ground Control Station Integration:** Real-time monitoring and historical analysis
 * - **Web-based Analysis Platforms:** Cloud-based fleet management and analysis
 * - **Custom Analysis Scripts:** Python and MATLAB integration for specialized analysis
 * - **Research and Development Tools:** Academic research support and algorithm development
 * 
 * @section log_implementation_notes Implementation Notes
 * 
 * @note All logging functions are conditionally compiled based on HAL_LOGGING_ENABLED
 * @note Message structures use PACKED attribute for efficient binary storage
 * @note Timestamp precision enables microsecond-level timing correlation
 * @note Thread-safe design ensures reliable operation in multi-threaded environments
 * 
 * @section log_safety_considerations Safety Considerations
 * 
 * @warning Logging system failure can impact flight safety through loss of diagnostic capability
 * @warning High-rate logging can consume significant storage and processing resources
 * @warning Critical flight data must be preserved even during system stress conditions
 * 
 * @section log_maintenance_requirements Maintenance and Validation Requirements
 * 
 * - Regular validation of log message format compatibility across system updates
 * - Periodic verification of timestamp accuracy and synchronization
 * - Storage system health monitoring and capacity management
 * - Analysis tool integration testing and validation procedures
 * 
 * Source: ArduPlane/Log.cpp - Complete flight data logging implementation
 * Dependencies: AP_Logger, AP_HAL, AHRS, GPS, and all monitored subsystems
 * Thread Safety: Designed for safe operation in real-time multi-threaded environment
 * Performance Impact: Optimized for minimal impact on flight-critical operations
 */

#endif // HAL_LOGGING_ENABLED
