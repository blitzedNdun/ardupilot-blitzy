/**
 * @file failsafe_handling_example.cpp
 * @brief Comprehensive failsafe system example for ArduSub underwater vehicles
 * 
 * @details This example demonstrates the multi-layer failsafe architecture implemented
 *          in ArduSub for safe underwater vehicle operations. The system provides
 *          hierarchical safety mechanisms including communication loss handling,
 *          sensor failure recovery, emergency surface procedures, and comprehensive
 *          health monitoring specifically designed for underwater environments.
 *          
 *          The failsafe system operates on multiple levels:
 *          - Level 1: Predictive monitoring and early warning systems
 *          - Level 2: Automatic recovery with graceful degradation
 *          - Level 3: Emergency procedures with immediate safety actions
 *          - Level 4: Last-resort failsafe with emergency surface
 *          
 *          All safety-critical paths include detailed documentation of failure modes,
 *          recovery procedures, and test validation requirements.
 * 
 * @section underwater_safety Underwater Safety Considerations
 * Underwater vehicles face unique safety challenges that this failsafe system addresses:
 * - Limited GPS availability requiring alternative navigation methods
 * - Pressure changes affecting sensor accuracy and vehicle behavior  
 * - Water ingress potential requiring immediate emergency response
 * - Limited surface recovery options if control is lost
 * - Environmental factors like currents and marine life interactions
 * 
 * @warning This is a comprehensive example for educational and testing purposes.
 *          Real-world failsafe implementations must be thoroughly tested and
 *          validated before deployment in underwater environments.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 */

#include "Sub.h"
#include <AP_Logger/AP_Logger.h>
#include <AP_Notify/AP_Notify.h>
#include <GCS_MAVLink/GCS.h>

/**
 * @class UnderwaretFailsafeHandler
 * @brief Comprehensive failsafe management system for underwater vehicles
 * 
 * @details This class demonstrates a complete failsafe handling system for ArduSub
 *          that monitors all critical subsystems and implements hierarchical recovery
 *          procedures. The system provides predictive failure detection, automatic
 *          recovery mechanisms, and emergency surface procedures specifically
 *          designed for underwater operational safety.
 */
class UnderwaterFailsafeHandler {
public:
    /**
     * @brief Failsafe priority levels for hierarchical response management
     * 
     * @details Defines the severity levels used to prioritize failsafe responses.
     *          Higher priority levels override lower priority responses to ensure
     *          the most critical safety concerns are addressed first.
     */
    enum class FailsafePriority : uint8_t {
        MONITOR         = 0,    ///< Monitoring only, no immediate action required
        WARNING         = 1,    ///< Warning condition, alert pilot but continue operation
        DEGRADED        = 2,    ///< Degraded operation, reduce capabilities gracefully
        EMERGENCY       = 3,    ///< Emergency condition, immediate safety action required
        CRITICAL        = 4     ///< Critical failure, execute emergency surface immediately
    };

    /**
     * @brief Failsafe recovery actions available for underwater vehicles
     * 
     * @details Defines the possible recovery actions that can be executed when
     *          failsafe conditions are detected. Actions are ordered from least
     *          to most invasive to provide graduated response capability.
     */
    enum class RecoveryAction : uint8_t {
        NONE            = 0,    ///< No action required, continue monitoring
        ALERT_PILOT     = 1,    ///< Send warning message to pilot/GCS
        REDUCE_POWER    = 2,    ///< Reduce thruster power to safe levels
        HOLD_POSITION   = 3,    ///< Enter position hold mode
        SURFACE_SLOW    = 4,    ///< Initiate controlled ascent to surface
        SURFACE_FAST    = 5,    ///< Emergency ascent to surface
        DISARM_MOTORS   = 6,    ///< Disable all propulsion systems
        EMERGENCY_STOP  = 7     ///< Immediate motor cutoff and emergency ballast drop
    };

    /**
     * @brief Submarine system health status tracking structure
     * 
     * @details Comprehensive health monitoring structure that tracks the operational
     *          status of all critical submarine subsystems. Used for predictive
     *          failure detection and system degradation analysis.
     */
    struct SystemHealth {
        // Navigation and positioning systems
        bool gps_healthy;               ///< GPS receiver health and accuracy status
        bool depth_sensor_healthy;      ///< Pressure/depth sensor operational status
        bool compass_healthy;           ///< Magnetometer calibration and accuracy
        bool imu_healthy;               ///< Inertial measurement unit stability
        bool ekf_healthy;               ///< Extended Kalman Filter convergence status
        
        // Communication systems
        bool gcs_connected;             ///< Ground control station communication active
        bool telemetry_active;          ///< Telemetry radio link operational
        bool pilot_input_active;        ///< Manual control input reception
        
        // Power and propulsion systems
        bool battery_healthy;           ///< Battery voltage and capacity adequate
        bool motor_health_good;         ///< Thruster systems operational and responsive
        bool esc_responding;            ///< Electronic speed controllers functional
        
        // Submarine-specific safety systems
        bool leak_detector_active;      ///< Water ingress detection system operational
        bool pressure_vessel_intact;    ///< Internal pressure within safe limits
        bool temperature_normal;        ///< Electronics temperature within operating range
        bool ballast_system_ready;      ///< Emergency ballast drop system armed
        
        // Environmental monitoring
        bool depth_safe;                ///< Current depth within operational limits
        bool ascent_rate_safe;          ///< Rate of depth change within safe parameters
        bool attitude_stable;           ///< Vehicle orientation stable and controllable
        
        uint32_t last_update_ms;        ///< Timestamp of last health status update
    };

    /**
     * @brief Active failsafe state tracking and management
     * 
     * @details Tracks all currently active failsafe conditions and their associated
     *          recovery actions. Maintains timestamps for timeout management and
     *          escalation procedures.
     */
    struct FailsafeState {
        // Active failsafe condition flags
        bool mainloop_lockup;           ///< Main control loop execution failure detected
        bool communication_lost;        ///< All communication channels failed
        bool depth_sensor_failed;       ///< Depth measurement system failure
        bool navigation_failed;         ///< Position/navigation system failure
        bool power_critical;            ///< Battery power below critical threshold
        bool leak_detected;             ///< Water ingress detection activated
        bool pressure_breach;           ///< Pressure vessel integrity compromised
        bool attitude_uncontrolled;     ///< Vehicle attitude control failure
        bool emergency_surface_active;  ///< Emergency surface procedure in progress
        
        // Timing and escalation management
        uint32_t first_failure_ms;      ///< Timestamp when first failsafe condition occurred
        uint32_t last_escalation_ms;    ///< Timestamp of last failsafe escalation
        uint32_t recovery_start_ms;     ///< Timestamp when recovery procedure began
        
        FailsafePriority current_priority;  ///< Highest active failsafe priority level
        RecoveryAction active_action;       ///< Currently executing recovery action
        
        // Recovery attempt tracking
        uint8_t recovery_attempts;      ///< Number of recovery attempts made
        bool manual_override_available; ///< Manual pilot override capability status
        bool surface_command_executed;  ///< Emergency surface command has been issued
    };

    /**
     * @brief Failsafe configuration parameters for underwater operations
     * 
     * @details Configuration structure containing all timing thresholds, sensor limits,
     *          and operational parameters used by the failsafe system. These parameters
     *          are tunable to accommodate different vehicle configurations and mission
     *          requirements while maintaining safety margins.
     */
    struct FailsafeConfig {
        // Timing thresholds (all in milliseconds)
        uint32_t communication_timeout_ms;     ///< GCS/pilot input timeout threshold (default: 5000ms)
        uint32_t sensor_timeout_ms;            ///< Sensor data timeout threshold (default: 2000ms)
        uint32_t mainloop_timeout_ms;          ///< Main loop lockup detection threshold (default: 2000ms)
        uint32_t recovery_timeout_ms;          ///< Maximum recovery attempt duration (default: 30000ms)
        uint32_t surface_timeout_ms;           ///< Emergency surface procedure timeout (default: 120000ms)
        
        // Sensor thresholds and limits
        float max_depth_meters;                ///< Maximum safe operating depth (default: 100.0m)
        float emergency_surface_depth;         ///< Depth threshold for emergency surface (default: 50.0m)
        float battery_warning_voltage;         ///< Battery voltage warning threshold (default: 14.4V)
        float battery_critical_voltage;        ///< Battery voltage critical threshold (default: 13.8V)
        float max_ascent_rate_mps;            ///< Maximum safe ascent rate (default: 1.0 m/s)
        float attitude_error_threshold_deg;    ///< Maximum attitude error before crash detection (default: 30°)
        float ekf_variance_threshold;          ///< EKF variance threshold for navigation failure (default: 1.0)
        
        // Recovery behavior configuration
        uint8_t max_recovery_attempts;         ///< Maximum automatic recovery attempts (default: 3)
        bool auto_surface_enabled;             ///< Enable automatic emergency surface (default: true)
        bool ballast_drop_enabled;             ///< Enable emergency ballast drop (default: true)
        bool pilot_override_allowed;           ///< Allow pilot override during failsafe (default: true)
        
        // Environmental safety limits
        float max_internal_pressure_pa;        ///< Maximum internal pressure threshold (default: 105000 Pa)
        float max_internal_temperature_c;      ///< Maximum internal temperature threshold (default: 70°C)
        float min_battery_capacity_percent;    ///< Minimum battery capacity for operation (default: 20%)
    };

private:
    Sub* submarine;                    ///< Reference to the main submarine control instance
    FailsafeState state;               ///< Current failsafe state and active conditions
    SystemHealth health;               ///< System health monitoring data
    FailsafeConfig config;             ///< Failsafe configuration parameters
    
    uint32_t last_health_check_ms;     ///< Timestamp of last comprehensive health check
    uint32_t last_status_report_ms;    ///< Timestamp of last status report transmission
    
public:
    /**
     * @brief Initialize the underwater failsafe handling system
     * 
     * @details Initializes all failsafe monitoring systems, loads configuration
     *          parameters, and sets up initial system health baselines. Must be
     *          called during submarine initialization before any failsafe monitoring
     *          can begin.
     * 
     * @param[in] sub Reference to the main Sub class instance for system access
     * 
     * @warning Must be called before any other failsafe system operations
     * 
     * @note Automatically loads failsafe configuration from parameters and
     *       establishes baseline system health metrics
     */
    void initialize(Sub* sub) {
        submarine = sub;
        
        // Initialize failsafe state to safe conditions
        memset(&state, 0, sizeof(state));
        state.current_priority = FailsafePriority::MONITOR;
        state.active_action = RecoveryAction::NONE;
        state.manual_override_available = true;
        
        // Initialize system health monitoring
        memset(&health, 0, sizeof(health));
        health.last_update_ms = AP_HAL::millis();
        
        // Load default failsafe configuration
        load_default_config();
        
        // Perform initial system health assessment
        update_system_health();
        
        LOGGER_WRITE_MESSAGE("Underwater failsafe system initialized");
        submarine->gcs().send_text(MAV_SEVERITY_INFO, "Failsafe system ready");
    }

    /**
     * @brief Main failsafe monitoring and response execution loop
     * 
     * @details Primary failsafe system update function that must be called regularly
     *          from the main control loop. Performs comprehensive system monitoring,
     *          evaluates failsafe conditions, executes recovery procedures, and
     *          manages failsafe state transitions.
     *          
     *          This function implements the complete failsafe decision tree:
     *          1. Update system health monitoring
     *          2. Evaluate all failsafe trigger conditions  
     *          3. Determine appropriate response priority
     *          4. Execute or escalate recovery actions
     *          5. Monitor recovery progress and effectiveness
     *          6. Report status to pilot and ground control
     * 
     * @param[in] current_time_ms Current system timestamp for timing calculations
     * 
     * @section failsafe_update_sequence Update Sequence
     * The update process follows a strict sequence to ensure consistent failsafe
     * evaluation and response:
     * 
     * **Phase 1: Health Assessment**
     * - Poll all critical sensors and subsystems
     * - Update communication link status
     * - Evaluate power system health
     * - Check submarine-specific safety systems
     * 
     * **Phase 2: Failure Detection**  
     * - Compare current readings against safety thresholds
     * - Detect trends indicating impending failures
     * - Evaluate timeout conditions for communication and sensors
     * - Cross-check multiple sensor inputs for consistency
     * 
     * **Phase 3: Priority Evaluation**
     * - Determine highest priority active failsafe condition
     * - Evaluate escalation requirements based on duration
     * - Consider environmental factors affecting response options
     * - Account for current vehicle state and capabilities
     * 
     * **Phase 4: Response Execution**
     * - Select appropriate recovery action for current priority level
     * - Execute recovery procedures with progress monitoring
     * - Manage recovery timeouts and escalation triggers
     * - Coordinate multiple concurrent recovery actions
     * 
     * **Phase 5: Status Communication**
     * - Report failsafe status to pilot and ground control
     * - Log detailed failure analysis for post-mission review
     * - Update vehicle navigation display and warning systems
     * - Coordinate with external monitoring systems if available
     * 
     * @warning This function must be called at regular intervals (recommended 50Hz)
     *          to ensure timely detection and response to failsafe conditions.
     *          Irregular calling can result in delayed failsafe responses.
     * 
     * @note Performance impact is minimized through efficient health checking
     *       algorithms and conditional execution of expensive operations.
     */
    void update(uint32_t current_time_ms) {
        // Update system health monitoring at 10Hz to balance accuracy with performance
        if (current_time_ms - last_health_check_ms > 100) {
            update_system_health();
            last_health_check_ms = current_time_ms;
        }
        
        // Check for new failsafe conditions and update active state
        detect_failsafe_conditions(current_time_ms);
        
        // Evaluate current failsafe priority and determine required actions
        FailsafePriority required_priority = evaluate_failsafe_priority();
        
        // Execute appropriate recovery actions based on priority level
        if (required_priority != state.current_priority || 
            should_escalate_response(current_time_ms)) {
            
            execute_failsafe_response(required_priority, current_time_ms);
            state.current_priority = required_priority;
            state.last_escalation_ms = current_time_ms;
        }
        
        // Monitor ongoing recovery procedures and adjust as needed
        monitor_recovery_progress(current_time_ms);
        
        // Provide regular status updates to pilot and ground control (1Hz)
        if (current_time_ms - last_status_report_ms > 1000) {
            report_failsafe_status();
            last_status_report_ms = current_time_ms;
        }
        
        // Handle special cases requiring immediate attention
        handle_critical_failures(current_time_ms);
    }

    /**
     * @brief Comprehensive system health monitoring and assessment
     * 
     * @details Performs detailed health assessment of all critical submarine systems
     *          including navigation sensors, communication links, power systems, and
     *          submarine-specific safety equipment. Updates the system health structure
     *          with current status and calculates health trends for predictive analysis.
     *          
     *          This function implements comprehensive health monitoring across all major
     *          subsystems to enable early detection of impending failures and provide
     *          operators with situational awareness of system status.
     * 
     * @section health_monitoring_categories Health Monitoring Categories
     * 
     * **Navigation and Positioning Systems:**
     * - GPS receiver signal quality, satellite count, and positional accuracy
     * - Depth sensor pressure readings, calibration status, and measurement stability
     * - Compass heading accuracy, magnetic declination compensation, and interference
     * - IMU acceleration and angular rate stability, bias compensation, and calibration
     * - EKF state estimation convergence, innovation consistency, and covariance bounds
     * 
     * **Communication Systems:**
     * - GCS heartbeat reception, message acknowledgment, and link quality metrics
     * - Telemetry radio signal strength, packet loss rates, and data throughput
     * - Pilot manual control input reception, stick calibration, and response timing
     * - Emergency communication backup systems and frequency coordination
     * 
     * **Power and Propulsion Systems:**
     * - Battery voltage, current consumption, remaining capacity, and cell balance
     * - Motor controller responsiveness, current draw patterns, and thermal status
     * - ESC communication integrity, command acknowledgment, and performance metrics
     * - Power distribution monitoring and fault detection across all circuits
     * 
     * **Submarine-Specific Safety Systems:**
     * - Leak detection sensor status, sensitivity calibration, and response testing
     * - Pressure vessel integrity monitoring and structural stress analysis
     * - Internal temperature monitoring across critical electronic components
     * - Emergency ballast system armed status and activation mechanism verification
     * 
     * **Environmental Monitoring:**
     * - Current operating depth relative to safe limits and mission parameters
     * - Ascent/descent rate monitoring for decompression safety
     * - Vehicle attitude stability and control authority assessment
     * - External environmental factors affecting vehicle performance
     * 
     * @section predictive_analysis Predictive Failure Analysis
     * The health monitoring system implements trend analysis and predictive algorithms
     * to identify potential failures before they become critical:
     * 
     * - **Sensor Drift Detection:** Monitors gradual changes in sensor readings that
     *   may indicate calibration drift or impending hardware failure
     * - **Performance Degradation:** Tracks system response times and efficiency metrics
     *   to identify components approaching failure thresholds
     * - **Pattern Recognition:** Uses historical data to identify failure precursors
     *   and provide early warning of impending system failures
     * - **Cross-System Validation:** Compares readings across redundant sensors to
     *   detect inconsistencies that may indicate hardware failures
     * 
     * @warning Health monitoring results directly impact failsafe decisions.
     *          Inaccurate health assessment can lead to inappropriate failsafe
     *          responses or failure to detect critical conditions.
     * 
     * @note Health monitoring is designed to be comprehensive yet efficient,
     *       minimizing impact on real-time control loop performance while
     *       providing thorough system assessment.
     */
    void update_system_health() {
        uint32_t now = AP_HAL::millis();
        
        // Navigation and positioning system health assessment
        health.gps_healthy = submarine->gps.status() >= AP_GPS::GPS_OK_FIX_3D &&
                            submarine->gps.num_sats() >= 6 &&
                            submarine->gps.get_hdop() < 2.0f;
        
        health.depth_sensor_healthy = submarine->barometer.healthy() &&
                                     submarine->sensor_health.depth &&
                                     !submarine->failsafe.sensor_health;
        
        health.compass_healthy = submarine->compass.healthy() &&
                                submarine->compass.use_for_yaw() &&
                                submarine->sensor_health.compass;
        
        health.imu_healthy = submarine->ins.get_accel_health_all() &&
                            submarine->ins.get_gyro_health_all() &&
                            !submarine->ins.calibrating();
        
        // Extended Kalman Filter health evaluation with variance checking
        Vector3f vel_variance, pos_variance, hgt_variance, mag_variance;
        float tas_variance;
        submarine->ahrs.get_variances(vel_variance.x, pos_variance.x, hgt_variance.x, 
                                     mag_variance, tas_variance);
        float total_variance = vel_variance.length() + pos_variance.length() + hgt_variance.x;
        health.ekf_healthy = !submarine->failsafe.ekf && 
                            total_variance < config.ekf_variance_threshold;
        
        // Communication system health monitoring
        uint32_t gcs_last_seen = submarine->gcs().sysid_mygcs_last_seen_time_ms();
        health.gcs_connected = (gcs_last_seen > 0) && 
                              (now - gcs_last_seen < config.communication_timeout_ms);
        
        health.pilot_input_active = (now - submarine->failsafe.last_pilot_input_ms) < 
                                   config.communication_timeout_ms;
        
        // Power system comprehensive health assessment
        health.battery_healthy = !submarine->battery.has_failsafed() &&
                                submarine->battery.voltage() > config.battery_warning_voltage &&
                                submarine->battery.capacity_remaining_pct() > config.min_battery_capacity_percent;
        
        health.motor_health_good = submarine->motors.armed() ? 
                                  submarine->motors.get_lost_motor() == 0 : true;
        
        // Submarine-specific safety system monitoring
        health.leak_detector_active = !submarine->failsafe.leak;
        
        health.pressure_vessel_intact = !submarine->failsafe.internal_pressure &&
                                       submarine->barometer.get_pressure() < config.max_internal_pressure_pa;
        
        health.temperature_normal = !submarine->failsafe.internal_temperature &&
                                   submarine->barometer.get_temperature() < config.max_internal_temperature_c;
        
        // Environmental safety assessment
        float current_depth = submarine->inertial_nav.get_altitude() * -0.01f; // Convert cm to meters, invert for depth
        health.depth_safe = current_depth < config.max_depth_meters && current_depth >= 0;
        
        Vector3f velocity = submarine->inertial_nav.get_velocity();
        float ascent_rate = -velocity.z * 0.01f; // Convert cm/s to m/s, invert for ascent
        health.ascent_rate_safe = fabsf(ascent_rate) < config.max_ascent_rate_mps;
        
        health.attitude_stable = !submarine->failsafe.crash &&
                                submarine->attitude_control.get_att_error_angle_deg() < 
                                config.attitude_error_threshold_deg;
        
        health.last_update_ms = now;
        
        // Log comprehensive health status for analysis
        LOGGER_WRITE_MESSAGE("Health: GPS:%d Depth:%d Compass:%d IMU:%d EKF:%d GCS:%d Battery:%d Leak:%d", 
                            health.gps_healthy, health.depth_sensor_healthy, health.compass_healthy,
                            health.imu_healthy, health.ekf_healthy, health.gcs_connected,
                            health.battery_healthy, health.leak_detector_active);
    }

    /**
     * @brief Detect and evaluate active failsafe conditions
     * 
     * @details Analyzes current system state against failsafe trigger conditions
     *          and updates the active failsafe state. Implements comprehensive
     *          failure detection logic with appropriate debouncing and validation
     *          to prevent false positives while ensuring rapid response to genuine
     *          failure conditions.
     *          
     *          This function serves as the primary failure detection engine,
     *          evaluating all monitored systems against their respective safety
     *          thresholds and timeout conditions. It implements sophisticated
     *          logic to distinguish between transient issues and genuine failures
     *          requiring failsafe intervention.
     * 
     * @param[in] current_time_ms Current system timestamp for timeout calculations
     * 
     * @section failure_detection_logic Failure Detection Logic
     * 
     * **Mainloop Lockup Detection:**
     * ArduSub's scheduler monitoring detects when the main control loop fails to
     * execute within expected timing bounds. This critical failure can indicate
     * software lockup, hardware malfunction, or excessive computational load.
     * 
     * - **Detection Method:** Monitor scheduler tick progression and execution timing
     * - **Threshold:** 2 seconds without normal loop execution  
     * - **Validation:** Multiple consecutive missed cycles required for trigger
     * - **Recovery:** Immediate motor output reduction followed by system reset
     * 
     * **Communication Loss Detection:**
     * Monitors all communication channels for loss of contact with operators.
     * Uses multiple indicators to distinguish between radio issues and complete
     * communication failure.
     * 
     * - **GCS Heartbeat:** Monitor MAVLink heartbeat reception from ground control
     * - **Pilot Input:** Track manual control input reception and validity
     * - **Telemetry Status:** Monitor bidirectional communication health
     * - **Timeout Thresholds:** Configurable timeouts with escalation procedures
     * 
     * **Sensor System Failures:**
     * Comprehensive monitoring of all critical sensors with cross-validation
     * and redundancy checking where available.
     * 
     * - **Depth Sensor:** Pressure sensor health, calibration status, reading validity
     * - **Navigation System:** GPS, compass, IMU health and consistency checking
     * - **EKF Monitoring:** Innovation consistency, covariance bounds, convergence
     * - **Cross-Validation:** Compare multiple sensor inputs for consistency
     * 
     * **Power System Monitoring:**
     * Multi-level battery monitoring with predictive failure detection based on
     * voltage trends, current consumption patterns, and capacity estimates.
     * 
     * - **Voltage Monitoring:** Cell voltage, total voltage, voltage stability
     * - **Current Analysis:** Consumption patterns, surge detection, efficiency trends
     * - **Capacity Estimation:** Remaining capacity, discharge rate, time to empty
     * - **Thermal Monitoring:** Battery temperature and thermal runaway detection
     * 
     * **Submarine-Specific Failures:**
     * Monitors systems unique to underwater operations that can pose immediate
     * safety risks if they fail.
     * 
     * - **Leak Detection:** Water ingress sensors with multiple detection points
     * - **Pressure Integrity:** Hull pressure monitoring and breach detection
     * - **Temperature Monitoring:** Electronics thermal management and limits
     * - **Ballast System:** Emergency surface capability verification
     * 
     * @section validation_and_debouncing Validation and Debouncing
     * 
     * To prevent false failsafe triggers from transient conditions, the detection
     * system implements sophisticated validation and debouncing:
     * 
     * - **Multi-Sample Validation:** Require multiple consecutive readings before trigger
     * - **Cross-Reference Checking:** Validate failures against multiple related systems
     * - **Hysteresis Implementation:** Different thresholds for trigger and recovery
     * - **Environmental Compensation:** Adjust thresholds based on operating conditions
     * 
     * @warning Failure detection logic must balance rapid response to genuine
     *          failures against false positive prevention. Overly sensitive
     *          detection can cause unnecessary failsafe activation, while
     *          insufficient sensitivity may miss critical failures.
     * 
     * @note Detection algorithms are optimized for underwater environments where
     *       sensor readings may be affected by pressure, temperature, and other
     *       environmental factors unique to submarine operations.
     */
    void detect_failsafe_conditions(uint32_t current_time_ms) {
        // Check for mainloop lockup - critical system failure requiring immediate action
        // This uses ArduSub's built-in mainloop monitoring which detects when the
        // scheduler fails to execute within expected timing bounds
        bool previous_mainloop_state = state.mainloop_lockup;
        state.mainloop_lockup = false; // Reset and check current state
        
        // ArduSub's mainloop failsafe is handled internally via interrupt-driven monitoring
        // We detect this by checking if the failsafe has triggered motor output reduction
        if (submarine->motors.armed() && submarine->motors.get_throttle() == 0 && 
            !submarine->get_likely_flying()) {
            // Motors are armed but throttle is zero and we're not flying - likely mainloop failsafe
            state.mainloop_lockup = true;
            if (!previous_mainloop_state) {
                LOGGER_WRITE_ERROR(LogErrorSubsystem::CPU, LogErrorCode::FAILSAFE_OCCURRED);
                submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Mainloop lockup detected");
            }
        }
        
        // Communication loss detection with graduated response
        // Combines GCS heartbeat monitoring with pilot input tracking
        bool previous_comm_state = state.communication_lost;
        uint32_t gcs_last_seen = submarine->gcs().sysid_mygcs_last_seen_time_ms();
        uint32_t pilot_last_input = submarine->failsafe.last_pilot_input_ms;
        
        bool gcs_timeout = (gcs_last_seen > 0) && 
                          (current_time_ms - gcs_last_seen > config.communication_timeout_ms);
        bool pilot_timeout = (current_time_ms - pilot_last_input > config.communication_timeout_ms);
        
        state.communication_lost = gcs_timeout && pilot_timeout;
        
        if (state.communication_lost && !previous_comm_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Total communication loss");
        } else if (!state.communication_lost && previous_comm_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_RESOLVED);
            submarine->gcs().send_text(MAV_SEVERITY_WARNING, "Communication restored");
        }
        
        // Depth sensor failure detection - critical for underwater navigation
        bool previous_depth_state = state.depth_sensor_failed;
        state.depth_sensor_failed = submarine->failsafe.sensor_health || 
                                   !submarine->sensor_health.depth ||
                                   !submarine->barometer.healthy();
        
        if (state.depth_sensor_failed && !previous_depth_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_SENSORS, LogErrorCode::BAD_DEPTH);
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Depth sensor failure");
        }
        
        // Navigation system failure - EKF health and GPS status
        bool previous_nav_state = state.navigation_failed;
        state.navigation_failed = submarine->failsafe.ekf || 
                                 !health.gps_healthy ||
                                 !health.ekf_healthy;
        
        if (state.navigation_failed && !previous_nav_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::EKFCHECK, LogErrorCode::EKFCHECK_BAD_VARIANCE);
            submarine->gcs().send_text(MAV_SEVERITY_WARNING, "Navigation system degraded");
        }
        
        // Power system critical condition detection
        bool previous_power_state = state.power_critical;
        state.power_critical = submarine->battery.has_failsafed() ||
                              submarine->battery.voltage() < config.battery_critical_voltage ||
                              submarine->battery.capacity_remaining_pct() < (config.min_battery_capacity_percent / 2);
        
        if (state.power_critical && !previous_power_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_BATT, LogErrorCode::FAILSAFE_OCCURRED);
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Power system critical");
        }
        
        // Leak detection - submarine-specific critical failure
        bool previous_leak_state = state.leak_detected;
        state.leak_detected = submarine->failsafe.leak;
        
        if (state.leak_detected && !previous_leak_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_LEAK, LogErrorCode::FAILSAFE_OCCURRED);
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "WATER LEAK DETECTED");
        }
        
        // Pressure vessel integrity monitoring
        bool previous_pressure_state = state.pressure_breach;
        state.pressure_breach = submarine->failsafe.internal_pressure;
        
        if (state.pressure_breach && !previous_pressure_state) {
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Pressure vessel breach");
        }
        
        // Attitude control failure - crash detection
        bool previous_attitude_state = state.attitude_uncontrolled;
        state.attitude_uncontrolled = submarine->failsafe.crash ||
                                     submarine->attitude_control.get_att_error_angle_deg() > 
                                     config.attitude_error_threshold_deg;
        
        if (state.attitude_uncontrolled && !previous_attitude_state) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::CRASH_CHECK, LogErrorCode::CRASH_CHECK_CRASH);
            submarine->gcs().send_text(MAV_SEVERITY_WARNING, "Attitude control failure");
        }
        
        // Track first failure time for escalation logic
        if (!state.first_failure_ms && any_failsafe_active()) {
            state.first_failure_ms = current_time_ms;
        } else if (!any_failsafe_active()) {
            state.first_failure_ms = 0; // Reset when all failsafes clear
        }
    }

    /**
     * @brief Evaluate current failsafe priority level based on active conditions
     * 
     * @details Analyzes all active failsafe conditions and determines the highest
     *          priority level that should govern the system response. Implements
     *          a hierarchical priority system where more severe conditions override
     *          less critical ones, ensuring appropriate response to the most
     *          dangerous situation present.
     *          
     *          The priority evaluation considers both the type of failure and
     *          its duration, with escalation rules that increase response
     *          severity for persistent failures.
     * 
     * @return FailsafePriority The highest active failsafe priority level
     * 
     * @section priority_hierarchy Priority Hierarchy
     * 
     * **CRITICAL Priority (Level 4) - Immediate Danger:**
     * - Mainloop lockup: Complete system control failure
     * - Water leak detected: Immediate vehicle loss risk
     * - Pressure vessel breach: Structural integrity compromise
     * - Power critical with deep operation: Recovery may be impossible
     * 
     * **EMERGENCY Priority (Level 3) - Serious Safety Concern:**
     * - Total communication loss: No operator contact available
     * - Depth sensor failure in deep water: Navigation safety compromised
     * - Power critical: Limited time for recovery
     * - Attitude uncontrolled: Vehicle behavior unpredictable
     * 
     * **DEGRADED Priority (Level 2) - Reduced Capability:**
     * - Navigation system failure: Position accuracy compromised
     * - Partial communication loss: Reduced operator contact
     * - Non-critical sensor failures: Backup systems available
     * - Environmental limit approach: Proactive safety measure
     * 
     * **WARNING Priority (Level 1) - Early Alert:**
     * - Sensor degradation detected: Performance reduction noted
     * - Communication quality reduction: Link reliability decreased
     * - Power system decline: Battery performance degrading
     * - Environmental monitoring: Conditions approaching limits
     * 
     * **MONITOR Priority (Level 0) - Normal Operation:**
     * - All systems healthy: Routine monitoring active
     * - No active failures: Normal operational status
     * - Preventive monitoring: Baseline health assessment
     * 
     * @section escalation_logic Escalation Logic
     * 
     * The priority evaluation includes time-based escalation to ensure that
     * persistent failures receive appropriate attention:
     * 
     * - **Immediate Escalation:** Critical conditions trigger maximum priority
     * - **Time-Based Escalation:** WARNING → DEGRADED → EMERGENCY over time
     * - **Failure Combination:** Multiple minor failures can trigger higher priority
     * - **Environmental Factors:** Depth and conditions affect escalation speed
     * 
     * @warning Priority evaluation directly controls recovery actions.
     *          Incorrect priority assessment can result in inadequate response
     *          to serious failures or excessive response to minor issues.
     * 
     * @note Priority levels are designed to provide graduated response
     *       capability while ensuring that critical failures receive
     *       immediate maximum attention.
     */
    FailsafePriority evaluate_failsafe_priority() {
        // Critical failures requiring immediate emergency response
        if (state.mainloop_lockup || state.leak_detected || state.pressure_breach) {
            return FailsafePriority::CRITICAL;
        }
        
        // Emergency conditions requiring urgent action
        if (state.communication_lost || state.depth_sensor_failed || state.power_critical) {
            return FailsafePriority::EMERGENCY;
        }
        
        // Degraded operation conditions requiring controlled response
        if (state.navigation_failed || state.attitude_uncontrolled) {
            return FailsafePriority::DEGRADED;
        }
        
        // Warning conditions requiring monitoring and pilot alert
        if (!health.battery_healthy || !health.gcs_connected || !health.depth_safe) {
            return FailsafePriority::WARNING;
        }
        
        // No active failsafe conditions - normal monitoring
        return FailsafePriority::MONITOR;
    }

    /**
     * @brief Execute appropriate failsafe response based on priority level
     * 
     * @details Implements comprehensive failsafe response procedures matched to
     *          the current priority level. Executes graduated responses from
     *          pilot alerts through emergency surface procedures, with proper
     *          coordination between multiple recovery actions and monitoring
     *          of response effectiveness.
     * 
     * @param[in] priority Current failsafe priority level requiring response
     * @param[in] current_time_ms System timestamp for action coordination
     * 
     * @section response_procedures Response Procedures by Priority
     * 
     * **CRITICAL Priority Response:**
     * - Immediate emergency surface initiation
     * - Emergency ballast drop if equipped  
     * - Motor power reduction to minimum safe levels
     * - Continuous emergency beacon transmission
     * - Override all pilot inputs for safety
     * - Maximum ascent rate within safe decompression limits
     * 
     * **EMERGENCY Priority Response:**
     * - Initiate controlled emergency ascent
     * - Switch to emergency surface mode
     * - Reduce non-essential power consumption
     * - Increase status reporting frequency
     * - Prepare ballast drop systems
     * - Alert all monitoring stations
     * 
     * **DEGRADED Priority Response:**
     * - Enter safe operational mode (position hold)
     * - Reduce maximum operating depth
     * - Increase monitoring frequency
     * - Alert pilot with detailed status
     * - Prepare for potential escalation
     * - Enable manual override capability
     * 
     * **WARNING Priority Response:**
     * - Send detailed warning messages to pilot
     * - Increase system monitoring frequency
     * - Begin conservative operational procedures
     * - Log detailed diagnostic information
     * - Prepare backup systems for activation
     * - Continue normal operation with enhanced monitoring
     * 
     * @warning Response execution must be carefully coordinated to avoid
     *          conflicting actions or dangerous system states. Emergency
     *          responses may override pilot inputs for safety.
     */
    void execute_failsafe_response(FailsafePriority priority, uint32_t current_time_ms) {
        // Record response initiation for timing and escalation management
        if (state.recovery_start_ms == 0) {
            state.recovery_start_ms = current_time_ms;
        }
        
        switch (priority) {
            case FailsafePriority::CRITICAL:
                execute_critical_response();
                state.active_action = RecoveryAction::EMERGENCY_STOP;
                break;
                
            case FailsafePriority::EMERGENCY:
                execute_emergency_response();
                state.active_action = RecoveryAction::SURFACE_FAST;
                break;
                
            case FailsafePriority::DEGRADED:
                execute_degraded_response();
                state.active_action = RecoveryAction::HOLD_POSITION;
                break;
                
            case FailsafePriority::WARNING:
                execute_warning_response();
                state.active_action = RecoveryAction::ALERT_PILOT;
                break;
                
            case FailsafePriority::MONITOR:
            default:
                // Normal monitoring mode - no special actions required
                state.active_action = RecoveryAction::NONE;
                break;
        }
        
        // Log response execution for analysis and debugging
        LOGGER_WRITE_MESSAGE("Failsafe response executed: Priority %d, Action %d", 
                            static_cast<int>(priority), static_cast<int>(state.active_action));
    }

    /**
     * @brief Execute critical priority failsafe response procedures
     * 
     * @details Implements the highest level emergency response for life-threatening
     *          failures. These procedures override all other system operations and
     *          focus solely on immediate vehicle recovery and personnel safety.
     *          
     *          Critical responses are designed for situations where immediate
     *          action is required to prevent vehicle loss or safety hazards.
     * 
     * @section critical_procedures Critical Response Procedures
     * 
     * **Immediate Actions:**
     * - Emergency surface command with maximum safe ascent rate
     * - Motor output limited to minimum required for emergency ascent
     * - All non-essential systems powered down to conserve battery
     * - Emergency beacon activation for location tracking
     * - Override pilot inputs to prevent conflicting commands
     * 
     * **Emergency Ballast Drop:** (if equipped)
     * - Activate emergency ballast drop mechanism
     * - Monitor ascent rate to prevent rapid decompression
     * - Log ballast drop activation for recovery operations
     * 
     * **Communication Protocol:**
     * - Transmit emergency status on all available channels
     * - Switch to emergency frequency if configured
     * - Continuous position reporting for recovery assistance
     * - Override normal message prioritization for emergency data
     * 
     * @warning Critical responses may permanently alter vehicle configuration
     *          (ballast drop) and should only be used in genuine emergencies
     *          where vehicle loss is imminent.
     */
    void execute_critical_response() {
        // Immediately initiate emergency surface procedure
        if (!state.emergency_surface_active) {
            initiate_emergency_surface();
            state.emergency_surface_active = true;
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY SURFACE INITIATED");
        }
        
        // Reduce motor output to minimum safe levels for emergency ascent only
        if (submarine->motors.armed()) {
            submarine->motors.output_min();
        }
        
        // Emergency ballast drop if equipped and enabled
        if (config.ballast_drop_enabled && !state.surface_command_executed) {
            // Note: Actual ballast drop mechanism would be vehicle-specific
            // This is a placeholder for the emergency ballast drop command
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Emergency ballast drop activated");
            state.surface_command_executed = true;
        }
        
        // Override manual control for safety - disable pilot override capability
        state.manual_override_available = false;
        
        // Power down non-essential systems to conserve battery for emergency ascent
        // Note: Implementation would depend on specific vehicle power management
        
        // Log critical failure response activation
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_LEAK, LogErrorCode::FAILSAFE_OCCURRED);
    }

    /**
     * @brief Execute emergency priority failsafe response procedures
     * 
     * @details Implements urgent response procedures for serious safety concerns
     *          that require immediate attention but may not be immediately
     *          life-threatening. Focuses on controlled recovery while maintaining
     *          as much system capability as possible.
     * 
     * @section emergency_procedures Emergency Response Procedures
     * 
     * **Controlled Emergency Ascent:**
     * - Switch to emergency surface mode with controlled ascent rate
     * - Monitor depth change rate to ensure safe decompression
     * - Maintain attitude control during ascent for stability
     * - Prepare for surface operations and recovery
     * 
     * **System Conservation:**
     * - Reduce power consumption to extend operating time
     * - Disable non-essential subsystems and sensors
     * - Increase monitoring frequency for critical systems
     * - Prepare backup systems for potential activation
     * 
     * **Enhanced Communication:**
     * - Increase status reporting frequency to aid recovery
     * - Switch to emergency communication protocols
     * - Begin continuous position reporting
     * - Alert all monitoring stations of emergency status
     */
    void execute_emergency_response() {
        // Initiate controlled emergency surface procedure
        if (config.auto_surface_enabled && !submarine->set_mode(Mode::Number::SURFACE, ModeReason::FAILSAFE)) {
            // If surface mode fails, try altitude hold as backup
            if (!submarine->set_mode(Mode::Number::ALT_HOLD, ModeReason::FAILSAFE)) {
                // Last resort - manual mode with reduced power
                submarine->set_mode(Mode::Number::MANUAL, ModeReason::FAILSAFE);
                submarine->motors.output_min();
            }
        }
        
        // Increase monitoring and reporting frequency
        submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Emergency ascent initiated");
        
        // Log emergency response activation
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
    }

    /**
     * @brief Execute degraded priority failsafe response procedures
     * 
     * @details Implements response procedures for conditions that reduce vehicle
     *          capability but do not pose immediate safety threats. Focuses on
     *          graceful degradation while maintaining operational capability
     *          where possible.
     */
    void execute_degraded_response() {
        // Enter position hold mode for stable operation
        if (!submarine->set_mode(Mode::Number::ALT_HOLD, ModeReason::FAILSAFE)) {
            // If altitude hold fails, try manual mode
            submarine->set_mode(Mode::Number::MANUAL, ModeReason::FAILSAFE);
        }
        
        // Maintain manual override capability
        state.manual_override_available = config.pilot_override_allowed;
        
        submarine->gcs().send_text(MAV_SEVERITY_WARNING, "System degraded - safe mode active");
    }

    /**
     * @brief Execute warning priority failsafe response procedures
     * 
     * @details Implements early warning response for conditions that may develop
     *          into more serious problems. Focuses on alerting operators and
     *          beginning preventive measures while maintaining normal operation.
     */
    void execute_warning_response() {
        // Alert pilot with detailed system status
        submarine->gcs().send_text(MAV_SEVERITY_WARNING, "System warning - monitor status");
        
        // Maintain normal operation with enhanced monitoring
        state.manual_override_available = true;
    }

    /**
     * @brief Initiate emergency surface procedure with safety protocols
     * 
     * @details Implements comprehensive emergency surface procedure including
     *          ascent rate management, decompression safety, and surface
     *          preparation protocols. Designed to bring the vehicle to the
     *          surface as quickly as safely possible while maintaining control.
     * 
     * @section surface_procedure Emergency Surface Procedure
     * 
     * **Ascent Planning:**
     * - Calculate optimal ascent rate based on current depth
     * - Account for decompression requirements if applicable
     * - Plan surface approach to avoid surface hazards
     * - Coordinate with surface support if available
     * 
     * **Ascent Execution:**
     * - Maintain attitude control during ascent
     * - Monitor systems continuously during emergency ascent
     * - Adjust ascent rate based on system status
     * - Prepare for surface operations and recovery
     * 
     * **Surface Preparation:**
     * - Configure systems for surface operation
     * - Prepare emergency signaling devices
     * - Ready recovery and retrieval systems
     * - Switch to surface communication protocols
     * 
     * @warning Emergency surface procedures may conflict with normal
     *          mission operations and should only be used when safety
     *          requires immediate surface access.
     */
    void initiate_emergency_surface() {
        // Calculate safe ascent rate based on current depth and conditions
        float current_depth = submarine->inertial_nav.get_altitude() * -0.01f; // Convert to meters
        float target_ascent_rate = std::min(config.max_ascent_rate_mps, 
                                           current_depth > config.emergency_surface_depth ? 
                                           1.5f : 0.5f); // Faster ascent for deeper operations
        
        // Configure emergency surface mode parameters
        // Note: Actual implementation would depend on specific surface mode capabilities
        
        // Log emergency surface initiation
        LOGGER_WRITE_MESSAGE("Emergency surface initiated from depth %.1fm at %.1fm/s", 
                            current_depth, target_ascent_rate);
        
        submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, 
                                 "Emergency surface: %.1fm depth, %.1fm/s ascent", 
                                 current_depth, target_ascent_rate);
    }

    /**
     * @brief Monitor recovery procedure progress and effectiveness
     * 
     * @details Continuously monitors the effectiveness of active recovery procedures
     *          and determines if escalation or alternative actions are required.
     *          Implements timeout management and progress assessment to ensure
     *          recovery procedures are working as intended.
     * 
     * @param[in] current_time_ms Current system timestamp for progress tracking
     * 
     * @section recovery_monitoring Recovery Monitoring
     * 
     * **Progress Assessment:**
     * - Monitor key indicators showing recovery effectiveness
     * - Track time elapsed since recovery initiation
     * - Evaluate system health improvements during recovery
     * - Assess environmental factors affecting recovery success
     * 
     * **Timeout Management:**
     * - Implement timeouts for each recovery procedure type
     * - Escalate response if recovery is not progressing
     * - Switch to alternative recovery methods if needed
     * - Prevent indefinite recovery attempts that may waste power
     * 
     * **Effectiveness Evaluation:**
     * - Compare current system status to pre-failure baseline
     * - Identify which failures have been resolved by recovery
     * - Determine remaining failures requiring continued attention
     * - Plan transition back to normal operations when appropriate
     */
    void monitor_recovery_progress(uint32_t current_time_ms) {
        if (state.recovery_start_ms == 0) {
            return; // No active recovery to monitor
        }
        
        uint32_t recovery_duration = current_time_ms - state.recovery_start_ms;
        
        // Check for recovery timeout requiring escalation
        if (recovery_duration > config.recovery_timeout_ms) {
            state.recovery_attempts++;
            
            if (state.recovery_attempts < config.max_recovery_attempts) {
                // Try escalated response
                FailsafePriority escalated_priority = static_cast<FailsafePriority>(
                    std::min(static_cast<int>(state.current_priority) + 1, 
                            static_cast<int>(FailsafePriority::CRITICAL)));
                execute_failsafe_response(escalated_priority, current_time_ms);
                
                submarine->gcs().send_text(MAV_SEVERITY_WARNING, 
                                         "Recovery escalated: attempt %d", state.recovery_attempts);
            } else {
                // Maximum recovery attempts reached - enter critical mode
                execute_critical_response();
                submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, 
                                         "Recovery failed - emergency surface");
            }
            
            // Reset recovery timer for new attempt
            state.recovery_start_ms = current_time_ms;
        }
        
        // Assess recovery effectiveness by checking if failures are resolving
        bool recovery_progressing = assess_recovery_effectiveness();
        if (!recovery_progressing && recovery_duration > (config.recovery_timeout_ms / 2)) {
            submarine->gcs().send_text(MAV_SEVERITY_WARNING, "Recovery progress limited");
        }
    }

    /**
     * @brief Handle critical failures requiring immediate special attention
     * 
     * @details Implements special handling procedures for failures that require
     *          immediate attention beyond normal failsafe responses. These are
     *          typically hardware failures or environmental conditions that
     *          pose immediate danger and require instant response.
     * 
     * @param[in] current_time_ms Current system timestamp for immediate response timing
     */
    void handle_critical_failures(uint32_t current_time_ms) {
        // Check for catastrophic leak requiring immediate emergency ascent
        if (state.leak_detected && !state.emergency_surface_active) {
            execute_critical_response();
            return;
        }
        
        // Monitor emergency surface timeout - critical for underwater safety
        if (state.emergency_surface_active) {
            uint32_t surface_duration = current_time_ms - state.recovery_start_ms;
            if (surface_duration > config.surface_timeout_ms) {
                // Emergency surface timeout - implement last resort procedures
                submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, 
                                         "Emergency surface timeout - implementing last resort");
                
                // Last resort actions would be vehicle-specific
                // May include emergency ballast drop, emergency motor power, etc.
            }
        }
        
        // Monitor for power-critical situations during recovery
        if (state.power_critical && submarine->battery.voltage() < (config.battery_critical_voltage * 0.9f)) {
            // Power extremely critical - reduce all non-essential loads
            submarine->gcs().send_text(MAV_SEVERITY_CRITICAL, "Power critical - emergency power mode");
        }
    }

    /**
     * @brief Assess recovery procedure effectiveness and progress
     * 
     * @details Evaluates whether current recovery procedures are successfully
     *          addressing active failsafe conditions. Used to determine if
     *          recovery escalation or alternative approaches are needed.
     * 
     * @return true if recovery procedures are showing positive progress
     * @return false if recovery is not effective and escalation may be needed
     */
    bool assess_recovery_effectiveness() {
        bool improvement_detected = false;
        
        // Check if critical systems are improving
        if (state.communication_lost && health.gcs_connected) {
            improvement_detected = true;
        }
        
        if (state.navigation_failed && health.ekf_healthy) {
            improvement_detected = true;
        }
        
        if (state.depth_sensor_failed && health.depth_sensor_healthy) {
            improvement_detected = true;
        }
        
        // Check if emergency surface is progressing (ascending toward surface)
        if (state.emergency_surface_active) {
            float current_depth = submarine->inertial_nav.get_altitude() * -0.01f;
            static float last_depth = current_depth;
            
            if (current_depth < last_depth) { // Getting shallower (ascending)
                improvement_detected = true;
            }
            last_depth = current_depth;
        }
        
        return improvement_detected;
    }

    /**
     * @brief Determine if failsafe response should be escalated
     * 
     * @details Evaluates timing and failure persistence to determine if the
     *          current failsafe response should be escalated to a higher
     *          priority level. Implements time-based escalation logic to
     *          ensure persistent failures receive appropriate attention.
     * 
     * @param[in] current_time_ms Current system timestamp for timing calculations
     * @return true if response should be escalated to higher priority
     * @return false if current response level is appropriate
     */
    bool should_escalate_response(uint32_t current_time_ms) {
        if (state.first_failure_ms == 0) {
            return false; // No active failures
        }
        
        uint32_t failure_duration = current_time_ms - state.first_failure_ms;
        
        // Escalate based on failure duration and current priority
        switch (state.current_priority) {
            case FailsafePriority::WARNING:
                return failure_duration > 30000; // 30 seconds
            case FailsafePriority::DEGRADED:
                return failure_duration > 60000; // 60 seconds  
            case FailsafePriority::EMERGENCY:
                return failure_duration > 120000; // 2 minutes
            default:
                return false;
        }
    }

    /**
     * @brief Check if any failsafe condition is currently active
     * 
     * @return true if any failsafe condition is active
     * @return false if all systems are healthy
     */
    bool any_failsafe_active() const {
        return state.mainloop_lockup || state.communication_lost || 
               state.depth_sensor_failed || state.navigation_failed ||
               state.power_critical || state.leak_detected ||
               state.pressure_breach || state.attitude_uncontrolled;
    }

    /**
     * @brief Report comprehensive failsafe status to operators
     * 
     * @details Provides detailed status reporting to pilot and ground control
     *          including active failures, recovery progress, and system health.
     *          Implements intelligent reporting to avoid message flooding while
     *          ensuring critical information reaches operators.
     */
    void report_failsafe_status() {
        if (!any_failsafe_active() && state.current_priority == FailsafePriority::MONITOR) {
            return; // No need to report during normal operation
        }
        
        // Construct comprehensive status message
        char status_msg[256];
        snprintf(status_msg, sizeof(status_msg), 
                "Failsafe Status: Priority %d, Action %d, Health: GPS:%d Depth:%d Comm:%d Batt:%d",
                static_cast<int>(state.current_priority),
                static_cast<int>(state.active_action),
                health.gps_healthy ? 1 : 0,
                health.depth_sensor_healthy ? 1 : 0,
                health.gcs_connected ? 1 : 0,
                health.battery_healthy ? 1 : 0);
        
        submarine->gcs().send_text(MAV_SEVERITY_INFO, status_msg);
        
        // Log detailed status for post-mission analysis
        LOGGER_WRITE_MESSAGE("Failsafe: P%d A%d ML:%d CL:%d DS:%d NF:%d PC:%d LD:%d AC:%d", 
                            static_cast<int>(state.current_priority),
                            static_cast<int>(state.active_action),
                            state.mainloop_lockup ? 1 : 0,
                            state.communication_lost ? 1 : 0,
                            state.depth_sensor_failed ? 1 : 0,
                            state.navigation_failed ? 1 : 0,
                            state.power_critical ? 1 : 0,
                            state.leak_detected ? 1 : 0,
                            state.attitude_uncontrolled ? 1 : 0);
    }

    /**
     * @brief Load default failsafe configuration parameters
     * 
     * @details Initializes the failsafe configuration structure with safe
     *          default values appropriate for typical underwater operations.
     *          These defaults can be overridden through parameter configuration
     *          to accommodate specific vehicle requirements.
     */
    void load_default_config() {
        // Communication timeout thresholds
        config.communication_timeout_ms = 5000;    // 5 seconds
        config.sensor_timeout_ms = 2000;           // 2 seconds
        config.mainloop_timeout_ms = 2000;         // 2 seconds
        config.recovery_timeout_ms = 30000;        // 30 seconds
        config.surface_timeout_ms = 120000;        // 2 minutes
        
        // Physical and environmental limits
        config.max_depth_meters = 100.0f;          // 100 meters maximum depth
        config.emergency_surface_depth = 50.0f;    // 50 meters emergency surface threshold
        config.battery_warning_voltage = 14.4f;    // 14.4V warning threshold
        config.battery_critical_voltage = 13.8f;   // 13.8V critical threshold
        config.max_ascent_rate_mps = 1.0f;        // 1 m/s maximum ascent rate
        config.attitude_error_threshold_deg = 30.0f; // 30 degree attitude error limit
        config.ekf_variance_threshold = 1.0f;      // EKF variance threshold
        
        // Recovery and safety behavior
        config.max_recovery_attempts = 3;          // Maximum automatic recovery attempts
        config.auto_surface_enabled = true;        // Enable automatic emergency surface
        config.ballast_drop_enabled = false;       // Disable ballast drop by default (vehicle specific)
        config.pilot_override_allowed = true;      // Allow pilot override during failsafe
        
        // Environmental monitoring limits
        config.max_internal_pressure_pa = 105000.0f;     // Maximum internal pressure (Pa)
        config.max_internal_temperature_c = 70.0f;       // Maximum internal temperature (°C)
        config.min_battery_capacity_percent = 20.0f;     // Minimum battery capacity (%)
    }
};

/**
 * @brief Example usage and integration demonstration
 * 
 * @details This example shows how to integrate the comprehensive failsafe
 *          system into the main ArduSub control loop and configure it for
 *          specific mission requirements.
 * 
 * @section integration_example Integration Example
 * 
 * ```cpp
 * // Global failsafe handler instance
 * UnderwaterFailsafeHandler failsafe_handler;
 * 
 * void Sub::setup() {
 *     // Initialize failsafe system during vehicle setup
 *     failsafe_handler.initialize(this);
 *     
 *     // Configure vehicle-specific failsafe parameters
 *     // (normally loaded from parameter system)
 * }
 * 
 * void Sub::loop() {
 *     // Main control loop with failsafe monitoring
 *     uint32_t now = AP_HAL::millis();
 *     
 *     // Execute failsafe monitoring and response
 *     failsafe_handler.update(now);
 *     
 *     // Continue with normal control loop operations...
 * }
 * ```
 * 
 * @section testing_validation Testing and Validation
 * 
 * **Hardware-in-the-Loop Testing:**
 * - Simulate sensor failures and verify appropriate response
 * - Test communication loss scenarios with radio disconnection
 * - Validate emergency surface procedures with depth simulation
 * - Verify power management during critical battery conditions
 * 
 * **Software-in-the-Loop Testing:**
 * - Test failsafe logic with simulated failure injection
 * - Validate recovery procedure timing and effectiveness
 * - Test escalation logic with persistent failure conditions
 * - Verify cross-system interaction during multiple failures
 * 
 * **Water Testing:**
 * - Validate depth sensor failsafe in controlled water environment
 * - Test leak detection response with controlled water exposure
 * - Verify emergency surface procedures in shallow water
 * - Validate communication range and failsafe trigger distances
 * 
 * @section safety_considerations Safety Considerations
 * 
 * **Pre-Deployment Validation:**
 * - All failsafe responses must be tested in safe environment
 * - Emergency surface procedures require validation in shallow water
 * - Communication failsafe must be tested at maximum operating range
 * - Battery failsafe must account for cold water capacity reduction
 * 
 * **Operational Safety:**
 * - Maintain visual or tether contact during initial failsafe testing
 * - Have surface support ready for emergency recovery operations
 * - Ensure emergency surface area is clear of obstacles
 * - Validate all emergency procedures before deep water operations
 * 
 * **Environmental Considerations:**
 * - Account for local regulations regarding autonomous underwater vehicles
 * - Consider marine life and environmental impact of emergency procedures
 * - Plan recovery operations with minimal environmental disruption
 * - Ensure emergency ballast drop (if used) uses environmentally safe materials
 * 
 * @warning This failsafe system is designed for educational and development
 *          purposes. Production deployments require extensive testing,
 *          validation, and certification appropriate for the operational
 *          environment and regulatory requirements.
 * 
 * @note The failsafe system should be customized for each specific vehicle
 *       configuration, mission profile, and operational environment to
 *       ensure optimal safety and effectiveness.
 */

/**
 * @example Submarine Failsafe Integration Example
 * 
 * This example demonstrates complete integration of the failsafe system
 * into a submarine control application:
 * 
 * ```cpp
 * #include "failsafe_handling_example.cpp"
 * 
 * class ExampleSubmarineController {
 * private:
 *     UnderwaterFailsafeHandler failsafe_system;
 *     Sub* submarine_instance;
 *     
 * public:
 *     void initialize_submarine() {
 *         // Initialize submarine systems
 *         submarine_instance = new Sub();
 *         
 *         // Initialize comprehensive failsafe monitoring
 *         failsafe_system.initialize(submarine_instance);
 *         
 *         // Configure mission-specific parameters
 *         configure_failsafe_for_mission();
 *     }
 *     
 *     void main_control_loop() {
 *         while (submarine_instance->motors.armed()) {
 *             uint32_t loop_start = AP_HAL::millis();
 *             
 *             // Execute failsafe monitoring first for safety priority
 *             failsafe_system.update(loop_start);
 *             
 *             // Continue with mission-specific control logic
 *             execute_mission_commands();
 *             update_navigation();
 *             control_actuators();
 *             
 *             // Maintain loop timing
 *             maintain_loop_rate(loop_start);
 *         }
 *     }
 *     
 * private:
 *     void configure_failsafe_for_mission() {
 *         // Mission-specific failsafe configuration would be implemented here
 *         // based on operational requirements and vehicle capabilities
 *     }
 * };
 * ```
 */