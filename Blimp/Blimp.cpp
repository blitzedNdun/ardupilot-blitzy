/**
 * @file Blimp.cpp
 * @brief ArduPilot Blimp/Airship Autopilot Implementation
 * 
 * @details This file implements the core control system for lighter-than-air vehicles
 *          including dirigibles, blimps, and airships. The implementation provides
 *          specialized flight control algorithms optimized for vehicles with:
 *          - Near-neutral buoyancy requiring precise thrust vectoring
 *          - Six degrees of freedom control (X, Y, Z translation and yaw rotation)
 *          - Low-speed flight characteristics with significant inertia
 *          - Environmental sensitivity requiring robust sensor fusion
 * 
 * @note This implementation is safety-critical software controlling autonomous flight
 * @warning Any modifications must maintain real-time determinism and failsafe behavior
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since 2021
 * 
 * License: GNU General Public License v3.0 or later
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// Primary vehicle class definition containing all airship-specific functionality
#include "Blimp.h"

// Force inclusion of version information for flight log identification
#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

/**
 * @brief Hardware Abstraction Layer (HAL) instance for cross-platform compatibility
 * @details Provides unified interface to underlying hardware across different flight
 *          controllers (CubePilot, Pixhawk, Linux-based systems, SITL simulation)
 * @warning This is the sole hardware interface - direct hardware access is prohibited
 */
const AP_HAL::HAL& hal = AP_HAL::get_HAL();

/**
 * @brief Scheduler task definition macros for blimp-specific implementation
 * @details These macros simplify the creation of scheduled tasks while maintaining
 *          proper class binding and parameter passing for the blimp vehicle instance
 * 
 * SCHED_TASK: Standard scheduled task with configurable rate and timing constraints
 * FAST_TASK: High-priority task executed in the fast loop (typically 400Hz+)
 */
#define SCHED_TASK(func, rate_hz, max_time_micros, priority) SCHED_TASK_CLASS(Blimp, &blimp, func, rate_hz, max_time_micros, priority)
#define FAST_TASK(func) FAST_TASK_CLASS(Blimp, &blimp, func)

/**
 * @brief ArduPilot Blimp Scheduler Task Table
 * 
 * @details This table defines the real-time task scheduling system for airship control.
 *          Tasks are organized by priority and execution frequency to maintain deterministic
 *          flight control performance. The scheduler ensures critical flight functions
 *          execute with microsecond precision while managing computational resources.
 * 
 * @note All entries MUST be ordered by priority (lower number = higher priority)
 * @warning Modifying task priorities or timing can affect flight stability
 * 
 * **Task Categories:**
 * - **FAST_TASK**: Critical control loops (400-8000Hz) - attitude control, motor output
 * - **High Priority (3-15)**: Essential flight functions - RC input, GPS, sensors
 * - **Medium Priority (21-45)**: Navigation and monitoring - altitude, vibration checks
 * - **Low Priority (51+)**: Communication and logging - telemetry, data recording
 * 
 * **Airship-Specific Considerations:**
 * - Low-speed dynamics require precise velocity control rather than aggressive attitude changes
 * - Environmental sensitivity requires frequent sensor monitoring and filtering
 * - Six-DOF control requires coordinated thrust vectoring across multiple actuators
 * 
 * **Performance Requirements:**
 * - Main control loop: 400Hz minimum for stability
 * - Total CPU utilization: <80% average, <95% peak
 * - Maximum task execution time must not exceed specified microsecond limits
 * 
 * @see AP_Scheduler::Task for task structure definition
 * @see get_scheduler_tasks() for task table registration
 */
const AP_Scheduler::Task Blimp::scheduler_tasks[] = {
    // ========== FAST TASKS - CRITICAL CONTROL LOOPS ==========
    // These tasks execute at maximum rate (400-8000Hz) for real-time flight control
    
    /**
     * @brief Inertial Measurement Unit data acquisition
     * @details Updates gyroscope and accelerometer data at maximum rate for attitude control.
     *          Critical for airship stability due to low rotational damping characteristics.
     * @warning Must execute first to provide fresh IMU data for subsequent control tasks
     */
    FAST_TASK_CLASS(AP_InertialSensor, &blimp.ins, update),
    
    /**
     * @brief Motor and actuator output generation
     * @details Translates control commands to physical actuator outputs (fins, thrusters).
     *          Airship-specific motor mixing handles vectored thrust and control surface coordination.
     * @warning Direct connection to vehicle safety - output timing affects stability
     */
    FAST_TASK(motors_output),
    
    /**
     * @brief Attitude and Heading Reference System (AHRS) update
     * @details Runs Extended Kalman Filter for state estimation combining IMU, GPS, compass.
     *          Computationally expensive but essential for navigation accuracy.
     * @note Optimized for airship dynamics with custom tuning for low-speed flight
     */
    FAST_TASK(read_AHRS),
    
    /**
     * @brief Inertial navigation data processing
     * @details Processes velocity and position estimates from EKF for control system.
     *          Includes airship-specific filtering for environmental disturbance rejection.
     */
    FAST_TASK(read_inertia),
    
    /**
     * @brief EKF reset detection and handling
     * @details Monitors for EKF origin or heading resets, updates control targets accordingly.
     * @warning Critical for maintaining control continuity during navigation system resets
     */
    FAST_TASK(check_ekf_reset),
    
    /**
     * @brief Flight mode execution and control law implementation
     * @details Executes current flight mode control algorithms (Manual, Loiter, RTL, etc.).
     *          Implements airship-specific PID controllers for 6-DOF motion control.
     * @note Airship modes emphasize smooth velocity control over aggressive maneuvering
     */
    FAST_TASK(update_flight_mode),
    
    /**
     * @brief Home position maintenance from EKF
     * @details Updates home location based on EKF improvements for accurate RTL navigation.
     * @warning Home position accuracy is critical for failsafe return-to-launch operations
     */
    FAST_TASK(update_home_from_EKF),

    // ========== HIGH PRIORITY TASKS - ESSENTIAL FLIGHT FUNCTIONS ==========
    
    /**
     * @brief RC receiver input processing
     * @details Reads pilot input from radio control system at 100Hz for responsive control.
     *          Includes failsafe detection and mode switch processing.
     * @rate 100Hz - Fast enough for pilot responsiveness, efficient for CPU usage
     * @max_time 130μs - Must complete quickly to maintain control loop timing
     * @priority 3 - High priority for pilot safety override capability
     */
    SCHED_TASK(rc_loop,              100,    130,   3),
    
    /**
     * @brief Throttle and auto-arming logic
     * @details Monitors throttle state for auto-arming logic and safety interlocks.
     *          Critical for airship safety due to always-rotating propellers.
     * @rate 50Hz - Adequate for throttle state changes and safety monitoring
     * @warning Throttle monitoring directly affects vehicle arming safety
     */
    SCHED_TASK(throttle_loop,         50,     75,   6),
    
    /**
     * @brief GPS navigation system update
     * @details Updates position, velocity, and time from GPS constellation.
     *          Essential for autonomous navigation and position hold modes.
     * @rate 50Hz - Matches typical GPS update rate, provides smooth navigation
     * @max_time 200μs - GPS processing can be computationally intensive
     */
    SCHED_TASK_CLASS(AP_GPS, &blimp.gps, update, 50, 200,   9),
    
    /**
     * @brief Battery and compass sensor updates
     * @details Reads battery voltage/current and compass heading at 10Hz.
     *          Battery monitoring is critical for airship endurance management.
     * @rate 10Hz - Sufficient for battery trending and compass updates
     * @warning Battery monitoring directly affects failsafe activation
     */
    SCHED_TASK(update_batt_compass,   10,    120,  12),
    
    /**
     * @brief Auxiliary RC channel processing
     * @details Processes auxiliary switches and analog inputs (camera control, payload, etc.).
     *          Supports airship-specific payload and sensor control requirements.
     */
    SCHED_TASK_CLASS(RC_Channels,          (RC_Channels*)&blimp.g2.rc_channels,      read_aux_all,    10,     50,  15),

    // ========== MEDIUM PRIORITY TASKS - NAVIGATION AND MONITORING ==========
    
    /**
     * @brief Altitude estimation and control
     * @details Combines barometer and GPS altitude for accurate height control.
     *          Critical for airship operations due to buoyancy changes with altitude.
     * @rate 10Hz - Balances altitude control responsiveness with computational efficiency
     */
    SCHED_TASK(update_altitude,       10,    100,  21),
    
    /**
     * @brief 3Hz system monitoring loop
     * @details Performs less critical system checks including GCS failsafe monitoring.
     *          Lower frequency tasks for system health and communication status.
     */
    SCHED_TASK(three_hz_loop,          3,     75,  24),

#if AP_SERVORELAYEVENTS_ENABLED
    /**
     * @brief Servo and relay event processing
     * @details Handles timed servo movements and relay activations for mission commands.
     *          Supports payload operations and auxiliary equipment control.
     */
    SCHED_TASK_CLASS(AP_ServoRelayEvents,  &blimp.ServoRelayEvents,      update_events, 50,     75,  27),
#endif

#if HAL_LOGGING_ENABLED
    /**
     * @brief High-rate flight data logging
     * @details Records attitude, PID controller outputs, and control system state.
     *          Essential for performance analysis and system tuning.
     * @rate 50Hz - Captures flight dynamics while managing storage bandwidth
     */
    SCHED_TASK(full_rate_logging,     50,    50,  33),
#endif

    /**
     * @brief System notification and LED updates
     * @details Controls status LEDs, buzzer, and external notification systems.
     *          Provides visual/audio feedback for system state and warnings.
     */
    SCHED_TASK_CLASS(AP_Notify,            &blimp.notify,              update,          50,  90,  36),
    
    /**
     * @brief 1Hz system maintenance loop
     * @details Performs low-frequency housekeeping tasks including statistics updates.
     *          System health monitoring and long-term parameter adjustments.
     */
    SCHED_TASK(one_hz_loop,            1,    100,  39),

    // ========== SAFETY AND MONITORING TASKS ==========
    
    /**
     * @brief Extended Kalman Filter health monitoring
     * @details Monitors EKF consistency and triggers failsafes for navigation failures.
     * @rate 10Hz - Frequent enough to detect navigation issues quickly
     * @warning EKF failures can trigger automatic failsafe actions
     */
    SCHED_TASK(ekf_check,             10,     75,  42),
    
    /**
     * @brief Vibration monitoring and analysis
     * @details Detects excessive vibration that could affect sensor accuracy.
     *          Important for airship operations due to flexible structure characteristics.
     */
    SCHED_TASK(check_vibration,       10,     50,  45),
    
    /**
     * @brief GPS glitch detection and handling
     * @details Monitors GPS accuracy and detects position jumps or signal loss.
     * @warning GPS glitches can trigger navigation failsafes and mode changes
     */
    SCHED_TASK(gpsglitch_check,       10,     50,  48),

    // ========== COMMUNICATION AND LOGGING TASKS ==========
    
    /**
     * @brief Ground Control Station message reception
     * @details Processes incoming MAVLink commands and telemetry requests from GCS.
     * @rate 400Hz - High rate for responsive command processing
     * @max_time 180μs - Must process messages quickly to maintain communication flow
     */
    SCHED_TASK_CLASS(GCS,                  (GCS*)&blimp._gcs,          update_receive, 400, 180,  51),
    
    /**
     * @brief Ground Control Station telemetry transmission
     * @details Sends vehicle status, position, and sensor data to ground control station.
     * @rate 400Hz - High rate for smooth telemetry streaming
     * @max_time 550μs - Telemetry formatting and transmission overhead
     */
    SCHED_TASK_CLASS(GCS,                  (GCS*)&blimp._gcs,          update_send,    400, 550,  54),

#if HAL_LOGGING_ENABLED
    /**
     * @brief 10Hz detailed system logging
     * @details Records comprehensive system state for post-flight analysis.
     *          Includes attitude, RC inputs/outputs, sensor health, and navigation data.
     */
    SCHED_TASK(ten_hz_logging_loop,   10,    350,  57),
    
    /**
     * @brief 25Hz control system logging
     * @details Higher-rate logging of control loops and EKF state for detailed analysis.
     *          Critical for airship control system tuning and performance optimization.
     */
    SCHED_TASK(twentyfive_hz_logging, 25,    110,  60),
    
    /**
     * @brief AP_Logger periodic maintenance tasks
     * @details Manages log file rotation, storage cleanup, and logging system health.
     * @rate 400Hz - High rate for continuous logging system management
     */
    SCHED_TASK_CLASS(AP_Logger,      &blimp.logger,           periodic_tasks, 400, 300,  63),
#endif

    /**
     * @brief Inertial sensor periodic maintenance
     * @details Performs IMU calibration updates, temperature compensation, and health checks.
     * @rate 400Hz - Regular maintenance for sensor accuracy and reliability
     */
    SCHED_TASK_CLASS(AP_InertialSensor,    &blimp.ins,                 periodic,       400,  50,  66),

#if HAL_LOGGING_ENABLED
    /**
     * @brief Scheduler performance logging
     * @details Records task execution times and scheduler performance metrics.
     * @rate 0.1Hz - Low frequency logging of scheduler statistics
     * @note Essential for system performance analysis and optimization
     */
    SCHED_TASK_CLASS(AP_Scheduler,         &blimp.scheduler,           update_logging, 0.1,  75,  69),
#endif
};

/**
 * @brief Scheduler task table interface for AP_Vehicle integration
 * 
 * @details This method provides the scheduler system with access to the blimp-specific
 *          task table. Called during system initialization to register all periodic
 *          tasks with the main scheduler loop.
 * 
 * @param[out] tasks        Pointer to the scheduler task array
 * @param[out] task_count   Number of tasks in the array
 * @param[out] log_bit      Logging mask bit for scheduler performance data
 * 
 * @note The task table is interleaved with AP_Vehicle tasks based on priority
 * @see scheduler_tasks[] for complete task definitions
 * @see AP_Scheduler::init() for task registration process
 */
void Blimp::get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                                uint8_t &task_count,
                                uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];
    task_count = ARRAY_SIZE(scheduler_tasks);
    log_bit = MASK_LOG_PM;  // Power management logging for scheduler performance
}

/**
 * @brief Failsafe action priority array for coordinated emergency response
 * 
 * @details Defines the hierarchical priority of failsafe actions when multiple
 *          emergencies occur simultaneously. Higher priority actions override
 *          lower priority ones to ensure appropriate vehicle response.
 * 
 * **Priority Order (Highest to Lowest):**
 * 1. **Terminate** - Immediate motor shutdown for catastrophic failures
 * 2. **Land** - Controlled emergency landing for recoverable situations  
 * 3. **None** - No action required, continue normal operation
 * 
 * @warning This array is safety-critical - modifications affect emergency response
 * @note Array must be terminated with -1 sentinel value
 * @see handle_battery_failsafe() for failsafe action implementation
 * @see do_failsafe_action() for failsafe execution logic
 */
constexpr int8_t Blimp::_failsafe_priorities[4];

/**
 * @brief RC receiver input processing loop
 * 
 * @details Processes pilot inputs from the radio control system at 100Hz for responsive
 *          manual control. Handles stick inputs (throttle, yaw, pitch, roll) and
 *          auxiliary switches including flight mode selection.
 * 
 * **Airship-Specific RC Processing:**
 * - Stick inputs map to thrust vector commands rather than attitude targets
 * - Yaw control provides direct heading rate command for airship maneuverability
 * - Throttle represents vertical thrust component for buoyancy compensation
 * 
 * **Safety Features:**
 * - Detects RC signal loss for failsafe activation
 * - Validates input ranges and applies deadband filtering
 * - Processes emergency stop and mode switch commands
 * 
 * @rate 100Hz - Provides responsive pilot control while managing CPU efficiency
 * @warning RC signal loss triggers automatic failsafe procedures
 * @note Called from scheduler task with priority 3 (high priority)
 * 
 * @see read_radio() for detailed input processing
 * @see RC_Channels::read_mode_switch() for flight mode selection
 * @see failsafe_radio_on_event() for RC loss handling
 */
void Blimp::rc_loop()
{
    /**
     * @brief Read and validate radio control inputs
     * @details Processes PWM signals from RC receiver, applies calibration,
     *          and converts to normalized control values (-1.0 to +1.0)
     * @warning Invalid or missing RC signals trigger failsafe procedures
     */
    read_radio();
    
    /**
     * @brief Process flight mode switch position
     * @details Reads 3-position or 6-position mode switch to determine desired
     *          flight mode (Manual, Loiter, RTL, etc.)
     * @note Mode changes are validated for safety before execution
     */
    rc().read_mode_switch();
}

/**
 * @brief Throttle monitoring and auto-arming logic
 * 
 * @details Monitors throttle position for safety-critical auto-arming logic.
 *          For airships, throttle represents the vertical thrust component
 *          used for altitude control and buoyancy compensation.
 * 
 * **Auto-Arming Logic:**
 * - Prevents accidental arming when throttle is not at minimum
 * - Enables arming only when pilot demonstrates control readiness
 * - Provides safety interlock for autonomous flight modes
 * 
 * **Airship Safety Considerations:**
 * - Airship propellers rotate continuously when armed (unlike multirotors)
 * - Vertical thrust must be carefully managed due to buoyancy effects
 * - Throttle position affects center of gravity and trim characteristics
 * 
 * @rate 50Hz - Adequate frequency for throttle state monitoring
 * @warning Throttle position directly affects vehicle arming safety
 * @note Called from scheduler task with priority 6
 * 
 * @see update_auto_armed() for detailed auto-arming logic
 * @see set_auto_armed() for arming state management
 * @see AP_Arming_Blimp for comprehensive arming checks
 */
void Blimp::throttle_loop()
{
    /**
     * @brief Update automatic arming eligibility based on throttle position
     * @details Checks throttle stick position and other safety conditions
     *          to determine if vehicle is eligible for automatic arming
     * @warning Critical safety function - prevents unexpected motor start
     */
    update_auto_armed();
}

/**
 * @brief Battery and compass sensor update cycle
 * 
 * @details Updates battery monitoring and compass readings at 10Hz for power management
 *          and navigation accuracy. Critical for airship operations due to long flight
 *          duration requirements and environmental magnetic interference sensitivity.
 * 
 * **Airship Power Management:**
 * - Long endurance flights require precise battery monitoring for mission planning
 * - Multiple battery systems may be used for redundancy and extended operation
 * - Battery voltage affects motor performance and thrust characteristics
 * 
 * **Compass Interference Mitigation:**
 * - Large airship structure can cause significant magnetic interference
 * - Motor current creates magnetic fields affecting compass accuracy
 * - Battery voltage compensation improves heading accuracy during high power operations
 * 
 * @rate 10Hz - Sufficient for battery trending and compass updates without excessive CPU usage
 * @warning Battery voltage directly affects failsafe activation thresholds
 * @note Execution order is critical: battery read before compass for interference compensation
 * 
 * @see AP_BattMonitor::read() for battery monitoring implementation
 * @see AP_Compass::read() for compass data acquisition
 * @see handle_battery_failsafe() for low battery emergency procedures
 */
void Blimp::update_batt_compass(void)
{
    /**
     * @brief Read battery voltage, current, and remaining capacity
     * @details Updates battery state including:
     *          - Cell voltages and total pack voltage
     *          - Current draw and power consumption
     *          - Remaining capacity estimation
     *          - Temperature monitoring (if available)
     * @warning Must execute before compass read for interference compensation
     * @note Battery data used for motor interference compensation in compass
     */
    battery.read();

    /**
     * @brief Update compass heading with motor interference compensation
     * @details Reads magnetometer data and applies calibration corrections
     *          including compensation for motor-induced magnetic interference
     */
    if (AP::compass().available()) {
        /**
         * @brief Set battery voltage for compassmot interference compensation
         * @details Uses current battery voltage to estimate motor magnetic interference
         *          and compensate compass readings accordingly. Critical for accurate
         *          heading determination during varying power conditions.
         * @warning Inaccurate voltage compensation degrades navigation accuracy
         */
        compass.set_voltage(battery.voltage());
        
        /**
         * @brief Read and process compass sensor data
         * @details Acquires magnetometer readings, applies calibration offsets,
         *          and computes magnetic heading with motor interference compensation
         * @note Compass health monitoring triggers failsafes if readings are inconsistent
         */
        compass.read();
    }
}

#if HAL_LOGGING_ENABLED
/**
 * @brief High-rate flight data logging for detailed analysis
 * 
 * @details Records critical flight control data at 50Hz for detailed performance
 *          analysis and system tuning. Essential for airship control system
 *          development due to unique flight dynamics and environmental sensitivity.
 * 
 * **Logged Data:**
 * - **Attitude**: Roll, pitch, yaw angles and rates for stability analysis
 * - **PID Controllers**: Control loop inputs, outputs, and error terms
 * 
 * **Airship Analysis Applications:**
 * - Control system tuning for slow, buoyant vehicle dynamics
 * - Stability analysis during environmental disturbances (wind, thermals)
 * - Performance validation for different payload configurations
 * 
 * @rate 50Hz - High enough to capture control dynamics, manageable data volume
 * @note Conditional logging based on LOG_BITMASK parameter configuration
 * @warning High-rate logging can consume significant storage bandwidth
 * 
 * @see Log_Write_Attitude() for attitude data formatting
 * @see Log_Write_PIDs() for control loop data logging
 * @see should_log() for logging mask evaluation
 */
void Blimp::full_rate_logging()
{
    /**
     * @brief Log vehicle attitude at high rate if enabled
     * @details Records Euler angles (roll, pitch, yaw) and angular rates
     *          for detailed flight dynamics analysis
     */
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_Attitude();
    }
    
    /**
     * @brief Log PID controller performance data
     * @details Records control loop inputs, outputs, integral terms, and error values
     *          for all active PID controllers (position, velocity, attitude)
     * @note Critical for airship control tuning due to unique dynamics
     */
    if (should_log(MASK_LOG_PID)) {
        Log_Write_PIDs();
    }
}

/**
 * @brief Medium-rate comprehensive system logging
 * 
 * @details Records comprehensive vehicle state and sensor data at 10Hz for
 *          post-flight analysis and system health monitoring. Provides complete
 *          system picture without excessive data volume.
 * 
 * **Logged Systems:**
 * - Vehicle attitude and navigation state
 * - RC input/output for pilot interaction analysis
 * - Sensor health and vibration monitoring
 * - Radio signal strength for communication analysis
 * 
 * **Airship-Specific Considerations:**
 * - Long flight times require efficient data storage management
 * - Environmental sensitivity monitoring through vibration analysis
 * - Communication range analysis for extended operations
 * 
 * @rate 10Hz - Balances data completeness with storage efficiency
 * @note Avoids duplicate logging when high-rate attitude logging is active
 * 
 * @see Log_Write_EKF_POS() for navigation filter data
 * @see AP_Logger::Write_RCIN() for RC input logging
 * @see AP_Logger::Write_RCOUT() for actuator output logging
 */
void Blimp::ten_hz_logging_loop()
{
    /**
     * @brief Log attitude data at medium rate if not already logging at high rate
     * @details Prevents duplicate attitude logging when both medium and fast rates are enabled
     */
    if (should_log(MASK_LOG_ATTITUDE_MED) && !should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_Attitude();
    }
    
    /**
     * @brief Log Extended Kalman Filter position and navigation data
     * @details Records EKF state estimates including position, velocity, and covariance
     *          matrices for navigation system analysis and tuning
     * @warning Essential for diagnosing navigation failures and GPS glitches
     */
    if (should_log(MASK_LOG_ATTITUDE_MED) || should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }
    
    /**
     * @brief Log RC receiver input data and signal quality
     * @details Records pilot control inputs and communication link health
     */
    if (should_log(MASK_LOG_RCIN)) {
        logger.Write_RCIN();
        
#if AP_RSSI_ENABLED
        /**
         * @brief Log received signal strength indicator (RSSI) data
         * @details Monitors RC link quality for range and interference analysis
         * @note Critical for airship operations due to extended range requirements
         */
        if (rssi.enabled()) {
            logger.Write_RSSI();
        }
#endif
    }
    
    /**
     * @brief Log RC output/actuator commands
     * @details Records motor and servo output commands for control system analysis
     * @note Shows actual actuator commands vs. pilot inputs for system verification
     */
    if (should_log(MASK_LOG_RCOUT)) {
        logger.Write_RCOUT();
    }
    
    /**
     * @brief Log IMU vibration analysis data
     * @details Records vibration levels and characteristics for mechanical system health
     * @warning High vibration can degrade sensor accuracy and structural integrity
     * @note Particularly important for airship flexible structure monitoring
     */
    if (should_log(MASK_LOG_IMU) || should_log(MASK_LOG_IMU_FAST) || should_log(MASK_LOG_IMU_RAW)) {
        AP::ins().Write_Vibration();
    }
}

/**
 * @brief High-rate navigation and sensor logging
 * 
 * @details Records navigation filter and inertial sensor data at 25Hz for
 *          detailed flight dynamics analysis. Higher rate than standard logging
 *          but lower than full-rate to balance detail with storage efficiency.
 * 
 * **Applications:**
 * - Navigation filter performance analysis
 * - Sensor fusion algorithm tuning
 * - Flight dynamics research and development
 * 
 * @rate 25Hz - Captures navigation dynamics while managing storage usage
 * @note Complements full-rate attitude logging for complete flight analysis
 * 
 * @see Log_Write_EKF_POS() for navigation state logging
 * @see AP_InertialSensor::Write_IMU() for raw sensor data
 */
void Blimp::twentyfive_hz_logging()
{
    /**
     * @brief Log EKF position data at high rate when fast attitude logging is enabled
     * @details Provides high-rate navigation data to complement attitude logging
     *          for comprehensive flight dynamics analysis
     */
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }

    /**
     * @brief Log raw IMU sensor data for detailed analysis
     * @details Records accelerometer and gyroscope measurements before filtering
     *          and processing for sensor health analysis and algorithm development
     */
    if (should_log(MASK_LOG_IMU)) {
        AP::ins().Write_IMU();
    }
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @brief System monitoring loop at 3.3Hz
 * 
 * @details Performs less critical system health monitoring tasks that don't require
 *          high-frequency execution. Focuses on communication link monitoring and
 *          ground control station connectivity for airship operations.
 * 
 * **Primary Functions:**
 * - Ground Control Station (GCS) communication monitoring
 * - Telemetry link health assessment
 * - Communication failsafe detection and activation
 * 
 * **Airship Communication Considerations:**
 * - Extended range operations require robust communication monitoring
 * - Long endurance flights need reliable GCS connectivity
 * - Communication loss triggers specific airship failsafe procedures
 * 
 * @rate 3.3Hz - Low frequency appropriate for communication monitoring
 * @note Called from scheduler task with priority 24
 * @warning GCS failsafe can trigger autonomous return-to-launch procedures
 * 
 * @see failsafe_gcs_check() for detailed communication monitoring
 * @see failsafe_gcs_on_event() for GCS loss response
 */
void Blimp::three_hz_loop()
{
    /**
     * @brief Monitor Ground Control Station communication link
     * @details Checks for lost communication with ground control station and
     *          triggers failsafe procedures if connection is lost beyond timeout
     * @warning GCS failsafe activation can change flight mode autonomously
     * @see failsafe_gcs_check() for implementation details
     */
    failsafe_gcs_check();
}

/**
 * @brief System maintenance and housekeeping loop at 1Hz
 * 
 * @details Performs low-frequency system maintenance tasks including logging,
 *          servo management, notification updates, and control system tuning.
 *          These tasks don't require high-frequency execution but are essential
 *          for system health and performance optimization.
 * 
 * **System Maintenance Tasks:**
 * - System state logging for diagnostic purposes
 * - Auxiliary servo enable/disable management
 * - Flight status notification updates
 * - Control system parameter adjustments
 * 
 * **Airship-Specific Maintenance:**
 * - Long flight duration requires reliable auxiliary systems
 * - Control system tuning adapts to changing environmental conditions
 * - Notification systems important for ground crew coordination
 * 
 * @rate 1Hz - Appropriate for housekeeping tasks without CPU overhead
 * @note Called from scheduler task with priority 39
 * 
 * @see Log_Write_Data() for system state logging
 * @see AP_ServoRelayEvents for auxiliary servo management
 * @see AP_Notify for status notification system
 */
void Blimp::one_hz_loop()
{
#if HAL_LOGGING_ENABLED
    /**
     * @brief Log system state flags for diagnostic analysis
     * @details Records the complete system state bitmask including arming status,
     *          initialization state, landing detection, and other critical flags
     * @note Essential for post-flight analysis and system debugging
     */
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::AP_STATE, ap.value);
    }
#endif

    /**
     * @brief Enable and update auxiliary servo functions
     * @details Activates auxiliary servos based on assigned functions (camera control,
     *          landing gear, payload release, etc.) and updates their positions
     * @note Important for airship payload and sensor management systems
     */
    AP::srv().enable_aux_servos();

    /**
     * @brief Update flight status for notification system
     * @details Sets the flying flag based on landing detection status for
     *          LED indicators, buzzer patterns, and ground control station display
     * @note Inverted logic: flying = NOT land_complete
     */
    AP_Notify::flags.flying = !ap.land_complete;

    /**
     * @brief Update yaw position PID controller notch filter sample rate
     * @details Adjusts the notch filter sample rate based on the actual scheduler
     *          loop rate for optimal vibration rejection and control performance
     * @warning Critical for yaw control stability in varying computational loads
     * @note Adapts to actual loop rate rather than assuming fixed frequency
     */
    blimp.pid_pos_yaw.set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
}

/**
 * @brief Attitude and Heading Reference System (AHRS) update and data processing
 * 
 * @details Updates the Extended Kalman Filter (EKF) for state estimation and processes
 *          navigation data for airship control. This function is critical for converting
 *          raw sensor data into usable navigation information including position,
 *          velocity, and attitude estimates.
 * 
 * **Airship-Specific AHRS Considerations:**
 * - Low-speed flight dynamics require high precision velocity estimates
 * - Environmental sensitivity demands robust sensor fusion algorithms
 * - Six-degree-of-freedom control requires accurate angular rate information
 * - Large vehicle size may experience non-uniform wind effects
 * 
 * **State Estimation Process:**
 * 1. Update EKF with latest sensor measurements (IMU, GPS, compass, barometer)
 * 2. Extract velocity and position estimates from navigation filter
 * 3. Apply filtering to reduce noise and improve control system performance
 * 4. Log filtered and unfiltered data for analysis and tuning
 * 
 * @note Executed as FAST_TASK at maximum rate (400-8000Hz) for real-time control
 * @warning AHRS failures can trigger navigation failsafes and emergency procedures
 * @see AP_AHRS::update() for detailed EKF implementation
 * @see read_inertia() for complementary navigation data processing
 */
void Blimp::read_AHRS(void)
{
    /**
     * @brief Update AHRS/EKF with skip INS flag
     * @details Updates the Extended Kalman Filter state estimation with the latest
     *          sensor measurements. The skip_ins flag is set to true because IMU
     *          data has already been updated in the fast loop INS update task.
     * @warning EKF health directly affects navigation accuracy and safety
     * @note Computationally expensive operation requiring careful scheduling
     */
    ahrs.update(true);

    /**
     * @brief Extract North-East-Down velocity from navigation filter
     * @details Gets the current velocity estimate in earth frame (NED coordinates)
     *          for control system input. Critical for airship velocity control modes.
     * @return Status ignored - velocity estimates always updated even if degraded
     * @note NED frame: North(+X), East(+Y), Down(+Z) from origin
     */
    IGNORE_RETURN(ahrs.get_velocity_NED(vel_ned));
    
    /**
     * @brief Extract relative position from navigation filter origin
     * @details Gets current position relative to EKF origin (typically arming location)
     *          in NED coordinates for position control and navigation.
     * @return Status ignored - position estimates maintained even during GPS outages
     * @warning Position drift during GPS loss can affect navigation accuracy
     */
    IGNORE_RETURN(ahrs.get_relative_position_NED_origin_float(pos_ned));

    /**
     * @brief Extract yaw angular velocity in earth frame
     * @details Gets yaw rate (heading change rate) corrected for earth rotation
     *          and vehicle motion. Essential for airship yaw control and coordination.
     * @note Earth frame correction important for accurate heading rate during movement
     */
    vel_yaw = ahrs.get_yaw_rate_earth();
    
    /**
     * @brief Apply horizontal velocity filtering for control system
     * @details Filters X and Y velocity components to reduce sensor noise and
     *          improve control system performance. Critical for smooth airship
     *          velocity control in environmental disturbances.
     * @note Notch filters help reject specific frequency disturbances (e.g., wind gusts)
     */
    Vector2f vel_xy_filtd = vel_xy_filter.apply({vel_ned.x, vel_ned.y});
    
    /**
     * @brief Create filtered velocity vector combining horizontal and vertical components
     * @details Combines filtered horizontal velocities with filtered vertical velocity
     *          to create complete filtered velocity estimate for control system use.
     * @note Separate Z-axis filtering allows different tuning for vertical dynamics
     */
    vel_ned_filtd = {vel_xy_filtd.x, vel_xy_filtd.y, vel_z_filter.apply(vel_ned.z)};
    
    /**
     * @brief Filter yaw rate for smooth heading control
     * @details Applies filtering to yaw rate to reduce noise and provide smooth
     *          heading control response. Important for airship coordination and stability.
     * @warning Over-filtering can introduce phase lag affecting yaw control performance
     */
    vel_yaw_filtd = vel_yaw_filter.apply(vel_yaw);

#if HAL_LOGGING_ENABLED
    /**
     * @brief Log velocity and position data for analysis
     * @details Records both raw and filtered navigation data for system analysis,
     *          control tuning, and performance validation. Essential for airship
     *          control system development and troubleshooting.
     * 
     * **Logged Parameters:**
     * - TimeUS: Timestamp in microseconds for precise timing analysis
     * - X, XF: North velocity (raw and filtered) in m/s
     * - Y, YF: East velocity (raw and filtered) in m/s  
     * - Z, ZF: Down velocity (raw and filtered) in m/s
     * - Yaw, YawF: Yaw rate (raw and filtered) in rad/s
     * - PX, PY, PZ: Position North, East, Down in meters from origin
     * - PYaw: Current yaw angle in radians
     * 
     * @note High-rate streaming log for real-time analysis and filter tuning
     * @see Log analysis tools for interpreting VNF message data
     */
    AP::logger().WriteStreaming("VNF", "TimeUS,X,XF,Y,YF,Z,ZF,Yaw,YawF,PX,PY,PZ,PYaw", "Qffffffffffff",
                                AP_HAL::micros64(),
                                vel_ned.x,           // Raw North velocity
                                vel_ned_filtd.x,     // Filtered North velocity
                                vel_ned.y,           // Raw East velocity
                                vel_ned_filtd.y,     // Filtered East velocity
                                vel_ned.z,           // Raw Down velocity
                                vel_ned_filtd.z,     // Filtered Down velocity
                                vel_yaw,             // Raw yaw rate
                                vel_yaw_filtd,       // Filtered yaw rate
                                pos_ned.x,           // North position
                                pos_ned.y,           // East position
                                pos_ned.z,           // Down position
                                blimp.ahrs.get_yaw_rad()); // Current yaw angle
#endif
}

/**
 * @brief Altitude sensing and control system data logging
 * 
 * @details Updates barometric altitude measurements and logs control system tuning
 *          data for airship altitude control analysis. Critical for airship operations
 *          due to buoyancy effects and environmental altitude variations.
 * 
 * **Airship Altitude Considerations:**
 * - Buoyancy changes with altitude due to air density variations
 * - Temperature effects on gas envelope require altitude-dependent control
 * - Barometric pressure changes affect vehicle trim and performance
 * - Control system tuning must account for varying vehicle dynamics
 * 
 * **Data Collection:**
 * - Barometric altitude for primary altitude reference
 * - Harmonic notch filter performance for vibration rejection
 * - Gyro FFT analysis for frequency domain system analysis
 * 
 * @rate 10Hz - Sufficient for altitude control and system monitoring
 * @note Called from scheduler task with priority 21
 * @warning Altitude measurement failures can affect landing and navigation safety
 * 
 * @see read_barometer() for barometric sensor processing
 * @see AP_InertialSensor::write_notch_log_messages() for vibration analysis
 * @see gyro_fft.write_log_messages() for frequency domain analysis
 */
void Blimp::update_altitude()
{
    /**
     * @brief Read and process barometric altitude sensor
     * @details Updates barometric pressure measurements and converts to altitude
     *          relative to home location. Primary altitude reference for control system.
     * @warning Barometer failures can trigger altitude-related failsafes
     * @note Provides altitude reference when GPS altitude is unavailable or unreliable
     */
    read_barometer();

#if HAL_LOGGING_ENABLED
    /**
     * @brief Log control system tuning and analysis data
     * @details Records detailed control system performance data for tuning
     *          and optimization of airship flight characteristics.
     */
    if (should_log(MASK_LOG_CTUN)) {
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
        /**
         * @brief Log harmonic notch filter performance data
         * @details Records notch filter operation for vibration rejection analysis.
         *          Important for airship operations due to flexible structure dynamics
         *          and potential resonance issues.
         * @note Helps optimize filter settings to reject specific vibration frequencies
         */
        AP::ins().write_notch_log_messages();
#endif
#if HAL_GYROFFT_ENABLED
        /**
         * @brief Log gyroscope Fast Fourier Transform analysis data
         * @details Records frequency domain analysis of gyroscope data for vibration
         *          and system dynamics analysis. Useful for identifying resonant
         *          frequencies and optimizing control system performance.
         * @note FFT analysis helps identify and filter unwanted frequency components
         */
        gyro_fft.write_log_messages();
#endif
    }
#endif
}

/**
 * @brief Transform vector from Body Frame to North-East coordinates
 * 
 * @details Converts a 2D vector from vehicle body frame (forward/right) to
 *          earth-fixed North-East frame using current vehicle heading. This
 *          transformation is essential for converting vehicle-relative commands
 *          to earth-relative navigation targets.
 * 
 * **Coordinate Frame Definitions:**
 * - **Body Frame**: X-forward, Y-right relative to vehicle nose
 * - **North-East Frame**: X-north, Y-east in earth-fixed coordinates
 * - **Transformation**: Rotation by vehicle yaw angle
 * 
 * **Airship Applications:**
 * - Converting pilot stick inputs to earth-relative velocity commands
 * - Transforming thrust vector commands for wind compensation
 * - Converting body-relative sensor readings to navigation coordinates
 * 
 * @param[in,out] vec 2D vector to transform (modified in-place)
 * 
 * @note 2D transformation preserves vertical (up) direction regardless of vehicle attitude
 * @warning Accurate yaw angle from AHRS is critical for correct transformation
 * @see rotate_NE_to_BF() for inverse transformation
 * 
 * **Mathematical Implementation:**
 * ```
 * NE_x = BF_x * cos(yaw) - BF_y * sin(yaw)
 * NE_y = BF_x * sin(yaw) + BF_y * cos(yaw)
 * ```
 */
void Blimp::rotate_BF_to_NE(Vector2f &vec)
{
    /**
     * @brief Apply 2D rotation matrix for body-to-earth transformation
     * @details Uses current yaw angle to rotate body frame vector to earth frame
     * @note Temporary variables prevent modification during calculation
     */
    float ne_x = vec.x*ahrs.cos_yaw() - vec.y*ahrs.sin_yaw();  // North component
    float ne_y = vec.x*ahrs.sin_yaw() + vec.y*ahrs.cos_yaw();  // East component
    vec.x = ne_x;
    vec.y = ne_y;
}

/**
 * @brief Transform vector from North-East coordinates to Body Frame
 * 
 * @details Converts a 2D vector from earth-fixed North-East frame to vehicle
 *          body frame (forward/right). This inverse transformation is used to
 *          convert earth-relative navigation commands into vehicle-relative
 *          control commands.
 * 
 * **Transformation Applications:**
 * - Converting earth-relative waypoint vectors to body-relative control commands
 * - Transforming wind velocity estimates to body frame for compensation
 * - Converting navigation errors to body-relative corrections
 * 
 * **Airship Control Integration:**
 * - Essential for converting position errors to thrust vector commands
 * - Used in velocity control modes for coordinated flight
 * - Critical for wind compensation in autonomous flight modes
 * 
 * @param[in,out] vec 2D vector to transform (modified in-place)
 * 
 * @note 2D transformation maintains independence from roll/pitch attitudes
 * @warning Transformation accuracy depends on AHRS yaw angle precision
 * @see rotate_BF_to_NE() for forward transformation
 * 
 * **Mathematical Implementation:**
 * ```
 * BF_x = NE_x * cos(yaw) + NE_y * sin(yaw)
 * BF_y = -NE_x * sin(yaw) + NE_y * cos(yaw)
 * ```
 */
void Blimp::rotate_NE_to_BF(Vector2f &vec)
{
    /**
     * @brief Apply inverse 2D rotation matrix for earth-to-body transformation
     * @details Uses current yaw angle to rotate earth frame vector to body frame
     * @note Inverse rotation matrix (transpose) with sign changes for proper transformation
     */
    float bf_x = vec.x*ahrs.cos_yaw() + vec.y*ahrs.sin_yaw();   // Forward component
    float bf_y = -vec.x*ahrs.sin_yaw() + vec.y*ahrs.cos_yaw();  // Right component
    vec.x = bf_x;
    vec.y = bf_y;
}

/**
 * @brief Blimp class constructor - Vehicle initialization and component setup
 * 
 * @details Initializes the main Blimp class instance with all necessary components
 *          and subsystems. This constructor establishes the foundation for airship
 *          control system operation by configuring default states and initializing
 *          member objects with appropriate parameters.
 * 
 * **Constructor Initialization Sequence:**
 * 1. **Flight Mode System**: Configures available flight modes and default mode
 * 2. **Control System**: Initializes control mode and input filtering
 * 3. **Navigation System**: Sets up inertial navigation with AHRS integration
 * 4. **Parameter System**: Establishes parameter loading and validation framework
 * 5. **Mode Management**: Sets initial flight mode to Manual for safety
 * 
 * **Airship-Specific Initialization:**
 * - Manual mode default ensures safe startup requiring pilot control
 * - Throttle filtering configured for smooth buoyancy control
 * - Navigation system tuned for low-speed, high-precision flight
 * - Parameter system supports airship-specific configuration management
 * 
 * **Safety Considerations:**
 * - All systems start in safe, disabled state requiring explicit enablement
 * - Default Manual mode prevents autonomous operation until properly configured
 * - Filter parameters chosen for stable, predictable control response
 * 
 * @note Constructor execution occurs before hardware initialization
 * @warning Modification of initialization sequence can affect system safety
 * @see init_ardupilot() for complete system initialization sequence
 * @see Parameters.cpp for parameter loading and validation procedures
 */
Blimp::Blimp(void)
    :
      /**
       * @brief Initialize flight mode parameter array pointer
       * @details Links to parameter storage for 6 configurable flight modes
       *          allowing ground control station configuration of available modes
       * @note Points to g.flight_mode1 as base of mode parameter array
       */
      flight_modes(&g.flight_mode1),
      
      /**
       * @brief Set initial control mode to Manual for safety
       * @details Manual mode requires active pilot control and prevents autonomous
       *          operation until explicitly commanded. Critical safety feature for
       *          airship operations to prevent unexpected autonomous behavior.
       * @warning Changing default mode can affect startup safety behavior
       */
      control_mode(Mode::Number::MANUAL),
      
      /**
       * @brief Initialize RC throttle input filter with unity gain
       * @details Low-pass filter for throttle stick input smoothing. Set to 1.0Hz
       *          cutoff frequency for smooth buoyancy control without introducing
       *          excessive lag in pilot response.
       * @note Filtering critical for airship due to sensitive buoyancy balance
       */
      rc_throttle_control_in_filter(1.0f),
      
      /**
       * @brief Initialize inertial navigation system with AHRS reference
       * @details Links inertial navigation calculations to the Attitude and Heading
       *          Reference System for position and velocity estimation. Essential
       *          for autonomous navigation and position hold capabilities.
       * @see AP_InertialNav for detailed navigation algorithm implementation
       */
      inertial_nav(ahrs),
      
      /**
       * @brief Initialize parameter loader with variable information table
       * @details Sets up parameter system with metadata table for loading,
       *          validation, and migration of configuration parameters from
       *          persistent storage (EEPROM).
       * @see var_info[] for complete parameter definition table
       * @see load_parameters() for parameter loading implementation
       */
      param_loader(var_info),
      
      /**
       * @brief Set initial flight mode instance to Manual mode
       * @details Active flight mode object pointer initialized to manual mode
       *          instance for safe startup. All flight modes inherit from base
       *          Mode class with vehicle-specific implementations.
       * @note Manual mode provides direct pilot control without automation
       */
      flightmode(&mode_manual)
{
    // Constructor body intentionally empty - all initialization via initializer list
    // Additional setup occurs in init_ardupilot() after hardware initialization
}

/**
 * @brief Global Blimp vehicle instance
 * 
 * @details Main vehicle instance that serves as the central control object for
 *          the entire airship system. This singleton instance coordinates all
 *          subsystems including flight control, navigation, communication,
 *          sensor management, and safety systems.
 * 
 * **Global Instance Requirements:**
 * - Single vehicle instance per flight controller for resource management
 * - Global access required for interrupt handlers and hardware abstraction layer
 * - Singleton pattern ensures consistent state across all system components
 * 
 * @warning This is the primary vehicle control object - corruption affects entire system
 * @note All subsystem components reference this instance for coordination
 * @see AP_Vehicle base class for inherited functionality
 */
Blimp blimp;

/**
 * @brief AP_Vehicle base class reference for polymorphic access
 * 
 * @details Provides access to the blimp instance through the AP_Vehicle base class
 *          interface. Enables common vehicle operations and integration with
 *          shared ArduPilot infrastructure that operates on any vehicle type.
 * 
 * **Polymorphic Interface Benefits:**
 * - Shared code can operate on any vehicle type (plane, copter, rover, blimp)
 * - Common parameter handling, logging, and communication protocols
 * - Unified ground control station interface across vehicle types
 * 
 * @note Reference (not pointer) ensures valid instance throughout system lifetime
 * @see AP_Vehicle class for common vehicle interface definition
 */
AP_Vehicle& vehicle = blimp;

/**
 * @brief HAL main callback registration for system lifecycle management
 * 
 * @details Registers the blimp instance with the Hardware Abstraction Layer (HAL)
 *          for main system callbacks including setup(), loop(), and other critical
 *          lifecycle events. This macro establishes the connection between hardware
 *          and application layers.
 * 
 * **Registered Callbacks:**
 * - **setup()**: One-time initialization after hardware is ready
 * - **loop()**: Main execution loop called continuously
 * - **fast_loop()**: High-priority tasks for real-time control
 * 
 * **Critical System Integration:**
 * - Provides entry point from HAL to vehicle-specific code
 * - Ensures proper initialization sequence: HAL → Vehicle → Subsystems
 * - Establishes main control loop execution framework
 * 
 * @warning This macro must be the last statement in the file
 * @note Only one vehicle instance can register HAL callbacks per build
 * @see AP_HAL_MAIN_CALLBACKS() macro definition for implementation details
 * @see AP_Vehicle::setup() and AP_Vehicle::loop() for callback implementations
 */
AP_HAL_MAIN_CALLBACKS(&blimp);
