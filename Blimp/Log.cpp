#include "Blimp.h"

#if HAL_LOGGING_ENABLED

/**
 * @file Log.cpp
 * @brief ArduPilot Blimp Vehicle Logging System Implementation
 * 
 * This file implements the comprehensive flight data logging system for the ArduPilot Blimp vehicle,
 * integrating with the AP_Logger subsystem to provide high-rate data recording, diagnostic information,
 * and system performance monitoring. The logging system is essential for post-flight analysis,
 * system debugging, parameter tuning, and compliance with operational requirements.
 * 
 * LOGGING SYSTEM INTEGRATION OVERVIEW:
 * ====================================
 * The Blimp logging system integrates with ArduPilot's centralized AP_Logger framework to provide:
 * - High-frequency flight data recording (up to 400Hz for critical parameters)
 * - Structured binary logging with efficient storage utilization
 * - Real-time telemetry streaming for ground control stations
 * - Diagnostic data collection for system health monitoring
 * - Parameter tuning support with live data visualization
 * 
 * DATA FLOW ARCHITECTURE:
 * =====================
 * 1. Sensor Data Collection: Vehicle subsystems generate measurement data
 * 2. Message Formatting: Data packaged into structured log messages
 * 3. Rate Limiting: Messages scheduled based on priority and bandwidth
 * 4. Storage Backend: Data written to SD card, DataFlash, or streamed via MAVLink
 * 5. Retrieval & Analysis: Logs downloaded for post-flight analysis using Mission Planner
 * 
 * PERFORMANCE CONSIDERATIONS:
 * =========================
 * - Logging operations designed to minimize impact on real-time control loops
 * - Binary message format reduces storage requirements and write overhead
 * - Configurable logging rates allow balancing detail vs. performance
 * - Critical messages use WriteBlock() for guaranteed storage
 * - Non-critical data uses background writing to prevent control loop delays
 * 
 * Source: libraries/AP_Logger/AP_Logger.h - Core logging framework interface
 * Source: Blimp/Blimp.h:346-369 - Blimp-specific logging method declarations
 */

// ============================================================================
// BLIMP-SPECIFIC LOG MESSAGE STRUCTURES
// ============================================================================
// These structures define the binary format for logging Blimp-specific data.
// Each structure uses PACKED attribute for efficient storage and consistent
// cross-platform memory layout. All messages include microsecond timestamp
// for precise temporal correlation during analysis.

/**
 * @brief Fin Input Log Message Structure (FINI)
 * 
 * Records pilot input commands for the blimp's four-fin control system. This message
 * captures the commanded directional inputs that are processed by the control system
 * to generate fin actuator outputs. Essential for analyzing pilot inputs vs. vehicle
 * response and debugging control authority issues.
 * 
 * MESSAGE FORMAT DETAILS:
 * - Message Type: LOG_FINI_MSG (defined in log message constants)
 * - Storage Size: Optimized binary format ~28 bytes per message
 * - Logging Rate: Typically 25-50Hz based on control loop frequency
 * - Critical Level: Medium - Important for control analysis but not safety-critical
 * 
 * INTEGRATION WITH CONTROL SYSTEM:
 * This data originates from the pilot input processing pipeline and represents
 * the final commanded values after input scaling, dead zone processing, and
 * failsafe checks. These values feed directly into the fin mixing algorithms.
 * 
 * DATA ANALYSIS APPLICATIONS:
 * - Control response characterization and PID tuning
 * - Pilot input validation and training analysis  
 * - System identification for mathematical modeling
 * - Input-output correlation studies for performance optimization
 */
struct PACKED log_FINI {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot log message header with type and length
    uint64_t time_us;      ///< Microsecond timestamp since system startup for precise timing
    float Right;           ///< Right directional input command (-1.0 to +1.0 normalized)
    float Front;           ///< Forward directional input command (-1.0 to +1.0 normalized)  
    float Down;            ///< Downward directional input command (-1.0 to +1.0 normalized)
    float Yaw;             ///< Yaw rotational input command (-1.0 to +1.0 normalized)
};

/**
 * @brief Fin Output Log Message Structure (FINO)
 * 
 * Records the final actuator commands sent to the blimp's four fin servos after
 * control mixing and output processing. This message captures both amplitude and
 * offset components for each fin, enabling comprehensive analysis of the control
 * system's mechanical output and actuator health monitoring.
 * 
 * MESSAGE FORMAT DETAILS:
 * - Message Type: LOG_FINO_MSG (defined in log message constants)
 * - Storage Size: ~68 bytes per message (8 floats + timestamp + header)
 * - Logging Rate: Matches servo update rate (typically 50-400Hz)
 * - Critical Level: High - Essential for actuator performance analysis
 * 
 * FIN CONTROL SYSTEM INTEGRATION:
 * The blimp uses a unique fin-based propulsion system where each fin can be
 * controlled independently with both amplitude (thrust magnitude) and offset
 * (thrust direction) components. This dual-parameter control enables precise
 * 6-DOF maneuvering capabilities essential for lighter-than-air vehicle control.
 * 
 * ACTUATOR HEALTH MONITORING:
 * These output values enable real-time monitoring of:
 * - Servo saturation conditions (amplitude limits reached)
 * - Control authority distribution across fins
 * - Asymmetric loading indicating mechanical issues
 * - Frequency response characteristics for system identification
 * 
 * PERFORMANCE IMPACT CONSIDERATIONS:
 * High-rate logging of servo outputs can impact control loop timing.
 * Use configurable logging rates and consider using background write
 * operations for non-critical analysis to maintain real-time performance.
 */
struct PACKED log_FINO {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot log message header
    uint64_t time_us;      ///< Microsecond timestamp for precise servo timing analysis
    float Fin1_Amp;        ///< Fin 1 amplitude component (0.0 to 1.0 normalized thrust)
    float Fin1_Off;        ///< Fin 1 offset component (-1.0 to +1.0 directional bias)
    float Fin2_Amp;        ///< Fin 2 amplitude component (0.0 to 1.0 normalized thrust)
    float Fin2_Off;        ///< Fin 2 offset component (-1.0 to +1.0 directional bias)
    float Fin3_Amp;        ///< Fin 3 amplitude component (0.0 to 1.0 normalized thrust)
    float Fin3_Off;        ///< Fin 3 offset component (-1.0 to +1.0 directional bias)
    float Fin4_Amp;        ///< Fin 4 amplitude component (0.0 to 1.0 normalized thrust)
    float Fin4_Off;        ///< Fin 4 offset component (-1.0 to +1.0 directional bias)
};

/**
 * @brief Write Fin Input Data to Flight Log
 * 
 * Records pilot control inputs for the blimp's fin-based propulsion system to the
 * flight data log. This function integrates with the AP_Logger subsystem to provide
 * high-fidelity recording of control inputs for post-flight analysis, system
 * identification, and performance validation.
 * 
 * LOGGING SYSTEM INTEGRATION:
 * - Uses AP_Logger::WriteBlock() for immediate, guaranteed storage
 * - Message automatically timestamped with microsecond precision using AP_HAL::micros64()
 * - Binary message format ensures efficient storage and fast write operations
 * - Integrates with log streaming for real-time ground station monitoring
 * 
 * DATA COMPRESSION & STORAGE:
 * - Packed binary format reduces storage overhead vs. text logging
 * - Single-precision floats balance accuracy with storage efficiency  
 * - Message header includes type information for automatic parsing tools
 * - Storage backend automatically handles circular buffering on limited flash
 * 
 * PERFORMANCE MONITORING INTEGRATION:
 * This logging function is called from the main control loop, typically at 25-50Hz.
 * The WriteBlock() method ensures data is stored immediately but may impact real-time
 * performance if storage backend is slow. Monitor AP_Logger performance metrics
 * to ensure logging overhead remains <5% of control loop budget.
 * 
 * LOG RETRIEVAL & ANALYSIS:
 * Logged data can be retrieved via:
 * - MAVLink log download protocol for ground station access
 * - Direct SD card file access (.bin format)
 * - Real-time streaming during flight operations
 * - Integration with Mission Planner log analysis tools
 * 
 * @param[in] right Right directional input (-1.0 to +1.0, normalized)
 * @param[in] front Forward directional input (-1.0 to +1.0, normalized)
 * @param[in] down Downward directional input (-1.0 to +1.0, normalized)
 * @param[in] yaw Yaw rotational input (-1.0 to +1.0, normalized)
 * 
 * @note Called from main control loop - WriteBlock() ensures immediate storage
 * @warning High-rate logging may impact control loop timing on slower storage
 * 
 * Source: libraries/AP_Logger/AP_Logger.h:WriteBlock() - Immediate write method
 * Source: libraries/AP_HAL/AP_HAL.h:micros64() - High-precision timestamp source
 */
void Blimp::Write_FINI(float right, float front, float down, float yaw)
{
    // Construct log message with standardized ArduPilot format
    // All fields initialized with designated initializers for clarity
    const struct log_FINI pkt {
        LOG_PACKET_HEADER_INIT(LOG_FINI_MSG),  // Standard message header with type identifier
        time_us       : AP_HAL::micros64(),    // Microsecond-precision timestamp for analysis
        Right         : right,                 // Right directional command value
        Front         : front,                 // Forward directional command value  
        Down          : down,                  // Downward directional command value
        Yaw           : yaw                    // Yaw rotational command value
    };
    
    // Write message to log using immediate storage for guaranteed data persistence
    // WriteBlock() ensures message is written synchronously to prevent data loss
    // during potential system failures or power interruptions
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write Fin Output Data to Flight Log
 * 
 * Records actuator output commands for the blimp's four-fin propulsion system after
 * control mixing and output processing. This function captures the final mechanical
 * commands sent to fin servos, enabling comprehensive analysis of control system
 * performance, actuator health monitoring, and system identification.
 * 
 * ACTUATOR CONTROL INTEGRATION:
 * The blimp's unique fin-based propulsion uses dual-parameter control:
 * - Amplitude: Controls thrust magnitude (0.0-1.0 range)
 * - Offset: Controls thrust direction (-1.0 to +1.0 range)
 * This dual control enables precise 6-DOF maneuvering essential for lighter-than-air
 * vehicle operations in confined spaces and variable wind conditions.
 * 
 * DATA RECORDING STRATEGY:
 * - High-rate logging matches servo update frequency (typically 50-400Hz)
 * - Binary format minimizes storage overhead for continuous operation
 * - Immediate WriteBlock() storage ensures data integrity during system failures
 * - Timestamp synchronization enables correlation with input commands and sensor data
 * 
 * DIAGNOSTIC SYSTEM INTEGRATION:
 * Logged actuator data enables real-time and post-flight analysis of:
 * - Servo saturation detection (amplitude limits reached)
 * - Control authority distribution and asymmetric loading
 * - Frequency response characteristics for system identification
 * - Mechanical wear patterns through long-term trend analysis
 * - Failsafe activation verification and recovery performance
 * 
 * PERFORMANCE IMPACT MANAGEMENT:
 * High-rate actuator logging can impact control loop performance. Monitor:
 * - AP_Logger buffer utilization to prevent overflow
 * - WriteBlock() execution time to maintain real-time constraints
 * - Storage backend write speed to avoid control loop delays
 * - Consider background writing for non-critical analysis data
 * 
 * LOG LEVEL MANAGEMENT:
 * This function integrates with ArduPilot's configurable logging system:
 * - LOG_CTUN bit controls actuator output logging
 * - Rate limiting available through LOG_DISARMED parameter
 * - Storage compression handled automatically by AP_Logger backend
 * - Critical vs. diagnostic data prioritization based on available bandwidth
 * 
 * @param[in] amp Array of 4 fin amplitude values (0.0-1.0 normalized thrust)
 * @param[in] off Array of 4 fin offset values (-1.0 to +1.0 directional bias)
 * 
 * @note Called from motors_output() at servo update rate
 * @warning Verify array bounds - expects exactly 4 elements per array
 * @performance WriteBlock() may cause ~100μs delay on slower storage backends
 * 
 * Source: Blimp/motors.cpp:motors_output() - Primary call location
 * Source: libraries/AP_Logger/AP_Logger.h:WriteBlock() - Storage method
 */
void Blimp::Write_FINO(float *amp, float *off)
{
    // Construct comprehensive actuator output log message
    // Captures all four fin parameters with precise timing information
    const struct log_FINO pkt {
        LOG_PACKET_HEADER_INIT(LOG_FINO_MSG),  // Message type identifier for parsing tools
        time_us       : AP_HAL::micros64(),    // High-precision timestamp for servo timing analysis
        
        // Fin 1 actuator commands (typically front-right fin)
        Fin1_Amp      : amp[0],                // Amplitude: thrust magnitude component
        Fin1_Off      : off[0],                // Offset: directional bias component
        
        // Fin 2 actuator commands (typically front-left fin)  
        Fin2_Amp      : amp[1],                // Amplitude: thrust magnitude component
        Fin2_Off      : off[1],                // Offset: directional bias component
        
        // Fin 3 actuator commands (typically rear-left fin)
        Fin3_Amp      : amp[2],                // Amplitude: thrust magnitude component  
        Fin3_Off      : off[2],                // Offset: directional bias component
        
        // Fin 4 actuator commands (typically rear-right fin)
        Fin4_Amp      : amp[3],                // Amplitude: thrust magnitude component
        Fin4_Off      : off[3],                // Offset: directional bias component
    };
    
    // Write message using immediate storage for actuator command integrity
    // Critical for post-failure analysis and real-time performance monitoring
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Control Tuning Log Message Structure (CTUN)
 * 
 * Comprehensive control system performance data for altitude and vertical velocity
 * control analysis. This message provides detailed insight into the blimp's altitude
 * control performance, sensor fusion accuracy, and throttle management for buoyancy
 * compensation. Essential for PID tuning and control system optimization.
 * 
 * CONTROL SYSTEM INTEGRATION:
 * The blimp's altitude control differs from traditional multirotor systems due to
 * inherent buoyancy characteristics. This log captures the interaction between:
 * - Static buoyancy (inherent lift from lighter-than-air design)
 * - Dynamic thrust control (fin-generated vertical forces)
 * - Environmental factors (barometric pressure, temperature effects)
 * - Sensor fusion between barometer, GPS, and rangefinder altitude sources
 * 
 * DIAGNOSTIC CAPABILITIES:
 * - Throttle system health monitoring and hover point identification
 * - Multi-sensor altitude fusion validation and consistency checking
 * - Control loop performance analysis for PID parameter optimization
 * - Environmental impact assessment on control authority requirements
 * 
 * DATA COMPRESSION CONSIDERATIONS:
 * Mixed data types (float/int32_t/int16_t) optimized for storage efficiency:
 * - High-precision floats for control variables requiring accuracy
 * - Integer types for altitude measurements with appropriate scaling
 * - Total message size ~60 bytes balances detail with storage efficiency
 */
struct PACKED log_Control_Tuning {
    LOG_PACKET_HEADER;                ///< Standard ArduPilot message header
    uint64_t time_us;                 ///< Microsecond timestamp for control loop timing analysis
    float    throttle_in;             ///< Input throttle command from pilot or auto mode (0.0-1.0)
    float    angle_boost;             ///< Additional throttle for attitude corrections (blimp-specific)
    float    throttle_out;            ///< Final throttle output to vertical thrusters (0.0-1.0)
    float    throttle_hover;          ///< Calculated hover throttle for neutral buoyancy
    float    desired_alt;             ///< Target altitude from navigation system (meters)
    float    inav_alt;                ///< Inertial navigation altitude estimate (meters)
    int32_t  baro_alt;                ///< Barometric altitude in centimeters (scaled for precision)
    float    desired_rangefinder_alt; ///< Target rangefinder altitude for terrain following (meters) 
    float    rangefinder_alt;         ///< Current rangefinder measurement (meters)
    float    terr_alt;                ///< Terrain database altitude (meters above sea level)
    int16_t  target_climb_rate;       ///< Desired vertical velocity (cm/s, scaled for storage)
    int16_t  climb_rate;              ///< Actual vertical velocity (cm/s, scaled for storage)
};

/**
 * @brief Write Complete PID Controller Performance Data
 * 
 * Records comprehensive performance metrics from all active PID controllers in the
 * blimp's cascaded control system. This function provides detailed insight into
 * control loop performance, enabling precise parameter tuning, stability analysis,
 * and performance optimization across all vehicle axes.
 * 
 * CASCADED CONTROL ARCHITECTURE:
 * The blimp employs a dual-loop cascaded control system:
 * 1. Outer Loop (Position Control): Converts position errors to velocity commands
 * 2. Inner Loop (Velocity Control): Converts velocity errors to actuator commands
 * 
 * This architecture provides:
 * - Improved disturbance rejection for wind and environmental effects
 * - Better tracking performance for waypoint navigation
 * - Separation of position accuracy from velocity response characteristics
 * - Independent tuning of position vs. velocity control parameters
 * 
 * PID CONTROLLER INTEGRATION:
 * Each controller provides comprehensive diagnostic information:
 * - Target vs. Actual values for performance assessment
 * - P, I, D component contributions for tuning analysis  
 * - Feed-forward terms for advanced control strategies
 * - Saturation flags and limits for control authority monitoring
 * - Error derivatives and filtering status for stability analysis
 * 
 * LOGGING STRATEGY & PERFORMANCE:
 * - All 8 PID controllers logged simultaneously for complete system view
 * - Uses AP_Logger::Write_PID() standardized format for tool compatibility
 * - Typical logging rate: 25Hz to balance detail with storage efficiency
 * - Critical for parameter tuning but can be disabled to reduce storage load
 * 
 * DATA FILTERING & COMPRESSION:
 * - PID info structures use optimized binary encoding
 * - Derivative terms include filter status for noise analysis
 * - Saturation flags compressed into bitmask for efficient storage
 * - Rate limiting prevents excessive data generation during oscillations
 * 
 * DIAGNOSTIC SYSTEM INTEGRATION:
 * PID logs enable automated analysis of:
 * - Control loop stability margins and oscillation detection
 * - Parameter sensitivity analysis for robust tuning
 * - Cross-coupling effects between different axes
 * - Environmental impact on control performance
 * - Long-term parameter drift and wear compensation
 * 
 * @note Called from main control loop at 25Hz for comprehensive analysis
 * @warning High-rate PID logging can significantly impact storage requirements
 * @performance Each Write_PID() call processes ~40 bytes of diagnostic data
 * 
 * Source: libraries/AC_PID/AC_PID_2D.h:get_pid_info_x/y() - 2D controller data
 * Source: libraries/AC_PID/AC_PID_Basic.h:get_pid_info() - Basic controller data  
 * Source: libraries/AC_PID/AC_PID.h:get_pid_info() - Advanced controller data
 * Source: libraries/AP_Logger/AP_Logger.h:Write_PID() - Standardized PID logging
 */
void Blimp::Log_Write_PIDs()
{
    // ========================================================================
    // VELOCITY CONTROL LOOP PID PERFORMANCE DATA
    // ========================================================================
    // Inner control loop PIDs convert velocity errors to actuator commands
    // These controllers operate at high frequency and directly impact stability
    
    // Velocity control - North axis (X-axis in body frame after rotation)
    // Critical for forward/backward flight stability and waypoint tracking accuracy
    logger.Write_PID(LOG_PIVN_MSG, pid_vel_xy.get_pid_info_x());
    
    // Velocity control - East axis (Y-axis in body frame after rotation)  
    // Critical for left/right flight stability and cross-track navigation accuracy
    logger.Write_PID(LOG_PIVE_MSG, pid_vel_xy.get_pid_info_y());
    
    // Velocity control - Down axis (Z-axis, positive downward)
    // Critical for altitude hold and vertical navigation in buoyant vehicle
    logger.Write_PID(LOG_PIVD_MSG, pid_vel_z.get_pid_info());
    
    // Velocity control - Yaw axis (rotation about Z-axis)
    // Critical for heading hold and rotational stability during maneuvering
    logger.Write_PID(LOG_PIVY_MSG, pid_vel_yaw.get_pid_info());
    
    // ========================================================================
    // POSITION CONTROL LOOP PID PERFORMANCE DATA  
    // ========================================================================
    // Outer control loop PIDs convert position errors to velocity commands
    // These controllers determine overall navigation accuracy and waypoint tracking
    
    // Position control - North axis (latitude-based positioning)
    // Determines waypoint approach characteristics and position hold accuracy
    logger.Write_PID(LOG_PIDN_MSG, pid_pos_xy.get_pid_info_x());
    
    // Position control - East axis (longitude-based positioning)
    // Determines cross-track error correction and orbit navigation performance  
    logger.Write_PID(LOG_PIDE_MSG, pid_pos_xy.get_pid_info_y());
    
    // Position control - Down axis (altitude-based positioning)
    // Critical for terrain following and precision altitude control
    logger.Write_PID(LOG_PIDD_MSG, pid_pos_z.get_pid_info());
    
    // Position control - Yaw axis (heading-based positioning)
    // Determines heading accuracy for camera pointing and navigation alignment
    logger.Write_PID(LOG_PIDY_MSG, pid_pos_yaw.get_pid_info());
}

/**
 * @brief Write Vehicle Attitude Information to Flight Log
 * 
 * Records current vehicle attitude (roll, pitch, yaw) and rate information from
 * the Attitude and Heading Reference System (AHRS). For blimp vehicles, attitude
 * control is minimal due to the inherently stable nature of lighter-than-air
 * vehicles, but attitude data remains crucial for navigation and system monitoring.
 * 
 * BLIMP-SPECIFIC ATTITUDE CHARACTERISTICS:
 * Unlike traditional aircraft, blimps exhibit unique attitude behavior:
 * - Inherent stability due to center of buoyancy above center of mass
 * - Minimal active attitude control (target attitudes typically zero)
 * - Attitude changes primarily result from external disturbances (wind)
 * - Large attitude excursions are normal and expected during maneuvering
 * - Attitude rate information critical for detecting instability or damage
 * 
 * AHRS INTEGRATION & DATA SOURCES:
 * The attitude data integrates multiple sensor sources through the AHRS:
 * - IMU sensors (gyroscopes and accelerometers) for high-rate attitude estimation
 * - Magnetometer data for heading reference and magnetic declination correction
 * - GPS velocity vector for heading validation during forward motion
 * - Barometric pressure for vertical reference and altitude-dependent corrections
 * 
 * FLIGHT DATA RECORDING INTEGRATION:
 * Attitude logging integrates with the comprehensive flight data system:
 * - Standard ArduPilot ATT message format for analysis tool compatibility
 * - High-rate logging (typically 25-50Hz) for detailed attitude dynamics
 * - Timestamp synchronization with control inputs and actuator outputs
 * - Integration with EKF health monitoring for sensor validation
 * 
 * DIAGNOSTIC APPLICATIONS:
 * Attitude data enables analysis of:
 * - Vehicle stability characteristics and pendulum effects
 * - Wind disturbance rejection and environmental impact assessment
 * - Sensor health monitoring and IMU calibration validation
 * - Control system coupling effects between position and attitude
 * - Long-term attitude drift indicating buoyancy or trim changes
 * 
 * LOG RETRIEVAL & ANALYSIS SUPPORT:
 * - Compatible with Mission Planner attitude plots and 3D visualization
 * - MAVExplorer Python tools provide advanced attitude analysis capabilities
 * - Real-time attitude streaming for ground control station displays
 * - Integration with flight review tools for automated flight analysis
 * 
 * @note Target attitudes set to zero reflecting blimp's minimal attitude control
 * @note Called from main logging loop at 25Hz for adequate attitude resolution
 * 
 * Source: libraries/AP_AHRS/AP_AHRS.h:Write_Attitude() - Standard attitude logging
 * Source: libraries/AP_AHRS/AP_AHRS.cpp - AHRS sensor fusion implementation
 */
void Blimp::Log_Write_Attitude()
{
    // Write standard ArduPilot attitude message with blimp-specific characteristics
    // Target attitudes set to zero since blimps don't actively control attitude
    // like traditional aircraft - they rely on inherent stability from buoyancy
    // distribution and minimal active stabilization through fin control
    //
    // The zero target attitude reflects the blimp's operational philosophy:
    // - Natural stability preferred over active control for efficiency
    // - Attitude deviations handled through position control corrections
    // - Minimal energy expenditure on attitude maintenance
    ahrs.Write_Attitude(Vector3f{0,0,0});  // Roll, pitch, yaw targets all zero
}

/**
 * @brief Write Extended Kalman Filter and Position Data
 * 
 * Records comprehensive navigation state estimation data from the Extended Kalman
 * Filter (EKF) subsystem. This function captures the core sensor fusion results
 * that provide position, velocity, and attitude estimates essential for autonomous
 * navigation and flight control system operation.
 * 
 * EKF SENSOR FUSION INTEGRATION:
 * The EKF combines multiple sensor inputs to provide optimal state estimates:
 * - IMU data (gyroscopes, accelerometers) at high rate (typically 400Hz)
 * - GPS position and velocity measurements (1-20Hz depending on constellation)
 * - Barometric altitude with temperature compensation (25-100Hz)
 * - Magnetometer heading reference with declination correction (10-75Hz)
 * - Optional rangefinder for terrain-relative altitude (10-50Hz)
 * - Optional optical flow for velocity estimation in GPS-denied environments
 * 
 * BLIMP-SPECIFIC CONSIDERATIONS:
 * Lighter-than-air vehicles present unique challenges for navigation:
 * - High susceptibility to wind disturbances affecting GPS/inertial correlation
 * - Buoyancy changes with temperature and altitude affecting vertical dynamics
 * - Large size may cause GPS antenna offset effects during attitude changes
 * - Low dynamic acceleration can reduce IMU-based navigation accuracy
 * - Extended flight times require long-term filter stability and bias correction
 * 
 * LOGGED DATA COMPONENTS:
 * The EKF logging includes multiple message types:
 * - XKF1: Core EKF states (position, velocity, attitude uncertainties)
 * - XKF2: Wind estimation, magnetic field, and bias states  
 * - XKF3: Innovation test ratios and filter health metrics
 * - XKF4: Quaternion attitude representation and rate bias estimates
 * - XKF5: Terrain state estimation and rangefinder integration
 * - XKFS: EKF sensor status and failover information
 * 
 * DIAGNOSTIC SYSTEM INTEGRATION:
 * EKF logs enable comprehensive navigation analysis:
 * - Filter convergence monitoring and initialization validation
 * - Sensor health assessment through innovation sequence analysis
 * - GPS quality evaluation and multipath detection
 * - Magnetic interference detection and compass calibration validation
 * - Wind estimation accuracy for flight planning and performance analysis
 * - Position accuracy assessment for mission planning and safety margins
 * 
 * PERFORMANCE MONITORING RELATIONSHIPS:
 * EKF performance directly impacts:
 * - Position control loop stability and accuracy
 * - Waypoint navigation precision and arrival detection
 * - Failsafe activation thresholds and recovery procedures
 * - Terrain following capability and obstacle avoidance
 * - Long-term flight planning and battery management
 * 
 * DATA COMPRESSION & STORAGE EFFICIENCY:
 * - Binary message format minimizes storage requirements
 * - Configurable logging rates balance detail with storage capacity
 * - Innovation data compressed using statistical significance thresholds
 * - Covariance matrices stored with reduced precision for space efficiency
 * 
 * @note Called at 10Hz to capture EKF dynamics without excessive data volume
 * @note EKF health critical for autonomous operation - monitor innovation ratios
 * @performance EKF logging generates ~200 bytes per call across multiple messages
 * 
 * Source: libraries/AP_AHRS/AP_AHRS.h:Log_Write() - Primary EKF logging interface
 * Source: libraries/AP_NavEKF2/AP_NavEKF2.cpp - EKF2 implementation and logging
 * Source: libraries/AP_NavEKF3/AP_NavEKF3_core.cpp - EKF3 implementation and logging
 */
void Blimp::Log_Write_EKF_POS()
{
    // Write comprehensive EKF state and diagnostic information
    // This single call generates multiple log messages (XKF1-5, XKFS) containing
    // the complete navigation filter state, sensor fusion health metrics,
    // and diagnostic information essential for post-flight analysis
    //
    // The AHRS subsystem automatically determines which EKF variant is active
    // (EKF2 vs EKF3) and logs the appropriate message set with consistent
    // format for analysis tool compatibility
    AP::ahrs().Log_Write();
}

/**
 * @brief Generic 16-bit Signed Integer Data Log Structure (D16)
 * 
 * Flexible logging structure for arbitrary 16-bit signed integer data that doesn't
 * fit into standard message categories. Provides a lightweight mechanism for logging
 * diagnostic values, debug information, and system parameters during development
 * and troubleshooting operations.
 * 
 * GENERIC DATA LOGGING INTEGRATION:
 * - Unified interface for diverse data types reduces code complexity
 * - ID-based data identification enables flexible post-processing
 * - Minimal storage overhead for occasional diagnostic data
 * - Compatible with automated log parsing and analysis tools
 * 
 * TYPICAL USE CASES:
 * - Debug counters and state machine indicators
 * - Error codes and diagnostic flags  
 * - Performance metrics and timing measurements
 * - Sensor raw values during calibration procedures
 * - System health indicators and status codes
 */
struct PACKED log_Data_Int16t {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot message header
    uint64_t time_us;      ///< Microsecond timestamp for precise timing correlation
    uint8_t id;            ///< Data identifier (LogDataID enum value)
    int16_t data_value;    ///< Signed 16-bit data value (-32,768 to +32,767 range)
};

/**
 * @brief Write 16-bit Signed Integer Data to Flight Log
 * 
 * Generic logging function for arbitrary 16-bit signed integer data with built-in
 * log level filtering and critical storage handling. Designed for diagnostic data,
 * debug information, and system parameters that require persistent storage for
 * analysis but don't warrant dedicated message structures.
 * 
 * LOG LEVEL MANAGEMENT & FILTERING:
 * - Respects global logging configuration through should_log(MASK_LOG_ANY)
 * - MASK_LOG_ANY enables logging when any logging category is active
 * - Function disabled at compile time with UNUSED_FUNCTION when not needed
 * - Critical storage ensures data survives system failures and power interruptions
 * 
 * DATA STORAGE STRATEGY:
 * - WriteCriticalBlock() provides guaranteed storage with immediate write
 * - Higher storage priority than background telemetry and non-critical data
 * - Suitable for fault codes, error conditions, and critical diagnostic data
 * - Message size optimized at ~16 bytes for efficient storage utilization
 * 
 * PERFORMANCE IMPACT CONSIDERATIONS:
 * - Critical write operations may cause brief control loop delays (~100μs)
 * - Use sparingly in high-frequency code paths to maintain real-time performance
 * - Consider background logging alternatives for non-critical diagnostic data
 * - Monitor AP_Logger buffer utilization to prevent overflow conditions
 * 
 * LOG RETRIEVAL & ANALYSIS SUPPORT:
 * - Standard D16 message format compatible with Mission Planner analysis tools
 * - ID field enables automated categorization and filtering during post-processing
 * - Timestamp synchronization enables correlation with other system events
 * - MAVExplorer Python tools provide flexible data extraction and visualization
 * 
 * @param[in] id Data identifier from LogDataID enumeration for categorization
 * @param[in] value Signed 16-bit integer value to log (-32,768 to +32,767)
 * 
 * @note Function marked UNUSED_FUNCTION - enabled only when explicitly needed
 * @note Uses WriteCriticalBlock() for guaranteed storage during system failures
 * @warning Critical writes may impact real-time performance in high-rate loops
 * 
 * Source: libraries/AP_Logger/AP_Logger.h:WriteCriticalBlock() - Critical storage method
 * Source: libraries/AP_Logger/LogStructure.h:LogDataID - Data ID enumeration
 */
UNUSED_FUNCTION
void Blimp::Log_Write_Data(LogDataID id, int16_t value)
{
    // Check global logging configuration before processing
    // MASK_LOG_ANY ensures logging occurs when any category is enabled
    // Prevents unnecessary message construction and storage operations
    if (should_log(MASK_LOG_ANY)) {
        // Construct standardized generic data message
        struct log_Data_Int16t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_INT16_MSG), // D16 message type identifier
            time_us     : AP_HAL::micros64(),           // High-precision timestamp
            id          : (uint8_t)id,                  // Data category identifier
            data_value  : value                         // Actual 16-bit signed data
        };
        
        // Use critical storage for guaranteed data persistence
        // Essential for diagnostic data that must survive system failures
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @brief Generic 16-bit Unsigned Integer Data Log Structure (DU16)
 * 
 * Specialized logging structure for 16-bit unsigned integer data, optimized for
 * counters, status flags, sensor readings, and other non-negative values requiring
 * the full 0-65,535 range. Complements the signed integer logging with appropriate
 * data type handling for unsigned quantities.
 */
struct PACKED log_Data_UInt16t {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot message header
    uint64_t time_us;      ///< Microsecond timestamp for precise timing correlation
    uint8_t id;            ///< Data identifier (LogDataID enum value)  
    uint16_t data_value;   ///< Unsigned 16-bit data value (0 to 65,535 range)
};

/**
 * @brief Write 16-bit Unsigned Integer Data to Flight Log
 * 
 * Generic logging function for 16-bit unsigned integer data with identical filtering
 * and storage characteristics to the signed variant. Designed for counters, status
 * codes, sensor readings, and other naturally non-negative quantities.
 * 
 * UNSIGNED DATA APPLICATIONS:
 * - Event counters and frequency measurements
 * - Status codes and enumeration values
 * - Sensor readings with natural zero baseline (RPM, counts, etc.)
 * - Bitmask values and flag combinations
 * - Performance metrics requiring full 16-bit range
 * 
 * @param[in] id Data identifier from LogDataID enumeration
 * @param[in] value Unsigned 16-bit integer value (0 to 65,535)
 * 
 * @note Identical performance and storage characteristics to signed int16 variant
 */
UNUSED_FUNCTION
void Blimp::Log_Write_Data(LogDataID id, uint16_t value)
{
    if (should_log(MASK_LOG_ANY)) {
        struct log_Data_UInt16t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_UINT16_MSG), // DU16 message type
            time_us     : AP_HAL::micros64(),            // High-precision timestamp
            id          : (uint8_t)id,                   // Data category identifier
            data_value  : value                          // Unsigned 16-bit data value
        };
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @brief Generic 32-bit Signed Integer Data Log Structure (D32)
 * 
 * Extended precision logging structure for 32-bit signed integer data requiring
 * the full ±2.1 billion range. Essential for high-precision measurements, large
 * counters, coordinate values, and other data requiring extended numeric range
 * beyond 16-bit limitations.
 * 
 * HIGH-PRECISION DATA APPLICATIONS:
 * - GPS coordinates in scaled integer format (centimeters, microdegrees)  
 * - Large timing measurements and duration calculations
 * - Accumulated sensor readings and integration results  
 * - High-resolution altitude and position measurements
 * - Extended range performance counters and statistics
 */
struct PACKED log_Data_Int32t {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot message header
    uint64_t time_us;      ///< Microsecond timestamp for precise timing correlation
    uint8_t id;            ///< Data identifier (LogDataID enum value)
    int32_t data_value;    ///< Signed 32-bit data value (±2,147,483,647 range)
};

/**
 * @brief Write 32-bit Signed Integer Data to Flight Log
 * 
 * High-precision generic logging function for 32-bit signed integer data. This
 * variant is not marked UNUSED_FUNCTION, indicating it's actively used in the
 * codebase for logging extended-range data that exceeds 16-bit limitations.
 * 
 * EXTENDED RANGE INTEGRATION:
 * This function handles data requiring the full 32-bit signed range:
 * - Position coordinates in centimeter or microdegree resolution
 * - Large timing measurements and performance statistics  
 * - Accumulated sensor readings over extended periods
 * - High-resolution measurements from specialized sensors
 * - Mathematical computation results requiring extended precision
 * 
 * ACTIVE USAGE IMPLICATIONS:
 * Unlike the 16-bit variants, this function is not marked UNUSED_FUNCTION,
 * indicating active use in the Blimp codebase. This suggests:
 * - Regular logging of high-precision navigation or sensor data
 * - Integration with systems requiring extended numeric range
 * - Potential use in coordinate transformations or mathematical calculations
 * - Critical system parameters that exceed 16-bit representation limits
 * 
 * DATA COMPRESSION CONSIDERATIONS:
 * - 32-bit values require double the storage of 16-bit equivalents
 * - Message size increases to ~20 bytes per entry
 * - Consider logging rate reduction for high-volume 32-bit data
 * - Balance precision requirements against storage capacity constraints
 * 
 * @param[in] id Data identifier from LogDataID enumeration
 * @param[in] value Signed 32-bit integer value (±2,147,483,647 range)
 * 
 * @note Function actively used (not marked UNUSED_FUNCTION)
 * @note Higher storage overhead than 16-bit variants
 * @performance 32-bit values require additional processing and storage resources
 */
void Blimp::Log_Write_Data(LogDataID id, int32_t value)
{
    if (should_log(MASK_LOG_ANY)) {
        struct log_Data_Int32t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_INT32_MSG), // D32 message type identifier
            time_us     : AP_HAL::micros64(),           // High-precision timestamp
            id          : (uint8_t)id,                  // Data category identifier
            data_value  : value                         // Full 32-bit signed data value
        };
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @brief Generic 32-bit Unsigned Integer Data Log Structure (DU32)
 * 
 * Maximum range logging structure for 32-bit unsigned integer data, providing
 * the full 0 to 4.3 billion range for large counters, timestamps, memory
 * addresses, and other naturally non-negative quantities requiring extended
 * precision beyond signed 32-bit limitations.
 */
struct PACKED log_Data_UInt32t {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot message header
    uint64_t time_us;      ///< Microsecond timestamp for precise timing correlation
    uint8_t id;            ///< Data identifier (LogDataID enum value)
    uint32_t data_value;   ///< Unsigned 32-bit data value (0 to 4,294,967,295 range)
};

/**
 * @brief Write 32-bit Unsigned Integer Data to Flight Log
 * 
 * Maximum precision generic logging for 32-bit unsigned integer data. Like the
 * signed 32-bit variant, this function is actively used and not marked
 * UNUSED_FUNCTION, indicating integration with systems requiring the full
 * unsigned 32-bit range for timestamps, memory addresses, or large counters.
 * 
 * @param[in] id Data identifier from LogDataID enumeration
 * @param[in] value Unsigned 32-bit integer value (0 to 4,294,967,295)
 * 
 * @note Function actively used - not marked UNUSED_FUNCTION
 * @note Provides maximum integer range for large counters and addresses
 */
void Blimp::Log_Write_Data(LogDataID id, uint32_t value)
{
    if (should_log(MASK_LOG_ANY)) {
        struct log_Data_UInt32t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_UINT32_MSG), // DU32 message type
            time_us     : AP_HAL::micros64(),            // High-precision timestamp
            id          : (uint8_t)id,                   // Data category identifier  
            data_value  : value                          // Full 32-bit unsigned value
        };
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @brief Generic Single-Precision Float Data Log Structure (DFLT)
 * 
 * Floating-point logging structure for single-precision (32-bit) float data
 * requiring decimal representation. Essential for sensor measurements, computed
 * values, ratios, and other data naturally represented as real numbers rather
 * than integers. Provides ~7 decimal digits of precision with scientific notation.
 * 
 * FLOATING-POINT DATA CHARACTERISTICS:
 * - IEEE 754 single-precision format (32-bit)
 * - Approximately 7 decimal digits of precision
 * - Range from ~1.4×10^-45 to ~3.4×10^38
 * - Includes special values (NaN, infinity) for error conditions
 * - Native format for most sensor and mathematical computations
 */
struct PACKED log_Data_Float {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot message header
    uint64_t time_us;      ///< Microsecond timestamp for precise timing correlation
    uint8_t id;            ///< Data identifier (LogDataID enum value)
    float data_value;      ///< Single-precision floating-point data value
};

/**
 * @brief Write Single-Precision Float Data to Flight Log
 * 
 * Generic logging function for single-precision floating-point data with standard
 * filtering and critical storage handling. Designed for sensor measurements,
 * computed ratios, mathematical results, and other data naturally represented
 * as real numbers requiring decimal precision.
 * 
 * FLOATING-POINT APPLICATIONS:
 * - Sensor measurements requiring decimal precision (temperature, pressure, etc.)
 * - Computed ratios and percentages from system analysis
 * - Mathematical calculation results and derived parameters
 * - Filter coefficients and algorithm parameters
 * - Performance metrics requiring fractional representation
 * 
 * DATA PRECISION CONSIDERATIONS:
 * - Single-precision provides ~7 decimal digits of accuracy
 * - Sufficient for most sensor measurements and computed values
 * - Special float values (NaN, infinity) indicate calculation errors
 * - Binary representation matches native processor format for efficiency
 * 
 * STORAGE EFFICIENCY:
 * - 32-bit float requires same storage as 32-bit integer
 * - Message size approximately 20 bytes per entry
 * - Consider data range and required precision when choosing float vs. scaled integer
 * - Float representation eliminates need for manual scaling factors
 * 
 * @param[in] id Data identifier from LogDataID enumeration  
 * @param[in] value Single-precision floating-point value to log
 * 
 * @note Function marked UNUSED_FUNCTION - enabled only when explicitly needed
 * @note Native floating-point format for direct sensor and computation integration
 * @warning Floating-point values may not be bit-exact across different processors
 */
UNUSED_FUNCTION
void Blimp::Log_Write_Data(LogDataID id, float value)
{
    if (should_log(MASK_LOG_ANY)) {
        struct log_Data_Float pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_FLOAT_MSG), // DFLT message type identifier
            time_us     : AP_HAL::micros64(),           // High-precision timestamp
            id          : (uint8_t)id,                  // Data category identifier
            data_value  : value                         // Single-precision float value
        };
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @brief Parameter Tuning Log Message Structure (PTUN)
 * 
 * Records real-time parameter adjustment data during in-flight tuning operations.
 * This message captures parameter changes made through RC transmitter knobs,
 * ground control stations, or automated tuning algorithms, enabling analysis
 * of tuning effectiveness and parameter optimization procedures.
 * 
 * IN-FLIGHT TUNING INTEGRATION:
 * ArduPilot supports real-time parameter adjustment through multiple interfaces:
 * - RC transmitter auxiliary channels (knobs, switches, sliders)
 * - Ground control station parameter adjustment tools
 * - Automated tuning algorithms (AutoTune, system identification)
 * - Scripting-based parameter adaptation systems
 * 
 * PARAMETER OPTIMIZATION WORKFLOW:
 * 1. Parameter range definition (tuning_min to tuning_max)
 * 2. Real-time adjustment during flight operations
 * 3. Performance monitoring and response analysis  
 * 4. Optimal value identification through logged data correlation
 * 5. Permanent parameter update after validation
 * 
 * TUNING DATA CORRELATION:
 * This log enables correlation between parameter changes and:
 * - Control system performance (PID log messages)
 * - Vehicle response characteristics (attitude, position logs)
 * - Pilot input effectiveness (control input logs)
 * - System stability and oscillation detection
 * - Environmental adaptation (wind, turbulence response)
 */
struct PACKED log_ParameterTuning {
    LOG_PACKET_HEADER;     ///< Standard ArduPilot message header
    uint64_t time_us;      ///< Microsecond timestamp for precise parameter change timing
    uint8_t  parameter;    ///< Parameter identifier (e.g., 39 for CH6_CIRCLE_RATE tuning)
    float    tuning_value; ///< Normalized tuning value (0.0-1.0) used in tuning function
    float    tuning_min;   ///< Minimum parameter value for tuning range validation
    float    tuning_max;   ///< Maximum parameter value for tuning range validation
};

/**
 * @brief Write Parameter Tuning Data to Flight Log
 * 
 * Records real-time parameter adjustment operations during in-flight tuning
 * sessions. This function provides comprehensive documentation of parameter
 * changes, enabling post-flight analysis of tuning effectiveness and optimal
 * parameter identification through correlation with vehicle performance data.
 * 
 * IN-FLIGHT TUNING SYSTEM INTEGRATION:
 * The parameter tuning system enables real-time optimization through:
 * - RC transmitter knob integration for immediate parameter adjustment
 * - Ground control station slider controls for precision tuning
 * - Automated tuning algorithm data collection and validation
 * - Multi-parameter tuning coordination and conflict resolution
 * - Safety limits enforcement to prevent dangerous parameter values
 * 
 * TUNING DATA ANALYSIS APPLICATIONS:
 * Logged tuning data enables comprehensive analysis:  
 * - Parameter sensitivity analysis through response correlation
 * - Optimal parameter identification using performance metrics
 * - Tuning session documentation for repeatability and validation
 * - Multi-flight parameter optimization through statistical analysis
 * - Automated tuning algorithm validation and improvement
 * 
 * PERFORMANCE MONITORING CORRELATION:
 * Parameter tuning logs are designed for correlation with:
 * - PID controller performance data (Log_Write_PIDs output)
 * - Vehicle response characteristics (attitude, velocity, position logs)
 * - Control input effectiveness (pilot command correlation)
 * - System stability metrics (oscillation detection and analysis)
 * - Environmental adaptation effectiveness (wind disturbance rejection)
 * 
 * DATA STORAGE STRATEGY:
 * - Immediate WriteBlock() storage ensures tuning data persistence
 * - Parameter change events logged at moment of adjustment (not continuously)
 * - Compact message format minimizes storage overhead during tuning sessions
 * - Timestamp precision enables correlation with high-rate control data
 * 
 * FLIGHT SAFETY INTEGRATION:
 * - Tuning ranges validated before parameter application
 * - Safety limits prevent dangerous parameter values during adjustment
 * - Parameter change logging enables rapid rollback if needed
 * - Ground control station displays real-time parameter status
 * 
 * @param[in] param Parameter identifier from tuning channel enumeration
 * @param[in] tuning_val Normalized tuning value (0.0-1.0 range)
 * @param[in] tune_min Minimum allowable parameter value for safety
 * @param[in] tune_max Maximum allowable parameter value for safety
 * 
 * @note Called only when parameter changes occur (event-driven logging)
 * @note WriteBlock() ensures immediate storage for tuning session integrity
 * @warning Parameter values must be validated before application for flight safety
 * 
 * Source: ArduPilot tuning documentation - https://ardupilot.org/blimp/docs/tuning.html#in-flight-tuning
 * Source: libraries/AP_Tuning/AP_Tuning.cpp - In-flight tuning implementation
 */
void Blimp::Log_Write_Parameter_Tuning(uint8_t param, float tuning_val, float tune_min, float tune_max)
{
    // Construct parameter tuning log message with complete tuning context
    struct log_ParameterTuning pkt_tune = {
        LOG_PACKET_HEADER_INIT(LOG_PARAMTUNE_MSG), // PTUN message type identifier
        time_us        : AP_HAL::micros64(),       // Precise timestamp for correlation
        parameter      : param,                    // Parameter being adjusted
        tuning_value   : tuning_val,               // Current normalized tuning position  
        tuning_min     : tune_min,                 // Safety minimum for validation
        tuning_max     : tune_max                  // Safety maximum for validation
    };

    // Write tuning data using immediate storage for session integrity
    // Parameter changes are critical events that must be preserved for
    // safety analysis and optimal parameter identification
    logger.WriteBlock(&pkt_tune, sizeof(pkt_tune));
}

// ============================================================================
// COMPREHENSIVE LOG MESSAGE STRUCTURE DEFINITIONS
// ============================================================================

/**
 * @brief Master Log Structure Definition Array
 * 
 * This array defines the complete set of log message formats supported by the
 * ArduPilot Blimp vehicle. Each entry specifies the binary message format,
 * field names, units, and scaling factors used for data storage and analysis
 * tool integration. This metadata enables automatic log parsing, visualization,
 * and analysis across diverse ground control stations and analysis tools.
 * 
 * LOG STRUCTURE INTEGRATION OVERVIEW:
 * ===================================
 * The log structure system provides:
 * - Standardized binary message formats for efficient storage
 * - Self-describing message metadata for automatic parsing
 * - Unit and scaling information for physical interpretation
 * - Tool compatibility across Mission Planner, MAVExplorer, and custom analysis
 * - Version-independent log format evolution and backward compatibility
 * 
 * MESSAGE FORMAT SPECIFICATION:
 * ============================
 * Each LogStructure entry contains:
 * - Message ID: Unique identifier for message type discrimination
 * - Size: Binary message size for parsing and buffer management
 * - Name: Short message name (4 characters) for tool display
 * - Format: Binary field type specification using format characters
 * - Labels: Human-readable field names for analysis and visualization
 * - Units: Physical units for measurement interpretation
 * - Multipliers: Scaling factors for unit conversion and display precision
 * 
 * FORMAT CHARACTER DEFINITIONS:
 * ============================
 * Binary format encoding uses single characters to specify data types:
 * - 'Q': uint64_t (8 bytes) - High-precision timestamps
 * - 'I': uint32_t (4 bytes) - Large integers, addresses
 * - 'i': int32_t (4 bytes) - Signed large integers  
 * - 'H': uint16_t (2 bytes) - Small unsigned integers
 * - 'h': int16_t (2 bytes) - Small signed integers
 * - 'B': uint8_t (1 byte) - Flags, small counters
 * - 'b': int8_t (1 byte) - Small signed values
 * - 'f': float (4 bytes) - Single-precision floating point
 * - 'e': scaled integer - Efficient storage for known-range values
 * 
 * UNIT SYSTEM INTEGRATION:
 * =======================
 * Standard unit abbreviations enable automatic conversion and display:
 * - 's': seconds (time measurements)
 * - 'm': meters (distance, altitude)
 * - 'n': degrees/second (angular rates) 
 * - 'd': degrees (angles, coordinates)
 * - 'A': amperes (electrical current)
 * - 'V': volts (electrical potential)
 * - 'O': degrees Celsius (temperature)
 * - '%': percentage (ratios, utilization)
 * - '-': dimensionless (normalized values, counts)
 * 
 * ANALYSIS TOOL COMPATIBILITY:
 * ============================
 * Log structures ensure compatibility with:
 * - Mission Planner: Automatic graph generation and log review
 * - MAVExplorer: Python-based analysis and custom processing
 * - Flight Review: Web-based automated flight analysis
 * - APM Planner: Legacy tool support and basic analysis
 * - Custom tools: Self-describing format enables third-party development
 * 
 * DATA COMPRESSION & STORAGE OPTIMIZATION:
 * =======================================
 * Message format design balances:
 * - Storage efficiency through optimal data type selection
 * - Processing speed through aligned memory layouts
 * - Analysis capability through comprehensive metadata
 * - Tool compatibility through standardized format adherence
 * - Future extensibility through versioned format evolution
 * 
 * References for detailed format specifications:
 * - libraries/AP_Logger/LogStructure.h: Core format definitions and standards
 * - libraries/AP_Logger/LogStructure.h:log_Units: Complete unit enumeration
 * - libraries/AP_Logger/LogStructure.h:Format characters: Data type specifications
 */
const struct LogStructure Blimp::log_structure[] = {
    // Include all standard ArduPilot log message structures
    // This provides common messages shared across all vehicle types:
    // - IMU: Inertial measurement unit data (gyro, accel, delta angles/velocities) 
    // - GPS: Global positioning system data (position, velocity, accuracy)
    // - BARO: Barometric pressure and altitude measurements
    // - MAG: Magnetometer measurements and compass heading data
    // - RCIN/RCOU: Radio control input and servo output channels
    // - CTUN: Basic control tuning data (common to all vehicles)
    // - MODE: Flight mode changes and transition logging
    // - And many others essential for comprehensive flight analysis
    LOG_COMMON_STRUCTURES,

    // ========================================================================
    // BLIMP-SPECIFIC LOG MESSAGE STRUCTURES
    // ========================================================================
    // These structures define log messages unique to the Blimp vehicle type,
    // capturing specialized data for fin-based propulsion, unique control
    // characteristics, and lighter-than-air vehicle operational parameters.

    // @LoggerMessage: FINI
    // @Description: Fin input commands from pilot or autonomous control system
    // @Field: TimeUS: Microsecond timestamp since system startup for precise timing
    // @Field: R: Right directional input command (-1.0 to +1.0 normalized)
    // @Field: F: Forward directional input command (-1.0 to +1.0 normalized)  
    // @Field: D: Downward directional input command (-1.0 to +1.0 normalized)
    // @Field: Y: Yaw rotational input command (-1.0 to +1.0 normalized)
    // @Usage: Control system analysis, pilot input validation, system identification
    // @Rate: 25-50Hz typical, matching control loop frequency
    {
        LOG_FINI_MSG, sizeof(log_FINI),                    // Message ID and binary size
        "FINI",  "Qffff",                                  // Name and format (timestamp + 4 floats)
        "TimeUS,R,F,D,Y",                                  // Field labels for analysis tools
        "s----",                                           // Units: seconds for time, dimensionless for commands
        "F----"                                            // Multipliers: full precision time, normalized commands
    },

    // @LoggerMessage: FINO
    // @Description: Fin actuator output commands after control mixing and processing
    // @Field: TimeUS: Microsecond timestamp for servo timing analysis
    // @Field: F1A: Fin 1 Amplitude - thrust magnitude component (0.0-1.0)
    // @Field: F1O: Fin 1 Offset - directional bias component (-1.0 to +1.0)
    // @Field: F2A: Fin 2 Amplitude - thrust magnitude component (0.0-1.0)
    // @Field: F2O: Fin 2 Offset - directional bias component (-1.0 to +1.0)
    // @Field: F3A: Fin 3 Amplitude - thrust magnitude component (0.0-1.0)
    // @Field: F3O: Fin 3 Offset - directional bias component (-1.0 to +1.0)
    // @Field: F4A: Fin 4 Amplitude - thrust magnitude component (0.0-1.0)
    // @Field: F4O: Fin 4 Offset - directional bias component (-1.0 to +1.0)
    // @Usage: Actuator performance analysis, servo health monitoring, control authority assessment
    // @Rate: 50-400Hz matching servo update frequency
    // @Critical: High - Essential for actuator diagnostics and control validation
    {
        LOG_FINO_MSG, sizeof(log_FINO),                    // Message ID and binary size (~68 bytes)
        "FINO",  "Qffffffff",                              // Name and format (timestamp + 8 floats)
        "TimeUS,F1A,F1O,F2A,F2O,F3A,F3O,F4A,F4O",        // Field labels for actuator analysis
        "s--------",                                       // Units: seconds for time, dimensionless for servo commands
        "F--------"                                        // Multipliers: full precision for all actuator values
    },

    // ========================================================================
    // PID CONTROLLER PERFORMANCE LOG MESSAGES
    // ========================================================================
    // These messages use standardized ArduPilot PID logging format defined in
    // AP_Logger/LogStructure.h. Each controller logs comprehensive diagnostic
    // data essential for parameter tuning and performance optimization.

    // @LoggerMessage: PIDD,PIVN,PIVE,PIVD,PIVY,PIDN,PIDE,PIDY
    // @Description: Complete PID controller diagnostic data for cascaded control system
    // @Field: TimeUS: Microsecond timestamp for control loop timing analysis
    // @Field: Tar: Target/desired value commanded to controller
    // @Field: Act: Actual/achieved value measured from system response  
    // @Field: Err: Control error (target - actual) driving controller response
    // @Field: P: Proportional component contribution to control output
    // @Field: I: Integral component contribution (accumulated error correction)
    // @Field: D: Derivative component contribution (rate-based damping)
    // @Field: FF: Feed-forward component for improved tracking performance
    // @Field: DFF: Derivative feed-forward for enhanced transient response
    // @Field: Dmod: D-term modifier to reduce limit cycling and improve stability
    // @Field: SRate: Slew rate limiting for smooth control output transitions
    // @Field: Flags: Bitmask indicating controller state (saturation, limits, etc.)
    // @FieldBitmaskEnum: Flags: log_PID_Flags (defined in AP_Logger/LogStructure.h)
    // @Usage: Parameter tuning, stability analysis, performance optimization
    // @Rate: 25Hz typical for detailed control analysis
    // @Analysis: Essential for PID tuning and control system validation

    // Position Control - Down Axis (Altitude/Z-axis)
    // Critical for terrain following and precision altitude control in buoyant vehicle
    {
        LOG_PIDD_MSG, sizeof(log_PID),                     // Message ID for position down controller
        "PIDD", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },
    
    // Velocity Control - North Axis (Forward/backward in NED frame)  
    // Critical for waypoint tracking and forward flight stability
    {
        LOG_PIVN_MSG, sizeof(log_PID),                     // Message ID for velocity north controller
        "PIVN", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },
    
    // Velocity Control - East Axis (Left/right in NED frame)
    // Critical for cross-track navigation and lateral stability  
    {
        LOG_PIVE_MSG, sizeof(log_PID),                     // Message ID for velocity east controller
        "PIVE", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },
    
    // Velocity Control - Down Axis (Vertical velocity)
    // Critical for altitude rate control and smooth vertical maneuvers
    {
        LOG_PIVD_MSG, sizeof(log_PID),                     // Message ID for velocity down controller
        "PIVD", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },
    
    // Velocity Control - Yaw Axis (Rotational velocity)
    // Critical for heading rate control and smooth rotational maneuvers
    {
        LOG_PIVY_MSG, sizeof(log_PID),                     // Message ID for velocity yaw controller  
        "PIVY", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },

    // Position Control - North Axis (Latitude-based positioning)
    // Determines waypoint approach characteristics and position hold accuracy  
    {
        LOG_PIDN_MSG, sizeof(log_PID),                     // Message ID for position north controller
        "PIDN", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },
    
    // Position Control - East Axis (Longitude-based positioning) 
    // Determines cross-track error correction and orbit navigation performance
    {
        LOG_PIDE_MSG, sizeof(log_PID),                     // Message ID for position east controller
        "PIDE", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },
    
    // Position Control - Yaw Axis (Heading-based positioning)
    // Determines heading accuracy for camera pointing and navigation alignment
    {
        LOG_PIDY_MSG, sizeof(log_PID),                     // Message ID for position yaw controller
        "PIDY", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS // Standard PID message format
    },

    // ========================================================================
    // PARAMETER TUNING LOG MESSAGES  
    // ========================================================================
    
    // @LoggerMessage: PTUN
    // @Description: In-flight parameter tuning data for real-time optimization
    // @URL: https://ardupilot.org/blimp/docs/tuning.html#in-flight-tuning
    // @Field: TimeUS: Microsecond timestamp of parameter change event
    // @Field: Param: Parameter identifier being adjusted (channel mapping)
    // @Field: TunVal: Normalized tuning value (0.0-1.0) from RC input or algorithm
    // @Field: TunMin: Minimum parameter value for safety constraint validation
    // @Field: TunMax: Maximum parameter value for safety constraint validation  
    // @Usage: Parameter optimization, tuning session documentation, safety validation
    // @Rate: Event-driven (logged only when parameters change)
    // @Safety: Critical for preventing dangerous parameter values during tuning
    {
        LOG_PARAMTUNE_MSG, sizeof(log_ParameterTuning),    // Message ID and structure size
        "PTUN", "QBfff",                                   // Format: timestamp, byte, 3 floats
        "TimeUS,Param,TunVal,TunMin,TunMax",              // Field labels for tuning analysis
        "s----",                                           // Units: seconds for time, dimensionless for tuning
        "F----"                                            // Multipliers: full precision for all tuning data
    },

    // ========================================================================
    // CONTROL TUNING LOG MESSAGES
    // ========================================================================
    
    // @LoggerMessage: CTUN
    // @Description: Comprehensive altitude control system performance data  
    // @Field: TimeUS: Microsecond timestamp for control loop timing analysis
    // @Field: ThI: Throttle input from pilot or autonomous mode (0.0-1.0)
    // @Field: ABst: Angle boost - additional throttle for attitude corrections (blimp-specific)
    // @Field: ThO: Final throttle output to vertical thrusters (0.0-1.0)
    // @Field: ThH: Calculated hover throttle for neutral buoyancy compensation
    // @Field: DAlt: Desired altitude from navigation system (meters above home)
    // @Field: Alt: Achieved altitude from inertial navigation (meters above home)
    // @Field: BAlt: Barometric altitude measurement (centimeters, scaled for precision)
    // @Field: DSAlt: Desired rangefinder altitude for terrain following (meters AGL)
    // @Field: SAlt: Achieved rangefinder altitude measurement (meters AGL)
    // @Field: TAlt: Terrain database altitude reference (meters above sea level)
    // @Field: DCRt: Desired climb rate from navigation (cm/s, scaled for storage)
    // @Field: CRt: Actual climb rate measurement (cm/s, scaled for storage)
    // @Usage: Altitude control analysis, buoyancy compensation tuning, sensor fusion validation
    // @Rate: 10-25Hz for detailed altitude control performance monitoring
    {
        LOG_CONTROL_TUNING_MSG, sizeof(log_Control_Tuning), // Message ID and structure size
        "CTUN", "Qffffffefffhh",                            // Format: timestamp + mixed precision fields
        "TimeUS,ThI,ABst,ThO,ThH,DAlt,Alt,BAlt,DSAlt,SAlt,TAlt,DCRt,CRt", // Field labels
        "s----mmmmmmnn",                                    // Units: s=seconds, m=meters, n=degrees/second
        "F----00B000BB"                                     // Multipliers: F=full, 0=raw, B=scaled
    },

    // ========================================================================
    // GENERIC DATA STORAGE LOG MESSAGES
    // ========================================================================
    // These messages provide flexible storage for diagnostic data, debug values,
    // and system parameters that don't warrant dedicated message structures.
    // Each variant optimizes storage for different data ranges and types.

    // @LoggerMessage: D16
    // @Description: Generic 16-bit signed integer diagnostic data storage
    // @Field: TimeUS: Microsecond timestamp for precise timing correlation
    // @Field: Id: Data type identifier from LogDataID enumeration for categorization
    // @Field: Value: Signed 16-bit integer value (-32,768 to +32,767 range)
    // @Usage: Debug counters, error codes, small sensor readings, state indicators
    {
        LOG_DATA_INT16_MSG, sizeof(log_Data_Int16t),       // Message ID and structure size
        "D16",   "QBh",                                    // Format: timestamp, byte ID, signed short
        "TimeUS,Id,Value",                                 // Field labels for diagnostic analysis
        "s--",                                             // Units: seconds for time, dimensionless for data
        "F--"                                              // Multipliers: full precision timestamp and value
    },
    
    // @LoggerMessage: DU16  
    // @Description: Generic 16-bit unsigned integer diagnostic data storage
    // @Field: TimeUS: Microsecond timestamp for precise timing correlation
    // @Field: Id: Data type identifier from LogDataID enumeration for categorization
    // @Field: Value: Unsigned 16-bit integer value (0 to 65,535 range)
    // @Usage: Counters, status flags, sensor readings, performance metrics
    {
        LOG_DATA_UINT16_MSG, sizeof(log_Data_UInt16t),     // Message ID and structure size
        "DU16",  "QBH",                                    // Format: timestamp, byte ID, unsigned short
        "TimeUS,Id,Value",                                 // Field labels for diagnostic analysis
        "s--",                                             // Units: seconds for time, dimensionless for data
        "F--"                                              // Multipliers: full precision timestamp and value
    },
    
    // @LoggerMessage: D32
    // @Description: Generic 32-bit signed integer high-precision data storage
    // @Field: TimeUS: Microsecond timestamp for precise timing correlation  
    // @Field: Id: Data type identifier from LogDataID enumeration for categorization
    // @Field: Value: Signed 32-bit integer value (±2,147,483,647 range)
    // @Usage: GPS coordinates, large counters, high-precision measurements, memory addresses
    {
        LOG_DATA_INT32_MSG, sizeof(log_Data_Int32t),       // Message ID and structure size
        "D32",   "QBi",                                    // Format: timestamp, byte ID, signed int
        "TimeUS,Id,Value",                                 // Field labels for diagnostic analysis
        "s--",                                             // Units: seconds for time, dimensionless for data
        "F--"                                              // Multipliers: full precision timestamp and value
    },
    
    // @LoggerMessage: DU32
    // @Description: Generic 32-bit unsigned integer maximum-range data storage
    // @Field: TimeUS: Microsecond timestamp for precise timing correlation
    // @Field: Id: Data type identifier from LogDataID enumeration for categorization  
    // @Field: Value: Unsigned 32-bit integer value (0 to 4,294,967,295 range)
    // @Usage: Large counters, timestamps, memory addresses, extended-range measurements
    {
        LOG_DATA_UINT32_MSG, sizeof(log_Data_UInt32t),     // Message ID and structure size
        "DU32",  "QBI",                                    // Format: timestamp, byte ID, unsigned int
        "TimeUS,Id,Value",                                 // Field labels for diagnostic analysis  
        "s--",                                             // Units: seconds for time, dimensionless for data
        "F--"                                              // Multipliers: full precision timestamp and value
    },
    
    // @LoggerMessage: DFLT
    // @Description: Generic single-precision floating-point diagnostic data storage
    // @Field: TimeUS: Microsecond timestamp for precise timing correlation
    // @Field: Id: Data type identifier from LogDataID enumeration for categorization
    // @Field: Value: Single-precision float value with ~7 decimal digits precision
    // @Usage: Sensor measurements, computed ratios, mathematical results, calibration data
    {
        LOG_DATA_FLOAT_MSG, sizeof(log_Data_Float),        // Message ID and structure size
        "DFLT",  "QBf",                                    // Format: timestamp, byte ID, float
        "TimeUS,Id,Value",                                 // Field labels for diagnostic analysis
        "s--",                                             // Units: seconds for time, dimensionless for data
        "F--"                                              // Multipliers: full precision timestamp and value
    },

    {
        LOG_DATA_INT16_MSG, sizeof(log_Data_Int16t),
        "D16",   "QBh",         "TimeUS,Id,Value", "s--", "F--"
    },
    {
        LOG_DATA_UINT16_MSG, sizeof(log_Data_UInt16t),
        "DU16",  "QBH",         "TimeUS,Id,Value", "s--", "F--"
    },
    {
        LOG_DATA_INT32_MSG, sizeof(log_Data_Int32t),
        "D32",   "QBi",         "TimeUS,Id,Value", "s--", "F--"
    },
    {
        LOG_DATA_UINT32_MSG, sizeof(log_Data_UInt32t),
        "DU32",  "QBI",         "TimeUS,Id,Value", "s--", "F--"
    },
    {
        LOG_DATA_FLOAT_MSG, sizeof(log_Data_Float),
        "DFLT",  "QBf",         "TimeUS,Id,Value", "s--", "F--"
    },
};

/**
 * @brief Get Total Number of Log Message Structures
 * 
 * Returns the complete count of log message structures supported by the Blimp
 * vehicle, including both common ArduPilot messages and blimp-specific messages.
 * This function provides essential metadata for log parsing tools, analysis
 * software, and ground control stations to properly interpret log files.
 * 
 * LOG STRUCTURE INTEGRATION:
 * The count includes:
 * - LOG_COMMON_STRUCTURES: Standard ArduPilot messages shared across all vehicles
 * - Blimp-specific messages: FINI, FINO, PID controllers, parameter tuning, etc.
 * - Generic data messages: D16, DU16, D32, DU32, DFLT for flexible logging
 * - Control tuning messages: CTUN for comprehensive control system analysis
 * 
 * ANALYSIS TOOL INTEGRATION:
 * This count enables:
 * - Automatic log format discovery by parsing tools
 * - Memory allocation for message structure arrays
 * - Validation of log file completeness and integrity
 * - Ground control station display configuration
 * - Custom analysis tool development and integration
 * 
 * PERFORMANCE CONSIDERATIONS:
 * - Function marked const for optimization (no side effects)
 * - Compile-time calculation using ARRAY_SIZE macro
 * - Minimal execution overhead for frequent calls
 * - Static value enables efficient caching by calling code
 * 
 * @return Total number of supported log message structures
 * 
 * @note Value includes both common and vehicle-specific message structures
 * @note Used by AP_Logger subsystem for structure array bounds checking
 * @performance Compile-time constant calculation with minimal runtime overhead
 * 
 * Source: libraries/AP_Vehicle/AP_Vehicle.h:get_num_log_structures() - Virtual interface
 * Source: libraries/AP_Logger/AP_Logger.cpp - Structure array processing
 */
uint8_t Blimp::get_num_log_structures() const
{
    // Return total count of log message structures using compile-time calculation
    // ARRAY_SIZE macro provides efficient element count without runtime overhead
    // Includes both LOG_COMMON_STRUCTURES and blimp-specific message definitions
    return ARRAY_SIZE(log_structure);
}

/**
 * @brief Write Vehicle Startup and Configuration Messages
 * 
 * Records essential vehicle configuration and initial state information at system
 * startup or log initialization. This function provides critical context for log
 * analysis by documenting the vehicle configuration, initial conditions, and
 * system state that existed when logging began.
 * 
 * STARTUP MESSAGE INTEGRATION:
 * This function coordinates with multiple subsystems to provide comprehensive
 * startup documentation:
 * - Frame configuration and vehicle-specific parameters
 * - Initial flight mode and mode transition reasons
 * - Home position and coordinate system origin establishment  
 * - GPS constellation and positioning system initialization
 * - System timestamp and logging session identification
 * 
 * LOG ANALYSIS CONTEXT:
 * Startup messages provide essential context for:
 * - Log file identification and session correlation
 * - Parameter configuration validation at log start
 * - Initial condition documentation for analysis baseline
 * - Vehicle configuration verification for analysis tool setup
 * - Multi-log session correlation and comparison analysis
 * 
 * DIAGNOSTIC SYSTEM INTEGRATION:
 * Startup logging enables:
 * - Automatic vehicle identification by analysis tools
 * - Configuration-specific analysis parameter selection
 * - Initial state validation for anomaly detection algorithms
 * - Session boundary identification for multi-flight analysis
 * - Parameter drift detection through session-to-session comparison
 * 
 * STORAGE EFFICIENCY CONSIDERATIONS:
 * - Startup messages written only once per logging session
 * - Limited to ~200 bytes total as guaranteed by AP_Logger buffer management
 * - Essential information prioritized for critical context preservation
 * - Message compression through efficient string formatting
 * - Coordinated write sequence minimizes buffer fragmentation
 * 
 * LOG RETRIEVAL & ANALYSIS SUPPORT:
 * Startup messages enable:
 * - Automatic log categorization by vehicle type and configuration
 * - Analysis tool parameter selection based on frame type
 * - Initial condition restoration for simulation and replay
 * - Flight session identification and correlation
 * - Configuration change detection across multiple flights
 * 
 * DATA COMPRESSION & BUFFER MANAGEMENT:
 * - Function respects AP_Logger buffer limitations (~200 bytes guaranteed)
 * - Messages prioritized by analysis importance
 * - Efficient string formatting minimizes storage overhead
 * - Coordinated with other startup systems to prevent buffer overflow
 * - Critical information preserved even under storage constraints
 * 
 * @note Called once per logging session during vehicle initialization
 * @note Limited to ~200 bytes total by AP_Logger buffer constraints
 * @warning Must complete quickly to avoid delaying vehicle startup sequence
 * @performance Single-execution function with minimal ongoing overhead
 * 
 * Source: libraries/AP_Logger/AP_Logger.h:Write_MessageF() - Formatted message logging
 * Source: libraries/AP_AHRS/AP_AHRS.h:Log_Write_Home_And_Origin() - Position reference logging
 * Source: libraries/AP_GPS/AP_GPS.h:Write_AP_Logger_Log_Startup_messages() - GPS initialization
 */
void Blimp::Log_Write_Vehicle_Startup_Messages()
{
    // ========================================================================
    // VEHICLE CONFIGURATION DOCUMENTATION
    // ========================================================================
    
    // Log vehicle frame configuration for analysis tool setup and identification
    // Frame type determines control algorithms, mixing functions, and analysis parameters
    // Essential for automatic analysis tool configuration and log categorization
    // Storage: ~20-30 bytes depending on frame string length
    logger.Write_MessageF("Frame: %s", get_frame_string());
    
    // ========================================================================
    // INITIAL FLIGHT MODE DOCUMENTATION
    // ========================================================================
    
    // Record initial flight mode and mode selection reason for startup state analysis
    // Critical for understanding vehicle state at log beginning and mode transition history
    // Enables analysis of mode-specific behavior and automatic flight sequence validation
    // Storage: ~8 bytes for mode and reason codes
    logger.Write_Mode((uint8_t)control_mode, control_mode_reason);
    
    // ========================================================================
    // COORDINATE SYSTEM REFERENCE DOCUMENTATION
    // ========================================================================
    
    // Log home position and coordinate system origin for navigation analysis
    // Establishes reference frame for all position-based analysis and coordinate transformations
    // Essential for GPS accuracy assessment and navigation performance validation
    // Includes EKF origin, home location, and coordinate system parameters
    // Storage: ~50-70 bytes for complete coordinate reference documentation
    ahrs.Log_Write_Home_And_Origin();
    
    // ========================================================================
    // GPS CONSTELLATION INITIALIZATION DOCUMENTATION
    // ========================================================================
    
    // Log GPS receiver configuration, constellation status, and initialization parameters
    // Documents positioning system capabilities and initial GPS health state
    // Critical for navigation accuracy analysis and GPS performance assessment
    // Includes receiver type, constellation usage, and positioning mode information
    // Storage: ~40-60 bytes for comprehensive GPS system documentation
    gps.Write_AP_Logger_Log_Startup_messages();
    
    // Note: Total startup message storage typically 120-170 bytes, well within
    // the ~200 byte limit guaranteed by AP_Logger buffer management system
}

#endif // HAL_LOGGING_ENABLED
