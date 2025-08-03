/**
 * @file ArduSub/Log.cpp
 * @brief ArduSub data logging system implementation
 * 
 * @details This file implements the submarine-specific data logging subsystem for ArduSub.
 *          It provides comprehensive logging capabilities for underwater vehicle operations,
 *          including depth control, attitude management, navigation telemetry, and sensor
 *          data recording optimized for submarine environments.
 * 
 *          The logging system captures critical underwater operational data such as:
 *          - Submarine depth control and altitude management
 *          - Underwater attitude and orientation logging
 *          - Pressure sensor and barometric altitude data
 *          - Rangefinder data for bottom tracking and obstacle avoidance
 *          - Guided mode navigation targets for autonomous underwater operations
 *          - Generic telemetry data logging with submarine-specific message formats
 * 
 * @author ArduPilot Development Team
 * @version 4.6+
 * @date 2024
 * 
 * Source: /ArduSub/Log.cpp
 */

#include "Sub.h"

#if HAL_LOGGING_ENABLED

/**
 * @section LOGGING_OVERVIEW Submarine Logging System Overview
 * 
 * The ArduSub logging system is designed specifically for underwater vehicle operations,
 * providing high-frequency data capture for submarine control analysis, performance 
 * monitoring, and post-dive analysis. The system logs underwater-specific parameters
 * including:
 * 
 * - **Depth Control Data**: Throttle control, desired vs actual depth, climb rates
 * - **Underwater Navigation**: Position targets, velocity vectors, rangefinder data
 * - **Submarine Attitude**: Roll, pitch, yaw data optimized for underwater dynamics
 * - **Environmental Data**: Water pressure, terrain altitude, obstacle detection
 * - **Safety Systems**: Leak detection, pressure monitoring, emergency ascent data
 * 
 * All log messages use packed binary structures for efficient underwater data transmission
 * and storage, with timestamps synchronized to microsecond precision for accurate
 * underwater dynamics analysis.
 */

/**
 * @struct log_Control_Tuning
 * @brief Submarine control tuning data structure for underwater depth and attitude control
 * 
 * @details This packed binary structure captures comprehensive submarine control data
 *          for underwater operations analysis. It records all critical parameters
 *          needed to analyze submarine depth control performance, buoyancy management,
 *          and underwater navigation accuracy.
 * 
 *          The structure is optimized for high-frequency logging (typically 25-50Hz)
 *          to capture submarine dynamics during depth changes, hover operations,
 *          and bottom-following maneuvers.
 * 
 * @note This structure is packed for efficient storage and transmission over
 *       underwater communication links with limited bandwidth.
 * 
 * Source: /ArduSub/Log.cpp:log_Control_Tuning
 */
struct PACKED log_Control_Tuning {
    LOG_PACKET_HEADER;                    ///< Standard AP_Logger packet header with type and checksum
    uint64_t time_us;                     ///< Timestamp in microseconds since system boot for precise timing correlation
    float  throttle_in;                   ///< Pilot throttle input (-1.0 to 1.0) for submarine vertical movement control
    float  angle_boost;                   ///< Attitude controller angle boost compensation for underwater dynamics
    float    throttle_out;                ///< Final throttle output to thrusters after all corrections and limits
    float    throttle_hover;              ///< Calculated neutral buoyancy throttle for maintaining depth
    float    desired_alt;                 ///< Target altitude/depth in meters (negative for underwater depth)
    float    inav_alt;                    ///< Inertial navigation estimated altitude/depth in meters
    float    baro_alt;                    ///< Barometric pressure-derived altitude in meters (surface reference)
    float    desired_rangefinder_alt;     ///< Target altitude above bottom/terrain for bottom-following mode
    float    rangefinder_alt;             ///< Current altitude above bottom measured by downward rangefinder
    float    terr_alt;                    ///< Terrain database altitude or rangefinder-derived terrain offset
    int16_t  target_climb_rate;           ///< Desired vertical velocity in cm/s (positive up, negative down)
    int16_t  climb_rate;                  ///< Actual measured climb rate in cm/s from inertial navigation
};

/**
 * @brief Write submarine control tuning data to flight log
 * 
 * @details This function captures comprehensive submarine depth control and attitude
 *          management data for underwater operations analysis. It logs all critical
 *          parameters needed to evaluate submarine performance including:
 * 
 *          - **Depth Control Performance**: Throttle inputs/outputs, hover settings
 *          - **Altitude Management**: Multiple altitude references (barometric, inertial, rangefinder)
 *          - **Bottom Following**: Rangefinder-based terrain following for seafloor operations
 *          - **Buoyancy Control**: Neutral buoyancy throttle calculations
 *          - **Vertical Dynamics**: Climb rates and target velocities
 * 
 *          The function integrates data from multiple sensors to provide a complete
 *          picture of submarine control system performance, essential for:
 *          - Post-dive analysis and performance optimization
 *          - Control system tuning and parameter adjustment
 *          - Safety analysis and incident investigation
 *          - Underwater mission effectiveness evaluation
 * 
 * @note This function is typically called at 25-50Hz rate to capture submarine
 *       dynamics during depth changes and underwater maneuvering.
 * 
 * @warning Ensure all sensor systems are properly initialized before logging
 *          to prevent invalid data in underwater operations.
 * 
 * @see log_Control_Tuning for detailed field descriptions
 * @see AP_Logger::WriteBlock() for log writing mechanism
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Control_Tuning()
 */
void Sub::Log_Write_Control_Tuning()
{
    // Calculate terrain altitude using available sensors for underwater bottom-following operations
    // This provides critical reference data for submarine terrain-relative navigation
    float terr_alt = 0.0f;
#if AP_TERRAIN_AVAILABLE
    // Use terrain database if available for accurate bottom mapping
    if (terrain.enabled()) {
        terrain.height_above_terrain(terr_alt, true);
    } else {
        // Fall back to rangefinder-based terrain offset for bottom tracking
        terr_alt = rangefinder_state.rangefinder_terrain_offset_cm * 0.01f;
    }
#else
    // Use rangefinder terrain offset when terrain database unavailable
    terr_alt = rangefinder_state.rangefinder_terrain_offset_cm * 0.01f;
#endif

    // Construct submarine control tuning packet with comprehensive underwater operational data
    struct log_Control_Tuning pkt = {
        LOG_PACKET_HEADER_INIT(LOG_CONTROL_TUNING_MSG),                    // Initialize packet header with message type
        time_us             : AP_HAL::micros64(),                          // Precise microsecond timestamp for correlation
        throttle_in         : attitude_control.get_throttle_in(),          // Pilot vertical input command (-1.0 to 1.0)
        angle_boost         : attitude_control.angle_boost(),              // Attitude compensation for underwater dynamics
        throttle_out        : motors.get_throttle(),                       // Final thruster output after all corrections
        throttle_hover      : motors.get_throttle_hover(),                 // Calculated neutral buoyancy throttle setting
        desired_alt         : pos_control.get_pos_target_U_cm() * 0.01f,   // Target depth/altitude in meters (negative = underwater)
        inav_alt            : inertial_nav.get_position_z_up_cm() * 0.01f, // Current estimated depth from inertial navigation
        baro_alt            : barometer.get_altitude(),                    // Barometric altitude (surface reference)
        desired_rangefinder_alt   : mode_surftrak.get_rangefinder_target_cm() * 0.01, // Surface tracking mode target altitude
        rangefinder_alt           : rangefinder_state.alt,                 // Current altitude above bottom/obstacles
        terr_alt            : terr_alt,                                    // Terrain reference altitude for bottom-following
        target_climb_rate   : (int16_t)pos_control.get_vel_target_U_cms(), // Desired vertical velocity (cm/s)
        climb_rate          : climb_rate                                   // Actual measured vertical velocity (cm/s)
    };
    
    // Write packet to logger with submarine-specific control data
    // This provides critical data for underwater performance analysis and control system tuning
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write submarine attitude data to flight log
 * 
 * @details This function logs comprehensive submarine attitude information including
 *          both current attitude state and commanded attitude targets. For submarine
 *          operations, accurate attitude logging is critical for:
 * 
 *          - **Underwater Stability Analysis**: Roll, pitch, yaw performance in 3D underwater environment
 *          - **Attitude Control Validation**: Comparison between commanded and actual attitudes
 *          - **Hydrodynamic Performance**: Understanding submarine response to control inputs
 *          - **Navigation Accuracy**: Attitude data correlation with position and velocity
 * 
 *          The function captures attitude data at high frequency (typically 50-400Hz)
 *          to ensure comprehensive coverage of submarine dynamics during underwater
 *          maneuvers, ascent/descent operations, and station-keeping.
 * 
 * @note Submarine attitude control differs from aerial vehicles due to neutral
 *       buoyancy effects and 3D underwater movement capabilities.
 * 
 * @see AC_AttitudeControl_Sub for submarine-specific attitude control algorithms
 * @see AP_AHRS for attitude estimation from IMU and sensor fusion
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Attitude()
 */
void Sub::Log_Write_Attitude()
{
    // Log submarine attitude with target attitude comparison for control analysis
    // Target attitude converted from radians to degrees for standard logging format
    ahrs.Write_Attitude(attitude_control.get_att_target_euler_rad() * RAD_TO_DEG);

    // Log comprehensive AHRS data including gyro bias, EKF health, and sensor fusion status
    // Critical for submarine navigation analysis and underwater attitude estimation validation
    AP::ahrs().Log_Write();
}

/**
 * @struct log_Data_Int16t
 * @brief Generic 16-bit signed integer data logging structure for submarine telemetry
 * 
 * @details This compact data structure provides flexible logging for various submarine-specific
 *          parameters that can be represented as 16-bit signed integers. Common uses include:
 * 
 *          - **Sensor Readings**: Temperature sensors, pressure differentials, leak detection values
 *          - **Control Parameters**: PID outputs, servo positions, thruster commands
 *          - **Navigation Data**: Heading corrections, waypoint distances, altitude offsets
 *          - **System Status**: Error codes, mode indicators, health monitoring values
 * 
 *          The generic nature allows for flexible data logging without defining specific
 *          message types for every parameter, essential for submarine system development
 *          and debugging underwater operations.
 * 
 * @note Data ID should be unique and documented to ensure proper log analysis
 * 
 * Source: /ArduSub/Log.cpp:log_Data_Int16t
 */
struct PACKED log_Data_Int16t {
    LOG_PACKET_HEADER;                    ///< Standard packet header for message type identification
    uint64_t time_us;                     ///< Microsecond timestamp for precise submarine data correlation
    uint8_t id;                           ///< Data identifier for distinguishing different parameter types
    int16_t data_value;                   ///< 16-bit signed integer value (-32768 to +32767 range)
};

/**
 * @brief Write 16-bit signed integer data to submarine log
 * 
 * @details This function provides flexible logging for submarine-specific parameters
 *          that can be represented as 16-bit signed integers. It's particularly useful
 *          for logging:
 * 
 *          - **Environmental Data**: Water temperature readings, pressure sensor values
 *          - **Submarine Control**: Thruster PWM values, servo positions, control outputs
 *          - **Navigation Parameters**: Compass headings, depth sensor readings, attitude corrections
 *          - **System Diagnostics**: Error counters, health status codes, performance metrics
 * 
 *          The function uses critical block writing to ensure data integrity during
 *          underwater operations where data loss could impact safety analysis.
 * 
 * @param[in] id    Unique identifier for the data type being logged (see LogDataID enum)
 * @param[in] value 16-bit signed integer value to be logged (-32768 to +32767)
 * 
 * @note Function is marked UNUSED_FUNCTION but available for submarine-specific logging needs
 * @warning Only logs when MASK_LOG_ANY logging is enabled to prevent storage overflow
 * 
 * @see LogDataID for available data type identifiers
 * @see should_log() for logging mask validation
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Data(int16_t)
 */
UNUSED_FUNCTION
void Sub::Log_Write_Data(LogDataID id, int16_t value)
{
    // Only log if any logging is enabled to preserve storage space during underwater operations
    if (should_log(MASK_LOG_ANY)) {
        // Construct data packet with submarine-specific telemetry information
        struct log_Data_Int16t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_INT16_MSG),    // Initialize header for 16-bit integer message
            time_us     : AP_HAL::micros64(),              // Precise timestamp for underwater data correlation
            id          : (uint8_t)id,                     // Data type identifier for log analysis
            data_value  : value                            // Signed 16-bit integer value
        };
        
        // Use critical block writing to ensure data integrity during submarine operations
        // Critical data must be preserved for safety analysis and post-dive evaluation
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @struct log_Data_UInt16t
 * @brief Generic 16-bit unsigned integer data logging structure for submarine telemetry
 * 
 * @details This structure logs submarine parameters that are naturally unsigned values.
 *          Common submarine applications include:
 * 
 *          - **Sensor Values**: Pressure readings (0-65535 range), light levels, sonar distances
 *          - **Motor Control**: Thruster speeds, ESC values, pump speeds (always positive)
 *          - **Navigation Data**: GPS accuracy values, satellite counts, signal strengths
 *          - **System Metrics**: Memory usage, CPU load percentages, battery levels
 * 
 * Source: /ArduSub/Log.cpp:log_Data_UInt16t
 */
struct PACKED log_Data_UInt16t {
    LOG_PACKET_HEADER;                    ///< Standard packet header for message identification
    uint64_t time_us;                     ///< Microsecond timestamp for submarine data synchronization
    uint8_t id;                           ///< Data type identifier for parameter classification
    uint16_t data_value;                  ///< 16-bit unsigned integer value (0 to 65535 range)
};

/**
 * @brief Write 16-bit unsigned integer data to submarine log
 * 
 * @details This function logs submarine parameters that are naturally unsigned values,
 *          such as sensor readings, motor speeds, and system metrics. It's optimized
 *          for underwater operations where positive-only values are common.
 * 
 *          Typical submarine logging applications:
 *          - **Depth Sensors**: Pressure readings in absolute units
 *          - **Thruster Control**: Motor speeds and ESC values (always positive)
 *          - **Environmental Monitoring**: Light levels, water clarity measurements
 *          - **Navigation Aid**: GPS accuracy, satellite signal strengths
 * 
 * @param[in] id    Data type identifier for the logged parameter
 * @param[in] value 16-bit unsigned integer value (0 to 65535)
 * 
 * @note Uses critical block writing for submarine safety-critical data preservation
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Data(uint16_t)
 */
UNUSED_FUNCTION
void Sub::Log_Write_Data(LogDataID id, uint16_t value)
{
    // Verify logging is enabled before processing underwater telemetry data
    if (should_log(MASK_LOG_ANY)) {
        // Construct unsigned 16-bit data packet for submarine parameter logging
        struct log_Data_UInt16t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_UINT16_MSG),   // Initialize header for unsigned 16-bit message
            time_us     : AP_HAL::micros64(),              // High-precision timestamp for underwater correlation
            id          : (uint8_t)id,                     // Parameter type identifier
            data_value  : value                            // Unsigned 16-bit value (0-65535)
        };
        
        // Write using critical block to ensure submarine safety data integrity
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @struct log_Data_Int32t
 * @brief Generic 32-bit signed integer data logging structure for high-precision submarine data
 * 
 * @details This structure provides extended range logging for submarine parameters requiring
 *          higher precision or larger value ranges than 16-bit data types. Essential for:
 * 
 *          - **Position Data**: GPS coordinates in degrees * 1e7 format, precise depth measurements
 *          - **Navigation Calculations**: Waypoint distances in cm, bearing calculations
 *          - **Sensor Integration**: High-resolution pressure readings, flow measurements
 *          - **Control Algorithms**: PID integral terms, accumulated error values
 *          - **Performance Metrics**: Detailed timing measurements, memory addresses
 * 
 * Source: /ArduSub/Log.cpp:log_Data_Int32t
 */
struct PACKED log_Data_Int32t {
    LOG_PACKET_HEADER;                    ///< Standard packet header for message type identification
    uint64_t time_us;                     ///< Microsecond timestamp for precise submarine data correlation
    uint8_t id;                           ///< Data identifier for distinguishing parameter types
    int32_t data_value;                   ///< 32-bit signed integer value (-2.1B to +2.1B range)
};

/**
 * @brief Write 32-bit signed integer data to submarine log
 * 
 * @details This function logs high-precision submarine parameters that require extended
 *          range or precision beyond 16-bit values. Critical for underwater operations
 *          requiring precise position tracking, navigation calculations, and sensor
 *          integration data.
 * 
 *          Primary underwater applications:
 *          - **Precise Navigation**: GPS coordinates in degrees * 1e7 format
 *          - **Depth Measurements**: High-resolution pressure sensor readings
 *          - **Distance Calculations**: Waypoint distances, obstacle ranges in centimeters
 *          - **Control System Data**: PID integral terms, accumulated control errors
 *          - **Performance Analysis**: Detailed execution timing, memory usage statistics
 * 
 * @param[in] id    Unique data type identifier for the logged parameter
 * @param[in] value 32-bit signed integer value (-2,147,483,648 to +2,147,483,647)
 * 
 * @note This is the most commonly used generic data logging function for submarine operations
 * @warning Ensure proper data ID documentation for accurate post-dive log analysis
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Data(int32_t)
 */
void Sub::Log_Write_Data(LogDataID id, int32_t value)
{
    // Validate logging is enabled before processing submarine telemetry data
    if (should_log(MASK_LOG_ANY)) {
        // Construct 32-bit signed integer packet for submarine parameter logging
        struct log_Data_Int32t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_INT32_MSG),    // Initialize header for 32-bit signed message
            time_us  : AP_HAL::micros64(),                 // High-precision timestamp for underwater synchronization
            id          : (uint8_t)id,                     // Parameter type identifier for log analysis
            data_value  : value                            // 32-bit signed value with extended range
        };
        
        // Use critical block writing to ensure submarine safety data preservation
        // 32-bit data often contains mission-critical navigation and control information
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @struct log_Data_UInt32t
 * @brief Generic 32-bit unsigned integer data logging structure for submarine metrics
 * 
 * @details This structure logs submarine parameters that require large positive-only values.
 *          Essential for underwater operations requiring extended range measurements:
 * 
 *          - **Time Values**: Mission elapsed time, sensor timestamps, operation durations
 *          - **Counter Data**: Thruster rotation counts, sensor sample counts, loop iterations
 *          - **Memory Information**: Heap usage, buffer sizes, allocation statistics
 *          - **Performance Metrics**: CPU cycle counts, interrupt frequencies, bandwidth usage
 *          - **System Identifiers**: Hardware serial numbers, configuration checksums
 * 
 * Source: /ArduSub/Log.cpp:log_Data_UInt32t
 */
struct PACKED log_Data_UInt32t {
    LOG_PACKET_HEADER;                    ///< Standard packet header for message identification
    uint64_t time_us;                     ///< Microsecond timestamp for submarine data synchronization
    uint8_t id;                           ///< Data type identifier for parameter classification
    uint32_t data_value;                  ///< 32-bit unsigned integer value (0 to 4.3B range)
};

/**
 * @brief Write 32-bit unsigned integer data to submarine log
 * 
 * @details This function logs submarine parameters that are naturally large positive values,
 *          providing extended range for counters, timers, and system metrics essential
 *          for underwater operations analysis.
 * 
 *          Key submarine logging applications:
 *          - **Mission Timing**: Dive duration, waypoint timestamps, operation timing
 *          - **System Counters**: Thruster cycles, sensor sample counts, error counters
 *          - **Performance Data**: Memory usage statistics, CPU performance metrics
 *          - **Hardware Information**: Device serial numbers, firmware versions, checksums
 *          - **Communication Stats**: Packet counts, bandwidth utilization, transmission success rates
 * 
 * @param[in] id    Data type identifier for the logged parameter
 * @param[in] value 32-bit unsigned integer value (0 to 4,294,967,295)
 * 
 * @note Commonly used for submarine system monitoring and performance analysis
 * @see LogDataID for standard data type identifiers
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Data(uint32_t)
 */
void Sub::Log_Write_Data(LogDataID id, uint32_t value)
{
    // Check if logging is enabled for submarine telemetry data collection
    if (should_log(MASK_LOG_ANY)) {
        // Construct 32-bit unsigned integer packet for submarine system metrics
        struct log_Data_UInt32t pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_UINT32_MSG),   // Initialize header for unsigned 32-bit message
            time_us     : AP_HAL::micros64(),              // Precise timestamp for underwater data correlation
            id          : (uint8_t)id,                     // Parameter identifier for log analysis
            data_value  : value                            // Unsigned 32-bit value with 4.3B range
        };
        
        // Write using critical block to preserve submarine system monitoring data
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @struct log_Data_Float
 * @brief Generic floating-point data logging structure for submarine sensor data
 * 
 * @details This structure provides high-precision logging for submarine parameters requiring
 *          decimal precision and scientific notation. Critical for underwater operations
 *          involving:
 * 
 *          - **Environmental Sensors**: Water temperature (°C), pressure (bar), salinity levels
 *          - **Navigation Data**: Precise coordinates, velocity vectors, acceleration values
 *          - **Control Algorithms**: PID gains, filter coefficients, control outputs
 *          - **Physics Calculations**: Buoyancy forces, hydrodynamic coefficients, flow rates
 *          - **Sensor Calibration**: Scale factors, bias corrections, calibration constants
 * 
 * @note Float values provide ~7 decimal digits of precision, suitable for most submarine sensors
 * 
 * Source: /ArduSub/Log.cpp:log_Data_Float
 */
struct PACKED log_Data_Float {
    LOG_PACKET_HEADER;                    ///< Standard packet header for message type identification
    uint64_t time_us;                     ///< Microsecond timestamp for submarine data correlation
    uint8_t id;                           ///< Data identifier for parameter type classification
    float data_value;                     ///< IEEE 754 single-precision floating-point value
};

/**
 * @brief Write floating-point data to submarine log
 * 
 * @details This function logs submarine parameters requiring decimal precision and extended
 *          dynamic range. Essential for underwater sensor data, environmental measurements,
 *          and precise navigation calculations where integer values are insufficient.
 * 
 *          Primary submarine applications:
 *          - **Environmental Monitoring**: Water temperature, pressure, density measurements
 *          - **Precise Navigation**: Velocity components, acceleration vectors, angular rates
 *          - **Control System Tuning**: PID gains, filter parameters, calibration factors
 *          - **Sensor Fusion**: Kalman filter outputs, measurement uncertainties, error estimates
 *          - **Physics Modeling**: Buoyancy calculations, drag coefficients, flow dynamics
 * 
 * @param[in] id    Data type identifier for the logged floating-point parameter
 * @param[in] value IEEE 754 single-precision float value (±3.4e±38 range, ~7 digits precision)
 * 
 * @note Function marked UNUSED_FUNCTION but available for submarine-specific sensor logging
 * @warning Floating-point precision limitations may affect scientific calculations
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Data(float)
 */
UNUSED_FUNCTION
void Sub::Log_Write_Data(LogDataID id, float value)
{
    // Verify logging is enabled before processing submarine sensor data
    if (should_log(MASK_LOG_ANY)) {
        // Construct floating-point data packet for submarine precision measurements
        struct log_Data_Float pkt = {
            LOG_PACKET_HEADER_INIT(LOG_DATA_FLOAT_MSG),    // Initialize header for float message type
            time_us     : AP_HAL::micros64(),              // High-precision timestamp for underwater correlation
            id          : (uint8_t)id,                     // Parameter identifier for scientific data analysis
            data_value  : value                            // IEEE 754 float with decimal precision
        };
        
        // Use critical block writing to preserve submarine scientific measurement data
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
}

/**
 * @struct log_GuidedTarget
 * @brief Guided mode target logging structure for autonomous submarine operations
 * 
 * @details This structure captures comprehensive target information for submarine
 *          guided mode operations, essential for autonomous underwater navigation
 *          and mission execution. The data logged includes both position and
 *          velocity targets in 3D space, critical for:
 * 
 *          - **Autonomous Navigation**: Target waypoints for underwater survey missions
 *          - **Dynamic Positioning**: Station-keeping targets for inspection operations
 *          - **Search Patterns**: Moving targets for search and rescue missions
 *          - **Formation Flying**: Relative position targets for multi-submarine operations
 *          - **Docking Operations**: Precise approach targets for underwater docking
 * 
 *          The 3D nature of submarine operations makes position and velocity target
 *          logging crucial for analyzing underwater maneuver performance and
 *          autonomous navigation accuracy.
 * 
 * @note All coordinates are in NED (North-East-Down) frame with Z-axis positive downward
 * @see ModeGuided for submarine guided mode implementation details
 * 
 * Source: /ArduSub/Log.cpp:log_GuidedTarget
 */
struct PACKED log_GuidedTarget {
    LOG_PACKET_HEADER;                    ///< Standard packet header for message identification
    uint64_t time_us;                     ///< Microsecond timestamp for submarine target correlation
    uint8_t type;                         ///< Target type identifier (position/velocity/angle guidance)
    float pos_target_x;                   ///< North position target in meters (NED frame)
    float pos_target_y;                   ///< East position target in meters (NED frame)
    float pos_target_z;                   ///< Down position target in meters (positive = deeper)
    float vel_target_x;                   ///< North velocity target in meters/second
    float vel_target_y;                   ///< East velocity target in meters/second
    float vel_target_z;                   ///< Down velocity target in meters/second (positive = descending)
};

/**
 * @brief Write guided mode target data to submarine log
 * 
 * @details This function logs comprehensive target information for submarine autonomous
 *          operations in guided mode. It captures both position and velocity targets
 *          in 3D space, essential for analyzing underwater navigation performance
 *          and autonomous mission execution.
 * 
 *          Critical for submarine operations including:
 *          - **Autonomous Survey Missions**: Waypoint navigation and track following
 *          - **Dynamic Positioning**: Station-keeping for underwater inspection
 *          - **Search Operations**: Grid patterns and target approach maneuvers
 *          - **Docking Procedures**: Precise approach and alignment operations
 *          - **Formation Control**: Multi-submarine coordination and relative positioning
 * 
 *          The logged data enables post-mission analysis of:
 *          - Target following accuracy and response time
 *          - Velocity control performance during approach maneuvers
 *          - 3D navigation performance in underwater environment
 *          - Autonomous system effectiveness and improvement opportunities
 * 
 * @param[in] target_type Type of guided target (position, velocity, or angle guidance)
 * @param[in] pos_target  3D position target vector in NED frame (meters)
 * @param[in] vel_target  3D velocity target vector in NED frame (meters/second)
 * 
 * @note Position coordinates use NED (North-East-Down) frame with positive Z downward
 * @note Velocity targets are in body-frame or earth-frame depending on guidance mode
 * @warning Ensure proper coordinate frame consistency for accurate navigation analysis
 * 
 * @see Vector3f for 3D vector structure details
 * @see ModeGuided for submarine guided mode implementation
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_GuidedTarget()
 */
void Sub::Log_Write_GuidedTarget(uint8_t target_type, const Vector3f& pos_target, const Vector3f& vel_target)
{
    // Construct guided target packet for submarine autonomous navigation logging
    struct log_GuidedTarget pkt = {
        LOG_PACKET_HEADER_INIT(LOG_GUIDEDTARGET_MSG),      // Initialize header for guided target message
        time_us         : AP_HAL::micros64(),              // Precise timestamp for target correlation
        type            : target_type,                     // Target type for guidance mode analysis
        pos_target_x    : pos_target.x,                    // North position target (NED frame)
        pos_target_y    : pos_target.y,                    // East position target (NED frame)
        pos_target_z    : pos_target.z,                    // Down position target (positive = deeper)
        vel_target_x    : vel_target.x,                    // North velocity target (m/s)
        vel_target_y    : vel_target.y,                    // East velocity target (m/s)
        vel_target_z    : vel_target.z                     // Down velocity target (m/s, positive = descending)
    };
    
    // Write guided target data for submarine autonomous navigation analysis
    // Essential for evaluating underwater mission performance and navigation accuracy
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @section SUBMARINE_LOG_MESSAGES Submarine-Specific Log Message Definitions
 * 
 * The following section defines log message formats specific to submarine operations,
 * with detailed field descriptions for underwater data analysis and post-dive evaluation.
 */

// @LoggerMessage: CTUN
// @Description: Submarine Control Tuning information for underwater depth and attitude control analysis
// @Field: TimeUS: Time since system startup in microseconds (submarine mission timestamp)
// @Field: ThI: Pilot throttle input for vertical movement (-1.0 to 1.0, submarine depth control)
// @Field: ABst: Attitude controller angle boost compensation for underwater dynamics
// @Field: ThO: Final throttle output to submarine thrusters after all corrections and limits
// @Field: ThH: Calculated neutral buoyancy throttle for maintaining current depth without drift
// @Field: DAlt: Desired submarine altitude/depth in meters (negative values indicate underwater depth)
// @Field: Alt: Current submarine altitude/depth from inertial navigation in meters
// @Field: BAlt: Barometric altitude in meters (surface reference for depth calculation)
// @Field: DSAlt: Desired altitude above seafloor for surface tracking mode operations
// @Field: SAlt: Current altitude above bottom measured by downward-facing rangefinder
// @Field: TAlt: Terrain altitude from database or rangefinder terrain offset for bottom-following
// @Field: DCRt: Desired climb rate in cm/s (positive=ascent, negative=descent for submarine operations)
// @Field: CRt: Actual measured climb rate in cm/s from inertial navigation system

// @LoggerMessage: D16
// @Description: Generic 16-bit signed integer storage for submarine sensor data and control parameters
// @Field: TimeUS: Time since system startup in microseconds (submarine operation timestamp)
// @Field: Id: Data type identifier for submarine parameter classification (see LogDataID enum)
// @Field: Value: 16-bit signed integer value (-32768 to +32767, used for temperature, small angles, control outputs)

// @LoggerMessage: D32
// @Description: Generic 32-bit signed integer storage for high-precision submarine navigation and sensor data
// @Field: TimeUS: Time since system startup in microseconds (submarine mission correlation timestamp)
// @Field: Id: Data type identifier for submarine parameter type (navigation, sensors, control systems)
// @Field: Value: 32-bit signed integer value (-2.1B to +2.1B, used for GPS coordinates*1e7, precise distances in cm)

// @LoggerMessage: DFLT
// @Description: Generic floating-point storage for submarine environmental sensors and scientific measurements
// @Field: TimeUS: Time since system startup in microseconds (submarine sensor data timestamp)
// @Field: Id: Data type identifier for submarine scientific parameter classification
// @Field: Value: IEEE 754 single-precision float (used for water temperature, pressure, velocity, PID gains)

// @LoggerMessage: DU16
// @Description: Generic 16-bit unsigned integer storage for submarine positive-only parameters and counters
// @Field: TimeUS: Time since system startup in microseconds (submarine system monitoring timestamp)
// @Field: Id: Data type identifier for submarine positive parameter classification
// @Field: Value: 16-bit unsigned integer (0 to 65535, used for motor speeds, sensor readings, signal strengths)

// @LoggerMessage: DU32
// @Description: Generic 32-bit unsigned integer storage for submarine system metrics and large counters
// @Field: TimeUS: Time since system startup in microseconds (submarine performance monitoring timestamp)
// @Field: Id: Data type identifier for submarine system metric classification
// @Field: Value: 32-bit unsigned integer (0 to 4.3B, used for dive time, sample counts, memory usage, checksums)

// @LoggerMessage: GUIP
// @Description: Submarine Guided mode target information for autonomous underwater navigation analysis
// @Field: TimeUS: Time since system startup in microseconds (submarine autonomous operation timestamp)
// @Field: Type: Type of submarine guided mode target (position/velocity/angle guidance for underwater operations)
// @Field: pX: Target position North coordinate in meters (NED frame for submarine navigation)
// @Field: pY: Target position East coordinate in meters (NED frame for submarine navigation)  
// @Field: pZ: Target position Down coordinate in meters (positive = deeper underwater, NED frame)
// @Field: vX: Target velocity North component in m/s (submarine forward/backward movement)
// @Field: vY: Target velocity East component in m/s (submarine left/right movement)
// @Field: vZ: Target velocity Down component in m/s (submarine ascent/descent, positive = descending)

/**
 * @brief Submarine log structure definitions array
 * 
 * @details This array defines all submarine-specific log message structures with their
 *          format specifications, field names, units, and multipliers. Each entry
 *          provides complete metadata for log parsing and analysis tools.
 * 
 *          Format characters, units, and multipliers are defined in:
 *          - **Format Characters**: libraries/AP_Logger/Logstructure.h (Q=uint64, f=float, h=int16, etc.)
 *          - **Unit Codes**: libraries/AP_Logger/Logstructure.h (s=seconds, m=meters, n=m/s, etc.)
 *          - **Multiplier Codes**: libraries/AP_Logger/Logstructure.h (F=no change, B=divide by 100, etc.)
 * 
 *          This structure enables automatic log parsing by ground control stations,
 *          analysis tools, and post-processing software for submarine mission data.
 * 
 * @note LOG_COMMON_STRUCTURES includes standard AP_Logger messages shared across all vehicles
 * @see libraries/AP_Logger/LogStructure.h for format specification details
 * 
 * Source: /ArduSub/Log.cpp:log_structure[]
 */
const struct LogStructure Sub::log_structure[] = {
    LOG_COMMON_STRUCTURES,  // Include common ArduPilot log structures (IMU, GPS, etc.)
    
    // Submarine Control Tuning Message - comprehensive depth and attitude control data
    { LOG_CONTROL_TUNING_MSG, sizeof(log_Control_Tuning),
      "CTUN", "Qffffffffffhh", "TimeUS,ThI,ABst,ThO,ThH,DAlt,Alt,BAlt,DSAlt,SAlt,TAlt,DCRt,CRt", "s----mmmmmmnn", "F----00B00BBB" },
    
    // Generic Data Messages - flexible parameter logging for submarine-specific data  
    { LOG_DATA_INT16_MSG, sizeof(log_Data_Int16t),         
      "D16",   "QBh",         "TimeUS,Id,Value", "s--", "F--" },
    { LOG_DATA_UINT16_MSG, sizeof(log_Data_UInt16t),         
      "DU16",  "QBH",         "TimeUS,Id,Value", "s--", "F--" },
    { LOG_DATA_INT32_MSG, sizeof(log_Data_Int32t),         
      "D32",   "QBi",         "TimeUS,Id,Value", "s--", "F--" },
    { LOG_DATA_UINT32_MSG, sizeof(log_Data_UInt32t),         
      "DU32",  "QBI",         "TimeUS,Id,Value", "s--", "F--" },
    { LOG_DATA_FLOAT_MSG, sizeof(log_Data_Float),         
      "DFLT",  "QBf",         "TimeUS,Id,Value", "s--", "F--" },
    
    // Submarine Guided Target Message - autonomous navigation target logging
    { LOG_GUIDEDTARGET_MSG, sizeof(log_GuidedTarget),
      "GUIP",  "QBffffff",    "TimeUS,Type,pX,pY,pZ,vX,vY,vZ", "s-mmmnnn", "F-000000" },
};

/**
 * @brief Get the number of submarine-specific log structures
 * 
 * @details This function returns the total count of log message structures defined
 *          for the submarine logging system. Used by the AP_Logger framework to
 *          properly initialize logging capabilities and allocate resources for
 *          submarine-specific message types.
 * 
 * @return uint8_t Number of log structures in the submarine log_structure array
 * 
 * @note Includes both submarine-specific messages and common ArduPilot structures
 * @see log_structure[] for the complete list of submarine log message definitions
 * 
 * Source: /ArduSub/Log.cpp:get_num_log_structures()
 */
uint8_t Sub::get_num_log_structures() const
{
    return ARRAY_SIZE(log_structure);
}

/**
 * @brief Write submarine vehicle startup messages to log
 * 
 * @details This function logs essential submarine initialization data at system startup,
 *          providing critical reference information for dive analysis and system state
 *          reconstruction. The startup messages include:
 * 
 *          - **Initial Control Mode**: Starting flight mode and reason for submarine operations
 *          - **Home and Origin**: GPS home position and AHRS origin for navigation reference
 *          - **GPS Startup Data**: Initial GPS status, satellite count, and position accuracy
 * 
 *          These messages are crucial for:
 *          - Post-dive analysis starting point establishment
 *          - Navigation system initialization verification
 *          - System configuration state documentation
 *          - Troubleshooting startup-related issues
 * 
 * @note Limited to ~200 bytes total by AP_Logger buffer constraints during startup
 * @warning Must be called after all navigation systems are initialized
 * 
 * @see control_mode for current submarine flight mode
 * @see AP_AHRS::Log_Write_Home_And_Origin() for navigation reference logging
 * @see AP_GPS::Write_AP_Logger_Log_Startup_messages() for GPS initialization data
 * 
 * Source: /ArduSub/Log.cpp:Log_Write_Vehicle_Startup_Messages()
 */
void Sub::Log_Write_Vehicle_Startup_Messages()
{
    // Log initial submarine control mode and reason for startup state documentation
    // Essential for understanding submarine configuration at dive start
    logger.Write_Mode((uint8_t)control_mode, control_mode_reason);
    
    // Log submarine home position and AHRS origin for navigation reference
    // Critical for post-dive position analysis and coordinate system validation
    ahrs.Log_Write_Home_And_Origin();
    
    // Log GPS system startup state including satellite status and initial position
    // Important for submarine surface operations and dive site documentation
    gps.Write_AP_Logger_Log_Startup_messages();
}


/**
 * @section SUBMARINE_LOGGING_USAGE Usage Guidelines for Submarine Data Logging
 * 
 * **Logging Configuration:**
 * - Enable appropriate log masks via parameters (LOG_BITMASK, LOG_FILE_DSRMROT)
 * - Configure logging rates based on mission requirements and storage capacity
 * - Use LOG_FILE_MB_FREE to reserve storage space for critical underwater operations
 * 
 * **Data Analysis Workflow:**
 * 1. Download logs via MAVLink after dive operations
 * 2. Use Mission Planner, MAVExplorer, or custom tools for analysis
 * 3. Focus on CTUN messages for depth control performance evaluation
 * 4. Analyze GUIP messages for autonomous navigation accuracy assessment
 * 5. Correlate generic data messages (D16, D32, DFLT) with mission events
 * 
 * **Performance Optimization:**
 * - Monitor logger buffer usage during high-rate underwater operations
 * - Adjust logging rates based on available storage and mission duration
 * - Use selective logging masks to focus on mission-critical data streams
 * - Consider external storage (SD cards) for extended underwater missions
 * 
 * **Safety Considerations:**
 * - Ensure logging system functionality before underwater operations
 * - Verify adequate storage space for complete dive mission duration
 * - Test log download capabilities for post-dive analysis requirements
 * - Maintain backup logging methods for critical safety data preservation
 * 
 * @note All submarine logging functions require HAL_LOGGING_ENABLED to be defined
 * @see AP_Logger documentation for complete logging system configuration details
 * @see Mission Planner Log Review for graphical analysis of submarine log data
 */

#endif // HAL_LOGGING_ENABLED
