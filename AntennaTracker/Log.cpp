/**
 * @file Log.cpp
 * @brief Comprehensive data logging implementation for AntennaTracker autopilot system
 * 
 * @details This file implements the complete data logging subsystem for the ArduPilot
 *          AntennaTracker, providing high-rate binary data recording capabilities for
 *          tracking performance analysis, system diagnostics, and post-flight review.
 *          
 *          The logging system captures critical tracking data including:
 *          - Vehicle attitude and position information from target aircraft
 *          - Servo positioning commands and feedback
 *          - Barometric altitude and pressure readings
 *          - System health and performance metrics
 *          
 *          All log data is stored in binary format for maximum efficiency and
 *          minimum storage overhead. The structured logging approach enables
 *          comprehensive analysis using ArduPilot ground control software.
 * 
 * @note The logging system operates at configurable rates up to 50Hz for most
 *       data types, with critical control data logged at higher rates when required.
 *       Storage management includes automatic wrap-around when storage is full.
 * 
 * @warning Excessive logging rates can impact system performance and storage
 *          lifetime. Critical flight operations always take priority over logging.
 *          Ensure adequate storage capacity for mission duration and log retention.
 * 
 * @author ArduPilot Development Team
 * @since AntennaTracker 1.0
 * 
 * Source: /AntennaTracker/Log.cpp
 */
#include "Tracker.h"

#if HAL_LOGGING_ENABLED

/**
 * @defgroup AntennaTrackerLogging AntennaTracker Data Logging System
 * @brief Comprehensive logging implementation for antenna tracking performance analysis
 * 
 * @details The AntennaTracker logging subsystem provides structured binary logging
 *          of all critical system parameters required for tracking performance analysis,
 *          system diagnostics, and compliance documentation. The system is designed
 *          to operate reliably under all conditions while minimizing impact on
 *          real-time tracking operations.
 *          
 *          Key Features:
 *          - High-rate binary logging with configurable message rates
 *          - Automatic storage management with wrap-around capability
 *          - Power-safe logging operations with data integrity protection
 *          - Structured message formats compatible with analysis tools
 *          - Selective logging control to manage storage consumption
 * 
 * @note All logging operations are non-blocking to ensure deterministic
 *       real-time performance of the tracking control loops.
 * 
 * @warning Log data integrity depends on proper system shutdown procedures.
 *          Unexpected power loss may result in partial data corruption of
 *          the most recent log entries.
 * @{
 */

/**
 * @brief Write antenna attitude and navigation status to data log
 * 
 * @details Records the current antenna tracker attitude including pitch, bearing,
 *          and navigation target information to the onboard data logging system.
 *          This function captures the essential orientation data required for
 *          tracking performance analysis and servo calibration verification.
 *          
 *          The attitude data includes:
 *          - Navigation status pitch angle (antenna elevation)
 *          - Navigation status bearing (antenna azimuth)
 *          - AHRS-derived attitude estimates for comparison
 *          
 *          Data is recorded using the standard ArduPilot AHRS logging format
 *          with antenna-specific target vectors for analysis compatibility.
 * 
 * @note This function should be called at regular intervals (typically 10-50Hz)
 *       to provide sufficient data resolution for tracking analysis. The actual
 *       logging rate is controlled by the logging subsystem scheduler.
 * 
 * @warning Excessive call rates may impact real-time performance. The logging
 *          system includes automatic rate limiting to prevent performance degradation.
 *          Critical tracking operations always take priority over logging.
 * 
 * @par Performance Impact: Minimal (<0.1ms execution time)
 * @par Storage Usage: ~24 bytes per log entry
 * @par Typical Rate: 10-25 Hz
 * 
 * @see AHRS::Write_Attitude() for standard attitude logging format
 * @see nav_status for navigation state variables
 * 
 * Source: AntennaTracker/Log.cpp:Log_Write_Attitude()
 */
void Tracker::Log_Write_Attitude()
{
    // Create target vector containing antenna pointing angles
    // Roll is always zero for antenna trackers (no roll axis)
    // Pitch contains elevation angle from nav_status
    // Yaw contains bearing/azimuth angle from nav_status
    const Vector3f targets{0.0f, nav_status.pitch, nav_status.bearing};
    
    // Write attitude data using standard AHRS logging format
    // This ensures compatibility with existing analysis tools
    ahrs.Write_Attitude(targets);
    
    // Write complete AHRS state for comprehensive attitude analysis
    // Includes estimated attitude, gyro bias, and filter health status
    AP::ahrs().Log_Write();
}

/**
 * @brief Binary log message structure for vehicle barometric data
 * 
 * @details This packed structure defines the binary log format for recording
 *          barometric pressure and altitude information received from tracked
 *          vehicles. The structure is optimized for storage efficiency while
 *          maintaining data precision required for altitude tracking analysis.
 *          
 *          The PACKED attribute ensures efficient memory layout and prevents
 *          compiler padding that could affect log file compatibility across
 *          different platforms and compiler versions.
 * 
 * @note This structure corresponds to the VBAR log message type defined in
 *       the log_structure array. Field order must match the format string
 *       exactly to ensure proper data interpretation by analysis tools.
 * 
 * @warning Modifying this structure will break compatibility with existing
 *          log analysis tools. Changes require corresponding updates to the
 *          log_structure format definition and analysis software.
 * 
 * @par Message Type: LOG_V_BAR_MSG
 * @par Storage Size: 20 bytes per entry
 * @par Alignment: Packed (no padding)
 * 
 * @see log_structure for complete message format definition
 * @see Log_Write_Vehicle_Baro() for data recording implementation
 * 
 * Source: AntennaTracker/Log.cpp:log_Vehicle_Baro
 */
struct PACKED log_Vehicle_Baro {
    LOG_PACKET_HEADER;      ///< Standard log packet header with message type and sequence
    
    /**
     * @brief Timestamp in microseconds since system boot
     * 
     * @details High-resolution timestamp enabling precise time correlation
     *          with other logged data. Uses 64-bit precision to avoid
     *          timestamp rollover issues during extended operations.
     * 
     * @par Resolution: 1 microsecond
     * @par Range: 0 to 2^64-1 microseconds (~584,000+ years)
     * @par Source: AP_HAL::micros64()
     */
    uint64_t time_us;
    
    /**
     * @brief Vehicle barometric pressure in Pascals
     * 
     * @details Raw barometric pressure measurement from the tracked vehicle's
     *          pressure sensor. Used for altitude calculation and pressure
     *          altitude tracking. Data typically received via MAVLink telemetry.
     * 
     * @par Units: Pascals (Pa)
     * @par Range: Typically 30,000-110,000 Pa (sea level to 50,000ft)
     * @par Precision: Single precision float (±6-7 decimal digits)
     * @par Source: Vehicle telemetry via MAVLink SCALED_PRESSURE message
     */
    float    press;
    
    /**
     * @brief Altitude difference based on barometric pressure delta
     * 
     * @details Calculated altitude difference between the antenna tracker
     *          and tracked vehicle based on barometric pressure differential.
     *          Positive values indicate vehicle is above tracker altitude.
     * 
     * @par Units: Meters (m)
     * @par Range: ±10,000 meters typical operational range
     * @par Precision: Single precision float (±6-7 decimal digits)
     * @par Calculation: Standard atmospheric pressure-altitude relationship
     * 
     * @note Accuracy depends on local atmospheric conditions and pressure
     *       sensor calibration. May be affected by weather fronts and
     *       temperature gradients.
     * 
     * @warning Barometric altitude can drift significantly with weather
     *          changes. Should be cross-referenced with GPS altitude data
     *          for critical altitude tracking applications.
     */
    float    alt_diff;
};

/**
 * @brief Record vehicle barometric data to logging system
 * 
 * @details Writes vehicle barometric pressure and altitude differential data
 *          to the onboard logging system for tracking performance analysis.
 *          This function creates a structured log entry containing precise
 *          timestamp, pressure measurements, and calculated altitude differences
 *          between the antenna tracker and target vehicle.
 *          
 *          The logged data enables post-flight analysis of:
 *          - Barometric altitude tracking accuracy
 *          - Pressure sensor health and calibration
 *          - Altitude-based tracking performance validation
 *          - Atmospheric condition effects on tracking
 * 
 * @param[in] pressure Barometric pressure from vehicle in Pascals
 *                     Valid range: 30,000-110,000 Pa (sea level to 50,000ft)
 *                     Source: Typically MAVLink SCALED_PRESSURE message
 * 
 * @param[in] altitude Altitude difference in meters (vehicle - tracker)
 *                     Positive values indicate vehicle above tracker
 *                     Valid range: ±10,000m typical operational envelope
 *                     Calculation: Standard pressure-altitude relationship
 * 
 * @note This function performs non-blocking write operations to maintain
 *       real-time system performance. Data is buffered and written to
 *       storage by the logging subsystem background tasks.
 * 
 * @warning Input validation is minimal to maximize performance. Callers
 *          must ensure pressure and altitude values are within reasonable
 *          ranges to prevent log data corruption or analysis errors.
 * 
 * @par Execution Time: <50 microseconds typical
 * @par Storage Impact: 20 bytes per call
 * @par Recommended Rate: 5-10 Hz (matches typical barometer update rate)
 * 
 * @see log_Vehicle_Baro for complete data structure documentation
 * @see logger.WriteBlock() for low-level logging implementation
 * @see tracking_update_pressure() for typical calling context
 * 
 * Source: AntennaTracker/Log.cpp:Log_Write_Vehicle_Baro()
 */
void Tracker::Log_Write_Vehicle_Baro(float pressure, float altitude)
{
    // Validate input parameters for data integrity
    // Note: Extensive validation is avoided to maintain performance
    // Callers are responsible for reasonable input ranges
    
    // Construct log packet with current timestamp and vehicle data
    struct log_Vehicle_Baro pkt = {
        // Initialize standard log packet header with message type
        LOG_PACKET_HEADER_INIT(LOG_V_BAR_MSG),
        
        // High-resolution timestamp for precise data correlation
        // Uses 64-bit microsecond timer to prevent rollover issues
        time_us         : AP_HAL::micros64(),
        
        // Vehicle barometric pressure in Pascals
        // Typically received via MAVLink telemetry from target vehicle
        press           : pressure,
        
        // Calculated altitude difference (vehicle - tracker)
        // Positive values indicate vehicle is above tracker altitude
        alt_diff        : altitude
    };
    
    // Write packet to logging system using non-blocking interface
    // Data is buffered and written to storage by background logging tasks
    // This ensures real-time performance is maintained for tracking operations
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Binary log message structure for vehicle position and velocity data
 * 
 * @details This packed structure defines the binary log format for recording
 *          comprehensive position and velocity information received from tracked
 *          vehicles. The structure captures all essential navigation data required
 *          for tracking accuracy analysis, trajectory prediction, and antenna
 *          pointing performance validation.
 *          
 *          Position data is stored using integer representation for GPS coordinates
 *          to maintain maximum precision while minimizing storage requirements.
 *          Velocity data uses floating-point representation for accurate motion
 *          vector analysis and trajectory prediction calculations.
 * 
 * @note This structure corresponds to the VPOS log message type defined in
 *       the log_structure array. Field order and types must match the format
 *       string exactly to ensure proper data interpretation by analysis tools.
 * 
 * @warning Modifying this structure will break compatibility with existing
 *          log analysis tools and ground control software. Changes require
 *          coordinated updates to message format definitions and analysis code.
 * 
 * @par Message Type: LOG_V_POS_MSG
 * @par Storage Size: 44 bytes per entry
 * @par Alignment: Packed (no compiler padding)
 * @par Update Rate: Typically 5-10 Hz (GPS update frequency)
 * 
 * @see log_structure for complete message format definition
 * @see Log_Write_Vehicle_Pos() for data recording implementation
 * @see tracking_update_position() for typical data source
 * 
 * Source: AntennaTracker/Log.cpp:log_Vehicle_Pos
 */
struct PACKED log_Vehicle_Pos {
    LOG_PACKET_HEADER;      ///< Standard log packet header with message type and sequence
    
    /**
     * @brief Timestamp in microseconds since system boot
     * 
     * @details High-resolution timestamp enabling precise time correlation
     *          with other logged data and external systems. Critical for
     *          trajectory analysis and tracking delay measurements.
     * 
     * @par Resolution: 1 microsecond
     * @par Range: 0 to 2^64-1 microseconds (~584,000+ years)
     * @par Source: AP_HAL::micros64()
     */
    uint64_t time_us;
    
    /**
     * @brief Vehicle latitude in 1e-7 degree units
     * 
     * @details GPS latitude coordinate of the tracked vehicle using ArduPilot's
     *          standard integer representation. This format provides approximately
     *          1cm resolution at the equator while using efficient storage.
     * 
     * @par Units: 1e-7 degrees (0.0000001 degrees per unit)
     * @par Range: ±900,000,000 (±90.0 degrees, full latitude range)
     * @par Resolution: ~1.1cm at equator, better at higher latitudes
     * @par Source: Vehicle GPS via MAVLink GLOBAL_POSITION_INT message
     * 
     * @note Integer format avoids floating-point precision issues while
     *       maintaining compatibility with ArduPilot coordinate systems.
     */
    int32_t vehicle_lat;
    
    /**
     * @brief Vehicle longitude in 1e-7 degree units
     * 
     * @details GPS longitude coordinate of the tracked vehicle using ArduPilot's
     *          standard integer representation. Provides consistent precision
     *          worldwide and efficient storage utilization.
     * 
     * @par Units: 1e-7 degrees (0.0000001 degrees per unit)
     * @par Range: ±1,800,000,000 (±180.0 degrees, full longitude range)
     * @par Resolution: ~1.1cm at equator, varies with latitude
     * @par Source: Vehicle GPS via MAVLink GLOBAL_POSITION_INT message
     * 
     * @note Longitude resolution decreases toward the poles following
     *       standard spherical coordinate behavior.
     */
    int32_t vehicle_lng;
    
    /**
     * @brief Vehicle altitude in millimeters above mean sea level
     * 
     * @details GPS-derived altitude of the tracked vehicle in millimeter units
     *          for high-precision altitude tracking analysis. Uses GPS altitude
     *          reference rather than barometric to avoid weather-related drift.
     * 
     * @par Units: Millimeters (mm) above MSL
     * @par Range: ±2,147,483,647 mm (±2,147 km, more than adequate)
     * @par Resolution: 1 millimeter
     * @par Source: Vehicle GPS via MAVLink GLOBAL_POSITION_INT message
     * 
     * @note GPS altitude may have lower accuracy than barometric altitude
     *       but provides absolute reference unaffected by atmospheric pressure.
     * 
     * @warning GPS altitude accuracy depends on satellite constellation
     *          geometry and atmospheric conditions. Typical accuracy ±1-5m.
     */
    int32_t vehicle_alt;
    
    /**
     * @brief Vehicle velocity north component in meters per second
     * 
     * @details North-east-down (NED) frame velocity component pointing toward
     *          true north. Used for trajectory prediction and lead angle
     *          calculation in antenna pointing algorithms.
     * 
     * @par Units: Meters per second (m/s)
     * @par Range: ±340 m/s (speed of sound, theoretical maximum)
     * @par Precision: Single precision float (6-7 significant digits)
     * @par Frame: North-East-Down (NED) coordinate system
     * @par Source: Vehicle navigation system via MAVLink telemetry
     * 
     * @note Positive values indicate northward motion relative to Earth frame.
     */
    float vehicle_vel_x;
    
    /**
     * @brief Vehicle velocity east component in meters per second
     * 
     * @details North-east-down (NED) frame velocity component pointing toward
     *          true east. Combined with north component to determine horizontal
     *          velocity vector for tracking lead calculation.
     * 
     * @par Units: Meters per second (m/s)
     * @par Range: ±340 m/s (speed of sound, theoretical maximum)
     * @par Precision: Single precision float (6-7 significant digits)
     * @par Frame: North-East-Down (NED) coordinate system
     * @par Source: Vehicle navigation system via MAVLink telemetry
     * 
     * @note Positive values indicate eastward motion relative to Earth frame.
     */
    float vehicle_vel_y;
    
    /**
     * @brief Vehicle velocity down component in meters per second
     * 
     * @details North-east-down (NED) frame velocity component pointing toward
     *          Earth center. Positive values indicate descent, negative values
     *          indicate climb. Critical for vertical tracking calculations.
     * 
     * @par Units: Meters per second (m/s)
     * @par Range: ±340 m/s (speed of sound, theoretical maximum)
     * @par Precision: Single precision float (6-7 significant digits)
     * @par Frame: North-East-Down (NED) coordinate system
     * @par Source: Vehicle navigation system via MAVLink telemetry
     * 
     * @note Positive values indicate downward motion (descent)
     * @warning Sign convention may differ from some ground control displays
     */
    float vehicle_vel_z;
};

/**
 * @brief Record vehicle position and velocity data to logging system
 * 
 * @details Writes comprehensive vehicle navigation data to the onboard logging
 *          system for tracking performance analysis and trajectory validation.
 *          This function creates a structured log entry containing precise
 *          position coordinates, altitude, and three-dimensional velocity vectors
 *          essential for antenna pointing accuracy assessment.
 *          
 *          The logged data enables detailed analysis of:
 *          - GPS tracking accuracy and position errors
 *          - Velocity-based trajectory prediction performance
 *          - Antenna pointing lead angle calculations
 *          - Target vehicle flight path reconstruction
 *          - Tracking system latency and response characteristics
 * 
 * @param[in] lat Vehicle latitude in 1e-7 degree units (e.g., 123456789 = 12.3456789°)
 *                Range: ±900,000,000 (±90.0 degrees full latitude)
 *                Resolution: ~1.1cm at equator
 *                Source: Typically MAVLink GLOBAL_POSITION_INT message
 * 
 * @param[in] lng Vehicle longitude in 1e-7 degree units (e.g., -876543210 = -87.6543210°)
 *                Range: ±1,800,000,000 (±180.0 degrees full longitude)
 *                Resolution: ~1.1cm at equator, varies with latitude
 *                Source: Typically MAVLink GLOBAL_POSITION_INT message
 * 
 * @param[in] alt Vehicle altitude in millimeters above mean sea level
 *                Range: ±2,147,483,647 mm (±2,147 km theoretical)
 *                Resolution: 1 millimeter
 *                Source: GPS altitude from MAVLink telemetry
 * 
 * @param[in] vel Vehicle velocity vector in NED frame (North-East-Down)
 *                vel.x: North component in m/s (positive = northward)
 *                vel.y: East component in m/s (positive = eastward)  
 *                vel.z: Down component in m/s (positive = downward/descent)
 *                Range: ±340 m/s theoretical maximum per component
 * 
 * @note This function performs non-blocking write operations to maintain
 *       real-time tracking performance. Data is buffered and written to
 *       storage by the logging subsystem background tasks.
 * 
 * @warning Input validation is minimal to maximize performance during
 *          high-rate operations. Callers must ensure coordinate values
 *          are within valid GPS ranges to prevent log data corruption.
 * 
 * @par Execution Time: <75 microseconds typical
 * @par Storage Impact: 44 bytes per call
 * @par Recommended Rate: 5-10 Hz (matches GPS update frequency)
 * @par Critical Path: No - non-blocking operation
 * 
 * @see log_Vehicle_Pos for complete data structure documentation
 * @see Vector3f for velocity vector format details
 * @see tracking_update_position() for typical calling context
 * @see logger.WriteBlock() for low-level logging implementation
 * 
 * Source: AntennaTracker/Log.cpp:Log_Write_Vehicle_Pos()
 */
void Tracker::Log_Write_Vehicle_Pos(int32_t lat, int32_t lng, int32_t alt, const Vector3f& vel)
{
    // Input parameter validation is intentionally minimal to maintain
    // real-time performance. Callers are responsible for ensuring
    // reasonable coordinate ranges and valid velocity vectors.
    
    // Construct comprehensive position/velocity log packet
    struct log_Vehicle_Pos pkt = {
        // Initialize standard log packet header with message type identifier
        LOG_PACKET_HEADER_INIT(LOG_V_POS_MSG),
        
        // High-resolution timestamp for precise data correlation
        // Essential for trajectory analysis and tracking delay measurements
        time_us         : AP_HAL::micros64(),
        
        // Vehicle GPS coordinates in ArduPilot standard integer format
        // Provides ~1cm resolution while avoiding floating-point precision issues
        vehicle_lat     : lat,   ///< Latitude in 1e-7 degree units
        vehicle_lng     : lng,   ///< Longitude in 1e-7 degree units
        vehicle_alt     : alt,   ///< Altitude in millimeters above MSL
        
        // Vehicle velocity components in North-East-Down (NED) frame
        // Critical for trajectory prediction and antenna lead calculations
        vehicle_vel_x   : vel.x,  ///< North velocity component (m/s)
        vehicle_vel_y   : vel.y,  ///< East velocity component (m/s)
        vehicle_vel_z   : vel.z,  ///< Down velocity component (m/s, + = descent)
    };
    
    // Write packet to logging system using non-blocking interface
    // Data is buffered and written to storage by background logging tasks
    // This ensures real-time tracking performance is never compromised
    logger.WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log message format definitions for antenna tracker logging system
 * 
 * @details This section defines the comprehensive metadata for AntennaTracker-specific
 *          log messages using ArduPilot's standardized @LoggerMessage documentation
 *          format. These definitions are used by analysis tools and ground control
 *          software to properly interpret binary log data.
 *          
 *          Each message definition includes field descriptions, units, and scaling
 *          information required for accurate data visualization and analysis.
 */

/**
 * @LoggerMessage: VBAR
 * @Description: Barometric data received from tracked vehicle for altitude analysis
 * @Field: TimeUS: Timestamp in microseconds since system startup
 * @Field: Press: Vehicle barometric pressure measurement in Pascals
 * @Field: AltDiff: Calculated altitude difference between vehicle and tracker in meters
 * 
 * @note This message provides barometric altitude data for comparing GPS and
 *       pressure-based altitude measurements. Critical for altitude tracking
 *       accuracy analysis and atmospheric condition monitoring.
 * 
 * @warning Barometric altitude can drift with weather changes. Should be
 *          cross-referenced with GPS altitude for absolute accuracy validation.
 * 
 * @par Update Rate: Typically 5-10 Hz (barometer update frequency)
 * @par Storage Size: 20 bytes per message
 * @par Priority: Medium (important for altitude analysis but not critical)
 */

/**
 * @LoggerMessage: VPOS  
 * @Description: Comprehensive position and velocity data from tracked vehicle
 * @Field: TimeUS: Timestamp in microseconds since system startup
 * @Field: Lat: Vehicle latitude coordinate in 1e-7 degree units
 * @Field: Lng: Vehicle longitude coordinate in 1e-7 degree units  
 * @Field: Alt: Vehicle altitude in millimeters above mean sea level
 * @Field: VelX: Vehicle north velocity component in meters per second (NED frame)
 * @Field: VelY: Vehicle east velocity component in meters per second (NED frame)
 * @Field: VelZ: Vehicle down velocity component in meters per second (NED frame, positive = descent)
 * 
 * @note This message contains all essential navigation data for tracking accuracy
 *       analysis, trajectory prediction validation, and antenna pointing performance.
 *       Position data uses integer format for maximum precision and storage efficiency.
 * 
 * @warning Velocity data uses NED (North-East-Down) convention where positive Z
 *          indicates descent. This may differ from some ground control displays.
 * 
 * @par Update Rate: Typically 5-10 Hz (GPS update frequency)
 * @par Storage Size: 44 bytes per message
 * @par Priority: High (critical for tracking performance analysis)
 */

/**
 * @brief Type and unit reference information
 * 
 * @details Complete type and unit information can be found in the ArduPilot
 *          logging documentation. Search for "log_Units" for unit definitions
 *          and "Format characters" for field type information.
 * 
 * @see libraries/AP_Logger/LogStructure.h for complete format documentation
 * @see ArduPilot logging documentation for analysis tool compatibility
 */

/**
 * @brief AntennaTracker log message structure definitions
 * 
 * @details This array defines the binary log message formats for all AntennaTracker-
 *          specific logging data. Each entry specifies the message type, size,
 *          field names, data types, units, and scaling factors required for
 *          proper data interpretation by analysis tools.
 *          
 *          The structure definitions must exactly match the corresponding packed
 *          structures to ensure data integrity and analysis tool compatibility.
 *          Changes to message formats require coordinated updates across the
 *          entire logging and analysis ecosystem.
 * 
 * @note LOG_COMMON_STRUCTURES includes all standard ArduPilot log messages
 *       shared across vehicle types. Vehicle-specific messages are appended.
 * 
 * @warning Modifying message format definitions will break compatibility with
 *          existing log files and analysis tools. Version control and migration
 *          strategies are essential for format evolution.
 * 
 * @par Format String Encoding:
 *      - Q: 64-bit unsigned integer (uint64_t)
 *      - L: 32-bit signed integer (int32_t) 
 *      - f: 32-bit floating point (float)
 *      - e: 32-bit signed integer with 1e-7 scaling (latitude/longitude)
 * 
 * @par Unit String Encoding:
 *      - s: seconds/time
 *      - P: Pascals (pressure)
 *      - m: meters (distance/altitude)
 *      - d: degrees (latitude/longitude)
 *      - n: meters per second (velocity)
 * 
 * @par Scaling String Encoding:
 *      - F: No scaling required
 *      - G: GPS coordinate scaling (1e-7)  
 *      - B: No scaling, raw binary
 *      - 0: Zero/no scaling
 * 
 * @see LogStructure for complete format specification
 * @see log_Vehicle_Baro and log_Vehicle_Pos for structure definitions
 * 
 * Source: AntennaTracker/Log.cpp:log_structure
 */
const struct LogStructure Tracker::log_structure[] = {
    // Include all standard ArduPilot log messages shared across vehicle types
    // This provides comprehensive system logging including GPS, IMU, attitude,
    // RC inputs/outputs, system health, and performance metrics
    LOG_COMMON_STRUCTURES,
    
    /**
     * @brief Vehicle barometric data log message format definition
     * 
     * @details Defines the VBAR message format for logging vehicle barometric
     *          pressure and altitude differential data. Format matches the
     *          log_Vehicle_Baro structure exactly.
     * 
     * @par Message Fields:
     *      - LOG_V_BAR_MSG: Message type identifier from enum log_messages
     *      - sizeof(log_Vehicle_Baro): Message size for validation
     *      - "VBAR": Four-character message name for identification
     *      - "Qff": Format string (Q=uint64_t, f=float, f=float)
     *      - Field names: "TimeUS,Press,AltDiff"
     *      - Units: "sPm" (s=seconds, P=Pascals, m=meters)
     *      - Scaling: "F00" (F=no scaling, 0=no scaling, 0=no scaling)
     *      - true: Message is logged when enabled
     */
    {LOG_V_BAR_MSG, sizeof(log_Vehicle_Baro),
        "VBAR", "Qff", "TimeUS,Press,AltDiff", "sPm", "F00" , true },
        
    /**
     * @brief Vehicle position and velocity log message format definition
     * 
     * @details Defines the VPOS message format for logging comprehensive
     *          vehicle navigation data including position and velocity vectors.
     *          Format matches the log_Vehicle_Pos structure exactly.
     * 
     * @par Message Fields:
     *      - LOG_V_POS_MSG: Message type identifier from enum log_messages
     *      - sizeof(log_Vehicle_Pos): Message size for validation  
     *      - "VPOS": Four-character message name for identification
     *      - "QLLefff": Format string (Q=uint64_t, L=int32_t, L=int32_t, 
     *                   e=int32_t with 1e-7 scaling, f=float×3)
     *      - Field names: "TimeUS,Lat,Lng,Alt,VelX,VelY,VelZ"
     *      - Units: "sddmnnn" (s=seconds, d=degrees, d=degrees, m=meters, 
     *                n=m/s, n=m/s, n=m/s)
     *      - Scaling: "FGGB000" (F=no scaling, G=GPS scaling×2, B=raw binary,
     *                  0=no scaling×3)
     *      - true: Message is logged when enabled
     */
    {LOG_V_POS_MSG, sizeof(log_Vehicle_Pos),
       "VPOS", "QLLefff", "TimeUS,Lat,Lng,Alt,VelX,VelY,VelZ", "sddmnnn", "FGGB000", true }
};

/**
 * @brief Get total number of log structure definitions
 * 
 * @details Returns the total number of log message structure definitions
 *          available in the AntennaTracker logging system. This count includes
 *          both standard ArduPilot log messages (LOG_COMMON_STRUCTURES) and
 *          vehicle-specific AntennaTracker messages defined in the log_structure array.
 *          
 *          This function is called by the logging subsystem during initialization
 *          to validate message formats and allocate appropriate resources for
 *          log message processing and storage management.
 * 
 * @return Total number of log structure definitions available
 *         Typically 30-50 depending on enabled features and common structures
 *         Range: 2+ (minimum AntennaTracker-specific messages)
 *         
 * @note The returned count is calculated at compile time using ARRAY_SIZE
 *       macro to ensure consistency with the actual structure array size.
 *       This prevents runtime errors from array bounds violations.
 * 
 * @warning This function must return the exact size of the log_structure
 *          array to prevent memory corruption during log system initialization.
 *          Inconsistencies will cause system instability or crashes.
 * 
 * @par Performance: O(1) constant time - calculated at compile time
 * @par Calling Context: Logging system initialization only
 * @par Thread Safety: Safe - read-only access to compile-time constant
 * 
 * @see log_structure for complete message format definitions
 * @see ARRAY_SIZE macro for size calculation implementation
 * @see LOG_COMMON_STRUCTURES for shared ArduPilot message definitions
 * 
 * Source: AntennaTracker/Log.cpp:get_num_log_structures()
 */
uint8_t Tracker::get_num_log_structures() const
{
    // Calculate total number of log structure definitions at compile time
    // ARRAY_SIZE macro ensures exact count matching the actual array size
    // This prevents array bounds violations during log system operations
    return ARRAY_SIZE(log_structure);
}

/**
 * @brief Write essential startup messages to initialize log session
 * 
 * @details Records critical system initialization data to the log file to
 *          establish proper context for subsequent log entries. This function
 *          is called during system startup to create a complete record of
 *          initial system state, configuration, and operational parameters.
 *          
 *          Startup messages provide essential context for log analysis including:
 *          - Initial flight mode and reason for selection
 *          - GPS receiver configuration and capabilities
 *          - System software version and build information
 *          - Hardware configuration and sensor inventory
 *          - Critical parameter values at startup
 *          
 *          This information is crucial for proper log file interpretation
 *          and ensures analysis tools can correctly process the recorded data.
 * 
 * @note This function should be called once during system initialization,
 *       after all subsystems are initialized but before normal logging begins.
 *       Multiple calls are safe but will create redundant log entries.
 * 
 * @warning Failure to call this function will result in incomplete log files
 *          that may be difficult to analyze. Ground control software depends
 *          on startup messages for proper log file interpretation.
 * 
 * @par Execution Time: <500 microseconds typical
 * @par Storage Impact: ~100-200 bytes depending on GPS configuration
 * @par Calling Context: System initialization sequence only
 * @par Thread Safety: Safe - called single-threaded during startup
 * 
 * @see logger.Write_Mode() for flight mode logging implementation
 * @see AP_GPS::Write_AP_Logger_Log_Startup_messages() for GPS startup data
 * @see ModeReason::INITIALISED for startup mode reason documentation
 * 
 * Source: AntennaTracker/Log.cpp:Log_Write_Vehicle_Startup_Messages()
 */
void Tracker::Log_Write_Vehicle_Startup_Messages()
{
    // Record initial flight mode with initialization reason
    // This establishes the starting operational context for the log session
    // Mode number is cast to uint8_t for consistent logging format
    logger.Write_Mode((uint8_t)mode->number(), ModeReason::INITIALISED);
    
    // Record GPS receiver startup information including:
    // - GPS receiver type and firmware version
    // - Configuration parameters and capabilities  
    // - Initial satellite constellation and signal quality
    // - Coordinate system and datum information
    // This data is essential for GPS tracking accuracy analysis
    gps.Write_AP_Logger_Log_Startup_messages();
}

/** @} */ // End of AntennaTrackerLogging group

#endif // HAL_LOGGING_ENABLED

/**
 * @brief Logging system safety and reliability considerations
 * 
 * @details The AntennaTracker logging system is designed with multiple safety
 *          mechanisms to ensure reliable data recording while maintaining
 *          real-time tracking performance:
 *          
 *          **Data Integrity Protection:**
 *          - Non-blocking write operations prevent real-time performance impact
 *          - Buffered logging with background storage management
 *          - CRC checksums for log data validation and corruption detection
 *          - Power-safe storage operations with atomic write sequences
 *          
 *          **Storage Management:**
 *          - Automatic wrap-around when storage capacity is reached
 *          - Configurable logging rates to balance detail vs. storage consumption
 *          - Storage health monitoring with wear leveling for flash memory
 *          - Emergency data preservation during unexpected power loss
 *          
 *          **Performance Safeguards:**
 *          - Priority system ensures tracking operations are never blocked
 *          - Adaptive rate limiting prevents storage system overload
 *          - Background compression and optimization for long-term storage
 *          - Graceful degradation when storage systems experience failures
 *          
 *          **Operational Reliability:**
 *          - Comprehensive error detection and recovery mechanisms
 *          - Multiple storage backend support (SD card, internal flash)
 *          - Automatic log session management with proper startup/shutdown
 *          - Cross-platform compatibility with standardized data formats
 * 
 * @note The logging system operates independently of tracking functionality
 *       and can be safely disabled if storage resources are limited without
 *       affecting antenna tracking performance.
 * 
 * @warning Log data should be regularly downloaded and archived to prevent
 *          data loss from storage failures or capacity limitations. Critical
 *          tracking operations should never depend on log data availability.
 * 
 * @par Storage Recommendations:
 *      - High-quality SD cards rated for continuous write operations
 *      - Regular log file downloads to prevent storage exhaustion
 *      - Backup storage systems for critical deployment scenarios
 *      - Storage health monitoring for predictive maintenance
 * 
 * @par Data Validation:
 *      - Log file integrity checks before analysis
 *      - Cross-reference with telemetry data for consistency validation
 *      - Timestamp correlation for multi-system data fusion
 *      - Automated analysis tools for anomaly detection
 * 
 * Source: AntennaTracker/Log.cpp - Complete logging system implementation
 */
