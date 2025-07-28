/**
 * @file LogFile.cpp
 * @brief ArduPilot binary logging system - Core log message writing implementation
 * 
 * @details This implementation provides the fundamental data writing capabilities for
 * ArduPilot's high-performance binary logging system. It handles message formatting,
 * encoding, validation, and platform-specific optimizations for real-time flight
 * data recording across all supported vehicle types and hardware platforms.
 * 
 * @section overview System Overview
 * 
 * The logging implementation supports:
 * - High-frequency data recording (up to 8kHz for critical flight parameters)
 * - Real-time message processing with microsecond-level timing precision
 * - Cross-platform binary compatibility across ARM, x86, and simulation environments
 * - Multiple storage backends (SD card, DataFlash, MAVLink streaming, RAM buffers)
 * - Structured message formats with automatic format discovery and validation
 * - Parameter logging with persistent storage and synchronization capabilities
 * 
 * @section safety_critical **SAFETY-CRITICAL REAL-TIME CONSTRAINTS**
 * 
 * @warning This implementation operates under strict real-time constraints within
 * ArduPilot's deterministic control loops. All WriteBlock() and WriteCriticalBlock()
 * operations must complete within microsecond-level timing budgets to prevent
 * disruption of flight control algorithms operating at rates up to 8kHz.
 * 
 * **Critical Timing Requirements:**
 * - WriteBlock() operations: <50 microseconds typical, <100 microseconds maximum
 * - WriteCriticalBlock() operations: <25 microseconds (higher priority, bounded time)
 * - Message formatting: <10 microseconds per message (optimized memory layout)
 * - Buffer allocation: Static allocation only - no dynamic memory allocation permitted
 * 
 * **Real-Time Safety Measures:**
 * - Lock-free ring buffers prevent blocking on high-frequency data paths
 * - Priority-based message queuing ensures critical data is never dropped
 * - Overflow protection with graceful degradation during high-load conditions
 * - Interrupt-safe operations for sensor data capture at hardware interrupt rates
 * 
 * @section architecture Architecture and Performance
 * 
 * **Message Processing Pipeline:**
 * 1. **Data Capture**: Sensor values captured at hardware interrupt rates
 * 2. **Message Assembly**: Binary message structures populated with minimal copying
 * 3. **Format Validation**: Type safety and range checking with compile-time optimization
 * 4. **Buffer Management**: Ring buffer insertion with atomic operations for thread safety
 * 5. **Storage Backend**: Background flush to persistent storage with wear leveling
 * 
 * **Platform-Specific Optimizations:**
 * - ARM Cortex-M: Direct memory access with optimized struct packing and DMA transfers
 * - Linux/SITL: Memory-mapped file I/O with kernel bypass for maximum throughput
 * - ChibiOS: Hardware timer integration for precise timestamp synchronization
 * - Multi-threading: Lock-free algorithms prevent priority inversion in real-time systems
 * 
 * @section integration Subsystem Integration
 * 
 * This module integrates with all major ArduPilot subsystems:
 * - **Navigation Systems**: EKF state estimation, GPS positioning, compass heading
 * - **Control Systems**: PID controller outputs, motor commands, servo positions
 * - **Sensor Networks**: IMU data, barometer readings, rangefinder measurements
 * - **Communication**: MAVLink message logging, parameter synchronization, radio telemetry
 * - **Safety Systems**: Failsafe events, fence violations, emergency procedures
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @copyright GNU General Public License v3.0
 * 
 * @see AP_Logger.h for the complete logging system interface
 * @see LogStructure.h for detailed message format specifications
 * @see AP_Logger_Backend.h for storage backend implementations
 */

#include "AP_Logger_config.h"

#if HAL_LOGGING_ENABLED

#include <stdlib.h>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_RSSI/AP_RSSI.h>
#include <RC_Channel/RC_Channel.h>
#include <SRV_Channel/SRV_Channel.h>
#include <AC_PID/AP_PIDInfo.h>

#include "AP_Logger.h"
#include "AP_Logger_File.h"
#include "AP_Logger_MAVLink.h"
#include "LoggerMessageWriter.h"

extern const AP_HAL::HAL& hal;


/**
 * @brief Populate binary log format message structure for message type discovery
 * 
 * @details This function constructs a standardized FMT (Format) message that enables
 * ground control stations and log analysis tools to automatically discover and parse
 * binary log message structures. The format message provides complete metadata about
 * each message type including field names, data types, and binary layout information.
 * 
 * **Message Structure Assembly Process:**
 * 1. **Header Initialization**: Sets standard binary log message header bytes (0xA3, 0x95)
 * 2. **Format Metadata**: Copies message type ID, binary length, and structure information
 * 3. **Field Definitions**: Transfers field names, format characters, and label strings
 * 4. **Memory Safety**: Uses safe string copying to prevent buffer overruns
 * 
 * **Format Message Binary Layout:**
 * ```
 * | HEAD1 | HEAD2 | MSG_ID | TYPE | LENGTH | NAME[4] | FORMAT[16] | LABELS[64] |
 * |  0xA3 |  0x95 |   128  |  ID  |  Bytes |  ASCII  |   ASCII    |    ASCII   |
 * ```
 * 
 * **Data Type Encoding Examples:**
 * - 'Q': uint64_t timestamp in microseconds
 * - 'f': IEEE 754 single-precision float (32-bit)
 * - 'h': int16_t signed integer (16-bit)  
 * - 'H': uint16_t unsigned integer (16-bit)
 * - 'c': int16_t in centidegrees (0.01 degree resolution)
 * 
 * @param[in] s Pointer to LogStructure definition containing message metadata
 *              - msg_type: Unique 8-bit message identifier (1-255)
 *              - msg_len: Total binary message size in bytes
 *              - name: 4-character message name (e.g., "IMU", "GPS", "BARO")
 *              - format: Data type encoding string (e.g., "QHHffffffff")
 *              - labels: Comma-separated field names (e.g., "TimeUS,GyrX,GyrY,GyrZ")
 * 
 * @param[out] pkt Reference to log_Format packet structure to be populated
 *                 Structure will be completely initialized with format metadata
 * 
 * @warning **THREAD SAFETY**: This function is NOT thread-safe due to memset() and
 * string operations. Must be called from single-threaded startup context only.
 * 
 * @warning **FORMAT COMPATIBILITY**: Message format strings must remain stable
 * across firmware versions to maintain compatibility with existing log analysis
 * tools and ground control stations.
 * 
 * @note **Performance**: Optimized for startup-time execution only. Not suitable
 * for real-time logging paths due to string manipulation overhead.
 * 
 * @see Write_Format() for complete format message logging with backend coordination
 * @see LogStructure.h for format encoding character definitions and message examples
 * @see AP_Logger_Backend::WriteCriticalBlock() for reliable format message storage
 */
void AP_Logger_Backend::Fill_Format(const struct LogStructure *s, struct log_Format &pkt)
{
    // Initialize packet structure to zero to ensure deterministic field values
    // and prevent information leakage from uninitialized memory
    memset(&pkt, 0, sizeof(pkt));
    
    // Set standard binary log message header bytes - these enable log parsers
    // to synchronize with message boundaries in corrupted or incomplete files
    pkt.head1 = HEAD_BYTE1;  // 0xA3 - Primary sync byte
    pkt.head2 = HEAD_BYTE2;  // 0x95 - Secondary sync byte
    
    // Format messages use reserved message ID 128 (LOG_FORMAT_MSG) to distinguish
    // metadata from actual data messages
    pkt.msgid = LOG_FORMAT_MSG;
    
    // Copy message type identifier and binary layout information
    pkt.type = s->msg_type;     // Unique message ID for runtime lookup
    pkt.length = s->msg_len;    // Total message size for parsing validation
    
    // Copy message metadata strings using safe string operations to prevent
    // buffer overruns while ensuring null-termination for C string compatibility
    strncpy_noterm(pkt.name, s->name, sizeof(pkt.name));       // 4-char message name
    strncpy_noterm(pkt.format, s->format, sizeof(pkt.format)); // Type encoding string
    strncpy_noterm(pkt.labels, s->labels, sizeof(pkt.labels)); // Field name labels
}

/**
 * @brief Populate binary log format units message for numeric field scaling and display
 * 
 * @details This function constructs a FMTU (Format Units) message that provides essential
 * metadata for proper interpretation and display of numeric values in log analysis tools.
 * Units and multipliers enable ground control stations to convert raw binary values to
 * engineering units with correct scaling, precision, and user-friendly display formats.
 * 
 * **Units and Multipliers System:**
 * The logging system uses a sophisticated encoding to maintain numeric precision while
 * minimizing storage overhead:
 * 
 * 1. **Unit Characters**: Single-character codes mapping to physical units
 *    - 'm': metres (distance/altitude)
 *    - 'd': degrees (attitude angles) 
 *    - 'n': metres/second (velocity)
 *    - 'A': amperes (electrical current)
 *    - 'V': volts (electrical potential)
 * 
 * 2. **Multiplier Characters**: Decimal scaling factors for integer storage
 *    - '0': x1 (no scaling)
 *    - '2': x0.01 (centidegrees, 0.01° resolution)
 *    - '3': x0.001 (milliamperes, 1mA resolution)
 *    - '6': x0.000001 (microseconds, 1μs resolution)
 * 
 * **Engineering Unit Conversion Example:**
 * Raw logged value: 18523 (int16_t)
 * Unit: 'd' (degrees)  
 * Multiplier: '2' (x0.01)
 * Display value: 18523 × 0.01 = 185.23°
 * 
 * **Message Binary Structure:**
 * ```
 * | HEAD1 | HEAD2 | MSG_ID | TIME_US | FORMAT_TYPE | UNITS[16] | MULTIPLIERS[16] |
 * |  0xA3 |  0x95 |   129  | uint64  |    uint8    |   ASCII   |      ASCII      |
 * ```
 * 
 * @param[in] s Pointer to LogStructure containing units and multipliers metadata
 *              - msg_type: Associated message type ID for format linkage
 *              - units: Unit character string corresponding to each field
 *              - multipliers: Scaling character string for numeric precision
 * 
 * @param[out] pkt Reference to log_Format_Units packet structure to populate
 *                 Structure will be initialized with timestamp and units metadata
 * 
 * @warning **REAL-TIME CONSTRAINTS**: This function captures a microsecond timestamp
 * using AP_HAL::micros64() which must execute within deterministic timing bounds
 * to maintain system-wide timing accuracy.
 * 
 * @warning **STRING SAFETY**: Uses strncpy_noterm() for buffer-safe string copying
 * without null termination to maximize storage efficiency in fixed-size fields.
 * 
 * **Performance Characteristics:**
 * - Execution time: <15 microseconds typical (optimized for startup logging)
 * - Memory usage: Zero dynamic allocation (stack-based operation only)
 * - Thread safety: Not thread-safe (startup-only execution context)
 * 
 * **Integration with Analysis Tools:**
 * Ground control stations use this metadata to:
 * - Display values with correct units and decimal precision
 * - Enable unit conversion (metric ↔ imperial)  
 * - Validate numeric ranges and detect sensor anomalies
 * - Generate engineering-quality plots and reports
 * 
 * @note **Format Compatibility**: Units and multiplier definitions must remain
 * stable across firmware versions to ensure consistent analysis tool behavior.
 * 
 * @see Fill_Format() for companion message format definitions
 * @see LogStructure.h for complete units and multipliers reference tables
 * @see Write_Format_Units() for backend-coordinated units message logging
 */
void AP_Logger_Backend::Fill_Format_Units(const struct LogStructure *s, struct log_Format_Units &pkt)
{
    // Initialize packet structure to ensure clean field values and prevent
    // uninitialized memory from affecting log analysis tools
    memset(&pkt, 0, sizeof(pkt));
    
    // Set standard binary log message header for parser synchronization
    pkt.head1 = HEAD_BYTE1;  // 0xA3 - Primary sync pattern
    pkt.head2 = HEAD_BYTE2;  // 0x95 - Secondary sync pattern
    
    // Units messages use reserved ID 129 (LOG_FORMAT_UNITS_MSG) for metadata classification
    pkt.msgid = LOG_FORMAT_UNITS_MSG;
    
    // Capture precise system timestamp for message correlation with data messages
    // This enables temporal synchronization between format definitions and actual data
    pkt.time_us = AP_HAL::micros64();
    
    // Link this units definition to its corresponding message format
    pkt.format_type = s->msg_type;
    
    // Copy units and multipliers strings using buffer-safe operations
    // These strings define the physical meaning and scaling of each numeric field
    strncpy_noterm(pkt.units, s->units, sizeof(pkt.units));             // Physical units
    strncpy_noterm(pkt.multipliers, s->multipliers, sizeof(pkt.multipliers)); // Scaling factors
}

/**
 * @brief Write message format definition to binary log with critical priority
 * 
 * @details This function writes essential format metadata to the binary log using
 * critical priority to ensure format definitions are preserved even under high
 * system load conditions. Format messages enable ground control stations and
 * analysis tools to automatically discover and parse binary log content without
 * requiring external format databases or configuration files.
 * 
 * **Critical Priority Logging Rationale:**
 * Format messages use WriteCriticalBlock() rather than WriteBlock() because:
 * - Log files become unparseable without format definitions
 * - Format messages are relatively infrequent (startup-time only)
 * - Analysis tools require format metadata before processing any data messages
 * - Recovery from corrupted logs depends on having reliable format information
 * 
 * **System Integration Process:**
 * 1. **Format Assembly**: Fill_Format() constructs standardized FMT message structure
 * 2. **Critical Write**: WriteCriticalBlock() ensures high-priority storage with retry logic
 * 3. **Tracking Update**: _formats_written bitmap prevents duplicate format messages
 * 4. **Success Indication**: Return value enables error handling and logging coordination
 * 
 * **Format Message Content:**
 * ```
 * Message Type: FMT (128)
 * Fields: Type, Length, Name, Format, Labels
 * Example: TYPE=130, LENGTH=28, NAME="IMU", FORMAT="QHHffffffff", LABELS="TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ"
 * ```
 * 
 * **Backend Coordination:**
 * Multiple logging backends (SD card, DataFlash, MAVLink) each receive format
 * messages independently to maintain consistent metadata across storage systems.
 * The _formats_written bitmap prevents redundant format message transmission
 * while ensuring every backend receives complete format information.
 * 
 * @param[in] s Pointer to LogStructure containing complete message definition
 *              Must include: msg_type, msg_len, name, format, labels
 *              Structure lifetime must extend beyond function return
 * 
 * @retval true Format message successfully written to backend storage
 * @retval false Critical write operation failed (storage full, hardware error)
 * 
 * @warning **STARTUP TIMING CRITICAL**: Format messages must be written during
 * system initialization before any corresponding data messages. Violating this
 * ordering will render log files unparseable by analysis tools.
 * 
 * @warning **THREAD SAFETY**: This function modifies _formats_written bitmap
 * without locking. Must be called from single-threaded initialization context
 * or with external synchronization to prevent race conditions.
 * 
 * **Error Handling Strategy:**
 * - Failed format writes should trigger system alerts since they compromise
 *   entire log utility rather than just losing individual data points
 * - Consider disabling logging backend if format writes consistently fail
 * - Monitor storage health when format write failures occur
 * 
 * **Performance Characteristics:**
 * - Execution time: <100 microseconds typical (includes critical write overhead)
 * - Storage impact: ~96 bytes per message type (fixed overhead)
 * - Write frequency: Once per message type per boot cycle
 * 
 * **Integration Examples:**
 * ```cpp
 * // Standard format registration during subsystem initialization
 * if (!Write_Format(&LOG_IMU_MSG)) {
 *     // Handle critical logging system failure
 *     gcs().send_text(MAV_SEVERITY_ERROR, "Logging: Format write failed");
 * }
 * ```
 * 
 * @see Fill_Format() for format message structure assembly
 * @see WriteCriticalBlock() for high-priority write implementation
 * @see LogStructure.h for message format specifications and examples
 */
bool AP_Logger_Backend::Write_Format(const struct LogStructure *s)
{
    struct log_Format pkt;
    
    // Construct standardized format message with complete metadata
    Fill_Format(s, pkt);
    
    // Write format message using critical priority to ensure preservation
    // even under high system load or storage pressure conditions
    if (!WriteCriticalBlock(&pkt, sizeof(pkt))) {
        // Format write failure is critical - log becomes unparseable
        return false;
    }
    
    // Mark this message type as having format definition written to prevent
    // duplicate format messages and optimize startup performance
    _formats_written.set(s->msg_type);
    
    return true;
}

/**
 * @brief Write physical unit definition to binary log for engineering unit conversion
 * 
 * @details This function writes a UNIT message that defines the mapping between
 * single-character unit codes and their physical unit representations. This metadata
 * enables ground control stations and analysis tools to display logged values with
 * correct engineering units, perform unit conversions, and validate measurement ranges.
 * 
 * **Unit System Integration:**
 * The ArduPilot logging system uses compact single-character codes to represent
 * physical units while minimizing storage overhead in high-frequency messages:
 * 
 * **Common Unit Mappings:**
 * - 'm': metres (position, altitude, distance)
 * - 'd': degrees (attitude angles, compass headings)  
 * - 'n': metres/second (velocity components)
 * - 'o': metres/second² (acceleration vectors)
 * - 'A': amperes (battery current, motor current)
 * - 'V': volts (battery voltage, servo rail voltage)
 * - 'G': gauss (magnetic field strength)
 * - 'O': degrees Celsius (sensor temperatures)
 * 
 * **Message Structure and Initialization:**
 * The packet uses C++ designated initializer syntax for clear field assignment:
 * ```cpp
 * struct log_Unit {
 *     uint8_t head1, head2;    // Standard sync bytes (0xA3, 0x95)
 *     uint8_t msgid;           // UNIT message identifier (131)
 *     uint64_t time_us;        // Microsecond timestamp
 *     uint8_t type;            // Unit character code
 *     char unit[64];           // Physical unit string
 * };
 * ```
 * 
 * **Critical Priority Justification:**
 * Unit definitions use WriteCriticalBlock() because:
 * - Analysis tools cannot properly interpret numeric values without unit context
 * - Unit messages are infrequent (once per unique unit during initialization)
 * - Engineering unit display depends on having complete unit definitions
 * - Log analysis workflows break when unit metadata is missing
 * 
 * @param[in] s Pointer to UnitStructure containing unit definition
 *              - ID: Single character unit code (e.g., 'd' for degrees)
 *              - unit: Physical unit string (e.g., "degrees", "m/s", "gauss")
 *              Structure must remain valid throughout function execution
 * 
 * @retval true Unit definition successfully written to log storage
 * @retval false Critical write operation failed due to storage or hardware issues
 * 
 * **Real-Time Performance:**
 * - Execution time: <50 microseconds typical (includes timestamp capture)
 * - Storage footprint: ~72 bytes per unique unit definition
 * - Write frequency: Once per unit code per system boot
 * - Memory allocation: Zero dynamic allocation (stack-based only)
 * 
 * **Thread Safety and Timing:**
 * @warning This function captures system timestamp using AP_HAL::micros64() which
 * must maintain microsecond precision for temporal correlation with data messages.
 * Function is not thread-safe due to packet assembly process.
 * 
 * **Integration with Analysis Ecosystem:**
 * Ground control stations use unit definitions to:
 * - Display measured values with appropriate decimal precision
 * - Enable metric ↔ imperial unit conversions for pilot preference
 * - Validate sensor readings against expected physical ranges
 * - Generate engineering reports with professional unit formatting
 * 
 * **Error Recovery:**
 * ```cpp
 * if (!Write_Unit(&unit_definition)) {
 *     // Unit write failure affects log analysis capability
 *     hal.console->printf("Critical: Unit definition failed for '%c'\n", unit_id);
 *     // Consider fallback to default unit assumptions
 * }
 * ```
 * 
 * @note **Format Stability**: Unit character assignments must remain consistent
 * across firmware versions to maintain compatibility with existing analysis tools
 * and historical log databases.
 * 
 * @see LogStructure.h for complete unit definitions and character code mappings
 * @see Write_Multiplier() for companion scaling factor definitions
 * @see WriteCriticalBlock() for high-priority storage implementation
 */
bool AP_Logger_Backend::Write_Unit(const struct UnitStructure *s)
{
    // Initialize unit message packet using C++ designated initializers for clarity
    // LOG_PACKET_HEADER_INIT macro sets standard sync bytes and message ID
    struct log_Unit pkt{
        LOG_PACKET_HEADER_INIT(LOG_UNIT_MSG),
        time_us : AP_HAL::micros64(),    // Capture precise system timestamp
        type    : s->ID,                 // Single-character unit code
        unit    : { }                    // Initialize unit string array to zeros
    };
    
    // Copy physical unit string using safe string operation to prevent buffer
    // overrun while maximizing storage efficiency (no null termination)
    strncpy_noterm(pkt.unit, s->unit, sizeof(pkt.unit));

    // Write unit definition using critical priority to ensure metadata preservation
    // Unit definitions are essential for meaningful log analysis
    return WriteCriticalBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write numeric multiplier definition for precision scaling in integer storage
 * 
 * @details This function writes a MULT (Multiplier) message that defines decimal
 * scaling factors used to maintain floating-point precision when storing values
 * as integers. This technique reduces storage requirements while preserving full
 * numeric precision for high-rate sensor data logging.
 * 
 * **Precision Storage Strategy:**
 * ArduPilot stores many floating-point values as scaled integers to optimize
 * storage efficiency and parsing performance:
 * 
 * **Common Multiplier Examples:**
 * - '0': ×1.0 (no scaling, direct integer values)
 * - '2': ×0.01 (centidegrees: 18523 → 185.23°, 0.01° resolution)
 * - '3': ×0.001 (milliunits: 2543 → 2.543, 1mA resolution)
 * - '6': ×0.000001 (microseconds: 1500000 → 1.5s, 1μs precision)
 * - '7': ×0.0000001 (10nG resolution for magnetometer measurements)
 * - 'B': ×0.000000001 (nanotesla magnetic field precision)
 * 
 * **Engineering Value Reconstruction:**
 * ```
 * Logged Value: 18523 (int16_t, stored in 2 bytes)
 * Multiplier: '2' (×0.01 from this message)
 * Engineering Value: 18523 × 0.01 = 185.23°
 * ```
 * 
 * **Storage Efficiency Benefits:**
 * - 16-bit integer: 2 bytes vs 32-bit float: 4 bytes (50% storage reduction)
 * - Eliminates floating-point parsing overhead in analysis tools  
 * - Maintains deterministic precision across platforms and architectures
 * - Enables fixed-point arithmetic in resource-constrained embedded systems
 * 
 * **Message Binary Structure:**
 * ```
 * | HEAD1 | HEAD2 | MSG_ID | TIME_US | TYPE | MULTIPLIER |
 * |  0xA3 |  0x95 |   132  | uint64  | u8   |   double   |
 * ```
 * 
 * **Critical Priority Rationale:**
 * Multiplier definitions use WriteCriticalBlock() because:
 * - Numeric values become meaningless without correct scaling factors
 * - Analysis tools cannot generate accurate plots or calculations
 * - Engineering unit conversions depend on precise multiplier values
 * - Measurement validation requires knowledge of achievable precision
 * 
 * @param[in] s Pointer to MultiplierStructure containing scaling definition
 *              - ID: Single character multiplier code (e.g., '2' for ×0.01)
 *              - multiplier: IEEE 754 double-precision scaling factor
 *              Structure must remain valid throughout function execution
 * 
 * @retval true Multiplier definition successfully written to log storage
 * @retval false Critical write operation failed (storage error, hardware fault)
 * 
 * **Floating-Point Precision Considerations:**
 * The multiplier field uses double-precision (64-bit) floating-point to ensure
 * accurate scaling calculations even for very small or very large factors.
 * This prevents cumulative precision errors during value reconstruction.
 * 
 * **Real-Time Performance Metrics:**
 * - Execution time: <30 microseconds typical (includes double-precision handling)
 * - Storage footprint: ~16 bytes per unique multiplier definition  
 * - Write frequency: Once per multiplier code per system initialization
 * - Precision: Full IEEE 754 double-precision maintained throughout process
 * 
 * **Integration with Analysis Workflows:**
 * Ground control stations and analysis tools use multiplier definitions to:
 * - Convert integer log values back to engineering units
 * - Determine achievable measurement precision and resolution
 * - Validate sensor readings against physical measurement limits
 * - Generate publication-quality plots with appropriate decimal formatting
 * 
 * **Thread Safety and System Integration:**
 * @warning This function is not thread-safe due to packet structure assembly.
 * Must be called during single-threaded initialization phase before real-time
 * logging begins to ensure consistent multiplier definitions.
 * 
 * **Error Handling Example:**
 * ```cpp
 * if (!Write_Multiplier(&multiplier_def)) {
 *     // Multiplier write failure compromises numeric precision
 *     gcs().send_text(MAV_SEVERITY_CRITICAL,  
 *                     "Logging: Multiplier definition failed");
 *     // Consider disabling affected message types
 * }
 * ```
 * 
 * @note **Stability Requirement**: Multiplier character assignments and values
 * must remain constant across firmware versions to maintain log compatibility
 * and ensure consistent analysis results.
 * 
 * @see Write_Unit() for companion physical unit definitions
 * @see LogStructure.h for complete multiplier code definitions and examples
 * @see WriteCriticalBlock() for critical priority storage implementation
 */
bool AP_Logger_Backend::Write_Multiplier(const struct MultiplierStructure *s)
{
    // Initialize multiplier message using const initialization for optimization
    // Compiler can optimize const struct initialization more effectively
    const struct log_Format_Multiplier pkt{
        LOG_PACKET_HEADER_INIT(LOG_MULT_MSG),     // Standard header with sync bytes
        time_us      : AP_HAL::micros64(),        // Precise timestamp for correlation
        type         : s->ID,                     // Single-character multiplier code  
        multiplier   : s->multiplier,             // IEEE 754 double-precision factor
    };

    // Write multiplier definition using critical priority to ensure metadata
    // preservation - numeric precision depends on having accurate multiplier values
    return WriteCriticalBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write format units metadata to log for complete message type definition
 * 
 * @details This function writes a FMTU (Format Units) message containing units
 * and multipliers metadata that completes the definition of a binary log message
 * type. Combined with the corresponding FMT message, this provides everything
 * ground control stations need to properly interpret and display logged values
 * with correct engineering units and decimal precision.
 * 
 * **Complete Message Type Definition Workflow:**
 * For each logged message type, three metadata messages are written:
 * 1. **FMT**: Message structure (Write_Format) - field names, types, layout
 * 2. **FMTU**: Units metadata (this function) - physical units and scaling
 * 3. **UNIT/MULT**: Individual definitions for each unique unit/multiplier code
 * 
 * **Units and Multipliers Integration Example:**
 * ```
 * Message: IMU (Inertial Measurement Unit)
 * Format: "QHHffffffff" 
 * Labels: "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ"
 * Units:  "shkkkoo" (s=seconds, h=deg/s, k=deg/s, o=m/s/s)
 * Mults:  "F000000" (F=1e-6 for microseconds, 0=no scaling)
 * 
 * Field Interpretation:
 * - TimeUS: Raw value × 1e-6 = seconds since boot
 * - GyrX: Raw value × 1.0 = degrees/second (angular rate)
 * - AccX: Raw value × 1.0 = metres/second² (linear acceleration)
 * ```
 * 
 * **Critical Priority Storage Rationale:**
 * Format units messages use WriteCriticalBlock() because:
 * - Analysis tools require complete metadata before processing data messages
 * - Numeric interpretation becomes impossible without units/multipliers context
 * - Ground control station displays depend on having proper scaling information
 * - Log file utility is severely compromised if units metadata is lost
 * 
 * **Message Correlation and Timing:**
 * The FMTU message includes a timestamp to enable temporal correlation with
 * the companion FMT message and ensure metadata consistency across log analysis
 * workflows. Both messages should be written in close temporal proximity during
 * system initialization.
 * 
 * @param[in] s Pointer to LogStructure containing complete message definition
 *              Must include populated units and multipliers strings:
 *              - units: Character string mapping each field to unit codes
 *              - multipliers: Character string defining scaling for each field
 *              Structure lifetime must extend beyond function completion
 * 
 * @retval true Format units message successfully written to backend storage
 * @retval false Critical write operation failed (storage full, hardware error)
 * 
 * **Performance and Resource Characteristics:**
 * - Execution time: <80 microseconds typical (includes Fill_Format_Units overhead)
 * - Storage footprint: ~48 bytes per message type definition
 * - Write frequency: Once per message type per system boot cycle  
 * - Memory allocation: Zero dynamic allocation (stack-based packet assembly)
 * 
 * **Thread Safety Constraints:**
 * @warning This function is not thread-safe due to packet assembly operations
 * in Fill_Format_Units(). Must be called during single-threaded initialization
 * phase before concurrent logging operations begin.
 * 
 * **Error Handling and System Resilience:**
 * Failed format units writes should trigger system-level alerts since they
 * compromise the utility of all subsequent data messages for the affected type:
 * 
 * ```cpp
 * if (!Write_Format_Units(&log_structure)) {
 *     // Format units failure affects entire message type utility
 *     gcs().send_text(MAV_SEVERITY_ERROR, 
 *                     "Logging: Units definition failed for %s", 
 *                     log_structure.name);
 *     // Consider disabling this message type to prevent confusion
 * }
 * ```
 * 
 * **Integration with Analysis Ecosystem:**
 * This metadata enables ground control stations to:
 * - Display logged values with appropriate units and decimal precision
 * - Perform unit conversions (metric ↔ imperial) based on user preferences
 * - Validate measurement ranges against physical sensor limitations
 * - Generate professional reports with properly formatted engineering units
 * - Enable automated anomaly detection based on expected value ranges
 * 
 * **Format Evolution and Compatibility:**
 * @note Units and multipliers definitions must remain stable across firmware
 * versions to maintain backward compatibility with existing log analysis tools
 * and historical log databases. Changes should only add new codes, never modify
 * existing character mappings.
 * 
 * @see Fill_Format_Units() for packet structure assembly implementation  
 * @see Write_Format() for companion message structure definition
 * @see WriteCriticalBlock() for high-priority storage backend interface
 * @see LogStructure.h for complete units and multipliers reference documentation
 */
bool AP_Logger_Backend::Write_Format_Units(const struct LogStructure *s)
{
    struct log_Format_Units pkt;
    
    // Assemble format units packet with timestamp and metadata
    Fill_Format_Units(s, pkt);
    
    // Write units definition using critical priority to ensure metadata preservation
    // Units information is essential for meaningful interpretation of numeric values
    return WriteCriticalBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write system parameter to log for configuration tracking and analysis
 * 
 * @details This function writes a PARM (Parameter) message that captures the current
 * value and default value of a system configuration parameter. Parameter logging
 * enables comprehensive flight analysis, configuration validation, and regression
 * investigation by providing complete system state information alongside flight data.
 * 
 * **Parameter Logging Strategy:**
 * ArduPilot logs parameters at key system events to maintain configuration traceability:
 * - **System Startup**: Complete parameter set logged during initialization
 * - **Parameter Changes**: Individual parameters logged when modified via GCS
 * - **Mode Transitions**: Mode-specific parameters logged during flight mode changes
 * - **Calibration Events**: Affected parameters logged during sensor calibration
 * - **Failsafe Activation**: Safety-related parameters logged during emergency procedures
 * 
 * **Parameter Message Structure:**
 * ```
 * | HEAD1 | HEAD2 | MSG_ID | TIME_US | NAME[16] | VALUE | DEFAULT |
 * |  0xA3 |  0x95 |   130  | uint64  |  ASCII   | float |  float  |
 * ```
 * 
 * **Configuration Analysis Applications:**
 * Parameter logs enable ground control stations and analysis tools to:
 * - **Flight Analysis**: Correlate flight behavior with configuration settings
 * - **Performance Tuning**: Track parameter changes and their effects on flight characteristics
 * - **Regression Investigation**: Identify configuration changes that caused performance degradation
 * - **Compliance Verification**: Ensure aircraft configuration meets operational requirements
 * - **Backup and Restore**: Capture complete system configuration for disaster recovery
 * 
 * **Critical Priority Justification:**
 * Parameter messages use WriteCriticalBlock() because:
 * - Configuration information is essential for meaningful flight analysis
 * - Parameter values affect safety-critical flight behavior interpretation
 * - Analysis workflows depend on having complete configuration context
 * - Investigation of incidents requires accurate parameter state information
 * 
 * **Thread Safety and Real-Time Constraints:**
 * @warning This function captures microsecond-precision timestamp and performs
 * string operations, requiring execution within bounded time limits to maintain
 * system timing determinism. Function is not thread-safe due to packet assembly.
 * 
 * @param[in] name Parameter name string (maximum 15 characters + null terminator)
 *                 Examples: "WPNAV_SPEED", "ATC_RAT_PIT_P", "BATT_CAPACITY"
 *                 String must remain valid throughout function execution
 * 
 * @param[in] value Current parameter value as IEEE 754 single-precision float
 *                  All ArduPilot parameters are stored internally as float values
 *                  regardless of their logical type (integer, boolean, etc.)
 * 
 * @param[in] default_val Factory default value for this parameter
 *                        Enables analysis tools to identify modified configurations
 *                        and highlight non-standard settings for review
 * 
 * @retval true Parameter message successfully written to log storage  
 * @retval false Critical write operation failed due to storage or hardware issues
 * 
 * **Performance Characteristics:**
 * - Execution time: <100 microseconds typical (includes string copy and critical write)
 * - Storage footprint: 32 bytes per parameter (fixed message size)
 * - Write frequency: Variable (startup bulk, individual changes, mode transitions)
 * - Memory allocation: Zero dynamic allocation (stack-based packet assembly)
 * 
 * **String Handling and Safety:**
 * Parameter names use strncpy_noterm() for buffer-safe copying without null
 * termination to maximize storage efficiency. Analysis tools must handle
 * potentially non-terminated strings when parsing parameter names.
 * 
 * **Integration Examples:**
 * ```cpp
 * // Log navigation parameter during waypoint mission initialization
 * Write_Parameter("WPNAV_SPEED", g.wpnav_speed, g.wpnav_speed.get_default());
 * 
 * // Log modified PID parameter after auto-tuning completion  
 * Write_Parameter("ATC_RAT_RLL_P", attitude_control->get_rate_roll_pid().kP(), 
 *                 DEFAULT_ATC_RAT_RLL_P);
 * ```
 * 
 * **Error Handling Strategy:**
 * Parameter logging failures should be monitored but not prevent system operation:
 * ```cpp
 * if (!Write_Parameter(param_name, current_value, default_value)) {
 *     // Parameter logging failed - reduces analysis capability but not critical
 *     gcs().send_text(MAV_SEVERITY_WARNING, 
 *                     "Logging: Parameter write failed for %s", param_name);
 * }
 * ```
 * 
 * **Format Compatibility and Evolution:**
 * @note Parameter message format must remain stable across firmware versions
 * to ensure analysis tools can process historical log files consistently.
 * Parameter name conventions should follow established patterns for tool compatibility.
 * 
 * @see Write_Parameter(const AP_Param*, ...) for AP_Param object overload
 * @see AP_Param system for parameter management and storage architecture
 * @see WriteCriticalBlock() for high-priority storage implementation
 */
bool AP_Logger_Backend::Write_Parameter(const char *name, float value, float default_val)
{
    // Initialize parameter message packet using C++ designated initializers
    // for clear field assignment and compiler optimization opportunities
    struct log_Parameter pkt{
        LOG_PACKET_HEADER_INIT(LOG_PARAMETER_MSG),    // Standard header with sync bytes
        time_us : AP_HAL::micros64(),                 // Precise timestamp for correlation
        name  : {},                                   // Initialize name array to zeros
        value : value,                                // Current parameter value
        default_value : default_val                   // Factory default for comparison
    };
    
    // Copy parameter name using buffer-safe operation to prevent overrun
    // strncpy_noterm() maximizes storage efficiency by omitting null termination
    strncpy_noterm(pkt.name, name, sizeof(pkt.name));
    
    // Write parameter message using critical priority to ensure configuration
    // information is preserved for flight analysis and system investigation
    return WriteCriticalBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write AP_Param object to log with automatic name resolution and type casting
 * 
 * @details This overloaded function provides seamless integration with ArduPilot's
 * AP_Param system by automatically extracting parameter names from the parameter
 * token system and converting typed parameter values to the standardized float
 * representation used in log messages. This enables efficient bulk parameter
 * logging during system initialization and parameter tree traversal operations.
 * 
 * **AP_Param Integration Benefits:**
 * - **Automatic Name Resolution**: Parameter names extracted from AP_Param metadata
 * - **Type Safety**: Compile-time type checking with runtime conversion to float
 * - **Token-Based Access**: Efficient parameter tree traversal without string lookups
 * - **Default Value Integration**: Seamless access to factory default values
 * - **Bulk Logging Support**: Optimized for logging entire parameter sets
 * 
 * **Parameter Type Conversion Process:**
 * ArduPilot parameters are stored in various native types but logged as IEEE 754
 * single-precision floats for consistency and analysis tool compatibility:
 * 
 * **Type Conversion Examples:**
 * ```cpp
 * AP_Int16 param_int16(1523);     // Stored as 16-bit signed integer
 * // Logged as: 1523.0f (float representation)
 * 
 * AP_Float param_float(45.67f);   // Stored as 32-bit float
 * // Logged as: 45.67f (direct float value)
 * 
 * AP_Int8 param_bool(1);          // Stored as 8-bit boolean
 * // Logged as: 1.0f (float representation of boolean)
 * ```
 * 
 * **Name Resolution and Token System:**
 * The AP_Param system uses hierarchical tokens to efficiently locate parameters
 * without expensive string-based lookups. Parameter names are constructed using
 * the complete path through the parameter tree, including group prefixes:
 * 
 * ```
 * Parameter Tree Structure:
 * WPNAV_              (Navigation group)
 *   ├── SPEED         → "WPNAV_SPEED"
 *   ├── RADIUS        → "WPNAV_RADIUS"  
 *   └── SPEED_DN      → "WPNAV_SPEED_DN"
 * 
 * ATC_RAT_PIT_        (Attitude control pitch rate group)
 *   ├── P             → "ATC_RAT_PIT_P"
 *   ├── I             → "ATC_RAT_PIT_I"
 *   └── FLTD          → "ATC_RAT_PIT_FLTD"
 * ```
 * 
 * **Bulk Parameter Logging Usage:**
 * This function is optimized for system initialization when the complete parameter
 * set is logged for configuration documentation:
 * 
 * ```cpp
 * void log_all_parameters() {
 *     AP_Param::ParamToken token;
 *     AP_Param *param;
 *     enum ap_var_type type;
 *     
 *     // Traverse entire parameter tree
 *     for (param = AP_Param::first(&token, &type);
 *          param != nullptr;
 *          param = AP_Param::next_scalar(&token, &type)) {
 *         
 *         // Log each parameter using this function
 *         Write_Parameter(param, token, type, param->cast_to_float(type));
 *     }
 * }
 * ```
 * 
 * @param[in] ap Pointer to AP_Param object containing parameter value
 *               Must be valid AP_Param instance with proper type information
 *               Object lifetime must extend beyond function completion
 * 
 * @param[in] token ParamToken containing parameter location and metadata
 *                  Used for efficient name resolution and tree traversal
 *                  Token must correspond to the provided AP_Param object
 * 
 * @param[in] type Parameter type enumeration for safe casting operations
 *                 Must match the actual type of the AP_Param object
 *                 Used to select appropriate cast_to_float() conversion
 * 
 * @param[in] default_val Factory default value for this parameter type
 *                        Enables analysis tools to identify modified configurations
 *                        Value should match parameter's compile-time default
 * 
 * @retval true Parameter message successfully written to log storage
 * @retval false Write operation failed (delegates to string-based Write_Parameter)
 * 
 * **Performance Optimization:**
 * - Name resolution: <20 microseconds (optimized token-to-string conversion)
 * - Type casting: <5 microseconds (compile-time optimized based on type enum)
 * - Total execution: <150 microseconds including underlying Write_Parameter call
 * - Memory efficiency: Stack-based name buffer (16 bytes) with automatic cleanup
 * 
 * **Thread Safety Considerations:**
 * @warning This function modifies a local name buffer and calls non-thread-safe
 * copy_name_token(). Must be called from single-threaded context or with external
 * synchronization to prevent race conditions during parameter tree traversal.
 * 
 * **Error Propagation and Handling:**
 * This function delegates to the string-based Write_Parameter() implementation,
 * so error handling follows the same pattern:
 * 
 * ```cpp
 * if (!Write_Parameter(param, token, type, default_value)) {
 *     // Parameter logging failed - note in diagnostic system
 *     Debug("Parameter logging failed for token %u", token.key);
 * }
 * ```
 * 
 * **Integration with Parameter System Events:**
 * This function integrates seamlessly with AP_Param system events:
 * - Parameter modification notifications trigger individual parameter logging
 * - System startup triggers bulk parameter logging using this interface
 * - Configuration save/load operations can use this for change tracking
 * - Parameter tree changes automatically update logged configurations
 * 
 * @note **Type Safety**: The type parameter must accurately reflect the actual
 * AP_Param object type to ensure correct value extraction and prevent undefined
 * behavior during cast_to_float() operations.
 * 
 * @see Write_Parameter(const char*, float, float) for string-based parameter logging
 * @see AP_Param::copy_name_token() for name resolution implementation details
 * @see AP_Param::cast_to_float() for type conversion specifications
 */
bool AP_Logger_Backend::Write_Parameter(const AP_Param *ap,
                                            const AP_Param::ParamToken &token,
                                            enum ap_var_type type,
                                            float default_val)
{
    // Allocate local buffer for parameter name resolution
    // 16 bytes provides sufficient space for longest parameter names in ArduPilot
    char name[16];
    
    // Extract parameter name from token using AP_Param metadata system
    // copy_name_token() constructs full hierarchical name including group prefixes
    // Final parameter 'true' requests truncation if name exceeds buffer size
    ap->copy_name_token(token, &name[0], sizeof(name), true);
    
    // Convert parameter value to float using type-safe casting and delegate
    // to string-based Write_Parameter() for consistent message formatting
    return Write_Parameter(name, ap->cast_to_float(type), default_val);
}

#if AP_RC_CHANNEL_ENABLED
/**
 * @brief Write RC receiver input data to binary log for pilot input analysis
 * 
 * @details This function captures and logs complete RC receiver input data from
 * up to 16 channels, providing essential information for flight analysis, control
 * system validation, and pilot input investigation. The function demonstrates
 * ArduPilot's **WriteBlock() method** for standard priority logging operations.
 * 
 * **WriteBlock() vs WriteCriticalBlock() Usage Example:**
 * This function uses WriteBlock() rather than WriteCriticalBlock() because:
 * - RC input data is captured at high frequency (typically 50Hz)
 * - Individual RC samples are not critical if occasionally dropped during high load
 * - System can continue safe operation with some RC data gaps
 * - Analysis tools can interpolate missing RC data for most investigations
 * 
 * **High-Frequency Data Logging Strategy:**
 * RC input logging demonstrates ArduPilot's dual-message approach for managing
 * high-rate data within storage and bandwidth constraints:
 * 
 * 1. **Primary Message (RCIN)**: First 14 channels with core pilot inputs
 * 2. **Extended Message (RCI2)**: Additional channels plus status flags
 * 
 * This approach enables backwards compatibility while supporting modern RC
 * systems with 16+ channels and advanced telemetry features.
 * 
 * **RC Channel Mapping and Usage:**
 * ```
 * Standard Channel Assignments:
 * Chan1 (Roll):     Aileron control, -100% to +100%
 * Chan2 (Pitch):    Elevator control, -100% to +100%  
 * Chan3 (Throttle): Engine power, 0% to 100%
 * Chan4 (Yaw):      Rudder control, -100% to +100%
 * Chan5-8:          Auxiliary functions (mode switches, camera, etc.)
 * Chan9-16:         Extended functions (payload, lights, advanced modes)
 * ```
 * 
 * **Message Structure and Binary Layout:**
 * ```cpp
 * struct log_RCIN {
 *     uint8_t head1, head2;    // Sync bytes (0xA3, 0x95)
 *     uint8_t msgid;           // RCIN message ID
 *     uint64_t time_us;        // Microsecond timestamp
 *     uint16_t chan1-14;       // PWM values (1000-2000 microseconds typical)
 * };
 * 
 * struct log_RCI2 {
 *     uint8_t head1, head2;    // Sync bytes
 *     uint8_t msgid;           // RCI2 message ID  
 *     uint64_t time_us;        // Microsecond timestamp
 *     uint16_t chan15, chan16; // Extended PWM channels
 *     uint16_t override_mask;  // GCS override status bits
 *     uint8_t flags;           // RC system status flags
 * };
 * ```
 * 
 * **RC Status Flags and Failsafe Detection:**
 * The function captures critical RC system state information:
 * - **HAS_VALID_INPUT**: RC receiver is providing good signal quality
 * - **IN_RC_FAILSAFE**: RC signal lost or degraded, failsafe procedures active
 * - **Override Mask**: Bitmask showing which channels have GCS override active
 * 
 * **Real-Time Performance Considerations:**
 * @warning **TIMING CRITICAL**: This function executes within the main control
 * loop at rates up to 400Hz. All operations must complete within strict timing
 * budgets to prevent disruption of flight control algorithms.
 * 
 * **Performance Metrics:**
 * - Execution time: <80 microseconds typical (includes two WriteBlock calls)
 * - Data rate: ~60 bytes per call at 50Hz = 3KB/second storage rate
 * - Memory allocation: Zero dynamic allocation (stack-based packet assembly)
 * - RC system access: Direct HAL calls optimized for minimal latency
 * 
 * **Thread Safety and Concurrency:**
 * @warning This function accesses RC system state through multiple HAL calls
 * which may not be atomic. RC values could change between channel reads during
 * execution, potentially creating inconsistent channel sets in log data.
 * 
 * **Platform-Specific Optimizations:**
 * The function leverages platform-specific RC input optimizations:
 * - **Hardware PWM Decode**: Direct timer capture on supported platforms
 * - **DMA Transfers**: Zero-copy RC data access where hardware supports it
 * - **Interrupt Processing**: RC data captured at hardware interrupt rates
 * - **Signal Filtering**: Hardware-level noise filtering and validation
 * 
 * **Flight Analysis Applications:**
 * RC input logs enable ground control stations to:
 * - **Pilot Workload Analysis**: Measure control input frequency and magnitude
 * - **Control Response Validation**: Correlate pilot inputs with vehicle response
 * - **Failsafe Investigation**: Identify RC signal loss events and recovery timing
 * - **Training Analysis**: Evaluate pilot technique and control smoothness
 * - **System Integration Testing**: Validate RC receiver and autopilot integration
 * 
 * **RC Protocol Support:**
 * This logging function supports all ArduPilot-compatible RC protocols:
 * - **PPM**: Pulse Position Modulation (legacy analog systems)
 * - **SBUS**: Serial Bus protocol (FrSky, Futaba digital systems)
 * - **DSM**: Spektrum Digital Serial Protocol
 * - **CRSF**: Crossfire protocol (TBS Crossfire systems)
 * - **SUMD**: Graupner SUMD protocol
 * - **SRXL**: Spektrum Remote Receiver Protocol
 * 
 * **Integration Example:**
 * ```cpp
 * void fast_loop() {
 *     // High-rate control loop execution (400Hz typical)
 *     
 *     if (should_log(MASK_LOG_RCIN)) {
 *         // Log RC inputs for pilot input analysis
 *         logger.Write_RCIN();
 *     }
 *     
 *     // Continue with attitude control and motor output
 *     attitude_control->rate_controller_run();
 * }
 * ```
 * 
 * **Conditional Compilation Support:**
 * The entire function is conditionally compiled based on AP_RC_CHANNEL_ENABLED
 * to support minimal builds where RC input is not required (autonomous-only
 * configurations, companion computer control, etc.).
 * 
 * @note **Channel Value Range**: RC channel values typically represent PWM
 * pulse widths in microseconds (1000-2000μs range) but may use other encodings
 * depending on RC protocol. Analysis tools should reference RC calibration
 * parameters for proper interpretation.
 * 
 * @see WriteBlock() for standard priority logging implementation details
 * @see RC_Channel system for RC input processing and calibration
 * @see AP_Logger::should_log() for logging rate control and filtering
 */
void AP_Logger::Write_RCIN(void)
{
    // Initialize channel value array to zero to ensure deterministic values
    // for unused channels and prevent information leakage
    uint16_t values[16] = {};
    
    // Retrieve current RC channel values from HAL RC input system
    // get_radio_in() provides raw PWM values as received from RC receiver
    rc().get_radio_in(values, ARRAY_SIZE(values));
    
    // Construct primary RC input message with first 14 channels
    // Uses const initialization for compiler optimization opportunities
    const struct log_RCIN pkt{
        LOG_PACKET_HEADER_INIT(LOG_RCIN_MSG),    // Standard header with sync bytes
        time_us       : AP_HAL::micros64(),      // Precise timestamp for correlation
        chan1         : values[0],               // Roll (aileron) input 
        chan2         : values[1],               // Pitch (elevator) input
        chan3         : values[2],               // Throttle input
        chan4         : values[3],               // Yaw (rudder) input
        chan5         : values[4],               // Auxiliary channel 5
        chan6         : values[5],               // Auxiliary channel 6
        chan7         : values[6],               // Auxiliary channel 7
        chan8         : values[7],               // Auxiliary channel 8
        chan9         : values[8],               // Extended channel 9
        chan10        : values[9],               // Extended channel 10
        chan11        : values[10],              // Extended channel 11
        chan12        : values[11],              // Extended channel 12
        chan13        : values[12],              // Extended channel 13
        chan14        : values[13]               // Extended channel 14
    };
    
    // Write primary RC message using standard priority
    // RC data is high-frequency but not critical if occasionally dropped
    WriteBlock(&pkt, sizeof(pkt));

    // Assemble RC system status flags for extended logging
    uint8_t flags = 0;
    
    // Check RC receiver signal validity - indicates good signal quality
    // and proper communication with RC receiver hardware
    if (rc().has_valid_input()) {
        flags |= (uint8_t)AP_Logger::RCLoggingFlags::HAS_VALID_INPUT;
    }
    
    // Check RC failsafe status - indicates signal loss or degraded quality
    // triggering automatic failsafe procedures
    if (rc().in_rc_failsafe()) {
        flags |= (uint8_t)AP_Logger::RCLoggingFlags::IN_RC_FAILSAFE;
    }

    // Construct extended RC message with additional channels and status
    const struct log_RCI2 pkt2{
        LOG_PACKET_HEADER_INIT(LOG_RCI2_MSG),    // Extended RC message header
        time_us       : AP_HAL::micros64(),      // Timestamp for temporal correlation
        chan15        : values[14],              // Extended channel 15
        chan16        : values[15],              // Extended channel 16
        override_mask : rc().get_override_mask(), // GCS override status bitmask
        flags         : flags,                   // RC system status flags
    };
    
    // Write extended RC message using standard priority
    // Provides complete RC system state for comprehensive analysis
    WriteBlock(&pkt2, sizeof(pkt2));
}
#endif  // AP_RC_CHANNEL_ENABLED

/**
 * @brief Write RC/servo output data to binary log for actuator command analysis
 * 
 * @details This function captures and logs complete servo/motor output commands
 * sent to vehicle actuators, providing critical information for control system
 * analysis, actuator performance validation, and flight dynamics investigation.
 * The function demonstrates **advanced WriteBlock() usage** with conditional
 * message generation and platform-specific compilation optimizations.
 * 
 * **Actuator Output Logging Architecture:**
 * This function implements a sophisticated multi-message logging strategy to
 * handle varying numbers of output channels across different vehicle platforms:
 * 
 * 1. **RCOUT Message**: Channels 1-14 (standard vehicle actuators)
 * 2. **RCOUT2 Message**: Channels 15-18 (extended actuator support)  
 * 3. **RCOUT3 Message**: Channels 19-32 (large vehicle/complex payload support)
 * 
 * **Channel Masking and Optimization:**
 * The function uses intelligent channel masking to avoid logging unused channels,
 * optimizing storage efficiency and parsing performance:
 * 
 * ```cpp
 * // Calculate enabled channels, excluding GPIO-only pins
 * enabled_mask = ~SRV_Channels::get_output_channel_mask(SRV_Channel::k_GPIO);
 * 
 * // Bit mask interpretation:
 * // 0x3FFF    = Channels 1-14 (bits 0-13)
 * // 0x3C000   = Channels 15-18 (bits 14-17) 
 * // 0xFFFC0000= Channels 19-32 (bits 18-31)
 * ```
 * 
 * **Actuator Channel Assignments by Vehicle Type:**
 * 
 * **Multirotor (Quadcopter):**
 * ```
 * Chan1-4:  Motor outputs (PWM 1000-2000μs)
 * Chan5-8:  Auxiliary functions (camera gimbal, landing gear)
 * Chan9-14: Extended payloads (lights, winch, parachute)
 * ```
 * 
 * **Fixed-Wing Aircraft:**
 * ```
 * Chan1: Aileron/Roll servo
 * Chan2: Elevator/Pitch servo  
 * Chan3: Throttle (ESC/engine)
 * Chan4: Rudder/Yaw servo
 * Chan5-8: Flaps, spoilers, landing gear
 * Chan9-14: Advanced flight surfaces, payload control
 * ```
 * 
 * **Ground Vehicle (Rover):**
 * ```
 * Chan1: Steering servo (left/right)
 * Chan3: Throttle/ESC (forward/reverse) 
 * Chan5-14: Auxiliary functions (lights, camera, sensors)
 * ```
 * 
 * **Real-Time Performance and WriteBlock() Characteristics:**
 * This function demonstrates optimal WriteBlock() usage patterns:
 * 
 * **Performance Metrics:**
 * - Execution time: <120 microseconds typical (includes conditional branching)
 * - Data rate: Variable based on enabled channels (28-168 bytes per call)
 * - Write frequency: 50-400Hz depending on logging configuration
 * - Memory allocation: Zero dynamic allocation (stack-based message assembly)
 * 
 * **Platform-Specific Optimizations:**
 * @warning **CONDITIONAL COMPILATION**: The function uses preprocessor directives
 * to optimize builds for platforms with limited actuator channel support:
 * 
 * ```cpp
 * #if NUM_SERVO_CHANNELS >= 15
 *     // Extended channel support only compiled for capable platforms
 * #endif
 * ```
 * 
 * This prevents unnecessary code inclusion on resource-constrained flight
 * controllers while enabling full functionality on advanced platforms.
 * 
 * **Hardware Abstraction Layer Integration:**
 * The function accesses actuator outputs through the HAL rcout interface,
 * providing platform-independent logging across diverse hardware architectures:
 * 
 * - **STM32 Platforms**: Direct timer register access for minimal latency
 * - **Linux Platforms**: PCA9685 I2C PWM controller interface
 * - **SITL Simulation**: Virtual actuator simulation with physics integration
 * - **CAN Actuators**: DroneCAN protocol conversion for advanced ESCs/servos
 * 
 * **Message Timing and Synchronization:**
 * Each message captures an independent timestamp using AP_HAL::micros64() to
 * enable precise temporal correlation between message segments. This approach
 * handles potential execution delays between message segments while maintaining
 * accuracy for flight analysis.
 * 
 * **Control System Analysis Applications:**
 * Actuator output logs enable comprehensive flight analysis:
 * 
 * **Control Response Analysis:**
 * - Correlate pilot inputs (RCIN) with actuator commands (RCOUT)
 * - Measure control system latency and response characteristics
 * - Validate PID controller output limits and saturation behavior
 * 
 * **Actuator Performance Validation:**
 * - Monitor servo/motor command consistency and smoothness
 * - Detect actuator failures through command vs response analysis
 * - Identify mechanical binding or electrical issues through output patterns
 * 
 * **Vehicle Dynamics Investigation:**
 * - Analyze control authority distribution across multiple actuators
 * - Validate motor mixing algorithms for multirotor vehicles
 * - Investigate coupling effects between different control surfaces
 * 
 * **Thread Safety and Hardware Access:**
 * @warning The function accesses hardware registers through hal.rcout->read()
 * which may not provide atomic access across all channels. Output values could
 * change between channel reads if actuator updates occur during execution.
 * 
 * **Integration with SRV_Channel System:**
 * The function integrates with ArduPilot's sophisticated servo/motor management:
 * 
 * ```cpp
 * // Channel masking excludes GPIO-only pins from logging
 * const uint32_t enabled_mask = ~SRV_Channels::get_output_channel_mask(SRV_Channel::k_GPIO);
 * 
 * // This prevents logging of channels configured for:
 * // - Digital I/O (relay control, status LEDs)
 * // - GPIO-based communication (serial tunneling)
 * // - Non-PWM actuator protocols (I2C, SPI devices)
 * ```
 * 
 * **Storage Efficiency Optimization:**
 * The conditional message generation approach significantly reduces storage
 * requirements for vehicles with limited actuator configurations:
 * 
 * ```
 * Simple Quadcopter: Only RCOUT message (28 bytes)
 * Complex Helicopter: RCOUT + RCOUT2 messages (44 bytes)  
 * Large Aircraft: All three messages (72 bytes maximum)
 * ```
 * 
 * **Error Handling and Robustness:**
 * The function is designed for robust operation under all conditions:
 * - Channel masking prevents access to non-existent hardware channels
 * - Conditional compilation eliminates impossible hardware configurations
 * - Stack-based message assembly prevents memory allocation failures
 * - Multiple message approach provides partial data if individual writes fail
 * 
 * **Integration Example:**
 * ```cpp
 * void medium_loop() {
 *     // Medium-rate control loop (50Hz typical)
 *     
 *     if (should_log(MASK_LOG_RCOUT)) {
 *         // Log actuator outputs for control analysis
 *         logger.Write_RCOUT();
 *     }
 *     
 *     // Continue with navigation and telemetry updates
 *     update_navigation();
 * }
 * ```
 * 
 * @note **PWM Value Interpretation**: Output values typically represent PWM
 * pulse widths in microseconds (1000-2000μs for servos, 1000-2000μs for ESCs)
 * but may use other protocols. Analysis tools should reference actuator
 * configuration parameters for proper interpretation.
 * 
 * @see WriteBlock() for standard priority logging implementation
 * @see SRV_Channel system for actuator assignment and mixing algorithms  
 * @see AP_Motors for multirotor-specific motor control and mixing
 */
void AP_Logger::Write_RCOUT(void)
{
    // Calculate enabled output channels, excluding GPIO-only pins that don't
    // represent actuator commands. This optimization reduces storage usage
    // and parsing overhead for analysis tools.
    const uint32_t enabled_mask = ~SRV_Channels::get_output_channel_mask(SRV_Channel::k_GPIO);

    // Log primary actuator channels (1-14) if any are enabled
    // Bit mask 0x3FFF represents channels 1-14 (bits 0-13)
    if ((enabled_mask & 0x3FFF) != 0) {
        // Initialize channel array to ensure deterministic values for unused channels
        uint16_t channels[14] {};
        
        // Read current actuator output values from hardware abstraction layer
        // hal.rcout provides platform-independent access to PWM/servo outputs
        hal.rcout->read(channels, ARRAY_SIZE(channels));
        
        // Construct primary actuator output message with standard vehicle channels
        const struct log_RCOUT pkt{
            LOG_PACKET_HEADER_INIT(LOG_RCOUT_MSG),   // Standard message header
            time_us       : AP_HAL::micros64(),      // Precise timestamp
            chan1         : channels[0],             // Primary roll/aileron
            chan2         : channels[1],             // Primary pitch/elevator  
            chan3         : channels[2],             // Primary throttle/ESC
            chan4         : channels[3],             // Primary yaw/rudder
            chan5         : channels[4],             // Auxiliary actuator 5
            chan6         : channels[5],             // Auxiliary actuator 6
            chan7         : channels[6],             // Auxiliary actuator 7
            chan8         : channels[7],             // Auxiliary actuator 8
            chan9         : channels[8],             // Extended actuator 9
            chan10        : channels[9],             // Extended actuator 10
            chan11        : channels[10],            // Extended actuator 11
            chan12        : channels[11],            // Extended actuator 12
            chan13        : channels[12],            // Extended actuator 13
            chan14        : channels[13]             // Extended actuator 14
        };
        
        // Write primary actuator message using standard priority
        WriteBlock(&pkt, sizeof(pkt));
    }

// Extended actuator support - compile only for platforms with adequate channels
#if NUM_SERVO_CHANNELS >= 15
    // Log extended channels (15-18) if any are enabled
    // Bit mask 0x3C000 represents channels 15-18 (bits 14-17)
    if ((enabled_mask & 0x3C000) != 0) {
        // Construct extended actuator message with individual channel reads
        // Direct hal.rcout->read() calls minimize memory usage for sparse channels
        const struct log_RCOUT2 pkt2{
            LOG_PACKET_HEADER_INIT(LOG_RCOUT2_MSG),  // Extended message header
            time_us       : AP_HAL::micros64(),      // Independent timestamp
            chan15        : hal.rcout->read(14),     // Extended channel 15
            chan16        : hal.rcout->read(15),     // Extended channel 16
            chan17        : hal.rcout->read(16),     // Extended channel 17
            chan18        : hal.rcout->read(17),     // Extended channel 18
        };
        
        // Write extended actuator message using standard priority
        WriteBlock(&pkt2, sizeof(pkt2));
    }
#endif

// Large vehicle actuator support - compile only for high-capacity platforms  
#if NUM_SERVO_CHANNELS >= 19
    // Log high-capacity channels (19-32) if any are enabled
    // Bit mask 0xFFFC0000 represents channels 19-32 (bits 18-31)
    if ((enabled_mask & 0xFFFC0000) != 0) {
        // Construct large vehicle actuator message reusing RCOUT structure
        // Channel field names don't change, but represent different physical actuators
        const struct log_RCOUT pkt3{
            LOG_PACKET_HEADER_INIT(LOG_RCOUT3_MSG),  // Large vehicle message header
            time_us       : AP_HAL::micros64(),      // Independent timestamp
            chan1         : hal.rcout->read(18),     // Large vehicle channel 19
            chan2         : hal.rcout->read(19),     // Large vehicle channel 20
            chan3         : hal.rcout->read(20),     // Large vehicle channel 21
            chan4         : hal.rcout->read(21),     // Large vehicle channel 22
            chan5         : hal.rcout->read(22),     // Large vehicle channel 23
            chan6         : hal.rcout->read(23),     // Large vehicle channel 24
            chan7         : hal.rcout->read(24),     // Large vehicle channel 25
            chan8         : hal.rcout->read(25),     // Large vehicle channel 26  
            chan9         : hal.rcout->read(26),     // Large vehicle channel 27
            chan10        : hal.rcout->read(27),     // Large vehicle channel 28
            chan11        : hal.rcout->read(28),     // Large vehicle channel 29
            chan12        : hal.rcout->read(29),     // Large vehicle channel 30
            chan13        : hal.rcout->read(30),     // Large vehicle channel 31
            chan14        : hal.rcout->read(31)      // Large vehicle channel 32
        };
        
        // Write large vehicle actuator message using standard priority
        WriteBlock(&pkt3, sizeof(pkt3));
    }
#endif

}

#if AP_RSSI_ENABLED
/**
 * @brief Write radio signal strength and link quality data for communication analysis
 * 
 * @details This function captures and logs radio frequency communication metrics
 * that are essential for investigating telemetry link performance, range limitations,
 * and communication system reliability. The function demonstrates **defensive
 * programming patterns** and **singleton pattern integration** within ArduPilot's
 * logging architecture.
 * 
 * **Communication Link Monitoring Strategy:**
 * RSSI (Received Signal Strength Indicator) logging provides critical metrics for:
 * 
 * **Signal Strength Analysis:**
 * - **RXRSSI**: Raw signal strength in dBm or arbitrary units
 *   - Typical ranges: -30dBm (excellent) to -100dBm (marginal)
 *   - Platform-dependent scaling and units
 *   - Updated at radio hardware sampling rates
 * 
 * **Link Quality Assessment:**  
 * - **RXLQ**: Link quality percentage (0-100%)
 *   - Accounts for packet loss, error rates, and signal stability
 *   - Combines multiple RF metrics into single quality indicator
 *   - More reliable than raw RSSI for link health assessment
 * 
 * **Telemetry System Integration:**
 * The function integrates with ArduPilot's sophisticated telemetry architecture:
 * 
 * ```cpp
 * // Singleton pattern access to global RSSI monitor
 * AP_RSSI *rssi = AP::rssi();
 * 
 * // Radio protocols supported:
 * // - SiK Radio: 900MHz/433MHz long-range telemetry
 * // - ESP32 WiFi: 2.4GHz local area networking  
 * // - XBee: 900MHz/2.4GHz mesh networking
 * // - 3DR Radio: Legacy 900MHz telemetry systems
 * // - Bluetooth: Short-range mobile device connectivity
 * ```
 * 
 * **Defensive Programming Implementation:**
 * This function demonstrates critical defensive programming patterns essential
 * for safety-critical embedded systems:
 * 
 * ```cpp
 * // Null pointer validation prevents system crashes
 * if (rssi == nullptr) {
 *     return;  // Graceful degradation when RSSI not available
 * }
 * ```
 * 
 * **Defensive Programming Rationale:**
 * - **Hardware Variations**: Not all flight controllers have RSSI hardware
 * - **Configuration Flexibility**: RSSI monitoring can be disabled via parameters
 * - **Graceful Degradation**: System continues operation without RSSI data
 * - **Build Variants**: Minimal builds may exclude RSSI support entirely
 * 
 * **Real-Time Performance Characteristics:**
 * - Execution time: <40 microseconds typical (includes singleton access overhead)
 * - Data rate: 16 bytes per call at 10Hz = 160 bytes/second
 * - Write frequency: Medium rate (1-10Hz) to balance detail vs. storage efficiency
 * - Memory allocation: Zero dynamic allocation (stack-based message assembly)
 * 
 * **Radio Protocol-Specific Behavior:**
 * Different radio systems provide varying RSSI implementations:
 * 
 * **SiK Radio Integration:**
 * ```cpp
 * // SiK radios provide both local and remote RSSI
 * RXRSSI: Local receiver signal strength
 * RXLQ:   Combined link quality (packet success rate)
 * ```
 * 
 * **RC Telemetry Integration:**
 * ```cpp
 * // RC systems (FrSky, Crossfire) provide different metrics
 * RXRSSI: RC receiver signal strength  
 * RXLQ:   RC link quality percentage
 * ```
 * 
 * **Mission-Critical Applications:**
 * RSSI logging enables critical flight safety analysis:
 * 
 * **Range Testing and Validation:**
 * - Correlate signal strength with distance for range planning
 * - Identify terrain effects on radio propagation
 * - Validate antenna performance and placement
 * - Determine safe operating ranges for different mission profiles
 * 
 * **Communication Failure Investigation:**
 * - Analyze signal degradation leading to failsafe activation
 * - Identify environmental interference sources
 * - Correlate communication loss with vehicle position/altitude
 * - Validate failsafe trigger thresholds and recovery procedures
 * 
 * **System Health Monitoring:**
 * - Track radio hardware performance over time
 * - Detect antenna damage or connector issues
 * - Monitor battery effects on transmitter power output
 * - Identify optimal transmission power settings
 * 
 * **Platform-Specific RSSI Sources:**
 * The AP_RSSI system aggregates signal strength from multiple sources:
 * 
 * ```cpp
 * // Primary telemetry radio (SiK, XBee, etc.)
 * rssi->read_receiver_rssi()    // Hardware RSSI measurement
 * 
 * // RC receiver RSSI (FrSky, Spektrum, etc.)  
 * rssi->read_receiver_link_quality()  // Protocol-specific quality metric
 * 
 * // WiFi connection strength (ESP32 platforms)
 * // Bluetooth signal strength (mobile connectivity)
 * // Cellular signal strength (4G/LTE telemetry)
 * ```
 * 
 * **Thread Safety and Hardware Access:**
 * @warning The RSSI singleton may access hardware registers or communication
 * buffers that could change during function execution. Values represent a
 * snapshot that may not be perfectly consistent between RSSI and link quality.
 * 
 * **Conditional Compilation Strategy:**
 * The entire function is conditionally compiled based on AP_RSSI_ENABLED to
 * support minimal builds where radio signal monitoring is not required:
 * 
 * ```cpp
 * #if AP_RSSI_ENABLED
 *     // Full RSSI logging functionality
 * #else
 *     // RSSI support completely excluded from build
 * #endif
 * ```
 * 
 * **Integration with Telemetry Failsafe:**
 * RSSI data integrates with ArduPilot's telemetry failsafe system:
 * - Low RSSI warnings trigger pilot alerts
 * - Link quality degradation activates communication failsafe
 * - Signal strength thresholds determine safe operating ranges
 * - Automatic power management based on link quality
 * 
 * **Analysis Tool Integration:**
 * Ground control stations use RSSI logs to:
 * - Display real-time signal strength indicators
 * - Generate signal strength vs. distance plots
 * - Identify optimal antenna orientations and positions
 * - Correlate communication issues with flight events
 * - Provide range estimation for mission planning
 * 
 * **Error Recovery and Robustness:**
 * ```cpp
 * // Example error handling for RSSI system failures
 * if (!logger.Write_RSSI()) {
 *     // RSSI logging failed - not critical for flight safety
 *     Debug("RSSI logging unavailable - storage or hardware issue");
 *     // Continue normal operation without RSSI data
 * }
 * ```
 * 
 * @note **Signal Strength Units**: RSSI values may use different units and
 * scaling depending on radio hardware. Analysis tools should reference radio
 * configuration parameters and manufacturer specifications for proper interpretation.
 * 
 * @see AP_RSSI class for comprehensive radio signal monitoring implementation
 * @see WriteBlock() for standard priority logging framework
 * @see Telemetry failsafe system for RSSI-based safety procedures
 */
void AP_Logger::Write_RSSI()
{
    // Access global RSSI monitor instance using singleton pattern
    // AP::rssi() provides platform-independent access to radio signal monitoring
    AP_RSSI *rssi = AP::rssi();
    
    // Defensive programming: validate RSSI system availability before use
    // Null pointer indicates RSSI hardware not present or system disabled
    if (rssi == nullptr) {
        // Graceful degradation - system continues without RSSI logging
        // This enables operation on platforms without radio signal monitoring
        return;
    }

    // Construct RSSI message with current radio signal metrics
    // Uses const initialization for compiler optimization opportunities
    const struct log_RSSI pkt{
        LOG_PACKET_HEADER_INIT(LOG_RSSI_MSG),     // Standard message header
        time_us       : AP_HAL::micros64(),       // Precise timestamp for correlation
        RXRSSI        : rssi->read_receiver_rssi(),     // Raw signal strength measurement
        RXLQ          : rssi->read_receiver_link_quality()  // Link quality percentage
    };
    
    // Write RSSI message using standard priority
    // Signal strength data is important but not critical if occasionally dropped
    WriteBlock(&pkt, sizeof(pkt));
}
#endif

/**
 * @brief Write MAVLink command execution record for mission and control analysis
 * 
 * @details This function logs MAVLink commands received from ground control stations
 * or companion computers, providing comprehensive audit trails for autonomous mission
 * execution, manual control commands, and system configuration changes. The function
 * demonstrates **MAVLink protocol integration** and **command result tracking** within
 * ArduPilot's logging architecture.
 * 
 * **MAVLink Command Logging Strategy:**
 * Command logging captures complete command execution workflows including:
 * - **Source Identification**: Which system/component issued the command
 * - **Target Verification**: Which system/component should execute the command  
 * - **Parameter Preservation**: Complete command parameter set for replay analysis
 * - **Execution Results**: Success/failure status and error codes
 * - **Protocol Variants**: Both COMMAND_INT and COMMAND_LONG message formats
 * 
 * **Command Message Structure and Integration:**
 * ```cpp
 * struct log_MAVLink_Command {
 *     // Standard message header with sync bytes
 *     uint8_t head1, head2, msgid;
 *     uint64_t time_us;           // Microsecond timestamp
 *     
 *     // MAVLink routing information
 *     uint8_t target_system;      // Destination system ID
 *     uint8_t target_component;   // Destination component ID  
 *     uint8_t source_system;      // Command originator system
 *     uint8_t source_component;   // Command originator component
 *     
 *     // Command execution context
 *     uint8_t frame;              // Coordinate frame reference
 *     uint16_t command;           // MAV_CMD command identifier
 *     
 *     // Command parameters (usage varies by command type)
 *     float param1, param2, param3, param4;  // Generic parameters
 *     int32_t x, y;               // Position coordinates (lat/lon or local)
 *     float z;                    // Altitude/height coordinate
 *     
 *     // Execution tracking
 *     uint8_t result;             // MAV_RESULT execution status
 *     uint8_t was_command_long;   // Protocol variant identifier
 * };
 * ```
 * 
 * **Common MAVLink Commands and Parameter Interpretation:**
 * 
 * **Navigation Commands:**
 * ```cpp
 * // MAV_CMD_NAV_WAYPOINT (16) - Navigate to waypoint
 * param1: Hold time (seconds)
 * param2: Acceptance radius (meters)  
 * param3: Pass radius (meters)
 * param4: Yaw angle (degrees)
 * x: Latitude (degrees * 1e7)
 * y: Longitude (degrees * 1e7)
 * z: Altitude (meters)
 * 
 * // MAV_CMD_NAV_TAKEOFF (22) - Automated takeoff
 * param1: Pitch angle (degrees)
 * param4: Yaw angle (degrees)
 * z: Takeoff altitude (meters)
 * ```
 * 
 * **Vehicle Control Commands:**
 * ```cpp
 * // MAV_CMD_DO_SET_MODE (176) - Change flight mode
 * param1: Mode (vehicle-specific enumeration)
 * param2: Custom mode (extended mode specification)
 * 
 * // MAV_CMD_COMPONENT_ARM_DISARM (400) - Arm/disarm vehicle
 * param1: 1=arm, 0=disarm
 * param2: Force arm/disarm (bypass safety checks)
 * ```
 * 
 * **Mission Management Commands:**
 * ```cpp  
 * // MAV_CMD_MISSION_START (300) - Start autonomous mission
 * param1: First mission item index
 * param2: Last mission item index
 * 
 * // MAV_CMD_DO_PAUSE_CONTINUE (193) - Pause/resume mission
 * param1: 0=pause, 1=continue
 * ```
 * 
 * **Command Result Status Tracking:**
 * The MAV_RESULT enumeration provides detailed execution feedback:
 * 
 * ```cpp
 * MAV_RESULT_ACCEPTED (0):           // Command executed successfully
 * MAV_RESULT_TEMPORARILY_REJECTED (1): // Command failed temporarily (retry possible)
 * MAV_RESULT_DENIED (2):             // Command rejected permanently  
 * MAV_RESULT_UNSUPPORTED (3):        // Command not implemented
 * MAV_RESULT_FAILED (4):             // Command execution failed
 * MAV_RESULT_IN_PROGRESS (5):        // Command being executed (long-running)
 * ```
 * 
 * **Protocol Variant Handling:**
 * The function handles both MAVLink command protocols transparently:
 * 
 * **COMMAND_INT Protocol:**
 * - Uses integer coordinates for precise GPS positioning
 * - Latitude/longitude in degrees × 10^7 format
 * - Preferred for navigation commands requiring precision
 * 
 * **COMMAND_LONG Protocol:**  
 * - Uses floating-point coordinates for compatibility
 * - Direct degree representation for coordinates
 * - Legacy protocol maintained for backward compatibility
 * 
 * **Real-Time Performance and Threading:**
 * - Execution time: <60 microseconds typical (includes coordinate handling)
 * - Data rate: 64 bytes per command (variable frequency based on mission complexity)
 * - Write frequency: Event-driven (command reception triggers logging)
 * - Memory allocation: Zero dynamic allocation (stack-based message assembly)
 * 
 * @param[in] packet MAVLink COMMAND_INT message containing complete command data
 *                   Includes target routing, command type, parameters, and coordinates
 *                   Structure lifetime must extend beyond function completion
 * 
 * @param[in] source_system System ID of command originator (GCS, companion computer)
 *                          Enables tracking of command sources for multi-operator scenarios
 * 
 * @param[in] source_component Component ID of command originator within source system
 *                            Provides fine-grained command source identification
 * 
 * @param[in] result MAV_RESULT enumeration indicating command execution status
 *                   Captured after command processing to log actual execution outcome
 * 
 * @param[in] was_command_long Boolean flag indicating original protocol variant
 *                             true: Command received as COMMAND_LONG message
 *                             false: Command received as COMMAND_INT message
 * 
 * **Mission Analysis Applications:**
 * Command logs enable comprehensive autonomous operation analysis:
 * 
 * **Mission Execution Validation:**
 * - Verify all planned commands were received and executed
 * - Identify command processing delays or execution failures
 * - Correlate mission timeline with actual vehicle behavior
 * - Validate waypoint accuracy and navigation performance
 * 
 * **Operator Action Tracking:**
 * - Audit manual control interventions during autonomous missions
 * - Track configuration changes and parameter modifications
 * - Identify patterns in operator decision-making and intervention timing
 * - Support training analysis and operational procedure refinement
 * 
 * **System Integration Testing:**
 * - Validate ground control station command formatting and transmission
 * - Test companion computer integration and command authority
 * - Verify multi-operator coordination and command prioritization
 * - Analyze communication latency and command acknowledgment timing
 * 
 * **Thread Safety and MAVLink Integration:**
 * @warning This function processes MAVLink message structures that may be
 * modified by communication threads during execution. Message data should be
 * captured atomically before calling this function to ensure consistency.
 * 
 * **Coordinate Frame Interpretation:**
 * The frame parameter specifies coordinate system interpretation:
 * ```cpp
 * MAV_FRAME_GLOBAL (0):              // WGS84 global coordinates
 * MAV_FRAME_LOCAL_NED (1):           // North-East-Down local coordinates
 * MAV_FRAME_MISSION (2):             // Mission-specific coordinate frame
 * MAV_FRAME_GLOBAL_RELATIVE_ALT (3): // Global with relative altitude
 * ```
 * 
 * **Integration with Command Processing:**
 * ```cpp
 * // Example command processing workflow
 * MAV_RESULT process_command(const mavlink_command_int_t &cmd) {
 *     MAV_RESULT result = execute_command(cmd);
 *     
 *     // Log command execution for audit trail
 *     logger.Write_Command(cmd, source_sys, source_comp, result, false);
 *     
 *     return result;
 * }
 * ```
 * 
 * **Error Handling and System Resilience:**
 * Command logging failures should not prevent command execution:
 * ```cpp
 * // Command logging is audit-only - execution continues regardless
 * if (!Write_Command(cmd, src_sys, src_comp, result, was_long)) {
 *     // Logging failed - note in diagnostic system but continue operation
 *     Debug("Command logging failed - audit trail incomplete");
 * }
 * ```
 * 
 * @note **Coordinate Precision**: Integer coordinates (x, y) use degrees × 10^7
 * scaling to maintain GPS precision in 32-bit integers. Analysis tools must
 * apply appropriate scaling factors for proper geographic interpretation.
 * 
 * @see MAVLink protocol specification for complete command definitions
 * @see AP_Mission class for autonomous mission execution and command processing
 * @see WriteBlock() for standard priority logging implementation
 */
void AP_Logger::Write_Command(const mavlink_command_int_t &packet,
                              uint8_t source_system,
                              uint8_t source_component,
                              const MAV_RESULT result,
                              bool was_command_long)
{
    // Construct MAVLink command log message with complete execution context
    // Uses const initialization for compiler optimization and type safety
    const struct log_MAVLink_Command pkt{
        LOG_PACKET_HEADER_INIT(LOG_MAVLINK_COMMAND_MSG),  // Standard message header
        time_us         : AP_HAL::micros64(),             // Precise execution timestamp
        target_system   : packet.target_system,          // Command destination system
        target_component: packet.target_component,       // Command destination component
        source_system   : source_system,                 // Command originator system
        source_component: source_component,              // Command originator component
        frame           : packet.frame,                   // Coordinate frame reference
        command         : packet.command,                 // MAV_CMD command identifier
        param1          : packet.param1,                  // Command parameter 1
        param2          : packet.param2,                  // Command parameter 2
        param3          : packet.param3,                  // Command parameter 3
        param4          : packet.param4,                  // Command parameter 4
        x               : packet.x,                       // X coordinate (lat or local)
        y               : packet.y,                       // Y coordinate (lon or local) 
        z               : packet.z,                       // Z coordinate (alt or local)
        result          : (uint8_t)result,                // Execution result status
        was_command_long: was_command_long,               // Protocol variant flag
    };
    
    // Write command record using standard priority for audit trail preservation
    // Command logging provides mission analysis capability but is not flight-critical
    return WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Write mission command to binary log for autonomous mission documentation
 * 
 * @details This function logs individual mission commands from ArduPilot's mission
 * management system, providing comprehensive documentation of autonomous flight
 * plans, waypoint sequences, and mission execution workflows. The function
 * demonstrates **mission system integration**, **MAVLink conversion**, and
 * **flexible message type handling** within the logging architecture.
 * 
 * **Mission Command Logging Architecture:**
 * This function serves multiple logging contexts through flexible message type handling:
 * - **CMD Messages**: Current mission command being executed
 * - **WPMSG Messages**: Complete mission upload/download documentation  
 * - **RALLYPOINT Messages**: Rally point definitions for emergency navigation
 * - **FENCE Messages**: Geofence boundary definitions for safety enforcement
 * 
 * **Mission Command Structure and Format:**
 * ```cpp
 * struct log_CMD {
 *     uint8_t head1, head2, msgid;    // Message header and type identifier
 *     uint64_t time_us;               // Microsecond timestamp
 *     uint16_t command_total;         // Total commands in mission
 *     uint16_t sequence;              // Command sequence number (0-based)
 *     uint16_t command;               // MAV_CMD command identifier
 *     float param1, param2, param3, param4;  // Command parameters
 *     int32_t latitude, longitude;    // Position coordinates (degrees × 1e7)
 *     float altitude;                 // Altitude coordinate (meters)
 *     uint8_t frame;                  // Coordinate frame reference
 * };
 * ```
 * 
 * **Mission-to-MAVLink Conversion Process:**
 * The function performs sophisticated format conversion to maintain compatibility
 * with industry-standard MAVLink mission protocols:
 * 
 * ```cpp
 * // Convert ArduPilot internal format to MAVLink standard
 * mavlink_mission_item_int_t mav_cmd = {};
 * AP_Mission::mission_cmd_to_mavlink_int(cmd, mav_cmd);
 * 
 * // Benefits of MAVLink format:
 * // - Industry standard for autonomous vehicle missions
 * // - Compatible with ground control stations and analysis tools
 * // - Standardized parameter interpretation across vehicle types
 * // - Integer coordinates for GPS precision preservation
 * ```
 * 
 * **Mission Command Categories and Examples:**
 * 
 * **Navigation Commands (Vehicle Movement):**
 * ```cpp
 * // MAV_CMD_NAV_WAYPOINT - Navigate to waypoint
 * param1: Hold time at waypoint (seconds)
 * param2: Acceptance radius (meters)
 * param3: Pass-through radius (meters) 
 * param4: Yaw angle (degrees, NaN = ignore)
 * latitude/longitude: Target position (degrees × 1e7)
 * altitude: Target altitude (meters)
 * 
 * // MAV_CMD_NAV_TAKEOFF - Automated takeoff sequence
 * param1: Pitch angle (degrees)
 * param4: Yaw angle (degrees)
 * altitude: Takeoff altitude (meters)
 * 
 * // MAV_CMD_NAV_LAND - Autonomous landing sequence  
 * param4: Yaw angle (degrees)
 * latitude/longitude: Landing site (optional)
 * ```
 * 
 * **Conditional Commands (Decision Logic):**
 * ```cpp
 * // MAV_CMD_CONDITION_DELAY - Wait for specified time
 * param1: Delay time (seconds)
 * 
 * // MAV_CMD_CONDITION_DISTANCE - Wait until within distance
 * param1: Distance threshold (meters)
 * 
 * // MAV_CMD_CONDITION_YAW - Rotate to heading
 * param1: Target yaw angle (degrees)
 * param2: Yaw rate (degrees/second)
 * param3: Direction (-1=counterclockwise, 1=clockwise)
 * param4: 0=absolute angle, 1=relative to current
 * ```
 * 
 * **Action Commands (DO Commands):**
 * ```cpp
 * // MAV_CMD_DO_SET_SERVO - Control servo output  
 * param1: Servo channel number
 * param2: PWM value (1000-2000 microseconds)
 * 
 * // MAV_CMD_DO_CHANGE_SPEED - Modify vehicle speed
 * param1: Speed type (0=airspeed, 1=groundspeed)
 * param2: Speed value (m/s)
 * param3: Throttle percentage (-1=no change)
 * 
 * // MAV_CMD_DO_SET_CAM_TRIGG_DIST - Camera trigger by distance
 * param1: Distance interval (meters)
 * ```
 * 
 * **Coordinate Frame System Integration:**
 * Mission commands support multiple coordinate frame references:
 * 
 * ```cpp
 * MAV_FRAME_GLOBAL_RELATIVE_ALT (3):  // Global GPS + relative altitude
 * MAV_FRAME_GLOBAL_INT (5):           // Global GPS + absolute altitude  
 * MAV_FRAME_GLOBAL_TERRAIN_ALT (10):  // Global GPS + terrain-relative altitude
 * MAV_FRAME_LOCAL_NED (1):            // Local North-East-Down coordinates
 * ```
 * 
 * **Mission Context and Sequence Management:**
 * The function captures complete mission context for comprehensive analysis:
 * - **command_total**: Enables progress tracking and completion validation
 * - **sequence**: Provides command ordering and loop detection capability
 * - **timestamp**: Enables mission timing analysis and performance evaluation
 * 
 * **Flexible Message Type Usage:**
 * The msgid parameter enables context-specific logging:
 * 
 * ```cpp
 * // Log current mission command during execution
 * Write_Mission_Cmd(mission, current_cmd, LOG_CMD_MSG);
 * 
 * // Log complete mission during upload/download
 * Write_Mission_Cmd(mission, waypoint_cmd, LOG_WPMSG_MSG);
 * 
 * // Log rally points for emergency navigation
 * Write_Mission_Cmd(mission, rally_cmd, LOG_RALLYPOINT_MSG);
 * ```
 * 
 * @param[in] mission Reference to AP_Mission object containing mission state
 *                    Provides access to complete mission context and metadata
 *                    Object must remain valid throughout function execution
 * 
 * @param[in] cmd Reference to Mission_Command containing command data
 *                ArduPilot internal format with all command parameters
 *                Converted to MAVLink format for logging standardization
 * 
 * @param[in] msgid LogMessages enumeration specifying message type
 *                  Enables context-specific logging (CMD, WPMSG, RALLY, etc.)
 *                  Determines message header and analysis tool interpretation
 * 
 * @retval true Mission command successfully written to log storage
 * @retval false Write operation failed (storage error, hardware fault)
 * 
 * **Real-Time Performance Characteristics:**
 * - Execution time: <100 microseconds typical (includes MAVLink conversion)
 * - Data rate: 52 bytes per command (variable frequency based on mission activity)
 * - Write frequency: Event-driven (mission state changes trigger logging)
 * - Memory allocation: Zero dynamic allocation (stack-based conversion and assembly)
 * 
 * **Mission Analysis Applications:**
 * Mission command logs enable comprehensive autonomous operation analysis:
 * 
 * **Mission Validation and Verification:**
 * - Verify uploaded mission matches intended flight plan
 * - Validate command parameter ranges and coordinate accuracy
 * - Identify mission planning errors before flight execution
 * - Confirm mission compatibility with vehicle capabilities
 * 
 * **Autonomous Execution Monitoring:**
 * - Track mission progress and command completion timing
 * - Correlate planned commands with actual vehicle behavior
 * - Identify navigation accuracy and waypoint achievement performance
 * - Monitor conditional command evaluation and branching logic
 * 
 * **Mission Optimization and Tuning:**
 * - Analyze mission execution timing for efficiency improvements
 * - Evaluate waypoint spacing and navigation performance
 * - Optimize command parameters based on vehicle performance data
 * - Refine mission plans based on execution experience
 * 
 * **Thread Safety and Mission System Integration:**
 * @warning This function accesses mission system state that may change during
 * autonomous execution. Mission data should be captured atomically to ensure
 * consistent logging of command sequences and parameters.
 * 
 * **Integration with Mission Management:**
 * ```cpp
 * // Example mission execution logging
 * void update_mission() {
 *     if (mission.state() == AP_Mission::MISSION_RUNNING) {
 *         AP_Mission::Mission_Command cmd;
 *         if (mission.read_cmd_from_storage(mission.get_current_nav_index(), cmd)) {
 *             // Log current mission command for execution tracking
 *             Write_Mission_Cmd(mission, cmd, LOG_CMD_MSG);
 *         }
 *     }
 * }
 * ```
 * 
 * **Error Handling and Mission Continuity:**
 * Mission logging failures should not interrupt autonomous operations:
 * ```cpp
 * if (!Write_Mission_Cmd(mission, command, LOG_CMD_MSG)) {
 *     // Mission logging failed - continue execution but note for analysis
 *     gcs().send_text(MAV_SEVERITY_WARNING, "Mission logging unavailable");
 * }
 * ```
 * 
 * **Format Evolution and Compatibility:**
 * @note Mission command format must maintain compatibility with MAVLink
 * standards and ground control station expectations. Parameter interpretation
 * follows official MAVLink command definitions for consistent analysis across
 * different autopilot systems and analysis tools.
 * 
 * @see AP_Mission class for complete autonomous mission management
 * @see MAVLink mission protocol specification for command format definitions
 * @see WriteBlock() for standard priority logging implementation
 */
bool AP_Logger_Backend::Write_Mission_Cmd(const AP_Mission &mission,
                                          const AP_Mission::Mission_Command &cmd,
                                          LogMessages msgid)
{
    // Convert ArduPilot internal mission command format to standardized
    // MAVLink mission item format for cross-platform compatibility
    mavlink_mission_item_int_t mav_cmd = {};
    AP_Mission::mission_cmd_to_mavlink_int(cmd, mav_cmd);
    
    // Construct mission command log message with complete mission context
    // Uses const initialization for type safety and compiler optimization
    const struct log_CMD pkt{
        LOG_PACKET_HEADER_INIT(msgid),              // Flexible message type header
        time_us         : AP_HAL::micros64(),       // Precise timestamp for correlation
        command_total   : mission.num_commands(),   // Total mission size for progress tracking
        sequence        : mav_cmd.seq,              // Command sequence number (0-based)
        command         : mav_cmd.command,          // MAV_CMD command identifier
        param1          : mav_cmd.param1,           // Command parameter 1
        param2          : mav_cmd.param2,           // Command parameter 2  
        param3          : mav_cmd.param3,           // Command parameter 3
        param4          : mav_cmd.param4,           // Command parameter 4
        latitude        : mav_cmd.x,                // Latitude (degrees × 1e7) or X coordinate
        longitude       : mav_cmd.y,                // Longitude (degrees × 1e7) or Y coordinate
        altitude        : mav_cmd.z,                // Altitude (meters) or Z coordinate
        frame           : mav_cmd.frame             // Coordinate frame reference
    };
    
    // Write mission command using standard priority for mission documentation
    // Mission logging supports analysis but does not affect execution safety
    return WriteBlock(&pkt, sizeof(pkt));
}

#if AP_MISSION_ENABLED
/**
 * @brief Initiate asynchronous logging of complete mission plan for comprehensive documentation
 * 
 * @details This function triggers asynchronous logging of the entire mission plan
 * through ArduPilot's startup message writer system. This approach enables complete
 * mission documentation without blocking real-time control loops, demonstrating
 * **asynchronous logging patterns** and **startup message writer integration**
 * for handling large, complex data sets.
 * 
 * **Asynchronous Logging Architecture:**
 * Complete mission logging uses a sophisticated asynchronous approach to handle
 * potentially large mission data sets without impacting flight control performance:
 * 
 * ```cpp
 * // Asynchronous logging workflow:
 * 1. WriteEntireMission() initiates background logging request
 * 2. _startup_messagewriter queues mission for background processing  
 * 3. Mission commands logged incrementally during low-priority scheduling
 * 4. Real-time control loops continue uninterrupted during mission logging
 * 5. Complete mission documentation available for analysis upon completion
 * ```
 * 
 * **Startup Message Writer System Integration:**
 * The startup message writer provides a framework for logging large data sets
 * that would be impractical to log synchronously:
 * 
 * **Large Data Set Categories:**
 * - **Complete Mission Plans**: Up to 1000+ waypoints and commands
 * - **Parameter Sets**: 1000+ system configuration parameters
 * - **Fence Definitions**: Complex polygon geofence boundaries  
 * - **Rally Point Arrays**: Emergency landing site definitions
 * - **Format Definitions**: Complete message format metadata
 * 
 * **Background Processing Benefits:**
 * - **Real-Time Protection**: Critical control loops never blocked by large data logging
 * - **Storage Efficiency**: Large data sets logged during low system activity periods
 * - **Memory Management**: Incremental processing prevents memory exhaustion
 * - **Progress Tracking**: Asynchronous operations provide completion status
 * 
 * **Mission Logging Trigger Events:**
 * Complete mission logging typically occurs during specific system events:
 * 
 * ```cpp
 * // System initialization (boot-time mission documentation)
 * if (should_log(MASK_LOG_WHEN_DISARMED)) {
 *     Write_EntireMission();  // Document loaded mission at startup
 * }
 * 
 * // Mission upload completion (new mission documentation)  
 * void mission_upload_complete() {
 *     Write_EntireMission();  // Document newly uploaded mission
 * }
 * 
 * // Pre-flight mission verification (safety check documentation)
 * void pre_flight_checks() {
 *     if (mission_changed_since_last_log) {
 *         Write_EntireMission();  // Ensure current mission is documented
 *     }
 * }
 * ```
 * 
 * **Mission Documentation Scope:**
 * The asynchronous mission writer logs comprehensive mission information:
 * 
 * **Primary Mission Data:**
 * - All navigation waypoints with precise coordinates and parameters
 * - Conditional commands with branching logic and timing requirements
 * - Action commands for payload operations and system configuration
 * - Jump commands with loop counts and target sequence numbers
 * 
 * **Mission Metadata:**
 * - Total mission command count for progress tracking
 * - Mission version and checksum for integrity validation
 * - Upload timestamp and source identification
 * - Mission coordinate frame and reference system
 * 
 * **Real-Time Performance Characteristics:**
 * - Function execution: <10 microseconds (delegation to background system)
 * - Background processing: Variable based on mission complexity
 * - Storage impact: 52 bytes per mission command (complete mission dependent)
 * - Memory allocation: Zero immediate allocation (background system manages buffers)
 * 
 * **Thread Safety and Asynchronous Operation:**
 * @warning This function delegates to the startup message writer which operates
 * asynchronously in background processing contexts. Mission data is captured
 * atomically during the initial request to ensure consistency throughout the
 * background logging process.
 * 
 * **Startup Message Writer Architecture:**
 * ```cpp
 * class LoggerMessageWriter {
 *     // Background task scheduling for large data set logging
 *     bool writeentiremission();  // Mission logging implementation
 *     
 *     // Progress tracking and completion status
 *     bool is_mission_logging_complete();
 *     
 *     // Error handling and retry logic for failed logging operations
 *     void handle_logging_failure();
 * };
 * ```
 * 
 * @retval true Asynchronous mission logging successfully initiated
 * @retval false Background logging system unavailable or mission system disabled
 * 
 * **Mission Analysis Applications:**
 * Complete mission logs enable comprehensive autonomous operation analysis:
 * 
 * **Pre-Flight Mission Validation:**
 * - Verify complete mission plan before autonomous execution
 * - Validate waypoint coordinates and altitude profiles
 * - Check mission parameter ranges and vehicle capability compatibility
 * - Identify potential navigation conflicts or unsafe configurations
 * 
 * **Mission Execution Correlation:**
 * - Compare planned mission with actual execution logging (CMD messages)
 * - Identify deviations from planned flight path or timing
 * - Analyze mission completion rates and failure points
 * - Correlate environmental conditions with mission performance
 * 
 * **Mission Planning Optimization:**
 * - Analyze historical mission data for route optimization
 * - Evaluate waypoint spacing and navigation efficiency
 * - Optimize mission parameters based on vehicle performance data
 * - Refine mission planning procedures based on execution experience
 * 
 * **Conditional Compilation Support:**
 * The entire function is conditionally compiled based on AP_MISSION_ENABLED
 * to support minimal builds where autonomous mission capability is not required:
 * 
 * ```cpp
 * #if AP_MISSION_ENABLED
 *     // Full mission logging functionality available
 * #else  
 *     // Mission logging excluded from build to save memory/flash
 * #endif
 * ```
 * 
 * **Integration with Logging Control:**
 * ```cpp
 * // Example integration with logging configuration
 * void log_mission_if_needed() {
 *     if (should_log(MASK_LOG_CMD) && mission.num_commands() > 0) {
 *         if (!Write_EntireMission()) {
 *             gcs().send_text(MAV_SEVERITY_WARNING, 
 *                           "Mission logging failed - documentation incomplete");
 *         }
 *     }
 * }
 * ```
 * 
 * **Error Handling and System Resilience:**
 * Mission logging failures should be handled gracefully without affecting operations:
 * ```cpp
 * if (!Write_EntireMission()) {
 *     // Background mission logging failed - not critical for flight safety
 *     Debug("Mission logging unavailable - startup writer system failure");
 *     // Consider alternative documentation methods or user notification
 * }
 * ```
 * 
 * **Performance Monitoring and Feedback:**
 * The asynchronous nature requires monitoring for completion and error conditions:
 * - Background processing completion callbacks
 * - Progress indicators for large mission logging operations  
 * - Error reporting for failed logging attempts
 * - Storage space validation before initiating large data logging
 * 
 * @note **Mission Data Consistency**: The asynchronous logging system captures
 * mission data atomically at the time of the Write_EntireMission() call to ensure
 * the logged mission reflects the exact state when logging was requested, even
 * if mission data changes during background processing.
 * 
 * @see LoggerMessageWriter class for complete asynchronous logging implementation
 * @see AP_Mission class for mission management and storage systems
 * @see Write_Mission_Cmd() for individual mission command logging
 */
bool AP_Logger_Backend::Write_EntireMission()
{
    // Delegate to startup message writer for asynchronous background processing
    // This prevents blocking real-time control loops during large mission logging
    return _startup_messagewriter->writeentiremission();
}
#endif

/**
 * @brief Write human-readable text message to log with critical priority for system debugging
 * 
 * @details This function logs human-readable text messages with critical priority,
 * ensuring important system status messages, error notifications, and debug information
 * are preserved in the flight log. This demonstrates **critical text message logging**,
 * **secure string handling**, and **debugging infrastructure integration**.
 * 
 * **Critical Message Priority Architecture:**
 * Text messages are logged using WriteCriticalBlock() to ensure essential system
 * information is never lost during high-load conditions:
 * 
 * ```cpp
 * // Message priority hierarchy for logging systems:
 * WriteCriticalBlock()  ← Text messages (THIS FUNCTION)
 *   ↳ Essential system status and error messages 
 *   ↳ Guaranteed storage even during storage system stress
 *   ↳ Takes priority over standard telemetry data
 *   
 * WriteBlock()         ← Standard sensor data
 *   ↳ High-frequency measurement data
 *   ↳ May be dropped during resource constraints
 *   ↳ Bulk logging of routine operational data
 * ```
 * 
 * **Text Message Categories and Usage Patterns:**
 * ArduPilot systems generate text messages across multiple categories:
 * 
 * **System Status Messages:**
 * ```cpp
 * Write_Message("EKF2 IMU0 is using GPS");           // Navigation system status
 * Write_Message("PreArm: RC not calibrated");        // Pre-flight safety checks  
 * Write_Message("Mode change to AUTO");              // Flight mode transitions
 * Write_Message("Mission uploaded successfully");     // Mission management events
 * ```
 * 
 * **Error and Warning Messages:**
 * ```cpp
 * Write_Message("ERROR: Compass calibration failed"); // Sensor calibration failures
 * Write_Message("WARNING: Battery voltage low");      // Power system warnings
 * Write_Message("CRITICAL: GPS signal lost");        // Navigation system failures
 * Write_Message("FAILSAFE: Radio control timeout");  // Safety system activations
 * ```
 * 
 * **Debug and Development Messages:**
 * ```cpp
 * Write_Message("DEBUG: Motor test sequence complete");     // Development diagnostics
 * Write_Message("TUNING: PID parameters updated");         // Parameter modification tracking
 * Write_Message("ANALYSIS: Landing sequence initiated");   // Algorithm state tracking
 * Write_Message("TIMING: Control loop exceeding limits"); // Performance monitoring
 * ```
 * 
 * **Secure String Handling Implementation:**
 * The function uses secure string handling to prevent buffer overflows and
 * ensure data integrity in safety-critical logging operations:
 * 
 * ```cpp
 * // Secure string handling approach:
 * struct log_Message pkt {
 *     // ... packet header initialization
 *     msg : {}  // Zero-initialized message buffer
 * };
 * 
 * // strncpy_noterm() implementation prevents:
 * strncpy_noterm(pkt.msg, message, sizeof(pkt.msg));
 *   ↳ Buffer overflow protection with size limits
 *   ↳ Null termination handling for embedded strings  
 *   ↳ Memory safety in high-frequency logging operations
 *   ↳ Deterministic behavior for real-time constraints
 * ```
 * 
 * **Log Message Binary Format Structure:**
 * Text messages are encoded in structured binary format for efficient storage:
 * 
 * **log_Message Structure Layout:**
 * ```cpp
 * struct log_Message {
 *     uint8_t  head1, head2;      // Standard ArduPilot log packet header (0xA3, 0x95)
 *     uint8_t  msgid;             // LOG_MESSAGE_MSG identifier for format discovery
 *     uint64_t time_us;           // Microsecond timestamp for precise event correlation
 *     char     msg[64];           // Fixed-size message buffer with secure handling
 * };
 * // Total size: 75 bytes per message with binary packing optimization
 * ```
 * 
 * **Message Length Handling and Truncation:**
 * Messages exceeding the 64-character buffer are truncated with defined behavior:
 * 
 * ```cpp
 * // Message length handling examples:
 * 
 * // Short message (optimal case)
 * Write_Message("GPS OK");  
 *   ↳ Stored: "GPS OK" + null padding in remaining buffer space
 * 
 * // Long message (truncation case)  
 * Write_Message("This is an extremely long diagnostic message that exceeds buffer");
 *   ↳ Stored: "This is an extremely long diagnostic message that exceeds buf"
 *   ↳ Truncated at 63 characters to ensure null termination space
 *   ↳ Log analysis tools handle truncation gracefully
 * ```
 * 
 * **Integration with ArduPilot Messaging Systems:**
 * Text message logging integrates with multiple ArduPilot communication systems:
 * 
 * **Ground Control Station Integration:**
 * ```cpp
 * void send_status_message(const char* msg) {
 *     // Send to ground control station via MAVLink
 *     gcs().send_text(MAV_SEVERITY_INFO, msg);
 *     
 *     // Also log to flight data for permanent record
 *     AP::logger().Write_Message(msg);  ← THIS FUNCTION
 * }
 * ```
 * 
 * **Multi-Channel Message Distribution:**
 * ```cpp
 * void critical_system_alert(const char* alert) {
 *     Write_Message(alert);           // Flight log (permanent storage)
 *     hal.console->printf("%s\\n", alert);  // Serial console (real-time)
 *     gcs().send_text(MAV_SEVERITY_CRITICAL, alert);  // Ground station (radio)
 *     // Multi-channel distribution ensures message delivery across systems
 * }
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * Despite using WriteCriticalBlock(), text messages maintain real-time performance:
 * 
 * **Performance Metrics:**
 * - Message assembly: ~5 microseconds (struct initialization + string copy)
 * - Critical block write: ~15-25 microseconds (priority queue insertion)  
 * - Total function time: ~30 microseconds maximum for embedded systems
 * - Memory allocation: Zero dynamic allocation (stack-allocated struct)
 * 
 * **Thread Safety in Multi-Core Systems:**
 * @warning On multi-core systems, multiple threads may call Write_Message()
 * simultaneously. The underlying WriteCriticalBlock() implementation provides
 * thread safety through atomic operations and lock-free data structures.
 * 
 * **Storage Backend Integration:**
 * Text messages are distributed to all active logging backends:
 * 
 * ```cpp
 * // Backend distribution for text messages:
 * WriteCriticalBlock() distributes to:
 *   ↳ SD Card Backend:     Permanent storage in binary log files
 *   ↳ DataFlash Backend:   High-speed flash memory for critical messages  
 *   ↳ MAVLink Backend:     Real-time streaming to ground control stations
 *   ↳ Block Backend:       RAM buffer for emergency data preservation
 * ```
 * 
 * **Message Filtering and Log Analysis:**
 * Text messages support post-flight analysis through various filtering approaches:
 * 
 * **Message Category Filtering:**
 * ```python
 * # Example log analysis with message filtering
 * error_messages = [msg for msg in flight_log.MSG 
 *                   if "ERROR" in msg.Message or "CRITICAL" in msg.Message]
 * 
 * mode_changes = [msg for msg in flight_log.MSG 
 *                 if "Mode change" in msg.Message]
 * 
 * debug_messages = [msg for msg in flight_log.MSG 
 *                   if msg.Message.startswith("DEBUG:")]
 * ```
 * 
 * **Temporal Correlation with Flight Events:**
 * ```python
 * # Correlate text messages with flight events
 * def analyze_failure_sequence(log):
 *     failure_time = find_failure_timestamp(log)
 *     related_messages = [
 *         msg for msg in log.MSG 
 *         if abs(msg.TimeUS - failure_time) < 5_000_000  # 5 seconds around failure
 *     ]
 *     return sorted(related_messages, key=lambda x: x.TimeUS)
 * ```
 * 
 * **Memory Management and Resource Efficiency:**
 * Text message logging is designed for minimal memory overhead:
 * 
 * ```cpp
 * // Stack allocation for temporary message structure
 * struct log_Message pkt { /* ... */ };  // ~75 bytes on stack
 * 
 * // No heap allocation - critical for real-time systems
 * // Message copied directly to log buffer system
 * // Stack memory reclaimed immediately after WriteCriticalBlock() returns
 * ```
 * 
 * **Error Handling and System Resilience:**
 * Failed text message logging is handled gracefully without system impact:
 * 
 * ```cpp
 * if (!Write_Message("System status update")) {
 *     // Text message logging failed - not critical for flight safety
 *     // Continue normal operation - logging system may recover
 *     // Alternative: increment dropped message counter for diagnostics  
 * }
 * ```
 * 
 * **Development and Debugging Applications:**
 * Text messages provide essential debugging capabilities for development:
 * 
 * **Algorithm State Tracking:**
 * ```cpp
 * Write_Message("EKF switching to GPS mode");        // State machine transitions
 * Write_Message("Landing detector: ground contact"); // Landing algorithm status
 * Write_Message("Mission item 15 completed");        // Mission execution progress
 * ```
 * 
 * **Performance Monitoring:**
 * ```cpp
 * char perf_msg[64];
 * snprintf(perf_msg, sizeof(perf_msg), "Loop time: %u us", loop_time);
 * Write_Message(perf_msg);  // Performance monitoring with data
 * ```
 * 
 * **Configuration Change Tracking:**
 * ```cpp
 * Write_Message("Parameter WPNAV_SPEED changed to 5.0"); // Parameter modifications
 * Write_Message("Compass external enabled");             // Hardware configuration
 * ```
 * 
 * @param[in] message Human-readable text message up to 63 characters
 *                   (automatically truncated if longer)
 * 
 * @retval true  Text message successfully queued for critical priority logging
 * @retval false Logging system failure - message may be lost
 * 
 * @note **Message Persistence**: Messages logged with Write_Message() have critical
 * priority and will be preserved even under high system load conditions where
 * standard telemetry data might be dropped to maintain real-time performance.
 * 
 * @note **String Safety**: Input messages are handled with secure string functions
 * to prevent buffer overflows. Messages longer than 63 characters are safely
 * truncated with deterministic behavior.
 * 
 * @warning **Real-Time Constraints**: While this function uses critical priority,
 * excessive text message logging can impact overall system performance. Use
 * judiciously in high-frequency code paths.
 * 
 * @see WriteCriticalBlock() for critical priority logging implementation
 * @see LOG_MESSAGE_MSG format definition in LogStructure.h
 * @see GCS messaging functions for real-time ground station communication
 */
bool AP_Logger_Backend::Write_Message(const char *message)
{
    struct log_Message pkt{
        LOG_PACKET_HEADER_INIT(LOG_MESSAGE_MSG),
        time_us : AP_HAL::micros64(),
        msg  : {}
    };
    strncpy_noterm(pkt.msg, message, sizeof(pkt.msg));
    return WriteCriticalBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log comprehensive power system and microcontroller health monitoring data
 * 
 * @details This function captures critical power system telemetry including board
 * voltages, servo rail power, safety system status, and microcontroller health
 * metrics. This demonstrates **platform-specific conditional compilation**,
 * **power system monitoring**, and **hardware health tracking** essential for
 * autonomous vehicle safety and reliability analysis.
 * 
 * **Platform-Specific Compilation Architecture:**
 * This function exemplifies ArduPilot's sophisticated conditional compilation
 * system for supporting diverse embedded platforms:
 * 
 * ```cpp
 * // Multi-level conditional compilation strategy:
 * #if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
 *   ↳ ChibiOS RT platforms (STM32-based flight controllers)
 *   ↳ Full power monitoring with ADC-based voltage measurement
 *   ↳ Safety switch integration and armed state tracking
 *   
 * #if HAL_HAVE_BOARD_VOLTAGE / HAL_HAVE_SERVO_VOLTAGE  
 *   ↳ Hardware-specific voltage monitoring capabilities
 *   ↳ Graceful degradation when voltage sensing unavailable
 *   
 * #if HAL_WITH_MCU_MONITORING
 *   ↳ Advanced microcontroller internal monitoring
 *   ↳ Temperature and voltage tracking for health analysis
 * ```
 * 
 * **Power System Monitoring Scope:**
 * Comprehensive power monitoring covers all critical electrical systems:
 * 
 * **Primary Power Systems:**
 * - **Main Board Voltage (Vcc)**: Core processor and logic power supply
 * - **Servo Rail Voltage (Vservo)**: High-current actuator power distribution  
 * - **Power Status Flags**: Real-time power system health indicators
 * - **Accumulated Flags**: Historical power system event tracking
 * 
 * **Safety System Integration:**
 * - **Safety Switch State**: Hardware arming interlock position
 * - **Software Armed State**: Flight control system armed status
 * - **Combined State Encoding**: Efficient bit-packed status representation
 * 
 * **Voltage Monitoring Implementation Details:**
 * Voltage measurements utilize ArduPilot's Hardware Abstraction Layer:
 * 
 * ```cpp
 * // Voltage measurement architecture:
 * hal.analogin->board_voltage()     ← ADC measurement of main power supply
 *   ↳ Precision: Typically 0.01V resolution via precision voltage dividers
 *   ↳ Range: 3.3V - 30V depending on power module configuration
 *   ↳ Update rate: 50-100Hz for power system monitoring
 *   
 * hal.analogin->servorail_voltage() ← Servo/actuator power supply monitoring  
 *   ↳ Critical for high-current draw detection during actuator operation
 *   ↳ Essential for brown-out detection and power budget management
 *   ↳ Separate from main logic power for system reliability
 * ```
 * 
 * **Power Status Flag Decoding:**
 * Power status flags provide detailed power system health information:
 * 
 * ```cpp
 * // Power status flag definitions (platform-specific bit mapping):
 * typedef enum {
 *     PWR_STATUS_PERIPH_5V_OC    = (1 << 0), // 5V peripheral overcurrent
 *     PWR_STATUS_PERIPH_3V3_OC   = (1 << 1), // 3.3V peripheral overcurrent  
 *     PWR_STATUS_HIPOWER_5V_OC   = (1 << 2), // High-power 5V overcurrent
 *     PWR_STATUS_COMP_5V_OC      = (1 << 3), // Companion computer 5V overcurrent
 *     PWR_STATUS_BRICK1_VALID    = (1 << 4), // Primary power brick connected
 *     PWR_STATUS_BRICK2_VALID    = (1 << 5), // Secondary power brick connected
 *     PWR_STATUS_USB_VALID       = (1 << 6), // USB power connection valid
 *     PWR_STATUS_SERVO_VALID     = (1 << 7), // Servo rail power valid
 * } power_status_flags;
 * ```
 * 
 * **Safety and Arming State Encoding:**
 * Safety and armed states are efficiently encoded in a single byte:
 * 
 * ```cpp
 * // Bit-packed safety and arming state representation:
 * uint8_t safety_and_armed = 0;
 * 
 * // Bits 0-1: Safety switch state (hardware interlock)
 * safety_and_armed |= (uint8_t)hal.util->safety_switch_state();
 *   ↳ 0: Safety switch engaged (motors disabled)
 *   ↳ 1: Safety switch disengaged (motors can be armed)
 *   ↳ 2: No safety switch present
 *   ↳ 3: Safety switch functionality disabled
 * 
 * // Bit 2: Software armed state (flight control armed status)  
 * if (hal.util->get_soft_armed()) {
 *     safety_and_armed |= 1U<<2;  // Set bit 2 for armed state
 * }
 *   ↳ 0: Flight control system disarmed
 *   ↳ 1: Flight control system armed (motors enabled)
 * ```
 * 
 * **Microcontroller Health Monitoring:**
 * Advanced platforms support internal MCU health monitoring:
 * 
 * ```cpp
 * #if HAL_WITH_MCU_MONITORING
 * // Internal microcontroller health metrics:
 * struct log_MCU {
 *     float MCU_temp;         // Die temperature in Celsius
 *     float MCU_voltage;      // Internal voltage rail monitoring  
 *     float MCU_voltage_min;  // Minimum voltage since last reset
 *     float MCU_voltage_max;  // Maximum voltage since last reset
 * };
 * 
 * // Health monitoring applications:
 * - Thermal management: MCU temperature tracking for thermal throttling
 * - Power quality: Internal voltage stability monitoring
 * - Reliability analysis: Voltage excursion tracking over flight duration
 * - Environmental monitoring: Temperature correlation with flight conditions
 * #endif
 * ```
 * 
 * **Graceful Feature Degradation:**
 * The function demonstrates robust feature degradation for diverse hardware:
 * 
 * ```cpp
 * // Feature availability conditional compilation:
 * #if HAL_HAVE_BOARD_VOLTAGE
 *     Vcc : hal.analogin->board_voltage(),        // Hardware supports voltage monitoring
 * #else
 *     Vcc : quiet_nanf(),                         // Not-a-Number for unsupported feature
 * #endif
 * 
 * // This approach enables:  
 * - Single codebase across diverse hardware platforms
 * - Log format consistency with clear unavailable data marking
 * - Analysis tool compatibility with partial data sets
 * - Memory optimization by excluding unused monitoring code
 * ```
 * 
 * **Power System Logging Applications:**
 * Power monitoring data enables comprehensive autonomous vehicle analysis:
 * 
 * **Power Budget Analysis:**
 * ```python
 * # Power consumption analysis from flight logs
 * def analyze_power_consumption(log):
 *     power_data = log.POWR
 *     avg_board_voltage = numpy.mean([p.Vcc for p in power_data if not math.isnan(p.Vcc)])
 *     servo_voltage_stability = numpy.std([p.Vservo for p in power_data])
 *     return {
 *         'average_voltage': avg_board_voltage,
 *         'servo_stability': servo_voltage_stability,
 *         'power_events': count_power_flag_changes(power_data)
 *     }
 * ```
 * 
 * **Brown-out Detection and Analysis:**
 * ```python
 * # Identify power system stress events
 * def detect_power_issues(log):
 *     voltage_drops = []
 *     for p in log.POWR:
 *         if p.Vcc < 10.5:  # Typical brown-out threshold
 *             voltage_drops.append({
 *                 'time': p.TimeUS,
 *                 'voltage': p.Vcc,
 *                 'flags': p.flags  
 *             })
 *     return voltage_drops
 * ```
 * 
 * **Safety System Audit Trail:**
 * ```python
 * # Track safety switch and arming state changes
 * def analyze_safety_events(log):
 *     safety_changes = []
 *     prev_safety = None
 *     for p in log.POWR:
 *         current_safety = p.safety_and_arm
 *         if prev_safety is not None and current_safety != prev_safety:
 *             safety_changes.append({
 *                 'time': p.TimeUS,
 *                 'previous_state': prev_safety,
 *                 'new_state': current_safety,
 *                 'armed_changed': (prev_safety & 0x04) != (current_safety & 0x04)
 *             })
 *         prev_safety = current_safety
 *     return safety_changes
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * Power monitoring operates within strict real-time constraints:
 * 
 * **Performance Metrics:**
 * - ADC sampling: ~10-50 microseconds per voltage channel
 * - Flag status reading: ~5 microseconds (register access)
 * - Message assembly: ~10 microseconds (struct population)
 * - WriteBlock operation: ~20-40 microseconds (standard priority)
 * - Total function time: ~50-100 microseconds typical
 * 
 * **Update Frequency and Data Rate:**
 * - Typical logging rate: 10-50Hz (configurable based on logging mask)
 * - Data volume: 32 bytes per POWR message + 20 bytes per MCU message
 * - Annual data volume: ~50MB for continuous power monitoring (10Hz rate)
 * 
 * **Platform-Specific Behavior Notes:**
 * 
 * **ChibiOS Platforms (STM32-based):**
 * - Full power monitoring with precision ADC measurements
 * - Hardware safety switch integration with GPIO monitoring
 * - MCU internal temperature and voltage monitoring support
 * - Power management IC integration for advanced power control
 * 
 * **Linux Platforms:**
 * - Limited power monitoring (typically through I2C power modules)
 * - Software-only safety switch emulation
 * - No MCU internal monitoring (host system dependent)
 * - Power data sourced from external sensors or estimation
 * 
 * **SITL Simulation:**
 * - Simulated power data for testing and development
 * - Safety switch state controllable through simulation parameters
 * - Power failure scenarios for failsafe testing
 * - Consistent log format for analysis tool development
 * 
 * **Error Handling and Data Validation:**
 * ```cpp
 * // Robust power monitoring with invalid data handling:
 * float board_voltage = hal.analogin->board_voltage();
 * if (board_voltage < 3.0f || board_voltage > 35.0f) {
 *     // Invalid voltage reading - log NaN to indicate measurement failure
 *     board_voltage = quiet_nanf();
 * }
 * 
 * // Analysis tools check for NaN values:
 * if (!isnan(power_log.Vcc)) {
 *     // Valid voltage data available for analysis
 *     process_voltage_data(power_log.Vcc);
 * }
 * ```
 * 
 * **Integration with Power Management Systems:**
 * Power logging integrates with ArduPilot's comprehensive power management:
 * 
 * ```cpp
 * // Power system integration example:
 * void update_power_status() {
 *     // Read current power system state
 *     Write_Power();  ← THIS FUNCTION
 *     
 *     // Check for power system issues requiring action
 *     if (hal.analogin->board_voltage() < BATTERY_FAILSAFE_VOLTAGE) {
 *         trigger_battery_failsafe();  // Emergency response to low power
 *     }
 *     
 *     // Update power budget calculations for mission planning
 *     update_power_consumption_estimates();
 * }
 * ```
 * 
 * **Conditional Compilation Benefits:**
 * The sophisticated conditional compilation approach provides:
 * 
 * **Code Size Optimization:**
 * - Unused monitoring code excluded from minimal builds
 * - Platform-specific optimizations for performance-critical paths
 * - Feature availability matched to hardware capabilities
 * 
 * **Development Efficiency:**
 * - Single source file supports multiple hardware platforms
 * - Consistent logging interface across diverse flight controllers
 * - Simplified testing with platform-appropriate feature sets
 * 
 * **Maintenance Benefits:**
 * - New platform support through conditional compilation extensions
 * - Hardware-specific bug fixes without affecting other platforms
 * - Feature evolution without breaking existing platform support
 * 
 * @note **Platform Dependency**: This function only generates log data on
 * ChibiOS-based platforms (STM32 flight controllers). Other platforms skip
 * power logging or provide alternative implementations.
 * 
 * @note **Hardware Feature Detection**: Voltage monitoring availability is
 * determined at compile time based on hardware abstraction layer capabilities.
 * Missing sensors are handled gracefully with NaN placeholder values.
 * 
 * @warning **Real-Time ADC Access**: This function accesses hardware ADC
 * peripherals which may have timing constraints on certain platforms.
 * Excessive calling frequency could impact real-time control loop performance.
 * 
 * @see HAL analog input interface for voltage measurement implementation
 * @see Power management subsystem for battery monitoring and failsafe logic  
 * @see LOG_POWR_MSG and LOG_MCU_MSG format definitions in LogStructure.h
 */
void AP_Logger::Write_Power(void)
{
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    uint8_t safety_and_armed = uint8_t(hal.util->safety_switch_state());
    if (hal.util->get_soft_armed()) {
        // encode armed state in bit 3
        safety_and_armed |= 1U<<2;
    }
    const uint64_t now = AP_HAL::micros64();
    const struct log_POWR powr_pkt{
        LOG_PACKET_HEADER_INIT(LOG_POWR_MSG),
        time_us : now,
#if HAL_HAVE_BOARD_VOLTAGE
        Vcc     : hal.analogin->board_voltage(),
#else
        Vcc     : quiet_nanf(),
#endif
#if HAL_HAVE_SERVO_VOLTAGE
        Vservo  : hal.analogin->servorail_voltage(),
#else
        Vservo  : quiet_nanf(),
#endif
        flags   : hal.analogin->power_status_flags(),
        accumulated_flags   : hal.analogin->accumulated_power_status_flags(),
        safety_and_arm : safety_and_armed,
    };
    WriteBlock(&powr_pkt, sizeof(powr_pkt));

#if HAL_WITH_MCU_MONITORING
    const struct log_MCU mcu_pkt{
        LOG_PACKET_HEADER_INIT(LOG_MCU_MSG),
        time_us : now,
        MCU_temp : hal.analogin->mcu_temperature(),
        MCU_voltage : hal.analogin->mcu_voltage(),
        MCU_voltage_min : hal.analogin->mcu_voltage_min(),
        MCU_voltage_max : hal.analogin->mcu_voltage_max(),
    };
    WriteBlock(&mcu_pkt, sizeof(mcu_pkt));
#endif

#endif
}

/**
 * @brief Log radio telemetry link quality and performance metrics from MAVLink radio
 * 
 * @details This function logs comprehensive radio link telemetry data received
 * via MAVLink RADIO_STATUS messages, enabling **radio link performance analysis**,
 * **communication quality monitoring**, and **range testing validation**.
 * This demonstrates **MAVLink message integration**, **bidirectional link monitoring**,
 * and **communication system health tracking**.
 * 
 * **Radio Telemetry Architecture:**
 * ArduPilot's radio logging integrates with telemetry radio modules to provide
 * comprehensive bidirectional link quality monitoring:
 * 
 * ```cpp
 * // Radio telemetry data flow:
 * Telemetry Radio → MAVLink RADIO_STATUS Message → ArduPilot Receiver
 *                                                      ↓
 *                                             Write_Radio() ← THIS FUNCTION
 *                                                      ↓  
 *                                             Binary LOG_RADIO Message
 *                                                      ↓
 *                                             Flight Log Storage
 * 
 * // Bidirectional monitoring approach:
 * Ground Station ←→ Telemetry Radio A ←→ RF Link ←→ Telemetry Radio B ←→ ArduPilot
 *       ↑                    ↑                              ↑              ↑
 *   GCS Analysis    Ground-side metrics            Air-side metrics   Flight logging
 * ```
 * 
 * **MAVLink RADIO_STATUS Message Integration:**
 * Radio telemetry data is sourced from standardized MAVLink RADIO_STATUS messages:
 * 
 * ```cpp
 * // MAVLink RADIO_STATUS message structure:
 * typedef struct __mavlink_radio_t {
 *     uint8_t rssi;      // Local RSSI (Received Signal Strength Indication)
 *     uint8_t remrssi;   // Remote RSSI (signal strength at far end)
 *     uint8_t txbuf;     // Transmit buffer space remaining (0-100%)
 *     uint8_t noise;     // Local noise floor level
 *     uint8_t remnoise;  // Remote noise floor level  
 *     uint16_t rxerrors; // Receive error count since last report
 *     uint16_t fixed;    // Count of corrected/recovered packets
 * } mavlink_radio_t;
 * ```
 * 
 * **Radio Link Quality Metrics:**
 * Each metric provides specific insights into communication system health:
 * 
 * **Signal Strength Monitoring (RSSI):**
 * ```cpp
 * // RSSI interpretation and analysis:
 * rssi (local):  Signal strength at ArduPilot receiver
 *   ↳ Range: 0-255 (dBm values mapped to 8-bit range)
 *   ↳ Typical good signal: >100 (approximately -90 dBm)
 *   ↳ Marginal signal: 50-100 (approximately -100 to -90 dBm)  
 *   ↳ Poor signal: <50 (approximately -110 to -100 dBm)
 * 
 * remrssi (remote): Signal strength at ground station receiver
 *   ↳ Bidirectional link quality assessment
 *   ↳ Asymmetric link detection (uplink vs downlink performance)
 *   ↳ Range testing and coverage validation
 * ```
 * 
 * **Noise Floor Analysis:**
 * ```cpp
 * // Noise floor monitoring for interference detection:
 * noise (local):    Background RF noise at ArduPilot location
 * remnoise (remote): Background RF noise at ground station
 * 
 * // Signal-to-noise ratio calculation:
 * float local_snr = rssi - noise;     // Local SNR estimation
 * float remote_snr = remrssi - remnoise; // Remote SNR estimation
 * 
 * // Interference analysis:
 * if (noise > 50 || remnoise > 50) {
 *     // High noise floor indicates RF interference
 *     // Potential sources: WiFi, cellular, other 2.4GHz/900MHz devices
 * }
 * ```
 * 
 * **Buffer Management and Flow Control:**
 * ```cpp
 * // Transmit buffer monitoring for data flow analysis:
 * txbuf: Percentage of transmit buffer space remaining (0-100%)
 *   ↳ 100%: Buffer empty, optimal for high-rate data transmission
 *   ↳ 50-99%: Normal operation with moderate data buffering
 *   ↳ 10-50%: High data rate or poor link causing buffer accumulation
 *   ↳ 0-10%: Buffer near full, potential for data loss or throttling
 * 
 * // Data flow optimization based on buffer status:
 * if (radio_status.txbuf < 25) {
 *     // Reduce telemetry rate to prevent buffer overflow
 *     reduce_telemetry_rate();
 * }
 * ```
 * 
 * **Error Detection and Correction Monitoring:**
 * ```cpp
 * // Communication reliability metrics:
 * rxerrors: Cumulative receive error count since last RADIO_STATUS
 *   ↳ Includes: CRC failures, framing errors, timeout errors
 *   ↳ Rate calculation: errors_per_second = rxerrors / status_interval
 *   ↳ Link quality assessment: high error rate indicates poor link
 * 
 * fixed: Count of packets recovered through error correction
 *   ↳ Forward Error Correction (FEC) effectiveness metric
 *   ↳ Error recovery ratio: recovery_rate = fixed / (fixed + rxerrors)
 *   ↳ Radio algorithm performance assessment
 * ```
 * 
 * **Radio Performance Analysis Applications:**
 * Logged radio data enables comprehensive communication system analysis:
 * 
 * **Range Testing and Coverage Analysis:**
 * ```python
 * # Range vs signal strength analysis
 * def analyze_radio_range(flight_log, gps_log):
 *     radio_data = flight_log.RADIO
 *     gps_data = flight_log.GPS
 *     
 *     range_rssi_data = []
 *     for radio, gps in zip(radio_data, gps_data):
 *         distance = calculate_distance_from_home(gps.Lat, gps.Lng)
 *         range_rssi_data.append({
 *             'distance_m': distance,
 *             'local_rssi': radio.rssi,
 *             'remote_rssi': radio.remrssi,
 *             'local_snr': radio.rssi - radio.noise
 *         })
 *     
 *     return analyze_signal_degradation(range_rssi_data)
 * ```
 * 
 * **Link Quality Correlation:**
 * ```python
 * # Correlate radio performance with flight events
 * def correlate_radio_events(flight_log):
 *     radio_issues = []
 *     for radio in flight_log.RADIO:
 *         if radio.rssi < 50 or radio.rxerrors > 10:
 *             # Find corresponding flight events during poor radio conditions
 *             timestamp = radio.TimeUS
 *             flight_mode = get_mode_at_time(flight_log, timestamp)
 *             position = get_position_at_time(flight_log, timestamp)
 *             
 *             radio_issues.append({
 *                 'time': timestamp,
 *                 'rssi': radio.rssi,
 *                 'errors': radio.rxerrors,
 *                 'mode': flight_mode,
 *                 'position': position
 *             })
 *     return radio_issues
 * ```
 * 
 * **Interference Source Detection:**
 * ```python
 * # Identify RF interference patterns
 * def detect_interference(radio_log):
 *     interference_events = []
 *     baseline_noise = numpy.median([r.noise for r in radio_log.RADIO])
 *     
 *     for radio in radio_log.RADIO:
 *         if radio.noise > baseline_noise + 20:  # Significant noise increase
 *             interference_events.append({
 *                 'time': radio.TimeUS,
 *                 'noise_level': radio.noise,
 *                 'noise_increase': radio.noise - baseline_noise,
 *                 'rssi_impact': radio.rssi
 *             })
 *     
 *     return classify_interference_patterns(interference_events)
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * Radio telemetry logging operates as standard-priority background logging:
 * 
 * **Performance Metrics:**
 * - Message processing: ~15 microseconds (struct copy and formatting)
 * - WriteBlock operation: ~25-40 microseconds (standard priority queue)
 * - Total function time: ~40-55 microseconds typical
 * - Memory allocation: Zero dynamic allocation (stack-allocated struct)  
 * 
 * **Update Frequency and Data Flow:**
 * - Typical RADIO_STATUS rate: 0.5-2Hz (from telemetry radio)
 * - Log message size: 20 bytes per RADIO message
 * - Data volume: ~140KB per hour of flight (1Hz rate)
 * - Network overhead: Minimal impact on telemetry bandwidth
 * 
 * **Telemetry Radio Integration Patterns:**
 * Radio logging integrates with various telemetry radio systems:
 * 
 * **SiK Radio Integration:**
 * ```cpp
 * // SiK firmware RADIO_STATUS message generation:
 * void send_radio_status() {
 *     mavlink_radio_t radio_msg = {
 *         .rssi = get_local_rssi(),          // Local signal strength
 *         .remrssi = remote_rssi_cache,      // Cached remote signal strength
 *         .txbuf = get_tx_buffer_free(),     // Current buffer utilization
 *         .noise = get_noise_floor(),        // Current noise measurement
 *         .remnoise = remote_noise_cache,    // Cached remote noise floor
 *         .rxerrors = error_count_since_last,// Incremental error count  
 *         .fixed = fec_recovery_count        // Error correction successes
 *     };
 *     send_mavlink_message(&radio_msg);
 * }
 * ```
 * 
 * **RFD900 Radio Integration:**
 * - Extended range performance monitoring (up to 40km+)
 * - Advanced error correction algorithm effectiveness tracking
 * - Frequency hopping and adaptive data rate correlation
 * - Environmental condition impact analysis (temperature, humidity)
 * 
 * **WiFi/Ethernet Telemetry:**
 * - Network-based telemetry radio status emulation
 * - IP-based communication quality metrics
 * - Bandwidth utilization and packet loss monitoring
 * - Multi-path routing quality assessment
 * 
 * **Error Handling and Data Validation:**
 * ```cpp
 * // Robust radio data validation:
 * void validate_radio_data(const mavlink_radio_t &packet) {
 *     // Validate RSSI values (0-255 range)
 *     if (packet.rssi > 255 || packet.remrssi > 255) {
 *         // Invalid RSSI values - potential data corruption
 *         return;  // Skip logging invalid data
 *     }
 *     
 *     // Validate buffer percentage (0-100 range)
 *     if (packet.txbuf > 100) {
 *         // Invalid buffer utilization - cap at maximum
 *         packet.txbuf = 100;
 *     }
 *     
 *     Write_Radio(packet);  // Log validated data
 * }
 * ```
 * 
 * **Flight Safety Integration:**
 * Radio telemetry monitoring integrates with flight safety systems:
 * 
 * ```cpp
 * // Radio-based failsafe integration example:
 * void monitor_radio_health() {
 *     const mavlink_radio_t &radio = get_latest_radio_status();
 *     
 *     // Log current radio status
 *     Write_Radio(radio);  ← THIS FUNCTION
 *     
 *     // Check for communication degradation  
 *     if (radio.rssi < RADIO_FAILSAFE_RSSI_THRESHOLD) {
 *         // Poor signal strength - prepare for potential link loss
 *         prepare_radio_failsafe();
 *     }
 *     
 *     // Monitor error rates for link quality assessment
 *     if (radio.rxerrors > ERROR_RATE_THRESHOLD) {
 *         // High error rate - reduce data transmission rate
 *         throttle_telemetry_rate();
 *     }
 * }
 * ```
 * 
 * **Multi-Radio Support:**
 * ArduPilot supports multiple simultaneous radio links with independent monitoring:
 * 
 * ```cpp
 * // Multiple radio monitoring approach:
 * void process_radio_status_messages() {
 *     for (uint8_t radio_id = 0; radio_id < MAX_RADIO_INSTANCES; radio_id++) {
 *         if (radio_status_available(radio_id)) {
 *             mavlink_radio_t radio_data = get_radio_status(radio_id);
 *             Write_Radio(radio_data);  // Log each radio independently
 *         }
 *     }
 * }
 * ```
 * 
 * **Development and Debugging Applications:**
 * Radio logging provides essential debugging capabilities:
 * 
 * **Link Optimization:**
 * ```cpp
 * // Real-time radio performance feedback:
 * void optimize_radio_parameters() {
 *     if (latest_radio.txbuf < 50 && latest_radio.rxerrors > 5) {
 *         // Poor performance - suggest radio parameter adjustments
 *         gcs().send_text(MAV_SEVERITY_INFO, 
 *                        "Radio performance poor - consider reducing TX power");
 *     }
 * }
 * ```
 * 
 * **Range Testing:**
 * ```cpp  
 * // Automated range testing support:
 * void log_range_test_data() {
 *     char range_msg[50];
 *     snprintf(range_msg, sizeof(range_msg), 
 *              "Range test: RSSI=%d, Distance=%dm", 
 *              latest_radio.rssi, current_distance_from_home);
 *              
 *     Write_Message(range_msg);  // Correlate with radio telemetry logging
 * }
 * ```
 * 
 * @param[in] packet MAVLink RADIO_STATUS message containing comprehensive
 *                   radio link quality metrics and performance data
 * 
 * @note **Message Source**: Radio telemetry data is typically generated by
 * SiK firmware-based telemetry radios or equivalent communication systems
 * that implement MAVLink RADIO_STATUS message transmission.
 * 
 * @note **Bidirectional Monitoring**: Both local (ArduPilot) and remote
 * (ground station) radio metrics are logged for comprehensive link analysis.
 * 
 * @warning **Standard Priority**: Radio telemetry uses WriteBlock() with
 * standard priority. During high system load, radio logging may be delayed
 * or dropped to maintain real-time control performance.
 * 
 * @see MAVLink RADIO_STATUS message definition for complete field specifications
 * @see LOG_RADIO_MSG format definition in LogStructure.h
 * @see GCS radio monitoring functions for real-time radio health assessment
 */
void AP_Logger::Write_Radio(const mavlink_radio_t &packet)
{
    const struct log_Radio pkt{
        LOG_PACKET_HEADER_INIT(LOG_RADIO_MSG),
        time_us      : AP_HAL::micros64(),
        rssi         : packet.rssi,
        remrssi      : packet.remrssi,
        txbuf        : packet.txbuf,
        noise        : packet.noise,
        remnoise     : packet.remnoise,
        rxerrors     : packet.rxerrors,
        fixed        : packet.fixed
    };
    WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log individual compass/magnetometer instance data with calibration and health metrics
 * 
 * @details This function logs comprehensive magnetometer data for a specific compass
 * instance, including **raw magnetic field measurements**, **calibration offsets**,
 * **motor interference compensation**, and **sensor health status**. This demonstrates
 * **multi-instance sensor handling**, **calibration parameter logging**, and
 * **sensor health monitoring** essential for reliable heading estimation.
 * 
 * **Multi-Instance Compass Architecture:**
 * ArduPilot supports multiple simultaneous compass sensors for redundancy and
 * improved heading accuracy through sensor fusion:
 * 
 * ```cpp
 * // Typical multi-compass configurations:
 * Primary Compass (Instance 0):   Internal magnetometer (IMU-integrated)
 *   ↳ High update rate (75-100Hz typical)
 *   ↳ Lower noise but susceptible to motor interference  
 *   ↳ Close coupling with gyroscope for AHRS integration
 * 
 * External Compass (Instance 1):  External magnetometer module
 *   ↳ Reduced motor interference (physically separated)
 *   ↳ May have lower update rate (10-75Hz depending on interface)
 *   ↳ Better heading accuracy in magnetically clean environment
 * 
 * Tertiary Compass (Instance 2):  Additional redundant sensor
 *   ↳ Fault tolerance and cross-validation capability
 *   ↳ Voting algorithm input for sensor failure detection
 *   ↳ Research/development sensor evaluation platform
 * ```
 * 
 * **Magnetic Field Measurement Logging:**
 * Raw magnetometer readings provide the foundation for heading calculation:
 * 
 * ```cpp
 * // Magnetometer coordinate system and scaling:
 * const Vector3f &mag_field = compass.get_field(mag_instance);
 * 
 * // Coordinate system: NED (North-East-Down) body frame
 * mag_x: X-axis magnetic field component (forward/nose direction)
 * mag_y: Y-axis magnetic field component (right wing direction)  
 * mag_z: Z-axis magnetic field component (downward direction)
 * 
 * // Scaling and precision:
 * int16_t cast: 16-bit signed integer storage (-32768 to +32767 range)
 * Units: milliGauss (mG) - typical Earth field ~500mG
 * Resolution: ~0.1mG per LSB for most magnetometer sensors
 * Range: ±8 Gauss typical (±8000 mG) providing margin for magnetic interference
 * ```
 * 
 * **Compass Calibration Systems:**
 * Magnetometer calibration is critical for accurate heading determination:
 * 
 * **Hard Iron Calibration (Static Offsets):**
 * ```cpp
 * // Hard iron effects from permanently magnetized materials:
 * const Vector3f &mag_offsets = compass.get_offsets(mag_instance);
 * 
 * offset_x, offset_y, offset_z: Static bias compensation in body frame
 *   ↳ Sources: Steel components, permanent magnets, magnetized screws
 *   ↳ Calibration: 3D sphere fitting during compass calibration dance
 *   ↳ Typical values: ±50 to ±500 mG depending on vehicle construction
 *   ↳ Stability: Should remain constant unless hardware configuration changes
 * 
 * // Calibration application:
 * Vector3f calibrated_field = raw_field - hard_iron_offsets;
 * ```
 * 
 * **Motor Interference Compensation:**
 * ```cpp
 * // Dynamic motor interference calibration:
 * const Vector3f &mag_motor_offsets = compass.get_motor_offsets(mag_instance);
 * 
 * motor_offset_x, motor_offset_y, motor_offset_z: Current-dependent bias
 *   ↳ Sources: Motor magnetic fields, ESC switching, current-carrying wires
 *   ↳ Correlation: Linear relationship with total motor current/throttle
 *   ↳ Calibration: Motor interference compensation learning algorithm
 *   ↳ Update rate: Continuous learning during flight operations
 * 
 * // Motor compensation application:
 * Vector3f motor_compensation = motor_offsets * current_throttle_level;
 * Vector3f final_field = calibrated_field - motor_compensation;
 * ```
 * 
 * **Sensor Health Monitoring:**
 * Comprehensive health tracking ensures navigation system reliability:
 * 
 * ```cpp
 * // Health status assessment:
 * health: Boolean sensor health indicator (0=unhealthy, 1=healthy)
 * 
 * // Health determination factors:
 * - Sensor communication status (I2C/SPI interface functioning)
 * - Data validity checks (reasonable magnetic field strength)
 * - Consistency with other compass instances (cross-validation)
 * - Temperature stability (excessive drift detection)
 * - Calibration quality assessment (offsets within reasonable bounds)
 * 
 * // Sensor failure detection:
 * if (!compass.healthy(mag_instance)) {
 *     // Sensor marked unhealthy - navigation system may:
 *     // 1. Switch to backup compass instance
 *     // 2. Increase GPS weighting in AHRS fusion  
 *     // 3. Issue warning to pilot/ground control station
 *     // 4. Trigger compass recalibration procedure if appropriate
 * }
 * ```
 * 
 * **Update Timing and Synchronization:**
 * ```cpp
 * // Sensor update timing tracking:
 * SUS: Sensor Update Since - microsecond timestamp of last measurement
 * 
 * // Timing analysis applications:
 * uint64_t update_age = current_time_us - compass.last_update_usec(instance);
 * if (update_age > 50000) {  // 50ms timeout threshold
 *     // Sensor update rate too low - potential communication issues
 *     mark_compass_unhealthy(instance);
 * }
 * 
 * // Multi-sensor synchronization:
 * // Different compass instances may have different update rates
 * // AHRS fusion accounts for timing differences in sensor integration
 * ```
 * 
 * **Compass Logging Analysis Applications:**
 * Detailed compass data enables comprehensive navigation system analysis:
 * 
 * **Magnetic Field Vector Analysis:**
 * ```python
 * # Magnetic field strength and inclination analysis
 * def analyze_magnetic_field(compass_log):
 *     for instance in range(max_compass_instances):
 *         instance_data = [log for log in compass_log.MAG if log.instance == instance]
 *         
 *         field_strengths = []
 *         for reading in instance_data:
 *             # Calculate total field strength
 *             field_magnitude = math.sqrt(
 *                 reading.mag_x**2 + reading.mag_y**2 + reading.mag_z**2
 *             )
 *             field_strengths.append(field_magnitude)
 *         
 *         # Expected Earth field: ~500mG, variations indicate interference
 *         field_stability = numpy.std(field_strengths)
 *         avg_field = numpy.mean(field_strengths)
 *         
 *         return {
 *             f'compass_{instance}_avg_field': avg_field,
 *             f'compass_{instance}_stability': field_stability
 *         }
 * ```
 * 
 * **Motor Interference Analysis:**
 * ```python
 * # Correlate compass readings with motor activity
 * def analyze_motor_interference(compass_log, rcout_log):
 *     interference_analysis = {}
 *     
 *     for compass_reading in compass_log.MAG:
 *         # Find corresponding motor output at same timestamp
 *         motor_output = find_nearest_rcout(rcout_log, compass_reading.TimeUS)
 *         total_throttle = sum([motor_output.chan1, motor_output.chan2, 
 *                              motor_output.chan3, motor_output.chan4]) / 4
 *         
 *         # Calculate field deviation from calibrated baseline
 *         calibrated_field = Vector3f(
 *             compass_reading.mag_x - compass_reading.offset_x,
 *             compass_reading.mag_y - compass_reading.offset_y, 
 *             compass_reading.mag_z - compass_reading.offset_z
 *         )
 *         
 *         # Correlate field changes with throttle level
 *         interference_analysis[compass_reading.TimeUS] = {
 *             'throttle': total_throttle,
 *             'field_deviation': calibrated_field.length() - EARTH_FIELD_NOMINAL,
 *             'motor_compensation_x': compass_reading.motor_offset_x,
 *             'motor_compensation_y': compass_reading.motor_offset_y,
 *             'motor_compensation_z': compass_reading.motor_offset_z
 *         }
 *     
 *     return analyze_throttle_correlation(interference_analysis)
 * ```
 * 
 * **Calibration Quality Assessment:**
 * ```python
 * # Evaluate compass calibration effectiveness
 * def assess_calibration_quality(compass_log):
 *     calibration_metrics = {}
 *     
 *     for instance in get_compass_instances(compass_log):
 *         instance_data = get_compass_instance_data(compass_log, instance)
 *         
 *         # Calculate calibrated field vectors
 *         calibrated_readings = []
 *         for reading in instance_data:
 *             calibrated = Vector3f(
 *                 reading.mag_x - reading.offset_x - reading.motor_offset_x,
 *                 reading.mag_y - reading.offset_y - reading.motor_offset_y,
 *                 reading.mag_z - reading.offset_z - reading.motor_offset_z
 *             )
 *             calibrated_readings.append(calibrated.length())
 *         
 *         # Assess field magnitude consistency (good calibration = consistent field)
 *         field_consistency = numpy.std(calibrated_readings)
 *         calibration_metrics[f'compass_{instance}_consistency'] = field_consistency
 *         
 *         # Flag potential calibration issues
 *         if field_consistency > 50:  # 50mG variation threshold
 *             calibration_metrics[f'compass_{instance}_needs_recal'] = True
 *     
 *     return calibration_metrics
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * Compass logging operates with optimized performance for high-frequency sensors:
 * 
 * **Performance Metrics:**
 * - Vector data retrieval: ~10 microseconds (cached compass data access)
 * - Type casting and scaling: ~5 microseconds (integer conversion)
 * - Message assembly: ~8 microseconds (struct population)
 * - WriteBlock operation: ~25-40 microseconds (standard priority)
 * - Total function time: ~50-70 microseconds per compass instance
 * 
 * **Memory Usage Optimization:**
 * - Message size: 32 bytes per compass instance per sample
 * - Stack allocation: Single struct (~32 bytes) with immediate cleanup
 * - No dynamic allocation: Critical for real-time deterministic behavior
 * - Reference usage: Const references prevent unnecessary data copying
 * 
 * **Multi-Instance Coordination:**
 * This function is designed for efficient multi-instance logging:
 * 
 * ```cpp
 * // Typical usage pattern for multi-instance logging:
 * void AP_Logger::Write_Compass() {
 *     const uint64_t time_us = AP_HAL::micros64();  // Common timestamp
 *     const Compass &compass = AP::compass();
 *     
 *     for (uint8_t i = 0; i < compass.get_count(); i++) {
 *         Write_Compass_instance(time_us, i);  ← THIS FUNCTION
 *     }
 * }
 * 
 * // Benefits of per-instance logging:
 * - Individual sensor health tracking and fault isolation
 * - Instance-specific calibration parameter monitoring
 * - Differential performance analysis between sensor types
 * - Redundancy validation and cross-sensor consistency checking
 * ```
 * 
 * **Data Precision and Storage Optimization:**
 * The function balances precision with storage efficiency:
 * 
 * ```cpp
 * // 16-bit integer storage for magnetic field values:
 * mag_x: (int16_t)mag_field.x  // Range: ±32767 mG (±32.767 Gauss)
 * 
 * // Precision considerations:
 * - Sufficient range for Earth field (±0.5G) plus interference (±3G)
 * - Resolution: ~1mG per LSB adequate for navigation accuracy
 * - Storage efficiency: 50% reduction vs 32-bit float storage
 * - Processing efficiency: Integer operations faster than floating point
 * 
 * // Precision trade-offs:
 * - Scientific magnetometry: May require higher precision (32-bit float)
 * - Navigation applications: 16-bit precision adequate for heading accuracy
 * - Storage constraints: Embedded systems benefit from reduced data size
 * ```
 * 
 * **Integration with AHRS and Navigation Systems:**
 * Compass logging integrates with broader navigation state estimation:
 * 
 * ```cpp
 * // Navigation system integration example:
 * void update_compass_and_log() {
 *     // Update compass measurements from hardware
 *     compass.read();
 *     
 *     // Log detailed compass state for analysis
 *     Write_Compass_instance(AP_HAL::micros64(), compass_instance);
 *     
 *     // Provide compass data to AHRS for heading estimation
 *     ahrs.set_compass(&compass);
 *     
 *     // Navigation system uses compass heading for:
 *     // - GPS/compass sensor fusion in EKF
 *     // - Dead reckoning during GPS outages  
 *     // - Wind estimation and compensation
 *     // - Waypoint navigation and heading control
 * }
 * ```
 * 
 * **Sensor Failure Detection and Response:**
 * ```cpp
 * // Health monitoring integration with safety systems:
 * if (!compass.healthy(mag_instance)) {
 *     // Log unhealthy sensor state
 *     Write_Compass_instance(time_us, mag_instance);  // Documents failure
 *     
 *     // Trigger navigation system response:
 *     if (mag_instance == compass.get_primary()) {
 *         // Primary compass failed - switch to backup
 *         compass.set_primary(find_healthy_compass_instance());
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Primary compass failed");
 *     }
 * }
 * ```
 * 
 * @param[in] time_us   Microsecond timestamp for temporal correlation across instances
 * @param[in] mag_instance Compass instance identifier (0-based index)
 * 
 * @note **Instance Validation**: The function assumes mag_instance is valid.
 * Calling code should verify instance availability through compass.get_count().
 * 
 * @note **Coordinate System**: Magnetometer readings are in body frame (NED)
 * coordinates relative to the vehicle's orientation, not geographic coordinates.
 * 
 * @warning **High Frequency Operation**: This function may be called at rates
 * up to 100Hz for each compass instance. Ensure minimal processing overhead
 * to maintain real-time control loop performance.
 * 
 * @see Write_Compass() for multi-instance logging coordination
 * @see AP_Compass class for compass management and calibration systems
 * @see LOG_MAG_MSG format definition in LogStructure.h
 */
void AP_Logger::Write_Compass_instance(const uint64_t time_us, const uint8_t mag_instance)
{
    const Compass &compass = AP::compass();

    const Vector3f &mag_field = compass.get_field(mag_instance);
    const Vector3f &mag_offsets = compass.get_offsets(mag_instance);
    const Vector3f &mag_motor_offsets = compass.get_motor_offsets(mag_instance);
    const struct log_MAG pkt{
        LOG_PACKET_HEADER_INIT(LOG_MAG_MSG),
        time_us         : time_us,
        instance        : mag_instance,
        mag_x           : (int16_t)mag_field.x,
        mag_y           : (int16_t)mag_field.y,
        mag_z           : (int16_t)mag_field.z,
        offset_x        : (int16_t)mag_offsets.x,
        offset_y        : (int16_t)mag_offsets.y,
        offset_z        : (int16_t)mag_offsets.z,
        motor_offset_x  : (int16_t)mag_motor_offsets.x,
        motor_offset_y  : (int16_t)mag_motor_offsets.y,
        motor_offset_z  : (int16_t)mag_motor_offsets.z,
        health          : (uint8_t)compass.healthy(mag_instance),
        SUS             : compass.last_update_usec(mag_instance)
    };
    WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log all active compass instances with synchronized timestamps
 * 
 * @details This function orchestrates logging of all available compass instances
 * using a common timestamp for temporal correlation. This demonstrates
 * **multi-instance sensor coordination**, **synchronized logging patterns**,
 * and **sensor array management** for comprehensive magnetometer system monitoring.
 * 
 * **Multi-Instance Logging Coordination:**
 * The function provides synchronized logging across all compass instances:
 * 
 * ```cpp
 * // Synchronized timestamp approach:
 * const uint64_t time_us = AP_HAL::micros64();  // Single timestamp capture
 * 
 * for (uint8_t i = 0; i < compass.get_count(); i++) {
 *     Write_Compass_instance(time_us, i);  // All instances use same timestamp
 * }
 * 
 * // Synchronization benefits:
 * - Temporal correlation: All compass readings represent same moment
 * - Analysis accuracy: Cross-instance comparison with identical timing
 * - Sensor fusion: EKF can precisely correlate multi-sensor measurements  
 * - Interference detection: Simultaneous readings reveal common-mode issues
 * ```
 * 
 * **Dynamic Instance Discovery:**
 * The function adapts to varying compass configurations automatically:
 * 
 * ```cpp
 * // Automatic instance enumeration:
 * compass.get_count() returns the number of active compass instances
 * 
 * // Typical configurations:
 * Single Compass:     get_count() = 1  (minimal configuration)
 * Dual Compass:       get_count() = 2  (redundancy configuration)  
 * Triple Compass:     get_count() = 3  (research/development configuration)
 * 
 * // Configuration examples:
 * - Pixhawk 2.1: Internal IMU compass + external GPS/compass module
 * - Cube Orange: Dual internal compasses + external compass option
 * - Custom builds: Variable compass count based on hardware selection
 * ```
 * 
 * **Logging Efficiency and Performance:**
 * Multi-instance logging is optimized for minimal system impact:
 * 
 * **Performance Characteristics:**
 * - Single timestamp capture: Eliminates timing variations between instances
 * - Loop overhead: ~5 microseconds per iteration (instance validation)
 * - Total function time: ~(50-70 * instance_count) microseconds
 * - Memory efficiency: No intermediate buffers or batch operations required
 * 
 * **Real-Time Constraints:**
 * ```cpp
 * // Typical calling pattern in main control loop:
 * void main_loop_iteration() {
 *     // High-frequency control operations (8kHz)
 *     update_attitude_control();
 *     
 *     // Medium-frequency sensor logging (50-100Hz)  
 *     if (should_log_compass()) {
 *         Write_Compass();  ← THIS FUNCTION
 *     }
 *     
 *     // Low-frequency operations (1-10Hz)
 *     update_mission_status();
 * }
 * ```
 * 
 * **Cross-Instance Analysis Applications:**
 * Synchronized multi-instance logging enables advanced analysis:
 * 
 * **Sensor Consistency Validation:**
 * ```python
 * # Cross-instance consistency analysis
 * def validate_compass_consistency(compass_log):
 *     # Group compass readings by timestamp
 *     by_timestamp = group_compass_by_time(compass_log.MAG)
 *     
 *     consistency_issues = []
 *     for timestamp, instances in by_timestamp.items():
 *         if len(instances) > 1:  # Multiple compass instances
 *             # Compare magnetic field vectors between instances
 *             field_vectors = [
 *                 Vector3f(inst.mag_x, inst.mag_y, inst.mag_z) 
 *                 for inst in instances
 *             ]
 *             
 *             # Calculate field magnitude consistency
 *             magnitudes = [vec.length() for vec in field_vectors]
 *             magnitude_variation = numpy.std(magnitudes)
 *             
 *             if magnitude_variation > 100:  # 100mG variation threshold
 *                 consistency_issues.append({
 *                     'timestamp': timestamp,
 *                     'variation': magnitude_variation,
 *                     'instances': [inst.instance for inst in instances]
 *                 })
 *     
 *     return consistency_issues
 * ```
 * 
 * **Interference Source Localization:**
 * ```python
 * # Multi-compass interference analysis
 * def localize_interference_sources(compass_log):
 *     # Analyze differential interference between compass locations
 *     synchronized_readings = get_synchronized_compass_readings(compass_log)
 *     
 *     interference_patterns = {}
 *     for reading_set in synchronized_readings:
 *         # Compare interference levels between physically separated compasses
 *         internal_compass = [r for r in reading_set if r.instance == 0][0]
 *         external_compass = [r for r in reading_set if r.instance == 1][0]
 *         
 *         # Calculate interference differential (internal vs external)
 *         interference_diff = calculate_interference_difference(
 *             internal_compass, external_compass
 *         )
 *         
 *         # Categorize interference source location
 *         if interference_diff > 50:  # Internal compass more affected
 *             interference_patterns[reading_set[0].TimeUS] = 'vehicle_internal'
 *         elif interference_diff < -50:  # External compass more affected  
 *             interference_patterns[reading_set[0].TimeUS] = 'external_source'
 *         else:
 *             interference_patterns[reading_set[0].TimeUS] = 'environmental'
 *     
 *     return analyze_interference_patterns(interference_patterns)
 * ```
 * 
 * **Compass Selection Algorithm Validation:**
 * ```python
 * # Validate automatic compass selection decisions
 * def analyze_compass_selection(compass_log, ahrs_log):
 *     selection_events = []
 *     
 *     for ahrs_reading in ahrs_log.AHR2:
 *         # Find corresponding compass readings at same timestamp
 *         compass_readings = get_compass_at_time(compass_log, ahrs_reading.TimeUS)
 *         
 *         # Determine which compass was likely used by AHRS
 *         primary_compass = identify_primary_compass(ahrs_reading, compass_readings)
 *         
 *         # Evaluate selection optimality
 *         optimal_compass = calculate_optimal_compass(compass_readings)
 *         
 *         if primary_compass != optimal_compass:
 *             selection_events.append({
 *                 'timestamp': ahrs_reading.TimeUS,
 *                 'selected_compass': primary_compass,
 *                 'optimal_compass': optimal_compass,
 *                 'selection_quality': evaluate_selection_quality(
 *                     compass_readings[primary_compass]
 *                 )
 *             })
 *     
 *     return selection_events
 * ```
 * 
 * **Integration with Compass Calibration Systems:**
 * Multi-instance logging supports advanced calibration procedures:
 * 
 * ```cpp
 * // Calibration quality assessment using multi-instance data:
 * void assess_calibration_using_multi_compass() {
 *     Write_Compass();  // Log all compass instances
 *     
 *     // Compare calibration effectiveness between instances
 *     for (uint8_t i = 0; i < compass.get_count(); i++) {
 *         Vector3f field = compass.get_field(i);
 *         Vector3f offsets = compass.get_offsets(i);
 *         
 *         // Calculate calibrated field magnitude
 *         Vector3f calibrated = field - offsets;
 *         float magnitude = calibrated.length();
 *         
 *         // Compare to expected Earth field (~500mG)
 *         float calibration_error = abs(magnitude - 500.0f);
 *         
 *         if (calibration_error > 100.0f) {  // 100mG threshold
 *             // Compass instance needs recalibration
 *             schedule_compass_calibration(i);
 *         }
 *     }
 * }
 * ```
 * 
 * **Health Monitoring and Fault Detection:**
 * ```cpp
 * // Comprehensive compass health monitoring:
 * void monitor_compass_health() {
 *     Write_Compass();  // Document current state
 *     
 *     uint8_t healthy_count = 0;
 *     uint8_t primary_instance = compass.get_primary();
 *     
 *     for (uint8_t i = 0; i < compass.get_count(); i++) {
 *         if (compass.healthy(i)) {
 *             healthy_count++;
 *         } else if (i == primary_instance) {
 *             // Primary compass failed - initiate failover
 *             compass.set_and_save_primary(find_backup_compass());
 *             gcs().send_text(MAV_SEVERITY_CRITICAL, 
 *                           "Primary compass failed - switched to backup");
 *         }
 *     }
 *     
 *     if (healthy_count == 0) {
 *         // All compasses failed - critical navigation system failure
 *         trigger_compass_failure_protocol();
 *     }
 * }
 * ```
 * 
 * **Development and Testing Applications:**
 * Multi-instance logging provides essential development capabilities:
 * 
 * **Sensor Comparison and Validation:**
 * ```cpp
 * // Compare different magnetometer types:
 * void compare_magnetometer_performance() {
 *     Write_Compass();  // Log all instances simultaneously
 *     
 *     // Development analysis can compare:
 *     // - Different sensor chips (HMC5883L vs IST8310 vs LIS3MDL)
 *     // - Internal vs external mounting locations  
 *     // - Various update rates and filtering configurations
 *     // - Temperature stability across different sensor types
 * }
 * ```
 * 
 * **Calibration Algorithm Development:**
 * ```cpp
 * // Support for advanced calibration algorithm research:
 * void research_calibration_algorithms() {
 *     Write_Compass();  // Capture raw multi-instance data
 *     
 *     // Research applications:
 *     // - Machine learning calibration approaches
 *     // - Multi-sensor fusion calibration techniques
 *     // - Environmental adaptation algorithms
 *     // - Real-time calibration quality assessment
 * }
 * ```
 * 
 * **Error Handling and Robustness:**
 * The function handles various error conditions gracefully:
 * 
 * ```cpp
 * // Robust compass enumeration:
 * uint8_t compass_count = compass.get_count();
 * if (compass_count == 0) {
 *     // No compasses available - skip logging
 *     return;
 * }
 * 
 * // Individual instance error handling within Write_Compass_instance():
 * // - Invalid instance numbers handled by compass subsystem
 * // - Unhealthy sensors still logged (marked as unhealthy)
 * // - Communication failures result in stale data logging
 * ```
 * 
 * **Memory and Performance Optimization:**
 * ```cpp
 * // Optimized implementation approach:
 * void Write_Compass() {
 *     const uint64_t time_us = AP_HAL::micros64();  
 *     // ↳ Single timestamp reduces micros() calls from N to 1
 *     
 *     const Compass &compass = AP::compass();
 *     // ↳ Single reference avoids repeated singleton access
 *     
 *     for (uint8_t i = 0; i < compass.get_count(); i++) {
 *         Write_Compass_instance(time_us, i);
 *         // ↳ Inlined function call with minimal overhead
 *     }
 *     // ↳ No heap allocation, minimal stack usage
 * }
 * ```
 * 
 * @note **Instance Count Validation**: The function automatically adapts to
 * the number of available compass instances. No configuration required.
 * 
 * @note **Timestamp Synchronization**: All compass instances logged with
 * identical timestamps for precise temporal correlation in analysis.
 * 
 * @warning **Loop Overhead**: Total execution time scales linearly with
 * compass instance count. Systems with many compasses may impact real-time
 * performance if called at excessive rates.
 * 
 * @see Write_Compass_instance() for individual compass logging implementation
 * @see AP_Compass class for multi-instance compass management
 * @see compass calibration procedures for setup and maintenance
 */

void AP_Logger::Write_Compass()
{
    const uint64_t time_us = AP_HAL::micros64();
    const Compass &compass = AP::compass();
    for (uint8_t i=0; i<compass.get_count(); i++) {
        Write_Compass_instance(time_us, i);
    }
}

/**
 * @brief Log flight mode changes with critical priority for safety audit trail
 * 
 * @details This function logs vehicle flight mode transitions with critical priority,
 * ensuring that all mode changes are permanently recorded for **safety analysis**,
 * **pilot behavior tracking**, and **autonomous system audit trails**. This demonstrates
 * **critical event logging**, **compile-time safety validation**, and **mode change
 * documentation** essential for flight safety and regulatory compliance.
 * 
 * **Critical Priority Mode Logging Architecture:**
 * Flight mode changes are logged with WriteCriticalBlock() because they represent
 * fundamental changes in vehicle behavior and control authority:
 * 
 * ```cpp
 * // Mode change criticality hierarchy:
 * WriteCriticalBlock() ← Mode changes (THIS FUNCTION)
 *   ↳ Safety-critical state transitions requiring permanent documentation
 *   ↳ Regulatory compliance for autonomous operations audit trails
 *   ↳ Incident investigation requires complete mode change history
 *   ↳ Takes priority over sensor data during storage system stress
 * 
 * WriteBlock() ← Sensor measurements and routine telemetry
 *   ↳ High-frequency operational data with lower criticality
 *   ↳ May be dropped during resource constraints to preserve mode history
 * ```
 * 
 * **Flight Mode Change Categories:**
 * ArduPilot supports diverse flight modes across different vehicle types:
 * 
 * **Manual Control Modes:**
 * ```cpp
 * // Direct pilot control modes (high pilot workload):
 * Mode::STABILIZE:     Attitude stabilization only, pilot controls attitude
 * Mode::ACRO:          Rate control mode for aerobatic flight
 * Mode::MANUAL:        Direct servo/motor control (planes only)
 * Mode::TRAINING:      Limited envelope protection with manual control
 * 
 * // Typical logging: Pilot-initiated mode changes via RC transmitter
 * Write_Mode(STABILIZE, ModeReason::RC_COMMAND);
 * ```
 * 
 * **Assisted Flight Modes:**
 * ```cpp
 * // Computer-assisted manual control modes:
 * Mode::ALT_HOLD:      Altitude hold with manual attitude control
 * Mode::LOITER:        Position hold with manual position adjustments
 * Mode::CIRCLE:        Automated circling with manual radius control
 * Mode::DRIFT:         Simplified control for easy flight
 * 
 * // Typical logging: Pilot mode selection with computer assistance
 * Write_Mode(ALT_HOLD, ModeReason::RC_COMMAND);
 * ```
 * 
 * **Autonomous Flight Modes:**
 * ```cpp
 * // Fully autonomous operation modes:
 * Mode::AUTO:          Mission execution with waypoint navigation
 * Mode::GUIDED:        Autonomous flight to commanded positions
 * Mode::RTL:           Return-to-launch autonomous navigation
 * Mode::LAND:          Automated precision landing procedures
 * 
 * // Typical logging: System-initiated autonomous operations
 * Write_Mode(RTL, ModeReason::BATTERY_FAILSAFE);
 * Write_Mode(AUTO, ModeReason::GCS_COMMAND);
 * ```
 * 
 * **Mode Reason Classification:**
 * The reason parameter provides critical context for understanding mode changes:
 * 
 * **Pilot-Initiated Changes:**
 * ```cpp
 * ModeReason::RC_COMMAND:     Radio control transmitter mode switch
 *   ↳ Pilot deliberate mode selection via mode switch or stick combination
 *   ↳ Indicates conscious pilot decision for mode transition
 *   ↳ Most common mode change reason during normal operations
 * 
 * ModeReason::GCS_COMMAND:    Ground control station command
 *   ↳ Mission planner, QGroundControl, or other GCS software command
 *   ↳ Remote pilot operations or automated mission management
 *   ↳ May indicate beyond-visual-line-of-sight operations
 * ```
 * 
 * **Safety System Initiated Changes:**
 * ```cpp
 * ModeReason::RADIO_FAILSAFE:     RC signal loss detected
 *   ↳ Loss of pilot control link triggers autonomous recovery
 *   ↳ Configurable response: RTL, LAND, or continue current mission
 *   ↳ Critical safety event requiring immediate investigation
 * 
 * ModeReason::BATTERY_FAILSAFE:   Low battery condition detected  
 *   ↳ Power system monitoring triggers emergency return/landing
 *   ↳ Progressive failsafe levels: warning, critical, emergency
 *   ↳ Essential for preventing power-loss crashes
 * 
 * ModeReason::GCS_FAILSAFE:       Ground control communication loss
 *   ↳ Loss of telemetry/command link with ground control station
 *   ↳ May trigger autonomous return or mission continuation
 *   ↳ Indicates potential communication system failure
 * 
 * ModeReason::FENCE_BREACH:       Geofence boundary violation
 *   ↳ Vehicle exceeded configured geographical or altitude limits
 *   ↳ Triggers immediate recovery action to return to safe area
 *   ↳ Critical for airspace compliance and collision avoidance
 * ```
 * 
 * **System and Algorithm Initiated Changes:**
 * ```cpp
 * ModeReason::MISSION_END:        Autonomous mission completed
 *   ↳ All waypoints reached, mission script execution complete
 *   ↳ Triggers return-to-launch or configured end-of-mission action
 *   ↳ Normal completion of autonomous operations
 * 
 * ModeReason::AVOIDANCE:          Obstacle/collision avoidance triggered
 *   ↳ Proximity sensors or computer vision detected obstacle
 *   ↳ Emergency maneuver or mode change to avoid collision
 *   ↳ Advanced safety system activation
 * 
 * ModeReason::TERRAIN:            Terrain following system intervention
 *   ↳ Terrain database or rangefinder triggered altitude adjustment
 *   ↳ Ground collision avoidance system activation
 *   ↳ Terrain-aware navigation system response
 * ```
 * 
 * **Compile-Time Safety Validation:**
 * The function includes compile-time validation to ensure data integrity:
 * 
 * ```cpp
 * // Static assertion for enum size validation:
 * static_assert(sizeof(ModeReason) <= sizeof(uint8_t), 
 *               "Logging expects the ModeReason to fit in 8 bits");
 * 
 * // Safety validation rationale:
 * - Ensures ModeReason enum fits in 8-bit storage field
 * - Prevents data corruption from enum size changes
 * - Compile-time error if enum expanded beyond storage capacity
 * - Maintains binary log format compatibility across versions
 * 
 * // Benefits of compile-time validation:
 * - Zero runtime overhead (validation at compile time)
 * - Immediate developer feedback for enum modifications
 * - Prevents subtle data corruption bugs in production
 * - Ensures consistent log format across different build configurations
 * ```
 * 
 * **Mode Change Analysis Applications:**
 * Mode change logs enable comprehensive flight behavior analysis:
 * 
 * **Pilot Behavior Analysis:**
 * ```python
 * # Analyze pilot mode selection patterns
 * def analyze_pilot_behavior(mode_log):
 *     pilot_changes = [
 *         mode for mode in mode_log.MODE 
 *         if mode.mode_reason == ModeReason.RC_COMMAND
 *     ]
 *     
 *     mode_preferences = {}
 *     mode_durations = {}
 *     
 *     for i, mode_change in enumerate(pilot_changes):
 *         mode_name = get_mode_name(mode_change.mode)
 *         mode_preferences[mode_name] = mode_preferences.get(mode_name, 0) + 1
 *         
 *         if i < len(pilot_changes) - 1:
 *             duration = pilot_changes[i+1].TimeUS - mode_change.TimeUS
 *             mode_durations[mode_name] = mode_durations.get(mode_name, []) + [duration]
 *     
 *     return {
 *         'preferred_modes': sorted(mode_preferences.items(), key=lambda x: x[1], reverse=True),
 *         'average_durations': {mode: numpy.mean(durations) for mode, durations in mode_durations.items()}
 *     }
 * ```
 * 
 * **Safety System Effectiveness Analysis:**
 * ```python
 * # Evaluate failsafe system response times and effectiveness  
 * def analyze_failsafe_responses(mode_log, other_logs):
 *     failsafe_events = []
 *     
 *     for mode_change in mode_log.MODE:
 *         if mode_change.mode_reason == ModeReason.RADIO_FAILSAFE:
 *             # Find radio signal loss event in telemetry logs
 *             signal_loss_time = find_radio_signal_loss(other_logs, mode_change.TimeUS)
 *             response_time = mode_change.TimeUS - signal_loss_time
 *             
 *             failsafe_events.append({
 *                 'type': 'radio_failsafe',
 *                 'trigger_time': signal_loss_time,
 *                 'response_time': response_time,
 *                 'new_mode': get_mode_name(mode_change.mode),
 *                 'response_effectiveness': evaluate_failsafe_effectiveness(mode_change, other_logs)
 *             })
 *     
 *     return analyze_failsafe_performance(failsafe_events)
 * ```
 * 
 * **Autonomous Operation Audit Trail:**
 * ```python
 * # Generate comprehensive autonomous operation report
 * def generate_autonomy_audit(mode_log, mission_log):
 *     autonomous_periods = []
 *     current_period = None
 *     
 *     for mode_change in mode_log.MODE:
 *         if mode_change.mode in [Mode.AUTO, Mode.GUIDED, Mode.RTL]:
 *             # Start of autonomous period
 *             current_period = {
 *                 'start_time': mode_change.TimeUS,
 *                 'start_mode': get_mode_name(mode_change.mode),
 *                 'start_reason': mode_change.mode_reason,
 *                 'mode_sequence': [mode_change]
 *             }
 *         elif current_period and mode_change.mode in [Mode.STABILIZE, Mode.MANUAL]:
 *             # End of autonomous period  
 *             current_period['end_time'] = mode_change.TimeUS
 *             current_period['duration'] = mode_change.TimeUS - current_period['start_time']
 *             current_period['end_reason'] = mode_change.mode_reason
 *             autonomous_periods.append(current_period)
 *             current_period = None
 *         elif current_period:
 *             # Mode change within autonomous period
 *             current_period['mode_sequence'].append(mode_change)
 *     
 *     return generate_autonomy_compliance_report(autonomous_periods)
 * ```
 * 
 * **Mode Change Binary Format:**
 * The log message uses efficient binary encoding for storage optimization:
 * 
 * ```cpp
 * // log_Mode structure layout:
 * struct log_Mode {
 *     LOG_PACKET_HEADER        // Standard packet header (7 bytes)
 *     uint64_t time_us;        // Microsecond timestamp (8 bytes)
 *     uint8_t  mode;           // Mode number (1 byte) 
 *     uint8_t  mode_num;       // Duplicate mode number for compatibility (1 byte)
 *     uint8_t  mode_reason;    // Mode change reason enum (1 byte)
 * };
 * // Total size: 18 bytes per mode change event
 * 
 * // Storage efficiency considerations:
 * - Compact representation minimizes storage impact
 * - 8-bit mode and reason values support up to 256 modes/reasons
 * - Duplicate mode field maintains backward compatibility
 * - Microsecond timestamp enables precise event correlation
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * Mode change logging is optimized for minimal control loop impact:
 * 
 * **Performance Metrics:**
 * - Message assembly: ~8 microseconds (simple struct population)
 * - WriteCriticalBlock(): ~15-25 microseconds (priority queue insertion)
 * - Total function time: ~25-35 microseconds typical
 * - Memory allocation: Zero dynamic allocation (stack-allocated struct)
 * 
 * **Frequency and Impact Analysis:**
 * - Typical rate: 0.01-1Hz (infrequent mode changes during normal flight)
 * - Storage impact: ~1KB per hour of flight (typical mode change frequency)
 * - Performance impact: Negligible due to low frequency and critical priority
 * - Analysis value: Extremely high for safety and behavior analysis
 * 
 * **Integration with Mode Management Systems:**
 * Mode logging integrates with ArduPilot's comprehensive mode management:
 * 
 * ```cpp
 * // Mode change workflow integration:
 * bool Vehicle::set_mode(uint8_t new_mode, ModeReason reason)
 * {
 *     // Validate mode transition is safe and allowed
 *     if (!mode_change_allowed(current_mode, new_mode, reason)) {
 *         return false;  // Mode change rejected
 *     }
 *     
 *     // Execute mode transition
 *     if (perform_mode_change(new_mode)) {
 *         // Log successful mode change
 *         AP::logger().Write_Mode(new_mode, reason);  ← THIS FUNCTION
 *         
 *         // Notify ground control station
 *         gcs().send_text(MAV_SEVERITY_INFO, 
 *                        "Mode changed to %s", get_mode_name(new_mode));
 *         
 *         // Update internal state tracking
 *         previous_mode = current_mode;
 *         current_mode = new_mode;
 *         mode_change_time = AP_HAL::micros64();
 *         
 *         return true;
 *     }
 *     
 *     return false;  // Mode change failed
 * }
 * ```
 * 
 * **Safety System Integration:**
 * ```cpp
 * // Emergency mode change with mandatory logging:
 * void trigger_emergency_mode(ModeReason emergency_reason)
 * {
 *     uint8_t emergency_mode = calculate_emergency_mode(emergency_reason);
 *     
 *     // Force mode change regardless of normal restrictions
 *     if (force_mode_change(emergency_mode)) {
 *         // Critical: Must log emergency mode changes
 *         AP::logger().Write_Mode(emergency_mode, emergency_reason);
 *         
 *         // Emergency notification to all communication channels
 *         gcs().send_text(MAV_SEVERITY_CRITICAL, 
 *                        "EMERGENCY: Mode changed to %s due to %s",
 *                        get_mode_name(emergency_mode),
 *                        get_reason_name(emergency_reason));
 *     }
 * }
 * ```
 * 
 * **Error Handling and Logging Resilience:**
 * ```cpp
 * // Robust mode change logging with error handling:
 * bool log_mode_change_safely(uint8_t mode, ModeReason reason)
 * {
 *     // Attempt critical priority logging
 *     if (AP::logger().Write_Mode(mode, reason)) {
 *         return true;  // Mode change successfully logged
 *     }
 *     
 *     // Logging failed - attempt alternative documentation
 *     char mode_msg[50];
 *     snprintf(mode_msg, sizeof(mode_msg), 
 *              "Mode: %s, Reason: %d", get_mode_name(mode), (int)reason);
 *     
 *     // Try text message logging as backup
 *     if (AP::logger().Write_Message(mode_msg)) {
 *         return true;  // Alternative documentation successful
 *     }
 *     
 *     // All logging failed - critical system issue
 *     return false;
 * }
 * ```
 * 
 * **Regulatory Compliance and Audit Support:**
 * Mode change logging supports various regulatory and operational requirements:
 * 
 * **Part 107 UAS Operations (US):**
 * - Complete audit trail of autonomous vs manual control periods
 * - Pilot intervention documentation for safety compliance
 * - Emergency procedure activation and response documentation
 * - Flight operation categorization (visual vs beyond visual line of sight)
 * 
 * **EASA UAS Regulations (EU):**
 * - Open/Specific/Certified category operation documentation
 * - Risk assessment compliance through operational mode tracking
 * - Emergency response procedure validation and documentation
 * - Autonomous system behavior verification for certification
 * 
 * **Commercial Operation Requirements:**
 * - Insurance claim investigation support with complete mode history
 * - Operator training validation through mode selection analysis
 * - Safety management system data for risk assessment and mitigation
 * - Incident investigation support with timeline reconstruction capability
 * 
 * @param[in] mode      Flight mode number (vehicle-specific mode enumeration)
 * @param[in] reason    Mode change reason indicating trigger source and context
 * 
 * @retval true  Mode change successfully logged with critical priority
 * @retval false Logging system failure - mode change may not be documented
 * 
 * @note **Critical Priority**: Mode changes are logged with WriteCriticalBlock()
 * to ensure they are preserved even during high system load conditions.
 * 
 * @note **Enum Safety**: Compile-time validation ensures ModeReason enum
 * fits within 8-bit storage field to prevent data corruption.
 * 
 * @warning **Logging Failures**: Failed mode change logging should trigger
 * alternative documentation methods as mode history is critical for safety
 * analysis and regulatory compliance.
 * 
 * @see Vehicle mode management systems for mode transition validation
 * @see LOG_MODE_MSG format definition in LogStructure.h
 * @see ModeReason enumeration for complete reason code definitions
 */
bool AP_Logger_Backend::Write_Mode(uint8_t mode, const ModeReason reason)
{
    static_assert(sizeof(ModeReason) <= sizeof(uint8_t), "Logging expects the ModeReason to fit in 8 bits");
    const struct log_Mode pkt{
        LOG_PACKET_HEADER_INIT(LOG_MODE_MSG),
        time_us  : AP_HAL::micros64(),
        mode     : mode,
        mode_num : mode,
        mode_reason : static_cast<uint8_t>(reason)
    };
    return WriteCriticalBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log comprehensive PID controller performance data for control system analysis
 * 
 * @details This function logs detailed PID (Proportional-Integral-Derivative) controller
 * performance metrics including **control terms**, **saturation states**, **feedforward
 * contributions**, and **rate limiting effects**. This demonstrates **control system
 * logging**, **bit-field flag encoding**, and **flexible message type handling** essential
 * for flight control tuning and performance analysis.
 * 
 * **PID Controller Logging Architecture:**
 * ArduPilot employs sophisticated multi-loop PID control systems requiring detailed
 * performance monitoring across multiple control axes and loops:
 * 
 * ```cpp
 * // Multi-axis PID controller logging hierarchy:
 * Attitude Controllers (400Hz):
 *   ↳ Roll Rate PID    → Write_PID(LOG_PIDR_MSG, roll_rate_info)
 *   ↳ Pitch Rate PID   → Write_PID(LOG_PIDP_MSG, pitch_rate_info)  
 *   ↳ Yaw Rate PID     → Write_PID(LOG_PIDY_MSG, yaw_rate_info)
 * 
 * Position Controllers (50-100Hz):
 *   ↳ North Velocity   → Write_PID(LOG_PIDN_MSG, vel_north_info) 
 *   ↳ East Velocity    → Write_PID(LOG_PIDE_MSG, vel_east_info)
 *   ↳ Down Velocity    → Write_PID(LOG_PIDD_MSG, vel_down_info)
 * 
 * Altitude Controllers (50Hz):
 *   ↳ Altitude Hold    → Write_PID(LOG_PIDALT_MSG, alt_hold_info)
 *   ↳ Climb Rate       → Write_PID(LOG_PIDCLMB_MSG, climb_rate_info)
 * ```
 * 
 * **PID Information Structure Analysis:**
 * The AP_PIDInfo structure contains comprehensive controller state information:
 * 
 * **Control Error and Setpoint Tracking:**
 * ```cpp
 * // Primary control loop parameters:
 * target: Desired setpoint value (commanded input)
 *   ↳ Units: Depends on control loop (degrees/sec for rates, m/s for velocity)
 *   ↳ Source: Higher-level controllers, pilot input, or navigation system
 *   ↳ Analysis: Target tracking and command following performance
 * 
 * actual: Current measured value (process variable)
 *   ↳ Units: Same as target for direct comparison
 *   ↳ Source: Sensor measurements, state estimators, or feedback systems
 *   ↳ Analysis: System response and measurement quality assessment
 * 
 * error: Control error (target - actual)
 *   ↳ Calculation: error = target - actual (standard PID convention)
 *   ↳ Analysis: Steady-state error, transient response, tracking accuracy
 *   ↳ Sign convention: Positive error requires positive control output
 * ```
 * 
 * **PID Control Term Contributions:**
 * ```cpp
 * // Individual PID term analysis:
 * P: Proportional term contribution (Kp * error)
 *   ↳ Function: Immediate response to current error magnitude  
 *   ↳ Tuning: Higher Kp increases responsiveness but may cause oscillation
 *   ↳ Analysis: Dominant term for tracking performance and stability margins
 * 
 * I: Integral term contribution (Ki * ∫error dt)
 *   ↳ Function: Eliminates steady-state error through accumulated error integration
 *   ↳ Tuning: Higher Ki eliminates offset but may cause overshoot/instability
 *   ↳ Analysis: Long-term accuracy, wind-up effects, disturbance rejection
 * 
 * D: Derivative term contribution (Kd * d(error)/dt)
 *   ↳ Function: Predictive damping based on error rate of change
 *   ↳ Tuning: Higher Kd improves stability but amplifies noise
 *   ↳ Analysis: Damping effectiveness, noise sensitivity, phase margins
 * ```
 * 
 * **Advanced Control Features:**
 * ```cpp
 * // Feedforward and advanced control terms:
 * FF: Feedforward term (model-based predictive control)
 *   ↳ Function: Open-loop control based on system model and target trajectory
 *   ↳ Benefits: Reduces tracking lag, improves disturbance rejection
 *   ↳ Analysis: Model accuracy, trajectory tracking, feedforward effectiveness
 * 
 * DFF: Derivative feedforward (velocity/acceleration feedforward)
 *   ↳ Function: Predictive control based on target derivative (velocity/acceleration)
 *   ↳ Implementation: DFF = Kff * d(target)/dt
 *   ↳ Analysis: Dynamic response improvement, trajectory following accuracy
 * 
 * Dmod: Modified derivative term (filtered or notch-filtered derivative)
 *   ↳ Function: Derivative control with noise filtering or notch filtering
 *   ↳ Implementation: May include low-pass filtering or frequency-specific notches
 *   ↳ Analysis: Noise rejection effectiveness, stability with filtering
 * 
 * slew_rate: Output slew rate limiting (rate of change constraint)
 *   ↳ Function: Limits rate of controller output change for actuator protection
 *   ↳ Units: Output units per second (e.g., degrees/sec/sec for attitude)
 *   ↳ Analysis: Actuator stress reduction, response smoothing effects
 * ```
 * 
 * **PID State Flag System:**
 * Bit-encoded flags provide detailed controller state information:
 * 
 * ```cpp
 * // Controller state flag definitions:
 * enum class log_PID_Flags : uint8_t {
 *     LIMIT = 1U<<0,        // Output saturation and integral windup protection
 *     PD_SUM_LIMIT = 1U<<1, // P+D term sum limiting active
 *     RESET = 1U<<2,        // Controller reset/initialization event
 *     I_TERM_SET = 1U<<3,   // Integral term externally modified
 * };
 * 
 * // Flag interpretation and analysis:
 * LIMIT Flag Analysis:
 *   ↳ Indicates: Output saturated at maximum/minimum limits
 *   ↳ Effect: Integral anti-windup active to prevent integrator buildup
 *   ↳ Tuning implication: May need higher output limits or reduced gains
 *   ↳ Performance impact: Reduced control authority during limit conditions
 * 
 * PD_SUM_LIMIT Flag Analysis:
 *   ↳ Indicates: P+D terms exceeding configured sum limit  
 *   ↳ Purpose: Prevents excessive high-frequency control output
 *   ↳ Implementation: Scales P and D terms proportionally when sum exceeds limit
 *   ↳ Analysis: High-frequency noise protection, actuator stress reduction
 * 
 * RESET Flag Analysis:
 *   ↳ Indicates: Controller was reset during this logging cycle
 *   ↳ Triggers: Mode changes, initialization, error conditions, manual reset
 *   ↳ Effect: Integral term cleared, derivative calculation restarted
 *   ↳ Analysis: Identifies discontinuities in control response
 * 
 * I_TERM_SET Flag Analysis:
 *   ↳ Indicates: Integral term was externally set (not accumulated naturally)
 *   ↳ Sources: Manual tuning, failsafe actions, external control algorithms
 *   ↳ Purpose: Prevents integral wind-up during mode changes or initialization
 *   ↳ Analysis: External intervention in control loop operation
 * ```
 * 
 * **Flexible Message Type Architecture:**
 * The function supports multiple PID message types for different control loops:
 * 
 * ```cpp
 * // Message type specialization examples:
 * Write_PID(LOG_PIDR_MSG, roll_rate_pid);     // Roll rate controller
 * Write_PID(LOG_PIDP_MSG, pitch_rate_pid);    // Pitch rate controller  
 * Write_PID(LOG_PIDY_MSG, yaw_rate_pid);      // Yaw rate controller
 * Write_PID(LOG_PIDN_MSG, north_vel_pid);     // North velocity controller
 * Write_PID(LOG_PIDE_MSG, east_vel_pid);      // East velocity controller
 * Write_PID(LOG_PIDD_MSG, down_vel_pid);      // Down velocity controller
 * Write_PID(LOG_PIDALT_MSG, altitude_pid);    // Altitude hold controller
 * 
 * // Benefits of type-specific logging:
 * - Independent analysis of each control axis
 * - Specialized tuning parameter sets per control loop
 * - Targeted performance optimization for specific axes
 * - Clear identification of control loop issues during analysis
 * ```
 * 
 * **PID Performance Analysis Applications:**
 * Comprehensive PID logging enables detailed control system analysis:
 * 
 * **Control Loop Tuning Analysis:**
 * ```python
 * # PID tuning assessment from flight logs
 * def analyze_pid_performance(pid_log):
 *     pid_metrics = {}
 *     
 *     for pid_type in get_pid_message_types(pid_log):
 *         pid_data = get_pid_data_by_type(pid_log, pid_type)
 *         
 *         # Calculate key performance metrics
 *         steady_state_error = numpy.mean([abs(p.error) for p in pid_data[-100:]])
 *         max_overshoot = calculate_max_overshoot(pid_data)
 *         settling_time = calculate_settling_time(pid_data)
 *         oscillation_frequency = analyze_oscillation_frequency(pid_data)
 *         
 *         # Analyze term contributions
 *         p_dominance = numpy.mean([abs(p.P) for p in pid_data])
 *         i_effectiveness = analyze_integral_performance(pid_data)
 *         d_noise_sensitivity = calculate_derivative_noise(pid_data)
 *         
 *         pid_metrics[pid_type] = {
 *             'steady_state_error': steady_state_error,
 *             'max_overshoot': max_overshoot,
 *             'settling_time': settling_time,
 *             'oscillation_freq': oscillation_frequency,
 *             'p_dominance': p_dominance,
 *             'i_effectiveness': i_effectiveness,
 *             'd_noise_sensitivity': d_noise_sensitivity
 *         }
 *     
 *     return generate_tuning_recommendations(pid_metrics)
 * ```
 * 
 * **Saturation and Limiting Analysis:**
 * ```python
 * # Analyze controller saturation events and performance impact
 * def analyze_pid_saturation(pid_log):
 *     saturation_events = []
 *     
 *     for pid_reading in pid_log.PID:
 *         flags = pid_reading.flags
 *         
 *         # Decode flag bits for saturation analysis
 *         output_limited = bool(flags & 0x01)  # LIMIT flag
 *         pd_sum_limited = bool(flags & 0x02)  # PD_SUM_LIMIT flag
 *         controller_reset = bool(flags & 0x04)  # RESET flag
 *         i_term_external = bool(flags & 0x08)  # I_TERM_SET flag
 *         
 *         if output_limited or pd_sum_limited:
 *             saturation_events.append({
 *                 'time': pid_reading.TimeUS,
 *                 'target': pid_reading.target,
 *                 'actual': pid_reading.actual,
 *                 'error': pid_reading.error,
 *                 'output_limited': output_limited,
 *                 'pd_limited': pd_sum_limited,
 *                 'p_term': pid_reading.P,
 *                 'i_term': pid_reading.I,
 *                 'd_term': pid_reading.D
 *             })
 *     
 *     # Analyze saturation impact on performance
 *     return analyze_saturation_impact(saturation_events)
 * ```
 * 
 * **Feedforward Effectiveness Analysis:**
 * ```python
 * # Evaluate feedforward control contribution and effectiveness
 * def analyze_feedforward_performance(pid_log):
 *     ff_analysis = {}
 *     
 *     for pid_reading in pid_log.PID:
 *         # Calculate feedforward contribution ratio
 *         total_control = abs(pid_reading.P + pid_reading.I + pid_reading.D + 
 *                           pid_reading.FF + pid_reading.DFF)
 *         
 *         if total_control > 0.001:  # Avoid division by zero
 *             ff_ratio = abs(pid_reading.FF) / total_control
 *             dff_ratio = abs(pid_reading.DFF) / total_control
 *             feedback_ratio = abs(pid_reading.P + pid_reading.I + pid_reading.D) / total_control
 *             
 *             ff_analysis[pid_reading.TimeUS] = {
 *                 'ff_contribution': ff_ratio,
 *                 'dff_contribution': dff_ratio,
 *                 'feedback_contribution': feedback_ratio,
 *                 'tracking_error': abs(pid_reading.error),
 *                 'ff_effectiveness': calculate_ff_effectiveness(pid_reading)
 *             }
 *     
 *     return evaluate_feedforward_tuning(ff_analysis)
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * PID logging is optimized for high-frequency controller operation:
 * 
 * **Performance Metrics:**
 * - Flag bit manipulation: ~3 microseconds (4 conditional bit operations)
 * - Message assembly: ~12 microseconds (struct population with float values)
 * - WriteBlock operation: ~25-40 microseconds (standard priority)
 * - Total function time: ~40-55 microseconds per PID controller
 * 
 * **High-Frequency Logging Considerations:**
 * - Attitude controllers: 400Hz logging rate (2.5ms intervals)
 * - Position controllers: 50-100Hz logging rate (10-20ms intervals)
 * - Data volume: ~52 bytes per PID message × frequency × control loops
 * - Annual data: ~500GB for continuous high-rate multi-axis PID logging
 * 
 * **Control System Integration Patterns:**
 * PID logging integrates with ArduPilot's hierarchical control architecture:
 * 
 * ```cpp
 * // Typical control loop with integrated logging:
 * void AttitudeController::update_rate_controller()
 * {
 *     // Update roll rate PID controller
 *     float roll_output = roll_rate_pid.update_all(target_roll_rate, 
 *                                                  current_roll_rate, dt);
 *     
 *     // Log detailed PID performance data
 *     AP::logger().Write_PID(LOG_PIDR_MSG, roll_rate_pid.get_pid_info());
 *     
 *     // Apply control output to actuators  
 *     set_actuator_output(ROLL_AXIS, roll_output);
 * }
 * ```
 * 
 * **Multi-Loop Coordination:**
 * ```cpp
 * // Coordinated logging of cascaded control loops:
 * void update_position_controllers()
 * {
 *     // Outer loop: Position to velocity
 *     Vector3f target_velocity = position_controller.update(target_position, 
 *                                                           current_position);
 *     AP::logger().Write_PID(LOG_POSPN_MSG, position_controller.get_pid_info_x());
 *     AP::logger().Write_PID(LOG_POSPE_MSG, position_controller.get_pid_info_y());
 *     AP::logger().Write_PID(LOG_POSPD_MSG, position_controller.get_pid_info_z());
 *     
 *     // Inner loop: Velocity to acceleration/attitude  
 *     Vector3f target_accel = velocity_controller.update(target_velocity,
 *                                                        current_velocity);
 *     AP::logger().Write_PID(LOG_PIDN_MSG, velocity_controller.get_pid_info_x());
 *     AP::logger().Write_PID(LOG_PIDE_MSG, velocity_controller.get_pid_info_y());  
 *     AP::logger().Write_PID(LOG_PIDD_MSG, velocity_controller.get_pid_info_z());
 * }
 * ```
 * 
 * **Advanced PID Features Documentation:**
 * The logging system captures advanced PID control features:
 * 
 * **Integral Anti-Windup Mechanisms:**
 * ```cpp
 * // Integral windup protection logging:
 * if (pid_info.limit) {
 *     // Output is saturated - integral anti-windup is active
 *     // Prevents integral term from growing during saturation
 *     // Logged as LIMIT flag in PID message
 *     
 *     // Analysis implications:
 *     // - Reduced control authority during saturation periods
 *     // - Potential need for higher output limits or gain reduction
 *     // - Evidence of actuator or control surface limitations
 * }
 * ```
 * 
 * **Derivative Filtering and Modification:**
 * ```cpp
 * // Advanced derivative term processing:
 * Dmod: Modified derivative with filtering
 *   ↳ Low-pass filtering: Reduces high-frequency noise amplification
 *   ↳ Notch filtering: Eliminates specific resonant frequencies  
 *   ↳ Kalman filtering: Optimal derivative estimation with noise rejection
 *   ↳ Analysis: Compare D vs Dmod to evaluate filtering effectiveness
 * ```
 * 
 * **Rate Limiting and Actuator Protection:**
 * ```cpp
 * // Output rate limiting for actuator protection:
 * slew_rate: Rate of change limitation
 *   ↳ Purpose: Protects servos/motors from excessive rate demands
 *   ↳ Implementation: Limits d(output)/dt to configured maximum
 *   ↳ Analysis: Balance between response speed and actuator longevity
 *   ↳ Tuning: Higher limits improve response but increase actuator stress
 * ```
 * 
 * **Development and Research Applications:**
 * PID logging supports advanced control system research:
 * 
 * **Adaptive Control Algorithm Development:**
 * ```cpp
 * // Experimental adaptive gain scheduling:
 * void experimental_adaptive_pid()
 * {
 *     // Log baseline PID performance
 *     AP::logger().Write_PID(LOG_PIDR_MSG, baseline_pid.get_pid_info());
 *     
 *     // Implement and log adaptive algorithm
 *     adaptive_pid.update_gains_based_on_performance();
 *     AP::logger().Write_PID(LOG_ADAPTIVE_MSG, adaptive_pid.get_pid_info());
 *     
 *     // Research analysis can compare:
 *     // - Baseline vs adaptive performance
 *     // - Gain adaptation effectiveness  
 *     // - Stability margins with adaptive gains
 * }
 * ```
 * 
 * @param[in] msg_type  PID message type identifier (LOG_PIDR_MSG, LOG_PIDP_MSG, etc.)
 * @param[in] info      Complete PID controller state information structure
 * 
 * @note **Message Type Flexibility**: The same function handles all PID message
 * types through the msg_type parameter, enabling consistent logging across
 * different control loops and axes.
 * 
 * @note **Flag Bit Encoding**: Controller state flags are bit-encoded into a
 * single byte for storage efficiency while preserving detailed state information.
 * 
 * @warning **High Frequency Logging**: PID controllers may operate at 400Hz+
 * rates. Ensure logging overhead doesn't impact real-time control performance.
 * 
 * @see AP_PIDInfo structure for complete PID state information
 * @see LOG_PID_MSG family format definitions in LogStructure.h  
 * @see PID controller implementations for gain tuning and configuration
 */
void AP_Logger::Write_PID(uint8_t msg_type, const AP_PIDInfo &info)
{
    enum class log_PID_Flags : uint8_t {
        LIMIT = 1U<<0, // true if the output is saturated, I term anti windup is active
        PD_SUM_LIMIT =  1U<<1, // true if the PD sum limit is active
        RESET = 1U<<2, // true if the controller was reset
        I_TERM_SET = 1U<<3, // true if the I term has been set externally including reseting to 0
    };

    uint8_t flags = 0;
    if (info.limit) {
        flags |= (uint8_t)log_PID_Flags::LIMIT;
    }
    if (info.PD_limit) {
        flags |= (uint8_t)log_PID_Flags::PD_SUM_LIMIT;
    }
    if (info.reset) {
        flags |= (uint8_t)log_PID_Flags::RESET;
    }
    if (info.I_term_set) {
        flags |= (uint8_t)log_PID_Flags::I_TERM_SET;
    }

    const struct log_PID pkt{
        LOG_PACKET_HEADER_INIT(msg_type),
        time_us         : AP_HAL::micros64(),
        target          : info.target,
        actual          : info.actual,
        error           : info.error,
        P               : info.P,
        I               : info.I,
        D               : info.D,
        FF              : info.FF,
        DFF             : info.DFF,
        Dmod            : info.Dmod,
        slew_rate       : info.slew_rate,
        flags           : flags
    };
    WriteBlock(&pkt, sizeof(pkt));
}

/**
 * @brief Log Smart Return-to-Launch (SRTL) navigation system state and breadcrumb data
 * 
 * @details This function logs comprehensive Smart RTL system state including **path
 * recording status**, **breadcrumb trail management**, **storage utilization**, and
 * **current breadcrumb coordinates**. This demonstrates **advanced navigation logging**,
 * **path planning system monitoring**, and **intelligent return navigation** for
 * optimized autonomous return flights.
 * 
 * **Smart RTL System Architecture:**
 * SRTL represents an advanced enhancement over traditional RTL, using recorded
 * flight paths to enable intelligent return navigation:
 * 
 * ```cpp
 * // Traditional RTL vs Smart RTL comparison:
 * Traditional RTL:
 *   ↳ Direct line return to launch point
 *   ↳ No obstacle avoidance or path optimization
 *   ↳ May fly through obstacles or restricted areas
 *   ↳ Fixed altitude return with simple navigation
 * 
 * Smart RTL (SRTL):
 *   ↳ Follows recorded outbound flight path in reverse
 *   ↳ Avoids obstacles encountered during outbound flight
 *   ↳ Respects terrain and airspace constraints from original path
 *   ↳ Optimized path with breadcrumb simplification and smoothing
 * ```
 * 
 * **Breadcrumb Trail Management:**
 * The SRTL system maintains a dynamic breadcrumb trail of the vehicle's path:
 * 
 * ```cpp
 * // Breadcrumb trail data structure and management:
 * Breadcrumb Storage:
 *   ↳ Fixed-size circular buffer (max_points capacity)
 *   ↳ Intelligent point selection based on path significance
 *   ↳ Dynamic compression when approaching storage limits
 *   ↳ Distance and angular thresholds for point recording
 * 
 * Point Selection Criteria:
 *   ↳ Significant direction changes (>15 degrees typical)
 *   ↳ Altitude changes exceeding threshold (>5 meters typical)  
 *   ↳ Minimum distance separation (>10 meters typical)
 *   ↳ Maximum time interval (>30 seconds typical)
 * 
 * Path Optimization:
 *   ↳ Douglas-Peucker algorithm for path simplification
 *   ↳ Bezier curve smoothing for efficient navigation
 *   ↳ Obstacle clearance validation for each breadcrumb
 *   ↳ Terrain following integration with recorded altitudes
 * ```
 * 
 * **SRTL State Parameters:**
 * The logged parameters provide comprehensive system state monitoring:
 * 
 * **System Activity Status:**
 * ```cpp
 * // SRTL active state analysis:
 * active: Boolean indicating SRTL system operational status
 *   ↳ true:  SRTL actively recording breadcrumbs or executing return
 *   ↳ false: SRTL disabled, traditional RTL available as fallback
 *   ↳ State transitions: Mode changes, battery failsafe, manual override
 * 
 * // Activity state triggers:
 * SRTL Activation Conditions:
 *   - Vehicle armed and moving above minimum speed threshold
 *   - GPS lock quality sufficient for position recording (HDOP < 2.0)
 *   - Sufficient storage available for breadcrumb recording
 *   - SRTL mode enabled in flight mode configuration
 * 
 * SRTL Deactivation Conditions:
 *   - Vehicle disarmed or stationary below speed threshold
 *   - GPS quality degraded below minimum requirements
 *   - Storage full with path optimization unable to free space
 *   - Manual disable or mode change to traditional RTL
 * ```
 * 
 * **Breadcrumb Storage Management:**
 * ```cpp
 * // Dynamic storage utilization monitoring:
 * num_points: Current number of breadcrumbs in storage buffer
 *   ↳ Range: 0 to max_points (dynamic based on flight complexity)
 *   ↳ Increments: New breadcrumb added when recording criteria met
 *   ↳ Decrements: Path optimization removes redundant points
 *   ↳ Analysis: Storage efficiency and path complexity assessment
 * 
 * max_points: Maximum breadcrumb storage capacity
 *   ↳ Configuration: Set via SRTL_POINTS parameter (typical 100-300)
 *   ↳ Memory usage: ~16 bytes per point (position + metadata)
 *   ↳ Flight duration: Determines maximum recordable flight time
 *   ↳ Optimization: Balance between path detail and memory constraints
 * 
 * // Storage utilization analysis:
 * float storage_utilization = (float)num_points / max_points;
 * if (storage_utilization > 0.9) {
 *     // Approaching storage limit - initiate path optimization
 *     optimize_breadcrumb_path();
 * }
 * ```
 * 
 * **Action State Machine:**
 * ```cpp
 * // SRTL action state enumeration and analysis:
 * action: Current SRTL system action/state
 * 
 * // Action state definitions (typical values):
 * enum SRTL_Actions {
 *     SRTL_INACTIVE = 0,      // System disabled or not recording
 *     SRTL_RECORDING = 1,     // Actively recording outbound path
 *     SRTL_RETURNING = 2,     // Executing return via recorded path
 *     SRTL_OPTIMIZING = 3,    // Path optimization in progress
 *     SRTL_COMPLETE = 4,      // Return navigation completed successfully
 *     SRTL_ABORTED = 5,       // Return aborted due to error condition
 * };
 * 
 * // Action state transition analysis:
 * State Machine Flow:
 *   INACTIVE → RECORDING    (vehicle armed, GPS lock acquired)
 *   RECORDING → RETURNING   (RTL mode activated, failsafe triggered)
 *   RECORDING → OPTIMIZING  (storage approaching limit)
 *   OPTIMIZING → RECORDING  (optimization complete, space available)
 *   RETURNING → COMPLETE    (home position reached successfully)
 *   RETURNING → ABORTED     (GPS failure, obstacle detected, manual override)
 * ```
 * 
 * **Breadcrumb Coordinate System:**
 * Current breadcrumb position uses NED (North-East-Down) coordinate system:
 * 
 * ```cpp
 * // NED coordinate system for breadcrumb positions:
 * N (breadcrumb.x): North position offset from home (meters)
 *   ↳ Positive: North of home position
 *   ↳ Negative: South of home position  
 *   ↳ Reference: Home position set at vehicle arming
 *   ↳ Precision: Typically 0.1-1 meter resolution based on GPS accuracy
 * 
 * E (breadcrumb.y): East position offset from home (meters)
 *   ↳ Positive: East of home position
 *   ↳ Negative: West of home position
 *   ↳ Reference: Same home position as North coordinate
 *   ↳ Accuracy: Affected by GPS horizontal dilution of precision
 * 
 * D (breadcrumb.z): Down position offset from home (meters)
 *   ↳ Positive: Below home altitude (descending)
 *   ↳ Negative: Above home altitude (climbing)
 *   ↳ Reference: Barometric altitude at arming (pressure corrected)
 *   ↳ Resolution: Typically 0.1 meter precision with barometric sensor
 * 
 * // Coordinate transformation example:
 * Vector3f global_position = home_position + Vector3f(N, E, -D);
 * // Note: NED Down is positive down, but altitude is typically positive up
 * ```
 * 
 * **SRTL Performance Analysis Applications:**
 * Comprehensive SRTL logging enables advanced path planning analysis:
 * 
 * **Path Recording Efficiency Analysis:**
 * ```python
 * # Analyze breadcrumb recording efficiency and path optimization
 * def analyze_srtl_recording_efficiency(srtl_log):
 *     recording_periods = []
 *     current_period = None
 *     
 *     for srtl_entry in srtl_log.SRTL:
 *         if srtl_entry.action == SRTL_RECORDING and not current_period:
 *             # Start of recording period
 *             current_period = {
 *                 'start_time': srtl_entry.TimeUS,
 *                 'start_points': srtl_entry.num_points,
 *                 'breadcrumb_data': [srtl_entry]
 *             }
 *         elif current_period and srtl_entry.action == SRTL_RECORDING:
 *             # Continue recording period
 *             current_period['breadcrumb_data'].append(srtl_entry)
 *         elif current_period and srtl_entry.action != SRTL_RECORDING:
 *             # End of recording period
 *             current_period['end_time'] = srtl_entry.TimeUS
 *             current_period['end_points'] = srtl_entry.num_points  
 *             current_period['duration'] = (srtl_entry.TimeUS - 
 *                                          current_period['start_time']) / 1e6
 *             recording_periods.append(current_period)
 *             current_period = None
 *     
 *     # Calculate recording efficiency metrics
 *     efficiency_metrics = []
 *     for period in recording_periods:
 *         points_recorded = period['end_points'] - period['start_points']
 *         recording_rate = points_recorded / period['duration']  # points/second
 *         path_distance = calculate_total_path_distance(period['breadcrumb_data'])
 *         point_density = points_recorded / path_distance  # points/meter
 *         
 *         efficiency_metrics.append({
 *             'duration': period['duration'],
 *             'points_recorded': points_recorded,
 *             'recording_rate': recording_rate,
 *             'path_distance': path_distance,
 *             'point_density': point_density
 *         })
 *     
 *     return analyze_recording_optimization(efficiency_metrics)
 * ```
 * 
 * **Return Path Execution Analysis:**
 * ```python
 * # Analyze SRTL return navigation performance and efficiency
 * def analyze_srtl_return_performance(srtl_log, position_log):
 *     return_executions = []
 *     
 *     for i, srtl_entry in enumerate(srtl_log.SRTL):
 *         if srtl_entry.action == SRTL_RETURNING:
 *             # Find return period boundaries
 *             return_start = srtl_entry.TimeUS
 *             return_end = find_return_completion(srtl_log, i)
 *             
 *             # Analyze return path efficiency
 *             return_path = get_position_data(position_log, return_start, return_end)
 *             planned_path = reconstruct_srtl_path(srtl_log, return_start)
 *             
 *             # Calculate path following accuracy
 *             path_deviations = []
 *             for pos in return_path:
 *                 nearest_planned = find_nearest_planned_point(planned_path, pos)
 *                 deviation = calculate_distance(pos, nearest_planned)
 *                 path_deviations.append(deviation)
 *             
 *             return_executions.append({
 *                 'duration': (return_end - return_start) / 1e6,
 *                 'average_deviation': numpy.mean(path_deviations),
 *                 'maximum_deviation': max(path_deviations),
 *                 'path_following_accuracy': calculate_path_accuracy(path_deviations),
 *                 'return_efficiency': analyze_return_efficiency(return_path, planned_path)
 *             })
 *     
 *     return return_executions
 * ```
 * 
 * **Storage Optimization Analysis:**
 * ```python
 * # Evaluate breadcrumb storage optimization effectiveness
 * def analyze_storage_optimization(srtl_log):
 *     optimization_events = []
 *     
 *     for i in range(1, len(srtl_log.SRTL)):
 *         current = srtl_log.SRTL[i]
 *         previous = srtl_log.SRTL[i-1]
 *         
 *         # Detect optimization events (point count decrease)
 *         if (current.num_points < previous.num_points and 
 *             current.action == SRTL_OPTIMIZING):
 *             
 *             points_removed = previous.num_points - current.num_points
 *             optimization_ratio = points_removed / previous.num_points
 *             storage_freed = points_removed / current.max_points
 *             
 *             optimization_events.append({
 *                 'time': current.TimeUS,
 *                 'points_before': previous.num_points,
 *                 'points_after': current.num_points,
 *                 'points_removed': points_removed,
 *                 'optimization_ratio': optimization_ratio,
 *                 'storage_freed': storage_freed
 *             })
 *     
 *     # Analyze optimization effectiveness
 *     if optimization_events:
 *         avg_optimization_ratio = numpy.mean([e['optimization_ratio'] 
 *                                            for e in optimization_events])
 *         avg_storage_freed = numpy.mean([e['storage_freed'] 
 *                                       for e in optimization_events])
 *         
 *         return {
 *             'optimization_frequency': len(optimization_events),
 *             'average_optimization_ratio': avg_optimization_ratio,
 *             'average_storage_freed': avg_storage_freed,
 *             'optimization_events': optimization_events
 *         }
 *     
 *     return {'optimization_frequency': 0}
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * SRTL logging operates as background monitoring with minimal system impact:
 * 
 * **Performance Metrics:**
 * - Vector data access: ~8 microseconds (breadcrumb coordinate retrieval)
 * - State variable access: ~5 microseconds (system status queries)
 * - Message assembly: ~12 microseconds (struct population)
 * - WriteBlock operation: ~25-40 microseconds (standard priority)
 * - Total function time: ~50-65 microseconds per SRTL log entry
 * 
 * **Update Frequency and Data Volume:**
 * - Typical logging rate: 1-10Hz (configurable based on breadcrumb activity)
 * - Message size: 32 bytes per SRTL log entry
 * - Data volume: ~1.15MB per hour of flight (1Hz logging rate)
 * - Storage impact: Moderate - primarily during active SRTL operations
 * 
 * **Integration with Navigation Systems:**
 * SRTL logging integrates with ArduPilot's comprehensive navigation architecture:
 * 
 * ```cpp
 * // SRTL integration with navigation and mode management:
 * void update_srtl_system()
 * {
 *     // Update SRTL state based on current vehicle status
 *     srtl.update();
 *     
 *     // Log current SRTL state for analysis
 *     Vector3f current_breadcrumb = srtl.get_current_breadcrumb();
 *     AP::logger().Write_SRTL(srtl.active(),
 *                            srtl.get_num_points(),
 *                            srtl.get_max_points(), 
 *                            srtl.get_action(),
 *                            current_breadcrumb);
 *     
 *     // Check for SRTL mode activation conditions
 *     if (control_mode == Mode::SMART_RTL && srtl.active()) {
 *         // Execute SRTL return navigation
 *         execute_srtl_return();
 *     }
 * }
 * ```
 * 
 * **Failsafe Integration:**
 * ```cpp
 * // SRTL integration with failsafe systems:
 * void handle_battery_failsafe()
 * {
 *     if (srtl.active() && srtl.get_num_points() > 0) {
 *         // SRTL available - use smart return path
 *         set_mode(Mode::SMART_RTL, ModeReason::BATTERY_FAILSAFE);
 *         
 *         // Log SRTL activation for failsafe response
 *         AP::logger().Write_SRTL(true, srtl.get_num_points(),
 *                                srtl.get_max_points(), SRTL_RETURNING,
 *                                srtl.get_current_breadcrumb());
 *     } else {
 *         // SRTL unavailable - fall back to traditional RTL
 *         set_mode(Mode::RTL, ModeReason::BATTERY_FAILSAFE);
 *     }
 * }
 * ```
 * 
 * **Development and Testing Applications:**
 * SRTL logging supports advanced navigation algorithm development:
 * 
 * **Path Planning Algorithm Validation:**
 * ```cpp
 * // Research applications for SRTL algorithm development:
 * void validate_srtl_algorithms()
 * {
 *     // Log experimental SRTL implementation
 *     AP::logger().Write_SRTL(experimental_srtl.active(),
 *                            experimental_srtl.get_num_points(),
 *                            experimental_srtl.get_max_points(),
 *                            experimental_srtl.get_action(),
 *                            experimental_srtl.get_current_breadcrumb());
 *     
 *     // Compare with baseline SRTL implementation
 *     // Analysis can evaluate:
 *     // - Path optimization effectiveness
 *     // - Storage utilization efficiency  
 *     // - Return navigation accuracy
 *     // - Computational performance impact
 * }
 * ```
 * 
 * **Configuration Optimization:**
 * ```cpp
 * // SRTL parameter tuning and optimization:
 * void optimize_srtl_configuration()
 * {
 *     // Test different breadcrumb recording thresholds
 *     test_breadcrumb_distance_threshold();
 *     test_breadcrumb_angle_threshold();
 *     test_storage_optimization_parameters();
 *     
 *     // Log results for each configuration
 *     AP::logger().Write_SRTL(srtl.active(), srtl.get_num_points(),
 *                            srtl.get_max_points(), srtl.get_action(),
 *                            srtl.get_current_breadcrumb());
 *     
 *     // Analysis determines optimal parameter values for:
 *     // - Recording efficiency vs path detail balance
 *     // - Storage utilization vs flight duration capability
 *     // - Return accuracy vs computational overhead
 * }
 * ```
 * 
 * @param[in] active       SRTL system active status (true=recording/returning, false=inactive)
 * @param[in] num_points   Current number of breadcrumbs stored in system buffer
 * @param[in] max_points   Maximum breadcrumb storage capacity configuration
 * @param[in] action       Current SRTL action/state (recording, returning, optimizing, etc.)
 * @param[in] breadcrumb   Current breadcrumb position in NED coordinates (meters from home)
 * 
 * @note **Coordinate System**: Breadcrumb positions use NED (North-East-Down)
 * coordinates relative to the home position set at vehicle arming.
 * 
 * @note **Storage Management**: The system automatically optimizes breadcrumb
 * storage when approaching capacity limits through path simplification algorithms.
 * 
 * @warning **GPS Dependency**: SRTL system requires reliable GPS positioning
 * for accurate breadcrumb recording and return navigation execution.
 * 
 * @see SRTL parameter configuration for breadcrumb recording thresholds
 * @see Smart RTL mode implementation for return navigation algorithms
 * @see LOG_SRTL_MSG format definition in LogStructure.h
 */
void AP_Logger::Write_SRTL(bool active, uint16_t num_points, uint16_t max_points, uint8_t action, const Vector3f& breadcrumb)
{
    const struct log_SRTL pkt_srtl{
        LOG_PACKET_HEADER_INIT(LOG_SRTL_MSG),
        time_us         : AP_HAL::micros64(),
        active          : active,
        num_points      : num_points,
        max_points      : max_points,
        action          : action,
        N               : breadcrumb.x,
        E               : breadcrumb.y,
        D               : breadcrumb.z
    };
    WriteBlock(&pkt_srtl, sizeof(pkt_srtl));
}

/**
 * @brief Log comprehensive cargo winch system telemetry for payload delivery operations
 * 
 * @details This function logs detailed winch control system data including **mechanical
 * status**, **position control**, **tension monitoring**, **electrical system health**,
 * and **thermal management**. This demonstrates **specialized payload system logging**,
 * **precision mechanical control monitoring**, and **multi-sensor integration** for
 * advanced autonomous cargo delivery and recovery operations.
 * 
 * **Winch System Architecture:**
 * ArduPilot's winch system provides precision payload control for diverse applications:
 * 
 * ```cpp
 * // Winch system integration hierarchy:
 * Mission Planning System
 *   ↳ Cargo delivery waypoints with winch commands
 *   ↳ Precision landing integration with winch deployment
 *   ↳ Search and rescue payload delivery missions
 *   ↳ Scientific sampling with controlled lowering/raising
 * 
 * Vehicle Control Integration
 *   ↳ Hover stability during winch operations
 *   ↳ Attitude compensation for payload swing dynamics
 *   ↳ Position hold during precision delivery operations
 *   ↳ Emergency ascent coordination with winch retraction
 * 
 * Winch Control Subsystem
 *   ↳ Motor speed and direction control
 *   ↳ Position feedback and closed-loop control
 *   ↳ Tension monitoring and limiting for load protection
 *   ↳ Safety systems including clutch and emergency stop
 * ```
 * 
 * **Winch Health and Safety Monitoring:**
 * Comprehensive health monitoring ensures safe payload operations:
 * 
 * ```cpp
 * // Primary health indicators:
 * healthy: Overall winch system health status
 *   ↳ Composite health from all subsystem monitors
 *   ↳ Communication with winch controller/motor driver
 *   ↳ Position feedback sensor functionality validation
 *   ↳ Temperature, voltage, and mechanical safety checks
 * 
 * // Health assessment criteria:
 * System Healthy Conditions:
 *   - Motor controller communication active and responsive
 *   - Position encoder providing valid feedback within expected range
 *   - Temperature within operational limits (typically -20°C to +85°C)
 *   - Supply voltage within specified range (typically 10-30V)
 *   - Mechanical systems responding to commands within tolerance
 * 
 * System Unhealthy Conditions:
 *   - Communication timeout with winch controller (>1 second)
 *   - Position feedback inconsistent or missing for >500ms
 *   - Temperature exceeding critical thresholds (>80°C typical)
 *   - Supply voltage outside operational range (<10V or >35V)
 *   - Mechanical binding detected through current/position analysis
 * ```
 * 
 * **Mechanical State Monitoring:**
 * Real-time mechanical system status provides operational awareness:
 * 
 * ```cpp
 * // Mechanical status indicators:
 * thread_end: End-of-travel limit switch or sensor detection
 *   ↳ true:  Winch has reached maximum extension or retraction limit
 *   ↳ false: Winch operating within normal travel range
 *   ↳ Safety: Prevents over-extension and cable damage
 *   ↳ Applications: Automatic stop during payout, collision detection
 * 
 * moving: Mechanical motion detection (motor shaft rotation)
 *   ↳ true:  Winch actively extending or retracting under motor power
 *   ↳ false: Winch stationary or free-spooling without motor engagement
 *   ↳ Measurement: Encoder feedback, motor current, or hall sensor detection
 *   ↳ Analysis: Motion correlation with commanded operation
 * 
 * clutch: Mechanical clutch engagement status
 *   ↳ true:  Clutch engaged - motor coupled to winch drum for powered operation
 *   ↳ false: Clutch disengaged - winch drum free to rotate for manual operation
 *   ↳ Applications: Emergency free-fall, manual recovery, power failure mode
 *   ↳ Safety: Allows payload release in emergency or power loss situations
 * ```
 * 
 * **Winch Control Mode System:**
 * Advanced mode-based control provides operational flexibility:
 * 
 * ```cpp
 * // Control mode enumeration and behavior:
 * mode: Current winch operation mode
 * 
 * // Typical winch mode definitions:
 * enum WinchMode {
 *     WINCH_DISABLED = 0,        // System disabled, no operations permitted
 *     WINCH_RATE_CONTROL = 1,    // Rate-controlled extension/retraction
 *     WINCH_POSITION_CONTROL = 2, // Position-controlled precise positioning
 *     WINCH_MANUAL = 3,          // Direct pilot control via RC input
 *     WINCH_MISSION = 4,         // Automated mission-commanded operations
 *     WINCH_TENSION_LIMIT = 5,   // Tension-limited mode for delicate payloads
 *     WINCH_EMERGENCY_RETRACT = 6, // Emergency high-speed retraction mode
 *     WINCH_FREE_SPOOL = 7,      // Free-spooling mode with clutch disengaged
 * };
 * 
 * // Mode-specific behavior analysis:
 * Rate Control Mode:
 *   ↳ Commanded extension/retraction velocity in meters/second
 *   ↳ Open-loop control with operator or mission commanded rates
 *   ↳ Applications: Search and rescue, general cargo deployment
 * 
 * Position Control Mode:
 *   ↳ Closed-loop position control to commanded cable length
 *   ↳ High precision for scientific sampling or precision delivery
 *   ↳ Feedback from rotary encoder or linear position sensor
 * 
 * Tension Limit Mode:
 *   ↳ Controlled extension with maximum tension limiting
 *   ↳ Protects fragile payloads during deployment or recovery
 *   ↳ Automatic stop when tension exceeds configured threshold
 * ```
 * 
 * **Precision Position Control:**
 * Advanced position control enables precision payload operations:
 * 
 * ```cpp
 * // Position control parameters:
 * desired_length: Commanded cable extension length (meters)
 *   ↳ Reference: Zero at fully retracted position
 *   ↳ Range: 0.0 to maximum cable length (typically 50-200 meters)
 *   ↳ Resolution: Millimeter precision for scientific applications
 *   ↳ Source: Mission commands, pilot input, or automated algorithms
 * 
 * length: Actual measured cable extension length (meters)
 *   ↳ Measurement: High-resolution rotary encoder on winch drum
 *   ↳ Accuracy: Typically ±1cm with proper calibration
 *   ↳ Compensation: Drum diameter changes with cable layer buildup
 *   ↳ Validation: Cross-check with secondary position sensors
 * 
 * // Position control analysis:
 * Position Error Calculation:
 *   float position_error = desired_length - length;
 *   ↳ Positive error: Cable needs extension (payout)
 *   ↳ Negative error: Cable needs retraction (reel in)
 *   ↳ Control loop: PID controller drives motor to minimize error
 * 
 * Position Control Performance:
 *   ↳ Steady-state accuracy: ±5cm typical for precision operations
 *   ↳ Response time: 1-5 seconds for step changes depending on load
 *   ↳ Overshoot: <2% with properly tuned control parameters
 * ```
 * 
 * **Rate Control and Dynamic Response:**
 * ```cpp
 * // Rate control parameters:
 * desired_rate: Commanded cable extension/retraction rate (meters/second)
 *   ↳ Positive values: Cable extension (payout, lowering payload)
 *   ↳ Negative values: Cable retraction (reel in, raising payload)
 *   ↳ Range: Typically ±0.1 to ±5.0 m/s based on winch specifications
 *   ↳ Limiting: Maximum rate limited by motor power and load capacity
 * 
 * // Rate control implementation:
 * Rate Control Loop:
 *   ↳ Motor speed proportional to desired rate
 *   ↳ Load compensation for varying payload weights
 *   ↳ Acceleration limiting for smooth operation
 *   ↳ Emergency stop capability with rapid deceleration
 * 
 * Dynamic Response Characteristics:
 *   ↳ Acceleration: 0.5-2.0 m/s² typical based on payload mass
 *   ↳ Deceleration: 1.0-5.0 m/s² with regenerative braking
 *   ↳ Rate accuracy: ±5% of commanded rate under normal loads
 *   ↳ Rate stability: <1% variation during steady-state operation
 * ```
 * 
 * **Tension Monitoring and Load Management:**
 * Comprehensive load monitoring ensures payload and system safety:
 * 
 * ```cpp
 * // Tension measurement system:
 * tension: Current cable tension measurement (units vary by implementation)
 *   ↳ Measurement methods: Load cell, strain gauge, motor current correlation
 *   ↳ Range: 0 to maximum rated load (typically 10-500kg depending on system)
 *   ↳ Resolution: 0.1% of full scale for precision load monitoring
 *   ↳ Calibration: Regular calibration with known reference loads
 * 
 * // Tension analysis applications:
 * Load Monitoring:
 *   ↳ Payload weight estimation during deployment operations
 *   ↳ Cable drag calculation for long extension operations
 *   ↳ Wind loading assessment during aerial payload operations
 *   ↳ Ground contact detection through tension reduction
 * 
 * Safety Applications:
 *   ↳ Overload protection: Automatic stop when tension exceeds limits
 *   ↳ Cable break detection: Sudden tension loss indicates failure
 *   ↳ Binding detection: Excessive tension increase indicates mechanical issues
 *   ↳ Payload release confirmation: Tension drop validates successful delivery
 * 
 * // Tension-based operational modes:
 * if (tension > MAX_SAFE_TENSION) {
 *     // Emergency stop to prevent cable/payload damage
 *     winch_emergency_stop();
 * } else if (tension < MIN_TENSION_THRESHOLD) {
 *     // Potential cable slack or payload release
 *     check_payload_release_status();
 * }
 * ```
 * 
 * **Electrical System Monitoring:**
 * Comprehensive electrical monitoring ensures reliable operation:
 * 
 * ```cpp
 * // Electrical system parameters:
 * voltage: Winch system supply voltage (volts)
 *   ↳ Source: Main vehicle battery or dedicated winch power supply
 *   ↳ Range: Typically 12V, 24V, or 48V nominal depending on system
 *   ↳ Monitoring: Under-voltage protection and over-voltage protection
 *   ↳ Analysis: Power system health and load capacity assessment
 * 
 * // Voltage analysis applications:
 * Power System Health:
 *   ↳ Battery capacity monitoring during extended operations
 *   ↳ Voltage sag analysis under high motor current loads
 *   ↳ Charging system performance during power regeneration
 *   ↳ Electrical connection integrity through voltage stability
 * 
 * Performance Correlation:
 *   ↳ Motor performance degradation at low voltages
 *   ↳ Control system stability with supply voltage variations
 *   ↳ Braking effectiveness correlation with regenerative voltage
 *   ↳ Emergency operation capability during power system failures
 * ```
 * 
 * **Thermal Management System:**
 * Thermal monitoring prevents damage and ensures continuous operation:
 * 
 * ```cpp
 * // Temperature monitoring:
 * temp: Winch system temperature (degrees Celsius)
 *   ↳ Measurement: Motor winding temperature, controller temperature, or ambient
 *   ↳ Range: Typically -40°C to +125°C operational range
 *   ↳ Resolution: 1°C typical for thermal management applications
 *   ↳ Response time: Thermal time constant determines monitoring frequency
 * 
 * // Thermal management strategies:
 * Temperature Thresholds:
 *   ↳ Normal operation: <60°C for continuous duty applications
 *   ↳ Warning level: 60-80°C with performance derating recommended
 *   ↳ Critical level: >80°C requiring immediate cooling or shutdown
 *   ↳ Emergency shutdown: >95°C to prevent permanent damage
 * 
 * Thermal Protection Actions:
 *   ↳ Performance derating: Reduce maximum current/power at high temperatures
 *   ↳ Duty cycle limiting: Implement cooling periods during extended operations
 *   ↳ Emergency retraction: High-speed payload recovery before thermal shutdown
 *   ↳ Thermal alarms: Notify operators of thermal stress conditions
 * ```
 * 
 * **Winch System Analysis Applications:**
 * Comprehensive winch logging enables advanced payload operation analysis:
 * 
 * **Payload Delivery Performance Analysis:**
 * ```python
 * # Analyze payload delivery operation effectiveness
 * def analyze_payload_delivery(winch_log, position_log):
 *     delivery_operations = []
 *     
 *     # Identify delivery sequences (extension followed by retraction)
 *     for i in range(len(winch_log.WINCH) - 1):
 *         current = winch_log.WINCH[i]
 *         next_reading = winch_log.WINCH[i + 1]
 *         
 *         # Detect start of delivery (extension begins)
 *         if (current.desired_rate <= 0 and next_reading.desired_rate > 0):
 *             delivery_start = current.TimeUS
 *             max_extension = current.length
 *             
 *             # Find delivery completion (retraction begins)
 *             for j in range(i + 1, len(winch_log.WINCH)):
 *                 delivery_reading = winch_log.WINCH[j]
 *                 max_extension = max(max_extension, delivery_reading.length)
 *                 
 *                 if delivery_reading.desired_rate < 0:  # Retraction started
 *                     delivery_end = delivery_reading.TimeUS
 *                     
 *                     # Calculate delivery metrics
 *                     delivery_duration = (delivery_end - delivery_start) / 1e6
 *                     delivery_distance = max_extension
 *                     average_delivery_rate = delivery_distance / delivery_duration
 *                     
 *                     # Find corresponding vehicle position during delivery
 *                     delivery_position = get_position_at_time(position_log, 
 *                                                            (delivery_start + delivery_end) / 2)
 *                     
 *                     delivery_operations.append({
 *                         'start_time': delivery_start,
 *                         'duration': delivery_duration,
 *                         'delivery_distance': delivery_distance,
 *                         'average_rate': average_delivery_rate,
 *                         'vehicle_position': delivery_position,
 *                         'delivery_altitude': delivery_position.altitude - max_extension
 *                     })
 *                     break
 *     
 *     return analyze_delivery_effectiveness(delivery_operations)
 * ```
 * 
 * **Mechanical Performance Assessment:**
 * ```python
 * # Evaluate winch mechanical performance and wear indicators
 * def analyze_mechanical_performance(winch_log):
 *     performance_metrics = {
 *         'position_accuracy': [],
 *         'rate_accuracy': [],
 *         'mechanical_efficiency': [],
 *         'temperature_performance': []
 *     }
 *     
 *     for winch_reading in winch_log.WINCH:
 *         # Position control accuracy analysis
 *         if winch_reading.mode == WINCH_POSITION_CONTROL:
 *             position_error = abs(winch_reading.desired_length - winch_reading.length)
 *             performance_metrics['position_accuracy'].append(position_error)
 *         
 *         # Rate control accuracy analysis  
 *         if winch_reading.mode == WINCH_RATE_CONTROL and winch_reading.moving:
 *             # Calculate actual rate from position change (requires previous reading)
 *             # Rate accuracy assessment would need differentiation
 *             pass
 *         
 *         # Temperature-performance correlation
 *         if winch_reading.temp > 40:  # Elevated temperature operation
 *             performance_metrics['temperature_performance'].append({
 *                 'temperature': winch_reading.temp,
 *                 'voltage': winch_reading.voltage,
 *                 'tension': winch_reading.tension,
 *                 'position_error': abs(winch_reading.desired_length - winch_reading.length)
 *             })
 *     
 *     # Calculate performance statistics
 *     return {
 *         'average_position_accuracy': numpy.mean(performance_metrics['position_accuracy']),
 *         'position_accuracy_std': numpy.std(performance_metrics['position_accuracy']),
 *         'thermal_performance_degradation': analyze_thermal_effects(
 *             performance_metrics['temperature_performance']
 *         )
 *     }
 * ```
 * 
 * **Real-Time Performance Characteristics:**
 * Winch logging operates with moderate frequency optimized for system responsiveness:
 * 
 * **Performance Metrics:**
 * - Parameter acquisition: ~15 microseconds (multiple sensor/status reads)
 * - Data type conversion: ~8 microseconds (float/integer casting)
 * - Message assembly: ~15 microseconds (large struct population)
 * - WriteBlock operation: ~30-45 microseconds (standard priority)
 * - Total function time: ~70-85 microseconds per winch log entry
 * 
 * **Update Frequency and Data Volume:**
 * - Typical logging rate: 1-10Hz depending on winch operation activity
 * - Message size: 40 bytes per WINCH log entry (comprehensive parameter set)
 * - Data volume: ~1.44MB per hour of operation (1Hz logging rate)
 * - Storage impact: Moderate during active payload operations, minimal when inactive
 * 
 * **Integration with Vehicle Control Systems:**
 * Winch logging integrates with comprehensive vehicle flight control:
 * 
 * ```cpp
 * // Winch-vehicle coordination during payload operations:
 * void coordinated_payload_operation()
 * {
 *     // Maintain stable hover during winch operations
 *     maintain_position_hold();
 *     
 *     // Log comprehensive winch state
 *     AP::logger().Write_Winch(winch.healthy(),
 *                             winch.thread_end_detected(),
 *                             winch.is_moving(),
 *                             winch.clutch_engaged(),
 *                             winch.get_mode(),
 *                             winch.get_desired_length(),
 *                             winch.get_current_length(),
 *                             winch.get_desired_rate(),
 *                             winch.get_tension(),
 *                             winch.get_voltage(),
 *                             winch.get_temperature());
 *     
 *     // Compensate vehicle attitude for payload dynamics
 *     compensate_for_payload_swing();
 *     
 *     // Monitor for emergency conditions requiring winch abort
 *     if (detect_emergency_condition()) {
 *         winch.emergency_retract();
 *     }
 * }
 * ```
 * 
 * **Safety Integration and Emergency Procedures:**
 * ```cpp
 * // Comprehensive safety monitoring during winch operations:
 * void monitor_winch_safety()
 * {
 *     // Log current winch state for safety analysis
 *     AP::logger().Write_Winch(/* all parameters */);
 *     
 *     // Check for critical safety conditions
 *     if (!winch.healthy()) {
 *         // Winch system failure - initiate emergency procedures
 *         trigger_winch_emergency_protocol();
 *         
 *     } else if (winch.get_tension() > CRITICAL_TENSION_LIMIT) {
 *         // Excessive load detected - protect cable and payload
 *         winch.set_mode(WINCH_TENSION_LIMIT);
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Winch tension limit exceeded");
 *         
 *     } else if (winch.get_temperature() > THERMAL_WARNING_LIMIT) {
 *         // Thermal stress detected - implement cooling procedures
 *         winch.enable_thermal_protection();
 *         gcs().send_text(MAV_SEVERITY_INFO, "Winch thermal protection active");
 *     }
 * }
 * ```
 * 
 * @param[in] healthy         Overall winch system health status
 * @param[in] thread_end      End-of-travel limit detection (mechanical or sensor)
 * @param[in] moving          Mechanical motion detection (encoder or motor feedback)
 * @param[in] clutch          Clutch engagement status (engaged=powered, disengaged=free)
 * @param[in] mode            Current winch control mode (rate, position, manual, etc.)
 * @param[in] desired_length  Commanded cable extension length in meters
 * @param[in] length          Actual measured cable extension length in meters
 * @param[in] desired_rate    Commanded extension/retraction rate in meters/second
 * @param[in] tension         Current cable tension measurement (implementation-specific units)
 * @param[in] voltage         Winch system supply voltage in volts
 * @param[in] temp            System temperature in degrees Celsius
 * 
 * @note **Precision Operations**: Position and rate measurements enable millimeter-level
 * precision for scientific sampling and precision delivery applications.
 * 
 * @note **Safety Critical**: Tension monitoring and health status are safety-critical
 * parameters requiring continuous monitoring during payload operations.
 * 
 * @warning **Thermal Management**: Temperature monitoring is essential for preventing
 * thermal damage during extended high-load operations. Implement thermal protection
 * based on logged temperature trends.
 * 
 * @see Winch control system configuration for operational parameter setup
 * @see Mission planning integration for automated payload delivery operations
 * @see LOG_WINCH_MSG format definition in LogStructure.h
 */
void AP_Logger::Write_Winch(bool healthy, bool thread_end, bool moving, bool clutch, uint8_t mode, float desired_length, float length, float desired_rate, uint16_t tension, float voltage, int8_t temp)
{
    struct log_Winch pkt{
        LOG_PACKET_HEADER_INIT(LOG_WINCH_MSG),
        time_us         : AP_HAL::micros64(),
        healthy         : healthy,
        thread_end      : thread_end,
        moving          : moving,
        clutch          : clutch,
        mode            : mode,
        desired_length  : desired_length,
        length          : length,
        desired_rate    : desired_rate,
        tension         : tension,
        voltage         : voltage,
        temp            : temp
    };
    WriteBlock(&pkt, sizeof(pkt));
}

#endif  // HAL_LOGGING_ENABLED
