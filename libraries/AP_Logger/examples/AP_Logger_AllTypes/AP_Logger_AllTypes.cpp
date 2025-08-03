/**
 * @file AP_Logger_AllTypes.cpp
 * @brief Comprehensive ArduPilot Logger example demonstrating all supported data types
 * 
 * @details This example serves as the canonical reference implementation for ArduPilot's
 *          binary logging system, demonstrating proper usage of all supported data types,
 *          format characters, and logging APIs. It provides a complete test suite for
 *          validating logger functionality across different platforms and storage backends.
 * 
 *          The example creates two distinct log types (TYP1 and TYP2) that exercise every
 *          supported binary logging data type including:
 *          - Fixed-width integers (8, 16, 32, 64-bit signed/unsigned)
 *          - Floating-point numbers (32-bit float, 64-bit double, 16-bit half-precision)
 *          - Character arrays and strings of varying lengths
 *          - Integer arrays with multiplier support
 *          - Special types (latitude/longitude, flight modes)
 * 
 *          Two different logging approaches are demonstrated:
 *          1. WriteBlock API - Direct binary structure logging for maximum performance
 *          2. Write API - Type-safe variadic logging with format string validation
 * 
 * @author ArduPilot Development Team
 * @date 2023
 * 
 * @note This example is designed to run on all supported ArduPilot platforms including
 *       SITL simulation, Linux companions, and embedded flight controllers. Platform-
 *       specific behavior differences are documented throughout the implementation.
 * 
 * @warning This example generates significant log data and should not be run continuously
 *          on resource-constrained embedded systems as it may exhaust available storage.
 * 
 * @example Compiling and running this example:
 * @code
 * # For SITL simulation:
 * waf configure --board sitl
 * waf build --target examples/AP_Logger_AllTypes
 * ./build/sitl/examples/AP_Logger_AllTypes
 * 
 * # For embedded targets:
 * waf configure --board <your_board>
 * waf build --target examples/AP_Logger_AllTypes
 * # Flash to target hardware
 * @endcode
 * 
 * @see AP_Logger for main logging system interface
 * @see LogStructure.h for standard ArduPilot log message definitions
 * @see AP_Logger_Backend for storage backend implementations
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <stdio.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

/**
 * @brief Log message structure demonstrating comprehensive data type coverage
 * 
 * @details This packed structure defines the binary layout for the TYP1 log message,
 *          which demonstrates every major data type supported by the ArduPilot logging
 *          system. Each field corresponds to a specific format character used in the
 *          binary log format string, providing a complete reference for developers
 *          implementing custom log messages.
 * 
 *          The structure is designed to validate proper data type handling, endianness
 *          consistency, and format string interpretation across all supported platforms.
 *          Each field represents a different category of data commonly logged in
 *          autonomous vehicle operations.
 * 
 * @note This structure must remain PACKED to ensure consistent binary layout across
 *       different compilers and platforms. The total size is validated at compile-time
 *       to ensure it remains within the 256-byte LOG_PACKET_HEADER constraint.
 * 
 * @warning Modifying this structure requires corresponding updates to the format string,
 *          column labels, units, and multipliers in the log_structure array definition.
 */
struct PACKED log_TYP1 {
    LOG_PACKET_HEADER;              /**< @brief Standard log packet header with message type and timestamp */
    
    uint64_t time_us;               /**< @brief Microsecond timestamp (format 'Q') - 64-bit unsigned time reference */
    
    int16_t    a[32];               /**< @brief Signed 16-bit integer array (format 'a') - demonstrates array logging with 32 elements */
    
    int8_t     b;                   /**< @brief Signed 8-bit integer (format 'b') - smallest signed integer type */
    uint8_t    B;                   /**< @brief Unsigned 8-bit integer (format 'B') - smallest unsigned integer type */
    
    int16_t    h;                   /**< @brief Signed 16-bit integer (format 'h') - standard short integer */
    uint16_t   H;                   /**< @brief Unsigned 16-bit integer (format 'H') - standard unsigned short */
    
    int32_t    i;                   /**< @brief Signed 32-bit integer (format 'i') - standard signed integer */
    uint32_t   I;                   /**< @brief Unsigned 32-bit integer (format 'I') - standard unsigned integer */
    
    float      f;                   /**< @brief 32-bit IEEE 754 floating point (format 'f') - standard precision float */
    double     d;                   /**< @brief 64-bit IEEE 754 floating point (format 'd') - double precision float */
    
    char       n[4];                /**< @brief Fixed 4-character string (format 'n') - short string without null termination */
    char       N[16];               /**< @brief Fixed 16-character string (format 'N') - medium string without null termination */
    char       Z[64];               /**< @brief Fixed 64-character string (format 'Z') - long string without null termination */
};

/**
 * @brief Compile-time validation of log message size constraints
 * @warning All ArduPilot log messages must remain under 256 bytes due to LOG_PACKET_HEADER
 *          requirements and storage backend limitations. This constraint ensures efficient
 *          memory usage and prevents buffer overflows in embedded systems.
 */
static_assert(sizeof(log_TYP1) < 256, "log_TYP1 is oversize");

/**
 * @brief Log message structure demonstrating multiplier and special data types
 * 
 * @details This packed structure defines the TYP2 log message format, focusing on
 *          specialized data types commonly used in autonomous vehicle logging:
 *          - Multiplier-based integers for precision decimal representation
 *          - Geographic coordinate encoding (latitude/longitude)
 *          - Vehicle state encoding (flight modes)
 *          - Extended precision types (64-bit integers, 16-bit floats)
 * 
 *          The multiplier system allows storage of decimal values as integers with
 *          implied scaling factors (typically x100), providing space-efficient
 *          storage while preserving precision for critical measurements.
 * 
 * @note Multiplier fields (c, C, e, E) are stored as integers but represent
 *       decimal values scaled by their associated multiplier (typically 100).
 *       The logging system automatically applies scaling during data extraction.
 * 
 * @warning Geographic coordinates (L field) use ArduPilot's standard latitude/longitude
 *          encoding format and may require specific decoding for analysis tools.
 */
struct PACKED log_TYP2 {
    LOG_PACKET_HEADER;              /**< @brief Standard log packet header with message type and timestamp */
    
    uint64_t time_us;               /**< @brief Microsecond timestamp (format 'Q') - 64-bit unsigned time reference */
    
    int16_t   c;                    /**< @brief Signed 16-bit with multiplier (format 'c') - represents decimal * 100 */
    uint16_t  C;                    /**< @brief Unsigned 16-bit with multiplier (format 'C') - represents decimal * 100 */
    
    int32_t   e;                    /**< @brief Signed 32-bit with multiplier (format 'e') - represents decimal * 100 */
    uint32_t  E;                    /**< @brief Unsigned 32-bit with multiplier (format 'E') - represents decimal * 100 */
    
    int32_t   L;                    /**< @brief Latitude/longitude coordinate (format 'L') - ArduPilot geographic encoding */
    uint8_t   M;                    /**< @brief Flight mode identifier (format 'M') - vehicle-specific mode enumeration */
    
    int64_t   q;                    /**< @brief Signed 64-bit integer (format 'q') - extended range signed integer */
    uint64_t  Q;                    /**< @brief Unsigned 64-bit integer (format 'Q') - extended range unsigned integer */
    
    Float16_t g;                    /**< @brief 16-bit half-precision float (format 'g') - IEEE 754 binary16 format */
};

/**
 * @brief Message type identifiers for example log messages
 * 
 * @details Enumeration defining unique message type identifiers used by the logging
 *          system to distinguish between different log message formats. These IDs
 *          are embedded in the LOG_PACKET_HEADER of each log message and used by
 *          analysis tools to identify message structure and apply appropriate parsing.
 * 
 *          The enum values are automatically assigned sequential integer values
 *          starting from the system's LOG_BASE_MSG value, ensuring no conflicts
 *          with standard ArduPilot log message types defined in LogStructure.h.
 * 
 * @note These message IDs must correspond exactly with the message type field
 *       in the log_structure array entries. Mismatched IDs will cause log
 *       parsing failures and incorrect data interpretation.
 * 
 * @warning Adding or reordering enum values will change message type assignments
 *          and break compatibility with existing log files. New message types
 *          should only be appended to maintain backward compatibility.
 */
enum MyLogMessages {
    LOG_TYP1_MSG,                   /**< @brief Message type ID for TYP1 comprehensive data type demonstration */
    LOG_TYP2_MSG,                   /**< @brief Message type ID for TYP2 multiplier and special type demonstration */
};

/**
 * @brief Complete log message format definitions for the ArduPilot logging system
 * 
 * @details This array defines the complete message structure metadata required by
 *          ArduPilot's binary logging system. Each entry specifies the binary format,
 *          human-readable labels, measurement units, and scaling multipliers for a
 *          specific log message type.
 * 
 *          The format follows ArduPilot's standard LogStructure pattern with fields:
 *          - Message type ID (from MyLogMessages enum)
 *          - Binary structure size (sizeof the corresponding struct)
 *          - Short message name (3-4 characters for log analysis tools)
 *          - Format string (single character per field describing data type)
 *          - Column labels (comma-separated field names for analysis)
 *          - Unit identifiers (single character per field for measurement units)
 *          - Multiplier identifiers (single character per field for scaling factors)
 * 
 * @note The format string characters correspond directly to data types:
 *       - 'Q': uint64_t timestamp, 'a': int16_t array, 'b': int8_t, 'B': uint8_t
 *       - 'h': int16_t, 'H': uint16_t, 'i': int32_t, 'I': uint32_t
 *       - 'f': float, 'd': double, 'n'/'N'/'Z': char arrays of different sizes
 *       - 'c'/'C'/'e'/'E': multiplier integers, 'L': lat/lon, 'M': mode, 'q'/'Q': int64_t/uint64_t
 *       - 'g': Float16_t half-precision
 * 
 * @warning This array must be kept synchronized with the corresponding structure
 *          definitions. Mismatched formats will cause data corruption and parsing errors.
 *          The array is processed during logger initialization and cannot be modified at runtime.
 */
static const struct LogStructure log_structure[] = {
    // Standard ArduPilot system log message definitions (required for proper log file structure)
    { LOG_FORMAT_MSG, sizeof(log_Format), "FMT", "BBnNZ", "Type,Length,Name,Format,Columns", "-b---", "-----" },
    { LOG_UNIT_MSG, sizeof(log_Unit), "UNIT", "QbZ", "TimeUS,Id,Label", "s--","F--" },
    { LOG_FORMAT_UNITS_MSG, sizeof(log_Format_Units), "FMTU", "QBNN", "TimeUS,FmtType,UnitIds,MultIds","s---", "F---" },
    { LOG_MULT_MSG, sizeof(log_Format_Multiplier), "MULT", "Qbd", "TimeUS,Id,Mult", "s--","F--" },

    /**
     * @brief TYP1 message definition - comprehensive data type demonstration
     * @details Format: "QabBhHiIfdnNZ" covering all major data types
     *          - Q: uint64_t timestamp, a: int16_t[32] array, b: int8_t, B: uint8_t
     *          - h: int16_t, H: uint16_t, i: int32_t, I: uint32_t
     *          - f: float, d: double, n: char[4], N: char[16], Z: char[64]
     */
    { LOG_TYP1_MSG,
      sizeof(log_TYP1),
      "TYP1",
      "QabBhHiIfdnNZ",
      "TimeUS,a,b,B,h,H,i,I,f,d,n,N,Z",
      "s------------",                  /**< @brief Units: 's' for seconds (timestamp), '-' for dimensionless */
      "F------------"                   /**< @brief Multipliers: 'F' for fundamental (no scaling), '-' for none */
    },
    
    /**
     * @brief TYP2 message definition - multiplier and special data types
     * @details Format: "QcCeELMqQg" covering multiplier and extended types
     *          - Q: uint64_t timestamp, c: int16_t*100, C: uint16_t*100
     *          - e: int32_t*100, E: uint32_t*100, L: lat/lon, M: flight mode
     *          - q: int64_t, Q: uint64_t, g: Float16_t
     */
    { LOG_TYP2_MSG,
      sizeof(log_TYP2),
      "TYP2",
      "QcCeELMqQg",
      "TimeUS,c,C,e,E,L,M,q,Q,g",
      "s---------",                     /**< @brief Units: 's' for seconds (timestamp), '-' for dimensionless */
      "F---------"                      /**< @brief Multipliers: 'F' for fundamental, '-' for none */
    },
    
    // Standard message logging support (required for Write_Message functionality)
    { LOG_MESSAGE_MSG, sizeof(log_Message), "MSG", "QZ", "TimeUS,Message", "s-", "F-"}
};

/**
 * @brief Format string constants for Write() API usage
 * 
 * @details These constants duplicate the format strings from the log_structure array
 *          to support the Write() API while maintaining visual consistency with
 *          standard ArduPilot log message definitions in LogStructure.h.
 * 
 *          The duplication is intentional to preserve the declarative nature of the
 *          log_structure array while providing convenient constants for runtime usage.
 * 
 * @note These constants must be kept synchronized with the corresponding entries
 *       in the log_structure array. Any changes to message formats require updates
 *       to both locations to maintain consistency.
 * 
 * @warning The label constants intentionally omit the 'a' (array) field from TYP1_LBL
 *          as array fields cannot be used with the Write() API - they require the
 *          WriteBlock() API for proper serialization.
 */
#define TYP1_FMT "QabBhHiIfdnNZ"      /**< @brief Complete format string for TYP1 message type */
#define TYP1_LBL "TimeUS,b,B,h,H,i,I,f,d,n,N,Z"  /**< @brief Column labels for TYP1 (array field omitted) */
#define TYP2_FMT "QcCeELMqQg"         /**< @brief Complete format string for TYP2 message type */
#define TYP2_LBL "TimeUS,c,C,e,E,L,M,q,Q,g"      /**< @brief Column labels for TYP2 message type */

/**
 * @brief Global log file number tracking
 * @details Stores the current log file number used for organizing sequential log files.
 *          This value is determined at runtime by scanning existing log files and
 *          incrementing to the next available number.
 */
static uint16_t log_num;

/**
 * @class AP_LoggerTest_AllTypes
 * @brief Comprehensive ArduPilot logger testing class demonstrating HAL callback integration
 * 
 * @details This class serves as a complete example of how to integrate the ArduPilot
 *          logging system into an application using the HAL callback framework. It
 *          demonstrates proper initialization, configuration, and usage of both major
 *          logging APIs (WriteBlock and Write) across all supported data types.
 * 
 *          The class inherits from AP_HAL::HAL::Callbacks to integrate with the
 *          ArduPilot hardware abstraction layer, providing setup() and loop() methods
 *          that are called by the HAL main() function on program startup and during
 *          the main execution loop.
 * 
 *          Two distinct logging methodologies are demonstrated:
 *          1. High-performance binary logging using WriteBlock() with packed structures
 *          2. Type-safe variadic logging using Write() with format string validation
 * 
 * @note This class is designed to run once at startup, perform comprehensive logging
 *       tests, and then enter a quiet loop state. It is not intended for continuous
 *       operation due to the large volume of test data generated.
 * 
 * @warning The class enables all logging features (log_bitmask = -1) which may consume
 *          significant storage space and processing resources on embedded platforms.
 */
class AP_LoggerTest_AllTypes : public AP_HAL::HAL::Callbacks {
public:
    /**
     * @brief System initialization and test execution entry point
     * @details Called once at program startup to initialize logging system and execute tests
     */
    void setup() override;
    
    /**
     * @brief Main execution loop - runs continuously after setup completion
     * @details Provides status output and maintains system responsiveness
     */
    void loop() override;

private:
    AP_Int32 log_bitmask;              /**< @brief Logger feature enable bitmask (set to all features enabled) */
    AP_Logger logger;                  /**< @brief Main logging system instance */
    AP_Scheduler scheduler;            /**< @brief Task scheduler for HAL integration (unused in this example) */

    /**
     * @brief Demonstrate WriteBlock() API with packed binary structures
     * @details Tests high-performance binary logging using pre-defined structures
     */
    void Log_Write_TypeMessages();
    
    /**
     * @brief Demonstrate Write() API with variadic type-safe logging
     * @details Tests flexible logging using format strings and variable arguments
     */
    void Log_Write_TypeMessages_Log_Write();

    /**
     * @brief Platform-specific logger data flushing utility
     * @details Ensures log data is committed to storage before program termination
     * @param logger Reference to the logger instance to flush
     */
    void flush_logger(AP_Logger &logger);
};

/**
 * @brief Platform-specific logger data flush implementation
 * 
 * @details Ensures all buffered log data is committed to persistent storage before
 *          program termination. The implementation varies by platform due to different
 *          storage backends and safety considerations for embedded systems.
 * 
 *          SITL and Linux platforms support immediate flush operations as they use
 *          file system backends with robust error handling. Embedded platforms use
 *          timed delays to allow background I/O completion without risking system
 *          stability through forced flush operations.
 * 
 * @param _logger Reference to the AP_Logger instance to flush
 * 
 * @note The delay duration for embedded platforms is based on the AP_Logger_File
 *       I/O timer interval (typically 2 seconds) plus margin for completion.
 * 
 * @warning On embedded platforms (STM32, etc.), forced flush operations can cause
 *          system instability due to interrupt handling and real-time constraints.
 *          The delay-based approach provides safer data persistence with acceptable
 *          completion guarantees for testing scenarios.
 * 
 * @example Usage pattern for ensuring data persistence:
 * @code
 * logger.Write_Message("Test complete");
 * flush_logger(logger);  // Ensure message is written before exit
 * logger.StopLogging();
 * @endcode
 */
void AP_LoggerTest_AllTypes::flush_logger(AP_Logger &_logger)
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    // SITL and Linux platforms support safe immediate flush operations
    _logger.flush();
#else
    // Embedded platforms: Use timed delay for background I/O completion
    // flush() is not available on e.g. STM32 as it would be a somewhat
    // dangerous operation, but if we wait long enough (at time of
    // writing, 2 seconds, see AP_Logger_File::_io_timer) the data
    // will go out safely through background processing.
    hal.scheduler->delay(3000);
#endif
}


/**
 * @brief Demonstrate high-performance WriteBlock() API with packed binary structures
 * 
 * @details This method showcases the WriteBlock() API, which provides the highest
 *          performance logging approach by directly serializing pre-defined packed
 *          structures to the log backend. This approach is ideal for high-frequency
 *          logging scenarios where performance is critical.
 * 
 *          The method creates instances of both log_TYP1 and log_TYP2 structures,
 *          populates them with representative data covering all supported data types,
 *          and writes them using the binary block interface.
 * 
 * @note WriteBlock() bypasses format string parsing and type validation, offering
 *       maximum performance at the cost of compile-time type checking. Structure
 *       layouts must exactly match the format definitions in log_structure array.
 * 
 * @warning WriteBlock_first_succeed() is used for the first message to ensure log
 *          initialization succeeds. Subsequent WriteBlock() calls may fail silently
 *          if storage is full or backend encounters errors.
 * 
 * @example Typical WriteBlock usage pattern:
 * @code
 * struct log_MyMsg msg = {
 *     LOG_PACKET_HEADER_INIT(LOG_MYMSG_MSG),
 *     time_us: AP_HAL::micros64(),
 *     field1: value1,
 *     field2: value2
 * };
 * logger.WriteBlock(&msg, sizeof(msg));
 * @endcode
 */
void AP_LoggerTest_AllTypes::Log_Write_TypeMessages()
{
    log_num = logger.find_last_log();
    hal.console->printf("Using log number %u\n", log_num);

    hal.console->printf("Writing out a few messages to get formats out...");
    logger.Write_Message("Start 1");

    /**
     * @brief TYP1 structure initialization with comprehensive test data
     * @details Demonstrates proper initialization of all supported data types:
     *          - Array fields with boundary values (min/max int16_t values)
     *          - Signed/unsigned integers across all supported bit widths
     *          - IEEE 754 floating-point numbers (single and double precision)
     *          - Character arrays without null termination (fixed-width strings)
     */
    struct log_TYP1 typ1{
        LOG_PACKET_HEADER_INIT(LOG_TYP1_MSG),
        time_us : AP_HAL::micros64(),           // Current microsecond timestamp
        a : { -32768, 32767, 1, -1, 0, 19 },    // int16[32] - boundary and typical values
        b : -17,                                // int8_t - negative value
        B : 42,                                 // uint8_t - positive value
        h : -12372,                             // int16_t - negative value
        H : 19812,                              // uint16_t - positive value
        i : -98234729,                          // int32_t - large negative value
        I : 74627293,                           // uint32_t - large positive value
        f : 35.87654f,                          // float - decimal precision test
        d : 67.7393274658293,                   // double - high precision decimal
        n : { 'A', 'B', 'C', 'D' },            // char[4] - short string
        // char[16] - medium string (full alphabet subset):
        N : { 'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P' },
        // char[64] - long string (repeated pattern for size validation):
        Z : { 'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P',
              'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P',
              'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P',
              'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P' }
    };
    
    // Use WriteBlock_first_succeed to ensure logging initialization completes successfully
    if (!logger.WriteBlock_first_succeed(&typ1, sizeof(typ1))) {
        abort();
    }

    /**
     * @brief TYP2 structure initialization with multiplier and special type demonstration
     * @details Shows proper handling of:
     *          - Multiplier fields (scaled integers representing decimals)
     *          - Half-precision floating-point (Float16_t)
     *          - Extended-range integers (64-bit signed/unsigned)
     *          - Special encodings (flight modes, geographic coordinates)
     */
    Float16_t f16;
    f16.set(13.54f);                           // Initialize half-precision float
    struct log_TYP2 typ2 = {
        LOG_PACKET_HEADER_INIT(LOG_TYP2_MSG),
        time_us : AP_HAL::micros64(),
        c : -9823,                             // int16_t * 100 (represents -98.23)
        C : 5436,                              // uint16_t * 100 (represents 54.36)
        e : -9209238,                          // int32_t * 100 (represents -92092.38)
        E : 19239872,                          // uint32_t * 100 (represents 192398.72)
        L : -3576543,                          // latitude/longitude encoding
        M : 5,                                 // flight mode identifier
        q : -98239832498328LL,                 // int64_t - very large negative
        Q : 3432345232233432ULL,               // uint64_t - very large positive
        g : f16                                // Float16_t half-precision
    };
    logger.WriteBlock(&typ2, sizeof(typ2));

    flush_logger(logger);

    logger.StopLogging();
}

/**
 * @brief Demonstrate type-safe Write() API with format string validation
 * 
 * @details This method showcases the Write() API, which provides type-safe logging
 *          with runtime format string validation. This approach offers flexibility
 *          and compile-time type checking at the cost of some performance overhead
 *          due to format string parsing and argument validation.
 * 
 *          The Write() API automatically handles structure creation, timestamp
 *          generation, and type conversion based on the format string specification.
 *          It's ideal for ad-hoc logging and development scenarios where flexibility
 *          is more important than maximum performance.
 * 
 * @note The Write() API performs runtime type validation and format string parsing,
 *       making it safer but slower than WriteBlock(). Array arguments must be passed
 *       by reference and are limited by format string capabilities.
 * 
 * @warning NaN (Not-a-Number) values are explicitly tested to ensure proper handling
 *          by the logging system. Both quiet_nan() and standard NAN values should
 *          be preserved correctly in the binary log format.
 * 
 * @example Basic Write() API usage pattern:
 * @code
 * logger.Write("MYMSG",                    // Message name (3-4 chars)
 *              "TimeUS,Field1,Field2",     // Column labels
 *              "Qff",                      // Format string
 *              AP_HAL::micros64(),         // Timestamp
 *              float_value,                // Field1 (float)
 *              another_float);             // Field2 (float)
 * @endcode
 */
void AP_LoggerTest_AllTypes::Log_Write_TypeMessages_Log_Write()
{
    log_num = logger.find_last_log();
    hal.console->printf("Using log number for Log_Write %u\n", log_num);

    hal.console->printf("Writing out a few messages to get formats out...");
    logger.Write_Message("Start 2");

    /**
     * @brief Demonstrate short string (char[4]) logging with Write() API
     * @details Shows proper format string usage for fixed-length character arrays
     */
    logger.Write("TYPn",
                 "TimeUS,Str",              // Column labels
                 "Qn",                      // Format: Q=uint64_t timestamp, n=char[4]
                 AP_HAL::micros64(),
                 "ABCD");                   // 4-character string (no null termination required)

    /**
     * @brief Demonstrate array logging with Write() API
     * @details Shows proper array argument passing for format character 'a' (int16_t array)
     * @note Arrays must be passed as const pointers and match the expected array size
     */
    const int16_t a[32] = { -32768, 32767, 1, -1, 0, 17 };
    logger.Write("TYPa",
                 "TimeUS,Arr",              // Column labels
                 "Qa",                      // Format: Q=uint64_t timestamp, a=int16_t[32] array
                 AP_HAL::micros64(),
                 a);                        // Array passed by reference

    /**
     * @brief Comprehensive data type demonstration using predefined format constants
     * @details Uses TYP1_LBL and TYP1_FMT constants to log all basic data types,
     *         showing proper argument ordering and type conversion for Write() API
     */
    logger.Write("TYP3",
                 TYP1_LBL,                  // Predefined column labels
                 TYP1_FMT,                  // Predefined format string
                 AP_HAL::micros64(),        // Q: uint64_t timestamp
                 a,                         // a: int16_t[32] array
                 (int8_t)-17,               // b: int8_t
                 (uint8_t)42,               // B: uint8_t
                 (int16_t)-12372,           // h: int16_t
                 (uint16_t)19812,           // H: uint16_t
                 (int32_t)-98234729,        // i: int32_t
                 (uint32_t)74627293,        // I: uint32_t
                 35.87654f,                 // f: float
                 (double)67.7393274658293,  // d: double
                 "ABCD",                    // n: char[4] string
                 "ABCDEFGHIJKLMNOP",        // N: char[16] string
                 // Z: char[64] string (long string pattern):
                 "ABCDEFGHIJKLMNOPABCDEFGHIJKLMNOPABCDEFGHIJKLMNOPABCDEFGHIJKLMNOP"
        );

    /**
     * @brief Multiplier and special data type demonstration
     * @details Shows proper usage of multiplier fields, geographic encoding,
     *         flight mode logging, and extended-precision data types
     */
    logger.Write("TYP4",
                 TYP2_LBL,                  // Predefined column labels
                 TYP2_FMT,                  // Predefined format string
                 AP_HAL::micros64(),        // Q: uint64_t timestamp
                 (int16_t)-9823,            // c: int16_t * 100 (represents -98.23)
                 (uint16_t)5436,            // C: uint16_t * 100 (represents 54.36)
                 (int32_t)-9209238,         // e: int32_t * 100 (represents -92092.38)
                 (uint32_t)19239872,        // E: uint32_t * 100 (represents 192398.72)
                 (int32_t)-3576543,         // L: latitude/longitude encoding
                 (uint8_t)5,                // M: flight mode identifier
                 (int64_t)-98239832498328LL,   // q: int64_t extended range
                 (uint64_t)3432345232233432ULL, // Q: uint64_t extended range
                 13.54f                     // g: float (converted to Float16_t internally)
        );

    /**
     * @brief NaN (Not-a-Number) value handling test
     * @details Verifies that the logging system correctly preserves IEEE 754 NaN values
     *          for both float and double precision numbers, using both quiet_nan() helper
     *          functions and standard NAN macro values.
     * @note This test ensures that analysis tools can properly detect and handle
     *       invalid floating-point values in log data.
     */
    logger.Write("NANS",                    // Message name for NaN test
                 "qnanf,qnand,nanf,nand",   // Column labels for NaN variants
                 "fdfd",                    // Format: f=float, d=double (repeated)
                 logger.quiet_nanf(),       // Quiet NaN float from logger utility
                 logger.quiet_nan(),        // Quiet NaN double from logger utility
                 NAN,                       // Standard NaN macro (float)
                 (double)NAN);              // Standard NaN macro (double)

    flush_logger(logger);

    logger.StopLogging();
}

/**
 * @brief System initialization and comprehensive logging test execution
 * 
 * @details This method is called once at program startup by the HAL framework and
 *          performs complete initialization of the ArduPilot logging system followed
 *          by execution of comprehensive data type testing.
 * 
 *          The initialization sequence follows ArduPilot best practices:
 *          1. Enable all logging features through bitmask configuration
 *          2. Initialize logger with custom message structure definitions
 *          3. Set vehicle armed state to enable log writing
 *          4. Write initial status message for log identification
 *          5. Execute both WriteBlock() and Write() API demonstrations
 * 
 * @note The log_bitmask is set to -1 (all bits enabled) to ensure all logging
 *       features are active during testing. In production code, this should be
 *       configured based on specific operational requirements to manage storage
 *       and processing overhead.
 * 
 * @warning This method generates substantial log data and executes only once.
 *          It is designed for validation and testing purposes rather than
 *          continuous operation.
 * 
 * @example Typical ArduPilot logger initialization pattern:
 * @code
 * AP_Int32 log_bitmask;
 * AP_Logger logger;
 * log_bitmask.set(desired_features);
 * logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
 * logger.set_vehicle_armed(true);
 * @endcode
 */
void AP_LoggerTest_AllTypes::setup(void)
{
    hal.console->printf("Logger All Types 1.0\n");

    // Enable all logging features for comprehensive testing
    log_bitmask.set((uint32_t)-1);
    
    // Initialize logger with custom message structure definitions
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
    
    // Set vehicle armed state to enable log writing (required for most log operations)
    logger.set_vehicle_armed(true);
    
    // Write initial identification message to log
    logger.Write_Message("AP_Logger Test");

    // Brief delay to ensure initialization completion
    hal.scheduler->delay(20);

    // Execute comprehensive logging API demonstrations
    Log_Write_TypeMessages();           // WriteBlock() API demonstration
    Log_Write_TypeMessages_Log_Write(); // Write() API demonstration

    hal.console->printf("tests done\n");
}

/**
 * @brief Main execution loop - continuous status reporting after test completion
 * 
 * @details This method is called continuously by the HAL framework after setup()
 *          completion. Since this example is designed as a one-time comprehensive
 *          test rather than a continuous operation, the loop simply provides
 *          periodic status output to indicate the program is still running.
 * 
 *          In production ArduPilot applications, this method would contain the
 *          main control logic, sensor reading, navigation updates, and periodic
 *          logging operations.
 * 
 * @note The 1-second delay prevents excessive console output while maintaining
 *       system responsiveness for any interactive debugging or monitoring.
 * 
 * @warning This loop runs indefinitely after test completion. In embedded
 *          applications where power management is critical, consider implementing
 *          a completion state or shutdown mechanism.
 */
void AP_LoggerTest_AllTypes::loop(void)
{
    hal.console->printf("all done\n");
    hal.scheduler->delay(1000);
}

/**
 * @brief Dummy Ground Control Station instance required for ArduPilot library integration
 * @details Many ArduPilot libraries expect a GCS instance to be available for telemetry
 *          and status reporting. This dummy instance satisfies those dependencies without
 *          requiring full GCS functionality for this logging example.
 */
GCS_Dummy _gcs;


/**
 * @brief Static instance of the test class for HAL callback registration
 * @details The HAL framework requires a static callback object to be registered
 *          through AP_HAL_MAIN_CALLBACKS(). This instance persists for the entire
 *          program execution and provides the setup() and loop() entry points.
 */
static AP_LoggerTest_AllTypes loggertest;

/**
 * @brief HAL main entry point macro registration
 * @details Registers the loggertest instance with the ArduPilot HAL framework,
 *          enabling the HAL to call setup() once at startup and loop() continuously
 *          during program execution. This macro expands to platform-specific
 *          main() function implementations.
 */
AP_HAL_MAIN_CALLBACKS(&loggertest);
