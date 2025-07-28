/**
 * @file LogStructure.h
 * @brief ArduPilot data logging message format definitions and binary log structure system
 * 
 * @details This header defines the comprehensive logging infrastructure for ArduPilot's
 * binary data logging system. It establishes format specifications, data type encodings,
 * units, multipliers, and message structures that enable high-rate flight data recording
 * and analysis across all vehicle types and subsystems.
 * 
 * @section overview System Overview
 * 
 * The ArduPilot logging system uses a structured binary format optimized for:
 * - High-frequency data recording (up to 8kHz for critical flight data)
 * - Minimal storage overhead through packed binary structures
 * - Cross-platform compatibility and standardized parsing
 * - Forward/backward compatibility through versioned message formats
 * - Ground control station integration for real-time analysis
 * 
 * @section architecture Architecture Components
 * 
 * The logging system consists of several interconnected components:
 * 
 * 1. **Format System**: Character-based encoding for C++ data types
 * 2. **Unit System**: SI-based unit definitions with symbolic references
 * 3. **Multiplier System**: Decimal scaling factors for numeric precision
 * 4. **Message Structures**: Packed binary message definitions
 * 5. **Registration System**: Runtime format discovery and validation
 * 
 * @section integration Subsystem Integration
 * 
 * This header automatically includes LogStructure headers from all major subsystems:
 * - Navigation (EKF2/3, GPS, AHRS)
 * - Sensors (IMU, Barometer, Compass, Camera)
 * - Control Systems (Motors, Landing, Attitude Control) 
 * - Communication (CAN, MAVLink, Telemetry)
 * - Safety Systems (Fence, Proximity, Avoidance)
 * 
 * Each subsystem defines its own message formats following the common structure
 * defined in this header, ensuring consistent logging across all vehicle types.
 * 
 * @section compatibility Format Evolution and Compatibility
 * 
 * @warning **CRITICAL SAFETY NOTICE**: Any changes to existing message formats
 * must maintain backward compatibility to prevent breaking log analysis tools
 * and ground control stations. New fields should only be added at the end of
 * existing structures, and field types/sizes must never be changed.
 * 
 * Format versioning is managed through:
 * - Message ID stability (IDs must never be reassigned)
 * - Additive-only field changes (append new fields only)
 * - Length validation in parsing tools
 * - Format message (FMT) metadata for runtime discovery
 * 
 * @section performance Performance Considerations
 * 
 * The logging system is optimized for real-time embedded systems:
 * - Packed structures minimize memory usage and storage overhead
 * - Fixed-size messages enable O(1) parsing and indexing
 * - Type-safe format strings prevent runtime encoding errors
 * - Compile-time validation of message structure consistency
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @copyright GNU General Public License v3.0
 * 
 * @see AP_Logger for the complete logging system implementation
 * @see README.md for detailed usage guidelines and format specifications
 */

#pragma once

#include <AP_Common/AP_Common.h>

/**
 * @warning When adding new format types, units, or multipliers, ensure you update
 * the corresponding documentation in README.md and validate compatibility with
 * existing log analysis tools (Mission Planner, MAVExplorer, UAV Log Viewer).
 */

/**
 * @section format_encoding Binary Log Message Format Character Encoding
 * 
 * @brief Character-based encoding system for C++ data types in binary log messages
 * 
 * @details The format string characters define the exact binary layout and C++ data
 * types used for each field in log messages. This encoding system enables:
 * - Cross-platform compatibility through standardized type sizes
 * - Efficient binary packing with minimal storage overhead  
 * - Type-safe parsing in ground control stations and analysis tools
 * - Automatic endianness handling across different architectures
 * 
 * @warning **FORMAT COMPATIBILITY CRITICAL**: Never modify existing format character
 * meanings as this will break compatibility with all existing log files and analysis
 * tools. Only add new format characters if absolutely necessary.
 * 
 * @section format_chars Format Character Specifications
 * 
 * Each format character maps to a specific C++ data type and storage size:
 * 
 * **Basic Integer Types:**
 * - @c 'b' : @c int8_t (1 byte signed integer, range: -128 to 127)
 * - @c 'B' : @c uint8_t (1 byte unsigned integer, range: 0 to 255)
 * - @c 'h' : @c int16_t (2 byte signed integer, range: -32,768 to 32,767)
 * - @c 'H' : @c uint16_t (2 byte unsigned integer, range: 0 to 65,535)
 * - @c 'i' : @c int32_t (4 byte signed integer, range: -2.1B to 2.1B)
 * - @c 'I' : @c uint32_t (4 byte unsigned integer, range: 0 to 4.3B)
 * - @c 'q' : @c int64_t (8 byte signed integer, 64-bit range)
 * - @c 'Q' : @c uint64_t (8 byte unsigned integer, 64-bit range, commonly used for timestamps)
 * 
 * **Floating Point Types:**
 * - @c 'f' : @c float (4 byte IEEE 754 single precision, ~7 decimal digits precision)
 * - @c 'd' : @c double (8 byte IEEE 754 double precision, ~15 decimal digits precision)
 * 
 * **String Types:**
 * - @c 'n' : @c char[4] (4 byte fixed-length string, null-terminated)
 * - @c 'N' : @c char[16] (16 byte fixed-length string, null-terminated)  
 * - @c 'Z' : @c char[64] (64 byte fixed-length string, null-terminated)
 * 
 * **Scaled Integer Types (with implicit multipliers):**
 * - @c 'c' : @c int16_t * 100 (centidegrees: multiply by 100 for degrees)
 * - @c 'C' : @c uint16_t * 100 (unsigned centidegrees: multiply by 100)
 * - @c 'e' : @c int32_t * 100 (large scaled integers: multiply by 100)
 * - @c 'E' : @c uint32_t * 100 (large unsigned scaled integers: multiply by 100)
 * 
 * **Specialized Types:**
 * - @c 'L' : @c int32_t latitude/longitude (GPS coordinates in 1e-7 degrees)
 * - @c 'M' : @c uint8_t flight mode (vehicle-specific mode number encoding)
 * - @c 'a' : @c int16_t[32] (32-element array of 16-bit signed integers)
 * 
 * @section type_safety Type Safety and Validation
 * 
 * The format system provides compile-time and runtime validation:
 * - Format string length must match the number of fields in the structure
 * - Each format character must correspond to the correct C++ field type
 * - Message length validation ensures proper parsing boundaries
 * - Ground stations verify format consistency before parsing log data
 * 
 * @section parsing_guidelines Parsing Implementation Guidelines
 * 
 * When implementing log parsers, ensure:
 * 1. Respect byte alignment and structure packing (use PACKED attribute)
 * 2. Handle endianness conversion for cross-platform compatibility
 * 3. Validate message length against format string expectations
 * 4. Apply multipliers from the multiplier system, not format characters
 * 5. Check for format version compatibility before parsing
 * 
 * @note The 'c', 'C', 'e', 'E' format characters include implicit scaling factors
 * for backward compatibility, but the actual multiplier values should be obtained
 * from the log_Multipliers system for accurate unit conversion.
 */

/**
 * @struct UnitStructure
 * @brief Unit mapping structure for log message field unit identification
 * 
 * @details Maps single character identifiers to SI unit strings for log message fields.
 * This structure enables ground control stations and analysis tools to correctly
 * interpret and display numeric values with appropriate units.
 * 
 * @field ID Single character identifier used in FMTU messages and unit strings
 * @field unit String representation of the unit (preferably SI base units)
 * 
 * @note Units should be SI base units where possible. Non-SI units are used only
 * when they provide significantly better user understanding (e.g., degrees vs radians).
 */
struct UnitStructure {
    const char ID;          ///< Single character unit identifier (referenced in log format strings)
    const char *unit;       ///< Human-readable unit string (e.g., "m/s", "deg", "A")
};

/**
 * @struct MultiplierStructure  
 * @brief Multiplier mapping structure for numeric scaling in log messages
 * 
 * @details Maps single character identifiers to numeric multiplier values that
 * scale raw integer values in log messages to their actual physical values.
 * This system enables efficient storage of high-precision values using integer
 * data types while maintaining full numeric precision.
 * 
 * @field ID Single character identifier used in FMTU messages and multiplier strings
 * @field multiplier Numeric scaling factor to convert raw log values to actual values
 * 
 * @warning The multiplier system operates independently of format character
 * implications. Format characters like 'c' (centidegrees) indicate the C++ data type
 * only - the actual scaling is determined by this multiplier system.
 * 
 * @example 
 * If a value is stored as int16_t with format 'h' and multiplier 'B' (1e-2):
 * - Raw log value: 1500 (int16_t)
 * - Actual value: 1500 * 0.01 = 15.00 (in the specified units)
 */
struct MultiplierStructure {
    const char ID;          ///< Single character multiplier identifier
    const double multiplier; ///< Numeric scaling factor (e.g., 1e-3 for milli-scale)
};

/**
 * @section unit_system Unit System Definition
 * 
 * @brief Comprehensive unit mapping for all log message numeric fields
 * 
 * @details This array defines the complete set of units used throughout the ArduPilot
 * logging system. Units are referenced by single character IDs in log format definitions
 * and enable ground control stations to display values with correct units and scaling.
 * 
 * @section unit_principles Unit System Principles
 * 
 * 1. **SI Base Units Preferred**: Use SI base units wherever technically appropriate
 * 2. **User-Friendly Exceptions**: Use familiar units (degrees, RPM) when SI would be less intuitive
 * 3. **Consistency Requirement**: Unit names must match Tools/autotest/param_metadata/param.py:33
 * 4. **Compound Units**: Complex units use standard notation (e.g., "A.s" for ampere-seconds)
 * 
 * @warning **COMPATIBILITY CRITICAL**: Never change existing unit character assignments
 * or unit string representations as this will break analysis tools and ground stations.
 * Only add new unit entries if absolutely necessary.
 * 
 * @section unit_categories Unit Categories and Usage
 * 
 * The unit system covers all major physical quantities measured in autonomous vehicles:
 * - **Electrical**: Current (A), Voltage (V), Power (W), Resistance (Ohm), Energy (W.h)
 * - **Motion**: Distance (m), Velocity (m/s), Acceleration (m/s/s), Angular rates (rad/s, deg/s)
 * - **Environmental**: Temperature (degC), Pressure (Pa), Magnetic field (Gauss)  
 * - **Navigation**: GPS coordinates (deglatitude, deglongitude), heading (degheading)
 * - **System**: Time (s, us), Data rates (B/s), Percentages (%), Counts (#)
 * 
 * @note Battery capacity is represented as "Ah" (ampere-hours) using compound unit notation
 * to maintain consistency with electrical engineering conventions and user expectations.
 */
const struct UnitStructure log_Units[] = {
    // **Special and Dimensionless Units**
    { '-', "" },              ///< Dimensionless values (ratios, Pi, strings, flags)
    { '?', "UNKNOWN" },       ///< Placeholder for units being determined during development
    { '%', "%" },             ///< Percentage values (0-100 scale)
    { '#', "instance" },      ///< Instance numbers for multi-sensor systems (e.g., IMU #1, GPS #2)
    
    // **Electrical Quantities**
    { 'A', "A" },             ///< Electric current in Amperes (instantaneous)
    { 'a', "Ah" },            ///< Electric charge in Ampere-hours (battery capacity/consumption)
    { 'i', "A.s" },           ///< Electric charge in Ampere-seconds (Coulombs, using compound notation)
    { 'v', "V" },             ///< Electric potential in Volts (battery voltage, servo rail voltage)
    { 'w', "Ohm" },           ///< Electrical resistance in Ohms (impedance measurements)
    { 'W', "Watt" },          ///< Power in Watts (instantaneous power consumption)
    { 'X', "W.h" },           ///< Energy in Watt-hours (total energy consumption)
    { 'J', "W.s" },           ///< Energy in Joules (Watt-seconds, using SI notation)
    
    // **Angular Measurements**
    { 'd', "deg" },           ///< Angular position in degrees (-180 to +180, attitude angles)
    { 'h', "degheading" },    ///< Heading angle in degrees (0 to 359.99, navigation reference)
    { 'D', "deglatitude" },   ///< Latitude coordinate in degrees (-90 to +90)
    { 'U', "deglongitude" },  ///< Longitude coordinate in degrees (-180 to +180)
    { 'r', "rad" },           ///< Angular position in radians (SI unit for precise calculations)
    
    // **Angular Rates and Acceleration**
    { 'k', "deg/s" },         ///< Angular velocity in degrees/second (user-friendly for pilot display)
    { 'E', "rad/s" },         ///< Angular velocity in radians/second (SI unit for control calculations)
    { 'e', "deg/s/s" },       ///< Angular acceleration in degrees/second² (rate of attitude change)
    { 'L', "rad/s/s" },       ///< Angular acceleration in radians/second² (SI unit for dynamics)
    
    // **Linear Motion**
    { 'm', "m" },             ///< Distance/position in metres (altitude, waypoint distances)
    { 'n', "m/s" },           ///< Linear velocity in metres/second (ground speed, climb rate)
    { 'o', "m/s/s" },         ///< Linear acceleration in metres/second² (vehicle dynamics)
    
    // **Time Measurements** 
    { 's', "s" },             ///< Time duration in seconds (timestamps, intervals)
    { 'Y', "us" },            ///< Time in microseconds (PWM pulse widths, precise timing)
    
    // **Frequency and Rate**
    { 'z', "Hz" },            ///< Frequency in Hertz (update rates, vibration frequencies)
    { 'q', "rpm" },           ///< Rotational speed in revolutions/minute (motor/prop RPM)  
    { 'u', "ppm" },           ///< Pulses per minute (non-standard rate measurement)
    
    // **Environmental Conditions**
    { 'O', "degC" },          ///< Temperature in degrees Celsius (sensor temperatures, environmental)
    { 'P', "Pa" },            ///< Pressure in Pascals (barometric pressure, airspeed sensors)
    { 'G', "Gauss" },         ///< Magnetic field strength in Gauss (magnetometer readings)
    
    // **Fluid Measurements**
    { 'l', "l" },             ///< Volume in litres (fuel capacity, liquid payloads)
    { 'y', "l/s" },           ///< Volume flow rate in litres/second (fuel consumption)
    
    // **Mechanical Quantities**
    { 't', "N.m" },           ///< Torque in Newton-metres (motor torque, control moments)
    // { 'N', "N" },          ///< Force in Newtons (reserved for future use)
    
    // **Data and Communication**
    { 'b', "B" },             ///< Data size in bytes (memory usage, file sizes)
    { 'B', "B/s" },           ///< Data rate in bytes/second (telemetry throughput, logging rates)
    
    // **Navigation and Sensors**
    { 'S', "satellites" },    ///< Count of GPS satellites (satellite constellation health)
};

/**
 * @section multiplier_system Numeric Multiplier System
 * 
 * @brief Decimal scaling system for precise numeric representation in integer storage
 * 
 * @details The multiplier system enables storage of high-precision floating-point values
 * as scaled integers, reducing storage requirements while maintaining full numeric precision.
 * This is critical for embedded systems with limited storage and processing capabilities.
 * 
 * @section multiplier_principles Core Principles
 * 
 * @warning **CRITICAL PARSING RULE**: Multiplier information applies ONLY to the raw 
 * integer value stored in the log file. Any scaling implied by format characters 
 * (e.g., the "centi" in "centidegrees") is COMPLETELY IGNORED for scaling purposes.
 * 
 * **Key Rules for Parser Implementation:**
 * 1. Format characters (h, c, etc.) specify ONLY the C++ data type and storage size
 * 2. Format types 'h' (int16_t) and 'c' (int16_t*100) are treated identically for scaling
 * 3. All numeric scaling comes from this multiplier system, never from format implications
 * 4. Ground stations MUST NOT infer scaling from unit names or format characters
 * 
 * @section multiplier_usage Usage Example
 * 
 * For a GPS latitude field:
 * - **Storage**: Raw value 123456789 (int32_t with format 'i')
 * - **Multiplier**: 'G' (1e-7)
 * - **Units**: 'D' (deglatitude) 
 * - **Actual Value**: 123456789 * 1e-7 = 12.3456789 degrees latitude
 * 
 * @section multiplier_precision Precision and Range Considerations
 * 
 * The multiplier system balances storage efficiency with numeric precision:
 * - **Large multipliers** (1e1, 1e2): For values needing integer precision
 * - **Unity multiplier** (1e0): Direct storage without scaling
 * - **Small multipliers** (1e-3, 1e-6): High precision for sensor measurements
 * - **Special multipliers**: Non-decimal factors for unit conversions
 * 
 * @warning Adding new multipliers may break existing analysis tools. Verify compatibility
 * with Mission Planner, MAVExplorer, and other log analysis software before deployment.
 */
const struct MultiplierStructure log_Multipliers[] = {
    // **Special Cases and Non-Numeric Data**
    { '-', 0 },       ///< No multiplier (strings, flags, dimensionless ratios)
    { '?', 1 },       ///< Placeholder multiplier for values under development (unity scale)
    
    // **Positive Decimal Powers (Large Scale Factors)**
    { '2', 1e2 },     ///< Factor of 100 (hectoscale) - rarely used for very large integer values
    { '1', 1e1 },     ///< Factor of 10 (decascale) - for values stored as tens of actual units
    
    // **Unity and Sub-Unity Decimal Powers (Standard Precision Range)**
    { '0', 1e0 },     ///< Unity multiplier (1.0) - direct storage without scaling
    { 'A', 1e-1 },    ///< Factor of 0.1 (decisscale) - tenths precision (e.g., 0.1V resolution)
    { 'B', 1e-2 },    ///< Factor of 0.01 (centiscale) - hundredths precision (e.g., centimeters)
    { 'C', 1e-3 },    ///< Factor of 0.001 (milliscale) - thousandths precision (e.g., milliamps)
    { 'D', 1e-4 },    ///< Factor of 0.0001 - ten-thousandths precision (high-precision sensors)
    { 'E', 1e-5 },    ///< Factor of 0.00001 - hundred-thousandths precision (very precise measurements)
    { 'F', 1e-6 },    ///< Factor of 0.000001 (microscale) - millionths precision (GPS coordinates)
    { 'G', 1e-7 },    ///< Factor of 0.0000001 - ten-millionths precision (high-precision GPS)
    { 'I', 1e-9 },    ///< Factor of 0.000000001 (nanoscale) - billionths precision (time intervals)
    
    // **Non-Decimal Conversion Factors**
    { '!', 3.6 },     ///< Multi-purpose conversion factor: km/h ↔ m/s AND A·s ↔ mA·h
                      ///< Used for speed conversions (3.6 m/s = 1 km/h) and 
                      ///< electrical conversions (3.6 A·s = 1 mA·h)
    { '/', 3600 },    ///< Time base conversion: ampere-seconds to ampere-hours
                      ///< Critical for battery capacity calculations (3600 A·s = 1 A·h)
};

/**
 * @section packet_header Binary Log Packet Header System
 * 
 * @brief Standardized header format for all binary log messages
 * 
 * @details Every binary log message begins with a standardized 3-byte header that
 * enables efficient parsing, message identification, and data integrity validation.
 * The header provides synchronization markers and message type identification.
 * 
 * @section header_structure Header Structure and Purpose
 * 
 * The packet header consists of three critical components:
 * 1. **Synchronization Bytes**: Fixed magic numbers for frame synchronization
 * 2. **Message ID**: Unique identifier for message type and format
 * 3. **Length Validation**: Implicit through message ID format lookup
 * 
 * @warning **BINARY COMPATIBILITY CRITICAL**: These header values are embedded
 * in millions of existing log files. Any change will break all existing analysis
 * tools and make historical log data unreadable.
 * 
 * @section macro_rationale Macro Implementation Rationale
 * 
 * @note These definitions use preprocessor macros due to C++ compiler limitations
 * with named member structure initialization in older GCC versions. This ensures
 * compatibility across all supported toolchains and embedded platforms.
 * 
 * @deprecated The HEAD_BYTE1 and HEAD_BYTE2 definitions will be moved to the
 * implementation files once the logging system conversion is complete. External
 * code should not rely on these specific values.
 */

/**
 * @def LOG_PACKET_HEADER
 * @brief Standard header fields for all log message structures
 * 
 * Expands to the three required header fields that must be present at the
 * beginning of every log message structure definition.
 * 
 * @details Fields included:
 * - head1: First synchronization byte (0xA3)
 * - head2: Second synchronization byte (0x95)
 * - msgid: Message type identifier (0-255)
 */
#define LOG_PACKET_HEADER	       uint8_t head1, head2, msgid;

/**
 * @def LOG_PACKET_HEADER_INIT
 * @brief Macro for initializing packet header fields in structure definitions
 * 
 * @param id Message ID constant for this message type
 * 
 * Provides consistent initialization syntax for the three header fields,
 * ensuring proper synchronization bytes and message ID assignment.
 */
#define LOG_PACKET_HEADER_INIT(id) head1 : HEAD_BYTE1, head2 : HEAD_BYTE2, msgid : id

/**
 * @def LOG_PACKET_HEADER_LEN
 * @brief Size in bytes of the standard packet header
 * 
 * Defines the fixed 3-byte size of the packet header used for:
 * - Message parsing and boundary detection
 * - Buffer size calculations
 * - File format validation
 */
#define LOG_PACKET_HEADER_LEN 3 // bytes required for LOG_PACKET_HEADER

/**
 * @def HEAD_BYTE1
 * @brief First synchronization byte for binary log messages
 * 
 * @details Magic number 0xA3 (decimal 163) serves as the first synchronization
 * marker for binary log message frames. This value was chosen to minimize the
 * probability of false synchronization with random data.
 * 
 * @deprecated This definition will be moved to implementation files in future versions.
 */
#define HEAD_BYTE1  0xA3    // Decimal 163

/**
 * @def HEAD_BYTE2  
 * @brief Second synchronization byte for binary log messages
 * 
 * @details Magic number 0x95 (decimal 149) serves as the second synchronization
 * marker. Combined with HEAD_BYTE1, provides strong frame synchronization with
 * very low false positive rate in random data streams.
 * 
 * @deprecated This definition will be moved to implementation files in future versions.
 */
#define HEAD_BYTE2  0x95    // Decimal 149

/**
 * @section subsystem_integration Subsystem Message Registration System
 * 
 * @brief Automatic integration of subsystem-specific log message definitions
 * 
 * @details The ArduPilot logging system uses a distributed architecture where each
 * major subsystem defines its own log message formats in dedicated LogStructure.h
 * files. This modular approach enables:
 * 
 * - **Maintainability**: Each subsystem manages its own message formats
 * - **Modularity**: Subsystems can be compiled in/out without breaking logging
 * - **Consistency**: All subsystems follow the same message definition patterns  
 * - **Version Control**: Changes to subsystem messages are isolated and traceable
 * 
 * @section subsystem_requirements Subsystem LogStructure Requirements
 * 
 * Each included subsystem LogStructure.h must provide:
 * 1. **Message Structure Definitions**: PACKED struct definitions for log messages
 * 2. **Message ID Constants**: Unique LOG_*_MSG identifiers in the enum
 * 3. **Format Macro Contribution**: LOG_STRUCTURE_FROM_* macro with message formats
 * 4. **Field Documentation**: @LoggerMessage annotations for ground station parsing
 * 
 * @warning **DEPENDENCY ORDER CRITICAL**: The order of includes affects message ID
 * assignment and enum ranges. Never reorder includes as this will change message IDs
 * and break compatibility with existing log files.
 * 
 * @section subsystem_categories Subsystem Categories
 * 
 * **Navigation and State Estimation:**
 * - AP_NavEKF2/3: Extended Kalman Filter state estimation
 * - AP_GPS: Global positioning system drivers
 * - AP_AHRS: Attitude and heading reference system
 * - AP_DAL: Data abstraction layer for sensor fusion
 * 
 * **Sensors and Hardware Interface:**
 * - AP_InertialSensor: IMU and accelerometer data
 * - AP_Baro: Barometric pressure sensors
 * - AP_Beacon: Positioning beacon systems
 * - AP_HAL/HAL_ChibiOS: Hardware abstraction layers
 * 
 * **Control and Actuation:**
 * - AC_AttitudeControl: Vehicle attitude control algorithms
 * - AP_Landing: Autonomous landing system
 * - AP_Servo_Telem: Servo position and status telemetry
 * - AP_ESC_Telem: Electronic speed controller telemetry
 * 
 * **Communication and Payload:**
 * - AP_Camera: Camera control and gimbal systems  
 * - AP_Mount: Payload mount and pointing systems
 * - AP_CANManager: Controller Area Network bus management
 * - AP_AIS: Automatic Identification System for maritime
 * 
 * **Safety and Mission Systems:**
 * - AC_Fence: Geofencing and boundary enforcement
 * - AC_Avoidance: Obstacle avoidance algorithms
 * - AP_Proximity: Proximity sensor integration
 * - AP_Mission: Mission planning and execution
 * 
 * **Power and Performance:**
 * - AP_BattMonitor: Battery voltage, current, and capacity monitoring
 * - AP_RPM: Rotational speed measurement systems
 * 
 * **Advanced Navigation:**
 * - AC_PrecLand: Precision landing visual systems
 * - AP_VisualOdom: Visual odometry and SLAM integration
 */

// Navigation and State Estimation Subsystems
#include <AP_NavEKF2/LogStructure.h>      ///< Extended Kalman Filter v2 (resource-efficient)
#include <AP_NavEKF3/LogStructure.h>      ///< Extended Kalman Filter v3 (advanced features)
#include <AP_NavEKF/LogStructure.h>       ///< Legacy EKF implementation
#include <AP_GPS/LogStructure.h>          ///< GPS receiver drivers and positioning data
#include <AP_AHRS/LogStructure.h>         ///< Attitude and heading reference system
#include <AP_DAL/LogStructure.h>          ///< Data abstraction layer for replay and analysis

// Core Sensor Systems  
#include <AP_InertialSensor/LogStructure.h> ///< IMU, accelerometer, and gyroscope data
#include <AP_Baro/LogStructure.h>           ///< Barometric pressure and altitude sensors
#include <AP_Beacon/LogStructure.h>         ///< Positioning beacon and RTK systems

// Hardware Abstraction and Platform Support
#include <AP_HAL/LogStructure.h>            ///< Hardware abstraction layer common definitions  
#include <AP_HAL_ChibiOS/LogStructure.h>    ///< ChibiOS-specific hardware implementation

// Control and Actuation Systems
#include <AC_AttitudeControl/LogStructure.h> ///< Vehicle attitude control algorithms and PIDs
#include <AP_Landing/LogStructure.h>         ///< Autonomous landing detection and control
#include <AP_Servo_Telem/LogStructure.h>     ///< Servo position feedback and status
#include <AP_ESC_Telem/LogStructure.h>       ///< Electronic speed controller telemetry
#include <AP_RPM/LogStructure.h>             ///< Rotational speed measurement systems

// Camera and Gimbal Systems
#include <AP_Camera/LogStructure.h>          ///< Camera trigger, control, and metadata logging
#include <AP_Mount/LogStructure.h>           ///< Gimbal and payload pointing systems

// Communication and Network Systems
#include <AP_CANManager/LogStructure.h>      ///< Controller Area Network bus management
#include <AP_AIS/LogStructure.h>             ///< Automatic Identification System (maritime)

// Advanced Navigation and Positioning
#include <AC_PrecLand/LogStructure.h>        ///< Precision landing visual guidance systems
#include <AP_VisualOdom/LogStructure.h>      ///< Visual odometry and SLAM integration

// Safety and Collision Avoidance
#include <AC_Fence/LogStructure.h>           ///< Geofencing and virtual boundary systems
#include <AC_Avoidance/LogStructure.h>       ///< Obstacle avoidance and path planning
#include <AP_Proximity/LogStructure.h>       ///< Proximity sensors and collision detection

// Mission and Power Management
#include <AP_Mission/LogStructure.h>         ///< Mission planning, waypoints, and execution
#include <AP_BattMonitor/LogStructure.h>     ///< Battery monitoring and power management

/**
 * @struct LogStructure
 * @brief Core message format definition structure for the ArduPilot logging system
 * 
 * @details This structure defines the complete metadata for each log message type,
 * enabling runtime format discovery, validation, and automatic parsing by ground
 * control stations and analysis tools. Each message type in the system must have
 * a corresponding LogStructure entry.
 * 
 * @section structure_purpose Purpose and Design
 * 
 * The LogStructure serves multiple critical functions:
 * - **Runtime Format Discovery**: Ground stations query message formats dynamically
 * - **Type Safety**: Ensures message parsing matches actual data structure layout
 * - **Self-Documenting Logs**: All format information embedded in log files
 * - **Cross-Platform Compatibility**: Standardized format enables universal parsing
 * - **Validation Framework**: Supports compile-time and runtime format verification
 * 
 * @section packing_strategy Memory Optimization Strategy
 * 
 * @note **Platform-Specific Packing**: Structure packing is applied selectively:
 * - **ChibiOS Embedded**: PACKED attribute saves critical flash memory space
 * - **SITL Simulation**: No packing avoids alignment issues on Apple M1 CPUs
 * - **Performance Trade-off**: Packing reduces memory but may impact access speed
 * 
 * @warning **COMPATIBILITY CRITICAL**: Any changes to this structure will break
 * existing log analysis tools. Field order, types, and sizes are part of the
 * external API and must remain stable across versions.
 * 
 * @section field_descriptions Field Documentation
 * 
 * @field msg_type Unique numeric identifier for this message type (0-255)
 *        Must match the enum value in LogMessages and be globally unique
 *        across all subsystems and message types.
 * 
 * @field msg_len Total size in bytes of the complete message including header
 *        Used for message boundary detection and buffer allocation.
 *        Must exactly match sizeof(log_MessageName).
 * 
 * @field name Short 4-character message name for identification in logs
 *        Human-readable identifier used in ground stations and analysis tools.
 *        Must be unique and follow naming conventions (e.g., "RCIN", "BARO").
 * 
 * @field format Format string defining C++ data types for message fields  
 *        Each character maps to a specific data type using the format encoding
 *        system. String length must match number of fields in message structure.
 * 
 * @field labels Comma-separated field names for ground station display
 *        Human-readable field names used in plotting and analysis tools.
 *        Must have same number of labels as format characters.
 * 
 * @field units Character string mapping fields to unit system identifiers
 *        Each character references an entry in log_Units array.
 *        Enables automatic unit display and conversion in analysis tools.
 * 
 * @field multipliers Character string mapping fields to scaling factors
 *        Each character references an entry in log_Multipliers array.
 *        Enables automatic scaling from raw integers to actual values.
 * 
 * @field streaming Rate limiting flag for high-frequency message types
 *        - true: Message can be rate-limited during high-load conditions
 *        - false: Message always logged at full rate (safety-critical data)
 * 
 * @section validation_requirements Validation Requirements
 * 
 * LogStructure entries must satisfy strict validation requirements:
 * 1. **Format Length**: format string length == number of structure fields
 * 2. **Label Count**: number of comma-separated labels == format length  
 * 3. **Unit/Multiplier Length**: units and multipliers strings == format length
 * 4. **Size Consistency**: msg_len == actual structure size including header
 * 5. **ID Uniqueness**: msg_type must be unique across entire system
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
struct PACKED LogStructure {
#else
struct LogStructure {
#endif
    uint8_t msg_type;       ///< Unique message type identifier (0-255, matches LogMessages enum)
    uint8_t msg_len;        ///< Total message size in bytes including 3-byte header
    const char *name;       ///< 4-character message name for human identification  
    const char *format;     ///< Format string defining field data types (see format encoding)
    const char *labels;     ///< Comma-separated field names for display/analysis tools
    const char *units;      ///< Unit identifier string (references log_Units array)
    const char *multipliers; ///< Multiplier identifier string (references log_Multipliers array)
    bool streaming;         ///< true if message can be rate-limited, false for critical data
};

/**
 * @section structure_limits LogStructure Field Size Limits
 * 
 * @brief Maximum field lengths for LogStructure string components
 * 
 * @details These constants define the maximum allowed lengths for string fields
 * in LogStructure definitions, including space for null terminators. These limits
 * ensure consistent memory allocation and prevent buffer overflows in parsing code.
 * 
 * @warning **BINARY COMPATIBILITY CRITICAL**: These limits are embedded in the
 * file format specification and cannot be changed without breaking compatibility
 * with existing analysis tools and ground control stations.
 * 
 * @section limit_rationale Size Limit Rationale
 * 
 * The size limits balance storage efficiency with practical requirements:
 * - **Message Names**: 4 characters + null provides concise, readable identifiers
 * - **Format Strings**: 16 characters + null supports complex message structures  
 * - **Field Labels**: 64 characters + null accommodates descriptive field names
 * - **Unit/Multiplier Strings**: 16 characters + null matches typical message complexity
 * 
 * @note These are MAXIMUM limits - shorter strings are encouraged for efficiency.
 * Ground stations must handle variable-length strings within these boundaries.
 */

static const uint8_t LS_NAME_SIZE = 5;        ///< Maximum message name length including null terminator (4 chars + \0)
static const uint8_t LS_FORMAT_SIZE = 17;     ///< Maximum format string length including null terminator (16 chars + \0)  
static const uint8_t LS_LABELS_SIZE = 65;     ///< Maximum labels string length including null terminator (64 chars + \0)
static const uint8_t LS_UNITS_SIZE = 17;      ///< Maximum units string length including null terminator (16 chars + \0)
static const uint8_t LS_MULTIPLIERS_SIZE = 17; ///< Maximum multipliers string length including null terminator (16 chars + \0)

/**
 * @section common_structures Common Log Message Structures
 * 
 * @brief Core message definitions used across all ArduPilot vehicle types
 * 
 * @details This section defines fundamental log message structures that are
 * common to all vehicle types (planes, multirotors, rovers, boats, submarines).
 * These messages provide essential functionality for:
 * 
 * - **Format Definition**: Self-describing message format metadata
 * - **System Metadata**: Units, multipliers, and parameter information  
 * - **Communication**: RC input/output and telemetry data
 * - **Status Information**: System health, errors, and performance metrics
 * - **Core Sensors**: Universal sensor data (magnetometer, power, etc.)
 * 
 * @section message_categories Message Categories
 * 
 * **Format and Metadata Messages:**
 * - log_Format: Message format definitions for parsing
 * - log_Unit: Unit system definitions  
 * - log_Format_Multiplier: Numeric scaling factor definitions
 * - log_Format_Units: Combined format metadata
 * 
 * **System and Parameter Messages:**
 * - log_Parameter: Parameter values and defaults
 * - log_Message: Text messages and status information
 * - log_Event: System events and state changes
 * - log_Error: Error codes and diagnostic information
 * 
 * **Communication and Control:**
 * - log_RCIN/RCI2: RC receiver input channels
 * - log_RCOUT/RCOUT2: Servo/motor output channels  
 * - log_MAV: MAVLink communication statistics
 * - log_RSSI: RC receiver signal strength
 * 
 * **Sensor and Hardware:**
 * - log_MAG: Magnetometer/compass data
 * - log_POWR: System power and voltage monitoring
 * - log_MCU: Microcontroller temperature and voltage
 * 
 * @warning **STRUCTURE COMPATIBILITY**: All structures use PACKED attribute to
 * ensure consistent binary layout across platforms. Never modify existing field
 * types, sizes, or order as this will break log file compatibility.
 */
/**
 * @struct log_Format
 * @brief Message format definition for self-describing log files
 * 
 * @details The FMT message type (ID 128) provides format metadata for all other
 * message types in the log file. This enables ground stations and analysis tools
 * to dynamically discover message formats without requiring hard-coded definitions.
 * 
 * @section format_purpose Self-Describing Format System
 * 
 * Each log file contains FMT messages that describe every other message type used:
 * - **Dynamic Parsing**: Tools can parse any log file without prior knowledge
 * - **Version Independence**: New message types are automatically supported  
 * - **Format Validation**: Ensures parsing matches actual message structure
 * - **Backward Compatibility**: Old tools can identify unsupported message types
 * 
 * @warning **CRITICAL FORMAT MESSAGE**: This structure defines the format metadata
 * system itself and must never be changed. It is referenced by all log analysis
 * tools and has special handling in the logging system.
 * 
 * @field type Message type identifier (matches LogMessages enum values)
 * @field length Total message size in bytes (including 3-byte header)
 * @field name 4-character message identifier (e.g., "RCIN", "BARO", "GPS")
 * @field format Format encoding string (see format character documentation)
 * @field labels Comma-separated field names for display in analysis tools
 */
struct PACKED log_Format {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header (0xA3, 0x95, msg_id)
    uint8_t type;                        ///< Message type ID (0-255, matches enum LogMessages)
    uint8_t length;                      ///< Total message size including header
    char name[4];                        ///< 4-character message name (null-terminated)
    char format[16];                     ///< Format string defining field data types  
    char labels[64];                     ///< Comma-separated field names for display
};

/**
 * @struct log_Unit
 * @brief Unit definition message for the unit system
 * 
 * @details UNIT messages define the mapping between single character unit identifiers
 * and their corresponding SI unit strings. These messages enable ground stations
 * to display numeric values with correct units and perform unit conversions.
 * 
 * @field time_us Timestamp in microseconds since system startup
 * @field type Single character unit identifier (references log_Units array)
 * @field unit Full unit string representation (SI preferred, up to 63 characters)
 * 
 * @note The 64-byte unit field size may seem excessive, but accommodates complex
 * compound units and ensures compatibility with verbose unit descriptions.
 */
struct PACKED log_Unit {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header
    uint64_t time_us;                    ///< Timestamp in microseconds since system startup  
    char type;                           ///< Single character unit identifier
    char unit[64];                       ///< Full unit string (e.g., "m/s/s", "deglatitude")
};

/**
 * @struct log_Format_Multiplier
 * @brief Multiplier definition message for numeric scaling
 * 
 * @details MULT messages define the mapping between single character multiplier
 * identifiers and their numeric scaling factors. These enable conversion from
 * raw integer log values to actual physical values with proper precision.
 * 
 * @field time_us Timestamp in microseconds since system startup
 * @field type Single character multiplier identifier (references log_Multipliers array)  
 * @field multiplier Numeric scaling factor (e.g., 1e-3, 1e-7, 3.6)
 */
struct PACKED log_Format_Multiplier {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header
    uint64_t time_us;                    ///< Timestamp in microseconds since system startup
    char type;                           ///< Single character multiplier identifier
    double multiplier;                   ///< Numeric scaling factor for unit conversion
};

/**
 * @struct log_Format_Units  
 * @brief Combined format metadata associating message fields with units and multipliers
 * 
 * @details FMTU messages link FMT message format definitions with their corresponding
 * units and multipliers. Each character position in the units/multipliers strings
 * corresponds to the same position in the FMT format string, enabling automatic
 * scaling and unit display for each field.
 * 
 * @field time_us Timestamp in microseconds since system startup
 * @field format_type Message type ID this metadata applies to
 * @field units Unit identifier string (each char references log_Units array)
 * @field multipliers Multiplier identifier string (each char references log_Multipliers array)
 * 
 * @section fmtu_usage FMTU Usage Example
 * For a GPS message with format "QBffff":
 * - units might be "s#DDmm" (time, instance, lat, lon, altitude, speed)  
 * - multipliers might be "F-GG00" (precise time, unity, high precision coords, direct values)
 */
struct PACKED log_Format_Units {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header
    uint64_t time_us;                    ///< Timestamp in microseconds since system startup
    uint8_t format_type;                 ///< Message type ID this metadata describes
    char units[16];                      ///< Unit identifiers for each field (matches format string length)
    char multipliers[16];                ///< Multiplier identifiers for each field (same length as format)
};

/**
 * @struct log_Parameter
 * @brief System parameter values and defaults
 * 
 * @details PARM messages record all system parameters with their current values
 * and factory defaults. This enables complete system state reconstruction and
 * configuration analysis from log files.
 * 
 * @field time_us Timestamp in microseconds since system startup
 * @field name Parameter name (up to 15 characters, null-terminated)
 * @field value Current parameter value at log time
 * @field default_value Factory default value for this parameter
 * 
 * @note Parameter logging occurs at startup and whenever parameters change,
 * providing a complete audit trail of configuration modifications.
 */
struct PACKED log_Parameter {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header
    uint64_t time_us;                    ///< Timestamp in microseconds since system startup
    char name[16];                       ///< Parameter name (null-terminated, up to 15 chars)
    float value;                         ///< Current parameter value
    float default_value;                 ///< Factory default value for comparison
};

struct PACKED log_DSF {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint32_t dropped;
    uint16_t blocks;
    uint32_t bytes;
    uint32_t buf_space_min;
    uint32_t buf_space_max;
    uint32_t buf_space_avg;
};

struct PACKED log_Event {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t id;
};

struct PACKED log_Error {
  LOG_PACKET_HEADER;
  uint64_t time_us;
  uint8_t sub_system;
  uint8_t error_code;
};


struct PACKED log_Message {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    char msg[64];
};

/**
 * @struct log_RCIN
 * @brief RC receiver input channel values (channels 1-14)
 * 
 * @details RCIN messages record the PWM input values received from the RC transmitter
 * on channels 1-14. These values represent pilot control inputs and switch positions
 * critical for manual flight control and mode switching.
 * 
 * @section rcin_interpretation Value Interpretation
 * 
 * - **Standard Range**: 1000-2000 microseconds (typical PWM servo range)
 * - **Center Position**: ~1500 microseconds (neutral stick position)
 * - **Invalid/Missing**: 0 or values outside normal range indicate signal loss
 * - **Resolution**: 1 microsecond precision for accurate control input recording
 * 
 * @field time_us Timestamp in microseconds since system startup
 * @field chan1-chan14 PWM input values in microseconds (1000-2000 typical range)
 * 
 * @note Channels 15-16 are recorded in log_RCI2 structure to manage message size limits.
 * High-frequency logging (50-100Hz) captures all pilot control inputs for analysis.
 * 
 * @see log_RCI2 for channels 15-16 and additional RC metadata
 * @see log_RCOUT for corresponding servo/motor output values
 */
struct PACKED log_RCIN {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header
    uint64_t time_us;                    ///< Timestamp in microseconds since system startup
    uint16_t chan1;                      ///< Channel 1 PWM input (microseconds, typically roll/aileron)
    uint16_t chan2;                      ///< Channel 2 PWM input (microseconds, typically pitch/elevator)  
    uint16_t chan3;                      ///< Channel 3 PWM input (microseconds, typically throttle)
    uint16_t chan4;                      ///< Channel 4 PWM input (microseconds, typically yaw/rudder)
    uint16_t chan5;                      ///< Channel 5 PWM input (microseconds, flight mode or aux function)
    uint16_t chan6;                      ///< Channel 6 PWM input (microseconds, auxiliary function)
    uint16_t chan7;                      ///< Channel 7 PWM input (microseconds, auxiliary function)
    uint16_t chan8;                      ///< Channel 8 PWM input (microseconds, auxiliary function)
    uint16_t chan9;                      ///< Channel 9 PWM input (microseconds, auxiliary function)
    uint16_t chan10;                     ///< Channel 10 PWM input (microseconds, auxiliary function)
    uint16_t chan11;                     ///< Channel 11 PWM input (microseconds, auxiliary function)
    uint16_t chan12;                     ///< Channel 12 PWM input (microseconds, auxiliary function)
    uint16_t chan13;                     ///< Channel 13 PWM input (microseconds, auxiliary function)
    uint16_t chan14;                     ///< Channel 14 PWM input (microseconds, auxiliary function)
};

struct PACKED log_RCI2 {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint16_t chan15;
    uint16_t chan16;
    uint16_t override_mask;
    uint8_t flags;
};

/**
 * @struct log_RCOUT  
 * @brief Servo/motor output channel values (channels 1-14)
 * 
 * @details RCOU messages record the PWM output values sent to servos, motors, and
 * other actuators on channels 1-14. These values represent the flight controller's
 * commands to control surfaces and propulsion systems.
 * 
 * @section rcout_interpretation Output Value Interpretation
 * 
 * - **Servo Outputs**: 1000-2000 microseconds (standard PWM servo range)
 * - **Motor Outputs**: Range varies by protocol (PWM: 1000-2000, DShot: 0-2047)
 * - **Disabled Outputs**: 0 indicates channel is disabled or failed
 * - **Failsafe Outputs**: May show predetermined failsafe values during emergencies
 * 
 * @section actuator_mapping Typical Channel Mapping
 * 
 * **Multirotor Configuration:**
 * - Channels 1-8: Motor outputs (ESC PWM or digital protocols)
 * - Channels 9-14: Auxiliary outputs (camera gimbal, landing gear, etc.)
 * 
 * **Fixed-Wing Configuration:**  
 * - Channel 1: Aileron or elevon left
 * - Channel 2: Elevator or elevon right  
 * - Channel 3: Throttle (motor/ESC)
 * - Channel 4: Rudder
 * - Channels 5-14: Auxiliary functions (flaps, gear, camera, etc.)
 * 
 * @field time_us Timestamp in microseconds since system startup
 * @field chan1-chan14 PWM output values in microseconds (range depends on device type)
 * 
 * @note High-frequency logging (50-400Hz) captures all control outputs for system
 * analysis and failure diagnosis. Compare with RCIN to analyze control system response.
 * 
 * @see log_RCOUT2 for channels 15-18
 * @see log_RCIN for corresponding pilot input values
 */
struct PACKED log_RCOUT {
    LOG_PACKET_HEADER;                   ///< Standard 3-byte header
    uint64_t time_us;                    ///< Timestamp in microseconds since system startup
    uint16_t chan1;                      ///< Channel 1 PWM output (microseconds, motor/servo command)
    uint16_t chan2;                      ///< Channel 2 PWM output (microseconds, motor/servo command)
    uint16_t chan3;                      ///< Channel 3 PWM output (microseconds, typically throttle/motor)
    uint16_t chan4;                      ///< Channel 4 PWM output (microseconds, motor/servo command) 
    uint16_t chan5;                      ///< Channel 5 PWM output (microseconds, auxiliary actuator)
    uint16_t chan6;                      ///< Channel 6 PWM output (microseconds, auxiliary actuator)
    uint16_t chan7;                      ///< Channel 7 PWM output (microseconds, auxiliary actuator)
    uint16_t chan8;                      ///< Channel 8 PWM output (microseconds, auxiliary actuator)
    uint16_t chan9;                      ///< Channel 9 PWM output (microseconds, auxiliary actuator)
    uint16_t chan10;                     ///< Channel 10 PWM output (microseconds, auxiliary actuator)
    uint16_t chan11;                     ///< Channel 11 PWM output (microseconds, auxiliary actuator)
    uint16_t chan12;                     ///< Channel 12 PWM output (microseconds, auxiliary actuator)
    uint16_t chan13;                     ///< Channel 13 PWM output (microseconds, auxiliary actuator)
    uint16_t chan14;                     ///< Channel 14 PWM output (microseconds, auxiliary actuator)
};

struct PACKED log_RCOUT2 {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint16_t chan15;
    uint16_t chan16;
    uint16_t chan17;
    uint16_t chan18;
};

struct PACKED log_MAV {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t chan;
    uint16_t packet_tx_count;
    uint16_t packet_rx_success_count;
    uint16_t packet_rx_drop_count;
    uint8_t flags;
    uint16_t stream_slowdown_ms;
    uint16_t times_full;
    uint32_t GCS_SYSID_last_seen_ms;
};

struct PACKED log_RSSI {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float RXRSSI;
    float RXLQ;
};

struct PACKED log_Optflow {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t surface_quality;
    float flow_x;
    float flow_y;
    float body_x;
    float body_y;
};

struct PACKED log_POWR {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float Vcc;
    float Vservo;
    uint16_t flags;
    uint16_t accumulated_flags;
    uint8_t safety_and_arm;
};

struct PACKED log_MCU {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float MCU_temp;
    float MCU_voltage;
    float MCU_voltage_min;
    float MCU_voltage_max;
};

struct PACKED log_MAVLink_Command {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t target_system;
    uint8_t target_component;
    uint8_t source_system;
    uint8_t source_component;
    uint8_t frame;
    uint16_t command;
    float param1;
    float param2;
    float param3;
    float param4;
    int32_t x;
    int32_t y;
    float z;
    uint8_t result;
    bool was_command_long;
};

struct PACKED log_Radio {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t rssi;
    uint8_t remrssi;
    uint8_t txbuf;
    uint8_t noise;
    uint8_t remnoise;
    uint16_t rxerrors;
    uint16_t fixed;
};

struct PACKED log_PID {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float   target;
    float   actual;
    float   error;
    float   P;
    float   I;
    float   D;
    float   FF;
    float   DFF;
    float   Dmod;
    float   slew_rate;
    uint8_t flags;
};

struct PACKED log_WheelEncoder {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float distance_0;
    uint8_t quality_0;
    float distance_1;
    uint8_t quality_1;
};

struct PACKED log_ADSB {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint32_t ICAO_address;
    int32_t lat;
    int32_t lng;
    int32_t alt;
    uint16_t heading;
    uint16_t hor_velocity;
    int16_t ver_velocity;
    uint16_t squawk;
};

struct PACKED log_MAG {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t  instance;
    int16_t  mag_x;
    int16_t  mag_y;
    int16_t  mag_z;
    int16_t  offset_x;
    int16_t  offset_y;
    int16_t  offset_z;
    int16_t  motor_offset_x;
    int16_t  motor_offset_y;
    int16_t  motor_offset_z;
    uint8_t  health;
    uint32_t SUS;
};

struct PACKED log_Mode {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t mode;
    uint8_t mode_num;
    uint8_t mode_reason;
};

/*
  rangefinder - support for 4 sensors
 */
struct PACKED log_RFND {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t instance;
    float dist;
    uint8_t status;
    uint8_t orient;
    int8_t quality;
};

/*
  terrain log structure
 */
struct PACKED log_TERRAIN {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t status;
    int32_t lat;
    int32_t lng;
    uint16_t spacing;
    float terrain_height;
    float current_height;
    uint16_t pending;
    uint16_t loaded;
    float reference_offset;
};

struct PACKED log_ARSP {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t instance;
    float   airspeed;
    float   diffpressure;
    int16_t temperature;
    float   rawpressure;
    float   offset;
    bool    use;
    bool    healthy;
    float   health_prob;
    float   test_ratio;
    uint8_t primary;
};

struct PACKED log_DMS {
    LOG_PACKET_HEADER;
    uint64_t timestamp;
    uint32_t seqno;
    uint32_t dropped;
    uint32_t retries;
    uint32_t resends;
    uint8_t state_free_avg;
    uint8_t state_free_min;
    uint8_t state_free_max;
    uint8_t state_pending_avg;
    uint8_t state_pending_min;
    uint8_t state_pending_max;
    uint8_t state_sent_avg;
    uint8_t state_sent_min;
    uint8_t state_sent_max;
    // uint8_t state_retry_avg;
    // uint8_t state_retry_min;
    // uint8_t state_retry_max;
};

struct PACKED log_Rally {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t total;
    uint8_t sequence;
    int32_t latitude;
    int32_t longitude;
    int16_t altitude;
    uint8_t flags;
};

struct PACKED log_Performance {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint16_t loop_rate;
    uint16_t num_long_running;
    uint16_t num_loops;
    uint32_t max_time;
    uint32_t mem_avail;
    uint16_t load;
    uint16_t internal_error_last_line;
    uint32_t internal_errors;
    uint32_t internal_error_count;
    uint32_t spi_count;
    uint32_t i2c_count;
    uint32_t i2c_isr_count;
    uint32_t extra_loop_us;
    uint64_t rtc;
};

struct PACKED log_SRTL {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t active;
    uint16_t num_points;
    uint16_t max_points;
    uint8_t action;
    float N;
    float E;
    float D;
};

struct PACKED log_Arm_Disarm {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t  arm_state;
    uint32_t arm_checks;
    uint8_t forced;
    uint8_t method;
};

struct PACKED log_Winch {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t healthy;
    uint8_t thread_end;
    uint8_t moving;
    uint8_t clutch;
    uint8_t mode;
    float desired_length;
    float length;
    float desired_rate;
    uint16_t tension;
    float voltage;
    int8_t temp;
};

// thread stack usage
struct PACKED log_STAK {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t thread_id;
    uint8_t priority;
    uint16_t stack_total;
    uint16_t stack_free;
    char name[16];
};

struct PACKED log_File {
    LOG_PACKET_HEADER;
    char filename[16];
    uint32_t offset;
    uint8_t length;
    char data[64];
};

struct PACKED log_Scripting {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    char name[16];
    uint32_t run_time;
    int32_t total_mem;
    int32_t run_mem;
};

struct PACKED log_MotBatt {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float   lift_max;
    float   bat_volt;
    float   th_limit;
    float th_average_max;
    float th_out;
    uint8_t mot_fail_flags;
};

struct PACKED log_VER {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t board_type;
    uint16_t board_subtype;
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
    uint8_t fw_type;
    uint32_t git_hash;
    char fw_string[64];
    uint16_t _APJ_BOARD_ID;
    uint8_t build_type;
    uint8_t filter_version;
    uint32_t iomcu_mcu_id;
    uint32_t iomcu_cpu_id;
};


// FMT messages define all message formats other than FMT
// UNIT messages define units which can be referenced by FMTU messages
// FMTU messages associate types (e.g. centimeters/second/second) to FMT message fields

#define PID_LABELS "TimeUS,Tar,Act,Err,P,I,D,FF,DFF,Dmod,SRate,Flags"
#define PID_FMT    "QffffffffffB"
#define PID_UNITS  "s-----------"
#define PID_MULTS  "F-----------"

// @LoggerMessage: ADSB
// @Description: Automatic Dependent Serveillance - Broadcast detected vehicle information
// @Field: TimeUS: Time since system startup
// @Field: ICAO_address: Transponder address
// @Field: Lat: Vehicle latitude
// @Field: Lng: Vehicle longitude
// @Field: Alt: Vehicle altitude
// @Field: Heading: Vehicle heading
// @Field: Hor_vel: Vehicle horizontal velocity
// @Field: Ver_vel: Vehicle vertical velocity
// @Field: Squark: Transponder squawk code

// @LoggerMessage: ARM
// @Description: Arming status changes
// @Field: TimeUS: Time since system startup
// @Field: ArmState: true if vehicle is now armed
// @Field: ArmChecks: arming bitmask at time of arming
// @FieldBitmaskEnum: ArmChecks: AP_Arming::Check
// @Field: Forced: true if arm/disarm was forced
// @Field: Method: method used for arming
// @FieldValueEnum: Method: AP_Arming::Method

// @LoggerMessage: ARSP
// @Description: Airspeed sensor data
// @Field: TimeUS: Time since system startup
// @Field: I: Airspeed sensor instance number
// @Field: Airspeed: Current airspeed
// @Field: DiffPress: Pressure difference between static and dynamic port
// @Field: Temp: Temperature used for calculation
// @Field: RawPress: Raw pressure less offset
// @Field: Offset: Offset from parameter
// @Field: U: True if sensor is being used
// @Field: H: True if sensor is healthy
// @Field: Hp: Probability sensor is healthy
// @Field: TR: innovation test ratio
// @Field: Pri: True if sensor is the primary sensor

// @LoggerMessage: DMS
// @Description: DataFlash-Over-MAVLink statistics
// @Field: TimeUS: Time since system startup
// @Field: N: Current block number
// @Field: Dp: Number of times we rejected a write to the backend
// @Field: RT: Number of blocks sent from the retry queue
// @Field: RS: Number of resends of unacknowledged data made
// @Field: Fa: Average number of blocks on the free list
// @Field: Fmn: Minimum number of blocks on the free list
// @Field: Fmx: Maximum number of blocks on the free list
// @Field: Pa: Average number of blocks on the pending list
// @Field: Pmn: Minimum number of blocks on the pending list
// @Field: Pmx: Maximum number of blocks on the pending list
// @Field: Sa: Average number of blocks on the sent list
// @Field: Smn: Minimum number of blocks on the sent list
// @Field: Smx: Maximum number of blocks on the sent list

// @LoggerMessage: DSF
// @Description: Onboard logging statistics
// @Field: TimeUS: Time since system startup
// @Field: Dp: Number of times we rejected a write to the backend
// @Field: Blk: Current block number
// @Field: Bytes: Current write offset
// @Field: FMn: Minimum free space in write buffer in last time period
// @Field: FMx: Maximum free space in write buffer in last time period
// @Field: FAv: Average free space in write buffer in last time period

// @LoggerMessage: ERR
// @Description: Specifically coded error messages
// @Field: TimeUS: Time since system startup
// @Field: Subsys: Subsystem in which the error occurred
// @FieldValueEnum: Subsys: LogErrorSubsystem
// @Field: ECode: Subsystem-specific error code

// @LoggerMessage: EV
// @Description: Specifically coded event messages
// @Field: TimeUS: Time since system startup
// @Field: Id: Event identifier
// @FieldValueEnum: Id: LogEvent

// @LoggerMessage: FMT
// @Description: Message defining the format of messages in this file
// @URL: https://ardupilot.org/dev/docs/code-overview-adding-a-new-log-message.html
// @Field: Type: unique-to-this-log identifier for message being defined
// @Field: Length: the number of bytes taken up by this message (including all headers)
// @Field: Name: name of the message being defined
// @Field: Format: character string defining the C-storage-type of the fields in this message
// @Field: Columns: the labels of the message being defined

// @LoggerMessage: FMTU
// @Description: Message defining units and multipliers used for fields of other messages
// @Field: TimeUS: Time since system startup
// @Field: FmtType: numeric reference to associated FMT message
// @Field: UnitIds: each character refers to a UNIT message.  The unit at an offset corresponds to the field at the same offset in FMT.Format
// @Field: MultIds: each character refers to a MULT message.  The multiplier at an offset corresponds to the field at the same offset in FMT.Format

// @LoggerMessage: LGR
// @Description: Landing gear information
// @Field: TimeUS: Time since system startup
// @Field: LandingGear: Current landing gear state
// @FieldValueEnum: LandingGear: AP_LandingGear::LG_LandingGear_State
// @Field: WeightOnWheels: Weight on wheels state
// @FieldValueEnum: WeightOnWheels: AP_LandingGear::LG_WOW_State

// @LoggerMessage: MAG
// @Description: Information received from compasses
// @Field: TimeUS: Time since system startup
// @Field: I: magnetometer sensor instance number
// @Field: MagX: magnetic field strength in body frame
// @Field: MagY: magnetic field strength in body frame
// @Field: MagZ: magnetic field strength in body frame
// @Field: OfsX: magnetic field offset in body frame
// @Field: OfsY: magnetic field offset in body frame
// @Field: OfsZ: magnetic field offset in body frame
// @Field: MOX: motor interference magnetic field offset in body frame
// @Field: MOY: motor interference magnetic field offset in body frame
// @Field: MOZ: motor interference magnetic field offset in body frame
// @Field: Health: true if the compass is considered healthy
// @Field: S: time measurement was taken

// @LoggerMessage: MAV
// @Description: GCS MAVLink link statistics
// @Field: TimeUS: Time since system startup
// @Field: chan: mavlink channel number
// @Field: txp: transmitted packet count
// @Field: rxp: received packet count
// @Field: rxdp: perceived number of packets we never received
// @Field: flags: compact representation of some state of the channel
// @FieldBitmaskEnum: flags: GCS_MAVLINK::Flags
// @Field: ss: stream slowdown is the number of ms being added to each message to fit within bandwidth
// @Field: tf: times buffer was full when a message was going to be sent
// @Field: mgs: time MAV_GCS_SYSID heartbeat (or manual control) last seen

// @LoggerMessage: MAVC
// @Description: MAVLink command we have just executed
// @Field: TimeUS: Time since system startup
// @Field: TS: target system for command
// @Field: TC: target component for command
// @Field: SS: source system for command
// @Field: SC: source component for command
// @Field: Fr: command frame
// @Field: Cmd: mavlink command enum value
// @Field: P1: first parameter from mavlink packet
// @Field: P2: second parameter from mavlink packet
// @Field: P3: third parameter from mavlink packet
// @Field: P4: fourth parameter from mavlink packet
// @Field: X: X coordinate from mavlink packet
// @Field: Y: Y coordinate from mavlink packet
// @Field: Z: Z coordinate from mavlink packet
// @Field: Res: command result being returned from autopilot
// @Field: WL: true if this command arrived via a COMMAND_LONG rather than COMMAND_INT

// @LoggerMessage: MODE
// @Description: vehicle control mode information
// @Field: TimeUS: Time since system startup
// @Field: Mode: vehicle-specific mode number
// @Field: ModeNum: alias for Mode
// @Field: Rsn: reason for entering this mode; enumeration value
// @FieldValueEnum: Rsn: ModeReason

// @LoggerMessage: MSG
// @Description: Textual messages
// @Field: TimeUS: Time since system startup
// @Field: Message: message text

// @LoggerMessage: MULT
// @Description: Message mapping from single character to numeric multiplier
// @Field: TimeUS: Time since system startup
// @Field: Id: character referenced by FMTU
// @Field: Mult: numeric multiplier

// @LoggerMessage: OF
// @Description: Optical flow sensor data
// @Field: TimeUS: Time since system startup
// @Field: Qual: Estimated sensor data quality
// @Field: flowX: Sensor flow rate, X-axis
// @Field: flowY: Sensor flow rate,Y-axis
// @Field: bodyX: derived rotational velocity, X-axis
// @Field: bodyY: derived rotational velocity, Y-axis

// @LoggerMessage: PARM
// @Description: parameter value
// @Field: TimeUS: Time since system startup
// @Field: Name: parameter name
// @Field: Value: parameter value
// @Field: Default: default parameter value for this board and config

// @LoggerMessage: PIDR
// @Description: Proportional/Integral/Derivative gain values for Roll rate
// @LoggerMessage: PIDP
// @Description: Proportional/Integral/Derivative gain values for Pitch rate
// @LoggerMessage: PIDY
// @Description: Proportional/Integral/Derivative gain values for Yaw rate
// @LoggerMessage: PIDA
// @Description: Proportional/Integral/Derivative gain values for vertical acceleration
// @LoggerMessage: PIDS
// @Description: Proportional/Integral/Derivative gain values for ground steering yaw rate
// @LoggerMessage: PIDN
// @Description: Proportional/Integral/Derivative gain values for North/South velocity
// @LoggerMessage: PIDE
// @Description: Proportional/Integral/Derivative gain values for East/West velocity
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
// @Field: SRate: slew rate used in slew limiter
// @Field: Flags: bitmask of PID state flags
// @FieldBitmaskEnum: Flags: log_PID_Flags

// @LoggerMessage: PM
// @Description: autopilot system performance and general data dumping ground
// @Field: TimeUS: Time since system startup
// @Field: LR: Main loop rate
// @Field: NLon: Number of long loops detected
// @Field: NL: Number of measurement loops for this message
// @Field: MaxT: Maximum loop time
// @Field: Mem: Free memory available
// @Field: Load: System processor load
// @Field: InE: Internal error mask; which internal errors have been detected
// @FieldBitmaskEnum: InE: AP_InternalError::error_t
// @Field: ErrL: Internal error line number; last line number on which a internal error was detected
// @Field: ErC: Internal error count; how many internal errors have been detected
// @Field: SPIC: Number of SPI transactions processed
// @Field: I2CC: Number of i2c transactions processed
// @Field: I2CI: Number of i2c interrupts serviced
// @Field: Ex: number of microseconds being added to each loop to address scheduler overruns
// @Field: R: RTC time, time since Unix epoch

// @LoggerMessage: POWR
// @Description: System power information
// @Field: TimeUS: Time since system startup
// @Field: Vcc: Flight board voltage
// @Field: VServo: Servo rail voltage
// @Field: Flags: System power flags
// @FieldBitmaskEnum: Flags: AP_HAL::AnalogIn::PowerStatusFlag
// @Field: AccFlags: Accumulated System power flags; all flags which have ever been set
// @FieldBitmaskEnum: AccFlags: AP_HAL::AnalogIn::PowerStatusFlag
// @Field: Safety: Hardware Safety Switch status

// @LoggerMessage: MCU
// @Description: MCU voltage and temprature monitering
// @Field: TimeUS: Time since system startup
// @Field: MTemp: Temperature
// @Field: MVolt: Voltage
// @Field: MVmin: Voltage min
// @Field: MVmax: Voltage max

// @LoggerMessage: RAD
// @Description: Telemetry radio statistics
// @Field: TimeUS: Time since system startup
// @Field: RSSI: RSSI
// @Field: RemRSSI: RSSI reported from remote radio
// @Field: TxBuf: number of bytes in radio ready to be sent
// @Field: Noise: local noise floor
// @Field: RemNoise: local noise floor reported from remote radio
// @Field: RxErrors: damaged packet count
// @Field: Fixed: fixed damaged packet count

// @LoggerMessage: RALY
// @Description: Rally point information
// @Field: TimeUS: Time since system startup
// @Field: Tot: total number of rally points onboard
// @Field: Seq: this rally point's sequence number
// @Field: Lat: latitude of rally point
// @Field: Lng: longitude of rally point
// @Field: Alt: altitude of rally point
// @Field: Flags: altitude frame flags

// @LoggerMessage: RCI2
// @Description: (More) RC input channels to vehicle
// @Field: TimeUS: Time since system startup
// @Field: C15: channel 15 input
// @Field: C16: channel 16 input
// @Field: OMask: bitmask of RC channels being overridden by mavlink input
// @Field: Flags: bitmask of RC state flags
// @FieldBitmaskEnum: Flags: AP_Logger::RCLoggingFlags

// @LoggerMessage: RCIN
// @Description: RC input channels to vehicle
// @Field: TimeUS: Time since system startup
// @Field: C1: channel 1 input
// @Field: C2: channel 2 input
// @Field: C3: channel 3 input
// @Field: C4: channel 4 input
// @Field: C5: channel 5 input
// @Field: C6: channel 6 input
// @Field: C7: channel 7 input
// @Field: C8: channel 8 input
// @Field: C9: channel 9 input
// @Field: C10: channel 10 input
// @Field: C11: channel 11 input
// @Field: C12: channel 12 input
// @Field: C13: channel 13 input
// @Field: C14: channel 14 input

// @LoggerMessage: RCOU
// @Description: Servo channel output values 1 to 14
// @Field: TimeUS: Time since system startup
// @Field: C1: channel 1 output
// @Field: C2: channel 2 output
// @Field: C3: channel 3 output
// @Field: C4: channel 4 output
// @Field: C5: channel 5 output
// @Field: C6: channel 6 output
// @Field: C7: channel 7 output
// @Field: C8: channel 8 output
// @Field: C9: channel 9 output
// @Field: C10: channel 10 output
// @Field: C11: channel 11 output
// @Field: C12: channel 12 output
// @Field: C13: channel 13 output
// @Field: C14: channel 14 output

// @LoggerMessage: RCO2
// @Description: Servo channel output values 15 to 18
// @Field: TimeUS: Time since system startup
// @Field: C15: channel 15 output
// @Field: C16: channel 16 output
// @Field: C17: channel 17 output
// @Field: C18: channel 18 output

// @LoggerMessage: RCO3
// @Description: Servo channel output values 19 to 32
// @Field: TimeUS: Time since system startup
// @Field: C19: channel 19 output
// @Field: C20: channel 20 output
// @Field: C21: channel 21 output
// @Field: C22: channel 22 output
// @Field: C23: channel 23 output
// @Field: C24: channel 24 output
// @Field: C25: channel 25 output
// @Field: C26: channel 26 output
// @Field: C27: channel 27 output
// @Field: C28: channel 28 output
// @Field: C29: channel 29 output
// @Field: C30: channel 30 output
// @Field: C31: channel 31 output
// @Field: C32: channel 32 output

// @LoggerMessage: RFND
// @Description: Rangefinder sensor information
// @Field: TimeUS: Time since system startup
// @Field: Instance: rangefinder instance number this data is from
// @Field: Dist: Reported distance from sensor
// @Field: Stat: Sensor state
// @FieldValueEnum: Stat: RangeFinder::Status
// @Field: Orient: Sensor orientation
// @FieldValueEnum: Orient: Rotation
// @Field: Quality: Signal quality. -1 means invalid, 0 is no signal, 100 is perfect signal

// @LoggerMessage: RSSI
// @Description: Received Signal Strength Indicator for RC receiver
// @Field: TimeUS: Time since system startup
// @Field: RXRSSI: RSSI
// @Field: RXLQ: RX Link Quality

// @LoggerMessage: SIM
// @Description: SITL simulator state
// @Field: TimeUS: Time since system startup
// @Field: Roll: Simulated roll
// @Field: Pitch: Simulated pitch
// @Field: Yaw: Simulated yaw
// @Field: Alt: Simulated altitude
// @Field: Lat: Simulated latitude
// @Field: Lng: Simulated longitude
// @Field: Q1: Attitude quaternion component 1
// @Field: Q2: Attitude quaternion component 2
// @Field: Q3: Attitude quaternion component 3
// @Field: Q4: Attitude quaternion component 4

// @LoggerMessage: SRTL
// @Description: SmartRTL statistics
// @Field: TimeUS: Time since system startup
// @Field: Active: true if SmartRTL could be used right now
// @Field: NumPts: number of points currently in use
// @Field: MaxPts: maximum number of points that could be used
// @Field: Action: most recent internal action taken by SRTL library
// @FieldValueEnum: Action: AP_SmartRTL::Action
// @Field: N: point associated with most recent action (North component)
// @Field: E: point associated with most recent action (East component)
// @Field: D: point associated with most recent action (Down component)

// @LoggerMessage: TERR
// @Description: Terrain database information
// @Field: TimeUS: Time since system startup
// @Field: Status: Terrain database status
// @FieldValueEnum: Status: AP_Terrain::TerrainStatus
// @Field: Lat: Current vehicle latitude
// @Field: Lng: Current vehicle longitude
// @Field: Spacing: terrain Tile spacing
// @Field: TerrH: current Terrain height
// @Field: CHeight: Vehicle height above terrain
// @Field: Pending: Number of tile requests outstanding
// @Field: Loaded: Number of tiles in memory
// @Field: ROfs: terrain reference offset for arming altitude

// @LoggerMessage: TSYN
// @Description: Time synchronisation response information
// @Field: TimeUS: Time since system startup
// @Field: SysID: system ID this data is for
// @Field: RTT: round trip time for this system

// @LoggerMessage: UNIT
// @Description: Message mapping from single character to SI unit
// @Field: TimeUS: Time since system startup
// @Field: Id: character referenced by FMTU
// @Field: Label: Unit - SI where available

// @LoggerMessage: WENC
// @Description: Wheel encoder measurements
// @Field: TimeUS: Time since system startup
// @Field: Dist0: First wheel distance travelled
// @Field: Qual0: Quality measurement of Dist0
// @Field: Dist1: Second wheel distance travelled
// @Field: Qual1: Quality measurement of Dist1

// @LoggerMessage: WINC
// @Description: Winch
// @Field: TimeUS: Time since system startup
// @Field: Heal: Healthy
// @Field: ThEnd: Reached end of thread
// @Field: Mov: Motor is moving
// @Field: Clut: Clutch is engaged (motor can move freely)
// @Field: Mode: 0 is Relaxed, 1 is Position Control, 2 is Rate Control
// @Field: DLen: Desired Length
// @Field: Len: Estimated Length
// @Field: DRate: Desired Rate
// @Field: Tens: Tension on line
// @Field: Vcc: Voltage to Motor
// @Field: Temp: Motor temperature

// @LoggerMessage: STAK
// @Description: Stack information
// @Field: TimeUS: Time since system startup
// @Field: Id: thread ID
// @Field: Pri: thread priority
// @Field: Total: total stack
// @Field: Free: free stack
// @Field: Name: thread name

// @LoggerMessage: FILE
// @Description: File data
// @Field: FileName: File name
// @Field: Offset: Offset into the file of this block
// @Field: Length: Length of this data block
// @Field: Data: File data of this block

// @LoggerMessage: SCR
// @Description: Scripting runtime stats
// @Field: TimeUS: Time since system startup
// @Field: Name: script name
// @Field: Runtime: run time
// @Field: Total_mem: total memory usage of all scripts
// @Field: Run_mem: run memory usage

// @LoggerMessage: VER
// @Description: Ardupilot version
// @Field: TimeUS: Time since system startup
// @Field: BT: Board type
// @FieldValueEnum: BT: HAL_BOARD
// @Field: BST: Board subtype
// @FieldValueEnum: BST: HAL_BOARD_SUBTYPE
// @Field: Maj: Major version number
// @Field: Min: Minor version number
// @Field: Pat: Patch number
// @Field: FWT: Firmware type
// @Field: GH: Github commit
// @Field: FWS: Firmware version string
// @Field: APJ: Board ID
// @Field: BU: Build vehicle type
// @FieldValueEnum: BU: APM_BUILD
// @Field: FV: Filter version
// @Field: IMI: IOMCU MCU ID
// @Field: ICI: IOMCU CPU ID

// @LoggerMessage: MOTB
// @Description: Motor mixer information
// @Field: TimeUS: Time since system startup
// @Field: LiftMax: Maximum motor compensation gain
// @Field: BatVolt: Ratio between detected battery voltage and maximum battery voltage
// @Field: ThLimit: Throttle limit set due to battery current limitations
// @Field: ThrAvMx: Maximum average throttle that can be used to maintain attitude control, derived from throttle mix params
// @Field: ThrOut: Throttle output
// @Field: FailFlags: bit 0 motor failed, bit 1 motors balanced, should be 2 in normal flight

/**
 * @section message_registration Message Registration System  
 * 
 * @brief Central macro defining all common log message formats for universal vehicle support
 * 
 * @details The LOG_COMMON_STRUCTURES macro contains the complete LogStructure array
 * definitions for all common message types used across all ArduPilot vehicle variants.
 * This macro is included by each vehicle type's logging system to ensure consistent
 * message format registration and parsing capability.
 * 
 * @section registration_architecture Registration Architecture
 * 
 * The registration system uses a hierarchical macro structure:
 * 1. **LOG_COMMON_STRUCTURES**: Universal messages (defined here)
 * 2. **LOG_STRUCTURE_FROM_***: Subsystem-specific messages (from included headers)
 * 3. **Vehicle-Specific Messages**: Added by individual vehicle implementations
 * 
 * @section format_specification Format Specification Components
 * 
 * Each LogStructure entry contains exactly 7 or 8 components:
 * 1. **Message ID**: Enum constant from LogMessages (e.g., LOG_RCIN_MSG)
 * 2. **Structure Size**: sizeof(log_MessageName) including header
 * 3. **Message Name**: 4-character identifier string (e.g., "RCIN")
 * 4. **Format String**: Data type encoding (e.g., "QHHHHHHHHHHHHHH")
 * 5. **Label String**: Comma-separated field names for display
 * 6. **Unit String**: Unit identifiers for each field (references log_Units)
 * 7. **Multiplier String**: Scaling identifiers for each field (references log_Multipliers)
 * 8. **Streaming Flag**: Optional boolean for rate-limiting control
 * 
 * @section format_validation Format Validation Rules
 * 
 * @warning **STRICT VALIDATION REQUIRED**: All format definitions must satisfy:
 * - Format string length MUST equal number of structure fields (excluding header)
 * - Label count MUST equal format string length (comma-separated)
 * - Unit string length MUST equal format string length  
 * - Multiplier string length MUST equal format string length
 * - Structure size MUST exactly match sizeof(log_MessageName)
 * - Message IDs MUST be unique across the entire system
 * 
 * @section compatibility_requirements Compatibility Requirements
 * 
 * @warning **CRITICAL COMPATIBILITY NOTICE**: This macro defines the external
 * binary format for ArduPilot log files. Any changes must maintain complete
 * backward compatibility:
 * 
 * - **Never change existing message IDs** - tools depend on stable ID mapping
 * - **Never modify existing field types or order** - breaks parsing
 * - **Never change message names** - breaks tool recognition  
 * - **Only append new fields to existing messages** - maintain compatibility
 * - **Test with all major analysis tools** before releasing changes
 * 
 * @section subsystem_integration Subsystem Message Integration
 * 
 * The macro includes messages from all major subsystems via LOG_STRUCTURE_FROM_*
 * macros. Each subsystem defines its own message formats in its LogStructure.h:
 * 
 * - **GPS Systems**: LOG_STRUCTURE_FROM_GPS (positioning and navigation data)
 * - **Navigation Filters**: LOG_STRUCTURE_FROM_NAVEKF2/3 (state estimation)  
 * - **Sensor Systems**: LOG_STRUCTURE_FROM_BARO, _BATTMONITOR, etc.
 * - **Control Systems**: LOG_STRUCTURE_FROM_LANDING, _ATTITUDECONTROL
 * - **Communication**: LOG_STRUCTURE_FROM_CANMANAGER (CAN bus data)
 * 
 * @section performance_considerations Performance Impact
 * 
 * The streaming flag (8th parameter) controls rate limiting behavior:
 * - **true**: Message can be throttled during high CPU load or storage constraints
 * - **false**: Message always logged at full rate (safety-critical data)
 * - **omitted**: Defaults to false (no rate limiting)
 * 
 * Critical flight data (attitude, control outputs) should never be rate-limited,
 * while diagnostic data (statistics, health) can be throttled for performance.
 */

// Message registration macro for all boards - defines complete common message format set
#define LOG_COMMON_STRUCTURES \
    { LOG_FORMAT_MSG, sizeof(log_Format), \
      "FMT", "BBnNZ",      "Type,Length,Name,Format,Columns", "-b---", "-----" },    \
    { LOG_UNIT_MSG, sizeof(log_Unit), \
      "UNIT", "QbZ",      "TimeUS,Id,Label", "s--","F--" },    \
    { LOG_FORMAT_UNITS_MSG, sizeof(log_Format_Units), \
      "FMTU", "QBNN",      "TimeUS,FmtType,UnitIds,MultIds","s---", "F---" },   \
    { LOG_MULT_MSG, sizeof(log_Format_Multiplier), \
      "MULT", "Qbd",      "TimeUS,Id,Mult", "s--","F--" },   \
    { LOG_PARAMETER_MSG, sizeof(log_Parameter), \
     "PARM", "QNff",        "TimeUS,Name,Value,Default", "s---", "F---"  },       \
LOG_STRUCTURE_FROM_GPS \
    { LOG_MESSAGE_MSG, sizeof(log_Message), \
      "MSG",  "QZ",     "TimeUS,Message", "s-", "F-"}, \
    { LOG_RCIN_MSG, sizeof(log_RCIN), \
      "RCIN",  "QHHHHHHHHHHHHHH",     "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8,C9,C10,C11,C12,C13,C14", "sYYYYYYYYYYYYYY", "F--------------", true }, \
    { LOG_RCI2_MSG, sizeof(log_RCI2), \
      "RCI2",  "QHHHB",     "TimeUS,C15,C16,OMask,Flags", "sYY--", "F----", true }, \
    { LOG_RCOUT_MSG, sizeof(log_RCOUT), \
      "RCOU",  "QHHHHHHHHHHHHHH",     "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8,C9,C10,C11,C12,C13,C14", "sYYYYYYYYYYYYYY", "F--------------", true  }, \
    { LOG_RCOUT2_MSG, sizeof(log_RCOUT2), \
      "RCO2",  "QHHHH",     "TimeUS,C15,C16,C17,C18", "sYYYY", "F----", true  }, \
    { LOG_RCOUT3_MSG, sizeof(log_RCOUT), \
      "RCO3",  "QHHHHHHHHHHHHHH",     "TimeUS,C19,C20,C21,C22,C23,C24,C25,C26,C27,C28,C29,C30,C31,C32", "sYYYYYYYYYYYYYY", "F--------------", true  }, \
    { LOG_RSSI_MSG, sizeof(log_RSSI), \
      "RSSI",  "Qff",     "TimeUS,RXRSSI,RXLQ", "s-%", "F--", true  }, \
LOG_STRUCTURE_FROM_BARO \
LOG_STRUCTURE_FROM_CANMANAGER \
LOG_STRUCTURE_FROM_PRECLAND \
    { LOG_POWR_MSG, sizeof(log_POWR), \
      "POWR","QffHHB","TimeUS,Vcc,VServo,Flags,AccFlags,Safety", "svv---", "F00---", true }, \
    { LOG_MCU_MSG, sizeof(log_MCU), \
      "MCU","Qffff","TimeUS,MTemp,MVolt,MVmin,MVmax", "sOvvv", "F0000", true }, \
LOG_STRUCTURE_FROM_MISSION \
    { LOG_MAVLINK_COMMAND_MSG, sizeof(log_MAVLink_Command), \
      "MAVC", "QBBBBBHffffiifBB","TimeUS,TS,TC,SS,SC,Fr,Cmd,P1,P2,P3,P4,X,Y,Z,Res,WL", "s---------------", "F---------------" }, \
    { LOG_RADIO_MSG, sizeof(log_Radio), \
      "RAD", "QBBBBBHH", "TimeUS,RSSI,RemRSSI,TxBuf,Noise,RemNoise,RxErrors,Fixed", "s-------", "F-------", true }, \
LOG_STRUCTURE_FROM_CAMERA \
LOG_STRUCTURE_FROM_MOUNT \
    { LOG_ARSP_MSG, sizeof(log_ARSP), "ARSP",  "QBffcffBBffB", "TimeUS,I,Airspeed,DiffPress,Temp,RawPress,Offset,U,H,Hp,TR,Pri", "s#nPOPP-----", "F-00B00-----", true }, \
    LOG_STRUCTURE_FROM_BATTMONITOR \
    { LOG_MAG_MSG, sizeof(log_MAG), \
      "MAG", "QBhhhhhhhhhBI",    "TimeUS,I,MagX,MagY,MagZ,OfsX,OfsY,OfsZ,MOX,MOY,MOZ,Health,S", "s#GGGGGGGGG-s", "F-CCCCCCCCC-F", true }, \
    { LOG_MODE_MSG, sizeof(log_Mode), \
      "MODE", "QMBB",         "TimeUS,Mode,ModeNum,Rsn", "s---", "F---" }, \
    { LOG_RFND_MSG, sizeof(log_RFND), \
      "RFND", "QBfBBb", "TimeUS,Instance,Dist,Stat,Orient,Quality", "s#m--%", "F-0---", true }, \
    { LOG_DMS_MSG, sizeof(log_DMS), \
      "DMS", "QIIIIBBBBBBBBB",         "TimeUS,N,Dp,RT,RS,Fa,Fmn,Fmx,Pa,Pmn,Pmx,Sa,Smn,Smx", "s-------------", "F-------------" }, \
    LOG_STRUCTURE_FROM_BEACON                                       \
    LOG_STRUCTURE_FROM_PROXIMITY                                    \
    { LOG_PERFORMANCE_MSG, sizeof(log_Performance),                     \
      "PM",  "QHHHIIHHIIIIIIQ", "TimeUS,LR,NLon,NL,MaxT,Mem,Load,ErrL,InE,ErC,SPIC,I2CC,I2CI,Ex,R", "sz---b%------ss", "F----0A------FF" }, \
    { LOG_SRTL_MSG, sizeof(log_SRTL), \
      "SRTL", "QBHHBfff", "TimeUS,Active,NumPts,MaxPts,Action,N,E,D", "s----mmm", "F----000" }, \
LOG_STRUCTURE_FROM_AVOIDANCE \
    { LOG_SIMSTATE_MSG, sizeof(log_AHRS), \
      "SIM","QccCfLLffff","TimeUS,Roll,Pitch,Yaw,Alt,Lat,Lng,Q1,Q2,Q3,Q4", "sddhmDU----", "FBBB0GG0000", true }, \
    { LOG_TERRAIN_MSG, sizeof(log_TERRAIN), \
      "TERR","QBLLHffHHf","TimeUS,Status,Lat,Lng,Spacing,TerrH,CHeight,Pending,Loaded,ROfs", "s-DU-mm--m", "F-GG-00--0", true }, \
LOG_STRUCTURE_FROM_ESC_TELEM \
LOG_STRUCTURE_FROM_SERVO_TELEM \
    { LOG_PIDR_MSG, sizeof(log_PID), \
      "PIDR", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS, true },  \
    { LOG_PIDP_MSG, sizeof(log_PID), \
      "PIDP", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true }, \
    { LOG_PIDY_MSG, sizeof(log_PID), \
      "PIDY", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true }, \
    { LOG_PIDA_MSG, sizeof(log_PID), \
      "PIDA", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true }, \
    { LOG_PIDS_MSG, sizeof(log_PID), \
      "PIDS", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true }, \
    { LOG_PIDN_MSG, sizeof(log_PID), \
      "PIDN", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true }, \
    { LOG_PIDE_MSG, sizeof(log_PID), \
      "PIDE", PID_FMT,  PID_LABELS, PID_UNITS, PID_MULTS , true }, \
LOG_STRUCTURE_FROM_LANDING \
LOG_STRUCTURE_FROM_INERTIALSENSOR \
LOG_STRUCTURE_FROM_DAL \
LOG_STRUCTURE_FROM_NAVEKF2 \
LOG_STRUCTURE_FROM_NAVEKF3 \
LOG_STRUCTURE_FROM_NAVEKF \
LOG_STRUCTURE_FROM_AHRS \
LOG_STRUCTURE_FROM_HAL_CHIBIOS \
LOG_STRUCTURE_FROM_HAL \
LOG_STRUCTURE_FROM_RPM \
LOG_STRUCTURE_FROM_FENCE \
    { LOG_DF_FILE_STATS, sizeof(log_DSF), \
      "DSF", "QIHIIII", "TimeUS,Dp,Blk,Bytes,FMn,FMx,FAv", "s--b---", "F--0---" }, \
    { LOG_RALLY_MSG, sizeof(log_Rally), \
      "RALY", "QBBLLhB", "TimeUS,Tot,Seq,Lat,Lng,Alt,Flags", "s--DUm-", "F--GGB-" },  \
    { LOG_MAV_MSG, sizeof(log_MAV),   \
      "MAV", "QBHHHBHHI",   "TimeUS,chan,txp,rxp,rxdp,flags,ss,tf,mgs", "s#----s-s", "F-000-C-C" },   \
LOG_STRUCTURE_FROM_VISUALODOM \
    { LOG_OPTFLOW_MSG, sizeof(log_Optflow), \
      "OF",   "QBffff",   "TimeUS,Qual,flowX,flowY,bodyX,bodyY", "s-EEEE", "F-0000" , true }, \
    { LOG_WHEELENCODER_MSG, sizeof(log_WheelEncoder), \
      "WENC",  "Qfbfb", "TimeUS,Dist0,Qual0,Dist1,Qual1", "sm-m-", "F0-0-" , true }, \
    { LOG_ADSB_MSG, sizeof(log_ADSB), \
      "ADSB",  "QIiiiHHhH", "TimeUS,ICAO_address,Lat,Lng,Alt,Heading,Hor_vel,Ver_vel,Squark", "s-DUmhnn-", "F-GGCBCC-" }, \
    { LOG_EVENT_MSG, sizeof(log_Event), \
      "EV",   "QB",           "TimeUS,Id", "s-", "F-" }, \
    { LOG_ARM_DISARM_MSG, sizeof(log_Arm_Disarm), \
      "ARM", "QBIBB", "TimeUS,ArmState,ArmChecks,Forced,Method", "s----", "F----" }, \
    { LOG_ERROR_MSG, sizeof(log_Error), \
      "ERR",   "QBB",         "TimeUS,Subsys,ECode", "s--", "F--" }, \
    { LOG_WINCH_MSG, sizeof(log_Winch), \
      "WINC", "QBBBBBfffHfb", "TimeUS,Heal,ThEnd,Mov,Clut,Mode,DLen,Len,DRate,Tens,Vcc,Temp", "s-----mmn?vO", "F-----000000" }, \
    LOG_STRUCTURE_FROM_AC_ATTITUDECONTROL,                              \
    { LOG_STAK_MSG, sizeof(log_STAK), \
      "STAK", "QBBHHN", "TimeUS,Id,Pri,Total,Free,Name", "s#----", "F-----", true }, \
    { LOG_FILE_MSG, sizeof(log_File), \
      "FILE",   "NIBZ",       "FileName,Offset,Length,Data", "----", "----" }, \
LOG_STRUCTURE_FROM_AIS \
    { LOG_SCRIPTING_MSG, sizeof(log_Scripting), \
      "SCR",   "QNIii", "TimeUS,Name,Runtime,Total_mem,Run_mem", "s#sbb", "F-F--", true }, \
    { LOG_VER_MSG, sizeof(log_VER), \
      "VER",   "QBHBBBBIZHBBII", "TimeUS,BT,BST,Maj,Min,Pat,FWT,GH,FWS,APJ,BU,FV,IMI,ICI", "s-------------", "F-------------", false }, \
    { LOG_MOTBATT_MSG, sizeof(log_MotBatt), \
      "MOTB", "QfffffB",  "TimeUS,LiftMax,BatVolt,ThLimit,ThrAvMx,ThrOut,FailFlags", "s------", "F------" , true }

/**
 * @section message_id_allocation Message ID Allocation Strategy
 * 
 * @brief Systematic allocation of numeric message identifiers across the ArduPilot ecosystem
 * 
 * @details The message ID space (0-255) is carefully partitioned to prevent conflicts
 * between vehicle-specific messages and common system messages while providing room
 * for future expansion.
 * 
 * @section id_ranges ID Range Allocation
 * 
 * - **IDs 0-31**: Reserved for vehicle-specific messages (Copter, Plane, Rover, etc.)
 * - **IDs 32-127**: Common messages shared across all vehicle types  
 * - **ID 128**: FORMAT message (fixed, critical for self-describing logs)
 * - **IDs 129-254**: Extended common messages and subsystem-specific messages
 * - **ID 255**: Reserved for future expansion
 * 
 * @warning **ID STABILITY CRITICAL**: Message IDs are part of the binary file format
 * and must never be changed once assigned. Ground stations, analysis tools, and
 * archived log files all depend on stable ID-to-message-type mapping.
 */

/**
 * @enum LogMessages
 * @brief Comprehensive enumeration of all log message type identifiers
 * 
 * @details This enum defines the complete set of message type IDs used throughout
 * the ArduPilot logging system. Each message type has a unique numeric identifier
 * that appears in the binary log file header and enables message type recognition.
 * 
 * @section enum_organization Enum Organization and Ranges
 * 
 * The enum is organized in logical groups corresponding to system functionality:
 * 1. **Core System Messages** (32-50): Parameters, formats, units, basic I/O
 * 2. **Sensor Messages** (51-100): IMU, GPS, barometer, compass, etc.
 * 3. **Control Messages** (101-150): PIDs, attitude control, navigation
 * 4. **Communication Messages** (151-200): MAVLink, telemetry, radio
 * 5. **Safety Messages** (201-250): Fencing, avoidance, failsafe systems
 * 
 * @section id_assignment ID Assignment Rules
 * 
 * @warning **CRITICAL ASSIGNMENT RULES**:
 * - **Never reuse IDs**: Once assigned, an ID is permanently allocated
 * - **Sequential allocation**: Use next available ID in the appropriate range
 * - **Document changes**: All ID assignments must be documented and reviewed
 * - **Test compatibility**: Verify with major analysis tools before release
 * - **Coordinate with subsystems**: Ensure no conflicts with subsystem IDs
 * 
 * @section special_ids Special Message IDs
 * 
 * - **LOG_FORMAT_MSG (128)**: Fixed ID for format definition messages
 * - **LOG_MODE_MSG**: Used as duplicate detection boundary marker
 * - **_LOG_LAST_MSG_**: Sentinel value for validation (must be < 255)
 * 
 * @note The LOG_IDS_FROM_* entries represent ranges allocated to specific
 * subsystems. The actual ID values are defined in the respective subsystem
 * LogStructure.h files and included via enum expansion.
 */
enum LogMessages : uint8_t {
    // **Core System Messages (32-50)** - Universal system functionality
    LOG_PARAMETER_MSG = 32,              ///< Parameter values and defaults (PARM message)
    LOG_IDS_FROM_NAVEKF2,                ///< EKF2 navigation filter message ID range
    LOG_IDS_FROM_NAVEKF3,                ///< EKF3 navigation filter message ID range  
    LOG_MESSAGE_MSG,                     ///< Text messages and status information (MSG)
    LOG_RCIN_MSG,                        ///< RC receiver input channels 1-14 (RCIN)
    LOG_RCI2_MSG,                        ///< RC receiver input channels 15-16 plus metadata (RCI2)
    LOG_RCOUT_MSG,                       ///< Servo/motor output channels 1-14 (RCOU)
    LOG_RSSI_MSG,                        ///< RC receiver signal strength indicator (RSSI)
    LOG_IDS_FROM_BARO,
    LOG_IDS_FROM_CANMANAGER,
    LOG_POWR_MSG,
    LOG_MCU_MSG,
    LOG_IDS_FROM_AHRS,
    LOG_SIMSTATE_MSG,
    LOG_MAVLINK_COMMAND_MSG,
    LOG_RADIO_MSG,
    LOG_ATRP_MSG,
    LOG_IDS_FROM_CAMERA,
    LOG_IDS_FROM_MOUNT,
    LOG_TERRAIN_MSG,
    LOG_IDS_FROM_SERVO_TELEM,
    LOG_IDS_FROM_ESC_TELEM,
    LOG_IDS_FROM_BATTMONITOR,
    LOG_IDS_FROM_HAL_CHIBIOS,
    LOG_IDS_FROM_MISSION,

    LOG_IDS_FROM_GPS,

    LOG_PIDR_MSG,
    LOG_PIDP_MSG,
    LOG_PIDY_MSG,
    LOG_PIDA_MSG,
    LOG_PIDS_MSG,
    LOG_PIDN_MSG,
    LOG_PIDE_MSG,
    LOG_IDS_FROM_LANDING,
    LOG_MAG_MSG,
    LOG_ARSP_MSG,
    LOG_IDS_FROM_RPM,
    LOG_RFND_MSG,
    LOG_DMS_MSG,
    LOG_FORMAT_UNITS_MSG,
    LOG_UNIT_MSG,
    LOG_MULT_MSG,
    LOG_RALLY_MSG,

    // **Duplicate Detection Boundary** - Critical for validation system
    LOG_MODE_MSG,                        ///< Vehicle control mode information - duplicate detection marker

    /**
     * @brief Format definition message - FIXED ID for self-describing log system
     * 
     * @details LOG_FORMAT_MSG has a fixed ID of 128 that cannot be changed as it
     * defines the format metadata system itself. All log parsers expect format
     * definitions to use this specific ID for bootstrap parsing.
     * 
     * @warning **ABSOLUTELY FIXED**: This ID is hardcoded in every log analysis
     * tool and changing it would break all existing software. ID 128 is reserved
     * permanently for format definition messages.
     */
    LOG_FORMAT_MSG = 128,                ///< Format definition messages (FMT) - NEVER CHANGE THIS ID

    LOG_IDS_FROM_DAL,
    LOG_IDS_FROM_INERTIALSENSOR,

    LOG_IDS_FROM_VISUALODOM,
    LOG_IDS_FROM_AVOIDANCE,
    LOG_IDS_FROM_BEACON,
    LOG_IDS_FROM_PROXIMITY,
    LOG_DF_FILE_STATS,
    LOG_SRTL_MSG,
    LOG_PERFORMANCE_MSG,
    LOG_OPTFLOW_MSG,
    LOG_EVENT_MSG,
    LOG_WHEELENCODER_MSG,
    LOG_MAV_MSG,
    LOG_ERROR_MSG,
    LOG_ADSB_MSG,
    LOG_ARM_DISARM_MSG,
    LOG_WINCH_MSG,
    LOG_IDS_FROM_AC_ATTITUDECONTROL,
    LOG_IDS_FROM_PRECLAND,
    LOG_IDS_FROM_AIS,
    LOG_STAK_MSG,
    LOG_FILE_MSG,
    LOG_SCRIPTING_MSG,
    LOG_VIDEO_STABILISATION_MSG,
    LOG_MOTBATT_MSG,
    LOG_VER_MSG,
    LOG_RCOUT2_MSG,
    LOG_RCOUT3_MSG,
    LOG_IDS_FROM_FENCE,
    LOG_IDS_FROM_HAL,

    _LOG_LAST_MSG_
};

/**
 * @section format_validation Compile-Time Format Validation System
 * 
 * @brief Compile-time assertions ensuring message format consistency and ID space integrity
 * 
 * @details These static assertions provide compile-time validation of the message
 * format system to prevent errors that would break log file compatibility or
 * parsing functionality.
 * 
 * @section validation_rules Validation Rules and Rationale
 * 
 * 1. **ID Space Limit**: Ensures total message count stays within 8-bit range (0-254)
 * 2. **Duplicate Detection**: Prevents accidental ID reuse through boundary checking
 * 3. **Future Expansion**: Reserves ID 255 for potential protocol extensions
 * 
 * @warning **COMPILE-TIME SAFETY NET**: These assertions catch format system
 * errors at build time before they can affect deployed systems or break log
 * file compatibility. If any assertion fails, the format definitions must be
 * reviewed and corrected before proceeding.
 */

/**
 * @brief Reserve ID #255 for future protocol expansion and compatibility extensions
 * 
 * @details ID 255 is specifically reserved for potential future use in protocol
 * extensions, escape sequences, or compatibility mechanisms. This ensures we
 * maintain room for critical system enhancements without breaking existing systems.
 */
// Message ID #255 reserved for future expansion and protocol enhancements

/**
 * @brief Validate that total message count stays within valid ID range (0-254)
 * 
 * @details Ensures the message enumeration doesn't exceed the 8-bit message ID
 * space available in the log file format. Prevents ID overflow that would cause
 * undefined behavior in log parsing and message identification.
 */
static_assert(_LOG_LAST_MSG_ < 255, "Too many message formats - exceeds 8-bit ID space");

/**
 * @brief Validate message ID allocation prevents duplicate assignments
 * 
 * @details Ensures the duplicate detection boundary (LOG_MODE_MSG) remains below
 * the format message ID (128), preventing accidental ID conflicts that could
 * cause message parsing errors or format system failures.
 */  
static_assert(LOG_MODE_MSG < 128, "Duplicate message format IDs - boundary validation failed");
