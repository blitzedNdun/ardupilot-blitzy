/**
 * @file LogStructure.h
 * @brief HAL logging structure integration for ArduPilot Hardware Abstraction Layer
 * 
 * @details This header file defines logging structures and macros that integrate
 *          HAL-specific data collection with the ArduPilot Logger subsystem.
 *          It provides standardized log message definitions for hardware-layer
 *          statistics and telemetry data that need to be captured during flight
 *          operations for analysis and debugging purposes.
 * 
 *          The logging integration follows the ArduPilot binary log format
 *          specification, ensuring compatibility with ground control stations
 *          and analysis tools like Mission Planner, MAVExplorer, and Flight Review.
 * 
 * @note All log structures defined here must comply with the PACKED attribute
 *       requirements and maintain binary compatibility across firmware versions.
 * 
 * @warning Modifications to log structure field ordering or data types will
 *          break compatibility with existing log analysis tools and should be
 *          avoided unless absolutely necessary for critical functionality.
 * 
 * @author ArduPilot Development Team
 * @see AP_Logger/LogStructure.h for core logging infrastructure
 * @see UARTDriver.h for UART statistics data sources
 */

#pragma once

#include <AP_Logger/LogStructure.h>
#include "UARTDriver.h"

/**
 * @brief HAL-specific log message identifiers for integration with AP_Logger
 * 
 * @details This macro defines all log message identifiers that originate from
 *          the Hardware Abstraction Layer and need to be registered with the
 *          main logging subsystem. These IDs are used by the AP_Logger system
 *          to identify and route HAL-generated log messages to appropriate
 *          storage backends (DataFlash, SD card, MAVLink streaming).
 * 
 *          The macro is designed to be included in the main log ID enumeration
 *          within AP_Logger, ensuring that HAL log messages receive unique
 *          identifiers that don't conflict with vehicle-specific or library-
 *          specific log messages.
 * 
 * @note When adding new HAL log message types, they must be appended to this
 *       macro definition to maintain compatibility with existing log parsers.
 *       Each new message type also requires a corresponding entry in the
 *       LOG_STRUCTURE_FROM_HAL macro.
 * 
 * @warning Do not modify the order of existing entries as this will break
 *          compatibility with log analysis tools that depend on stable message
 *          ID assignments across firmware versions.
 * 
 * @see LOG_STRUCTURE_FROM_HAL for corresponding structure definitions
 * @see AP_Logger/LogStructure.h for main log ID enumeration integration
 */
#define LOG_IDS_FROM_HAL \
    LOG_UART_MSG

/**
 * @brief UART interface statistics logging structure for HAL telemetry
 * 
 * @details This packed structure captures comprehensive statistics from UART
 *          interfaces managed by the Hardware Abstraction Layer. It provides
 *          critical telemetry data for monitoring communication link health,
 *          identifying data bottlenecks, and diagnosing serial port issues
 *          during flight operations.
 * 
 *          The structure follows the ArduPilot binary log format specification
 *          with microsecond timestamp precision and floating-point data rates
 *          measured in bytes per second. This enables precise analysis of
 *          communication patterns and performance characteristics across
 *          different UART instances (telemetry radios, GPS, companion computers).
 * 
 * @note Data rates are calculated as rolling averages over a configurable
 *       time window to provide stable measurements while maintaining
 *       responsiveness to changing conditions.
 * 
 * @warning The rx_drop_rate field indicates data loss and should be monitored
 *          for non-zero values that may indicate buffer overruns, baud rate
 *          mismatches, or insufficient processing capacity.
 * 
 * @see UARTDriver class for data source implementation
 * @see HAL_UART_STATS_ENABLED for conditional compilation control
 */
// @LoggerMessage: UART
// @Description: UART stats
// @Field: TimeUS: Time since system startup
// @Field: I: instance
// @Field: Tx: transmitted data rate bytes per second
// @Field: Rx: received data rate bytes per second, this is all incoming data, it may not all be processed by the driver using this port.
// @Field: RxDp: Data rate of dropped received bytes, ideally should be 0. This is the difference between the received data rate and the processed data rate.
struct PACKED log_UART {
    LOG_PACKET_HEADER;          /**< @brief Standard log packet header with message type and flags */
    uint64_t time_us;          /**< @brief Microsecond timestamp since system startup for precise timing correlation */
    uint8_t instance;          /**< @brief UART instance identifier (0-255) for multi-port systems */
    float tx_rate;             /**< @brief Transmit data rate in bytes per second, averaged over sampling window */
    float rx_rate;             /**< @brief Receive data rate in bytes per second, includes all incoming data */
    float rx_drop_rate;        /**< @brief Dropped receive data rate in bytes per second, indicates buffer overruns */
};

/**
 * @brief HAL log structure definitions for AP_Logger integration
 * 
 * @details This macro provides the complete structure definitions required by
 *          the AP_Logger subsystem to properly handle HAL-originated log messages.
 *          Each entry defines the binary packet format, field names, data types,
 *          units, and multipliers necessary for log parsing and analysis tools.
 * 
 *          The structure definition array format follows the ArduPilot logging
 *          specification:
 *          - Message ID: Unique log message identifier (LOG_UART_MSG)
 *          - Size: Binary packet size in bytes for validation
 *          - Name: Human-readable message name for analysis tools
 *          - Format: Data type specification string using AP_Logger format codes
 *          - Labels: Comma-separated field names for parsing and display
 *          - Units: Unit specification for each field using standard codes
 *          - Multipliers: Scaling factors for display and analysis
 * 
 * @note Format string codes used:
 *       - 'Q': uint64_t (8 bytes) for microsecond timestamps
 *       - 'B': uint8_t (1 byte) for instance identifiers
 *       - 'f': float (4 bytes) for data rate measurements
 * 
 * @note Unit codes used:
 *       - 's': seconds for timestamp fields
 *       - '#': dimensionless for instance numbers
 *       - 'B': bytes per second for data rates
 * 
 * @note Multiplier codes used:
 *       - 'F': No scaling (1.0 multiplier) - raw float values
 *       - '-': No multiplier applicable for non-numeric fields
 * 
 * @warning Modifying the format string, field order, or data types will break
 *          compatibility with existing log analysis tools. Changes should only
 *          be made when adding new message types, never when modifying existing ones.
 * 
 * @warning The conditional compilation ensures that log structures are only
 *          defined when the corresponding HAL features are enabled, preventing
 *          unused log message registration and reducing memory footprint.
 * 
 * @see AP_Logger/LogStructure.h for format code definitions and logging infrastructure
 * @see log_UART structure for corresponding data layout
 */
#if HAL_UART_STATS_ENABLED
/**
 * @brief Conditional compilation block for HAL log structure registration
 * 
 * @details This conditional block ensures that HAL log structures are only
 *          registered with the logging system when the corresponding HAL
 *          features are enabled at compile time. This approach prevents
 *          memory allocation for unused log message types and maintains
 *          optimal performance on resource-constrained flight controllers.
 * 
 * @note HAL_UART_STATS_ENABLED is defined in UARTDriver.h and controls
 *       whether UART statistics collection and logging is active for the
 *       current hardware platform and configuration.
 */
#define LOG_STRUCTURE_FROM_HAL                          \
    { LOG_UART_MSG, sizeof(log_UART),                   \
      "UART","QBfff","TimeUS,I,Tx,Rx,RxDp", "s#BBB", "F----" },
#else
/**
 * @brief Empty macro definition when HAL logging is disabled
 * 
 * @details When HAL_UART_STATS_ENABLED is not defined or set to 0, this
 *          empty macro ensures that no HAL log structures are registered
 *          with the logging system, reducing memory usage and eliminating
 *          processing overhead for unused functionality.
 * 
 * @note This conditional compilation approach is essential for embedded
 *       systems where memory and processing resources are limited and
 *       must be allocated efficiently based on actual feature usage.
 */
#define LOG_STRUCTURE_FROM_HAL
#endif
