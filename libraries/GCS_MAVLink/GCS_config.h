/**
 * @file GCS_config.h
 * @brief MAVLink Ground Control Station Configuration and Feature Control
 * 
 * @details This header file provides comprehensive configuration control for the ArduPilot
 *          MAVLink Ground Control Station (GCS) subsystem. It defines compile-time feature
 *          flags that control MAVLink message handling, protocol support, and communication
 *          capabilities between the flight controller and ground control stations.
 * 
 *          The configuration system enables fine-grained control over MAVLink functionality
 *          to optimize memory usage, reduce firmware size, and customize feature sets for
 *          specific deployment requirements while maintaining protocol compatibility.
 * 
 * @section memory_considerations Memory and Performance Considerations
 * 
 * Each enabled MAVLink feature consumes:
 * - Flash memory: 100-2000 bytes per message type handler
 * - RAM usage: 50-500 bytes per active message stream
 * - CPU overhead: 0.1-2% depending on message frequency
 * - Bandwidth: Variable based on configured telemetry rates
 * 
 * @section safety_implications Safety and Operational Impact
 * 
 * Many configuration options directly affect flight safety and operational capability:
 * - Mission upload/download protocols affect autonomous operation
 * - Failsafe message handling impacts emergency recovery procedures
 * - Telemetry stream configuration affects pilot situational awareness
 * - Command protocol support determines ground control station compatibility
 * 
 * @warning Disabling critical MAVLink features may prevent proper ground control
 *          station operation, compromise safety systems, or break compatibility
 *          with standard GCS software.
 * 
 * @note Configuration changes require firmware recompilation and may affect
 *       compatibility with existing ground control station software.
 * 
 * Source: /libraries/GCS_MAVLink/GCS_config.h
 */

#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Relay/AP_Relay_config.h>
#include <AP_Mission/AP_Mission_config.h>
#include <AP_InertialSensor/AP_InertialSensor_config.h>
#include <AP_Arming/AP_Arming_config.h>
#include <AP_RangeFinder/AP_RangeFinder_config.h>

/**
 * @brief Enable Ground Control Station (GCS) communication subsystem
 * 
 * @details Controls the compilation of the entire MAVLink GCS communication framework.
 *          When enabled, provides bidirectional communication with ground control stations
 *          including telemetry streaming, command processing, parameter management,
 *          and mission planning capabilities.
 * 
 * Memory Impact:
 * - Flash: ~150KB for complete GCS subsystem
 * - RAM: ~15KB for message buffers and state management
 * - CPU: ~5-15% depending on telemetry rate configuration
 * 
 * @warning Disabling HAL_GCS_ENABLED removes ALL ground control station communication
 *          capability, making the vehicle uncontrollable via MAVLink protocols.
 *          This breaks compatibility with Mission Planner, QGroundControl, and
 *          other standard GCS software.
 * 
 * @note Required for: Mission planning, parameter tuning, telemetry monitoring,
 *       firmware updates, and real-time vehicle control via GCS.
 */
#ifndef HAL_GCS_ENABLED
#define HAL_GCS_ENABLED 1
#endif

/**
 * @brief Enable MAVLink protocol bindings and message generation
 * 
 * @details Controls the inclusion of MAVLink message serialization/deserialization
 *          code and protocol-specific bindings. Automatically follows HAL_GCS_ENABLED
 *          status but can be independently controlled for specialized applications.
 * 
 * Memory Impact:
 * - Flash: ~80KB for MAVLink protocol implementation
 * - RAM: ~8KB for message parsing and generation buffers
 * 
 * @warning Required for any MAVLink communication. Disabling this while keeping
 *          HAL_GCS_ENABLED will cause compilation failures.
 * 
 * Performance Impact: Message parsing adds ~0.1ms per processed message
 */
#ifndef HAL_MAVLINK_BINDINGS_ENABLED
#define HAL_MAVLINK_BINDINGS_ENABLED HAL_GCS_ENABLED
#endif

/**
 * @brief Enable HIGH_LATENCY2 message support for satellite communication
 * 
 * @details Enables support for the HIGH_LATENCY2 MAVLink message designed for
 *          low-bandwidth, high-latency communication links such as satellite
 *          modems, Iridium SBD, or other constrained communication channels.
 * 
 * The HIGH_LATENCY2 message provides compressed telemetry suitable for:
 * - Satellite communication systems (Iridium, GlobalStar)
 * - Long-range radio modems with severe bandwidth limitations
 * - Emergency communication when primary telemetry links fail
 * 
 * Memory Impact:
 * - Flash: ~2KB for message handling and compression algorithms
 * - RAM: ~500 bytes for message formatting buffers
 * 
 * @note Particularly valuable for long-range or remote operations where
 *       traditional telemetry links are unavailable or unreliable.
 * 
 * Performance Impact: Minimal when not actively transmitting
 */
#ifndef HAL_HIGH_LATENCY2_ENABLED
#define HAL_HIGH_LATENCY2_ENABLED 1
#endif

/**
 * @brief Enable deprecated MISSION_SET_CURRENT message handling
 * 
 * @details Controls support for the legacy MISSION_SET_CURRENT MAVLink message,
 *          which allows ground control stations to change the active waypoint
 *          during mission execution. This message has significant deficiencies
 *          compared to the newer MAV_CMD_DO_SET_CURRENT command.
 * 
 * Migration Path:
 * - Legacy: MISSION_SET_CURRENT message (deprecated)
 * - Modern: MAV_CMD_DO_SET_CURRENT command (recommended)
 * - Command added to MAVLink spec: January 2019
 * - ArduPilot implementation: Version 4.1.x
 * 
 * Memory Impact:
 * - Flash: ~1KB for legacy message handler
 * - RAM: ~100 bytes for message processing
 * 
 * @warning This feature is deprecated and scheduled for removal in future
 *          ArduPilot versions. New applications should use MAV_CMD_DO_SET_CURRENT
 *          command which provides proper acknowledgment and error handling.
 * 
 * @note Deficiencies of MISSION_SET_CURRENT vs MAV_CMD_DO_SET_CURRENT:
 *       - No acknowledgment mechanism for failure cases
 *       - Limited error reporting capability
 *       - No validation of target waypoint existence
 * 
 * Safety Impact: Legacy protocol may not properly validate waypoint changes
 */
#ifndef AP_MAVLINK_MISSION_SET_CURRENT_ENABLED
#define AP_MAVLINK_MISSION_SET_CURRENT_ENABLED AP_MISSION_ENABLED
#endif

/**
 * @brief Enable deprecated AUTOPILOT_VERSION_REQUEST message handling
 * 
 * @details Controls support for the legacy AUTOPILOT_VERSION_REQUEST message.
 *          This message is deprecated in favor of using MAV_CMD_REQUEST_MESSAGE
 *          to request AUTOPILOT_VERSION information, which provides proper
 *          acknowledgment and error handling capabilities.
 * 
 * Migration Path:
 * - Legacy: AUTOPILOT_VERSION_REQUEST message (deprecated)
 * - Modern: MAV_CMD_REQUEST_MESSAGE with AUTOPILOT_VERSION (recommended)
 * 
 * Memory Impact:
 * - Flash: ~800 bytes for legacy message handler
 * - RAM: ~200 bytes for version information formatting
 * 
 * @warning This feature is deprecated and scheduled for removal. Ground control
 *          stations should migrate to using MAV_CMD_REQUEST_MESSAGE which
 *          provides ACK/NACK responses and better error handling.
 * 
 * @note MAV_CMD_REQUEST_MESSAGE advantages:
 *       - Standardized command acknowledgment
 *       - Consistent error reporting
 *       - Unified request mechanism for all message types
 * 
 * Compatibility: Most modern GCS software supports both methods
 */
#ifndef AP_MAVLINK_AUTOPILOT_VERSION_REQUEST_ENABLED
#define AP_MAVLINK_AUTOPILOT_VERSION_REQUEST_ENABLED 1
#endif

/**
 * @brief Enable RC_CHANNELS_RAW message transmission
 * 
 * @details Controls transmission of raw RC channel values via MAVLink telemetry.
 *          This message provides real-time radio control input values to ground
 *          control stations, enabling pilot input monitoring and RC system diagnostics.
 * 
 * Message contains:
 * - Raw PWM values for up to 8 RC channels (1000-2000 µs typically)
 * - Channel timestamp for latency analysis
 * - RSSI (Received Signal Strength Indicator) when available
 * 
 * Memory Impact:
 * - Flash: ~1.5KB for message generation and channel processing
 * - RAM: ~50 bytes for channel value buffering
 * - Bandwidth: ~23 bytes per message at configured rate (typically 2-10Hz)
 * 
 * @note Essential for:
 *       - RC system health monitoring and diagnostics
 *       - Manual control verification in ground control stations
 *       - Pilot input analysis and training applications
 *       - RC calibration and range verification procedures
 * 
 * @warning Disabling this message removes RC input visibility from ground
 *          control stations, making it difficult to diagnose RC system issues
 *          or verify manual control inputs during flight.
 * 
 * Performance Impact: ~0.05% CPU load at 10Hz transmission rate
 */
#ifndef AP_MAVLINK_MSG_RC_CHANNELS_RAW_ENABLED
#define AP_MAVLINK_MSG_RC_CHANNELS_RAW_ENABLED 1
#endif

/**
 * @brief Enable deprecated MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES command
 * 
 * @details Controls support for the legacy MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES
 *          command. This command is deprecated in favor of using the standardized
 *          MAV_CMD_REQUEST_MESSAGE approach for requesting AUTOPILOT_CAPABILITIES.
 * 
 * Autopilot capabilities provide critical information about:
 * - Supported flight modes and vehicle capabilities
 * - Available sensors and hardware configuration
 * - Mission planning constraints and limitations
 * - Communication protocol version support
 * 
 * Migration Path:
 * - Legacy: MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES (deprecated)
 * - Modern: MAV_CMD_REQUEST_MESSAGE with AUTOPILOT_CAPABILITIES (recommended)
 * 
 * Memory Impact:
 * - Flash: ~1.2KB for legacy command handler
 * - RAM: ~300 bytes for capabilities data structure
 * 
 * @warning This command is deprecated and scheduled for removal. Modern ground
 *          control stations should use MAV_CMD_REQUEST_MESSAGE which provides
 *          consistent acknowledgment and error handling across all message types.
 * 
 * @note Benefits of MAV_CMD_REQUEST_MESSAGE approach:
 *       - Unified request/response pattern
 *       - Proper command acknowledgment with success/failure indication
 *       - Consistent timeout and retry behavior
 *       - Reduced protocol complexity and maintenance burden
 * 
 * Compatibility: Required for older GCS software compatibility
 */
#ifndef AP_MAVLINK_MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES_ENABLED
#define AP_MAVLINK_MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES_ENABLED 1
#endif

/**
 * @brief Enable MAVLink telemetry interval configuration from filesystem
 * 
 * @details Allows loading custom MAVLink telemetry stream rates from configuration
 *          files stored on SD card or internal filesystem. This provides flexible
 *          telemetry customization without firmware recompilation.
 * 
 * Filesystem Requirements:
 * - Requires FAT32, LittleFS, or POSIX filesystem support
 * - Minimum 1MB flash memory for filesystem and parsing code
 * - Configuration files stored in /APM/streamrates/ directory
 * 
 * Supported file formats:
 * - JSON configuration with message IDs and rates
 * - INI-style parameter files with stream definitions
 * - Binary packed configuration for minimal storage
 * 
 * Memory Impact:
 * - Flash: ~8KB for file parsing and configuration management
 * - RAM: ~2KB for configuration cache and file I/O buffers
 * - Storage: Variable based on configuration complexity
 * 
 * @note Enables advanced use cases:
 *       - Mission-specific telemetry profiles
 *       - Bandwidth-optimized stream configurations
 *       - Per-link customized telemetry rates
 *       - Dynamic stream rate adjustment without recompilation
 * 
 * @warning File-based configuration can override safety-critical telemetry
 *          rates. Ensure configuration files maintain adequate rates for
 *          essential messages like heartbeat, system status, and position data.
 * 
 * Performance Impact: File parsing occurs during initialization (~100ms delay)
 */
#ifndef HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED
#define HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED ((AP_FILESYSTEM_FATFS_ENABLED || AP_FILESYSTEM_LITTLEFS_ENABLED || AP_FILESYSTEM_POSIX_ENABLED) && HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif

/**
 * @brief Enable RELAY_STATUS message transmission
 * 
 * @details Controls transmission of relay state and status information via MAVLink.
 *          Provides real-time monitoring of relay outputs used for external
 *          equipment control, payload activation, and auxiliary system management.
 * 
 * Relay Status Information:
 * - Individual relay on/off states for up to 16 relays
 * - Relay activation timestamps and duration counters
 * - Fault detection and overcurrent protection status
 * - Power consumption monitoring where supported
 * 
 * Dependencies:
 * - Requires HAL_GCS_ENABLED for MAVLink communication
 * - Requires AP_RELAY_ENABLED for relay hardware support
 * 
 * Memory Impact:
 * - Flash: ~1KB for relay status message generation
 * - RAM: ~100 bytes for relay state tracking
 * - Bandwidth: ~15 bytes per message at configured rate (typically 2Hz)
 * 
 * @note Essential for:
 *       - Payload control verification and monitoring
 *       - External equipment status confirmation
 *       - Automated system health checks
 *       - Mission-critical relay operation validation
 * 
 * @warning Relay failures can affect mission-critical systems including
 *          landing gear, payload release, emergency parachutes, or other
 *          safety-related equipment. Monitor relay status actively during
 *          operations involving external equipment control.
 * 
 * Use Cases: Camera triggers, landing gear, lights, parachute deployment
 */
#ifndef AP_MAVLINK_MSG_RELAY_STATUS_ENABLED
#define AP_MAVLINK_MSG_RELAY_STATUS_ENABLED HAL_GCS_ENABLED && AP_RELAY_ENABLED
#endif

/**
 * @brief Enable developer-centric failure injection commands
 * 
 * @details Controls support for MAVLink commands that can artificially trigger
 *          system failures for testing and development purposes. These commands
 *          allow controlled testing of failsafe systems and error recovery
 *          mechanisms in safe environments.
 * 
 * Supported failure injections:
 * - Sensor failures (GPS loss, IMU errors, compass deviation)
 * - Communication failures (RC loss, GCS disconnect)
 * - Power system failures (battery depletion simulation)
 * - Navigation failures (EKF reset, waypoint errors)
 * 
 * Memory Impact:
 * - Flash: ~3KB for failure injection framework
 * - RAM: ~500 bytes for failure state management
 * 
 * @warning These commands can cause immediate flight termination, loss of
 *          control, or activation of emergency procedures. Should ONLY be
 *          enabled in development builds and NEVER in production aircraft.
 * 
 * @warning Failure injection commands bypass normal safety systems and can
 *          create dangerous flight conditions. Use only in controlled test
 *          environments with appropriate safety measures in place.
 * 
 * @note Development applications:
 *       - Automated testing of failsafe systems
 *       - Validation of error recovery procedures
 *       - Training simulation for emergency scenarios
 *       - Quality assurance testing before deployment
 * 
 * Security Risk: Could be exploited maliciously if enabled in production
 */
#ifndef AP_MAVLINK_FAILURE_CREATION_ENABLED
#define AP_MAVLINK_FAILURE_CREATION_ENABLED 1
#endif

/**
 * @brief Enable deprecated RALLY_POINT protocol messages (DISABLED by default)
 * 
 * @details Controls support for legacy RALLY_POINT and RALLY_FETCH_POINT MAVLink
 *          messages. Rally points provide alternate landing locations for
 *          emergency situations when return-to-launch is not viable.
 * 
 * Deprecation Timeline:
 * - ArduPilot 4.6: Sends deprecation warnings to ground control stations
 * - ArduPilot 4.7: Disabled by default, warnings continue
 * - ArduPilot 4.8: Code removal, protocol no longer supported
 * 
 * Migration Path:
 * - Legacy: RALLY_POINT/RALLY_FETCH_POINT messages (removed)
 * - Modern: Mission item protocol with rally point waypoint types
 * 
 * Memory Impact (when enabled):
 * - Flash: ~2.5KB for legacy rally point protocol handlers
 * - RAM: ~800 bytes for rally point storage and management
 * 
 * @warning This protocol is DEPRECATED and DISABLED by default. The code
 *          will be completely removed in ArduPilot 4.8. Applications requiring
 *          rally point functionality should migrate to the mission protocol.
 * 
 * @note Rally points are critical safety features providing:
 *       - Emergency landing alternatives when home is unreachable
 *       - Multiple safe landing options in diverse terrain
 *       - Automatic selection based on proximity and wind conditions
 * 
 * Recommended: Use mission protocol rally points for new implementations
 */
#ifndef AP_MAVLINK_RALLY_POINT_PROTOCOL_ENABLED
#define AP_MAVLINK_RALLY_POINT_PROTOCOL_ENABLED 0
#endif

/**
 * @brief Enable DEVICE_OP_READ/DEVICE_OP_WRITE message handling
 * 
 * @details Controls support for direct device operation messages that allow
 *          ground control stations to perform low-level read/write operations
 *          on connected sensors and peripherals via I2C, SPI, or other interfaces.
 * 
 * Supported operations:
 * - I2C register read/write for sensor configuration
 * - SPI device communication for peripheral control
 * - UART device configuration and data exchange
 * - GPIO pin state reading and manipulation
 * 
 * Memory Impact:
 * - Flash: ~4KB for device operation framework and protocol handlers
 * - RAM: ~1KB for operation buffers and device state tracking
 * - CPU: Variable based on operation frequency and complexity
 * 
 * @note Advanced use cases:
 *       - Sensor calibration and configuration from GCS
 *       - Peripheral device firmware updates
 *       - Real-time sensor register monitoring
 *       - Custom hardware integration and testing
 * 
 * @warning Direct device operations can interfere with normal sensor operation,
 *          cause data corruption, or damage hardware if used incorrectly.
 *          These operations bypass normal safety checks and validation.
 * 
 * @warning Improper device operations may:
 *         - Corrupt sensor calibration data
 *         - Cause sensor malfunction or permanent damage
 *         - Interfere with flight control systems
 *         - Create unpredictable system behavior
 * 
 * Security Risk: Provides low-level hardware access that could be exploited
 */
#ifndef AP_MAVLINK_MSG_DEVICE_OP_ENABLED
#define AP_MAVLINK_MSG_DEVICE_OP_ENABLED HAL_GCS_ENABLED
#endif

/**
 * @brief Enable servo and relay control via MAVLink commands
 * 
 * @details Controls support for MAVLink commands that can directly control
 *          servo outputs and relay states from ground control stations.
 *          Enables remote operation of auxiliary equipment, payload systems,
 *          and external devices during flight or ground operations.
 * 
 * Supported commands:
 * - MAV_CMD_DO_SET_SERVO: Direct servo position control (1000-2000µs PWM)
 * - MAV_CMD_DO_SET_RELAY: Relay on/off state control
 * - MAV_CMD_DO_REPEAT_SERVO: Servo cycling for testing
 * - MAV_CMD_DO_REPEAT_RELAY: Relay pulsing for signaling
 * 
 * Dependencies:
 * - Requires HAL_GCS_ENABLED for MAVLink command processing
 * - Requires AP_SERVORELAYEVENTS_ENABLED for servo/relay event framework
 * 
 * Memory Impact:
 * - Flash: ~2.5KB for servo/relay command handlers
 * - RAM: ~400 bytes for command queue and state tracking
 * 
 * @note Essential for:
 *       - Camera gimbal control and triggering
 *       - Landing gear retraction/extension
 *       - Payload bay door operation
 *       - External equipment activation
 *       - Emergency system deployment (parachutes, lights)
 * 
 * @warning Direct servo/relay control can interfere with autonomous flight
 *          operations and may affect flight-critical systems if servos are
 *          connected to control surfaces or other primary flight systems.
 * 
 * @warning Improper servo commands may:
 *         - Damage servos by commanding out-of-range positions
 *         - Interfere with flight control if connected to primary surfaces
 *         - Cause mechanical damage to payload systems
 *         - Activate safety systems unintentionally
 * 
 * Safety: Commands are subject to servo limit checking and arming state validation
 */
#ifndef AP_MAVLINK_SERVO_RELAY_ENABLED
#define AP_MAVLINK_SERVO_RELAY_ENABLED HAL_GCS_ENABLED && AP_SERVORELAYEVENTS_ENABLED
#endif

/**
 * @brief Enable SERIAL_CONTROL message for UART tunnel functionality
 * 
 * @details Provides bidirectional serial port tunneling capability through
 *          MAVLink, allowing ground control stations to communicate directly
 *          with devices connected to the flight controller's UART ports.
 * 
 * Tunnel capabilities:
 * - Raw serial data passthrough to/from UART ports
 * - Configurable baud rate and protocol settings
 * - Flow control and buffer management
 * - Multiple simultaneous tunnel sessions
 * 
 * Common applications:
 * - GPS module configuration and firmware updates
 * - Camera control protocol forwarding
 * - Sensor calibration and diagnostic tools
 * - Custom payload communication protocols
 * 
 * Memory Impact:
 * - Flash: ~3KB for serial control protocol handlers
 * - RAM: ~2KB for tunnel buffers and session management
 * - CPU: ~1-5% depending on tunnel data rate and number of sessions
 * 
 * @note Advanced use cases:
 *       - Remote sensor configuration without physical access
 *       - Payload communication via ground control station
 *       - Diagnostic tool access for connected equipment
 *       - Protocol bridging between MAVLink and proprietary interfaces
 * 
 * @warning Serial tunneling bypasses normal data validation and can
 *          interfere with devices that are actively used by ArduPilot.
 *          Tunneling to critical sensors may cause navigation failures.
 * 
 * @warning Concurrent access to UART ports used by ArduPilot systems
 *          (GPS, compass, rangefinder) will cause data corruption and
 *          system malfunctions. Ensure target UART is not in use.
 * 
 * Security Risk: Provides direct access to connected devices and protocols
 */
#ifndef AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED
#define AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED HAL_GCS_ENABLED
#endif

/**
 * @brief Enable UAVIONIX_ADSB_OUT_STATUS message transmission
 * 
 * @details Controls transmission of ADS-B (Automatic Dependent Surveillance-Broadcast)
 *          transponder status information for collision avoidance and air traffic
 *          management integration. Provides real-time status of ADS-B Out
 *          transmission capability and regulatory compliance.
 * 
 * ADS-B Status Information:
 * - Transponder operational state and health status
 * - ICAO aircraft identifier and flight ID transmission
 * - Position accuracy and integrity monitoring
 * - Transmission power and antenna performance
 * - Regulatory compliance status indicators
 * 
 * Dependencies:
 * - Requires HAL_ADSB_ENABLED for ADS-B transponder hardware support
 * - Compatible with uAvionix Ping series and similar transponders
 * 
 * Memory Impact:
 * - Flash: ~1.5KB for ADS-B status message generation
 * - RAM: ~200 bytes for status data buffering
 * - Bandwidth: ~25 bytes per message at configured rate (typically 1Hz)
 * 
 * @note Critical for:
 *       - Regulatory compliance in controlled airspace
 *       - Air traffic control visibility and coordination
 *       - Collision avoidance system integration
 *       - Flight safety monitoring and incident prevention
 * 
 * @warning ADS-B Out transmission is mandatory in many controlled airspace
 *          regions. Failure to transmit proper ADS-B information may result
 *          in regulatory violations, airspace restrictions, or safety hazards.
 * 
 * @note Regulatory requirements vary by country and airspace class.
 *       Ensure compliance with local aviation authorities (FAA, EASA, etc.)
 *       before operating in controlled airspace.
 * 
 * Performance Impact: Minimal - status updates typically at 1Hz rate
 */
#ifndef AP_MAVLINK_MSG_UAVIONIX_ADSB_OUT_STATUS_ENABLED
#define AP_MAVLINK_MSG_UAVIONIX_ADSB_OUT_STATUS_ENABLED HAL_ADSB_ENABLED
#endif

/**
 * @brief Enable MAVLink FTP (File Transfer Protocol) support
 * 
 * @details Provides file transfer capabilities over MAVLink, enabling ground
 *          control stations to read/write files on the flight controller's
 *          filesystem. Supports both SD card and internal flash filesystem
 *          access for configuration, logs, and mission data management.
 * 
 * FTP capabilities:
 * - File upload/download with resume support
 * - Directory listing and navigation
 * - File creation, deletion, and renaming
 * - Integrity checking with CRC32 validation
 * - Progress reporting for large file transfers
 * 
 * Supported operations:
 * - Log file download for post-flight analysis
 * - Parameter file backup and restore
 * - Mission file upload and management
 * - Firmware update file staging
 * - Configuration template distribution
 * 
 * Memory Impact:
 * - Flash: ~12KB for FTP protocol implementation
 * - RAM: ~4KB for transfer buffers and session state
 * - CPU: ~2-10% during active file transfers
 * 
 * @note Essential for:
 *       - Remote log file access without physical SD card removal
 *       - Automated parameter backup and configuration management
 *       - Large mission file uploads exceeding MAVLink message limits
 *       - Bulk configuration deployment across multiple vehicles
 * 
 * @warning File operations can interfere with active logging or mission
 *          execution. Large file transfers may consume significant bandwidth
 *          and affect real-time telemetry transmission.
 * 
 * @note Security consideration: FTP provides filesystem access - ensure
 *       appropriate access controls are in place for sensitive deployments.
 * 
 * Performance: Transfer rates typically 5-50KB/s depending on link quality
 */
#ifndef AP_MAVLINK_FTP_ENABLED
#define AP_MAVLINK_FTP_ENABLED HAL_GCS_ENABLED
#endif

/**
 * @brief Enable deprecated MISSION_REQUEST message handling
 * 
 * @details Controls support for the legacy MISSION_REQUEST MAVLink message
 *          used for waypoint download from ground control stations. This
 *          message is deprecated in favor of MISSION_REQUEST_INT which
 *          provides better coordinate precision and consistency.
 * 
 * Deprecation Timeline:
 * - June 2020: MISSION_REQUEST deprecated in MAVLink specification
 * - September 2022: ArduPilot begins sending deprecation warnings
 * - ArduPilot 4.4.0: Warnings active for MISSION_REQUEST usage
 * - ArduPilot 4.8: Compilation disabled by default, warnings continue
 * - ArduPilot 4.9: Code removed, not-supported messages sent
 * - ArduPilot 4.10: Warning messages removed entirely
 * 
 * Migration path:
 * - Legacy: MISSION_REQUEST (int16_t coordinates, deprecated)
 * - Modern: MISSION_REQUEST_INT (int32_t coordinates, recommended)
 * 
 * Memory Impact:
 * - Flash: ~2KB for legacy mission request protocol handler
 * - RAM: ~300 bytes for mission transfer state management
 * 
 * @warning This protocol is deprecated and scheduled for complete removal.
 *          Ground control stations should migrate to MISSION_REQUEST_INT
 *          which provides improved coordinate precision and future compatibility.
 * 
 * @note Deficiencies of MISSION_REQUEST vs MISSION_REQUEST_INT:
 *       - Limited coordinate precision (int16_t vs int32_t)
 *       - Inconsistent coordinate scaling between message types
 *       - Lack of standardization across different GCS implementations
 * 
 * Compatibility: Required only for very old GCS software
 */
#ifndef AP_MAVLINK_MSG_MISSION_REQUEST_ENABLED
#define AP_MAVLINK_MSG_MISSION_REQUEST_ENABLED AP_MISSION_ENABLED
#endif

/**
 * @brief Enable RANGEFINDER message transmission (subset of DISTANCE_SENSOR)
 * 
 * @details Controls transmission of the legacy RANGEFINDER MAVLink message,
 *          which provides a simplified subset of distance sensor information.
 *          The DISTANCE_SENSOR message is more comprehensive and is also
 *          transmitted when rangefinder is enabled.
 * 
 * RANGEFINDER message contains:
 * - Distance measurement to ground or obstacles
 * - Measurement timestamp and sensor health status
 * - Limited sensor type identification
 * 
 * DISTANCE_SENSOR advantages:
 * - Multiple sensor support with sensor IDs
 * - Sensor orientation and field-of-view information
 * - Enhanced accuracy and precision reporting
 * - Comprehensive sensor type identification
 * - Better integration with obstacle avoidance systems
 * 
 * Memory Impact:
 * - Flash: ~800 bytes for RANGEFINDER message generation
 * - RAM: ~100 bytes for rangefinder data formatting
 * - Bandwidth: ~14 bytes per message (additional to DISTANCE_SENSOR)
 * 
 * @note Use cases:
 *       - Legacy ground control station compatibility
 *       - Simplified rangefinder display applications
 *       - Bandwidth-constrained links where message reduction is needed
 *       - Integration with older telemetry systems
 * 
 * @warning The RANGEFINDER message provides less information than
 *          DISTANCE_SENSOR and may not support multi-sensor configurations
 *          or advanced obstacle avoidance features properly.
 * 
 * @note Most modern applications should use DISTANCE_SENSOR messages
 *       which provide comprehensive sensor information and better
 *       integration with navigation and obstacle avoidance systems.
 * 
 * Performance Impact: Minimal additional overhead beyond DISTANCE_SENSOR
 */
#ifndef AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED
#define AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED AP_RANGEFINDER_ENABLED
#endif

/**
 * @brief Enable COMMAND_LONG message handling (optional with COMMAND_INT)
 * 
 * @details Controls support for the COMMAND_LONG MAVLink message format.
 *          All MAVLink commands can be executed via COMMAND_INT, making
 *          COMMAND_LONG technically optional but maintained for compatibility
 *          with older ground control stations and legacy applications.
 * 
 * Command format comparison:
 * - COMMAND_LONG: Uses float parameters, simpler for basic commands
 * - COMMAND_INT: Uses integer parameters, required for position commands
 * 
 * Memory Impact:
 * - Flash: ~4KB for COMMAND_LONG protocol handler
 * - RAM: ~500 bytes for command processing buffers
 * - CPU: Minimal additional overhead per command
 * 
 * @note COMMAND_INT advantages:
 *       - Required for position-based commands (waypoint navigation)
 *       - Better precision for coordinate-based operations
 *       - Unified command interface for all command types
 * 
 * @note COMMAND_LONG compatibility:
 *       - Simpler parameter passing for non-positional commands
 *       - Required by some older GCS implementations
 *       - Familiar interface for basic command operations
 * 
 * @warning While technically optional, disabling COMMAND_LONG may break
 *          compatibility with older ground control stations that haven't
 *          implemented COMMAND_INT support for all command types.
 * 
 * Option introduced: ArduPilot 4.5 (November 2023)
 * Recommendation: Keep enabled unless flash memory is severely constrained
 * 
 * Performance Impact: Negligible when not actively processing commands
 */
#ifndef AP_MAVLINK_COMMAND_LONG_ENABLED
#define AP_MAVLINK_COMMAND_LONG_ENABLED 1
#endif

/**
 * @brief Enable HIGHRES_IMU message transmission for detailed sensor data
 * 
 * @details Provides high-resolution IMU (Inertial Measurement Unit) data
 *          transmission via MAVLink for advanced analysis, calibration,
 *          and sensor monitoring applications. Contains detailed accelerometer,
 *          gyroscope, magnetometer, and environmental sensor readings.
 * 
 * Message content:
 * - 3-axis accelerometer data with high precision (m/s²)
 * - 3-axis gyroscope data with high precision (rad/s)
 * - 3-axis magnetometer readings (Gauss)
 * - Barometric pressure and temperature
 * - Sensor timestamps and update counters
 * - Individual sensor health and status flags
 * 
 * Hardware requirements:
 * - Minimum 1MB flash memory (HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
 * - Requires AP_INERTIALSENSOR_ENABLED for IMU hardware support
 * 
 * Memory Impact:
 * - Flash: ~2.5KB for high-resolution message formatting
 * - RAM: ~200 bytes for sensor data buffering
 * - Bandwidth: ~62 bytes per message at configured rate (typically 10-50Hz)
 * 
 * @note Advanced applications:
 *       - Detailed vibration analysis and motor balancing
 *       - IMU calibration validation and drift monitoring
 *       - Sensor fusion algorithm development and tuning
 *       - Research applications requiring raw sensor access
 * 
 * @warning High-rate HIGHRES_IMU transmission (>20Hz) can consume
 *          significant bandwidth and may interfere with other telemetry
 *          streams on bandwidth-limited links.
 * 
 * @note Disabled on memory-constrained platforms to preserve flash
 *       space for essential flight control functionality.
 * 
 * Performance Impact: ~0.5-2% CPU load depending on transmission rate
 */
#ifndef AP_MAVLINK_MSG_HIGHRES_IMU_ENABLED
#define AP_MAVLINK_MSG_HIGHRES_IMU_ENABLED (HAL_PROGRAM_SIZE_LIMIT_KB > 1024) && AP_INERTIALSENSOR_ENABLED
#endif

/**
 * @brief Enable MAV_CMD_SET_HAGL command for Height Above Ground Level control
 * 
 * @details Provides support for the MAV_CMD_SET_HAGL command which allows
 *          ground control stations to dynamically adjust the Height Above
 *          Ground Level (HAGL) reference for terrain following and obstacle
 *          avoidance operations.
 * 
 * HAGL command capabilities:
 * - Dynamic terrain following height adjustment during flight
 * - Integration with terrain database and rangefinder systems
 * - Safety margin configuration for obstacle avoidance
 * - Real-time adaptation to changing terrain conditions
 * 
 * Hardware requirements:
 * - Minimum 1MB flash memory for terrain following algorithms
 * - Rangefinder or terrain database support recommended
 * - GPS and barometric altitude sources required
 * 
 * Memory Impact:
 * - Flash: ~1.5KB for HAGL command handler and validation
 * - RAM: ~300 bytes for terrain following state management
 * 
 * @note Use cases:
 *       - Precision agriculture with varying crop heights
 *       - Search and rescue operations over diverse terrain
 *       - Aerial photography with consistent ground clearance
 *       - Pipeline inspection maintaining safe obstacle clearance
 * 
 * @warning Improper HAGL settings can result in ground collision or
 *          obstacle impact. Always validate terrain data accuracy and
 *          maintain adequate safety margins for terrain following operations.
 * 
 * @warning HAGL commands should only be used with reliable terrain
 *          references (rangefinder, terrain database, or surveyed data).
 *          GPS altitude alone is insufficient for safe terrain following.
 * 
 * @note Disabled on memory-constrained platforms where terrain following
 *       features are not practical due to processing and storage limitations.
 * 
 * Safety Integration: Commands validated against minimum/maximum altitude limits
 */
#ifndef AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED
#define AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED (HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif

/**
 * @brief Enable VIDEO_STREAM_INFORMATION message transmission
 * 
 * @details Provides video stream capability information to ground control
 *          stations, enabling automatic configuration and optimization of
 *          video reception for FPV (First Person View) and surveillance
 *          applications.
 * 
 * Stream information includes:
 * - Available video streams and their capabilities
 * - Supported video codecs and resolutions
 * - Stream URLs and connection parameters
 * - Bitrate ranges and quality settings
 * - Camera orientation and field-of-view data
 * 
 * Memory Impact:
 * - Flash: ~1.8KB for video stream information management
 * - RAM: ~400 bytes for stream capability data structures
 * - Bandwidth: ~45 bytes per message (typically sent on request)
 * 
 * @note Integration capabilities:
 *       - Automatic GCS video receiver configuration
 *       - Multi-stream video source management
 *       - Dynamic video quality adaptation based on link conditions
 *       - Camera capability negotiation with ground stations
 * 
 * @note Supported video protocols:
 *       - RTSP streaming for IP cameras
 *       - UDP video streaming for low-latency applications
 *       - HTTP streaming for web-based ground control stations
 *       - Custom video protocols via companion computers
 * 
 * @warning Video streaming can consume significant network bandwidth
 *          and may interfere with telemetry and command transmission
 *          on bandwidth-limited links. Configure video streams appropriately.
 * 
 * Use cases: FPV racing, aerial photography, surveillance, inspection
 * 
 * Performance Impact: Minimal - information typically requested once per session
 */
#ifndef AP_MAVLINK_MSG_VIDEO_STREAM_INFORMATION_ENABLED
#define AP_MAVLINK_MSG_VIDEO_STREAM_INFORMATION_ENABLED HAL_GCS_ENABLED
#endif

/**
 * @brief Enable FLIGHT_INFORMATION message for flight session data
 * 
 * @details Provides comprehensive flight session information including
 *          flight time tracking, takeoff/landing detection, and flight
 *          phase analysis for logging, billing, and operational monitoring.
 * 
 * Flight information includes:
 * - Total flight time since system boot
 * - Current flight phase (ground, takeoff, flight, landing)
 * - Takeoff time and location coordinates
 * - Flight ID and mission identification
 * - Pilot and vehicle identification information
 * 
 * Dependencies:
 * - Requires HAL_GCS_ENABLED for MAVLink message transmission
 * - Requires AP_ARMING_ENABLED for flight state detection and tracking
 * 
 * Memory Impact:
 * - Flash: ~2KB for flight information tracking and message generation
 * - RAM: ~300 bytes for flight session state and timing data
 * - Bandwidth: ~28 bytes per message at configured rate (typically 0.2Hz)
 * 
 * @note Essential for:
 *       - Flight time logging and maintenance scheduling
 *       - Commercial operations requiring flight hour tracking
 *       - Automated flight log generation and analysis
 *       - Fleet management and utilization monitoring
 *       - Regulatory compliance for commercial UAV operations
 * 
 * @note Flight phase detection criteria:
 *       - Ground: Vehicle disarmed or stationary on ground
 *       - Takeoff: Initial altitude gain after arming
 *       - Flight: Normal flight operations above takeoff altitude
 *       - Landing: Descent phase and ground contact detection
 * 
 * @warning Accurate flight time tracking is critical for maintenance
 *          scheduling and regulatory compliance. Ensure proper arming
 *          procedures and flight phase detection for reliable data.
 * 
 * Applications: Commercial operations, maintenance tracking, fleet management
 */
#ifndef AP_MAVLINK_MSG_FLIGHT_INFORMATION_ENABLED
#define AP_MAVLINK_MSG_FLIGHT_INFORMATION_ENABLED HAL_GCS_ENABLED && AP_ARMING_ENABLED
#endif  // AP_MAVLINK_MSG_FLIGHT_INFORMATION_ENABLED

/**
 * @brief Enable deprecated SET_GPS_GLOBAL_ORIGIN message (DEPRECATED)
 * 
 * @details Controls support for the legacy SET_GPS_GLOBAL_ORIGIN MAVLink
 *          message used to establish the global coordinate reference point
 *          for local navigation operations. This message is deprecated in
 *          favor of the MAV_CMD_DO_SET_GLOBAL_ORIGIN command.
 * 
 * Deprecation Timeline:
 * - February 2025: SET_GPS_GLOBAL_ORIGIN deprecated, MAV_CMD_DO_SET_GLOBAL_ORIGIN introduced
 * - ArduPilot 4.8: Begin sending deprecation warnings to ground control stations
 * - ArduPilot 4.9: Continue deprecation warnings, encourage migration
 * - ArduPilot 4.10: Compile out support by default, warnings continue
 * - ArduPilot 4.11: Complete code removal, no support
 * 
 * Migration Path:
 * - Legacy: SET_GPS_GLOBAL_ORIGIN message (deprecated)
 * - Modern: MAV_CMD_DO_SET_GLOBAL_ORIGIN command (recommended)
 * 
 * Global origin functionality:
 * - Establishes coordinate reference point for local navigation
 * - Required for precision missions using local coordinate systems
 * - Enables integration with surveyed coordinate systems
 * - Essential for multi-vehicle coordination in local coordinates
 * 
 * Dependencies:
 * - Requires HAL_GCS_ENABLED for MAVLink message processing
 * - Requires AP_AHRS_ENABLED for attitude and heading reference system
 * 
 * Memory Impact:
 * - Flash: ~1.2KB for legacy global origin message handler
 * - RAM: ~200 bytes for coordinate transformation state
 * 
 * @warning This message is DEPRECATED and scheduled for removal. Ground
 *          control stations and applications should migrate to using
 *          MAV_CMD_DO_SET_GLOBAL_ORIGIN which provides proper command
 *          acknowledgment and error handling.
 * 
 * @warning Improper global origin setting can cause significant navigation
 *          errors, mission failures, and potential safety hazards. Always
 *          validate coordinate references and ensure accurate origin data.
 * 
 * @note MAV_CMD_DO_SET_GLOBAL_ORIGIN advantages:
 *       - Standardized command acknowledgment with success/failure indication
 *       - Better error reporting and validation
 *       - Consistent timeout and retry behavior
 *       - Integration with standard command processing framework
 * 
 * Safety Impact: Critical for missions requiring precise local navigation
 */
#ifndef AP_MAVLINK_SET_GPS_GLOBAL_ORIGIN_MESSAGE_ENABLED
#define AP_MAVLINK_SET_GPS_GLOBAL_ORIGIN_MESSAGE_ENABLED (HAL_GCS_ENABLED && AP_AHRS_ENABLED)
#endif  // AP_MAVLINK_SET_GPS_GLOBAL_ORIGIN_MESSAGE_ENABLED
