/**
 * @file GCS_MAVLink.h
 * @brief Comprehensive MAVLink Ground Control Station integration header
 * 
 * @details This header provides the complete MAVLink integration layer for ArduPilot,
 *          implementing the MAVLink 2.0 communication protocol for ground control
 *          station interaction, telemetry streaming, and command processing.
 *          
 *          The system supports up to 8 concurrent MAVLink channels on capable
 *          hardware platforms, with automatic buffer management and thread-safe
 *          communication primitives.
 *          
 *          Key capabilities include:
 *          - Bidirectional telemetry and command communication
 *          - Multi-channel concurrent connection support
 *          - Thread-safe message transmission with locking
 *          - Hardware abstraction for diverse communication interfaces
 *          - Comprehensive message routing and protocol handling
 * 
 * @warning This system handles safety-critical flight control communications.
 *          Improper usage can result in loss of vehicle control or crashes.
 * 
 * @note This header must be included before any MAVLink message handling code
 *       as it configures essential protocol parameters and buffer allocation.
 * 
 * Source: /libraries/GCS_MAVLink/GCS_MAVLink.h
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Networking/AP_Networking_Config.h>

/**
 * @defgroup MAVLink_Configuration MAVLink Protocol Configuration
 * @brief Core MAVLink protocol configuration defines and constants
 * @{
 */

/**
 * @brief Enable separate MAVLink helper functions
 * @details Disables integrated helpers to maintain compatibility with 
 *          MAVLink 1.0 selection in Arduino GUI build environments.
 *          This allows for flexible protocol version selection during
 *          compilation while maintaining backward compatibility.
 */
#define MAVLINK_SEPARATE_HELPERS

/**
 * @brief Disable automatic MAVLink conversion helpers
 * @details Prevents automatic message format conversion to ensure
 *          predictable behavior and reduce code size on resource-constrained
 *          platforms. Manual conversion must be performed when needed.
 */
#define MAVLINK_NO_CONVERSION_HELPERS

/**
 * @brief MAVLink UART transmission interface macro
 * @details Maps MAVLink library UART send calls to ArduPilot's communication
 *          buffer system, providing hardware abstraction for diverse serial
 *          interfaces including USB, radio telemetry, and companion computers.
 * 
 * @param chan MAVLink channel identifier (mavlink_channel_t)
 * @param buf  Byte buffer containing message data to transmit
 * @param len  Number of bytes to transmit from buffer
 * 
 * @warning Transmission may fail on buffer overflow or hardware errors.
 *          Always check return status for safety-critical operations.
 */
#define MAVLINK_SEND_UART_BYTES(chan, buf, len) comm_send_buffer(chan, buf, len)

/**
 * @brief Begin atomic MAVLink message transmission
 * @details Acquires exclusive access to the communication channel to ensure
 *          message integrity during multi-threaded operation. Must be paired
 *          with MAVLINK_END_UART_SEND to prevent deadlocks.
 * 
 * @param chan Channel to lock for exclusive access
 * @param size Expected message size for buffer validation
 * 
 * @warning Failure to call MAVLINK_END_UART_SEND will cause deadlock.
 *          Always use proper exception handling or RAII patterns.
 */
#define MAVLINK_START_UART_SEND(chan, size) comm_send_lock(chan, size)

/**
 * @brief Complete atomic MAVLink message transmission
 * @details Releases exclusive channel access after message completion,
 *          allowing other threads to use the communication interface.
 *          Must be called after every MAVLINK_START_UART_SEND.
 * 
 * @param chan Channel to unlock after transmission
 * @param size Actual message size transmitted
 * 
 * @warning Must match every MAVLINK_START_UART_SEND call to prevent
 *          communication channel deadlocks and system instability.
 */
#define MAVLINK_END_UART_SEND(chan, size) comm_send_unlock(chan)

/**
 * @brief MAVLink communication buffer allocation strategy
 * @details Defines the number of concurrent MAVLink communication channels
 *          based on available program memory. Larger firmware builds support
 *          more simultaneous connections for ground control stations,
 *          companion computers, and telemetry radios.
 * 
 * Memory-constrained platforms (≤1MB): 5 channels
 * Full-featured platforms (>1MB): 8 channels
 * 
 * @warning Exceeding available channels will cause communication failures.
 *          Channel allocation is static and cannot be changed at runtime.
 */
#if HAL_PROGRAM_SIZE_LIMIT_KB > 1024
/**
 * @brief Maximum MAVLink communication channels for full-featured platforms
 * @details Supports up to 8 concurrent telemetry connections including:
 *          - Primary ground control station
 *          - Secondary GCS or backup radio
 *          - Companion computer interface
 *          - CAN bus MAVLink nodes
 *          - Networking interfaces (Ethernet/WiFi)
 *          - Development/debug interfaces
 */
#define MAVLINK_COMM_NUM_BUFFERS 8
#else
/**
 * @brief Maximum MAVLink communication channels for memory-constrained platforms
 * @details Supports up to 5 concurrent telemetry connections optimized for
 *          essential communication needs on resource-limited flight controllers.
 *          Typical allocation includes primary GCS, backup radio, and
 *          companion computer interface.
 */
#define MAVLINK_COMM_NUM_BUFFERS 5
#endif

/**
 * @brief Enable MAVLink channel buffer access functions
 * @details Activates buffer management functions allowing direct access
 *          to per-channel message buffers for advanced message handling
 *          and custom protocol implementations.
 */
#define MAVLINK_GET_CHANNEL_BUFFER 1

/**
 * @brief Enable MAVLink channel status monitoring
 * @details Provides access to communication channel status structures
 *          containing transmission statistics, error counts, and protocol
 *          state information for diagnostic and optimization purposes.
 */
#define MAVLINK_GET_CHANNEL_STATUS 1

/**
 * @brief Compiler diagnostic management for MAVLink integration
 * @details The MAVLink protocol code generator produces packed structures
 *          with custom alignment requirements that may trigger compiler
 *          warnings on modern GCC versions. These pragmas suppress
 *          alignment-related warnings while maintaining code safety.
 * 
 * @warning Do not remove these pragmas without thorough testing across
 *          all supported compiler versions and target platforms.
 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"

#if defined(__GNUC__) && __GNUC__ >= 9
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#endif

/**
 * @brief MAVLink protocol version information
 * @details Includes version definitions for the MAVLink 2.0 protocol
 *          implementation, providing compile-time version validation
 *          and compatibility checking.
 */
#include "include/mavlink/v2.0/all/version.h"

/**
 * @brief Maximum MAVLink message payload length
 * @details Defines the maximum size of the payload portion of any MAVLink
 *          message, excluding headers, checksums, and signature data.
 *          This constant ensures buffer allocation is sufficient for all
 *          standard MAVLink message types.
 * 
 * @note MAVLink 2.0 supports variable-length messages up to this limit.
 *       Larger payloads require message fragmentation or custom extensions.
 * 
 * @warning Exceeding this limit will cause message truncation or
 *          transmission failures that may compromise flight safety.
 */
#define MAVLINK_MAX_PAYLOAD_LEN 255

/**
 * @brief Core MAVLink data type definitions
 * @details Includes fundamental MAVLink data structures, enumerations,
 *          and type definitions required for message processing and
 *          protocol implementation across all supported message sets.
 */
#include "include/mavlink/v2.0/mavlink_types.h"

/**
 * @defgroup MAVLink_Global_State MAVLink Global State Variables
 * @brief Global variables managing MAVLink communication state
 * @{
 */

/**
 * @brief MAVLink communication port driver array
 * @details Array of UART driver pointers for each configured MAVLink channel.
 *          Each element corresponds to a hardware or virtual communication
 *          interface (USB, radio telemetry, companion computer, etc.).
 * 
 * Index mapping:
 * - 0: Primary telemetry port (usually radio/USB)
 * - 1: Secondary telemetry (backup radio)
 * - 2-7: Additional interfaces (companion, CAN, network)
 * 
 * @warning Null pointers indicate uninitialized channels that will cause
 *          communication failures if accessed. Always validate before use.
 */
extern AP_HAL::UARTDriver *mavlink_comm_port[MAVLINK_COMM_NUM_BUFFERS];

/**
 * @brief GCS alternative routing activation flags
 * @details Boolean array tracking whether alternative routing is active
 *          for each MAVLink channel. When true, messages may be routed
 *          through secondary paths for redundancy or load balancing.
 * 
 * @note Alternative routing is used for failover scenarios and
 *       multi-path communication strategies in mission-critical operations.
 */
extern bool gcs_alternative_active[MAVLINK_COMM_NUM_BUFFERS];

/**
 * @brief Global MAVLink system identification structure
 * @details Contains the system ID, component ID, and type information
 *          that identifies this ArduPilot instance on the MAVLink network.
 *          Used for message routing and system identification.
 * 
 * Key fields:
 * - sysid: Unique system identifier (1-255)
 * - compid: Component identifier (MAV_COMP_ID_AUTOPILOT1)
 * - type: Vehicle type (MAV_TYPE_QUADROTOR, etc.)
 * 
 * @warning Duplicate system IDs on the same network will cause
 *          communication conflicts and unpredictable behavior.
 */
extern mavlink_system_t mavlink_system;

/** @} */ // end of MAVLink_Global_State group

/**
 * @defgroup MAVLink_Utility_Functions MAVLink Utility Functions
 * @brief Utility functions for MAVLink communication management
 * @{
 */

/**
 * @brief Validate MAVLink channel identifier
 * @details Performs bounds checking on MAVLink channel identifiers to
 *          prevent buffer overruns and invalid memory access. Essential
 *          for safe channel operations in multi-threaded environments.
 * 
 * @param chan MAVLink channel identifier to validate
 * @return true if channel is within valid range, false otherwise
 * 
 * Valid range: 0 <= chan < MAVLINK_COMM_NUM_BUFFERS
 * 
 * @note This function is inlined for performance in high-frequency
 *       communication paths. Always call before channel operations.
 * 
 * @warning Using invalid channels will cause undefined behavior,
 *          memory corruption, or system crashes.
 */
static inline bool valid_channel(mavlink_channel_t chan)
{
    return static_cast<int>(chan) < MAVLINK_COMM_NUM_BUFFERS;
}

/**
 * @brief Get MAVLink message buffer for specified channel
 * @details Returns a pointer to the message buffer structure for the
 *          specified channel, allowing direct access to message composition
 *          and parsing functionality.
 * 
 * @param chan Channel index to retrieve buffer for (0 to MAVLINK_COMM_NUM_BUFFERS-1)
 * @return Pointer to mavlink_message_t buffer, or nullptr if invalid channel
 * 
 * @warning Buffer contents are shared between threads. Use appropriate
 *          locking mechanisms to prevent data corruption during concurrent access.
 * 
 * @note This function is used internally by MAVLink message parsing and
 *       composition routines. Direct manipulation should be avoided unless
 *       implementing custom protocol extensions.
 */
mavlink_message_t* mavlink_get_channel_buffer(uint8_t chan);

/**
 * @brief Get MAVLink channel status structure
 * @details Returns a pointer to the status structure for the specified
 *          channel, containing protocol state, statistics, and error
 *          information for communication monitoring and diagnostics.
 * 
 * @param chan Channel index to retrieve status for (0 to MAVLINK_COMM_NUM_BUFFERS-1)
 * @return Pointer to mavlink_status_t structure, or nullptr if invalid channel
 * 
 * Status information includes:
 * - Message parsing state machine status
 * - Packet receive/transmit counters
 * - Protocol error statistics
 * - Signing and authentication state
 * 
 * @note Status structures are updated in real-time during message processing.
 *       Values may change between consecutive reads in multi-threaded environments.
 */
mavlink_status_t* mavlink_get_channel_status(uint8_t chan);

/**
 * @brief Transmit data buffer through MAVLink channel
 * @details Sends a byte buffer through the specified MAVLink communication
 *          channel using the underlying UART driver. Handles hardware
 *          abstraction and buffering for diverse communication interfaces.
 * 
 * @param chan Channel to transmit through (must be valid channel)
 * @param buf  Pointer to byte buffer containing data to transmit
 * @param len  Number of bytes to transmit from buffer (0-255)
 * 
 * @warning This function may block if the underlying hardware buffer is full.
 *          Check available space with comm_get_txspace() for non-blocking operation.
 * 
 * @warning Invalid channel or null buffer pointer will cause undefined behavior.
 *          Always validate parameters before calling.
 * 
 * @note Transmission success is not guaranteed due to hardware limitations,
 *       radio interference, or buffer overflow conditions.
 */
void comm_send_buffer(mavlink_channel_t chan, const uint8_t *buf, uint8_t len);

/**
 * @brief Check available transmit buffer space
 * @details Queries the underlying communication driver to determine the
 *          number of bytes that can be transmitted without blocking.
 *          Essential for implementing non-blocking communication patterns
 *          and preventing transmission buffer overruns.
 * 
 * @param chan MAVLink channel to check for available space
 * @return Number of bytes available in transmit buffer (0-65535)
 * 
 * Return value interpretation:
 * - >0: Bytes available for immediate transmission
 * - 0: Buffer full, transmission would block
 * 
 * @warning Zero return value indicates full buffer. Attempting to transmit
 *          may cause blocking or message loss depending on driver implementation.
 * 
 * @note Buffer space can change rapidly in multi-threaded environments.
 *       Check immediately before transmission for accurate results.
 */
uint16_t comm_get_txspace(mavlink_channel_t chan);

/**
 * @brief Enable MAVLink convenience function generation
 * @details Activates automatic generation of convenience functions for
 *          message packing, unpacking, and transmission. These functions
 *          provide simplified interfaces for common message operations
 *          while maintaining type safety and protocol compliance.
 * 
 * Generated functions include:
 * - mavlink_msg_<message>_pack()
 * - mavlink_msg_<message>_encode()
 * - mavlink_msg_<message>_send()
 * - mavlink_msg_<message>_get_<field>()
 */
#define MAVLINK_USE_CONVENIENCE_FUNCTIONS
#include "include/mavlink/v2.0/all/mavlink.h"

/**
 * @defgroup MAVLink_Thread_Safety MAVLink Thread Safety Functions
 * @brief Thread synchronization functions for safe multi-threaded MAVLink communication
 * @{
 */

/**
 * @brief Acquire exclusive lock for MAVLink channel transmission
 * @details Obtains exclusive access to the specified MAVLink channel to
 *          ensure atomic message transmission in multi-threaded environments.
 *          Prevents message interleaving and corruption during concurrent
 *          access from multiple threads.
 * 
 * @param chan MAVLink channel to lock for exclusive access
 * @param size Expected message size for buffer validation and optimization
 * 
 * @warning This function may block indefinitely if another thread holds
 *          the lock. Use timeouts or non-blocking alternatives for
 *          real-time critical code paths.
 * 
 * @warning Every call must be paired with comm_send_unlock() to prevent
 *          deadlocks. Use RAII patterns or exception handling for safety.
 * 
 * @note Lock acquisition order should be consistent across all threads
 *       to prevent deadlock conditions when multiple channels are used.
 */
void comm_send_lock(mavlink_channel_t chan, uint16_t size);

/**
 * @brief Release exclusive lock for MAVLink channel transmission
 * @details Releases the exclusive lock acquired by comm_send_lock(),
 *          allowing other threads to access the communication channel.
 *          Must be called after every successful lock acquisition.
 * 
 * @param chan MAVLink channel to unlock after transmission completion
 * 
 * @warning Calling this function without a corresponding lock will cause
 *          undefined behavior and potential system instability.
 * 
 * @warning Unlocking the wrong channel or unlocking twice will corrupt
 *          the synchronization state and may cause deadlocks.
 * 
 * @note This function should be called even if message transmission fails
 *       to ensure proper lock state management.
 */
void comm_send_unlock(mavlink_channel_t chan);

/**
 * @brief Get reference to channel synchronization semaphore
 * @details Returns a reference to the HAL semaphore object used for
 *          channel synchronization, allowing advanced synchronization
 *          patterns and custom locking strategies.
 * 
 * @param chan MAVLink channel to get semaphore reference for
 * @return Reference to HAL_Semaphore object for the specified channel
 * 
 * @warning Direct semaphore manipulation can cause deadlocks or race
 *          conditions. Use comm_send_lock()/unlock() for standard operations.
 * 
 * @note This function is intended for advanced use cases requiring
 *       custom synchronization logic or integration with existing
 *       thread management systems.
 */
HAL_Semaphore &comm_chan_lock(mavlink_channel_t chan);

/** @} */ // end of MAVLink_Thread_Safety group

/**
 * @brief Restore compiler diagnostic settings
 * @details Restores the compiler diagnostic state to its previous
 *          configuration, re-enabling any warnings that were suppressed
 *          for MAVLink protocol integration. This ensures that normal
 *          code quality checks remain active outside the MAVLink context.
 */
#pragma GCC diagnostic pop

/** @} */ // end of MAVLink_Configuration group

/** @} */ // end of MAVLink_Utility_Functions group
