/**
 * @file GCS.h
 * @brief Ground Control System MAVLink Interface Definition
 * 
 * @details This file defines the complete interface for ground control system 
 *          communication in ArduPilot, implementing MAVLink protocol handlers,
 *          telemetry streaming, parameter management, and mission protocols.
 *          
 *          The GCS system provides bidirectional communication between the
 *          autopilot and ground control stations, enabling real-time telemetry,
 *          command processing, parameter configuration, and mission management.
 *          
 *          Key architectural components:
 *          - GCS_MAVLINK: Individual channel communication handler
 *          - GCS: Global coordination and message routing
 *          - Message queuing and rate limiting for bandwidth management
 *          - Multi-protocol support (MAVLink 1.0/2.0, signing, encryption)
 *          
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 3.0
 * 
 * @warning This system handles safety-critical flight control commands.
 *          Incorrect usage can result in vehicle loss or injury.
 */
#pragma once

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe_config.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include "GCS_MAVLink.h"
#include <AP_Mission/AP_Mission.h>
#include <stdint.h>
#include "MAVLink_routing.h"
#include <AP_RTC/JitterCorrection.h>
#include <AP_Common/Bitmask.h>
#include <AP_LTM_Telem/AP_LTM_Telem.h>
#include <AP_Devo_Telem/AP_Devo_Telem.h>
#include <AP_Filesystem/AP_Filesystem_config.h>
#include <AP_Frsky_Telem/AP_Frsky_config.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Mount/AP_Mount_config.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_RangeFinder/AP_RangeFinder_config.h>
#include <AP_Winch/AP_Winch_config.h>
#include <AP_AHRS/AP_AHRS_config.h>
#include <AP_Arming/AP_Arming_config.h>
#include <AP_Airspeed/AP_Airspeed_config.h>
#include <AP_Follow/AP_Follow.h>

#include "ap_message.h"

#define GCS_DEBUG_SEND_MESSAGE_TIMINGS 0

#ifndef HAL_GCS_ALLOW_PARAM_SET_DEFAULT
#define HAL_GCS_ALLOW_PARAM_SET_DEFAULT 1
#endif  // HAL_GCS_IGNORE_PARAM_SET_DEFAULT

// macros used to determine if a message will fit in the space available.

/**
 * @brief Record insufficient space event for telemetry bandwidth analysis
 * 
 * @details Records when a MAVLink message transmission was attempted but
 *          failed due to insufficient buffer space. Used for bandwidth
 *          management diagnostics and flow control tuning.
 * 
 * @param[in] chan MAVLink channel where space shortage occurred
 * 
 * @note Called automatically by HAVE_PAYLOAD_SPACE macro
 * @warning High call frequency may indicate bandwidth saturation
 */
void gcs_out_of_space_to_send(mavlink_channel_t chan);

/**
 * @brief Check if sufficient space exists for message payload
 * 
 * @details Verifies that the specified channel has sufficient transmit
 *          buffer space to accommodate a message with the given payload
 *          length, including all protocol overhead.
 * 
 * @param[in] chan MAVLink channel to check
 * @param[in] max_payload_len Maximum payload size in bytes
 * @return true if sufficient space is available
 * @return false if insufficient buffer space
 * 
 * @warning Critical for preventing buffer overflow in time-critical code
 */
bool check_payload_size(mavlink_channel_t chan, uint16_t max_payload_len);

/**
 * @brief Calculate total space required for MAVLink message transmission
 * 
 * @details Computes the total buffer space required to transmit a MAVLink
 *          message including payload and all protocol overhead (headers,
 *          signatures, etc.). Accounts for protocol version differences.
 *          
 * @param chan MAVLink channel for overhead calculation
 * @param id MAVLink message ID (using MAVLINK_MSG_ID_* constants)
 * @return Total bytes required for message transmission
 * 
 * @note MAVLink v2.0 has higher overhead than v1.0
 * @warning Does NOT validate if space is actually available
 */
#define PAYLOAD_SIZE(chan, id) (unsigned(GCS_MAVLINK::packet_overhead_chan(chan)+MAVLINK_MSG_ID_ ## id ## _LEN))

/**
 * @brief Check if message will fit in available transmit space
 * 
 * @details Macro that evaluates to true if the specified MAVLink message
 *          can fit in the current transmit buffer space. If space is
 *          insufficient, records the event for bandwidth analysis.
 * 
 * @param _chan MAVLink channel to check (variable name)
 * @param id MAVLink message ID (using MAVLINK_MSG_ID_* constants)
 * @return true if message will fit, false if insufficient space
 * 
 * @note Uses comma operator to call gcs_out_of_space_to_send() on failure
 * @warning Evaluates _chan multiple times - avoid side effects in parameter
 */
#define HAVE_PAYLOAD_SPACE(_chan, id) (comm_get_txspace(_chan) >= PAYLOAD_SIZE(_chan, id) ? true : (gcs_out_of_space_to_send(_chan), false))

/**
 * @brief Return false if insufficient space for message transmission
 * 
 * @details Macro for use within GCS_MAVLINK methods that immediately
 *          returns false from the current function if insufficient
 *          buffer space exists for the specified message.
 * 
 * @param id MAVLink message ID (using MAVLINK_MSG_ID_* constants)
 * 
 * @warning Only use within GCS_MAVLINK class methods
 * @warning Will cause immediate function return - ensure proper cleanup
 * 
 * @note Relies on implicit 'this' context for buffer space checking
 */
#define CHECK_PAYLOAD_SIZE(id) if (!check_payload_size(MAVLINK_MSG_ID_ ## id ## _LEN)) return false

/**
 * @brief Return false if insufficient space for message on specified channel
 * 
 * @details Macro that immediately returns false from the current function
 *          if insufficient buffer space exists for the specified message
 *          on the given channel. Requires 'chan' variable in scope.
 * 
 * @param id MAVLink message ID (using MAVLINK_MSG_ID_* constants)
 * 
 * @warning Requires 'chan' variable to be in scope
 * @warning Will cause immediate function return - ensure proper cleanup
 * 
 * @note More flexible than CHECK_PAYLOAD_SIZE for multi-channel functions
 */
#define CHECK_PAYLOAD_SIZE2(id) if (!HAVE_PAYLOAD_SPACE(chan, id)) return false

/**
 * @brief Return from void function if insufficient message space
 * 
 * @details Macro that immediately returns from the current void function
 *          if insufficient buffer space exists for the specified message.
 *          Variant of CHECK_PAYLOAD_SIZE2 for functions with no return value.
 * 
 * @param chan MAVLink channel variable name
 * @param id MAVLink message ID (using MAVLINK_MSG_ID_* constants)
 * 
 * @warning Will cause immediate function return from void functions
 * @warning Ensure proper cleanup before using in complex functions
 * 
 * @note Essential for preventing buffer overflow in critical telemetry code
 */
#define CHECK_PAYLOAD_SIZE2_VOID(chan, id) if (!HAVE_PAYLOAD_SPACE(chan, id)) return

/**
 * @brief Code generation macro for vehicle-specific channel accessor methods
 * 
 * @details Generates the required chan() method implementations for vehicle-
 *          specific GCS classes. Avoids code duplication by providing a
 *          template that each vehicle subclass can use to implement properly
 *          typed channel access methods.
 *          
 *          Generated methods:
 *          - Non-const chan() returning vehicle-specific GCS_MAVLINK subclass pointer
 *          - Const chan() returning const vehicle-specific GCS_MAVLINK subclass pointer
 *          
 *          Both methods include bounds checking and return nullptr for invalid indices.
 * 
 * @param subclass_name Vehicle-specific GCS_MAVLINK subclass name
 * 
 * @note Must be used within vehicle-specific GCS class declarations
 * @warning Generated methods perform unsafe casting - subclass_name must match actual type
 * 
 * @example
 * class GCS_Copter : public GCS {
 *     GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(GCS_MAVLINK_Copter)
 * };
 */
#define GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(subclass_name) \
    subclass_name *chan(const uint8_t ofs) override {                   \
        if (ofs >= _num_gcs) {                                           \
            return nullptr;                                             \
        }                                                               \
        return (subclass_name *)_chan[ofs];                        \
    }                                                                   \
                                                                        \
    const subclass_name *chan(const uint8_t ofs) const override { \
        if (ofs >= _num_gcs) {                                           \
            return nullptr;                                             \
        }                                                               \
        return (subclass_name *)_chan[ofs];                        \
    }


#if HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED
class DefaultIntervalsFromFiles
{

public:

    DefaultIntervalsFromFiles(uint16_t max_num);
    ~DefaultIntervalsFromFiles();

    void set(ap_message id, uint16_t interval);
    uint16_t num_intervals() const {
        return _num_intervals;
    }
    bool get_interval_for_ap_message_id(ap_message id, uint16_t &interval) const;
    ap_message id_at(uint8_t ofs) const;
    uint16_t interval_at(uint8_t ofs) const;

private:

    struct from_file_default_interval {
        ap_message id;
        uint16_t interval;
    };

    from_file_default_interval *_intervals;

    uint16_t _num_intervals;
    uint16_t _max_intervals;
};
#endif

/**
 * @class GCS_MAVLINK_InProgress
 * @brief Long-running command task tracking and acknowledgment management
 * 
 * @details This class manages long-running MAVLink commands that require periodic
 *          progress updates and final acknowledgments. It handles command state
 *          tracking, progress reporting, and completion notification for operations
 *          that cannot complete within a single control loop iteration.
 *          
 *          Supported long-running operations:
 *          - Airspeed calibration procedures
 *          - SD card formatting operations
 *          - Extended sensor calibration sequences
 *          
 *          The system ensures proper MAVLink protocol compliance by sending
 *          intermediate progress reports and final result acknowledgments.
 * 
 * @note Only one instance of each task type can be active simultaneously
 * @warning Aborting tasks without proper cleanup may leave systems in inconsistent states
 */
class GCS_MAVLINK_InProgress
{
public:
    /**
     * @brief Enumeration of supported long-running task types
     * 
     * @details Defines the categories of operations that can be tracked
     *          through the progress reporting system.
     */
    enum class Type {
        NONE,           ///< No active task
        AIRSPEED_CAL,   ///< Airspeed sensor calibration in progress
        SD_FORMAT,      ///< SD card formatting operation
    };

    /**
     * @brief Complete a long-running task with final result
     * 
     * @details Concludes the active task and sends a final command acknowledgment
     *          with the specified result code. This method handles the proper
     *          MAVLink protocol sequence for task completion.
     * 
     * @param[in] result Final result code (MAV_RESULT_ACCEPTED, MAV_RESULT_FAILED, etc.)
     * @return true if acknowledgment was successfully queued for transmission
     * @return false if insufficient channel space prevented acknowledgment sending
     * 
     * @warning May fail if channel buffer space is insufficient
     * @note Task state is cleared regardless of acknowledgment success
     */
    bool conclude(MAV_RESULT result);

    /**
     * @brief Send intermediate progress report for active task
     * 
     * @details Transmits a progress update message indicating the task is still
     *          running and has not stalled. This maintains ground control station
     *          awareness during lengthy operations.
     * 
     * @return true if progress message was successfully queued
     * @return false if channel space was insufficient
     * 
     * @note Should be called periodically during long-running operations
     */
    bool send_in_progress();

    /**
     * @brief Abort active task without sending acknowledgment
     * 
     * @details Immediately terminates the current task without sending any
     *          final acknowledgment to the requesting system. Use with caution
     *          as this breaks MAVLink protocol expectations.
     * 
     * @warning Breaks MAVLink protocol - ground control stations may timeout
     * @note Should only be used in emergency shutdown scenarios
     */
    void abort() { task = Type::NONE; }

    Type task;      ///< Currently active task type
    MAV_CMD mav_cmd; ///< Original MAVLink command that initiated the task

    /**
     * @brief Allocate a task tracking slot for new long-running command
     * 
     * @details Finds an available task slot and initializes it for tracking
     *          a new long-running operation. Handles resource allocation and
     *          initialization of tracking parameters.
     * 
     * @param[in] cmd MAVLink command code being executed
     * @param[in] t Task type classification
     * @param[in] sysid System ID of requesting ground control station
     * @param[in] compid Component ID of requesting system
     * @param[in] chan MAVLink channel for response transmission
     * @return Pointer to allocated task tracker, nullptr if no slots available
     * 
     * @note Returns nullptr if all task slots are currently occupied
     * @warning Caller must check return value before using
     */
    static class GCS_MAVLINK_InProgress *get_task(MAV_CMD cmd, Type t, uint8_t sysid, uint8_t compid, mavlink_channel_t chan);

    /**
     * @brief Periodic maintenance of all active task trackers
     * 
     * @details Performs housekeeping on all active tasks, including timeout
     *          detection, progress reporting scheduling, and resource cleanup.
     *          Must be called regularly by the main system loop.
     * 
     * @note Should be called at least once per second for proper operation
     * @warning Failure to call regularly may result in task timeouts
     */
    static void check_tasks();

private:
    uint8_t requesting_sysid;     ///< System ID that initiated the task
    uint8_t requesting_compid;    ///< Component ID that initiated the task
    mavlink_channel_t chan;       ///< Channel for sending responses

    /**
     * @brief Send command acknowledgment message
     * 
     * @param[in] result Result code to include in acknowledgment
     * @return true if acknowledgment was successfully sent
     */
    bool send_ack(MAV_RESULT result);

    static GCS_MAVLINK_InProgress in_progress_tasks[1];  ///< Static task tracker array

    static uint32_t last_check_ms;  ///< Timestamp of last maintenance check
};

/**
 * @class GCS_MAVLINK
 * @brief MAVLink Protocol Communication Channel Handler
 * 
 * @details This class implements a complete MAVLink communication channel,
 *          handling message parsing, transmission, parameter management,
 *          mission protocols, and telemetry streaming. Each instance manages
 *          communication with one ground control station or MAVLink endpoint.
 *          
 *          Core responsibilities include:
 *          - Bidirectional MAVLink message processing
 *          - Telemetry stream rate control and bandwidth management
 *          - Parameter upload/download with validation and persistence
 *          - Mission item protocol handling (waypoints, rally points, geofence)
 *          - Command acknowledgment and long-running task management
 *          - Message authentication and protocol version negotiation
 *          
 *          The class supports both MAVLink 1.0 and 2.0 protocols with automatic
 *          negotiation, message signing for security, and adaptive bandwidth
 *          management for low-bandwidth radio links.
 * 
 * @note Inherits from vehicle-specific GCS_MAVLINK implementations
 * @warning Thread-safe for receive operations only; send operations require external synchronization
 * 
 * @see GCS for global coordination and multi-channel management
 * @see mavlink_message_t for message structure definitions
 */
class GCS_MAVLINK
{
public:
    friend class GCS;

    /**
     * @brief Construct MAVLink channel handler for specified UART
     * 
     * @details Initializes a new MAVLink communication channel bound to the
     *          specified UART driver. Sets up message buffers, parsing state,
     *          and configures default streaming parameters.
     * 
     * @param[in] uart UART driver instance for physical communication
     * 
     * @note UART must be properly initialized before construction
     * @warning UART driver lifetime must exceed this object's lifetime
     */
    GCS_MAVLINK(AP_HAL::UARTDriver &uart);

    /**
     * @brief Virtual destructor for proper cleanup of derived classes
     * 
     * @details Ensures proper cleanup when derived vehicle-specific classes
     *          are destroyed. Handles any pending message cleanup and resource
     *          deallocation.
     */
    virtual ~GCS_MAVLINK() {}

    /** @brief Parameter configuration structure for persistent settings */
    static const struct AP_Param::GroupInfo        var_info[];

    /**
     * @brief Get message buffer for incoming MAVLink message parsing
     * 
     * @details Returns pointer to the internal message buffer used by the
     *          MAVLink parser for assembling incoming messages. Used by
     *          the parsing engine during message reception.
     * 
     * @return Pointer to internal mavlink_message_t buffer
     * 
     * @note For internal use by MAVLink parsing engine only
     * @warning Do not modify buffer contents directly
     */
    mavlink_message_t *channel_buffer() { return &_channel_buffer; }

    /**
     * @brief Get channel status for MAVLink parsing state machine
     * 
     * @details Returns pointer to the parsing status structure that tracks
     *          the current state of the MAVLink protocol parser, including
     *          sequence numbers, packet counts, and error statistics.
     * 
     * @return Pointer to internal mavlink_status_t structure
     * 
     * @note For internal use by MAVLink parsing engine only
     * @warning Status structure is automatically maintained by parser
     */
    mavlink_status_t *channel_status() { return &_channel_status; }

    /**
     * @brief Process incoming bytes and parse MAVLink messages
     * 
     * @details Reads available bytes from the UART and runs them through
     *          the MAVLink parser. Dispatches complete messages to appropriate
     *          handlers and manages parsing state across multiple calls.
     * 
     * @param[in] max_time_us Maximum time to spend processing in microseconds
     * 
     * @note Should be called regularly from main loop
     * @warning Excessive max_time_us values can affect real-time performance
     */
    void        update_receive(uint32_t max_time_us=1000);

    /**
     * @brief Transmit queued outbound messages and manage telemetry streams
     * 
     * @details Processes the outbound message queue, manages telemetry stream
     *          scheduling, and transmits messages according to configured rates
     *          and bandwidth limitations. Handles message prioritization and
     *          flow control.
     * 
     * @note Should be called regularly from main loop for proper telemetry
     * @warning Irregular calling patterns may cause telemetry gaps
     */
    void        update_send();

    /**
     * @brief Initialize MAVLink channel with specified instance number
     * 
     * @details Completes channel initialization including parameter loading,
     *          telemetry stream configuration, and protocol setup. Assigns
     *          the channel instance number for identification purposes.
     * 
     * @param[in] instance Channel instance number (0-based)
     * @return true if initialization completed successfully
     * @return false if initialization failed due to resource constraints
     * 
     * @note Must be called before using channel for communication
     * @warning Failure to initialize properly may result in undefined behavior
     */
    bool        init(uint8_t instance);

    /**
     * @brief Queue specific message for transmission
     * 
     * @details Adds the specified message to the outbound queue for transmission
     *          at the next appropriate opportunity. Message will be sent according
     *          to its configured rate and priority level.
     * 
     * @param[in] id Message identifier from ap_message enumeration
     * 
     * @note Message may not be sent immediately due to bandwidth limitations
     * @see ap_message for available message types
     */
    void        send_message(enum ap_message id);

    /**
     * @brief Send formatted text message to ground control station
     * 
     * @details Formats and queues a STATUSTEXT message for transmission to
     *          the ground control station. Provides printf-style formatting
     *          for convenient text message generation.
     * 
     * @param[in] severity Message severity level (MAV_SEVERITY_*)
     * @param[in] fmt Printf-style format string
     * @param[in] ... Variable arguments for format string
     * 
     * @note Messages are queued and may not be sent immediately
     * @warning Long format strings may be truncated to fit MAVLink limits
     */
    void        send_text(MAV_SEVERITY severity, const char *fmt, ...) const FMT_PRINTF(3, 4);

    /**
     * @brief Process queued parameter transmission requests
     * 
     * @details Handles outbound parameter value messages from the parameter
     *          transmission queue. Manages parameter upload sequences and
     *          ensures proper ordering and acknowledgment.
     * 
     * @note Called automatically by update_send()
     * @warning Manual calling may disrupt parameter upload sequences
     */
    void        queued_param_send();

    /**
     * @brief Process queued mission item transmission requests
     * 
     * @details Handles outbound mission item messages from the mission
     *          transmission queue. Manages mission upload/download sequences
     *          and protocol state machine progression.
     * 
     * @note Called automatically by update_send()
     * @warning Manual calling may disrupt mission transfer protocols
     */
    void        queued_mission_request_send();

    /**
     * @brief Check if channel is currently using MAVLink v1.0 protocol
     * 
     * @details Determines the current MAVLink protocol version in use on this
     *          channel. MAVLink v1.0 has lower overhead but fewer features
     *          compared to v2.0. Protocol version is negotiated automatically.
     * 
     * @return true if using MAVLink v1.0 protocol
     * @return false if using MAVLink v2.0 protocol
     * 
     * @note Protocol version affects message overhead and feature availability
     */
    bool sending_mavlink1() const;

    /**
     * @brief Check if channel is actively requesting mission items from GCS
     * 
     * @details Indicates whether this channel has outstanding mission item
     *          requests (waypoints, rally points, or geofence items) pending
     *          from the ground control station. Used for protocol state tracking.
     * 
     * @return true if mission item requests are pending
     * @return false if no active mission requests
     * 
     * @note Used internally for mission protocol state management
     */
    bool requesting_mission_items() const;

    /**
     * @brief Get available transmit buffer space in bytes
     * 
     * @details Returns the number of bytes available in the outbound transmit
     *          buffer. Used for flow control and preventing buffer overflow
     *          during high-rate message transmission. Respects channel lock state.
     * 
     * @return Number of bytes available for transmission (0-8192)
     * 
     * @note Returns 0 if channel is locked for exclusive use
     * @warning Value is capped at 8192 bytes to prevent excessive single-loop usage
     */
    uint16_t txspace() const {
        if (_locked) {
            return 0;
        }
        // there were concerns over return a too-large value for
        // txspace (in case we tried to do too much with the space in
        // a single loop):
        return MIN(_port->txspace(), 8192U);
    }

    /**
     * @brief Verify sufficient space exists for message payload
     * 
     * @details Checks whether the transmit buffer has sufficient space to
     *          accommodate a message with the specified payload length,
     *          including all protocol overhead (headers, checksums, etc.).
     * 
     * @param[in] max_payload_len Maximum payload size in bytes
     * @return true if sufficient space is available
     * @return false if insufficient buffer space
     * 
     * @note Accounts for MAVLink protocol overhead automatically
     * @warning Should be checked before attempting message transmission
     */
    bool check_payload_size(uint16_t max_payload_len);

    /**
     * @brief Record instance of insufficient space for transmission
     * 
     * @details Increments the counter tracking instances where message
     *          transmission was attempted but failed due to insufficient
     *          buffer space. Used for bandwidth management diagnostics.
     * 
     * @note Called automatically when transmission space is insufficient
     * @see out_of_space_to_send_count for diagnostic counter access
     */
    void out_of_space_to_send() { out_of_space_to_send_count++; }

    /**
     * @brief Send mission acknowledgment message to ground control station
     * 
     * @details Transmits a MISSION_ACK message in response to mission-related
     *          operations (waypoint upload, rally point configuration, geofence
     *          setup). Provides standardized acknowledgment format with result
     *          code and mission type identification.
     * 
     * @param[in] msg Original message that triggered this acknowledgment
     * @param[in] mission_type Type of mission operation (waypoint/rally/geofence)
     * @param[in] result Result code indicating success or failure reason
     * 
     * @note Automatically checks for sufficient transmission space
     * @warning Returns silently if insufficient buffer space available
     * 
     * @see MAV_MISSION_TYPE for mission type definitions
     * @see MAV_MISSION_RESULT for result code definitions
     */
    void send_mission_ack(const mavlink_message_t &msg,
                          MAV_MISSION_TYPE mission_type,
                          MAV_MISSION_RESULT result) const {
        CHECK_PAYLOAD_SIZE2_VOID(chan, MISSION_ACK);
        mavlink_msg_mission_ack_send(chan,
                                     msg.sysid,
                                     msg.compid,
                                     result,
                                     mission_type);
    }

    /**
     * @brief Handle successfully decoded MAVLink message
     * 
     * @details Virtual callback invoked whenever a complete MAVLink message
     *          has been successfully decoded from the input stream. Provides
     *          access to both the parsing status and the decoded message for
     *          further processing by derived classes.
     * 
     * @param[in] status MAVLink parser status including sequence numbers and statistics
     * @param[in] msg Fully decoded MAVLink message ready for processing
     * 
     * @note Called automatically by the MAVLink parsing engine
     * @warning Implementation must be efficient to avoid blocking message reception
     * 
     * @see mavlink_status_t for parser status structure
     * @see mavlink_message_t for message structure definition
     */
    virtual void packetReceived(const mavlink_status_t &status,
                                const mavlink_message_t &msg);

    /**
     * @brief Send pre-formatted MAVLink message by ID
     * 
     * @details Transmits a pre-formatted MAVLink message packet using the
     *          specified message ID. Looks up message metadata and validates
     *          buffer space before transmission.
     * 
     * @param[in] msgid MAVLink message ID to send
     * @param[in] pkt Pre-formatted message packet data
     * 
     * @note Message is silently dropped if metadata lookup fails
     * @warning No validation of packet format vs. message ID performed
     */
    void send_message(uint32_t msgid, const char *pkt) {
        const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
        if (entry == nullptr) {
            return;
        }
        send_message(pkt, entry);
    }

    /**
     * @brief Send pre-formatted MAVLink message with metadata
     * 
     * @details Transmits a pre-formatted message packet using provided
     *          metadata entry. Validates buffer space and handles final
     *          message encoding and transmission.
     * 
     * @param[in] pkt Pre-formatted message packet data
     * @param[in] entry Message metadata including length and CRC information
     * 
     * @note Returns silently if insufficient buffer space
     * @warning Caller responsible for ensuring packet format matches entry
     */
    void send_message(const char *pkt, const mavlink_msg_entry_t *entry) {
        if (!check_payload_size(entry->max_msg_len)) {
            return;
        }
        _mav_finalize_message_chan_send(chan,
                                        entry->msgid,
                                        pkt,
                                        entry->min_msg_len,
                                        entry->max_msg_len,
                                        entry->crc_extra);
    }

    /**
     * @brief Get underlying UART driver for direct access
     * 
     * @details Provides access to the underlying UART driver for advanced
     *          operations or direct serial communication bypass. Use with
     *          caution as direct UART access can interfere with MAVLink protocol.
     * 
     * @return Pointer to UART driver instance
     * 
     * @warning Direct UART access may corrupt MAVLink communication
     * @note Primarily for debugging and advanced diagnostic functions
     */
    AP_HAL::UARTDriver *get_uart() { return _port; }

    /**
     * @brief Apply scheduling constraints to message transmission interval
     * 
     * @details Enforces maximum message rate limits based on main loop
     *          scheduling constraints. Ensures MAVLink messaging does not
     *          interfere with critical flight control timing.
     * 
     * @param[in] interval_ms Requested message interval in milliseconds
     * @return Adjusted interval respecting scheduling constraints
     * 
     * @note Maximum rate is limited to 0.8 * SCHED_LOOP_RATE
     * @warning Exceeding limits may cause flight control performance degradation
     */
    uint16_t cap_message_interval(uint16_t interval_ms) const;

    /**
     * @brief Send parameter value message to ground control station
     * 
     * @details Transmits a PARAM_VALUE message containing the specified
     *          parameter name, type, and current value. Used during parameter
     *          download sequences and individual parameter requests.
     * 
     * @param[in] param_name Parameter name (must be 17-byte buffer: 16 chars + null)
     * @param[in] param_type ArduPilot parameter type classification
     * @param[in] param_value Current parameter value as float
     * 
     * @warning param_name buffer must be at least 17 bytes (16 + null terminator)
     * @note Values are transmitted as float regardless of actual parameter type
     * 
     * @see ap_var_type for parameter type definitions
     */
    void send_parameter_value(const char *param_name,
                              ap_var_type param_type,
                              float param_value);

    /**
     * @brief Telemetry stream classification for rate control
     * 
     * @details Defines the available telemetry streams that can be configured
     *          with independent transmission rates. Each stream contains a
     *          logical grouping of related messages for bandwidth management.
     *          
     *          Stream contents:
     *          - RAW_SENSORS: IMU, GPS, compass, barometer raw data
     *          - EXTENDED_STATUS: System health, battery, failsafe status
     *          - RC_CHANNELS: Radio control input channel values
     *          - RAW_CONTROLLER: Control loop outputs and PID tuning data
     *          - POSITION: Position, velocity, attitude estimates
     *          - EXTRA1: Additional vehicle-specific telemetry
     *          - EXTRA2: Extended diagnostics and performance data
     *          - EXTRA3: Optional sensor data and system metrics
     *          - PARAMS: Parameter value transmissions
     *          - ADSB: Air traffic collision avoidance data
     * 
     * @warning Enum order must match streamRates array and default_rates configuration
     * @note Rate configuration stored in GCS_MAVLINK_Parameters.cpp
     */
    enum streams : uint8_t {
        STREAM_RAW_SENSORS,      ///< Raw sensor data (IMU, GPS, compass, barometer)
        STREAM_EXTENDED_STATUS,  ///< System status, battery, failsafe information
        STREAM_RC_CHANNELS,      ///< Radio control input channels
        STREAM_RAW_CONTROLLER,   ///< Control loop outputs and PID data
        STREAM_POSITION,         ///< Position, velocity, attitude estimates
        STREAM_EXTRA1,           ///< Vehicle-specific additional telemetry
        STREAM_EXTRA2,           ///< Extended diagnostics and performance
        STREAM_EXTRA3,           ///< Optional sensors and system metrics
        STREAM_PARAMS,           ///< Parameter value messages
        STREAM_ADSB,             ///< ADS-B traffic collision avoidance
        NUM_STREAMS              ///< Total number of stream types
    };

    /**
     * @brief Check if this is a high-bandwidth communication channel
     * 
     * @details Determines if this channel is designated as high-bandwidth,
     *          typically the primary telemetry link (MAVLINK_COMM_0). High-bandwidth
     *          channels may send additional diagnostic data and use higher rates.
     * 
     * @return true if this is the primary high-bandwidth channel
     * @return false for secondary or low-bandwidth channels
     * 
     * @note High-bandwidth channels typically connected via USB or high-speed radio
     */
    bool is_high_bandwidth() { return chan == MAVLINK_COMM_0; }

    /**
     * @brief Check if channel has hardware flow control support
     * 
     * @details Determines whether the underlying UART supports hardware flow
     *          control (RTS/CTS) for preventing buffer overflow during high-rate
     *          data transmission. Affects transmission strategy and buffering.
     * 
     * @return true if hardware flow control is available and enabled
     * @return false if no flow control or software-only flow control
     * 
     * @note Flow control availability affects optimal transmission rates
     */
    bool have_flow_control();

    /**
     * @brief Check if channel is currently active and available
     * 
     * @details Determines if this channel is active in the global channel
     *          mask, indicating it's available for communication and receiving
     *          broadcast messages from other system components.
     * 
     * @return true if channel is active and available
     * @return false if channel is inactive or disabled
     * 
     * @note Inactive channels do not receive broadcast telemetry messages
     */
    bool is_active() const {
        return GCS_MAVLINK::active_channel_mask() & (1 << (chan-MAVLINK_COMM_0));
    }

    /**
     * @brief Check if channel is actively streaming telemetry messages
     * 
     * @details Indicates whether this channel is currently in streaming mode,
     *          actively transmitting telemetry data according to configured
     *          stream rates. Non-streaming channels only send requested messages.
     * 
     * @return true if actively streaming telemetry
     * @return false if not currently streaming
     * 
     * @note Streaming state affects bandwidth usage and message prioritization
     */
    bool is_streaming() const {
        return sending_bucket_id != no_bucket_to_send;
    }

    /**
     * @brief Get MAVLink channel identifier
     * 
     * @details Returns the MAVLink channel enumeration value identifying
     *          this specific communication channel within the system.
     * 
     * @return MAVLink channel identifier (MAVLINK_COMM_0, MAVLINK_COMM_1, etc.)
     * 
     * @note Used for channel-specific operations and message routing
     */
    mavlink_channel_t get_chan() const { return chan; }

    /**
     * @brief Get timestamp of last received heartbeat message
     * 
     * @details Returns the system timestamp (in milliseconds) when the last
     *          valid heartbeat message was received from the ground control
     *          station. Used for connection monitoring and timeout detection.
     * 
     * @return Timestamp in milliseconds since system boot
     * 
     * @note Used for GCS failsafe detection and connection health monitoring
     */
    uint32_t get_last_heartbeat_time() const { return last_heartbeat_time; };

    uint32_t        last_heartbeat_time; ///< Timestamp of last heartbeat (milliseconds)

    /**
     * @brief Record valid traffic from designated ground control station
     * 
     * @details Updates internal tracking when valid traffic (heartbeats, commands)
     *          has been received from the designated GCS system ID. Used for
     *          connection health monitoring and failsafe management.
     * 
     * @param[in] seen_time_ms Timestamp when traffic was observed (milliseconds)
     * 
     * @note Affects GCS failsafe timing and connection status reporting
     * @warning Should only be called for validated traffic from correct GCS
     */
    void sysid_mygcs_seen(uint32_t seen_time_ms);

    /**
     * @brief Get timestamp of last radio status remote RSSI update
     * 
     * @details Returns the timestamp when remote RSSI (Received Signal Strength
     *          Indicator) was last updated in a radio status message. Used for
     *          monitoring radio link quality and determining data freshness.
     * 
     * @return Timestamp in milliseconds of last remote RSSI update
     * 
     * @note Global across all channels - tracks system-wide radio status
     * @see telemetry_radio_rssi() for current signal strength value
     */
    static uint32_t last_radio_status_remrssi_ms() {
        return last_radio_status.remrssi_ms;
    }

    /**
     * @brief Get current telemetry radio signal strength
     * 
     * @details Returns normalized radio signal strength based on most recent
     *          radio status updates. Value represents link quality for adaptive
     *          rate control and connection monitoring.
     * 
     * @return Signal strength from 0.0 (no signal) to 1.0 (full signal)
     * 
     * @note Global measurement across all channels
     * @warning May return stale data if radio status updates have stopped
     */
    static float telemetry_radio_rssi(); // 0==no signal, 1==full signal

    /**
     * @brief Check if transmit buffer usage exceeds specified limit
     * 
     * @details Compares the last reported transmit buffer percentage against
     *          a specified threshold. Used for adaptive rate control and
     *          congestion management on radio links.
     * 
     * @param[in] txbuf_limit Buffer usage threshold percentage (0-100)
     * @return true if buffer usage exceeds limit
     * @return false if buffer usage is within acceptable range
     * 
     * @note Based on RADIO_STATUS message reports from radio modems
     */
    static bool last_txbuf_is_greater(uint8_t txbuf_limit);

    /**
     * @brief Mission waypoint index pending transmission notification
     * 
     * @details Stores the mission item index that should be reported as reached
     *          in the next mission status update. Set by mission execution logic
     *          and cleared after transmission.
     * 
     * @note AP_MISSION_CMD_INDEX_NONE indicates no pending notification
     * @see send_mission_current() for transmission handling
     */
    uint16_t mission_item_reached_index = AP_MISSION_CMD_INDEX_NONE;

    /**
     * @brief Generate current mission execution state
     * 
     * @details Analyzes the current mission status and returns appropriate
     *          MISSION_STATE enumeration value indicating mission progress,
     *          completion status, or error conditions.
     * 
     * @param[in] mission Reference to mission manager instance
     * @return Current mission state enumeration value
     * 
     * @note Virtual method allowing vehicle-specific mission state logic
     * @see MISSION_STATE enumeration for possible return values
     */
    virtual MISSION_STATE mission_state(const class AP_Mission &mission) const;

    /**
     * @brief Send mission current waypoint status message
     * 
     * @details Transmits MISSION_CURRENT message indicating the active waypoint
     *          sequence number. Updates ground control station with current
     *          mission execution progress.
     * 
     * @param[in] mission Reference to mission manager for status information
     * @param[in] seq Current active waypoint sequence number
     * 
     * @note Called automatically during mission execution progress updates
     * @warning Sequence number must be valid within loaded mission
     */
    void send_mission_current(const class AP_Mission &mission, uint16_t seq);

    // common send functions
    void send_heartbeat(void) const;
    void send_meminfo(void);
    void send_fence_status() const;
    void send_power_status(void);
#if HAL_WITH_MCU_MONITORING
    void send_mcu_status(void);
#endif
    void send_battery_status(const uint8_t instance) const;
    bool send_battery_status();
    void send_distance_sensor();
    // send_rangefinder sends only if a downward-facing instance is
    // found.  Rover overrides this!
#if AP_MAVLINK_MSG_RANGEFINDER_SENDING_ENABLED
    virtual void send_rangefinder() const;
#endif
    void send_proximity();
    virtual void send_nav_controller_output() const = 0;
    virtual void send_pid_tuning() = 0;
    void send_ahrs2();
    void send_system_time() const;
    void send_rc_channels() const;
    void send_rc_channels_raw() const;
    void send_raw_imu();
    void send_highres_imu();

    void send_scaled_pressure_instance(uint8_t instance, void (*send_fn)(mavlink_channel_t chan, uint32_t time_boot_ms, float press_abs, float press_diff, int16_t temperature, int16_t temperature_press_diff));
    void send_scaled_pressure();
    void send_scaled_pressure2();
    virtual void send_scaled_pressure3(); // allow sub to override this
#if AP_AIRSPEED_ENABLED
    // Send per instance airspeed message
    // last index is used to rotate through sensors
    void send_airspeed();
    uint8_t last_airspeed_idx;
#endif
    void send_simstate() const;
    void send_sim_state() const;
    void send_ahrs();
    void send_opticalflow();
    virtual void send_attitude() const;
    virtual void send_attitude_quaternion() const;
    void send_autopilot_version() const;
    void send_extended_sys_state() const;
    void send_local_position() const;
    void send_vfr_hud();
    void send_vibration() const;
    void send_gimbal_device_attitude_status() const;
    void send_gimbal_manager_information() const;
    void send_gimbal_manager_status() const;
    void send_named_float(const char *name, float value) const;
    void send_home_position() const;
    void send_gps_global_origin() const;
    virtual void send_attitude_target() {};
    virtual void send_position_target_global_int() { };
    virtual void send_position_target_local_ned() { };
    void send_servo_output_raw();
    void send_accelcal_vehicle_position(uint32_t position);
    void send_scaled_imu(uint8_t instance, void (*send_fn)(mavlink_channel_t chan, uint32_t time_ms, int16_t xacc, int16_t yacc, int16_t zacc, int16_t xgyro, int16_t ygyro, int16_t zgyro, int16_t xmag, int16_t ymag, int16_t zmag, int16_t temperature));
    void send_sys_status();
    void send_set_position_target_global_int(uint8_t target_system, uint8_t target_component, const Location& loc);
    void send_rpm() const;
    void send_generator_status() const;
#if AP_WINCH_ENABLED
    virtual void send_winch_status() const {};
#endif
    int8_t battery_remaining_pct(const uint8_t instance) const;

#if HAL_HIGH_LATENCY2_ENABLED
    void send_high_latency2() const;
#endif // HAL_HIGH_LATENCY2_ENABLED
    void send_uavionix_adsb_out_status() const;
    void send_autopilot_state_for_gimbal_device() const;

    // Send the mode with the given index (not mode number!) return the total number of modes
    // Index starts at 1
    virtual uint8_t send_available_mode(uint8_t index) const = 0;

#if AP_MAVLINK_MSG_FLIGHT_INFORMATION_ENABLED
    struct {
        MAV_LANDED_STATE last_landed_state;
        uint64_t takeoff_time_us;
    } flight_info;

    void send_flight_information();
#endif

    // lock a channel, preventing use by MAVLink
    void lock(bool _lock) {
        _locked = _lock;
    }
    // returns true if this channel isn't available for MAVLink
    bool locked() const {
        return _locked;
    }

    // return a bitmap of active channels. Used by libraries to loop
    // over active channels to send to all active channels    
    static uint8_t active_channel_mask(void) { return mavlink_active; }

    // return a bitmap of streaming channels
    static uint8_t streaming_channel_mask(void) { return chan_is_streaming; }

    // return a bitmap of private channels
    static uint8_t private_channel_mask(void) { return mavlink_private; }

    // set a channel as private. Private channels get sent heartbeats, but
    // don't get broadcast packets or forwarded packets
    static void set_channel_private(mavlink_channel_t chan);

    // return true if channel is private
    static bool is_private(mavlink_channel_t _chan) {
        return (mavlink_private & (1U<<(unsigned)_chan)) != 0;
    }
    
    // return true if channel is private
    bool is_private(void) const { return is_private(chan); }

#if HAL_HIGH_LATENCY2_ENABLED
    // true if this is a high latency link
    bool is_high_latency_link;
#endif

    /*
      send a MAVLink message to all components with this vehicle's system id
      This is a no-op if no routes to components have been learned
    */
    static void send_to_components(uint32_t msgid, const char *pkt, uint8_t pkt_len) { routing.send_to_components(msgid, pkt, pkt_len); }

    /*
      allow forwarding of packets / heartbeats to be blocked as required by some components to reduce traffic
    */
    static void disable_channel_routing(mavlink_channel_t chan) { routing.no_route_mask |= (1U<<(chan-MAVLINK_COMM_0)); }
    
    /*
      search for a component in the routing table with given mav_type and retrieve it's sysid, compid and channel
      returns if a matching component is found
     */
    static bool find_by_mavtype(uint8_t mav_type, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &channel) { return routing.find_by_mavtype(mav_type, sysid, compid, channel); }

    /*
      search for the first vehicle or component in the routing table with given mav_type and component id and retrieve its sysid and channel
      returns true if a match is found
     */
    static bool find_by_mavtype_and_compid(uint8_t mav_type, uint8_t compid, uint8_t &sysid, mavlink_channel_t &channel) { return routing.find_by_mavtype_and_compid(mav_type, compid, sysid, channel); }
    // same as above, but returns a pointer to the GCS_MAVLINK object
    // corresponding to the channel
    static GCS_MAVLINK *find_by_mavtype_and_compid(uint8_t mav_type, uint8_t compid, uint8_t &sysid);

    // update signing timestamp on GPS lock
    static void update_signing_timestamp(uint64_t timestamp_usec);

    // return current packet overhead for a channel
    static uint8_t packet_overhead_chan(mavlink_channel_t chan);

    // alternative protocol function handler
    FUNCTOR_TYPEDEF(protocol_handler_fn_t, bool, uint8_t, AP_HAL::UARTDriver *);

    struct stream_entries {
        const streams stream_id;
        const ap_message *ap_message_ids;
        const uint8_t num_ap_message_ids;
    };
    // vehicle subclass cpp files should define this:
    static const struct stream_entries all_stream_entries[];

    virtual uint64_t capabilities() const;
    uint16_t get_stream_slowdown_ms() const { return stream_slowdown_ms; }

    MAV_RESULT set_message_interval(uint32_t msg_id, int32_t interval_us);

protected:

    bool mavlink_coordinate_frame_to_location_alt_frame(MAV_FRAME coordinate_frame,
                                                        Location::AltFrame &frame);

    // overridable method to check for packet acceptance. Allows for
    // enforcement of GCS sysid
    bool accept_packet(const mavlink_status_t &status, const mavlink_message_t &msg) const;
    MAV_RESULT set_ekf_origin(const Location& loc);

    virtual uint8_t base_mode() const = 0;
    MAV_STATE system_status() const;
    virtual MAV_STATE vehicle_system_status() const = 0;

    virtual MAV_VTOL_STATE vtol_state() const { return MAV_VTOL_STATE_UNDEFINED; }
    virtual MAV_LANDED_STATE landed_state() const { return MAV_LANDED_STATE_UNDEFINED; }

    // return a MAVLink parameter type given a AP_Param type
    static MAV_PARAM_TYPE mav_param_type(enum ap_var_type t);

    AP_Param *                  _queued_parameter;      ///< next parameter to
                                                        // be sent in queue
    mavlink_channel_t           chan;
    uint8_t packet_overhead(void) const { return packet_overhead_chan(chan); }

    // saveable rate of each stream
    AP_Int16        streamRates[NUM_STREAMS];

    void handle_heartbeat(const mavlink_message_t &msg);

    virtual bool persist_streamrates() const { return false; }
    void handle_request_data_stream(const mavlink_message_t &msg);

    AP_Int16 options;
    enum class Option : uint16_t {
        MAVLINK2_SIGNING_DISABLED = (1U << 0),
        // first bit is reserved for: MAVLINK2_SIGNING_DISABLED = (1U << 0),
        NO_FORWARD                = (1U << 1),  // don't forward MAVLink data to or from this device
        NOSTREAMOVERRIDE          = (1U << 2),  // ignore REQUEST_DATA_STREAM messages (eg. from GCSs)
    };
    bool option_enabled(Option option) const {
        return options & static_cast<uint16_t>(option);
    }
    void enable_option(Option option) {
        options.set_and_save(static_cast<uint16_t>(options) | static_cast<uint16_t>(option));
    }
    void disable_option(Option option) {
        options.set_and_save(static_cast<uint16_t>(options) & (~ static_cast<uint16_t>(option)));
    }
    AP_Int8 options_were_converted;

    virtual void handle_command_ack(const mavlink_message_t &msg);
    void handle_set_mode(const mavlink_message_t &msg);
    void handle_command_int(const mavlink_message_t &msg);

    MAV_RESULT handle_command_do_follow(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
    virtual MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
    MAV_RESULT handle_command_int_external_position_estimate(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_int_external_wind_estimate(const mavlink_command_int_t &packet);

#if AP_HOME_ENABLED
    MAV_RESULT handle_command_do_set_home(const mavlink_command_int_t &packet);
    bool set_home_to_current_location(bool lock);
    bool set_home(const Location& loc, bool lock);
#endif

#if AP_ARMING_ENABLED
    virtual MAV_RESULT handle_command_component_arm_disarm(const mavlink_command_int_t &packet);
#endif
    MAV_RESULT handle_command_do_aux_function(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_storage_format(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
    void handle_mission_request_list(const mavlink_message_t &msg);
#if AP_MAVLINK_MSG_MISSION_REQUEST_ENABLED
    void handle_mission_request(const mavlink_message_t &msg);
#endif
    void handle_mission_request_int(const mavlink_message_t &msg);
    void handle_mission_clear_all(const mavlink_message_t &msg);

#if AP_MAVLINK_MISSION_SET_CURRENT_ENABLED
    // Note that there exists a relatively new mavlink DO command,
    // MAV_CMD_DO_SET_MISSION_CURRENT which provides an acknowledgement
    // that the command has been received, rather than the GCS having to
    // rely on getting back an identical sequence number as some currently
    // do.
    virtual void handle_mission_set_current(AP_Mission &mission, const mavlink_message_t &msg);
#endif

    void handle_mission_count(const mavlink_message_t &msg);
    void handle_mission_write_partial_list(const mavlink_message_t &msg);
    void handle_mission_item(const mavlink_message_t &msg);

    void handle_distance_sensor(const mavlink_message_t &msg);
    void handle_obstacle_distance(const mavlink_message_t &msg);
    void handle_obstacle_distance_3d(const mavlink_message_t &msg);

    void handle_adsb_message(const mavlink_message_t &msg);

    void handle_osd_param_config(const mavlink_message_t &msg) const;

    void handle_common_param_message(const mavlink_message_t &msg);
    void handle_param_set(const mavlink_message_t &msg);
    void handle_param_request_list(const mavlink_message_t &msg);
    void handle_param_request_read(const mavlink_message_t &msg);
    virtual bool params_ready() const { return true; }
    void handle_rc_channels_override(const mavlink_message_t &msg);
    void handle_system_time_message(const mavlink_message_t &msg);
    void handle_common_rally_message(const mavlink_message_t &msg);
    void handle_rally_fetch_point(const mavlink_message_t &msg);
    void handle_rally_point(const mavlink_message_t &msg) const;
#if HAL_MOUNT_ENABLED
    virtual void handle_mount_message(const mavlink_message_t &msg);
#endif
    void handle_fence_message(const mavlink_message_t &msg);
    void handle_param_value(const mavlink_message_t &msg);
#if HAL_LOGGING_ENABLED
    virtual uint32_t log_radio_bit() const { return 0; }
#endif
    void handle_radio_status(const mavlink_message_t &msg);
    void handle_serial_control(const mavlink_message_t &msg);
    void handle_vision_position_delta(const mavlink_message_t &msg);

    virtual void handle_message(const mavlink_message_t &msg);
#if AP_MAVLINK_SET_GPS_GLOBAL_ORIGIN_MESSAGE_ENABLED
    void handle_set_gps_global_origin(const mavlink_message_t &msg);
#endif  // AP_MAVLINK_SET_GPS_GLOBAL_ORIGIN_MESSAGE_ENABLED
    void handle_setup_signing(const mavlink_message_t &msg) const;
    virtual MAV_RESULT handle_preflight_reboot(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
#if AP_MAVLINK_FAILURE_CREATION_ENABLED
    struct {
        HAL_Semaphore sem;
        bool taken;
    } _deadlock_sem;
    void deadlock_sem(void);
#endif

    MAV_RESULT handle_do_set_safety_switch_state(const mavlink_command_int_t &packet, const mavlink_message_t &msg);

    // reset a message interval via mavlink:
    MAV_RESULT handle_command_set_message_interval(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_get_message_interval(const mavlink_command_int_t &packet);
    bool get_ap_message_interval(ap_message id, uint16_t &interval_ms) const;
    MAV_RESULT handle_command_request_message(const mavlink_command_int_t &packet);

    MAV_RESULT handle_START_RX_PAIR(const mavlink_command_int_t &packet);

    virtual MAV_RESULT handle_flight_termination(const mavlink_command_int_t &packet);

#if AP_MAVLINK_AUTOPILOT_VERSION_REQUEST_ENABLED
    void handle_send_autopilot_version(const mavlink_message_t &msg);
#endif
#if AP_MAVLINK_MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES_ENABLED
    MAV_RESULT handle_command_request_autopilot_capabilities(const mavlink_command_int_t &packet);
#endif

    virtual void send_banner();

    // send a (textual) message to the GCS that a received message has
    // been deprecated
    void send_received_message_deprecation_warning(const char *message);

    void handle_device_op_read(const mavlink_message_t &msg);
    void handle_device_op_write(const mavlink_message_t &msg);

    void send_timesync();
    // returns the time a timesync message was most likely received:
    uint64_t timesync_receive_timestamp_ns() const;
    // returns a timestamp suitable for packing into the ts1 field of TIMESYNC:
    uint64_t timesync_timestamp_ns() const;
    void handle_timesync(const mavlink_message_t &msg);
    struct {
        int64_t sent_ts1;
        uint32_t last_sent_ms;
        const uint16_t interval_ms = 10000;
    }  _timesync_request;

    void handle_statustext(const mavlink_message_t &msg) const;
    void handle_named_value(const mavlink_message_t &msg) const;

    bool telemetry_delayed() const;

    MAV_RESULT handle_command_run_prearm_checks(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_flash_bootloader(const mavlink_command_int_t &packet);

    // generally this should not be overridden; Plane overrides it to ensure
    // failsafe isn't triggered during calibration
    virtual MAV_RESULT handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg);

    virtual MAV_RESULT _handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
    virtual MAV_RESULT _handle_command_preflight_calibration_baro(const mavlink_message_t &msg);

#if AP_MISSION_ENABLED
    virtual MAV_RESULT handle_command_do_set_mission_current(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_do_jump_tag(const mavlink_command_int_t &packet);
#endif
    MAV_RESULT handle_command_battery_reset(const mavlink_command_int_t &packet);
    void handle_command_long(const mavlink_message_t &msg);
    MAV_RESULT handle_command_accelcal_vehicle_pos(const mavlink_command_int_t &packet);

#if HAL_MOUNT_ENABLED
    virtual MAV_RESULT handle_command_mount(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
#endif

    MAV_RESULT handle_command_mag_cal(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_fixed_mag_cal_yaw(const mavlink_command_int_t &packet);

    MAV_RESULT handle_command_camera(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_do_set_roi(const mavlink_command_int_t &packet);
    virtual MAV_RESULT handle_command_do_set_roi(const Location &roi_loc);
    MAV_RESULT handle_command_do_gripper(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_do_sprayer(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_do_set_mode(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_get_home_position(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_do_fence_enable(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_debug_trap(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_set_ekf_source_set(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_airframe_configuration(const mavlink_command_int_t &packet);

    /*
      handle MAV_CMD_CAN_FORWARD and CAN_FRAME messages for CAN over MAVLink
     */
    void can_frame_callback(uint8_t bus, const AP_HAL::CANFrame &);
#if HAL_CANMANAGER_ENABLED
    MAV_RESULT handle_can_forward(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
#endif
    void handle_can_frame(const mavlink_message_t &msg) const;

    void handle_optical_flow(const mavlink_message_t &msg);

    void handle_manual_control(const mavlink_message_t &msg);
    void handle_radio_rc_channels(const mavlink_message_t &msg);

    // default empty handling of LANDING_TARGET
    virtual void handle_landing_target(const mavlink_landing_target_t &packet, uint32_t timestamp_ms) { }
    // vehicle-overridable message send function
    virtual bool try_send_message(enum ap_message id);
    virtual void send_global_position_int();

    // message sending functions:
    bool try_send_mission_message(enum ap_message id);
    void send_hwstatus();
    void handle_data_packet(const mavlink_message_t &msg);

    // these two methods are called after current_loc is updated:
    virtual int32_t global_position_int_alt() const;
    virtual int32_t global_position_int_relative_alt() const;

    virtual float vfr_hud_climbrate() const;
    virtual float vfr_hud_airspeed() const;
    virtual int16_t vfr_hud_throttle() const { return 0; }
#if AP_AHRS_ENABLED
    virtual float vfr_hud_alt() const;
    MAV_RESULT handle_command_do_set_global_origin(const mavlink_command_int_t &packet);
#endif

#if HAL_HIGH_LATENCY2_ENABLED
    virtual int16_t high_latency_target_altitude() const { return 0; }
    virtual uint8_t high_latency_tgt_heading() const { return 0; }
    virtual uint16_t high_latency_tgt_dist() const { return 0; }
    virtual uint8_t high_latency_tgt_airspeed() const { return 0; }
    virtual uint8_t high_latency_wind_speed() const { return 0; }
    virtual uint8_t high_latency_wind_direction() const { return 0; }
    int8_t high_latency_air_temperature() const;

    MAV_RESULT handle_control_high_latency(const mavlink_command_int_t &packet);

#endif // HAL_HIGH_LATENCY2_ENABLED
    
    static constexpr const float magic_force_arm_value = 2989.0f;
    static constexpr const float magic_force_arm_disarm_value = 21196.0f;

    void manual_override(class RC_Channel *c, int16_t value_in, uint16_t offset, float scaler, const uint32_t tnow, bool reversed = false);

    uint8_t receiver_rssi() const;

    /*
      correct an offboard timestamp in microseconds to a local time
      since boot in milliseconds
     */
    uint32_t correct_offboard_timestamp_usec_to_ms(uint64_t offboard_usec, uint16_t payload_size);

#if AP_MAVLINK_COMMAND_LONG_ENABLED
    // converts a COMMAND_LONG packet to a COMMAND_INT packet, where
    // the command-long packet is assumed to be in the supplied frame.
    // If location is not present in the command then just omit frame.
    // this method ensures the passed-in structure is entirely
    // initialised.
    virtual void convert_COMMAND_LONG_to_COMMAND_INT(const mavlink_command_long_t &in, mavlink_command_int_t &out, MAV_FRAME frame = MAV_FRAME_GLOBAL_RELATIVE_ALT);
    virtual bool mav_frame_for_command_long(MAV_FRAME &fame, MAV_CMD packet_command) const;
    MAV_RESULT try_command_long_as_command_int(const mavlink_command_long_t &packet, const mavlink_message_t &msg);
#endif

    // methods to extract a Location object from a command_int
    bool location_from_command_t(const mavlink_command_int_t &in, Location &out);

private:

    // define the two objects used for parsing incoming messages:
    mavlink_message_t _channel_buffer;
    mavlink_status_t _channel_status;

    const AP_SerialManager::UARTState *uartstate;

    // last time we got a non-zero RSSI from RADIO_STATUS
    static struct LastRadioStatus {
        uint32_t remrssi_ms;
        uint8_t rssi;
        uint32_t received_ms; // time RADIO_STATUS received
        uint8_t txbuf = 100;
    } last_radio_status;

    enum class Flags {
        USING_SIGNING = (1<<0),
        ACTIVE = (1<<1),
        STREAMING = (1<<2),
        PRIVATE = (1<<3),
        LOCKED = (1<<4),
    };
    void log_mavlink_stats();

    MAV_RESULT _set_mode_common(const uint8_t base_mode, const uint32_t custom_mode);

    // send a (textual) message to the GCS that a received message has
    // been deprecated
    uint32_t last_deprecation_warning_send_time_ms;
    const char *last_deprecation_message;

    // time we last saw traffic from our GCS.  Note that there is an
    // identically named field in GCS:: which is the most recent of
    // each of the GCS_MAVLINK backends
    uint32_t _sysid_gcs_last_seen_time_ms;

    void service_statustext(void);

    MAV_RESULT handle_servorelay_message(const mavlink_command_int_t &packet);
    bool send_relay_status() const;

    static bool command_long_stores_location(const MAV_CMD command);

    bool calibrate_gyros();

    /// The stream we are communicating over
    AP_HAL::UARTDriver *_port;

    /// Perform queued sending operations
    ///
    enum ap_var_type            _queued_parameter_type; ///< type of the next
                                                        // parameter
    AP_Param::ParamToken        _queued_parameter_token; ///AP_Param token for
                                                         // next() call
    uint16_t                    _queued_parameter_index; ///< next queued
                                                         // parameter's index
    uint16_t                    _queued_parameter_count; ///< saved count of
                                                         // parameters for
                                                         // queued send
    uint32_t                    _queued_parameter_send_time_ms;

    // number of extra ms to add to slow things down for the radio
    uint16_t         stream_slowdown_ms;

    // outbound ("deferred message") queue.

    // "special" messages such as heartbeat, next_param etc are stored
    // separately to stream-rated messages like AHRS2 etc.  If these
    // were to be stored in buckets then they would be slowed down
    // based on stream_slowdown, which we have not traditionally done.
    struct deferred_message_t {
        const ap_message id;
        uint16_t interval_ms;
        uint16_t last_sent_ms; // from AP_HAL::millis16()
    } deferred_message[3] = {
        { MSG_HEARTBEAT, },
        { MSG_NEXT_PARAM, },
#if HAL_HIGH_LATENCY2_ENABLED
        { MSG_HIGH_LATENCY2, },
#endif
    };
    // returns index of id in deferred_message[] or -1 if not present
    int8_t get_deferred_message_index(const ap_message id) const;
    // returns index of a message in deferred_message[] which should
    // be sent (or -1 if none to send at the moment)
    int8_t deferred_message_to_send_index(uint16_t now16_ms);
    // cache of which deferred message should be sent next:
    int8_t next_deferred_message_to_send_cache = -1;

    struct deferred_message_bucket_t {
        Bitmask<MSG_LAST> ap_message_ids;
        uint16_t interval_ms;
        uint16_t last_sent_ms; // from AP_HAL::millis16()
    };
    deferred_message_bucket_t deferred_message_bucket[10];
    static const uint8_t no_bucket_to_send = -1;
    static const ap_message no_message_to_send = (ap_message)-1;
    uint8_t sending_bucket_id = no_bucket_to_send;
    Bitmask<MSG_LAST> bucket_message_ids_to_send;

    ap_message next_deferred_bucket_message_to_send(uint16_t now16_ms);
    void find_next_bucket_to_send(uint16_t now16_ms);
    void remove_message_from_bucket(int8_t bucket, ap_message id);

    // bitmask of IDs the code has spontaneously decided it wants to
    // send out.  Examples include HEARTBEAT (gcs_send_heartbeat)
    Bitmask<MSG_LAST> pushed_ap_message_ids;

    // returns true if it is OK to send a message while we are in
    // delay callback.  In particular, when we are doing sensor init
    // we still send heartbeats.
    bool should_send_message_in_delay_callback(const ap_message id) const;

    // if true is returned, interval will contain the default interval for id
    bool get_default_interval_for_ap_message(const ap_message id, uint16_t &interval) const;
    //  if true is returned, interval will contain the default interval for id
    // returns an interval in milliseconds for any ap_message in stream id
    uint16_t get_interval_for_stream(GCS_MAVLINK::streams id) const;
    // set an inverval for a specific mavlink message.  Returns false
    // on failure (typically because there is no mapping from that
    // mavlink ID to an ap_message)
    bool set_mavlink_message_id_interval(const uint32_t mavlink_id,
                                         const uint16_t interval_ms);
    // map a mavlink ID to an ap_message which, if passed to
    // try_send_message, will cause a mavlink message with that id to
    // be emitted.  Returns MSG_LAST if no such mapping exists.
    ap_message mavlink_id_to_ap_message_id(const uint32_t mavlink_id) const;
    // set the interval at which an ap_message should be emitted (in ms)
    bool set_ap_message_interval(enum ap_message id, uint16_t interval_ms);
    // call set_ap_message_interval for each entry in a stream,
    // the interval being based on the stream's rate
    void initialise_message_intervals_for_stream(GCS_MAVLINK::streams id);
    // call initialise_message_intervals_for_stream on every stream:
    void initialise_message_intervals_from_streamrates();
    // boolean that indicated that message intervals have been set
    // from streamrates:
    bool deferred_messages_initialised;
#if HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED
    // read configuration files from (e.g.) SD and ROMFS, set
    // intervals from same
    void initialise_message_intervals_from_config_files();
    // read file, set message intervals from it:
    void get_intervals_from_filepath(const char *path, DefaultIntervalsFromFiles &);
#endif
    // return interval deferred message bucket should be sent after.
    // When sending parameters and waypoints this may be longer than
    // the interval specified in "deferred"
    uint16_t get_reschedule_interval_ms(const deferred_message_bucket_t &deferred) const;

    bool do_try_send_message(const ap_message id);

    // time when we missed sending a parameter for GCS
    static uint32_t reserve_param_space_start_ms;
    
    // bitmask of what mavlink channels are active
    static uint8_t mavlink_active;

    // bitmask of what mavlink channels are private
    static uint8_t mavlink_private;

    // bitmask of what mavlink channels are streaming
    static uint8_t chan_is_streaming;

    // mavlink routing object
    static MAVLink_routing routing;

    struct pending_param_request {
        mavlink_channel_t chan;
        int16_t param_index;
        char param_name[AP_MAX_NAME_SIZE+1];
    };

    struct pending_param_reply {
        mavlink_channel_t chan;        
        float value;
        enum ap_var_type p_type;
        int16_t param_index;
        uint16_t count;
        char param_name[AP_MAX_NAME_SIZE+1];
    };

    // queue of pending parameter requests and replies
    static ObjectBuffer<pending_param_request> param_requests;
    static ObjectBuffer<pending_param_reply> param_replies;

    // have we registered the IO timer callback?
    static bool param_timer_registered;

    // IO timer callback for parameters
    void param_io_timer(void);

    uint8_t send_parameter_async_replies();

#if AP_MAVLINK_FTP_ENABLED
    enum class FTP_OP : uint8_t {
        None = 0,
        TerminateSession = 1,
        ResetSessions = 2,
        ListDirectory = 3,
        OpenFileRO = 4,
        ReadFile = 5,
        CreateFile = 6,
        WriteFile = 7,
        RemoveFile = 8,
        CreateDirectory = 9,
        RemoveDirectory = 10,
        OpenFileWO = 11,
        TruncateFile = 12,
        Rename = 13,
        CalcFileCRC32 = 14,
        BurstReadFile = 15,
        Ack = 128,
        Nack = 129,
    };

    enum class FTP_ERROR : uint8_t {
        None = 0,
        Fail = 1,
        FailErrno = 2,
        InvalidDataSize = 3,
        InvalidSession = 4,
        NoSessionsAvailable = 5,
        EndOfFile = 6,
        UnknownCommand = 7,
        FileExists = 8,
        FileProtected = 9,
        FileNotFound = 10,
    };

    struct pending_ftp {
        uint32_t offset;
        mavlink_channel_t chan;        
        uint16_t seq_number;
        FTP_OP opcode;
        FTP_OP req_opcode;
        bool  burst_complete;
        uint8_t size;
        uint8_t session;
        uint8_t sysid;
        uint8_t compid;
        uint8_t data[239];
    };

    enum class FTP_FILE_MODE {
        Read,
        Write,
    };

    struct ftp_state {
        ObjectBuffer<pending_ftp> *requests;

        // session specific info, currently only support a single session over all links
        int fd = -1;
        FTP_FILE_MODE mode; // work around AP_Filesystem not supporting file modes
        int16_t current_session;
        uint32_t last_send_ms;
        uint8_t need_banner_send_mask;
    };
    static struct ftp_state ftp;

    static void ftp_error(struct pending_ftp &response, FTP_ERROR error); // FTP helper method for packing a NAK
    static bool ftp_check_name_len(const struct pending_ftp &request);
    static int gen_dir_entry(char *dest, size_t space, const char * path, const struct dirent * entry); // FTP helper for emitting a dir response
    static void ftp_list_dir(struct pending_ftp &request, struct pending_ftp &response);

    bool ftp_init(void);
    void handle_file_transfer_protocol(const mavlink_message_t &msg);
    bool send_ftp_reply(const pending_ftp &reply);
    void ftp_worker(void);
    void ftp_push_replies(pending_ftp &reply);
#endif  // AP_MAVLINK_FTP_ENABLED

    void send_distance_sensor(const class AP_RangeFinder_Backend *sensor, const uint8_t instance) const;

    virtual bool handle_guided_request(AP_Mission::Mission_Command &cmd) { return false; };
    virtual void handle_change_alt_request(Location &location) {};
    void handle_common_mission_message(const mavlink_message_t &msg);

    virtual void handle_manual_control_axes(const mavlink_manual_control_t &packet, const uint32_t tnow) {};

    void handle_vicon_position_estimate(const mavlink_message_t &msg);
    void handle_vision_position_estimate(const mavlink_message_t &msg);
    void handle_global_vision_position_estimate(const mavlink_message_t &msg);
    void handle_att_pos_mocap(const mavlink_message_t &msg);
    void handle_odometry(const mavlink_message_t &msg);
    void handle_common_vision_position_estimate_data(const uint64_t usec,
                                                     const float x,
                                                     const float y,
                                                     const float z,
                                                     const float roll,
                                                     const float pitch,
                                                     const float yaw,
                                                     const float covariance[21],
                                                     const uint8_t reset_counter,
                                                     const uint16_t payload_size);
    void handle_vision_speed_estimate(const mavlink_message_t &msg);
    void handle_landing_target(const mavlink_message_t &msg);
    void handle_generator_message(const mavlink_message_t &msg);

    void lock_channel(const mavlink_channel_t chan, bool lock);

    mavlink_signing_t signing;
    static mavlink_signing_streams_t signing_streams;
    static uint32_t last_signing_save_ms;

    static StorageAccess _signing_storage;
    static bool signing_key_save(const struct SigningKey &key);
    static bool signing_key_load(struct SigningKey &key);
    void load_signing_key(void);
    bool signing_enabled(void) const;
    static void save_signing_timestamp(bool force_save_now);

#if HAL_MAVLINK_INTERVALS_FROM_FILES_ENABLED
    // structure containing default intervals read from files for this
    // link:
    DefaultIntervalsFromFiles *default_intervals_from_files;
#endif

    // alternative protocol handler support
    struct {
        GCS_MAVLINK::protocol_handler_fn_t handler;
        uint32_t last_mavlink_ms;
        uint32_t last_alternate_ms;
        bool active;
    } alternative;

    JitterCorrection lag_correction;
    
    // we cache the current location and send it even if the AHRS has
    // no idea where we are:
    Location global_position_current_loc;

    uint8_t last_tx_seq;
    uint16_t send_packet_count;
    uint16_t out_of_space_to_send_count; // number of times HAVE_PAYLOAD_SPACE and friends have returned false

#if GCS_DEBUG_SEND_MESSAGE_TIMINGS
    struct {
        uint32_t longest_time_us;
        ap_message longest_id;
        uint32_t no_space_for_message;
        uint16_t statustext_last_sent_ms;
        uint32_t behind;
        uint32_t out_of_time;
        uint16_t fnbts_maxtime;
        uint32_t max_retry_deferred_body_us;
        uint8_t max_retry_deferred_body_type;
    } try_send_message_stats;
    uint16_t max_slowdown_ms;
#endif

    uint32_t last_mavlink_stats_logged;

    uint8_t last_battery_status_idx;

    // if we've ever sent a DISTANCE_SENSOR message out of an
    // orientation we continue to send it out, even if it is not
    // longer valid.
    uint8_t proximity_ever_valid_bitmask;

    // true if we should NOT do MAVLink on this port (usually because
    // someone's doing SERIAL_CONTROL over mavlink)
    bool _locked;

    // Handling of AVAILABLE_MODES
    struct {
        bool should_send;
        // Note these start at 1
        uint8_t requested_index;
        uint8_t next_index;
    } available_modes;
    bool send_available_modes();
    bool send_available_mode_monitor();

};

/**
 * @class GCS
 * @brief Global Ground Control System Coordination Manager
 * 
 * @details This singleton class coordinates all MAVLink communication channels
 *          and provides global services for ground control system interaction.
 *          It manages multiple GCS_MAVLINK instances, handles message routing,
 *          coordinates telemetry distribution, and maintains system-wide
 *          communication state.
 *          
 *          Key responsibilities:
 *          - Multi-channel MAVLink communication coordination
 *          - Global message broadcasting and routing
 *          - Parameter management across all channels
 *          - Mission protocol coordination
 *          - System-wide telemetry and status distribution
 *          - Alternative protocol integration (FrSky, LTM, DEVO)
 *          
 *          The class uses the singleton pattern to ensure single point of
 *          coordination for all ground control system communication.
 * 
 * @note Must be instantiated as singleton - multiple instances will cause panic in SITL
 * @warning Critical for flight safety - handles all ground control communication
 * 
 * @see GCS_MAVLINK for individual channel management
 * @see mavlink_channel_t for channel identification
 */
class GCS
{

public:

    /**
     * @brief Construct global GCS coordination singleton
     * 
     * @details Initializes the global GCS manager as a singleton instance.
     *          Sets up parameter defaults and ensures only one instance exists
     *          system-wide. Multiple instantiation attempts will trigger panic
     *          in SITL builds.
     * 
     * @warning Will panic in SITL if multiple instances are created
     * @note Automatically registers parameter defaults during construction
     */
    GCS() {
        if (_singleton  == nullptr) {
            _singleton = this;
        } else {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
            // this is a serious problem, but we don't need to kill a
            // real vehicle
            AP_HAL::panic("GCS must be singleton");
#endif
        }

        AP_Param::setup_object_defaults(this, var_info);
    };

    /**
     * @brief Get singleton instance of global GCS manager
     * 
     * @details Returns pointer to the singleton GCS instance for global
     *          access to ground control system coordination functions.
     *          All system components should use this method for GCS access.
     * 
     * @return Pointer to singleton GCS instance, nullptr if not initialized
     * 
     * @note Returns nullptr if GCS singleton has not been constructed yet
     * @warning Caller must check for nullptr return value
     */
    static class GCS *get_singleton() {
        return _singleton;
    }

    /**
     * @brief Parameter configuration structure for GCS global settings
     * 
     * @details Defines the parameter group information for global GCS
     *          configuration including system ID, GCS system ID, and
     *          communication options that apply across all channels.
     */
    static const struct AP_Param::GroupInfo        var_info[];

    /**
     * @brief Get vehicle-specific custom flight mode value
     * 
     * @details Returns the current custom mode value that identifies the
     *          specific flight mode within the vehicle type. This value is
     *          transmitted in heartbeat messages for ground control station
     *          mode display and logging.
     * 
     * @return Current custom mode identifier
     * 
     * @note Pure virtual - must be implemented by vehicle-specific classes
     * @see MAV_MODE for base mode definitions
     */
    virtual uint32_t custom_mode() const = 0;

    /**
     * @brief Get MAVLink frame type identifier for this vehicle
     * 
     * @details Returns the MAV_TYPE enumeration value identifying the
     *          vehicle platform type (quadrotor, fixed wing, rover, etc.).
     *          Used by ground control stations for appropriate UI and
     *          parameter presentation.
     * 
     * @return MAV_TYPE enumeration value for this vehicle
     * 
     * @note Pure virtual - must be implemented by vehicle-specific classes
     * @see MAV_TYPE enumeration for available vehicle types
     */
    virtual MAV_TYPE frame_type() const = 0;

    /**
     * @brief Get human-readable frame type description string
     * 
     * @details Returns an optional human-readable string describing the
     *          specific vehicle frame or configuration. Used for enhanced
     *          ground control station display and logging identification.
     * 
     * @return Pointer to frame description string, nullptr if not available
     * 
     * @note Default implementation returns nullptr - vehicle classes may override
     */
    virtual const char* frame_string() const { return nullptr; }

    /**
     * @brief Status text message queue entry structure
     * 
     * @details Defines the structure for queued status text messages including
     *          the MAVLink message data, creation timestamp, and channel mask
     *          indicating which channels should receive the message.
     */
    struct statustext_t {
        mavlink_statustext_t    msg;                ///< MAVLink status text message data
        uint16_t                entry_created_ms;   ///< Message creation timestamp
        uint8_t                 bitmask;            ///< Channel mask for message distribution
    };

    /**
     * @brief Thread-safe status text message queue
     * 
     * @details Manages queued status text messages with thread-safe access
     *          and automatic pruning of old messages. Enables safe text
     *          message generation from multiple threads including interrupt
     *          contexts.
     * 
     * @note Inherits from ObjectArray for efficient storage management
     * @warning All access must be protected by semaphore for thread safety
     */
    class StatusTextQueue : public ObjectArray<statustext_t> {
    public:
        using ObjectArray::ObjectArray;

        /**
         * @brief Get semaphore for thread-safe queue access
         * 
         * @return Reference to internal semaphore for locking
         * 
         * @note Must be acquired before any queue operations
         */
        HAL_Semaphore &semaphore() { return _sem; }

        /**
         * @brief Remove old messages from queue to prevent overflow
         * 
         * @details Removes expired or redundant messages from the queue
         *          to maintain reasonable memory usage and prevent buffer
         *          overflow during high message rate periods.
         * 
         * @note Called automatically during queue management
         */
        void prune();

    private:
        HAL_Semaphore _sem;         ///< Thread safety semaphore
        uint32_t last_prune_ms;     ///< Timestamp of last pruning operation
    };

    /**
     * @brief Access the global status text message queue
     * 
     * @details Provides access to the system-wide status text queue for
     *          message generation and transmission coordination. Queue is
     *          thread-safe and handles distribution to multiple channels.
     * 
     * @return Reference to global status text queue
     * 
     * @note Thread-safe access through queue's internal semaphore
     * @see StatusTextQueue for usage details
     */
    StatusTextQueue &statustext_queue() {
        return _statustext_queue;
    }

    /**
     * @brief Get configured ground control station system ID
     * 
     * @details Returns the system ID that this vehicle expects to receive
     *          commands from. Used for command validation and GCS failsafe
     *          monitoring. Set via MAV_GCS_SYSID parameter.
     * 
     * @return Expected GCS system ID (1-255)
     * 
     * @note Commands from other system IDs may be ignored depending on configuration
     * @see sysid_mygcs_last_seen_time_ms() for connection monitoring
     */
    uint8_t sysid_gcs() const { return uint8_t(mav_gcs_sysid); }

    /**
     * @brief Get timestamp of last valid traffic from designated GCS
     * 
     * @details Returns system timestamp when valid traffic (heartbeats,
     *          manual control messages, commands) was last received from
     *          the designated ground control station. Used for GCS failsafe
     *          monitoring and connection health assessment.
     * 
     * @return Timestamp in milliseconds since system boot
     * 
     * @note Traffic includes heartbeats and control messages from correct GCS system ID
     * @warning Stale timestamps may trigger GCS failsafe conditions
     */
    uint32_t sysid_mygcs_last_seen_time_ms() const {
        return _sysid_gcs_last_seen_time_ms;
    }

    /**
     * @brief Record valid traffic from designated ground control station
     * 
     * @details Updates the global timestamp tracking when valid traffic
     *          has been received from the designated GCS. Typically called
     *          from individual channel handlers when valid GCS traffic is detected.
     * 
     * @param[in] seen_time_ms Timestamp when traffic was observed
     * 
     * @note Usually called from GCS_MAVLINK::sysid_mygcs_seen() only
     * @warning Affects system-wide GCS failsafe state
     */
    void sysid_mygcs_seen(uint32_t seen_time_ms) {
        _sysid_gcs_last_seen_time_ms = seen_time_ms;
    }

    /**
     * @brief Broadcast message to all active communication channels
     * 
     * @details Sends a pre-formatted MAVLink message to all currently active
     *          channels simultaneously. Used for system-wide announcements
     *          and critical status updates that all ground control stations
     *          should receive.
     * 
     * @param[in] msgid MAVLink message ID
     * @param[in] pkt Pre-formatted message packet data
     * 
     * @note Only sends to channels marked as active in channel mask
     * @warning Message must be pre-formatted and valid for all channel types
     */
    void send_to_active_channels(uint32_t msgid, const char *pkt);

    /**
     * @brief Send formatted text message to all appropriate channels
     * 
     * @details Formats and queues a status text message for transmission
     *          to all channels that should receive text messages. Provides
     *          printf-style formatting for convenient message generation.
     * 
     * @param[in] severity Message severity level (MAV_SEVERITY_*)
     * @param[in] fmt Printf-style format string
     * @param[in] ... Variable arguments for format string
     * 
     * @note Thread-safe for use from multiple contexts including interrupts
     * @warning Long format strings may be truncated to fit MAVLink limits
     */
    void send_text(MAV_SEVERITY severity, const char *fmt, ...) FMT_PRINTF(3, 4);

    /**
     * @brief Send formatted text message using va_list arguments
     * 
     * @details Version of send_text that accepts pre-processed variable
     *          argument list. Used internally and by wrapper functions
     *          that need to pass through variable arguments.
     * 
     * @param[in] severity Message severity level
     * @param[in] fmt Printf-style format string
     * @param[in] arg_list Pre-processed variable argument list
     * 
     * @note Called internally by send_text()
     */
    void send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list);

    /**
     * @brief Send formatted text message to specific channel mask
     * 
     * @details Virtual method allowing vehicle-specific control over which
     *          channels receive status text messages. Enables filtering
     *          messages based on channel type or priority level.
     * 
     * @param[in] severity Message severity level
     * @param[in] fmt Printf-style format string
     * @param[in] arg_list Variable argument list
     * @param[in] mask Channel mask specifying target channels
     * 
     * @note Virtual method may be overridden by vehicle-specific classes
     */
    virtual void send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list, uint8_t mask);

    /**
     * @brief Get channel mask for status text message distribution
     * 
     * @details Returns bit mask indicating which channels should receive
     *          status text messages based on their configuration and
     *          connection status. Used for selective message distribution.
     * 
     * @return Bit mask with bits set for channels that should receive text
     * 
     * @note Mask considers channel activity and configuration settings
     */
    uint8_t statustext_send_channel_mask() const;

    /**
     * @brief Get MAVLink channel handler by index
     * 
     * @details Returns pointer to the GCS_MAVLINK instance managing
     *          the specified channel index. Enables direct access to
     *          individual channel operations and status.
     * 
     * @param[in] ofs Channel index (0-based)
     * @return Pointer to channel handler, nullptr if index invalid
     * 
     * @note Pure virtual - must be implemented by vehicle-specific classes
     * @warning Returns nullptr for invalid indices
     */
    virtual GCS_MAVLINK *chan(const uint8_t ofs) = 0;

    /**
     * @brief Get const MAVLink channel handler by index
     * 
     * @details Const version of chan() for read-only access to channel
     *          handlers when modification is not needed. Provides safe
     *          access for status queries and information retrieval.
     * 
     * @param[in] ofs Channel index (0-based)
     * @return Const pointer to channel handler, nullptr if index invalid
     * 
     * @note Pure virtual - must be implemented by vehicle-specific classes
     * @warning Returns nullptr for invalid indices
     */
    virtual const GCS_MAVLINK *chan(const uint8_t ofs) const = 0;

    /**
     * @brief Get number of valid GCS channel objects
     * 
     * @details Returns the total number of initialized and valid GCS_MAVLINK
     *          channel handlers. Used for iterating through all channels
     *          and determining system communication capacity.
     * 
     * @return Number of valid GCS channel objects
     * 
     * @note Count includes both active and inactive channels
     * @see chan() for accessing individual channels by index
     */
    uint8_t num_gcs() const { return _num_gcs; };

    /**
     * @brief Send message to all active channels
     * 
     * @details Queues the specified message for transmission on all active
     *          communication channels. Each channel will send the message
     *          according to its configured rate and bandwidth limitations.
     * 
     * @param[in] id Message identifier from ap_message enumeration
     * 
     * @note Message transmission timing depends on individual channel configuration
     * @see ap_message for available message identifiers
     */
    void send_message(enum ap_message id);

    /**
     * @brief Send mission waypoint reached notification
     * 
     * @details Transmits MISSION_ITEM_REACHED message to all active channels
     *          indicating that the specified mission waypoint has been reached.
     *          Used for mission progress reporting and ground control station updates.
     * 
     * @param[in] mission_index Index of reached mission waypoint
     * 
     * @note Sent automatically by mission execution logic
     * @warning Mission index should be valid within current loaded mission
     */
    void send_mission_item_reached_message(uint16_t mission_index);

    /**
     * @brief Send named floating point value for debugging/monitoring
     * 
     * @details Transmits a NAMED_VALUE_FLOAT message containing a labeled
     *          floating point value. Used for debugging, performance monitoring,
     *          and custom telemetry that doesn't fit standard message types.
     * 
     * @param[in] name Value label (up to 10 characters)
     * @param[in] value Floating point value to transmit
     * 
     * @note Name is truncated to 10 characters maximum
     * @warning Excessive usage may impact telemetry bandwidth
     */
    void send_named_float(const char *name, float value) const;

    /**
     * @brief Send parameter value to all active channels
     * 
     * @details Transmits PARAM_VALUE message containing the specified
     *          parameter information to all active channels. Used during
     *          parameter download sequences and individual parameter requests.
     * 
     * @param[in] param_name Parameter name string
     * @param[in] param_type ArduPilot parameter type classification
     * @param[in] param_value Current parameter value
     * 
     * @note Coordinates parameter transmission across multiple channels
     * @see ap_var_type for parameter type definitions
     */
    void send_parameter_value(const char *param_name,
                              ap_var_type param_type,
                              float param_value);

    // an array of objects used to handle each of the different
    // protocol types we support.  This is indexed by the enumeration
    // MAV_MISSION_TYPE, taking advantage of the fact that fence,
    // mission and rally have values 0, 1 and 2.  Indexing should be via
    // get_prot_for_mission_type to do bounds checking.
    static class MissionItemProtocol *missionitemprotocols[3];
    class MissionItemProtocol *get_prot_for_mission_type(const MAV_MISSION_TYPE mission_type) const;
    void try_send_queued_message_for_type(MAV_MISSION_TYPE type) const;

    /**
     * @brief Process outbound message transmission for all channels
     * 
     * @details Calls update_send() on all active GCS_MAVLINK instances
     *          to process queued outbound messages and manage telemetry
     *          streaming. Coordinates bandwidth allocation across channels.
     * 
     * @note Should be called regularly from main system loop
     * @warning Irregular calling may cause telemetry interruptions
     */
    void update_send();

    /**
     * @brief Process inbound message reception for all channels
     * 
     * @details Calls update_receive() on all active GCS_MAVLINK instances
     *          to parse incoming messages and dispatch them to appropriate
     *          handlers. Manages message routing and processing coordination.
     * 
     * @note Should be called regularly from main system loop
     * @warning Delayed processing may cause message buffer overflow
     */
    void update_receive();

    /**
     * @brief Get minimum scheduler time required before MAVLink transmission
     * 
     * @details Returns the minimum time (in microseconds) that must remain
     *          in the main scheduler loop before MAVLink message transmission
     *          is permitted. Ensures flight control loops maintain priority
     *          over communication operations.
     * 
     * @return Minimum remaining time in microseconds (default: 200µs)
     * 
     * @note Virtual method allowing vehicle-specific timing requirements
     * @warning Insufficient time remaining will defer message transmission
     */
    virtual uint16_t min_loop_time_remaining_for_message_send_us() const {
        return 200;
    }

    /**
     * @brief Initialize global GCS system and all communication channels
     * 
     * @details Performs complete GCS system initialization including:
     *          - Channel setup and configuration
     *          - Protocol initialization
     *          - Parameter loading
     *          - Mission protocol setup
     *          - Alternative protocol initialization (FrSky, LTM, etc.)
     * 
     * @note Must be called after vehicle initialization is complete
     * @warning Critical for establishing ground control communication
     */
    void init();

    /**
     * @brief Setup console communication channel
     * 
     * @details Initializes the primary console communication channel,
     *          typically UART0, for ground control station communication.
     *          Handles hardware configuration and protocol setup.
     * 
     * @note Called during system initialization sequence
     * @see setup_uarts() for additional channel setup
     */
    void setup_console();

    /**
     * @brief Setup all configured UART channels for MAVLink communication
     * 
     * @details Initializes all UART channels configured for MAVLink
     *          communication based on SERIAL parameters. Creates GCS_MAVLINK
     *          instances for each configured channel and handles hardware setup.
     * 
     * @note Called during GCS initialization after parameter loading
     * @warning Misconfigured SERIAL parameters may prevent channel setup
     */
    void setup_uarts();

    /**
     * @brief GCS configuration option flags
     * 
     * @details Defines configuration options that modify GCS behavior
     *          globally across all channels. Options are stored in
     *          parameters and affect security and operational characteristics.
     */
    enum class Option {
        GCS_SYSID_ENFORCE = (1U << 0),  ///< Enforce GCS system ID checking for commands
    };

    /**
     * @brief Check if specific GCS option is enabled
     * 
     * @details Tests whether a specific configuration option is currently
     *          enabled in the global GCS options parameter. Used for
     *          conditional behavior modification based on user configuration.
     * 
     * @param[in] option Option flag to test
     * @return true if option is enabled
     * @return false if option is disabled
     * 
     * @note Options are stored in MAV_OPTIONS parameter
     * @see Option enumeration for available options
     */
    bool option_is_enabled(Option option) const {
        return (mav_options & (uint16_t)option) != 0;
    }

    /**
     * @brief Check if parameter modification is currently allowed
     * 
     * @details Returns whether parameter modifications via PARAM_SET messages
     *          or MAVLink FTP file upload should be processed. Used for
     *          security control during critical flight phases or when
     *          parameter changes should be blocked.
     * 
     * @return true if parameter modifications are allowed
     * @return false if parameter modifications should be ignored
     * 
     * @note Default state is configurable via HAL_GCS_ALLOW_PARAM_SET_DEFAULT
     * @warning When disabled, all parameter changes will be silently ignored
     */
    bool get_allow_param_set() const {
        return allow_param_set;
    }

    /**
     * @brief Enable or disable parameter modification capability
     * 
     * @details Controls whether the GCS library will process parameter
     *          modification requests via PARAM_SET or MAVLink FTP. Can be
     *          used to temporarily block parameter changes during critical
     *          operations or for security purposes.
     * 
     * @param[in] new_allowed true to allow parameter modifications, false to block
     * 
     * @note Affects all channels and modification methods
     * @warning Disabling may confuse ground control stations expecting acknowledgment
     */
    void set_allow_param_set(bool new_allowed) {
        allow_param_set = new_allowed;
    }

    /**
     * @brief Check if insufficient time remains for message processing
     * 
     * @details Determines if insufficient time remains in the current
     *          scheduler loop to safely process MAVLink messages without
     *          affecting critical flight control timing. Used for load balancing.
     * 
     * @return true if insufficient time remains for message processing
     * @return false if sufficient time is available
     * 
     * @note Based on min_loop_time_remaining_for_message_send_us() threshold
     * @warning When true, message processing should be deferred to next loop
     */
    bool out_of_time() const;

#if AP_FRSKY_TELEM_ENABLED
    // frsky backend
    class AP_Frsky_Telem *frsky;
#endif

#if AP_LTM_TELEM_ENABLED
    // LTM backend
    AP_LTM_Telem ltm_telemetry;
#endif

#if AP_DEVO_TELEM_ENABLED
    // Devo backend
    AP_DEVO_Telem devo_telemetry;
#endif

    // install an alternative protocol handler
    bool install_alternative_protocol(mavlink_channel_t chan, GCS_MAVLINK::protocol_handler_fn_t handler);

    // get the VFR_HUD throttle
    int16_t get_hud_throttle(void) const {
        const GCS_MAVLINK *link = chan(0);
        if (link == nullptr) {
            return 0;
        }
        return link->vfr_hud_throttle();
    }

    // update uart pass-thru
    void update_passthru();

    /**
     * @brief Get system-wide sensor status flags for telemetry reporting
     * 
     * @details Retrieves the current sensor status bitmasks indicating which
     *          sensors are present, enabled, and healthy across the entire
     *          system. Used for SYS_STATUS message generation and system
     *          health monitoring by ground control stations.
     * 
     * @param[out] present Bitmask of sensors physically present in system
     * @param[out] enabled Bitmask of sensors currently enabled/configured
     * @param[out] health Bitmask of sensors reporting healthy status
     * 
     * @note Bitmasks use MAV_SYS_STATUS_SENSOR definitions
     * @warning Thread-safe access via internal semaphore protection
     * 
     * @see MAV_SYS_STATUS_SENSOR for sensor bit definitions
     */
    void get_sensor_status_flags(uint32_t &present, uint32_t &enabled, uint32_t &health);

    /**
     * @brief Check if vehicle initialization is complete
     * 
     * @details Virtual method indicating whether the vehicle has completed
     *          its initialization sequence and is ready for normal operation.
     *          Used by GCS to determine when full telemetry should begin.
     * 
     * @return true if vehicle initialization is complete
     * @return false if vehicle is still initializing
     * 
     * @note Default implementation returns true - vehicles may override
     * @warning Affects telemetry startup timing and ground control station display
     */
    virtual bool vehicle_initialised() const { return true; }

    /**
     * @brief Check if simple flight mode is currently active
     * 
     * @details Virtual method indicating whether the vehicle is operating
     *          in a "simple" mode where control inputs are simplified or
     *          modified for easier operation. Used for ground control
     *          station mode indication.
     * 
     * @return true if simple mode is active
     * @return false if normal control mode is active
     * 
     * @note Default returns false - vehicle classes override as needed
     * @see supersimple_input_active() for enhanced simple modes
     */
    virtual bool simple_input_active() const { return false; }

    /**
     * @brief Check if super-simple flight mode is currently active
     * 
     * @details Virtual method indicating whether the vehicle is operating
     *          in an enhanced "super-simple" mode with additional input
     *          processing or restrictions. Used for ground control station
     *          mode indication and pilot assistance features.
     * 
     * @return true if super-simple mode is active
     * @return false if normal or simple mode is active
     * 
     * @note Default returns false - vehicle classes override as needed
     * @see simple_input_active() for basic simple mode
     */
    virtual bool supersimple_input_active() const { return false; }

    /**
     * @brief Set message transmission interval for specific port and message
     * 
     * @details Configures the transmission interval for a specific MAVLink
     *          message on a designated serial port. Primarily intended for
     *          use by Lua scripts to customize telemetry rates. Most other
     *          consumers should use channel-level interval functions.
     * 
     * @param[in] port_num Serial port number (0-based)
     * @param[in] msg_id MAVLink message ID to configure
     * @param[in] interval_us Transmission interval in microseconds
     * @return MAV_RESULT indicating success or failure reason
     * 
     * @note Designed for Lua script access - other code should use channel methods
     * @warning Invalid port numbers or message IDs will return failure codes
     */
    MAV_RESULT set_message_interval(uint8_t port_num, uint32_t msg_id, int32_t interval_us);

    /**
     * @brief Convert serial port number to MAVLink channel identifier
     * 
     * @details Maps a serial port number to the corresponding MAVLink
     *          channel identifier for message routing and configuration.
     *          Used internally for port-based message interval configuration.
     * 
     * @param[in] port_num Serial port number (0-based)
     * @return MAVLink channel number, or invalid value if port not found
     * 
     * @note Used internally by set_message_interval()
     * @warning Returns invalid channel for unconfigured ports
     */
    uint8_t get_channel_from_port_number(uint8_t port_num);

#if HAL_HIGH_LATENCY2_ENABLED
    bool high_latency_link_enabled;
    void enable_high_latency_connections(bool enabled);
    bool get_high_latency_status();
#endif // HAL_HIGH_LATENCY2_ENABLED

    /**
     * @brief Get this vehicle's MAVLink system ID
     * 
     * @details Returns the system ID that identifies this vehicle in
     *          MAVLink communications. Used in all outbound messages
     *          and for system identification by ground control stations.
     * 
     * @return Vehicle system ID (1-255)
     * 
     * @note Configured via SYSID_THISMAV parameter
     * @warning Duplicate system IDs on the same network will cause confusion
     */
    uint8_t sysid_this_mav() const { return sysid; }

    /**
     * @brief Get configured telemetry startup delay
     * 
     * @details Returns the delay period (in seconds) that telemetry
     *          transmission is delayed after system startup. Allows
     *          vehicle initialization to complete before full telemetry begins.
     * 
     * @return Telemetry delay in seconds
     * 
     * @note Configured via TELEM_DELAY parameter
     * @see init() for delay implementation
     */
    uint32_t telem_delay() const { return mav_telem_delay; }

#if AP_SCRIPTING_ENABLED
    /**
     * @brief Process MAVLink command from Lua scripting interface
     * 
     * @details Processes a COMMAND_INT packet received through the Lua
     *          scripting interface. Provides scripts with ability to
     *          generate and process MAVLink commands programmatically.
     * 
     * @param[in] packet COMMAND_INT packet structure from Lua script
     * @return MAV_RESULT indicating command processing result
     * 
     * @note Only available when scripting support is compiled in
     * @warning Scripts can potentially affect vehicle behavior - use carefully
     */
    MAV_RESULT lua_command_int_packet(const mavlink_command_int_t &packet);
#endif

    /**
     * @brief Get current available modes sequence number
     * 
     * @details Returns the sequence number for available flight modes,
     *          which is incremented whenever the set of available modes
     *          changes. Used by ground control stations to detect when
     *          mode lists need to be refreshed.
     * 
     * @return Current modes sequence number
     * 
     * @note Transmitted in AVAILABLE_MODES_MONITOR messages
     * @see available_modes_changed() for incrementing sequence
     */
    uint8_t get_available_modes_sequence() const { return available_modes_sequence; }

    /**
     * @brief Notify system that available flight modes have changed
     * 
     * @details Increments the available modes sequence number to indicate
     *          that the set of available flight modes has changed and
     *          ground control stations should refresh their mode lists.
     * 
     * @note Automatically updates sequence number for AVAILABLE_MODES_MONITOR
     * @warning Should only be called when modes actually change
     */
    void available_modes_changed() { available_modes_sequence += 1; }

protected:

    virtual GCS_MAVLINK *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) = 0;

    HAL_Semaphore control_sensors_sem; // protects the three bitmasks
    uint32_t control_sensors_present;
    uint32_t control_sensors_enabled;
    uint32_t control_sensors_health;
    virtual void update_vehicle_sensor_status_flags() {}

    static const struct AP_Param::GroupInfo *_chan_var_info[MAVLINK_COMM_NUM_BUFFERS];
    uint8_t _num_gcs;
    GCS_MAVLINK *_chan[MAVLINK_COMM_NUM_BUFFERS];

    // parameters
    AP_Int16                 sysid;
    AP_Int16                 mav_gcs_sysid;
    AP_Enum16<Option>        mav_options;
    AP_Int8                  mav_telem_delay;

private:

    static GCS *_singleton;

    void create_gcs_mavlink_backend(AP_HAL::UARTDriver &uart);

    char statustext_printf_buffer[256+1];

#if AP_GPS_ENABLED
    virtual AP_GPS::GPS_Status min_status_for_gps_healthy() const {
        // NO_FIX simply excludes NO_GPS
        return AP_GPS::GPS_Status::NO_FIX;
    }
#endif

    void update_sensor_status_flags();

    // time we last saw traffic from our GCS.  Note that there is an
    // identically named field in GCS_MAVLINK:: which is the most
    // recent time that backend saw traffic from MAV_GCS_SYSID
    uint32_t _sysid_gcs_last_seen_time_ms;

    void service_statustext(void);
#if HAL_MEM_CLASS <= HAL_MEM_CLASS_192 || CONFIG_HAL_BOARD == HAL_BOARD_SITL
    static const uint8_t _status_capacity = 7;
#else
    static const uint8_t _status_capacity = 30;
#endif

    // ephemeral state indicating whether the GCS (including via
    // PARAM_SET and upload of param values via FTP) should be allowed
    // to change parameter values:
    bool allow_param_set = HAL_GCS_ALLOW_PARAM_SET_DEFAULT;

    // queue of outgoing statustext messages.  Each entry consumes 58
    // bytes of RAM on stm32
    StatusTextQueue _statustext_queue{_status_capacity};

    // true if we have already allocated protocol objects:
    bool initialised_missionitemprotocol_objects;

    // true if update_send has ever been called:
    bool update_send_has_been_called;

    // handle passthru between two UARTs
    struct {
        bool enabled;
        bool timer_installed;
        AP_HAL::UARTDriver *port1;
        AP_HAL::UARTDriver *port2;
        uint32_t start_ms;
        uint32_t last_ms;
        uint32_t last_port1_data_ms;
        uint32_t baud1;
        uint32_t baud2;
        uint8_t parity1;
        uint8_t parity2;
        uint8_t timeout_s;
        HAL_Semaphore sem;
    } _passthru;

    // timer called to implement pass-thru
    void passthru_timer();

    // this contains the index of the GCS_MAVLINK backend we will
    // first call update_send on.  It is incremented each time
    // GCS::update_send is called so we don't starve later links of
    // time in which they are permitted to send messages.
    uint8_t first_backend_to_send;

    // Sequence number should be incremented when available modes changes
    // Sent in AVAILABLE_MODES_MONITOR msg
    uint8_t available_modes_sequence;
};

/**
 * @brief Get reference to global GCS singleton instance
 * 
 * @details Provides global access to the GCS singleton for all system
 *          components requiring ground control system communication.
 *          This is the primary entry point for GCS functionality throughout
 *          the ArduPilot system.
 * 
 * @return Reference to global GCS singleton instance
 * 
 * @note Singleton must be constructed before first call
 * @warning Critical system component - used throughout ArduPilot for all ground communication
 * 
 * @see GCS class for detailed interface documentation
 * @see GCS_MAVLINK for individual channel management
 */
GCS &gcs();

// send text when we do have a GCS
#if !defined(HAL_BUILD_AP_PERIPH)
#define GCS_SEND_TEXT(severity, format, args...) gcs().send_text(severity, format, ##args)
#define AP_HAVE_GCS_SEND_TEXT 1
#else
extern "C" {
    void can_printf_severity(uint8_t severity, const char *fmt, ...);
}
#define GCS_SEND_TEXT(severity, format, args...) can_printf_severity(severity, format, ##args)
#define AP_HAVE_GCS_SEND_TEXT 1
#endif

#define GCS_SEND_MESSAGE(msg) gcs().send_message(msg)

#elif defined(HAL_BUILD_AP_PERIPH) && !defined(STM32F1)

// map send text to can_printf() on larger AP_Periph boards
extern "C" {
    void can_printf_severity(uint8_t severity, const char *fmt, ...);
}
#define GCS_SEND_TEXT(severity, format, args...) can_printf_severity(severity, format, ##args)
#define GCS_SEND_MESSAGE(msg)
#define AP_HAVE_GCS_SEND_TEXT 1

/*
  we need a severity enum for the can_printf_severity function with no GCS present
 */
#ifndef HAVE_ENUM_MAV_SEVERITY
enum MAV_SEVERITY
{
    MAV_SEVERITY_EMERGENCY=0,
    MAV_SEVERITY_ALERT=1,
    MAV_SEVERITY_CRITICAL=2,
    MAV_SEVERITY_ERROR=3,
    MAV_SEVERITY_WARNING=4,
    MAV_SEVERITY_NOTICE=5,
    MAV_SEVERITY_INFO=6,
    MAV_SEVERITY_DEBUG=7,
    MAV_SEVERITY_ENUM_END=8,
};
#define HAVE_ENUM_MAV_SEVERITY
#endif

#else // HAL_GCS_ENABLED
// empty send text when we have no GCS
#define GCS_SEND_TEXT(severity, format, args...)
#define GCS_SEND_MESSAGE(msg)
#define AP_HAVE_GCS_SEND_TEXT 0

#endif // HAL_GCS_ENABLED
