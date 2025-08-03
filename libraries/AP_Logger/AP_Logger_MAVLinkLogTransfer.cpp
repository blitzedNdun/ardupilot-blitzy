/**
 * @file AP_Logger_MAVLinkLogTransfer.cpp
 * @brief MAVLink logfile transfer protocol implementation
 * 
 * @details This module implements the complete MAVLink log transfer protocol
 *          enabling ground control stations to enumerate, download, and manage
 *          flight log files stored on the flight controller. The implementation
 *          provides robust flow control, bandwidth adaptation, and concurrent
 *          access protection for reliable log data retrieval in field conditions.
 * 
 * @note This implementation requires both HAL_LOGGING_ENABLED and HAL_GCS_ENABLED
 *       to be defined at compile time for functionality to be available.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) ArduPilot Project Contributors
 */

/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <GCS_MAVLink/GCS_config.h>
#include <AP_Logger/AP_Logger_config.h>

#if HAL_LOGGING_ENABLED && HAL_GCS_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h> // for LOG_ENTRY

extern const AP_HAL::HAL& hal;

/**
 * @brief Central message handler for all MAVLink log transfer operations
 * 
 * @details This function serves as the main entry point for processing log-related
 *          MAVLink messages from ground control stations. It implements comprehensive
 *          authorization checks, state validation, and message routing to ensure
 *          secure and reliable log operations.
 * 
 * @param[in] link Reference to the GCS_MAVLINK channel handling the request
 * @param[in] msg  The decoded MAVLink message containing the log operation request
 * 
 * @note Security Considerations:
 *       - Vehicle must be disarmed for log downloads to prevent interference with flight operations
 *       - Write operations must be enabled (proxy for "not in mavlink delay")
 *       - Only one concurrent log transfer session is permitted per system
 * 
 * @warning Modifying this function affects all log transfer operations and should be
 *          thoroughly tested across different ground control station implementations
 * 
 * @see handle_log_request_list(), handle_log_request_data(), handle_log_request_erase(), handle_log_request_end()
 */
void AP_Logger::handle_log_message(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    // Security check: Prevent log operations during critical system states
    if (!WritesEnabled()) {
        // this is currently used as a proxy for "in_mavlink_delay"
        return;
    }
    
    // Safety check: Require disarmed state for log operations
    if (vehicle_is_armed()) {
        if (!_warned_log_disarm) {
            link.send_text(MAV_SEVERITY_ERROR, "Disarm for log download");
            _warned_log_disarm = true;
        }
        return;
    }
    
    // Reset disarm warning flag and update activity timestamp
    _warned_log_disarm = false;
    _last_mavlink_log_transfer_message_handled_ms = AP_HAL::millis();
    
    // Route message to appropriate handler based on message type
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_LOG_REQUEST_LIST:
        handle_log_request_list(link, msg);
        break;
    case MAVLINK_MSG_ID_LOG_REQUEST_DATA:
        handle_log_request_data(link, msg);
        break;
    case MAVLINK_MSG_ID_LOG_ERASE:
        handle_log_request_erase(link, msg);
        break;
    case MAVLINK_MSG_ID_LOG_REQUEST_END:
        handle_log_request_end(link, msg);
        break;
    }
}

/**
 * @brief Handle LOG_REQUEST_LIST messages to enumerate available log files
 * 
 * @details Processes requests from ground control stations to list available log files.
 *          This function implements the log enumeration protocol by validating request
 *          parameters, establishing transfer state, and initiating the listing sequence.
 *          The implementation includes concurrent access protection and range validation
 *          to ensure robust operation with multiple GCS clients.
 * 
 * @param[in] link Reference to the GCS_MAVLINK channel making the request
 * @param[in] msg  The decoded LOG_REQUEST_LIST message containing enumeration parameters
 * 
 * Protocol Flow:
 * 1. Validate no concurrent transfer is active
 * 2. Decode and validate start/end log indices
 * 3. Query backend for total number of available logs
 * 4. Establish transfer state and begin sending LOG_ENTRY messages
 * 
 * @note Concurrent Access Control:
 *       - Only one log transfer session is permitted at a time
 *       - Requests from different channels are rejected with informational message
 *       - Transfer state is protected by _log_send_sem semaphore
 * 
 * @warning The listing process continues asynchronously through handle_log_send_listing()
 *          calls during subsequent scheduler cycles
 * 
 * @see handle_log_send_listing(), TransferActivity::LISTING
 */
void AP_Logger::handle_log_request_list(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    WITH_SEMAPHORE(_log_send_sem);

    // Concurrent access protection: Only one transfer session allowed
    if (_log_sending_link != nullptr) {
        link.send_text(MAV_SEVERITY_INFO, "Log download in progress");
        return;
    }

    // Decode the log request parameters
    mavlink_log_request_list_t packet;
    mavlink_msg_log_request_list_decode(&msg, &packet);

    // Query backend for total number of available log files
    _log_num_logs = get_num_logs();

    // Handle empty log directory case
    if (_log_num_logs == 0) {
        _log_next_list_entry = 0;
        _log_last_list_entry = 0;        
    } else {
        // Validate and sanitize the requested range
        _log_next_list_entry = packet.start;
        _log_last_list_entry = packet.end;

        // Clamp end index to available logs
        if (_log_last_list_entry > _log_num_logs) {
            _log_last_list_entry = _log_num_logs;
        }
        
        // Ensure start index is valid (1-based indexing)
        if (_log_next_list_entry < 1) {
            _log_next_list_entry = 1;
        }
    }

    // Establish transfer state for listing operation
    transfer_activity = TransferActivity::LISTING;
    _log_sending_link = &link;

    // Begin the asynchronous listing process
    handle_log_send_listing();
}


/**
 * @brief Handle LOG_REQUEST_DATA messages to initiate or continue log data transfer
 * 
 * @details Processes requests for log data chunks from ground control stations.
 *          This function implements the core log download protocol with comprehensive
 *          error handling, range validation, and automatic log switching. The design
 *          supports efficient resumption of interrupted downloads and handles
 *          fragmented data requests common in unreliable communication environments.
 * 
 * @param[in] link Reference to the GCS_MAVLINK channel making the request
 * @param[in] msg  The decoded LOG_REQUEST_DATA message specifying log ID, offset, and count
 * 
 * Protocol Implementation:
 * 1. Validate transfer authorization and log availability
 * 2. Handle log switching when different log ID is requested
 * 3. Establish data boundaries and validate offset/count parameters
 * 4. Initialize transfer state and begin data transmission
 * 
 * Key Features:
 * - Automatic log switching for multi-log download sessions
 * - Robust range validation preventing buffer overruns
 * - Concurrent access protection with channel-aware messaging
 * - Resume capability for interrupted transfers
 * 
 * @note Channel Compatibility:
 *       Some GCS implementations (e.g., MAVProxy) send streaming request_data
 *       messages when filling gaps. Channel checking prevents spurious warnings
 *       while maintaining single-session transfer integrity.
 * 
 * @warning Invalid log IDs or out-of-range offsets will terminate any active
 *          transfer session and require restart from the beginning
 * 
 * @see handle_log_sending(), get_log_boundaries(), TransferActivity::SENDING
 */
void AP_Logger::handle_log_request_data(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    WITH_SEMAPHORE(_log_send_sem);

    // Concurrent access control with channel-aware messaging
    if (_log_sending_link != nullptr) {
        // some GCS (e.g. MAVProxy) attempt to stream request_data
        // messages when they're filling gaps in the downloaded logs.
        // This channel check avoids complaining to them, at the cost
        // of silently dropping any repeated attempts to start logging
        if (_log_sending_link->get_chan() != link.get_chan()) {
            link.send_text(MAV_SEVERITY_INFO, "Log download in progress");
        }
        return;
    }

    // Decode the data request parameters
    mavlink_log_request_data_t packet;
    mavlink_msg_log_request_data_decode(&msg, &packet);

    // Handle log switching or initial log opening
    if (transfer_activity != TransferActivity::SENDING || _log_num_data != packet.id) {

        // Validate requested log ID against available logs
        uint16_t num_logs = get_num_logs();
        if (packet.id > num_logs || packet.id < 1) {
            // request for an invalid log; cancel any current download
            end_log_transfer();
            return;
        }

        // Query log metadata and establish boundaries
        uint32_t time_utc, size;
        get_log_info(packet.id, size, time_utc);
        _log_num_data = packet.id;
        _log_data_size = size;

        // Determine log data page boundaries for backend access
        uint32_t end;
        get_log_boundaries(packet.id, _log_data_page, end);
    }

    // Validate and establish data transfer parameters
    _log_data_offset = packet.ofs;
    if (_log_data_offset >= _log_data_size) {
        _log_data_remaining = 0;
    } else {
        _log_data_remaining = _log_data_size - _log_data_offset;
    }
    
    // Limit transfer size to requested count
    if (_log_data_remaining > packet.count) {
        _log_data_remaining = packet.count;
    }

    // Establish data transfer state and begin transmission
    transfer_activity = TransferActivity::SENDING;
    _log_sending_link = &link;

    handle_log_send();
}

/**
 * @brief Handle LOG_ERASE messages to delete all stored log files
 * 
 * @details Processes requests from ground control stations to erase all log files
 *          from the storage backend. This operation is irreversible and provides
 *          a mechanism for ground control stations to manage storage space on
 *          the flight controller.
 * 
 * @param[in] link Reference to the GCS_MAVLINK channel making the request
 * @param[in] msg  The decoded LOG_ERASE message (parameters currently unused)
 * 
 * @note Security Implications:
 *       - This operation is irreversible and will delete ALL log files
 *       - No confirmation dialog or safety checks are implemented
 *       - Operation requires the same authorization as other log operations
 * 
 * @warning This operation may take significant time on systems with large amounts
 *          of stored data. The operation is synchronous and may impact system
 *          responsiveness during execution.
 * 
 * @see EraseAll()
 */
void AP_Logger::handle_log_request_erase(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    // mavlink_log_erase_t packet;
    // mavlink_msg_log_erase_decode(&msg, &packet);

    // Delegate to backend-specific erase implementation
    EraseAll();
}

/**
 * @brief Handle LOG_REQUEST_END messages to terminate active log transfers
 * 
 * @details Processes requests from ground control stations to cleanly terminate
 *          any active log transfer session. This function provides a mechanism
 *          for graceful transfer cancellation and ensures proper cleanup of
 *          transfer resources and state.
 * 
 * @param[in] link Reference to the GCS_MAVLINK channel making the request
 * @param[in] msg  The decoded LOG_REQUEST_END message (parameters currently unused)
 * 
 * @note Clean Termination:
 *       - Immediately terminates any active transfer regardless of progress
 *       - Releases transfer semaphore and cleans up state variables
 *       - Backend receives end notification for resource cleanup
 * 
 * @see end_log_transfer()
 */
void AP_Logger::handle_log_request_end(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    WITH_SEMAPHORE(_log_send_sem);
    // mavlink_log_request_end_t packet;
    // mavlink_msg_log_request_end_decode(&msg, &packet);
    end_log_transfer();
}

/**
 * @brief Terminate active log transfer and cleanup resources
 * 
 * @details Cleanly terminates any active log transfer session by resetting
 *          transfer state, releasing channel resources, and notifying backends
 *          of transfer completion. This function ensures consistent state
 *          cleanup regardless of how the transfer termination was triggered.
 * 
 * @note Resource Cleanup:
 *       - Sets transfer activity to IDLE state
 *       - Releases GCS_MAVLINK channel assignment
 *       - Notifies primary backend of transfer completion
 *       - Thread-safe operation protected by caller's semaphore
 * 
 * @warning This function should only be called while holding _log_send_sem
 *          or from single-threaded contexts
 */
void AP_Logger::end_log_transfer()
{
    transfer_activity = TransferActivity::IDLE;
    _log_sending_link = nullptr;
    backends[0]->end_log_transfer();
}

/**
 * @brief Main scheduler entry point for asynchronous log transfer operations
 * 
 * @details This function is called by the main scheduler to continue any active
 *          log transfer operations. It implements state-based processing to
 *          handle the different phases of log transfer (listing, sending) and
 *          includes safety checks to prevent operations during critical flight
 *          phases.
 * 
 * State Machine Processing:
 * - IDLE: No active operations, function returns immediately
 * - LISTING: Continue sending LOG_ENTRY messages for log enumeration
 * - SENDING: Continue sending LOG_DATA messages for file transfer
 * 
 * @note Safety Considerations:
 *       - Operations are suspended if no active transfer session exists
 *       - Flight safety prioritized: operations halted if vehicle becomes armed
 *       - Bandwidth management ensures operations don't overwhelm communication links
 * 
 * @warning This function is called from the main scheduler context and must
 *          maintain deterministic execution times to avoid affecting flight performance
 * 
 * @see handle_log_send_listing(), handle_log_sending(), TransferActivity
 */
void AP_Logger::handle_log_send()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Early exit if no active transfer session
    if (_log_sending_link == nullptr) {
        return;
    }
    
    // Safety check: Suspend operations if vehicle might be flying
    if (hal.util->get_soft_armed()) {
        // might be flying
        return;
    }
    
    // Process current transfer state
    switch (transfer_activity) {
    case TransferActivity::IDLE:
        break;
    case TransferActivity::LISTING:
        handle_log_send_listing();
        break;
    case TransferActivity::SENDING:
        handle_log_sending();
        break;
    }
}

/**
 * @brief Handle high-throughput log data transmission with adaptive bandwidth control
 * 
 * @details Implements platform-specific bandwidth optimization for log data transfer.
 *          This function adapts transmission rates based on connection characteristics,
 *          platform capabilities, and available bandwidth to maximize transfer
 *          efficiency while maintaining system stability.
 * 
 * Platform-Specific Optimizations:
 * - SITL: Assumes USB speeds with 40 sends per cycle for simulation efficiency
 * - High-bandwidth USB connections: Up to 250 sends per cycle for maximum throughput
 * - Flow-controlled connections: Optimized burst sizes (Linux: 80, Others: 10)
 * - Default connections: Conservative single send per cycle
 * 
 * @note Bandwidth Adaptation Strategy:
 *       - USB detection enables high-throughput mode for ground operations
 *       - Flow control availability indicates reliable connection for burst mode
 *       - Platform-specific tuning balances throughput with system responsiveness
 * 
 * @warning High send rates may impact system performance on resource-constrained
 *          platforms. Tuning values are based on extensive field testing and
 *          should not be modified without thorough validation.
 * 
 * @see handle_log_send_data(), hal.gpio->usb_connected(), have_flow_control()
 */
void AP_Logger::handle_log_sending()
{
    WITH_SEMAPHORE(_log_send_sem);

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // assume USB speeds in SITL for the purposes of log download
    const uint8_t num_sends = 40;
#else
    uint8_t num_sends = 1;
    if (_log_sending_link->is_high_bandwidth() && hal.gpio->usb_connected()) {
        // when on USB we can send a lot more data
        num_sends = 250;
    } else if (_log_sending_link->have_flow_control()) {
    #if CONFIG_HAL_BOARD == HAL_BOARD_LINUX
        num_sends = 80;
    #else
        num_sends = 10;
    #endif
    }
#endif

    // Execute burst transmission with platform-optimized send count
    for (uint8_t i=0; i<num_sends; i++) {
        if (transfer_activity != TransferActivity::SENDING) {
            // may have completed sending data
            break;
        }
        if (!handle_log_send_data()) {
            break;
        }
    }
}

/**
 * @brief Send LOG_ENTRY messages for log file enumeration
 * 
 * @details Continues the asynchronous process of sending LOG_ENTRY messages to
 *          enumerate available log files. This function implements flow control
 *          and heartbeat coordination to ensure reliable message delivery while
 *          maintaining communication link health.
 * 
 * Flow Control Implementation:
 * 1. Verify sufficient payload space for LOG_ENTRY message
 * 2. Ensure heartbeat messages have transmission priority
 * 3. Send next LOG_ENTRY message in the enumeration sequence
 * 4. Advance to next log or complete enumeration process
 * 
 * @note Heartbeat Priority:
 *       A 3-second heartbeat timeout ensures that heartbeat messages receive
 *       transmission priority over log enumeration to maintain connection health
 *       with ground control stations.
 * 
 * @warning This function modifies transfer state and should only be called
 *          from the main scheduler context while holding appropriate semaphores
 * 
 * @see HAVE_PAYLOAD_SPACE(), get_log_info(), TransferActivity::LISTING
 */
void AP_Logger::handle_log_send_listing()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Flow control: Check available payload space for LOG_ENTRY message
    if (!HAVE_PAYLOAD_SPACE(_log_sending_link->get_chan(), LOG_ENTRY)) {
        // no space
        return;
    }
    
    // Heartbeat priority: Ensure heartbeat messages can be transmitted
    if (AP_HAL::millis() - _log_sending_link->get_last_heartbeat_time() > 3000) {
        // give a heartbeat a chance
        return;
    }

    // Prepare log entry data
    uint32_t size, time_utc;
    if (_log_next_list_entry == 0) {
        // Handle empty log case
        size = 0;
        time_utc = 0;
    } else {
        // Query log metadata from backend
        get_log_info(_log_next_list_entry, size, time_utc);
    }
    
    // Send LOG_ENTRY message with log metadata
    mavlink_msg_log_entry_send(_log_sending_link->get_chan(),
                               _log_next_list_entry,
                               _log_num_logs,
                               _log_last_list_entry,
                               time_utc,
                               size);
    
    // Advance enumeration or complete transfer
    if (_log_next_list_entry == _log_last_list_entry) {
        transfer_activity = TransferActivity::IDLE;
        _log_sending_link = nullptr;
    } else {
        _log_next_list_entry++;
    }
}

/**
 * @brief Send individual LOG_DATA message with flow control and error handling
 * 
 * @details Transmits a single chunk of log data as a LOG_DATA message with
 *          comprehensive error handling, flow control, and automatic transfer
 *          completion detection. This function represents the core data transfer
 *          mechanism and implements robust error recovery strategies.
 * 
 * @return true if message was sent successfully and more data remains
 * @return false if transmission failed, no space available, or transfer complete
 * 
 * Data Transfer Protocol:
 * 1. Validate payload space and heartbeat timing
 * 2. Read data chunk from log backend with error handling
 * 3. Prepare and transmit LOG_DATA message
 * 4. Update transfer state and detect completion condition
 * 
 * Error Recovery Strategies:
 * - Backend read errors are reported as EOF (zero bytes)
 * - Partial reads are padded with zeros to maintain message alignment
 * - Transfer completion is detected by partial message or zero remaining bytes
 * 
 * @note Message Alignment:
 *       LOG_DATA messages are padded to MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN
 *       bytes to maintain consistent message structure and simplify parsing
 *       by ground control stations.
 * 
 * @warning Backend errors are silently converted to EOF conditions to maintain
 *          transfer robustness. Ground control stations should validate log
 *          integrity after transfer completion.
 * 
 * @see get_log_data(), MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN, end_log_transfer()
 */
bool AP_Logger::handle_log_send_data()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Flow control: Check available payload space for LOG_DATA message
    if (!HAVE_PAYLOAD_SPACE(_log_sending_link->get_chan(), LOG_DATA)) {
        // no space
        return false;
    }
    
    // Heartbeat priority: Ensure heartbeat messages can be transmitted
    if (AP_HAL::millis() - _log_sending_link->get_last_heartbeat_time() > 3000) {
        // give a heartbeat a chance
        return false;
    }

    // Prepare data transfer variables
    int16_t nbytes = 0;
    uint32_t len = _log_data_remaining;
	mavlink_log_data_t packet;

    // Limit chunk size to maximum LOG_DATA payload
    if (len > MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
        len = MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN;
    }

    // Read data chunk from log backend
    nbytes = get_log_data(_log_num_data, _log_data_page, _log_data_offset, len, packet.data);

    // Error handling: Convert backend errors to EOF
    if (nbytes < 0) {
        // report as EOF on error
        nbytes = 0;
    }
    
    // Message alignment: Pad partial reads with zeros
    if (nbytes < MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
        memset(&packet.data[nbytes], 0, MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN-nbytes);
    }

    // Prepare LOG_DATA message header
    packet.ofs = _log_data_offset;
    packet.id = _log_num_data;
    packet.count = nbytes;
    
    // Transmit LOG_DATA message using optimized channel send
    _mav_finalize_message_chan_send(_log_sending_link->get_chan(),
                                    MAVLINK_MSG_ID_LOG_DATA,
                                    (const char *)&packet,
                                    MAVLINK_MSG_ID_LOG_DATA_MIN_LEN,
                                    MAVLINK_MSG_ID_LOG_DATA_LEN,
                                    MAVLINK_MSG_ID_LOG_DATA_CRC);

    // Update transfer state
    _log_data_offset += nbytes;
    _log_data_remaining -= nbytes;
    
    // Transfer completion detection
    if (nbytes < MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN || _log_data_remaining == 0) {
        end_log_transfer();
    }
    
    return true;
}

#endif  // HAL_LOGGING_ENABLED && HAL_GCS_ENABLED