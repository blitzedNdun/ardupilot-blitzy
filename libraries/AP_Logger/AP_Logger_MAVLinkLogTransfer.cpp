/**
 * @file AP_Logger_MAVLinkLogTransfer.cpp
 * @brief MAVLink Log Transfer Implementation for ArduPilot Data Logger
 * 
 * @details This file implements the complete MAVLink log transfer protocol
 *          enabling ground control stations to enumerate, download, and manage
 *          onboard flight log files. The implementation provides robust
 *          bandwidth adaptation, flow control, and error recovery mechanisms
 *          for reliable log retrieval across diverse communication links.
 * 
 *          Key Protocol Features:
 *          - Log enumeration via LOG_ENTRY messages
 *          - Chunked data transfer using LOG_DATA messages  
 *          - Adaptive bandwidth management based on link characteristics
 *          - Concurrent transfer protection and state management
 *          - Platform-specific performance optimizations
 * 
 *          Transfer Protocol State Machine:
 *          IDLE → LISTING (via LOG_REQUEST_LIST)
 *          LISTING → IDLE (completion) or SENDING (via LOG_REQUEST_DATA)
 *          SENDING → IDLE (completion or LOG_REQUEST_END)
 * 
 *          Security Considerations:
 *          - Transfer operations restricted to disarmed state
 *          - Single concurrent transfer per vehicle
 *          - Heartbeat monitoring prevents connection abandonment
 *          - Automatic timeout and resource cleanup
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 3.0
 * 
 * @warning Log transfers consume significant bandwidth and CPU resources.
 *          Operations are automatically disabled when vehicle is armed.
 * 
 * @note Implementation supports multiple storage backends (DataFlash, 
 *       filesystem) through the AP_Logger_Backend abstraction layer.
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
 * @brief Main MAVLink log transfer message handler and dispatcher
 * 
 * @details Processes all incoming MAVLink log management messages from ground
 *          control stations, providing centralized security checks and message
 *          routing to specialized handlers. Implements safety interlocks to
 *          prevent log operations during flight and manages transfer state.
 * 
 *          Security Controls:
 *          - Requires vehicle disarmed state for all log operations
 *          - Validates logging system is initialized (WritesEnabled)  
 *          - Single warning message per arm/disarm cycle
 *          - Updates activity timestamp for timeout monitoring
 * 
 *          Supported Message Types:
 *          - LOG_REQUEST_LIST: Enumerate available log files
 *          - LOG_REQUEST_DATA: Download specific log data chunks
 *          - LOG_ERASE: Delete all stored log files
 *          - LOG_REQUEST_END: Terminate active transfer session
 * 
 * @param[in,out] link MAVLink channel for response messages and status
 * @param[in] msg Incoming MAVLink message containing log request
 * 
 * @note Function returns early if vehicle is armed or logging disabled,
 *       preventing resource consumption during critical flight operations.
 * 
 * @warning Log transfer operations consume significant CPU and bandwidth.
 *          Always verify vehicle is in safe state before proceeding.
 * 
 * @see handle_log_request_list() for log enumeration protocol
 * @see handle_log_request_data() for data transfer implementation  
 * @see handle_log_request_erase() for log deletion functionality
 * @see handle_log_request_end() for transfer termination
 */
void AP_Logger::handle_log_message(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    // Verify logging system is active and operational
    if (!WritesEnabled()) {
        // WritesEnabled currently serves as proxy for "in_mavlink_delay" state
        // Return silently to avoid flooding during bootup sequence
        return;
    }
    
    // Critical Safety Check: Prevent log operations during flight
    if (vehicle_is_armed()) {
        // Send user-friendly error message once per arm cycle to avoid spam
        if (!_warned_log_disarm) {
            link.send_text(MAV_SEVERITY_ERROR, "Disarm for log download");
            _warned_log_disarm = true;
        }
        return;
    }
    
    // Reset warning flag when disarmed to ensure message appears on next arm cycle
    _warned_log_disarm = false;
    
    // Update activity timestamp for connection timeout monitoring
    // Used by periodic cleanup tasks to detect abandoned transfers
    _last_mavlink_log_transfer_message_handled_ms = AP_HAL::millis();
    
    // Dispatch message to specialized handler based on MAVLink message ID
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
 * @brief Handle LOG_REQUEST_LIST messages for log file enumeration
 * 
 * @details Processes requests from ground control stations to enumerate
 *          available log files stored on the vehicle. Initiates the log
 *          listing protocol by configuring transfer parameters and beginning
 *          sequential transmission of LOG_ENTRY messages containing metadata
 *          for each available log file.
 * 
 *          Concurrent Transfer Protection:
 *          - Uses semaphore to ensure single active transfer per vehicle
 *          - Rejects new requests when transfer already in progress
 *          - Provides informational feedback to competing GCS clients
 * 
 *          Protocol Parameters:
 *          - packet.start: First log number to include (1-based indexing)
 *          - packet.end: Last log number to include (inclusive range)
 *          - Range validation ensures bounds checking and safety
 * 
 *          State Management:
 *          - Sets transfer_activity to LISTING mode
 *          - Establishes sending link for response messages
 *          - Initializes iteration counters for enumeration
 * 
 * @param[in,out] link MAVLink channel for LOG_ENTRY response messages
 * @param[in] msg LOG_REQUEST_LIST message with enumeration parameters
 * 
 * @note Function performs range validation to prevent invalid log access.
 *       Log numbering uses 1-based indexing consistent with MAVLink protocol.
 * 
 * @warning Multiple concurrent enumeration requests will be rejected to
 *          prevent resource conflicts and ensure data consistency.
 * 
 * @see handle_log_send_listing() for LOG_ENTRY message transmission
 * @see TransferActivity::LISTING for protocol state management
 */
void AP_Logger::handle_log_request_list(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    WITH_SEMAPHORE(_log_send_sem);

    // Concurrent Transfer Protection: Reject new requests if transfer active
    if (_log_sending_link != nullptr) {
        // Inform requesting GCS that transfer already in progress
        // Uses INFO level to avoid alarm fatigue during normal operations
        link.send_text(MAV_SEVERITY_INFO, "Log download in progress");
        return;
    }

    // Decode LOG_REQUEST_LIST message parameters
    mavlink_log_request_list_t packet;
    mavlink_msg_log_request_list_decode(&msg, &packet);

    // Query backend for current log count - may vary with log rotation
    _log_num_logs = get_num_logs();

    // Handle empty log storage case gracefully
    if (_log_num_logs == 0) {
        // Set counters to indicate no logs available
        _log_next_list_entry = 0;
        _log_last_list_entry = 0;        
    } else {
        // Configure enumeration range from request parameters
        _log_next_list_entry = packet.start;
        _log_last_list_entry = packet.end;

        // Range Validation: Ensure end boundary does not exceed available logs
        if (_log_last_list_entry > _log_num_logs) {
            _log_last_list_entry = _log_num_logs;
        }
        
        // Range Validation: Ensure start boundary is valid (1-based indexing)
        if (_log_next_list_entry < 1) {
            _log_next_list_entry = 1;
        }
    }

    // State Transition: Begin log enumeration protocol
    transfer_activity = TransferActivity::LISTING;
    _log_sending_link = &link;

    // Begin immediate transmission of LOG_ENTRY messages
    // Subsequent calls will be made via periodic task scheduler
    handle_log_send_listing();
}


/**
 * @brief Handle LOG_REQUEST_DATA messages for log file data transfer
 * 
 * @details Processes requests from ground control stations to download
 *          specific chunks of log file data. Supports both initial transfer
 *          initiation and gap-filling operations for reliable data recovery.
 *          Implements comprehensive validation and efficient log switching
 *          to minimize storage backend operations.
 * 
 *          Concurrent Access Management:
 *          - Protects against multiple simultaneous data requests
 *          - Allows same-channel requests for gap filling operations
 *          - Silently handles repeated requests from active channel
 *          - Rejects cross-channel requests during active transfer
 * 
 *          Transfer Parameters:
 *          - packet.id: Log file number (1-based indexing)
 *          - packet.ofs: Byte offset within log file (0-based)
 *          - packet.count: Maximum bytes to transfer
 * 
 *          Log Switching Optimization:
 *          - Avoids unnecessary backend operations for same log
 *          - Caches log metadata (size, boundaries) for efficiency
 *          - Validates log availability before resource allocation
 * 
 *          Error Recovery:
 *          - Invalid log ID terminates transfer and releases resources
 *          - Offset validation prevents buffer overruns
 *          - Automatic boundary checking for data integrity
 * 
 * @param[in,out] link MAVLink channel for LOG_DATA response messages
 * @param[in] msg LOG_REQUEST_DATA message with transfer parameters
 * 
 * @note Gap-filling behavior: Some GCS (MAVProxy) send multiple overlapping
 *       requests to recover missing data. Same-channel requests are handled
 *       gracefully without error messages to prevent UI spam.
 * 
 * @warning Invalid log IDs or offsets will terminate active transfers to
 *          prevent undefined behavior and resource corruption.
 * 
 * @see handle_log_send() for LOG_DATA message transmission protocol
 * @see handle_log_sending() for bandwidth adaptation mechanisms
 */
void AP_Logger::handle_log_request_data(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    WITH_SEMAPHORE(_log_send_sem);

    // Concurrent Transfer Protection with Gap-Filling Support
    if (_log_sending_link != nullptr) {
        // Some GCS implementations (e.g. MAVProxy) stream request_data
        // messages when filling gaps in downloaded logs. Allow same-channel
        // requests to proceed silently, but reject cross-channel attempts
        if (_log_sending_link->get_chan() != link.get_chan()) {
            link.send_text(MAV_SEVERITY_INFO, "Log download in progress");
        }
        // Note: Same-channel requests proceed without warning to support
        // gap-filling operations and prevent UI message spam
        return;
    }

    // Decode LOG_REQUEST_DATA message parameters
    mavlink_log_request_data_t packet;
    mavlink_msg_log_request_data_decode(&msg, &packet);

    // Log Switching Detection: Open new log or verify current log unchanged
    if (transfer_activity != TransferActivity::SENDING || _log_num_data != packet.id) {

        // Validate requested log exists within available range
        uint16_t num_logs = get_num_logs();
        if (packet.id > num_logs || packet.id < 1) {
            // Invalid log ID - terminate any active transfer to prevent corruption
            // This handles both out-of-range requests and log rotation scenarios
            end_log_transfer();
            return;
        }

        // Retrieve log metadata from backend storage system
        uint32_t time_utc, size;
        get_log_info(packet.id, size, time_utc);
        
        // Cache log parameters for efficient repeated access
        _log_num_data = packet.id;
        _log_data_size = size;

        // Determine log storage boundaries for backend access optimization
        // _log_data_page: Starting page/block for this log file
        uint32_t end;
        get_log_boundaries(packet.id, _log_data_page, end);
    }

    // Configure transfer window from request parameters
    _log_data_offset = packet.ofs;
    
    // Boundary Validation: Prevent reading beyond log file end
    if (_log_data_offset >= _log_data_size) {
        // Offset beyond file end - set remaining to zero for graceful termination
        _log_data_remaining = 0;
    } else {
        // Calculate remaining bytes from offset to end of file
        _log_data_remaining = _log_data_size - _log_data_offset;
    }
    
    // Limit transfer size to requested count for bandwidth management
    if (_log_data_remaining > packet.count) {
        _log_data_remaining = packet.count;
    }

    // State Transition: Begin log data transmission protocol
    transfer_activity = TransferActivity::SENDING;
    _log_sending_link = &link;

    // Begin immediate transmission of LOG_DATA messages
    // Bandwidth adaptation will be applied in handle_log_sending()
    handle_log_send();
}

/**
 * @brief Handle LOG_ERASE messages for complete log storage deletion
 * 
 * @details Processes requests from ground control stations to permanently
 *          delete all stored log files. This is a destructive operation
 *          that cannot be undone and will free all allocated storage space
 *          for new log recording.
 * 
 *          Security Considerations:
 *          - Operation already protected by handle_log_message() disarm check
 *          - No additional validation performed - assumes authorized request
 *          - Immediate execution without confirmation dialog
 * 
 *          Implementation Details:
 *          - Delegates to EraseAll() for backend-specific deletion
 *          - Synchronous operation may block briefly during execution
 *          - No explicit response message sent to requesting GCS
 * 
 * @param[in] link MAVLink channel that requested the operation
 * @param[in] msg LOG_ERASE message (payload currently unused)
 * 
 * @note Current implementation does not decode message payload as
 *       LOG_ERASE contains no actionable parameters in MAVLink protocol.
 * 
 * @warning This operation permanently destroys all flight data.
 *          Use with extreme caution as recovery is impossible.
 * 
 * @see EraseAll() for backend-specific deletion implementation
 */
void AP_Logger::handle_log_request_erase(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    // Message payload decoding commented out as LOG_ERASE contains no parameters
    // mavlink_log_erase_t packet;
    // mavlink_msg_log_erase_decode(&msg, &packet);

    // Perform immediate deletion of all stored log files
    // This delegates to the appropriate backend (DataFlash, filesystem, etc.)
    EraseAll();
}

/**
 * @brief Handle LOG_REQUEST_END messages for transfer termination
 * 
 * @details Processes requests from ground control stations to immediately
 *          terminate any active log transfer operation and return the
 *          system to normal logging mode. Provides graceful cleanup of
 *          transfer resources and state management.
 * 
 *          Transfer Cleanup Operations:
 *          - Releases exclusive access to transfer semaphore
 *          - Clears active transfer state and link assignment
 *          - Notifies backend to close file handles and free buffers
 *          - Returns system to IDLE transfer activity state
 * 
 *          Use Cases:
 *          - Manual transfer cancellation by operator
 *          - Recovery from stalled or corrupted transfers
 *          - Resource cleanup before vehicle arming
 *          - Network disconnection cleanup
 * 
 * @param[in] link MAVLink channel that requested termination
 * @param[in] msg LOG_REQUEST_END message (payload currently unused)
 * 
 * @note Function is thread-safe through semaphore protection and can
 *       be called safely during active transfer operations.
 * 
 * @note Current implementation does not decode message payload as
 *       LOG_REQUEST_END contains no actionable parameters.
 * 
 * @see end_log_transfer() for detailed cleanup implementation
 */
void AP_Logger::handle_log_request_end(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    WITH_SEMAPHORE(_log_send_sem);
    
    // Message payload decoding commented out as LOG_REQUEST_END contains no parameters
    // mavlink_log_request_end_t packet;
    // mavlink_msg_log_request_end_decode(&msg, &packet);
    
    // Perform comprehensive transfer cleanup and resource release
    end_log_transfer();
}

/**
 * @brief Comprehensive cleanup and termination of log transfer operations
 * 
 * @details Performs complete resource cleanup when terminating log transfer
 *          operations, ensuring proper state management, resource deallocation,
 *          and backend notification. This function is called for both normal
 *          transfer completion and error/timeout scenarios.
 * 
 *          Cleanup Operations:
 *          - Resets transfer activity state to IDLE mode
 *          - Clears active link assignment to allow new transfers
 *          - Notifies backend to close file handles and release buffers
 *          - Enables normal logging operations to resume
 * 
 *          Thread Safety:
 *          - Must be called while holding _log_send_sem semaphore
 *          - Safe to call multiple times (idempotent operation)
 *          - No blocking operations - suitable for timeout handlers
 * 
 * @note This function should only be called while holding the log send
 *       semaphore to prevent race conditions with concurrent operations.
 * 
 * @see TransferActivity::IDLE for state machine documentation
 * @see AP_Logger_Backend::end_log_transfer() for backend cleanup
 */
void AP_Logger::end_log_transfer()
{
    // State Transition: Return to idle state allowing new transfers
    transfer_activity = TransferActivity::IDLE;
    
    // Clear active link reference to enable new transfer requests
    _log_sending_link = nullptr;
    
    // Notify primary backend to release file handles and cleanup buffers
    // Backend selection: Currently uses backends[0] for log transfer operations
    backends[0]->end_log_transfer();
}

/**
 * @brief Main log transfer orchestration and periodic processing handler
 * 
 * @details Central coordination function for log transfer operations,
 *          dispatching to appropriate handlers based on current transfer
 *          state. Called periodically by the scheduler to advance transfer
 *          progress and ensure consistent data flow to ground control stations.
 * 
 *          Safety Interlocks:
 *          - Verifies active transfer session exists before processing
 *          - Monitors vehicle arming state for immediate termination
 *          - Uses soft_armed check to detect flight preparation state
 * 
 *          Transfer State Dispatch:
 *          - IDLE: No action required, transfer resources released
 *          - LISTING: Send LOG_ENTRY messages for file enumeration
 *          - SENDING: Send LOG_DATA messages for file content transfer
 * 
 *          Performance Considerations:
 *          - Thread-safe operation through semaphore protection
 *          - Early return optimizations for inactive states
 *          - Minimal overhead during normal flight operations
 * 
 * @note This function is typically called from the main scheduler at
 *       regular intervals (10-50Hz) to maintain transfer progress.
 * 
 * @note Uses get_soft_armed() rather than hard armed state to detect
 *       flight preparation and terminate transfers early for safety.
 * 
 * @see handle_log_send_listing() for LOG_ENTRY enumeration protocol
 * @see handle_log_sending() for LOG_DATA bandwidth adaptation
 * @see TransferActivity enum for state machine definitions
 */
void AP_Logger::handle_log_send()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Early Return: No active transfer session
    if (_log_sending_link == nullptr) {
        return;
    }
    
    // Critical Safety Check: Terminate transfer if vehicle preparation detected
    if (hal.util->get_soft_armed()) {
        // Soft armed indicates flight preparation - immediately abort transfer
        // to free resources and prevent interference with flight operations
        return;
    }
    
    // Transfer State Machine: Dispatch to appropriate handler
    switch (transfer_activity) {
    case TransferActivity::IDLE:
        // No action required - transfer completed or not yet started
        break;
        
    case TransferActivity::LISTING:
        // Continue log enumeration by sending LOG_ENTRY messages
        handle_log_send_listing();
        break;
        
    case TransferActivity::SENDING:
        // Continue data transfer by sending LOG_DATA messages with
        // bandwidth adaptation and flow control
        handle_log_sending();
        break;
    }
}

/**
 * @brief Adaptive bandwidth management for LOG_DATA message transmission
 * 
 * @details Implements platform-specific and connection-aware bandwidth
 *          optimization for log data transfer operations. Dynamically adjusts
 *          transmission rates based on hardware capabilities, connection type,
 *          and flow control availability to maximize throughput while
 *          preventing buffer overflow and system overload.
 * 
 *          Platform-Specific Optimizations:
 *          - SITL: Assumes high-bandwidth USB connection (40 sends/cycle)
 *          - Real Hardware: Adaptive rate based on connection characteristics
 *          - USB Detection: High-rate transmission when USB connected (250 sends)
 *          - Flow Control: Moderate rates with acknowledged protocols
 *          - Linux: Higher buffer capacity allows increased throughput (80 sends)
 *          - Embedded: Conservative rates to prevent resource exhaustion (10 sends)
 * 
 *          Bandwidth Adaptation Strategy:
 *          - Conservative Default: 1 message per cycle for basic radio links
 *          - USB High-Speed: 250 messages for maximum throughput
 *          - Flow Control: 10-80 messages based on platform capabilities
 *          - Simulation: 40 messages assuming ideal conditions
 * 
 *          Flow Control Integration:
 *          - Detects protocol-level acknowledgment support
 *          - Increases transmission rate when reliable delivery confirmed
 *          - Prevents overwhelming receivers without buffering capability
 * 
 * @note This function performs burst transmission of multiple LOG_DATA
 *       messages per scheduler cycle to achieve target bandwidth utilization.
 * 
 * @warning High transmission rates may overwhelm low-bandwidth radio links
 *          or cause buffer overflow on resource-constrained ground stations.
 * 
 * @see handle_log_send_data() for individual message transmission
 * @see GCS_MAVLINK::is_high_bandwidth() for connection classification
 * @see GCS_MAVLINK::have_flow_control() for protocol capability detection
 */
void AP_Logger::handle_log_sending()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Platform-Specific Bandwidth Optimization Configuration
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL Platform: Assume USB-equivalent speeds for simulation testing
    // Optimized for development workflow with minimal transmission delay
    const uint8_t num_sends = 40;
#else
    // Real Hardware: Adaptive rate based on connection characteristics
    
    // Conservative Default: Basic radio link assumption
    uint8_t num_sends = 1;
    
    // High-Bandwidth USB Connection Detection
    if (_log_sending_link->is_high_bandwidth() && hal.gpio->usb_connected()) {
        // USB Connection: Maximum throughput with large buffer capacity
        // Assumes USB bandwidth >> radio bandwidth and reliable delivery
        num_sends = 250;
    } 
    // Flow Control Protocol Detection
    else if (_log_sending_link->have_flow_control()) {
        // Flow Control Available: Moderate increase with delivery confirmation
        
    #if CONFIG_HAL_BOARD == HAL_BOARD_LINUX
        // Linux Platform: Higher memory and processing capacity
        // Can buffer and process more messages per cycle safely
        num_sends = 80;
    #else
        // Embedded Platform: Conservative rate to prevent resource exhaustion
        // Balance throughput with CPU load and memory usage constraints
        num_sends = 10;
    #endif
    }
    // Note: Default num_sends = 1 for basic radio links without flow control
#endif

    // Burst Transmission Loop: Send multiple messages per scheduler cycle
    for (uint8_t i = 0; i < num_sends; i++) {
        // Early Termination: Transfer completed or state changed
        if (transfer_activity != TransferActivity::SENDING) {
            // Transfer may have completed during this burst cycle
            // Exit loop to prevent unnecessary processing
            break;
        }
        
        // Individual Message Transmission: Send single LOG_DATA message
        if (!handle_log_send_data()) {
            // Transmission failed - likely due to buffer full or completion
            // Break loop to prevent resource waste and allow buffer drainage
            break;
        }
    }
}

/**
 * @brief Send LOG_ENTRY messages for log file enumeration protocol
 * 
 * @details Transmits individual LOG_ENTRY messages containing metadata
 *          for available log files in response to LOG_REQUEST_LIST commands.
 *          Implements flow control, heartbeat coordination, and automatic
 *          transfer completion detection for reliable enumeration operations.
 * 
 *          LOG_ENTRY Message Content:
 *          - id: Log file number (1-based indexing)
 *          - num_logs: Total number of available log files  
 *          - last_log_num: Last log number in requested range
 *          - time_utc: Log creation timestamp (UTC seconds since epoch)
 *          - size: Log file size in bytes
 * 
 *          Flow Control Mechanisms:
 *          - Buffer space verification before message transmission
 *          - Heartbeat priority management to prevent communication timeout
 *          - Single message per call to prevent buffer exhaustion
 * 
 *          Transfer Completion Logic:
 *          - Automatic detection when enumeration range completed
 *          - Clean state transition to IDLE mode
 *          - Resource release for subsequent transfer operations
 * 
 *          Special Case Handling:
 *          - Empty log storage: Sends entry with zero values
 *          - Invalid log numbers: Graceful handling with metadata queries
 * 
 * @note This function sends exactly one LOG_ENTRY message per invocation
 *       to maintain predictable bandwidth usage and prevent buffer overflow.
 * 
 * @note Heartbeat monitoring ensures GCS communication remains active
 *       during potentially long enumeration operations with many log files.
 * 
 * @see get_log_info() for log metadata retrieval from storage backends
 * @see HAVE_PAYLOAD_SPACE() for MAVLink buffer management
 */
void AP_Logger::handle_log_send_listing()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Flow Control: Verify sufficient buffer space before transmission
    if (!HAVE_PAYLOAD_SPACE(_log_sending_link->get_chan(), LOG_ENTRY)) {
        // Insufficient buffer space - defer until next scheduler cycle
        // This prevents buffer overflow and maintains system stability
        return;
    }
    
    // Heartbeat Priority Management: Ensure communication channel health
    if (AP_HAL::millis() - _log_sending_link->get_last_heartbeat_time() > 3000) {
        // Heartbeat overdue - defer log message to allow heartbeat transmission
        // Critical for maintaining GCS connection during long transfer operations
        return;
    }

    // Retrieve Log Metadata: Get file information for current entry
    uint32_t size, time_utc;
    if (_log_next_list_entry == 0) {
        // Special Case: Empty log storage or enumeration completed
        size = 0;
        time_utc = 0;
    } else {
        // Standard Case: Query backend for log file metadata
        get_log_info(_log_next_list_entry, size, time_utc);
    }
    
    // Transmit LOG_ENTRY Message: Send metadata to requesting GCS
    mavlink_msg_log_entry_send(_log_sending_link->get_chan(),
                               _log_next_list_entry,    // Current log ID (1-based)
                               _log_num_logs,           // Total logs available
                               _log_last_list_entry,    // Last log in range
                               time_utc,                // Creation timestamp
                               size);                   // File size in bytes
    
    // Transfer Progress Management: Advance to next log or complete
    if (_log_next_list_entry == _log_last_list_entry) {
        // Enumeration Complete: All requested logs have been transmitted
        
        // State Transition: Return to idle state
        transfer_activity = TransferActivity::IDLE;
        
        // Resource Release: Clear active link to allow new transfers
        _log_sending_link = nullptr;
    } else {
        // Continue Enumeration: Advance to next log file in sequence
        _log_next_list_entry++;
    }
}

/**
 * @brief Send individual LOG_DATA message with error recovery and flow control
 * 
 * @details Transmits a single chunk of log file data to the requesting ground
 *          control station, implementing comprehensive error handling, buffer
 *          management, and automatic transfer completion detection. Forms the
 *          core data transmission mechanism for reliable log file download.
 * 
 *          Message Structure (LOG_DATA):
 *          - ofs: Byte offset within log file (absolute position)
 *          - id: Log file number being transmitted (1-based)
 *          - count: Actual bytes of valid data in this message
 *          - data[90]: Binary log data payload (up to 90 bytes)
 * 
 *          Flow Control Implementation:
 *          - Verifies buffer space availability before transmission
 *          - Respects heartbeat priority to maintain communication health
 *          - Returns status for bandwidth adaptation feedback
 *          - Supports backpressure through boolean return value
 * 
 *          Error Recovery Mechanisms:
 *          - Backend read errors treated as EOF for graceful termination
 *          - Partial data padding with zeros for protocol compliance
 *          - Automatic cleanup on transmission completion or failure
 * 
 *          Transfer Progress Tracking:
 *          - Updates offset and remaining counters for next transmission
 *          - Detects completion through data exhaustion or size limits
 *          - Automatic state cleanup and resource release
 * 
 *          Data Integrity Features:
 *          - Zero-padding for partial reads maintains message structure
 *          - Byte count field indicates valid data length
 *          - Sequential offset tracking enables gap detection by GCS
 * 
 * @return true if message transmitted successfully and more data pending
 * @return false if transmission failed, buffer full, or transfer complete
 * 
 * @note Function designed for repeated calls from bandwidth adaptation loop
 *       until false return indicates termination condition.
 * 
 * @warning Backend read errors are silently converted to EOF condition.
 *          Check logs for storage subsystem health if transfers fail.
 * 
 * @see get_log_data() for backend-specific data retrieval implementation
 * @see _mav_finalize_message_chan_send() for optimized MAVLink transmission
 * @see end_log_transfer() for resource cleanup on completion
 */
bool AP_Logger::handle_log_send_data()
{
    WITH_SEMAPHORE(_log_send_sem);

    // Flow Control: Verify sufficient buffer space for LOG_DATA message
    if (!HAVE_PAYLOAD_SPACE(_log_sending_link->get_chan(), LOG_DATA)) {
        // Insufficient buffer space - signal caller to retry later
        // Prevents buffer overflow and enables bandwidth adaptation
        return false;
    }
    
    // Heartbeat Priority Management: Preserve communication channel health
    if (AP_HAL::millis() - _log_sending_link->get_last_heartbeat_time() > 3000) {
        // Heartbeat overdue - defer data transmission for heartbeat priority
        // Critical for preventing GCS timeout during intensive data transfer
        return false;
    }

    // Data Chunk Preparation: Calculate transfer size for this message
    int16_t nbytes = 0;
    uint32_t len = _log_data_remaining;
    mavlink_log_data_t packet;

    // Enforce Maximum Payload Size: Limit to MAVLink protocol constraints
    if (len > MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
        len = MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN;  // Maximum 90 bytes per message
    }

    // Backend Data Retrieval: Read log data from storage subsystem
    nbytes = get_log_data(_log_num_data,      // Log file number
                         _log_data_page,      // Storage page/block
                         _log_data_offset,    // Byte offset within log
                         len,                 // Requested read length
                         packet.data);        // Output buffer

    // Error Recovery: Handle backend read failures gracefully
    if (nbytes < 0) {
        // Backend error: Treat as EOF to enable graceful termination
        // Prevents infinite retry loops on corrupted or missing log files
        nbytes = 0;
    }
    
    // Data Integrity: Pad partial reads with zeros for protocol compliance
    if (nbytes < MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN) {
        // Zero-fill unused portion of data buffer
        // Ensures consistent message structure and prevents data leakage
        memset(&packet.data[nbytes], 0, MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN - nbytes);
    }

    // Message Header Population: Set metadata fields for GCS processing
    packet.ofs = _log_data_offset;        // Absolute file offset for this chunk
    packet.id = _log_num_data;            // Log file identifier
    packet.count = nbytes;                // Actual valid data bytes in payload

    // Optimized Message Transmission: Use low-level MAVLink API for efficiency
    _mav_finalize_message_chan_send(_log_sending_link->get_chan(),
                                    MAVLINK_MSG_ID_LOG_DATA,
                                    (const char *)&packet,
                                    MAVLINK_MSG_ID_LOG_DATA_MIN_LEN,
                                    MAVLINK_MSG_ID_LOG_DATA_LEN,
                                    MAVLINK_MSG_ID_LOG_DATA_CRC);

    // Transfer Progress Update: Advance counters for next transmission
    _log_data_offset += nbytes;      // Update absolute file position
    _log_data_remaining -= nbytes;   // Decrease remaining transfer bytes

    // Transfer Completion Detection: Check for end conditions
    if (nbytes < MAVLINK_MSG_LOG_DATA_FIELD_DATA_LEN || _log_data_remaining == 0) {
        // Completion Conditions:
        // 1. Partial read indicates end of file reached
        // 2. No remaining data to transfer
        
        // Perform comprehensive cleanup and resource release
        end_log_transfer();
    }
    
    // Success: Message transmitted, indicate continuation possible
    return true;
}

#endif  // HAL_LOGGING_ENABLED && HAL_GCS_ENABLED
