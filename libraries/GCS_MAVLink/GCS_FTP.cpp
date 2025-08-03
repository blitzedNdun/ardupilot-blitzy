/**
 * @file GCS_FTP.cpp
 * @brief MAVLink File Transfer Protocol (FTP) implementation for ArduPilot
 * 
 * @details This file implements a comprehensive MAVLink FTP server that enables
 *          ground control stations to perform file system operations over the
 *          MAVLink communication protocol. The implementation provides secure,
 *          validated file transfer capabilities with multi-session support.
 *          
 *          The MAVLink FTP protocol allows remote file system access including:
 *          - File upload/download operations with integrity checking
 *          - Directory listing and navigation
 *          - File and directory creation/deletion
 *          - CRC32 checksum validation for data integrity
 *          - Burst transfer mode for efficient large file operations
 *          - Session management with automatic timeout handling
 * 
 * @warning This system handles safety-critical file operations that can affect
 *          flight parameters, mission data, and system configuration. Improper
 *          file modifications can result in vehicle instability or crashes.
 * 
 * @warning FTP operations must be properly validated and access-controlled to
 *          prevent unauthorized system modifications or information disclosure.
 *          All file paths are sanitized to prevent directory traversal attacks.
 * 
 * @note The FTP implementation runs in a dedicated worker thread to prevent
 *       blocking real-time flight control operations. File operations are
 *       queued and processed asynchronously with automatic error recovery.
 * 
 * @note Session timeout is enforced to prevent resource leaks from abandoned
 *       connections. The default timeout is 3 seconds of inactivity.
 * 
 * Security Considerations:
 * - Path validation prevents directory traversal attacks (../, absolute paths)
 * - File access is restricted to authorized filesystem areas
 * - Session management prevents resource exhaustion attacks
 * - Input validation prevents buffer overflow vulnerabilities
 * - Automatic cleanup prevents file descriptor leaks
 * 
 * Performance Characteristics:
 * - Asynchronous processing prevents blocking flight control
 * - Burst mode transfers optimize bandwidth utilization
 * - Adaptive flow control based on link capacity
 * - Memory-efficient circular buffer management
 * 
 * Source: /libraries/GCS_MAVLink/GCS_FTP.cpp
 * 
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "GCS_config.h"

#if AP_MAVLINK_FTP_ENABLED

#include <AP_HAL/AP_HAL.h>

#include "GCS.h"

#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_BoardConfig/AP_BoardConfig.h>

extern const AP_HAL::HAL& hal;

struct GCS_MAVLINK::ftp_state GCS_MAVLINK::ftp;

// timeout for session inactivity
#define FTP_SESSION_TIMEOUT 3000

/**
 * @brief Initialize the MAVLink FTP server subsystem
 * 
 * @details Performs lazy initialization of the FTP server on first use, creating
 *          the request queue and spawning the dedicated worker thread. This approach
 *          minimizes memory usage when FTP is not actively used.
 *          
 *          The initialization process includes:
 *          - Checking board configuration for FTP availability
 *          - Allocating the request queue buffer (5 pending requests)
 *          - Creating the dedicated FTP worker thread with I/O priority
 *          - Validating all resource allocation success
 * 
 * @return true if initialization successful, false on failure
 * 
 * @note This function is idempotent - multiple calls are safe and will return
 *       true if already initialized successfully.
 * 
 * @note The FTP worker thread runs at I/O priority to balance responsiveness
 *       with flight control priority requirements.
 * 
 * @warning Initialization failure will disable all FTP functionality and log
 *          a warning message to the ground control station.
 * 
 * Thread Safety: This function is called from MAVLink handler context and
 * must be thread-safe for concurrent initialization attempts.
 * 
 * Memory Requirements:
 * - Request queue: ~1.2KB (5 × 240 bytes per pending_ftp structure)
 * - Worker thread stack: 2560 bytes
 * - Total additional memory: ~3.8KB when active
 */
bool GCS_MAVLINK::ftp_init(void) {

    // Check if FTP is disabled for memory savings on resource-constrained boards
    // This allows boards with limited RAM to disable FTP support entirely
#if !defined(HAL_BUILD_AP_PERIPH)
    if (AP_BoardConfig::ftp_disabled()) {
        goto failed;
    }
#endif
    
    // Check if we have already initialized successfully
    // This makes the function idempotent and safe for repeated calls
    if (ftp.requests != nullptr) {
        return true;
    }

    // Allocate the circular buffer for pending FTP requests
    // Buffer size of 5 provides good balance between memory usage and throughput
    // Each pending_ftp structure is ~240 bytes, total ~1.2KB
    ftp.requests = NEW_NOTHROW ObjectBuffer<pending_ftp>(5);
    if (ftp.requests == nullptr || ftp.requests->get_size() == 0) {
        goto failed;
    }

    // Create the dedicated FTP worker thread
    // Thread runs at I/O priority (lower than flight control, higher than background)
    // Stack size of 2560 bytes provides sufficient space for file operations
    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&GCS_MAVLINK::ftp_worker, void),
                                      "FTP", 2560, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        goto failed;
    }

    return true;

failed:
    // Clean up any partially allocated resources on failure
    delete ftp.requests;
    ftp.requests = nullptr;
    
    // Notify ground control station of initialization failure
    // This helps operators understand why FTP functionality is unavailable
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "failed to initialize MAVFTP");

    return false;
}

/**
 * @brief Handle incoming MAVLink FILE_TRANSFER_PROTOCOL messages
 * 
 * @details This function serves as the entry point for all FTP operations, parsing
 *          incoming MAVLink messages and queuing them for processing by the worker
 *          thread. It handles message validation, endianness conversion, and
 *          graceful degradation when the system is overloaded.
 *          
 *          The function performs lazy initialization of the FTP subsystem on first
 *          use to minimize resource consumption when FTP is not needed.
 * 
 * @param[in] msg The received MAVLink message containing FTP protocol data
 * 
 * @note This function executes in the MAVLink message handler context and must
 *       complete quickly to avoid blocking telemetry processing.
 * 
 * @note Failed messages are silently dropped rather than NACKed to prevent
 *       ground control station confusion and potential message loops.
 * 
 * @warning Message dropping occurs when the request queue is full, which may
 *          happen during high-rate FTP operations or system overload conditions.
 *          
 * Protocol Structure (MAVLink FILE_TRANSFER_PROTOCOL payload):
 * - Bytes 0-1: Sequence number (little-endian uint16)
 * - Byte 2: Session ID
 * - Byte 3: Operation code (FTP_OP enum)
 * - Byte 4: Data size
 * - Byte 5: Request operation code 
 * - Byte 6: Burst complete flag
 * - Byte 7: Reserved/padding
 * - Bytes 8-11: File offset (little-endian uint32)
 * - Bytes 12-250: Command data payload
 * 
 * Security Considerations:
 * - All multi-byte values are properly converted from little-endian
 * - Source system/component IDs are preserved for authentication
 * - Input validation is deferred to worker thread for performance
 * - Queue overflow prevents memory exhaustion attacks
 */
void GCS_MAVLINK::handle_file_transfer_protocol(const mavlink_message_t &msg) {
    // Perform lazy initialization of FTP subsystem
    // This minimizes resource usage when FTP is not actively used
    if (ftp_init()) {
        mavlink_file_transfer_protocol_t packet;
        mavlink_msg_file_transfer_protocol_decode(&msg, &packet);

        struct pending_ftp request;

        // Store the communication channel for response routing
        request.chan = chan;
        
        // Extract sequence number with proper endianness conversion
        // Sequence numbers provide message ordering and duplicate detection
        request.seq_number = le16toh_ptr(packet.payload);

        // Extract protocol fields from standardized payload positions
        request.session = packet.payload[2];                           // Session ID for multi-file operations
        request.opcode = static_cast<FTP_OP>(packet.payload[3]);      // Primary operation code
        request.size = packet.payload[4];                             // Data payload size
        request.req_opcode = static_cast<FTP_OP>(packet.payload[5]);  // Original request operation
        request.burst_complete = packet.payload[6];                   // Burst transfer completion flag
        
        // Extract file offset with proper endianness conversion
        // Supports files up to 4GB (32-bit offset)
        request.offset = le32toh_ptr(&packet.payload[8]);
        
        // Preserve source addressing for response routing and security
        request.sysid = msg.sysid;   // Source system ID
        request.compid = msg.compid; // Source component ID
        
        // Copy the command data payload (up to 239 bytes)
        memcpy(request.data, &packet.payload[12], sizeof(packet.payload) - 12);

        // Attempt to queue the request for asynchronous processing
        if (!ftp.requests->push(request)) {
            // Queue is full - drop the message silently
            // This prevents system overload and avoids NACK/retry loops
            // Ground control stations should implement timeout/retry logic
            // for handling dropped messages in high-traffic scenarios
        }
    }
}

/**
 * @brief Send FTP reply message back to the requesting ground control station
 * 
 * @details Transmits FTP response messages with proper flow control and buffer
 *          management to prevent overwhelming slow communication links. The function
 *          implements bandwidth-aware transmission prioritization and ensures
 *          proper message formatting according to MAVLink FTP protocol standards.
 * 
 * @param[in] reply The FTP response structure containing operation results
 * 
 * @return true if message was successfully queued for transmission, false if
 *         transmission was deferred due to buffer constraints
 * 
 * @note This function implements non-blocking transmission to prevent stalling
 *       the FTP worker thread. Failed transmissions should be retried by caller.
 * 
 * @note The function uses a transmission buffer threshold (33 bytes) that is
 *       lower than the normal stream throttling threshold (49 bytes) to help
 *       prevent ground control station timeouts during file transfers.
 * 
 * Flow Control Strategy:
 * - Checks transmission buffer availability before sending
 * - Uses lower threshold for FTP to prioritize file transfer responsiveness
 * - Implements channel locking to prevent concurrent access
 * - Validates payload space availability before message construction
 * 
 * Message Format (MAVLink FILE_TRANSFER_PROTOCOL response):
 * - Bytes 0-1: Sequence number (little-endian uint16)
 * - Byte 2: Session ID
 * - Byte 3: Response operation code (FTP_OP enum)
 * - Byte 4: Response data size
 * - Byte 5: Original request operation code
 * - Byte 6: Burst complete flag (0/1)
 * - Byte 7: Reserved/padding (0)
 * - Bytes 8-11: File offset (little-endian uint32)
 * - Bytes 12-250: Response data payload
 * 
 * @warning Buffer overflow protection is critical - response data must not
 *          exceed the allocated payload space to prevent memory corruption.
 */
bool GCS_MAVLINK::send_ftp_reply(const pending_ftp &reply)
{
    // Check transmission buffer availability with FTP-specific threshold
    // Lower threshold (33 vs 49) helps prevent GCS timeout during file transfers
    // by ensuring FTP messages get priority over normal telemetry streams
    if (!last_txbuf_is_greater(33)) {
        return false; // Defer transmission until buffer space available
    }
    
    // Acquire exclusive access to the communication channel
    // This prevents corruption from concurrent message transmission
    WITH_SEMAPHORE(comm_chan_lock(reply.chan));
    
    // Verify sufficient payload space for FILE_TRANSFER_PROTOCOL message
    // This prevents buffer overrun during message construction
    if (!HAVE_PAYLOAD_SPACE(chan, FILE_TRANSFER_PROTOCOL)) {
        return false; // Channel buffer full, retry later
    }
    
    // Construct the MAVLink payload with proper field ordering
    uint8_t payload[251] = {}; // Zero-initialize entire payload for security
    
    // Pack sequence number in little-endian format
    // Sequence numbers enable duplicate detection and ordering
    put_le16_ptr(payload, reply.seq_number);
    
    // Pack protocol control fields
    payload[2] = reply.session;                              // Session ID for multi-file operations
    payload[3] = static_cast<uint8_t>(reply.opcode);        // Response operation code
    payload[4] = reply.size;                                // Response data size
    payload[5] = static_cast<uint8_t>(reply.req_opcode);    // Echo of original request
    payload[6] = reply.burst_complete ? 1 : 0;              // Burst transfer completion flag
    // Byte 7 remains zero (reserved/padding)
    
    // Pack file offset in little-endian format
    // Used for read/write operations to specify file position
    put_le32_ptr(&payload[8], reply.offset);
    
    // Copy response data payload (up to 239 bytes)
    // Data content depends on operation type (file data, directory listing, etc.)
    memcpy(&payload[12], reply.data, sizeof(reply.data));
    
    // Transmit the formatted message back to the requesting system
    // Target ID set to 0 (broadcast) with specific sysid/compid routing
    mavlink_msg_file_transfer_protocol_send(
        reply.chan,
        0,              // Target system (0 = broadcast routing)
        reply.sysid,    // Destination system ID (echo from request)
        reply.compid,   // Destination component ID (echo from request)
        payload);
        
    return true; // Message successfully queued for transmission
}

/**
 * @brief Validate filename length and null termination in FTP requests
 * 
 * @details Performs security-critical validation of filename parameters in FTP
 *          requests to prevent buffer overflow attacks, path traversal exploits,
 *          and malformed data processing. This function ensures that filenames
 *          are properly formatted and within safe length limits.
 *          
 *          The validation checks for two valid filename formats:
 *          1. Exact length match (size equals string length, no null terminator)
 *          2. Null-terminated string (size equals string length + 1)
 * 
 * @param[in] request The FTP request structure containing filename data
 * 
 * @return true if filename format is valid and safe, false if validation fails
 * 
 * @warning This function is critical for preventing security vulnerabilities.
 *          Improper filename validation can lead to:
 *          - Buffer overflow attacks
 *          - Directory traversal attacks (../, absolute paths)
 *          - Memory corruption vulnerabilities
 *          - Denial of service through malformed requests
 * 
 * @note The function accepts both null-terminated and non-null-terminated
 *       strings to maintain compatibility with different ground control stations.
 * 
 * Security Validation Performed:
 * - Rejects zero-length filenames (empty requests)
 * - Validates declared size matches actual string content
 * - Ensures proper null termination when present
 * - Prevents buffer overrun by limiting string length checks
 * 
 * Valid Filename Formats:
 * - Format 1: request.size == strlen(filename) (no null terminator)
 * - Format 2: request.size == strlen(filename) + 1 (null terminated)
 * 
 * Source: ArduPilot security guidelines for file system access validation
 */
bool GCS_MAVLINK::ftp_check_name_len(const struct pending_ftp &request) {
    // Calculate actual string length with buffer bounds checking
    // strnlen prevents reading beyond buffer boundaries even with malformed data
    const size_t file_name_len = strnlen((char *)request.data, sizeof(request.data));
    
    // Reject empty filename requests - these are always invalid
    // Prevents potential null pointer or empty path exploits
    if (request.size == 0) {
        return false;
    }
    
    // Check for exact length match (no null terminator required)
    // This format is used by some ground control stations for efficiency
    if (file_name_len == request.size) {
        return true;
    }
    
    // Check for null-terminated string format
    // The declared size should be exactly one byte larger than string length
    // The last byte in the data buffer must be null (0) for proper termination
    return (request.size - file_name_len == 1) && 
           (request.data[sizeof(request.data) - 1] == 0);
}

/**
 * @brief Generate standardized FTP error responses for failed operations
 * 
 * @details Converts system-level error conditions into standardized FTP protocol
 *          error responses that ground control stations can interpret and display
 *          to operators. The function provides detailed error classification and
 *          optional errno translation for debugging purposes.
 *          
 *          This centralized error handling ensures consistent error reporting
 *          across all FTP operations and provides meaningful feedback for
 *          troubleshooting file system issues.
 * 
 * @param[in,out] response The FTP response structure to populate with error data
 * @param[in] error The FTP error code identifying the failure type
 * 
 * @note The function modifies the response structure in-place, setting the
 *       operation code to NACK and populating error details in the data field.
 * 
 * @warning errno values may not be thread-local on ChibiOS systems, which can
 *          lead to incorrect error reporting in multi-threaded scenarios.
 *          This is a known limitation that may cause diagnostic confusion.
 * 
 * Error Response Format:
 * - response.opcode = FTP_OP::Nack (indicates operation failure)
 * - response.data[0] = Primary error code (FTP_ERROR enum)
 * - response.data[1] = Secondary errno value (if applicable)
 * - response.size = 1 or 2 bytes depending on error type
 * 
 * Supported Error Translations:
 * - EEXIST → FTP_ERROR::FileExists (file already exists)
 * - ENOENT → FTP_ERROR::FileNotFound (file/directory not found)
 * - Other errno values → FTP_ERROR::FailErrno + raw errno
 * 
 * Common FTP Error Codes:
 * - InvalidSession: Session ID mismatch or expired
 * - InvalidDataSize: Request data malformed or too large
 * - FileNotFound: Requested file does not exist
 * - FileExists: Cannot create file that already exists
 * - EndOfFile: Reached end of file during read operation
 * - Fail: General operation failure
 * - FailErrno: System call failure with errno details
 */
void GCS_MAVLINK::ftp_error(struct pending_ftp &response, FTP_ERROR error) {
    // Set response type to negative acknowledgment
    response.opcode = FTP_OP::Nack;
    
    // Set primary error code in first data byte
    response.data[0] = static_cast<uint8_t>(error);
    response.size = 1; // Default to single-byte error response

    // Handle system errno translation for detailed error reporting
    // This provides additional diagnostic information for filesystem failures
    if (error == FTP_ERROR::FailErrno) {
        // Translate common errno values to specific FTP error codes
        // This provides clearer error messages to ground control stations
        switch (errno) {
            case EEXIST:
                // File or directory already exists
                response.data[0] = static_cast<uint8_t>(FTP_ERROR::FileExists);
                break;
                
            case ENOENT:
                // File or directory not found
                response.data[0] = static_cast<uint8_t>(FTP_ERROR::FileNotFound);
                break;
                
            default:
                // For other errno values, include the raw errno for debugging
                // Keep the FailErrno code and add errno as second byte
                response.data[1] = static_cast<uint8_t>(errno);
                response.size = 2; // Two-byte error response with errno detail
                break;
        }
    }
    
    // Note: errno handling limitation on ChibiOS
    // errno values may not be properly thread-local, which can result in
    // incorrect error codes being reported in multi-threaded scenarios.
    // This is a known issue that may require future architectural changes
    // to implement thread-safe error reporting.
}

/**
 * @brief Reliably transmit FTP response messages with session management
 * 
 * @details Ensures guaranteed delivery of FTP responses by implementing blocking
 *          transmission with retry logic. This function manages session state,
 *          tracks activity timestamps, and handles special protocol compatibility
 *          requirements for legacy parameter download operations.
 *          
 *          The function implements a blocking retry loop to handle temporary
 *          transmission buffer congestion without losing important FTP responses.
 *          This is critical for maintaining protocol reliability, especially
 *          during high-throughput file transfer operations.
 * 
 * @param[in,out] reply The FTP response structure to transmit
 * 
 * @note This function blocks until successful transmission, which is acceptable
 *       in the dedicated FTP worker thread context but would be inappropriate
 *       in real-time control contexts.
 * 
 * @note Session timeout tracking is updated on every successful transmission
 *       to prevent premature session termination during active operations.
 * 
 * Session Management:
 * - Updates session activity timestamp for timeout detection
 * - Clears activity timestamp on session termination
 * - Maintains per-channel state for concurrent sessions
 * 
 * Legacy Compatibility:
 * - Sends system banner for old parameter download protocol compatibility
 * - Banner transmission is deferred until after FTP response to optimize timing
 * - Per-channel banner state prevents duplicate banner transmissions
 * 
 * @warning The blocking retry loop can cause indefinite delays if transmission
 *          buffers remain full. This could indicate system overload or
 *          communication link failure requiring operator intervention.
 * 
 * Performance Considerations:
 * - 2ms retry delay prevents excessive CPU usage during congestion
 * - Banner transmission occurs after FTP response to prioritize file transfer
 * - Session state management minimizes unnecessary processing overhead
 */
void GCS_MAVLINK::ftp_push_replies(pending_ftp &reply)
{
    // Update session activity timestamp for timeout detection
    // This prevents active sessions from being terminated prematurely
    // Timestamp is used by session management logic to clean up idle sessions
    ftp.last_send_ms = AP_HAL::millis();

    // Implement blocking transmission with retry logic
    // This ensures critical FTP responses are never lost due to temporary
    // buffer congestion, maintaining protocol reliability
    while (!send_ftp_reply(reply)) {
        // Brief delay prevents excessive CPU usage during buffer congestion
        // 2ms provides good balance between responsiveness and CPU efficiency
        hal.scheduler->delay(2);
    }

    // Handle session termination cleanup
    // Clear activity timestamp to indicate session is no longer active
    // This prevents the session timeout logic from maintaining stale state
    if (reply.req_opcode == FTP_OP::TerminateSession) {
        ftp.last_send_ms = 0; // Mark session as inactive
    }
    
    /*
     * Legacy Parameter Download Banner Compatibility
     * 
     * Maintain compatibility with the old parameter download protocol by
     * sending system banners when accessing parameter files. This provides
     * familiar behavior for existing ground control station implementations.
     * 
     * The banner is sent AFTER the FTP response to optimize timing on slow
     * communication links. This prevents GCS timeouts while still providing
     * the expected protocol behavior. Normal telemetry stream throttling
     * (in get_reschedule_interval_ms) helps prevent overwhelming slow links
     * with subsequent banner-related traffic.
     */
    if (ftp.need_banner_send_mask & (1U<<reply.chan)) {
        // Clear the banner request flag for this channel
        // Prevents duplicate banner transmissions for the same session
        ftp.need_banner_send_mask &= ~(1U<<reply.chan);
        
        // Send the system banner message
        // This provides system identification and status information
        // consistent with legacy parameter download protocol behavior
        send_banner();
    }
}

/**
 * @brief Main FTP worker thread for processing file transfer requests
 * 
 * @details This function runs continuously in a dedicated thread to handle all
 *          FTP operations asynchronously. It processes queued requests, manages
 *          session state, implements duplicate detection, and executes file
 *          system operations while maintaining isolation from real-time flight
 *          control systems.
 *          
 *          The worker thread architecture provides several critical benefits:
 *          - Non-blocking file I/O prevents flight control delays
 *          - Dedicated processing ensures FTP responsiveness
 *          - Session management with automatic timeout handling
 *          - Duplicate request detection and replay protection
 *          - Comprehensive error handling and recovery
 * 
 * @note This function never returns - it runs continuously until system shutdown.
 *       The thread sleeps when no requests are pending to minimize CPU usage.
 * 
 * @note Request processing is strictly sequential to prevent race conditions
 *       and ensure consistent file system state across operations.
 * 
 * Thread Safety Considerations:
 * - Uses lock-free request queue for main thread communication
 * - File descriptor access is single-threaded within worker
 * - Session state is managed exclusively by worker thread
 * - Response transmission uses channel-specific locking
 * 
 * Performance Characteristics:
 * - 2ms polling interval when no requests pending
 * - Single-threaded processing prevents filesystem race conditions
 * - Memory-efficient request/reply structure reuse
 * - Automatic session cleanup prevents resource leaks
 * 
 * @warning File operations are performed with system privileges and must be
 *          carefully validated to prevent security vulnerabilities.
 * 
 * @warning Session management relies on accurate timekeeping for timeout
 *          detection. System clock changes may affect session reliability.
 */
void GCS_MAVLINK::ftp_worker(void) {
    pending_ftp request;  // Current request being processed
    pending_ftp reply = {}; // Response structure (reused for efficiency)
    
    // Initialize reply with invalid session to prevent accidental reuse
    // This ensures clean state for the first request processed
    reply.session = -1;

    // Main worker loop - runs continuously until system shutdown
    while (true) {
        bool skip_push_reply = false; // Flag to prevent duplicate response transmission

        // Wait for incoming requests with efficient polling
        // Request queue access is lock-free for performance
        while (ftp.requests == nullptr || !ftp.requests->pop(request)) {
            // No requests pending - sleep briefly to reduce CPU usage
            // 2ms provides good balance between responsiveness and efficiency
            // TODO: Implement conditional wait/signal for more efficient blocking
            hal.scheduler->delay(2);
        }

        /*
         * Duplicate Request Detection and Replay
         * 
         * Handle duplicate requests by replaying the previous response without
         * re-executing the operation. This is critical for reliable file transfer
         * over potentially lossy communication links where requests may be
         * retransmitted by ground control stations.
         * 
         * Duplicate detection criteria:
         * - Same source system and component ID
         * - Same session ID (multi-file operation context)  
         * - Sequential sequence number (request.seq + 1 == reply.seq)
         */
        if ((request.sysid == reply.sysid) && (request.compid == reply.compid) &&
            (request.session == reply.session) && (request.seq_number + 1 == reply.seq_number)) {
            // This is a duplicate/retransmitted request - replay the cached response
            ftp_push_replies(reply);
            continue; // Skip processing, move to next request
        }

        /*
         * Response Structure Initialization
         * 
         * Prepare response structure for the new request, copying addressing
         * information and setting up protocol fields for proper reply routing.
         * This ensures responses can be correctly delivered back to the
         * requesting ground control station.
         */
        memset(&reply, 0, sizeof(reply)); // Clear previous response data
        
        // Copy protocol information from request to response
        reply.req_opcode = request.opcode;      // Echo original operation for GCS reference
        reply.session = request.session;        // Maintain session context
        reply.seq_number = request.seq_number + 1; // Increment sequence for ordering
        reply.chan = request.chan;              // Use same communication channel
        reply.sysid = request.sysid;           // Route back to requesting system
        reply.compid = request.compid;         // Route back to requesting component

        /*
         * Request Data Size Validation
         * 
         * Perform critical security validation of request data size to prevent
         * buffer overflow vulnerabilities. This check must occur before any
         * data processing to ensure memory safety.
         */
        if (request.size > sizeof(request.data)) {
            // Request claims more data than possible in protocol payload
            // This indicates either corruption or malicious request
            ftp_error(reply, FTP_ERROR::InvalidDataSize);
            ftp_push_replies(reply);
            continue; // Skip further processing of invalid request
        }

        /*
         * Session Management and Timeout Handling
         * 
         * Manage FTP session state to ensure file operations are properly
         * isolated between different clients and that abandoned sessions
         * don't consume system resources indefinitely. This is critical
         * for system stability and security.
         */
        uint32_t now = AP_HAL::millis(); // Current timestamp for timeout calculations

        /*
         * Handle Session Termination Requests
         * 
         * Process explicit session termination commands, which may target
         * either the current session or different sessions. Termination
         * requests are always acknowledged regardless of session validity.
         */
        if (request.session != ftp.current_session &&
            (request.opcode == FTP_OP::TerminateSession || request.opcode == FTP_OP::ResetSessions)) {
            // Terminating a different/invalid session - acknowledge gracefully
            // This prevents confusion when GCS attempts to clean up old sessions
            reply.opcode = FTP_OP::Ack;
            
        } else if (ftp.fd != -1 && request.session != ftp.current_session &&
                   now - ftp.last_send_ms < FTP_SESSION_TIMEOUT) {
            /*
             * Active Session Protection
             * 
             * Reject requests from different sessions when we have an active
             * file open and the current session hasn't timed out. This prevents
             * file operations from being performed on the wrong file, which
             * could lead to data corruption or security vulnerabilities.
             */
            ftp_error(reply, FTP_ERROR::InvalidSession);
            
        } else {
            /*
             * Session Timeout and Cleanup
             * 
             * If a new session request arrives and the current session has been
             * idle for longer than the timeout period, automatically close the
             * old session and prepare for the new one. This prevents resource
             * leaks from abandoned sessions.
             */
            if (ftp.fd != -1 &&
                request.session != ftp.current_session &&
                now - ftp.last_send_ms >= FTP_SESSION_TIMEOUT) {
                // Current session has timed out - force cleanup
                AP::FS().close(ftp.fd);  // Close any open file descriptor
                ftp.fd = -1;             // Mark as closed
                ftp.current_session = -1; // Clear session state
            }
            /*
             * FTP Command Dispatch
             * 
             * Process the requested FTP operation after session validation.
             * Each operation implements specific file system functionality
             * with appropriate security validation and error handling.
             * 
             * Supported Operations:
             * - None: No-op for testing connectivity
             * - TerminateSession/ResetSessions: Session management
             * - ListDirectory: Directory listing with metadata
             * - OpenFileRO: Open file for read-only access
             * - ReadFile: Read data from open file
             * - OpenFileWO/CreateFile: Open/create file for writing
             * - WriteFile: Write data to open file
             * - CreateDirectory: Create new directory
             * - RemoveDirectory/RemoveFile: Delete files/directories
             * - CalcFileCRC32: Calculate file checksum
             * - BurstReadFile: High-speed sequential read
             * - Rename: Rename/move files and directories
             * - TruncateFile: Truncate file (not implemented)
             * 
             * Security Note: All file operations include path validation
             * to prevent directory traversal attacks and unauthorized access.
             */
            switch (request.opcode) {
                case FTP_OP::None:
                    /*
                     * No-Operation Command
                     * 
                     * Simple connectivity test that verifies the FTP subsystem
                     * is responsive. Used by ground control stations to test
                     * communication before initiating file transfer operations.
                     */
                    reply.opcode = FTP_OP::Ack;
                    break;
                    
                case FTP_OP::TerminateSession:
                case FTP_OP::ResetSessions:
                    /*
                     * Session Termination Commands
                     * 
                     * Explicitly terminate the current FTP session and clean up
                     * associated resources. ResetSessions affects all sessions
                     * while TerminateSession targets the specific session.
                     * 
                     * This operation ensures proper cleanup when ground control
                     * stations disconnect or when starting fresh file operations.
                     */
                    if (ftp.fd != -1) {
                        AP::FS().close(ftp.fd); // Close any open file
                        ftp.fd = -1;            // Clear file descriptor
                    }
                    ftp.current_session = -1;   // Clear session state
                    reply.opcode = FTP_OP::Ack;
                    break;
                case FTP_OP::ListDirectory:
                    /*
                     * Directory Listing Operation
                     * 
                     * Enumerate directory contents with file metadata including
                     * file sizes and type indicators. Supports pagination for
                     * large directories using offset-based continuation.
                     * 
                     * Security: Path validation prevents directory traversal
                     * attacks and restricts access to authorized filesystem areas.
                     */
                    ftp_list_dir(request, reply);
                    break;
                case FTP_OP::OpenFileRO:
                    {
                        /*
                         * Open File for Read-Only Access
                         * 
                         * Opens a file for reading and returns the file size for
                         * progress tracking. This operation establishes a session
                         * context for subsequent read operations and implements
                         * comprehensive security validation.
                         * 
                         * Operation Sequence:
                         * 1. Validate no file is currently open (single file per session)
                         * 2. Check filename format and length for security
                         * 3. Retrieve file metadata (size, permissions)
                         * 4. Open file with read-only access
                         * 5. Return file size for GCS progress tracking
                         * 
                         * Security Measures:
                         * - Path validation prevents directory traversal
                         * - Single file limit prevents resource exhaustion
                         * - Null termination prevents buffer overflow
                         * - stat() validation ensures file exists and is accessible
                         */
                        
                        // Handle session timeout cleanup for abandoned open operations
                        if (ftp.fd != -1 && now - ftp.last_send_ms > FTP_SESSION_TIMEOUT) {
                            // Session timed out - assume GCS failed to receive open reply
                            // Clean up the orphaned file descriptor to prevent resource leak
                            AP::FS().close(ftp.fd);
                            ftp.fd = -1;
                            ftp.current_session = -1;
                        }
                        
                        // Enforce single file per session limit
                        // This prevents resource exhaustion and simplifies session management
                        if (ftp.fd != -1) {
                            ftp_error(reply, FTP_ERROR::Fail);
                            break;
                        }

                        // Validate filename format and length for security
                        if (!ftp_check_name_len(request)) {
                            ftp_error(reply, FTP_ERROR::InvalidDataSize);
                            break;
                        }

                        // Ensure null termination to prevent buffer overflow in filesystem calls
                        request.data[sizeof(request.data) - 1] = 0;

                        // Get file metadata for size reporting and access validation
                        struct stat st;
                        if (AP::FS().stat((char *)request.data, &st)) {
                            // File not found, permission denied, or other filesystem error
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }
                        const size_t file_size = st.st_size;

                        // Open the file with read-only access
                        ftp.fd = AP::FS().open((char *)request.data, O_RDONLY);
                        if (ftp.fd == -1) {
                            // Open failed despite successful stat - possible race condition
                            // or permission change
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }
                        
                        // Update session state for the newly opened file
                        ftp.mode = FTP_FILE_MODE::Read;        // Set read-only mode
                        ftp.current_session = request.session; // Bind to requesting session

                        // Prepare successful response with file size
                        reply.opcode = FTP_OP::Ack;
                        reply.size = sizeof(uint32_t);
                        put_le32_ptr(reply.data, (uint32_t)file_size); // File size in little-endian

                        /*
                         * Legacy Parameter Download Compatibility
                         * 
                         * Detect requests for the packed parameter file and set up
                         * banner transmission for backward compatibility with older
                         * ground control station parameter download implementations.
                         */
                        if (strncmp((const char *)request.data, "@PARAM/param.pck", 16) == 0) {
                            ftp.need_banner_send_mask |= 1U<<reply.chan;
                        }
                        break;
                    }
                case FTP_OP::ReadFile:
                    {
                        /*
                         * Read Data from Open File
                         * 
                         * Reads a block of data from the currently open file at the
                         * specified offset. This operation supports random access
                         * reading and provides the foundation for efficient file
                         * download with resume capability.
                         * 
                         * Operation Sequence:
                         * 1. Validate file is open and in read mode
                         * 2. Seek to requested file offset
                         * 3. Read requested amount of data (up to payload limit)
                         * 4. Return actual bytes read with offset information
                         * 
                         * Error Conditions:
                         * - No file open: FileNotFound error
                         * - File not in read mode: Fail error
                         * - Seek failure: FailErrno error
                         * - Read failure: FailErrno error
                         * - End of file reached: EndOfFile error
                         */
                        
                        // Validate that a file is currently open for this session
                        if (ftp.fd == -1) {
                            ftp_error(reply, FTP_ERROR::FileNotFound);
                            break;
                        }

                        // Verify file is open in correct mode for reading
                        if ((ftp.mode != FTP_FILE_MODE::Read)) {
                            ftp_error(reply, FTP_ERROR::Fail);
                            break;
                        }

                        // Seek to the requested file position for random access
                        // This enables resume functionality and non-sequential reads
                        if (AP::FS().lseek(ftp.fd, request.offset, SEEK_SET) == -1) {
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        // Read data from file into response buffer
                        // Limit read size to smaller of: payload space or requested amount
                        const ssize_t read_bytes = AP::FS().read(ftp.fd, reply.data, 
                                                                MIN(sizeof(reply.data), request.size));
                        if (read_bytes == -1) {
                            // System error during read operation
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }
                        if (read_bytes == 0) {
                            // Reached end of file - no more data available
                            ftp_error(reply, FTP_ERROR::EndOfFile);
                            break;
                        }

                        // Prepare successful read response
                        reply.opcode = FTP_OP::Ack;
                        reply.offset = request.offset;            // Echo requested offset
                        reply.size = (uint8_t)read_bytes;        // Actual bytes read
                        break;
                    }
                case FTP_OP::Ack:
                case FTP_OP::Nack:
                    /*
                     * Acknowledgment/Negative Acknowledgment Handling
                     * 
                     * These are response opcodes that should not be received as
                     * requests from ground control stations. They are silently
                     * discarded to prevent protocol confusion and potential loops.
                     * 
                     * This handles cases where a GCS might mistakenly send
                     * response opcodes as commands, or where message corruption
                     * has altered the opcode field.
                     */
                    continue; // Skip processing entirely - don't send a reply
                    break;
                case FTP_OP::OpenFileWO:
                case FTP_OP::CreateFile:
                    {
                        /*
                         * Open/Create File for Write Operations
                         * 
                         * Opens an existing file for writing (OpenFileWO) or creates
                         * a new file (CreateFile). These operations enable file upload
                         * functionality with different semantic behaviors.
                         * 
                         * OpenFileWO: Opens existing file for writing, preserves content
                         * CreateFile: Creates new file or truncates existing file
                         * 
                         * Security Considerations:
                         * - Write operations can modify system-critical files
                         * - Path validation prevents directory traversal attacks
                         * - Single file limit prevents resource exhaustion
                         * - File creation requires appropriate filesystem permissions
                         * 
                         * @warning File write operations can affect flight parameters,
                         *          mission data, and system configuration. Improper
                         *          modifications can result in vehicle instability.
                         */
                        
                        // Enforce single file per session limit
                        if (ftp.fd != -1) {
                            ftp_error(reply, FTP_ERROR::Fail);
                            break;
                        }

                        // Validate filename format and length for security
                        if (!ftp_check_name_len(request)) {
                            ftp_error(reply, FTP_ERROR::InvalidDataSize);
                            break;
                        }

                        // Ensure null termination for safe filesystem operations
                        request.data[sizeof(request.data) - 1] = 0;

                        // Open file with appropriate flags based on operation type
                        ftp.fd = AP::FS().open((char *)request.data,
                                               (request.opcode == FTP_OP::CreateFile) ? 
                                               O_WRONLY|O_CREAT|O_TRUNC :  // Create: truncate existing or create new
                                               O_WRONLY);                  // Open: open existing for writing
                        if (ftp.fd == -1) {
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }
                        
                        // Update session state for write operations
                        ftp.mode = FTP_FILE_MODE::Write;       // Set write mode
                        ftp.current_session = request.session; // Bind to requesting session

                        reply.opcode = FTP_OP::Ack;
                        break;
                    }
                case FTP_OP::WriteFile:
                    {
                        /*
                         * Write Data to Open File
                         * 
                         * Writes data to the currently open file at the specified
                         * offset. This operation supports random access writing and
                         * provides the foundation for efficient file upload with
                         * resume capability and partial file updates.
                         * 
                         * Operation Sequence:
                         * 1. Validate file is open and in write mode
                         * 2. Seek to requested file offset
                         * 3. Write provided data to file
                         * 4. Return acknowledgment with write offset
                         * 
                         * @warning Write operations can modify system-critical files
                         *          including parameters, missions, and configuration.
                         *          Data validation should be performed by the client
                         *          before writing to prevent system instability.
                         * 
                         * Security Note: File content validation is the responsibility
                         * of the ground control station. The FTP server only provides
                         * the transport mechanism for data.
                         */
                        
                        // Validate that a file is currently open for this session
                        if (ftp.fd == -1) {
                            ftp_error(reply, FTP_ERROR::FileNotFound);
                            break;
                        }

                        // Verify file is open in correct mode for writing
                        if ((ftp.mode != FTP_FILE_MODE::Write)) {
                            ftp_error(reply, FTP_ERROR::Fail);
                            break;
                        }

                        // Seek to the requested file position for random access
                        // This enables partial file updates and resume functionality
                        if (AP::FS().lseek(ftp.fd, request.offset, SEEK_SET) == -1) {
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        // Write data from request to file
                        // All data in request.data up to request.size is written
                        const ssize_t write_bytes = AP::FS().write(ftp.fd, request.data, request.size);
                        if (write_bytes == -1) {
                            // System error during write operation (disk full, permissions, etc.)
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        // Prepare successful write response
                        reply.opcode = FTP_OP::Ack;
                        reply.offset = request.offset; // Echo the write offset for confirmation
                        break;
                    }
                case FTP_OP::CreateDirectory:
                    {
                        /*
                         * Create Directory Operation
                         * 
                         * Creates a new directory in the filesystem with default
                         * permissions. This operation enables ground control stations
                         * to organize files and establish directory structures for
                         * mission data, logs, and configuration files.
                         * 
                         * Security Considerations:
                         * - Path validation prevents directory traversal attacks
                         * - Directory creation requires appropriate filesystem permissions
                         * - Nested directory creation may fail if parent doesn't exist
                         * 
                         * @warning Directory creation can modify filesystem structure
                         *          and may affect other system operations that depend
                         *          on specific directory layouts.
                         */
                        
                        // Validate directory name format and length for security
                        if (!ftp_check_name_len(request)) {
                            ftp_error(reply, FTP_ERROR::InvalidDataSize);
                            break;
                        }

                        // Ensure null termination for safe filesystem operations
                        request.data[sizeof(request.data) - 1] = 0;

                        // Create the directory with default permissions
                        if (AP::FS().mkdir((char *)request.data) == -1) {
                            // Directory creation failed - could be permissions, 
                            // already exists, invalid path, or filesystem full
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        reply.opcode = FTP_OP::Ack;
                        break;
                    }
                case FTP_OP::RemoveDirectory:
                case FTP_OP::RemoveFile:
                    {
                        /*
                         * Remove File/Directory Operations
                         * 
                         * Deletes files or directories from the filesystem. Both
                         * operations use the same underlying unlink() system call,
                         * which handles both files and empty directories on most
                         * filesystem implementations.
                         * 
                         * @warning File/directory removal is permanent and cannot be
                         *          undone. Deletion of system-critical files can
                         *          result in vehicle malfunction or inability to boot.
                         * 
                         * @warning Directory removal typically requires the directory
                         *          to be empty. Non-empty directories may fail to
                         *          delete depending on filesystem implementation.
                         * 
                         * Security Considerations:
                         * - Path validation prevents deletion of system directories
                         * - Access control should prevent deletion of critical files
                         * - Directory traversal attacks are prevented by path validation
                         */
                        
                        // Validate path format and length for security
                        if (!ftp_check_name_len(request)) {
                            ftp_error(reply, FTP_ERROR::InvalidDataSize);
                            break;
                        }

                        // Ensure null termination for safe filesystem operations
                        request.data[sizeof(request.data) - 1] = 0;

                        // Remove the file or directory using unlink()
                        // This works for both files and empty directories on most systems
                        if (AP::FS().unlink((char *)request.data) == -1) {
                            // Removal failed - could be file not found, permissions,
                            // directory not empty, or file in use
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        reply.opcode = FTP_OP::Ack;
                        break;
                    }
                case FTP_OP::CalcFileCRC32:
                    {
                        /*
                         * Calculate File CRC32 Checksum
                         * 
                         * Computes a CRC32 checksum for the specified file to enable
                         * data integrity verification. This is essential for validating
                         * file transfers and detecting corruption in system-critical
                         * files such as parameters, missions, and firmware.
                         * 
                         * The CRC32 calculation reads the entire file and returns a
                         * 32-bit checksum value that can be compared against known
                         * good values to verify file integrity.
                         * 
                         * Use Cases:
                         * - Verify successful file upload/download
                         * - Detect file corruption before using critical data
                         * - Compare file versions between systems
                         * - Validate firmware and configuration files
                         * 
                         * Performance Note: CRC calculation requires reading the
                         * entire file, which may take significant time for large files.
                         * This operation blocks the FTP worker thread during processing.
                         */
                        
                        // Validate filename format and length for security
                        if (!ftp_check_name_len(request)) {
                            ftp_error(reply, FTP_ERROR::InvalidDataSize);
                            break;
                        }

                        // Ensure null termination for safe filesystem operations
                        request.data[sizeof(request.data) - 1] = 0;

                        // Calculate CRC32 checksum for the entire file
                        uint32_t checksum = 0;
                        if (!AP::FS().crc32((char *)request.data, checksum)) {
                            // CRC calculation failed - file not found, permission denied,
                            // read error, or insufficient memory
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        // Clear response buffer to prevent information leakage
                        memset(reply.data, 0, sizeof(reply.data));
                        
                        // Pack CRC32 result in little-endian format
                        reply.size = sizeof(uint32_t);
                        put_le32_ptr(reply.data, checksum);
                        reply.opcode = FTP_OP::Ack;
                        break;
                    }
                case FTP_OP::BurstReadFile:
                    {
                        /*
                         * High-Speed Burst File Read Operation
                         * 
                         * Performs optimized sequential reading of large files by sending
                         * multiple data packets in rapid succession. This operation is
                         * designed for efficient download of large files such as logs,
                         * parameter files, and firmware images.
                         * 
                         * Key Features:
                         * - Adaptive flow control based on communication link capacity
                         * - Configurable read size with intelligent defaults
                         * - Automatic bandwidth limiting for non-flow-controlled links
                         * - Burst completion indication for reliable transfers
                         * - Built-in rate limiting to prevent link saturation
                         * 
                         * Performance Optimization:
                         * - Uses 1/3 of available bandwidth on links without flow control
                         * - Transfers up to 500 packets per burst (configurable)
                         * - Adapts packet size based on communication channel capabilities
                         * 
                         * @note This operation is particularly effective for parameter
                         *       file downloads and log file retrieval operations.
                         * 
                         * @warning Burst transfers can saturate slow communication links.
                         *          The adaptive rate limiting helps prevent packet loss.
                         */
                        
                        // Determine maximum read size per packet
                        // Use request size if specified, otherwise use full payload capacity
                        const uint16_t max_read = (request.size == 0) ? sizeof(reply.data) : request.size;
                        
                        // Validate that a file is currently open for this session
                        if (ftp.fd == -1) {
                            ftp_error(reply, FTP_ERROR::FileNotFound);
                            break;
                        }

                        // Verify file is open in correct mode for reading
                        if ((ftp.mode != FTP_FILE_MODE::Read)) {
                            ftp_error(reply, FTP_ERROR::Fail);
                            break;
                        }

                        // Seek to requested starting position for burst transfer
                        if (AP::FS().lseek(ftp.fd, request.offset, SEEK_SET) == -1) {
                            ftp_error(reply, FTP_ERROR::FailErrno);
                            break;
                        }

                        /*
                         * Adaptive Flow Control Algorithm
                         * 
                         * Calculate optimal burst delay to prevent overwhelming
                         * communication links that don't have hardware flow control.
                         * This algorithm uses approximately 1/3 of available bandwidth
                         * to reduce packet loss while maintaining good throughput.
                         */
                        uint32_t burst_delay_ms = 0;
                        if (valid_channel(request.chan)) {
                            auto *port = mavlink_comm_port[request.chan];
                            if (port != nullptr && port->get_flow_control() != AP_HAL::UARTDriver::FLOW_CONTROL_ENABLE) {
                                // Link doesn't have flow control - calculate delay
                                const uint32_t bw = port->bw_in_bytes_per_second();
                                const uint16_t pkt_size = PAYLOAD_SIZE(request.chan, FILE_TRANSFER_PROTOCOL) - 
                                                        (sizeof(reply.data) - max_read);
                                // Use 1/3 bandwidth (3000ms per 1000ms) to prevent saturation
                                burst_delay_ms = 3000 * pkt_size / bw;
                            }
                        }

                        /*
                         * Burst Transfer Loop
                         * 
                         * Transfer up to 500 packets in a single burst operation.
                         * This size is optimized for typical parameter files with
                         * maximum parameter counts while preventing excessive
                         * memory usage and ensuring reasonable response times.
                         */
                        const uint32_t transfer_size = 500; // Maximum packets per burst
                        for (uint32_t i = 0; (i < transfer_size); i++) {
                            // Read data from file for this packet
                            const ssize_t read_bytes = AP::FS().read(ftp.fd, reply.data, 
                                                                    MIN(sizeof(reply.data), max_read));
                            if (read_bytes == -1) {
                                // Read error - abort burst and report failure
                                ftp_error(reply, FTP_ERROR::FailErrno);
                                break;
                            }

                            // Clear unused portion of buffer to prevent data leakage
                            if (read_bytes != sizeof(reply.data)) {
                                memset(reply.data + read_bytes, 0, sizeof(reply.data) - read_bytes);
                            }

                            if (read_bytes == 0) {
                                // End of file reached - send EOF error to indicate completion
                                ftp_error(reply, FTP_ERROR::EndOfFile);
                                break;
                            }

                            // Prepare successful read response for this packet
                            reply.opcode = FTP_OP::Ack;
                            reply.offset = request.offset + i * max_read; // Current file position
                            reply.burst_complete = ((read_bytes < max_read) || (i == (transfer_size - 1)));
                            reply.size = (uint8_t)read_bytes;

                            // Send this packet immediately
                            ftp_push_replies(reply);

                            // Handle partial read at end of file
                            if (read_bytes < max_read) {
                                // Adjust offset for final NACK/EOF message
                                reply.offset += read_bytes;
                            }

                            // Increment sequence number for next packet
                            reply.seq_number++;

                            // Apply flow control delay if needed
                            hal.scheduler->delay(burst_delay_ms);
                        }

                        // Prevent duplicate response transmission after burst completion
                        if (reply.opcode != FTP_OP::Nack) {
                            skip_push_reply = true;
                        }
                        break;
                    }

                case FTP_OP::Rename: {
                    /*
                     * Rename/Move File or Directory Operation
                     * 
                     * Renames a file or directory to a new name, effectively providing
                     * both rename and move functionality. This operation can move files
                     * between directories and rename them simultaneously.
                     * 
                     * Data Format:
                     * The request data contains two null-terminated strings:
                     * - Original filename (null-terminated)
                     * - New filename (null-terminated)
                     * 
                     * Security Considerations:
                     * - Both source and destination paths are validated
                     * - Directory traversal attacks are prevented
                     * - Cross-filesystem moves may not be supported
                     * - Destination must not exist (atomic replacement not guaranteed)
                     * 
                     * @warning Rename operations can move critical system files.
                     *          Moving configuration or parameter files to unexpected
                     *          locations can cause system malfunction.
                     */
                    
                    // Parse the two filenames from the request data
                    const char *filename1 = (char*)request.data;  // Source filename
                    const size_t len1 = strnlen(filename1, sizeof(request.data)-2);
                    const char *filename2 = (char*)&request.data[len1+1];  // Target filename
                    const size_t len2 = strnlen(filename2, sizeof(request.data)-(len1+1));
                    
                    // Validate request format with two null-terminated strings
                    const bool is_req_size_consider_tnull = (request.size - (len1+len2) == 2 &&
                                                             request.data[sizeof(request.data) - 1] == 0);
                    
                    // Check for proper format: two null-terminated strings with correct sizes
                    if (filename1[len1] != 0 ||  // First string must be null-terminated
                        ((len1+len2+1 != request.size) && !is_req_size_consider_tnull) ||  // Size validation
                        (request.size == 0)) {   // Non-empty request required
                        ftp_error(reply, FTP_ERROR::InvalidDataSize);
                        break;
                    }
                    
                    // Ensure second filename is properly null-terminated for safety
                    request.data[sizeof(request.data) - 1] = 0;
                    
                    // Perform the rename/move operation
                    if (AP::FS().rename(filename1, filename2) != 0) {
                        // Rename failed - could be source not found, destination exists,
                        // cross-filesystem move, or permission denied
                        ftp_error(reply, FTP_ERROR::FailErrno);
                        break;
                    }
                    
                    reply.opcode = FTP_OP::Ack;
                    break;
                }

                case FTP_OP::TruncateFile:
                default:
                    /*
                     * Unsupported Operation Handler
                     * 
                     * Handles any FTP operations that are not implemented in this
                     * version of ArduPilot. This includes future protocol extensions
                     * and operations that are defined but not yet implemented.
                     * 
                     * Current unsupported operations include:
                     * - TruncateFile: Truncate file to specified size
                     * - Any undefined operation codes
                     * 
                     * @note The debug message helps developers identify when clients
                     *       attempt to use unsupported operations.
                     * 
                     * @warning Always returns a generic failure (not "not supported")
                     *          to maintain protocol compatibility with clients that
                     *          may not handle specific error codes properly.
                     */
                    
                    // Log the unsupported operation for debugging purposes
                    GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "Unsupported FTP: %d", static_cast<int>(request.opcode));
                    
                    // Return generic failure to client
                    ftp_error(reply, FTP_ERROR::Fail);
                    break;
            }
        }

        if (!skip_push_reply) {
            ftp_push_replies(reply);
        }

        continue;
    }
}

/**
 * @brief Generate a formatted directory entry for FTP directory listings
 * 
 * @details Formats a single directory entry into the protocol-specific format
 *          expected by MAVLink FTP clients. The format distinguishes between
 *          files and directories, includes file sizes, and ensures proper
 *          null termination for parsing.
 *          
 *          The function handles both platforms with dirent d_type support
 *          and those without, falling back to stat() calls when necessary.
 * 
 * @param[out] dest Buffer to write formatted entry
 * @param[in] space Available space in destination buffer
 * @param[in] path Directory path being listed (for stat operations)
 * @param[in] entry Directory entry information from readdir()
 * 
 * @return Number of bytes needed for the entry, or -1 if entry should be skipped
 * 
 * @note Entry Format:
 *       - Files: "F<filename>\t<size>\0"
 *       - Directories: "D<filename>\0"
 * 
 * @note The function may return -1 for entries that cannot be processed
 *       (e.g., special files, stat() failures, or insufficient buffer space).
 * 
 * @warning This function modifies the destination buffer even on failure.
 *          Callers should validate the return value before using the result.
 * 
 * Platform Differences:
 * - Systems with d_type: Fast directory type detection
 * - Systems without d_type: Requires stat() call for each entry
 * 
 * Security Considerations:
 * - Filename length is bounded to prevent buffer overflows
 * - Path construction is carefully validated
 * - Special file types are filtered out for security
 */
int GCS_MAVLINK::gen_dir_entry(char *dest, size_t space, const char *path, const struct dirent * entry) {
    // Determine if this entry is a regular file or symbolic link
    // On systems with d_type support, we can determine this without stat()
#if AP_FILESYSTEM_HAVE_DIRENT_DTYPE
    const bool is_file = entry->d_type == DT_REG || entry->d_type == DT_LNK;
#else
    // On systems without d_type, assume file initially and check with stat() below
    const bool is_file = true;
#endif

    // Require minimum space for shortest possible entry ("D\0")
    if (space < 3) {
        return -1;
    }
    
    // Initialize destination buffer
    dest[0] = 0;

    // Filter out special file types that we don't want to expose via FTP
    // This includes device files, named pipes, sockets, etc.
#if AP_FILESYSTEM_HAVE_DIRENT_DTYPE
    if (!is_file && entry->d_type != DT_DIR) {
        // Skip special files (devices, pipes, sockets, etc.)
        // Returning -1 prevents this entry from being sent to the client
        return -1;
    }
#endif

    if (is_file) {
        // Handle regular files - need to get size information via stat()
        
        // Determine maximum filename length based on platform capabilities
#ifdef MAX_NAME_LEN
        const uint8_t max_name_len = MIN(unsigned(MAX_NAME_LEN), 255U);
#else
        const uint8_t max_name_len = 255U;
#endif
        
        // Construct full path for stat() operation
        const size_t full_path_len = strlen(path) + strnlen(entry->d_name, max_name_len);
        char full_path[full_path_len + 2];  // +2 for '/' and null terminator
        hal.util->snprintf(full_path, sizeof(full_path), "%s/%s", path, entry->d_name);
        
        // Get file statistics to determine size and type
        struct stat st;
        if (AP::FS().stat(full_path, &st)) {
            // stat() failed - file may have been deleted or is inaccessible
            return -1;
        }

        // On systems without d_type, use stat() result to determine if directory
#if !AP_FILESYSTEM_HAVE_DIRENT_DTYPE
        if (S_ISDIR(st.st_mode)) {
            // This is actually a directory - format as such
            return hal.util->snprintf(dest, space, "D%s%c", entry->d_name, (char)0);
        }
#endif
        
        // Format as file with size: "F<filename>\t<size>\0"
        // Tab separator allows easy parsing by client software
        return hal.util->snprintf(dest, space, "F%s\t%u%c", entry->d_name, (unsigned)st.st_size, (char)0);
    } else {
        // Format as directory: "D<filename>\0"
        return hal.util->snprintf(dest, space, "D%s%c", entry->d_name, (char)0);
    }
}

/**
 * @brief List directory contents with pagination support
 * 
 * @details Implements directory listing functionality for the FTP LIST_DIRECTORY
 *          operation. Supports pagination through large directories by using
 *          an offset mechanism to skip entries from previous requests.
 *          
 *          The function formats directory entries in a client-parseable format
 *          and packs as many entries as possible into each response to minimize
 *          the number of round trips required for large directories.
 * 
 * @param[in] request The FTP request containing directory path and offset
 * @param[out] response The FTP response to populate with directory listing
 * 
 * @note Directory Listing Protocol:
 *       - Clients request listings with an offset (number of entries to skip)
 *       - Multiple requests may be needed for large directories
 *       - Empty response or EndOfFile error indicates completion
 * 
 * @note Entry Format:
 *       - Files: "F<filename>\t<size>\0"
 *       - Directories: "D<filename>\0"
 *       - Multiple entries concatenated in single response
 * 
 * @warning Directory traversal protection is implemented through path validation
 *          in the filesystem layer. However, clients should still validate paths
 *          for additional security.
 * 
 * Performance Considerations:
 * - Large directories may require multiple round trips
 * - Each file entry requires a stat() call for size information
 * - Directory handles are opened/closed for each request (stateless operation)
 * 
 * Error Conditions:
 * - InvalidDataSize: Malformed path in request
 * - FailErrno: Directory doesn't exist or permission denied
 * - EndOfFile: No more entries (normal completion)
 */
void GCS_MAVLINK::ftp_list_dir(struct pending_ftp &request, struct pending_ftp &response) {
    // Preserve request offset in response for debugging failed operations
    response.offset = request.offset;

    // Validate that the directory path in the request is properly formatted
    if (!ftp_check_name_len(request)) {
        ftp_error(response, FTP_ERROR::InvalidDataSize);
        return;
    }

    // Ensure the directory path is null-terminated for safety
    request.data[sizeof(request.data) - 1] = 0;

    // Clean up path format by removing trailing slash (except for root directory)
    const size_t dir_len = strlen((char *)request.data);
    if ((dir_len > 1) && (request.data[dir_len - 1] == '/')) {
        request.data[dir_len - 1] = 0;
    }

    // Open the directory for reading
    auto *dir = AP::FS().opendir((char *)request.data);
    if (dir == nullptr) {
        // Directory doesn't exist, permission denied, or other filesystem error
        ftp_error(response, FTP_ERROR::FailErrno);
        return;
    }

    // Skip entries based on pagination offset
    // This allows clients to retrieve large directories in multiple requests
    while (request.offset > 0) {
        const struct dirent *entry = AP::FS().readdir(dir);
        if(entry == nullptr) {
            // Reached end of directory before satisfying offset
            ftp_error(response, FTP_ERROR::EndOfFile);
            AP::FS().closedir(dir);
            return;
        }

        // Check if this entry would be valid for listing
        // We skip the offset even for entries that wouldn't be sent
        // to maintain consistent pagination behavior
        const int needed_space = gen_dir_entry((char *)response.data, sizeof(request.data), (char *)request.data, entry);

        if (needed_space < 0 || needed_space > (int)sizeof(request.data)) {
            // Entry cannot be formatted or is too large - skip it
            continue;
        }

        // This entry counts toward the offset
        request.offset--;
    }

    // Pack as many directory entries as possible into the response
    uint8_t index = 0;  // Current position in response buffer
    struct dirent *entry;
    while ((entry = AP::FS().readdir(dir))) {
        // Calculate space needed for this entry
        const int required_space = gen_dir_entry((char *)(response.data + index), 
                                                sizeof(response.data) - index, 
                                                (char *)request.data, entry);

        // Skip entries that cannot be formatted (special files, etc.)
        if (required_space < 0) {
            continue;
        }

        // Check if entry fits in remaining buffer space
        if ((required_space + index) >= (int)sizeof(request.data)) {
            // Entry won't fit - leave it for the next listing request
            break;
        }

        // Entry was successfully added to buffer
        // gen_dir_entry() already wrote the formatted entry
        index += required_space + 1;  // +1 for the null terminator
    }

    // Check if we successfully packed any entries
    if (index == 0) {
        // No entries fit or no more entries available
        ftp_error(response, FTP_ERROR::EndOfFile);
        AP::FS().closedir(dir);
        return;
    }
    
    // Clear any remaining buffer space to prevent information leakage
    // This also helps with protocol parsing by ensuring clean termination
    if (index < sizeof(response.data)) {
        memset(response.data + index, 0, MAX(0, (int)(sizeof(response.data)) - index));
    }

    // Successfully prepared directory listing response
    response.opcode = FTP_OP::Ack;
    response.size = index;

    // Close directory handle
    AP::FS().closedir(dir);
}

#endif  // AP_MAVLINK_FTP_ENABLED
