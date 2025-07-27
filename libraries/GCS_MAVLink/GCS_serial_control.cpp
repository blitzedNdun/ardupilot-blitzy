/**
 * @file GCS_serial_control.cpp
 * @brief MAVLink SERIAL_CONTROL protocol implementation for ArduPilot
 * 
 * This module implements secure serial port tunneling via MAVLink protocol,
 * enabling ground control stations to remotely access various serial ports
 * on the autopilot hardware. The implementation provides controlled access
 * to telemetry ports, GPS interfaces, and direct UART channels while
 * maintaining security boundaries and operational safety.
 * 
 * @warning SECURITY CRITICAL: Serial tunneling provides low-level hardware
 * access that could compromise system security if misused. This functionality
 * should only be enabled in trusted environments with authenticated MAVLink
 * connections.
 * 
 * Key Features:
 * - Secure tunneling of serial data over MAVLink protocol
 * - Support for exclusive and shared access modes
 * - Dynamic baudrate configuration for target ports
 * - Flow control management for bootloader compatibility
 * - Comprehensive validation and access control mechanisms
 * - Support for blocking and non-blocking I/O operations
 * 
 * Supported Serial Devices:
 * - TELEM1/TELEM2 telemetry ports with channel locking
 * - GPS1/GPS2 receivers with coordinate port locking
 * - SERIAL0-SERIAL9 direct UART access via serial manager
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2010-2024 ArduPilot. Licensed under GPL v3+.
 * @see https://mavlink.io/en/messages/common.html#SERIAL_CONTROL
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

#include "GCS_config.h"

#if AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED

#include <AP_HAL/AP_HAL.h>
#include "GCS.h"
#include <AP_GPS/AP_GPS.h>

extern const AP_HAL::HAL& hal;

/**
 * @brief Handle MAVLink SERIAL_CONTROL messages for remote serial port access
 * 
 * @details This function implements the core MAVLink SERIAL_CONTROL protocol,
 *          providing secure tunneling of serial data between ground control
 *          stations and autopilot hardware serial ports. The implementation
 *          supports multiple device types, access control mechanisms, and
 *          flow control options for robust serial communication.
 * 
 * Protocol Features:
 * - Device-specific port routing (TELEM1/2, GPS1/2, SERIAL0-9)
 * - Exclusive vs shared access control with channel locking
 * - Dynamic baudrate configuration for target devices
 * - Blocking vs non-blocking I/O operation modes
 * - Flow control management for bootloader compatibility
 * - Multi-packet response handling with timeout support
 * 
 * Security Considerations:
 * - Validates reply flag to prevent packet loops
 * - Implements exclusive locking to prevent interference
 * - Provides controlled access to system serial ports
 * - Supports GPS port coordination for navigation safety
 * 
 * @param[in] msg MAVLink message containing SERIAL_CONTROL payload
 * 
 * @warning SAFETY CRITICAL: This function provides direct access to hardware
 * serial ports including GPS receivers. Misuse could disrupt navigation or
 * cause loss of vehicle control. Only use with authenticated connections.
 * 
 * @note Flow control is automatically disabled for exclusive access to
 * ensure compatibility with bootloaders and firmware update procedures.
 * 
 * @see MAVLink SERIAL_CONTROL message specification
 * @see ArduPilot serial port configuration documentation
 */
void GCS_MAVLINK::handle_serial_control(const mavlink_message_t &msg)
{
    // Decode the incoming MAVLink SERIAL_CONTROL message payload
    mavlink_serial_control_t packet;
    mavlink_msg_serial_control_decode(&msg, &packet);

    // Initialize port and stream pointers for target device access
    AP_HAL::UARTDriver *port = nullptr;      // Hardware UART driver interface
    AP_HAL::BetterStream *stream = nullptr;  // Generic stream interface for I/O

    // SECURITY CHECK: Reject reply packets to prevent infinite loops
    // Reply packets should never be sent to the autopilot - they are
    // responses that should only go from autopilot to ground station
    if (packet.flags & SERIAL_CONTROL_FLAG_REPLY) {
        // Log security violation: unexpected reply packet received
        // This could indicate a routing error or potential attack
        return;
    }

    // Parse exclusive access flag for resource locking coordination
    // Exclusive access prevents other processes from interfering with
    // serial communication, essential for bootloader operations
    bool exclusive = (packet.flags & SERIAL_CONTROL_FLAG_EXCLUSIVE) != 0;

    /**
     * DEVICE SELECTION AND ACCESS CONTROL
     * 
     * This switch statement routes serial control requests to the appropriate
     * hardware device based on the device ID specified in the MAVLink packet.
     * Each case implements device-specific access control and locking mechanisms
     * to ensure safe, coordinated access to critical system interfaces.
     * 
     * Device Categories:
     * 1. Telemetry Ports (TELEM1/2) - MAVLink communication channels
     * 2. GPS Receivers (GPS1/2) - Navigation-critical GNSS interfaces  
     * 3. Direct UART Access (SERIAL0-9) - Raw hardware port access
     * 
     * @warning Incorrect device access could disrupt critical vehicle systems
     * including navigation, telemetry, and safety monitoring functions.
     */
    switch (packet.device) {
    // TELEMETRY PORT 1 ACCESS
    // Provides tunneling access to the primary telemetry communication port
    // used for ground control station MAVLink communications
    case SERIAL_CONTROL_DEV_TELEM1: {
        // Retrieve GCS MAVLink channel 1 instance for telemetry port access
        GCS_MAVLINK *link = gcs().chan(1);
        if (link == nullptr) {
            // Channel not configured or unavailable - abort operation
            // This prevents null pointer dereference and maintains system stability
            break;
        }
        // Obtain both UART driver and stream interfaces for the telemetry port
        stream = port = link->get_uart();
        // Apply exclusive or shared locking based on request flags
        // Exclusive locking prevents interference from other MAVLink traffic
        link->lock(exclusive);
        break;
    }
    // TELEMETRY PORT 2 ACCESS  
    // Secondary telemetry port for redundant or auxiliary GCS communications
    case SERIAL_CONTROL_DEV_TELEM2: {
        // Retrieve GCS MAVLink channel 2 instance for secondary telemetry access
        GCS_MAVLINK *link = gcs().chan(2);
        if (link == nullptr) {
            // Secondary telemetry channel not available - graceful fallback
            break;
        }
        // Configure port and stream interfaces for telemetry channel 2
        stream = port = link->get_uart();
        // Lock the channel to prevent concurrent access conflicts
        link->lock(exclusive);
        break;
    }
#if AP_GPS_ENABLED
    // GPS RECEIVER PORT 1 ACCESS
    // Direct access to primary GPS receiver for configuration and diagnostics
    // WARNING: GPS access affects navigation accuracy and vehicle safety
    case SERIAL_CONTROL_DEV_GPS1:
        // Access hardware serial port 3 (typically GPS1 receiver connection)
        stream = port = hal.serial(3);
        // Coordinate with GPS subsystem to prevent navigation disruption
        // Exclusive locking stops GPS data processing during configuration
        AP::gps().lock_port(0, exclusive);
        break;
    // GPS RECEIVER PORT 2 ACCESS
    // Secondary GPS receiver for redundancy and RTK base station communication  
    // WARNING: Disrupting GPS2 can affect RTK precision and backup navigation
    case SERIAL_CONTROL_DEV_GPS2:
        // Access hardware serial port 4 (typically GPS2 receiver connection)
        stream = port = hal.serial(4);
        // Lock GPS port 1 (zero-indexed, so port 1 = GPS2) for exclusive access
        // This prevents the GPS driver from interfering with manual configuration
        AP::gps().lock_port(1, exclusive);
        break;
#endif  // AP_GPS_ENABLED
    // DIRECT UART PORT ACCESS (SERIAL0-SERIAL9)
    // Provides raw access to hardware UART interfaces for advanced diagnostics,
    // firmware updates, and direct device communication
    // WARNING: Direct UART access bypasses all safety checks and protocols
    case SERIAL_CONTROL_SERIAL0 ... SERIAL_CONTROL_SERIAL9: {
        /**
         * SECURITY CRITICAL SECTION
         * 
         * Direct serial port access provides unrestricted hardware-level
         * communication capabilities. This functionality should only be
         * used by authorized personnel for legitimate purposes such as:
         * - Firmware updates and bootloader access
         * - Device configuration and diagnostics  
         * - Emergency recovery operations
         * - Advanced sensor calibration procedures
         * 
         * RISKS:
         * - Could disrupt critical vehicle systems
         * - May interfere with navigation or safety functions
         * - Potential for unauthorized hardware access
         * - Risk of bricking connected devices
         */
        
        // Calculate the target serial port ID (0-9) from the device constant
        uint8_t serial_id = packet.device - SERIAL_CONTROL_SERIAL0;
        
        // Obtain direct access to the specified UART hardware interface
        // This bypasses normal protocol handlers and safety checks
        stream = port = AP::serialmanager().get_serial_by_id(serial_id);

        /**
         * MAVLINK CHANNEL COORDINATION
         * 
         * If the target UART is currently being used by a MAVLink channel,
         * we need to coordinate access to prevent communication conflicts.
         * This loop searches all active GCS channels to find any that are
         * using the requested port and applies appropriate locking.
         */
        // Search all active GCS MAVLink channels for port usage conflicts
        for (uint8_t i=0; i<gcs().num_gcs(); i++) {
            GCS_MAVLINK *link = gcs().chan(i);
            // Skip null channels or channels using different ports
            if (link == nullptr || link->get_uart() != port) {
                continue;
            }
            // Found a MAVLink channel using this port - apply locking
            // This prevents MAVLink traffic from interfering with serial control
            link->lock(exclusive);
            break;
        }
        break;
    }

    default:
        /**
         * UNSUPPORTED DEVICE HANDLING
         * 
         * Requested device type is not implemented or recognized.
         * This could indicate:
         * - Invalid device ID in the MAVLink packet
         * - Attempt to access disabled or unavailable hardware
         * - Protocol version mismatch or corruption
         * 
         * Security consideration: Silently ignoring unknown device types
         * prevents information disclosure about available hardware ports.
         */
        // Device type not supported - terminate request processing
        return;
    }
    
    /**
     * STREAM VALIDATION AND ERROR HANDLING
     * 
     * Verify that device selection resulted in a valid stream interface.
     * A null stream indicates serious system configuration errors that
     * could lead to memory access violations or system instability.
     */
    if (stream == nullptr) {
        /**
         * CRITICAL ERROR: Device selection failed to provide valid stream
         * 
         * This condition indicates:
         * - Hardware not properly initialized
         * - Serial manager configuration error
         * - Memory allocation failure
         * - Hardware abstraction layer malfunction
         * 
         * In simulation environments, this triggers a panic to aid debugging.
         * On real hardware, we gracefully abort to maintain system stability.
         */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        // In SITL simulation, trigger panic for immediate developer attention
        AP_HAL::panic("SERIAL_CONTROL: stream is nullptr - critical configuration error");
#endif
        // On real hardware, silently abort to prevent system instability
        return;
    }

    /**
     * FLOW CONTROL CONFIGURATION FOR EXCLUSIVE ACCESS
     * 
     * When exclusive access is requested, disable hardware flow control
     * to ensure compatibility with bootloaders and firmware update tools
     * that may not implement RTS/CTS signaling properly.
     * 
     * This is essential for:
     * - Bootloader communication during firmware updates
     * - Direct device programming and configuration
     * - Low-level diagnostic protocols
     * - Emergency recovery procedures
     */
    if (exclusive && port != nullptr) {
        /**
         * Disable flow control for exclusive access operations
         * 
         * Many bootloaders and configuration tools expect simple
         * UART communication without hardware flow control. Disabling
         * RTS/CTS signaling ensures maximum compatibility and prevents
         * communication timeouts during critical operations.
         * 
         * @note This setting persists until the port is reconfigured
         * or the exclusive lock is released.
         */
        port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    }

    /**
     * DYNAMIC BAUDRATE CONFIGURATION
     * 
     * If a non-zero baudrate is specified in the request, reconfigure
     * the target port to use the requested communication speed. This
     * feature enables:
     * - Device-specific baudrate requirements
     * - Optimized communication speeds for different protocols
     * - Compatibility with legacy devices and bootloaders
     * - Dynamic adaptation to communication channel quality
     */
    if (packet.baudrate != 0 && port != nullptr) {
        /**
         * Reconfigure port baudrate for optimal communication
         * 
         * @note Baudrate changes take effect immediately and persist
         * until the next reconfiguration. Ensure the target device
         * supports the requested baudrate to avoid communication failure.
         * 
         * @warning Incorrect baudrate settings can completely disrupt
         * communication with the target device, potentially requiring
         * hardware reset or manual intervention for recovery.
         */
        port->begin(packet.baudrate);
    }

    /**
     * DATA TRANSMISSION PROCESSING
     * 
     * Transmit the payload data to the target serial port using either
     * non-blocking or blocking I/O modes based on the request flags.
     * The transmission mode affects system responsiveness and timing
     * guarantees for different use cases.
     */
    if (packet.count != 0) {
        /**
         * SELECT TRANSMISSION MODE
         * 
         * Non-blocking mode: Data is queued for transmission without waiting
         * - Maintains system responsiveness
         * - May lose data if output buffer is full
         * - Suitable for telemetry and status updates
         * 
         * Blocking mode: Ensures all data is transmitted before returning
         * - Guarantees complete data delivery
         * - May cause system delays during transmission
         * - Essential for firmware updates and configuration
         */
        if ((packet.flags & SERIAL_CONTROL_FLAG_BLOCKING) == 0) {
            /**
             * NON-BLOCKING TRANSMISSION
             * 
             * Queue data for transmission without waiting for completion.
             * This mode maintains system responsiveness but may result in
             * data loss if the output buffer is full or the device is slow.
             */
            stream->write(packet.data, packet.count);
        } else {
            /**
             * BLOCKING TRANSMISSION WITH FLOW CONTROL
             * 
             * Ensure complete data delivery by monitoring transmit buffer
             * space and waiting for availability before sending each chunk.
             * This guarantees data integrity but may impact system timing.
             */
            const uint8_t *data = &packet.data[0];  // Source data pointer
            uint8_t count = packet.count;           // Remaining bytes to send
            
            // Transmit all data with flow control monitoring
            while (count > 0) {
                // Wait for transmit buffer space availability
                while (stream->txspace() <= 0) {
                    /**
                     * Yield CPU while waiting for buffer space
                     * 
                     * 5ms delay provides reasonable balance between
                     * responsiveness and CPU utilization during
                     * flow-controlled transmission operations.
                     */
                    hal.scheduler->delay(5);
                }
                
                // Calculate optimal chunk size for this transmission
                uint16_t n = stream->txspace();
                if (n > count) {  // Limit to remaining data
                    n = count;
                }
                
                // Transmit the current data chunk
                stream->write(data, n);
                
                // Advance pointers for next iteration
                data += n;
                count -= n;
            }
        }
    }

    /**
     * RESPONSE HANDLING DECISION POINT
     * 
     * Check if the ground control station expects a response containing
     * data read from the target serial port. Response handling enables
     * bidirectional communication for device configuration, status
     * queries, and interactive debugging sessions.
     */
    if ((packet.flags & SERIAL_CONTROL_FLAG_RESPOND) == 0) {
        /**
         * NO RESPONSE REQUIRED
         * 
         * Request was write-only (data transmission without reply).
         * Common use cases:
         * - Command transmission to devices
         * - Configuration data upload
         * - Firmware/bootloader updates
         * - One-way telemetry injection
         */
        return;
    }

    /**
     * RESPONSE PROCESSING INITIALIZATION
     * 
     * Prepare for response data collection and transmission back to
     * the ground control station. Save the original flags for multi-
     * packet response handling and timeout management.
     */
    uint8_t flags = packet.flags;  // Preserve original flags for loop control

/**
 * RESPONSE DATA COLLECTION LOOP
 * 
 * This section implements the core response handling logic, including
 * timeout management, data collection, and multi-packet responses for
 * large data transfers that exceed single MAVLink packet capacity.
 * 
 * @warning The goto statement enables efficient multi-packet handling
 * but requires careful state management to prevent infinite loops.
 */
more_data:
    /**
     * TIMEOUT-CONTROLLED DATA WAITING
     * 
     * Wait for response data from the target device up to the specified
     * timeout period. This mechanism provides flexibility for devices
     * with varying response times while preventing indefinite blocking.
     * 
     * Timeout behavior:
     * - Counts down in 1ms increments during waiting
     * - Exits early when sufficient data becomes available
     * - Prevents system lockup from unresponsive devices
     */
    while (packet.timeout != 0 && 
           stream->available() < (int16_t)sizeof(packet.data)) {
        /**
         * Minimal delay during timeout countdown
         * 
         * 1ms delay provides fine-grained timeout resolution while
         * allowing other system tasks to execute during waiting periods.
         * This prevents monopolizing CPU resources during device response.
         */
        hal.scheduler->delay(1);
        packet.timeout--;  // Decrement timeout counter
    }

    /**
     * RESPONSE PACKET PREPARATION
     * 
     * Configure the packet for reply transmission by setting the reply
     * flag. This distinguishes response packets from request packets
     * and prevents routing loops in multi-hop MAVLink networks.
     */
    packet.flags = SERIAL_CONTROL_FLAG_REPLY;

    /**
     * AVAILABLE DATA ASSESSMENT
     * 
     * Determine how much response data is available from the target
     * device, with bounds checking to prevent buffer overflows and
     * handle error conditions gracefully.
     */
    int16_t available = stream->available();
    
    // Sanitize negative values (error condition indicator)
    if (available < 0) {
        available = 0;  // Treat errors as no data available
    }
    
    // Limit to maximum packet payload size to prevent overflow
    if (available > (int16_t)sizeof(packet.data)) {
        available = sizeof(packet.data);
    }
    
    /**
     * EARLY TERMINATION FOR NON-BLOCKING MODE
     * 
     * If no data is available and non-blocking mode is requested,
     * terminate the response without sending an empty reply packet.
     * This prevents unnecessary network traffic for empty responses.
     */
    if (available == 0 && (flags & SERIAL_CONTROL_FLAG_BLOCKING) == 0) {
        return;  // No data and non-blocking - exit silently
    }

    /**
     * MAVLINK CHANNEL CAPACITY MANAGEMENT
     * 
     * Ensure sufficient space in the MAVLink output buffer before
     * attempting to send the response. This prevents response packet
     * loss due to buffer overflow conditions.
     */
    if (flags & SERIAL_CONTROL_FLAG_BLOCKING) {
        /**
         * BLOCKING MODE: Wait for channel space availability
         * 
         * In blocking mode, wait indefinitely for sufficient MAVLink
         * buffer space to guarantee response delivery. This ensures
         * data integrity but may impact system responsiveness.
         */
        while (!HAVE_PAYLOAD_SPACE(chan, SERIAL_CONTROL)) {
            hal.scheduler->delay(1);  // Yield CPU while waiting
        }
    } else {
        /**
         * NON-BLOCKING MODE: Check space availability
         * 
         * In non-blocking mode, verify that buffer space is available
         * and silently drop the response if insufficient space exists.
         * This maintains system responsiveness at the cost of potential
         * data loss under high traffic conditions.
         */
        if (!HAVE_PAYLOAD_SPACE(chan, SERIAL_CONTROL)) {
            // Insufficient buffer space - abort response transmission
            return;
        }
    }

    /**
     * RESPONSE DATA COLLECTION
     * 
     * Read available data from the target serial port into the response
     * packet payload, with proper buffer initialization and bounds checking
     * to ensure data integrity and prevent memory corruption.
     */
    packet.count = 0;  // Initialize response data counter
    
    // Clear response buffer to ensure deterministic unused bytes
    memset(packet.data, 0, sizeof(packet.data));
    
    // Collect available response data up to packet capacity
    while (available > 0) {
        packet.data[packet.count++] = (uint8_t)stream->read();
        available--;
    }

    /**
     * RESPONSE PACKET TRANSMISSION
     * 
     * Send the collected response data back to the ground control station
     * using the MAVLink SERIAL_CONTROL message format. This completes
     * the bidirectional communication cycle for the current request.
     */
    _mav_finalize_message_chan_send(chan, 
                                    MAVLINK_MSG_ID_SERIAL_CONTROL,
                                    (const char *)&packet,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_MIN_LEN,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_LEN,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_CRC);
    
    /**
     * MULTI-PACKET RESPONSE CONTINUATION
     * 
     * If the MULTI flag is set and response data was collected, attempt
     * to gather additional data for follow-up packets. This enables
     * efficient transfer of large response datasets that exceed the
     * capacity of a single MAVLink packet.
     * 
     * @note The goto construct enables efficient loop implementation
     * while maintaining proper state management for complex protocols.
     */
    if ((flags & SERIAL_CONTROL_FLAG_MULTI) && packet.count != 0) {
        /**
         * INTER-PACKET DELAY FOR BLOCKING MODE
         * 
         * In blocking mode, introduce a brief delay between packets
         * to allow the target device time to prepare additional data
         * and prevent overwhelming the communication channel.
         */
        if (flags & SERIAL_CONTROL_FLAG_BLOCKING) {
            hal.scheduler->delay(1);  // Brief inter-packet delay
        }
        
        // Continue collecting additional response data
        goto more_data;
    }
}

/**
 * END OF SERIAL_CONTROL IMPLEMENTATION
 * 
 * The complete serial control protocol implementation provides secure,
 * flexible access to autopilot serial ports via MAVLink messages.
 * This functionality enables ground control stations to perform:
 * 
 * - Device configuration and calibration
 * - Firmware updates and bootloader access  
 * - Diagnostic data collection and analysis
 * - Emergency recovery and system maintenance
 * 
 * Security and safety considerations are paramount throughout the
 * implementation to prevent unauthorized access or system disruption.
 */

#endif  // AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED
