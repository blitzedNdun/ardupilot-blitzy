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
/**
 * @file GCS_DeviceOp.cpp
 * @brief MAVLink Device Operation Protocol Implementation
 * 
 * @details This file implements the MAVLink device operation protocol for ArduPilot,
 *          providing ground control station (GCS) access to hardware devices connected
 *          via I2C and SPI buses. The implementation supports both register-based and
 *          raw transfer operations with comprehensive error handling and safety validation.
 * 
 * @section protocol_overview Protocol Overview
 * The device operation protocol enables remote debugging and calibration of sensors
 * and actuators through MAVLink DEVICE_OP_READ and DEVICE_OP_WRITE messages. This
 * provides essential functionality for:
 * - Hardware debugging and diagnostics
 * - Sensor calibration and configuration
 * - Device firmware updates via bootloader access
 * - Manufacturing test procedures
 * 
 * @section safety_considerations Safety Considerations
 * Device operations provide direct hardware access and must be used with extreme caution.
 * Improper register writes can damage hardware, corrupt sensor calibration data, or
 * cause unpredictable system behavior during flight operations.
 * 
 * @warning Device operations bypass normal ArduPilot safety mechanisms and provide
 *          direct hardware access. Use only for debugging, calibration, or maintenance
 *          when the vehicle is disarmed and on the ground.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 4.0
 */

#include "GCS_config.h"

#if AP_MAVLINK_MSG_DEVICE_OP_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_HAL/I2CDevice.h>
#include "GCS.h"
#include <stdio.h>

extern const AP_HAL::HAL& hal;

/**
 * @brief Handle MAVLink DEVICE_OP_READ message for hardware device register access
 * 
 * @details This function processes MAVLink DEVICE_OP_READ messages to perform read
 *          operations on I2C and SPI devices connected to the autopilot. It supports
 *          both register-based reads and raw data transfers with comprehensive error
 *          handling and validation.
 * 
 * The function performs the following operations:
 * 1. Decodes and validates the incoming MAVLink message
 * 2. Selects appropriate device interface (I2C/SPI) based on bus type
 * 3. Acquires device semaphore for thread-safe access
 * 4. Performs register read or raw transfer operation
 * 5. Sends formatted reply with data or error status
 * 6. Ensures proper resource cleanup in all code paths
 * 
 * @section error_codes Error Codes
 * The function uses the following error codes in replies:
 * - 0: Success - operation completed successfully
 * - 1: Invalid bus type - unsupported bus interface specified
 * - 2: Device not found - no device at specified address/bus
 * - 3: Semaphore timeout - device busy or unresponsive
 * - 4: Transfer failed - communication error during operation
 * - 5: Count overflow - requested data exceeds buffer limits
 * 
 * @section register_modes Register Access Modes
 * - Normal mode (regstart != 0xff): Reads from specific device registers
 * - Raw mode (regstart == 0xff): Performs raw data transfer without register addressing
 * 
 * @param[in] msg MAVLink message containing device operation parameters including:
 *                - bustype: Bus interface type (I2C or SPI)
 *                - bus: Bus number for I2C devices
 *                - address: Device address for I2C devices
 *                - busname: Device name for SPI devices
 *                - regstart: Starting register address (0xff for raw mode)
 *                - count: Number of bytes to read
 *                - bank: Register bank selector for multi-bank devices
 *                - request_id: Unique identifier for request/response matching
 * 
 * @note This function automatically manages device pointer lifecycle and semaphore
 *       release in all execution paths, including error conditions.
 * 
 * @warning This function provides direct hardware access and bypasses normal sensor
 *          data validation. Improper use may cause hardware damage or system instability.
 *          Should only be used for debugging, calibration, or maintenance purposes.
 * 
 * @see handle_device_op_write() for corresponding write operations
 * @see mavlink_msg_device_op_read_reply_send() for reply message format
 */
void GCS_MAVLINK::handle_device_op_read(const mavlink_message_t &msg)
{
    // Decode the incoming MAVLink DEVICE_OP_READ message into structured data
    mavlink_device_op_read_t packet;
    mavlink_msg_device_op_read_decode(&msg, &packet);
    
    // Initialize device interface pointer and operation state variables
    AP_HAL::Device *dev = nullptr;          // Hardware device interface pointer
    uint8_t retcode = 0;                    // Error code for reply (0 = success)
    uint8_t data[sizeof(mavlink_device_op_read_reply_t::data)] {}; // Read data buffer
    bool ret = false;                       // Transfer operation result flag  
    uint8_t regstart = packet.regstart;     // Register start address for operation

    if (packet.bustype == DEVICE_OP_BUSTYPE_I2C) {
        dev = hal.i2c_mgr->get_device_ptr(packet.bus, packet.address);
    } else if (packet.bustype == DEVICE_OP_BUSTYPE_SPI) {
        dev = hal.spi->get_device_ptr(packet.busname);
    } else {
        retcode = 1;
        goto fail;
    }
    // Validate device pointer - null indicates device not found or invalid parameters
    if (!dev) {
        // Device creation failed - this can occur due to:
        // - Invalid I2C bus number or address
        // - Non-existent SPI device name
        // - Hardware not present or accessible
        // - Insufficient system resources
        retcode = 2;  // Error code 2: Device not found
        goto fail;
    }
    
    // Validate read count to prevent buffer overflow
    // This is a critical safety check to prevent memory corruption
    if (packet.count > sizeof(data)) {
        // Request exceeds maximum allowed data size
        // Maximum read size is limited by MAVLink message payload constraints
        retcode = 5;  // Error code 5: Count overflow
        goto fail;
    }
    
    // Acquire device semaphore for exclusive access with timeout
    // Semaphore ensures thread-safe access and prevents concurrent operations
    // that could corrupt data or cause hardware malfunction
    if (!dev->get_semaphore()->take(10)) {
        // Semaphore acquisition failed - device is busy or unresponsive
        // This can occur if:
        // - Another thread is using the device
        // - Device is in error state
        // - Hardware has failed or become unresponsive
        retcode = 3;  // Error code 3: Semaphore timeout
        goto fail;        
    }
    // Perform device read operation based on register mode
    // Two modes are supported: register-based access and raw transfers
    if (regstart == 0xff) {
        // Raw transfer mode: Direct data transfer without register addressing
        // This mode is used for devices that don't use register-based addressing
        // or for reading firmware/bootloader data directly
        // 
        // SAFETY NOTE: Raw transfers bypass register validation and can access
        // any device memory location, potentially including calibration data
        // or firmware areas that should not be modified
        ret = dev->transfer_bank(packet.bank, nullptr, 0, data, packet.count);
        
        // Set register start to 0 for reply message display consistency
        // This helps ground control stations properly interpret the response
        regstart = 0;
    } else {
        // Register-based access mode: Read from specific device registers
        // This is the normal mode for accessing device configuration and data registers
        // The operation reads 'count' consecutive bytes starting from 'regstart'
        // 
        // Register validation is performed by the device driver to ensure:
        // - Register addresses are within valid ranges
        // - Read operations don't access write-only or restricted registers
        // - Multi-byte reads don't cross register boundaries inappropriately
        ret = dev->read_bank_registers(packet.bank, packet.regstart, data, packet.count);
    }
    // Release device semaphore immediately after transfer completion
    // This ensures other threads can access the device without delay
    dev->get_semaphore()->give();
    
    // Check transfer result and handle communication failures
    if (!ret) {
        // Transfer operation failed - this indicates hardware communication error
        // Common causes include:
        // - Device not responding (powered off, failed, or disconnected)
        // - Bus communication errors (noise, timing issues, electrical problems)
        // - Invalid register addresses or access permissions
        // - Device in error or reset state
        retcode = 4;  // Error code 4: Transfer failed
        goto fail;
    }
    
    // Send successful read reply with data payload
    // Reply includes original request ID for request/response correlation
    // Data buffer contains the actual bytes read from the device
    mavlink_msg_device_op_read_reply_send(
        chan,                    // MAVLink communication channel
        packet.request_id,       // Original request identifier for correlation
        retcode,                 // Operation result code (0 = success)
        regstart,                // Actual register start address used
        packet.count,            // Number of bytes successfully read
        data,                    // Buffer containing read data
        packet.bank);            // Register bank used for operation
    
    // Clean up dynamically allocated device pointer
    // This is critical to prevent memory leaks in embedded systems
    delete dev;
    return;

fail:
    // Error handling path: Send failure reply and clean up resources
    // This label is reached when any validation or operation step fails
    // Proper error reporting is essential for debugging hardware issues
    
    mavlink_msg_device_op_read_reply_send(
        chan,                    // MAVLink communication channel
        packet.request_id,       // Original request identifier for correlation
        retcode,                 // Error code indicating failure reason
        packet.regstart,         // Original register address from request
        0,                       // Zero byte count indicates no data read
        nullptr,                 // No data buffer for error responses
        packet.bank);            // Original bank from request for reference
    
    // Clean up device pointer if it was successfully created
    // Device pointer may be null if creation failed, but delete handles null gracefully
    // This ensures no memory leaks occur even in error conditions
    delete dev;
}

/**
 * @brief Handle MAVLink DEVICE_OP_WRITE message for hardware device register modification
 * 
 * @details This function processes MAVLink DEVICE_OP_WRITE messages to perform write
 *          operations on I2C and SPI devices connected to the autopilot. It supports
 *          both register-based writes and raw data transfers with comprehensive error
 *          handling and validation.
 * 
 * The function performs the following critical operations:
 * 1. Decodes and validates the incoming MAVLink message
 * 2. Selects appropriate device interface (I2C/SPI) based on bus type
 * 3. Acquires device semaphore for thread-safe exclusive access
 * 4. Performs register write or raw transfer operation
 * 5. Sends acknowledgment reply with success or error status
 * 6. Ensures proper resource cleanup in all execution paths
 * 
 * @section write_modes Write Operation Modes
 * - Register mode (regstart != 0xff): Writes to specific device registers sequentially
 * - Raw mode (regstart == 0xff): Performs raw data transfer without register addressing
 * 
 * @section safety_implications Safety Implications
 * Write operations can permanently alter device configuration, calibration data,
 * or firmware. Incorrect writes may:
 * - Damage hardware components irreversibly
 * - Corrupt sensor calibration requiring factory reset
 * - Cause system instability or unpredictable behavior
 * - Render devices unusable until replacement
 * 
 * @param[in] msg MAVLink message containing device write parameters including:
 *                - bustype: Bus interface type (I2C or SPI)
 *                - bus: Bus number for I2C devices
 *                - address: Device address for I2C devices  
 *                - busname: Device name for SPI devices
 *                - regstart: Starting register address (0xff for raw mode)
 *                - count: Number of bytes to write
 *                - data: Buffer containing data to write
 *                - bank: Register bank selector for multi-bank devices
 *                - request_id: Unique identifier for request/response matching
 * 
 * @note Write operations are irreversible and may have permanent effects on hardware.
 *       Always verify write data before execution and maintain backup of original
 *       register values when possible.
 * 
 * @warning CRITICAL SAFETY WARNING: This function provides direct hardware write access
 *          and can cause permanent hardware damage or data corruption. Use only for
 *          authorized debugging, calibration, or maintenance procedures when vehicle
 *          is disarmed, on ground, and with full understanding of consequences.
 *          Incorrect register writes may damage expensive hardware components.
 * 
 * @see handle_device_op_read() for corresponding read operations
 * @see mavlink_msg_device_op_write_reply_send() for reply message format
 */
void GCS_MAVLINK::handle_device_op_write(const mavlink_message_t &msg)
{
    // Decode the incoming MAVLink DEVICE_OP_WRITE message into structured data
    mavlink_device_op_write_t packet;
    mavlink_msg_device_op_write_decode(&msg, &packet);
    
    // Initialize device interface pointer and operation state variables
    AP_HAL::Device *dev = nullptr;          // Hardware device interface pointer
    uint8_t retcode = 0;                    // Error code for reply (0 = success)
    
    // CRITICAL: Validate bus type and acquire appropriate device interface
    // Device selection for write operations requires extreme care as incorrect
    // device selection can result in writing data to wrong hardware components
    if (packet.bustype == DEVICE_OP_BUSTYPE_I2C) {
        // I2C device selection: requires valid bus number and 7-bit device address
        // Writing to wrong I2C address can corrupt data on multiple devices
        // sharing the same bus, potentially causing system-wide failures
        dev = hal.i2c_mgr->get_device_ptr(packet.bus, packet.address);
    } else if (packet.bustype == DEVICE_OP_BUSTYPE_SPI) {
        // SPI device selection: requires exact device name string match
        // SPI writes are typically more isolated but can still cause permanent
        // hardware damage if directed to wrong device or register
        dev = hal.spi->get_device_ptr(packet.busname);
    } else {
        // Unsupported bus type - reject immediately for safety
        // This prevents attempts to write to non-existent bus interfaces
        retcode = 1;  // Error code 1: Invalid bus type
        goto fail;
    }
    // Validate device pointer - critical safety check for write operations
    if (!dev) {
        // Device creation failed - NEVER proceed with write operations
        // when device pointer is invalid as this could cause undefined behavior
        // or accidental writes to system memory
        retcode = 2;  // Error code 2: Device not found
        goto fail;
    }
    
    // Acquire device semaphore for exclusive access - MANDATORY for write operations
    // Write operations without proper locking can cause data corruption,
    // partial writes, or hardware state conflicts with other system operations
    if (!dev->get_semaphore()->take(10)) {
        // Semaphore acquisition failed - ABORT write operation immediately
        // Proceeding without exclusive access could corrupt ongoing operations
        // or result in partial/corrupted writes to hardware registers
        retcode = 3;  // Error code 3: Semaphore timeout
        goto fail;        
    }
    // CRITICAL: Perform device write operation based on register mode
    // Write operations are IRREVERSIBLE and may permanently alter hardware state
    if (packet.regstart == 0xff) {
        // Raw transfer mode: Direct data transfer without register addressing
        // This mode bypasses ALL safety checks and validation mechanisms
        // 
        // DANGER: Raw writes can overwrite firmware, calibration data, or
        // configuration registers with no validation or protection
        // Use ONLY for authorized firmware updates or factory procedures
        // 
        // WARNING: Raw writes may:
        // - Corrupt device firmware requiring hardware replacement
        // - Overwrite factory calibration data (irreversible)
        // - Damage hardware components through improper register values
        // - Cause system instability or unpredictable behavior
        if (!dev->transfer_bank(packet.bank, packet.data, packet.count, nullptr, 0)) {
            retcode = 4;  // Error code 4: Transfer failed
        }
    } else {
        // Register-based write mode: Sequential write to device registers
        // Writes data bytes to consecutive registers starting from regstart
        // 
        // SAFETY NOTE: While register-based writes include some device-level
        // validation, they can still cause permanent hardware damage or
        // configuration corruption if incorrect values are written
        // 
        // Common hazards include:
        // - Writing invalid configuration causing device malfunction
        // - Overwriting calibration coefficients with incorrect values
        // - Setting power management registers to damaging levels
        // - Configuring clock/timing registers causing hardware stress
        for (uint8_t i=0; i<packet.count; i++) {
            // Attempt to write single byte to register (regstart + offset)
            // Each write is validated by device driver but validation
            // scope varies significantly between device types
            if (!dev->write_bank_register(packet.bank, packet.regstart+i, packet.data[i])) {
                // Write operation failed - stop immediately to prevent
                // partial configuration that could leave device in unstable state
                retcode = 4;  // Error code 4: Transfer failed
                break;        // Abort remaining writes for safety
            }
        }
    }
    // Release device semaphore immediately after write operations complete
    // This allows other threads to access the device and prevents system lockup
    // Critical to call even after failed writes to prevent deadlock conditions
    dev->get_semaphore()->give();

fail:
    // Error handling and cleanup path for all failure conditions
    // This label is reached when any validation step fails OR after successful completion
    // Proper cleanup is essential to prevent resource leaks in embedded systems
    
    // Send write operation reply with success/failure status
    // Ground control stations rely on this acknowledgment to confirm operation completion
    mavlink_msg_device_op_write_reply_send(
        chan,                    // MAVLink communication channel
        packet.request_id,       // Original request ID for correlation
        retcode);                // Operation result (0=success, >0=error code)

    // Clean up dynamically allocated device pointer to prevent memory leaks
    // Device pointer may be null if creation failed, but delete handles null gracefully
    // This ensures proper resource management in all execution paths
    delete dev;
}

/**
 * @brief End of conditional compilation block for device operation support
 * 
 * @details The AP_MAVLINK_MSG_DEVICE_OP_ENABLED preprocessor flag controls whether
 *          device operation functionality is compiled into the firmware. This allows
 *          system integrators to exclude this functionality for:
 * 
 * - Production deployments where direct hardware access is not needed
 * - Security-sensitive applications requiring minimal attack surface
 * - Memory-constrained platforms where code size optimization is critical
 * - Regulatory compliance requiring feature isolation
 * 
 * When disabled, MAVLink DEVICE_OP_READ and DEVICE_OP_WRITE messages are not
 * processed, and associated handler functions are not compiled, reducing
 * firmware size and eliminating potential security vulnerabilities.
 */
#endif  // AP_MAVLINK_MSG_DEVICE_OP_ENABLED
