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
 * @brief MAVLink device operation command handlers for I2C and SPI device access
 * 
 * @details This module implements the MAVLink DEVICE_OP_READ and DEVICE_OP_WRITE
 *          message handlers, providing remote diagnostic and configuration access
 *          to I2C and SPI devices through the ArduPilot HAL (Hardware Abstraction Layer).
 *          
 *          The device operation protocol enables ground control stations and
 *          companion computers to directly read from and write to hardware devices
 *          for debugging, calibration, and advanced sensor configuration.
 * 
 * @warning Device operations bypass normal sensor driver safety checks and can
 *          potentially interfere with flight control systems. These commands should
 *          only be used during ground testing or by experienced developers who
 *          understand the hardware implications.
 * 
 * @note This functionality is compile-time configurable via AP_MAVLINK_MSG_DEVICE_OP_ENABLED
 *       and may be disabled on resource-constrained flight controllers.
 * 
 * Source: libraries/GCS_MAVLink/GCS_DeviceOp.cpp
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
 * @brief Handle MAVLink DEVICE_OP_READ message for reading device registers
 * 
 * @details Processes incoming DEVICE_OP_READ messages to read data from I2C or SPI
 *          devices. This function provides low-level hardware access for diagnostics,
 *          sensor calibration, and advanced device configuration. The operation supports
 *          both register-based and raw transfer modes.
 * 
 * @param[in] msg MAVLink message containing device read operation parameters
 * 
 * @par Device Operation Parameters:
 * - **bustype**: Bus type identifier (DEVICE_OP_BUSTYPE_I2C or DEVICE_OP_BUSTYPE_SPI)
 * - **bus**: Bus number for I2C devices (0-based index)
 * - **address**: I2C device address (7-bit format)
 * - **busname**: SPI device name identifier for SPI devices
 * - **regstart**: Starting register address (0xFF for raw transfer mode)
 * - **count**: Number of bytes to read (limited by MAVLink message size)
 * - **bank**: Device bank/page selector for multi-bank devices
 * - **request_id**: Unique identifier for matching request/response pairs
 * 
 * @par Register vs Raw Transfer Modes:
 * - **Register Mode** (regstart != 0xFF): Reads consecutive registers starting from regstart
 * - **Raw Transfer Mode** (regstart == 0xFF): Performs direct bus transfer without register addressing
 * 
 * @par Error Codes Returned:
 * - **0**: Success - operation completed successfully
 * - **1**: Invalid bus type - unsupported bus type specified
 * - **2**: Device not found - unable to create device handle
 * - **3**: Semaphore timeout - could not acquire device semaphore within 10ms
 * - **4**: Transfer failure - device communication failed
 * - **5**: Invalid count - requested byte count exceeds message limits
 * 
 * @warning This function directly accesses hardware devices and bypasses normal
 *          sensor driver protections. Improper use can interfere with flight operations
 *          or damage hardware components.
 * 
 * @warning The device semaphore timeout is limited to 10ms to prevent blocking
 *          the main communication thread. Operations on slow devices may fail.
 * 
 * @note Device handles are automatically created and destroyed for each operation
 *       to prevent resource leaks and ensure thread safety.
 * 
 * @note Raw transfer mode (regstart=0xFF) is useful for devices that don't follow
 *       standard register-based protocols or require special command sequences.
 * 
 * Source: libraries/GCS_MAVLink/GCS_DeviceOp.cpp:handle_device_op_read()
 */
void GCS_MAVLINK::handle_device_op_read(const mavlink_message_t &msg)
{
    mavlink_device_op_read_t packet;
    mavlink_msg_device_op_read_decode(&msg, &packet);
    AP_HAL::Device *dev = nullptr;
    uint8_t retcode = 0;
    uint8_t data[sizeof(mavlink_device_op_read_reply_t::data)] {};
    bool ret = false;
    uint8_t regstart = packet.regstart;

    // Validate and create device handle based on bus type
    if (packet.bustype == DEVICE_OP_BUSTYPE_I2C) {
        // Create I2C device handle using bus number and device address
        dev = hal.i2c_mgr->get_device_ptr(packet.bus, packet.address);
    } else if (packet.bustype == DEVICE_OP_BUSTYPE_SPI) {
        // Create SPI device handle using bus name identifier
        dev = hal.spi->get_device_ptr(packet.busname);
    } else {
        // Invalid bus type specified
        retcode = 1;
        goto fail;
    }
    
    // Verify device handle was successfully created
    if (!dev) {
        retcode = 2;
        goto fail;
    }
    
    // Validate requested data count against message size limits
    if (packet.count > sizeof(data)) {
        retcode = 5;
        goto fail;
    }
    
    // Acquire device semaphore with 10ms timeout to ensure exclusive access
    if (!dev->get_semaphore()->take(10)) {
        retcode = 3;
        goto fail;        
    }
    
    // Perform device read operation based on transfer mode
    if (regstart == 0xff) {
        // Raw transfer mode: Direct bus transfer without register addressing
        // Useful for devices with non-standard protocols or command sequences
        ret = dev->transfer_bank(packet.bank, nullptr, 0, data, packet.count);
        // Use register start 0 for display purposes in reply
        regstart = 0;
    } else {
        // Register mode: Read consecutive registers starting from regstart
        // Standard mode for register-based device protocols
        ret = dev->read_bank_registers(packet.bank, packet.regstart, data, packet.count);
    }
    
    // Release device semaphore to allow other operations
    dev->get_semaphore()->give();
    
    // Check if the device operation was successful
    if (!ret) {
        retcode = 4;
        goto fail;
    }
    
    // Send successful response with read data
    mavlink_msg_device_op_read_reply_send(
        chan,
        packet.request_id,
        retcode,
        regstart,
        packet.count,
        data,
        packet.bank);
    delete dev;
    return;

fail:
    // Send error response with appropriate error code
    mavlink_msg_device_op_read_reply_send(
        chan,
        packet.request_id,
        retcode,
        packet.regstart,
        0,  // Zero count indicates no data returned
        nullptr,
        packet.bank);
    delete dev;
}

/**
 * @brief Handle MAVLink DEVICE_OP_WRITE message for writing device registers
 * 
 * @details Processes incoming DEVICE_OP_WRITE messages to write data to I2C or SPI
 *          devices. This function provides low-level hardware access for device
 *          configuration, calibration parameter updates, and control register
 *          modifications. The operation supports both register-based and raw
 *          transfer modes.
 * 
 * @param[in] msg MAVLink message containing device write operation parameters
 * 
 * @par Device Operation Parameters:
 * - **bustype**: Bus type identifier (DEVICE_OP_BUSTYPE_I2C or DEVICE_OP_BUSTYPE_SPI)
 * - **bus**: Bus number for I2C devices (0-based index)
 * - **address**: I2C device address (7-bit format)
 * - **busname**: SPI device name identifier for SPI devices  
 * - **regstart**: Starting register address (0xFF for raw transfer mode)
 * - **count**: Number of bytes to write
 * - **data**: Array of data bytes to write to the device
 * - **bank**: Device bank/page selector for multi-bank devices
 * - **request_id**: Unique identifier for matching request/response pairs
 * 
 * @par Register vs Raw Transfer Modes:
 * - **Register Mode** (regstart != 0xFF): Writes to consecutive registers starting from regstart
 * - **Raw Transfer Mode** (regstart == 0xFF): Performs direct bus transfer of data bytes
 * 
 * @par Error Codes Returned:
 * - **0**: Success - operation completed successfully
 * - **1**: Invalid bus type - unsupported bus type specified
 * - **2**: Device not found - unable to create device handle
 * - **3**: Semaphore timeout - could not acquire device semaphore within 10ms
 * - **4**: Transfer failure - device communication failed during write operation
 * 
 * @warning Device write operations can permanently modify device configuration,
 *          potentially affecting sensor calibration, operational parameters, or
 *          device behavior. Always verify write values before execution.
 * 
 * @warning Writing to device control registers during flight operations can cause
 *          sensor malfunction, navigation errors, or flight control instability.
 *          Only perform write operations during ground testing.
 * 
 * @warning Some devices have write-once registers or configuration locks that
 *          cannot be undone. Consult device documentation before writing.
 * 
 * @note Register mode writes are performed sequentially for each byte to ensure
 *       proper addressing and error detection on multi-register operations.
 * 
 * @note Raw transfer mode is useful for devices requiring specific command
 *       sequences, bulk data transfers, or non-register-based protocols.
 * 
 * @note The function always sends a reply message regardless of operation success
 *       or failure to ensure proper command acknowledgment.
 * 
 * Source: libraries/GCS_MAVLink/GCS_DeviceOp.cpp:handle_device_op_write()
 */
void GCS_MAVLINK::handle_device_op_write(const mavlink_message_t &msg)
{
    mavlink_device_op_write_t packet;
    mavlink_msg_device_op_write_decode(&msg, &packet);
    AP_HAL::Device *dev = nullptr;
    uint8_t retcode = 0;
    
    // Validate and create device handle based on bus type
    if (packet.bustype == DEVICE_OP_BUSTYPE_I2C) {
        // Create I2C device handle using bus number and device address
        dev = hal.i2c_mgr->get_device_ptr(packet.bus, packet.address);
    } else if (packet.bustype == DEVICE_OP_BUSTYPE_SPI) {
        // Create SPI device handle using bus name identifier
        dev = hal.spi->get_device_ptr(packet.busname);
    } else {
        // Invalid bus type specified
        retcode = 1;
        goto fail;
    }
    
    // Verify device handle was successfully created
    if (!dev) {
        retcode = 2;
        goto fail;
    }
    
    // Acquire device semaphore with 10ms timeout to ensure exclusive access
    if (!dev->get_semaphore()->take(10)) {
        retcode = 3;
        goto fail;        
    }
    
    // Perform device write operation based on transfer mode
    if (packet.regstart == 0xff) {
        // Raw transfer mode: Direct bus transfer of data bytes
        // Sends all data bytes in a single bus transaction
        if (!dev->transfer_bank(packet.bank, packet.data, packet.count, nullptr, 0)) {
            retcode = 4;
        }
    } else {
        // Register mode: Write to consecutive registers starting from regstart
        // Each byte is written to sequential register addresses individually
        for (uint8_t i=0; i<packet.count; i++) {
            if (!dev->write_bank_register(packet.bank, packet.regstart+i, packet.data[i])) {
                // Stop on first write failure and set error code
                retcode = 4;
                break;
            }
        }
    }
    
    // Release device semaphore to allow other operations
    dev->get_semaphore()->give();

fail:
    // Send response message with operation result
    // Error code 0 indicates success, non-zero indicates failure type
    mavlink_msg_device_op_write_reply_send(
        chan,
        packet.request_id,
        retcode);

    // Clean up device handle to prevent resource leaks
    delete dev;
}

#endif  // AP_MAVLINK_MSG_DEVICE_OP_ENABLED