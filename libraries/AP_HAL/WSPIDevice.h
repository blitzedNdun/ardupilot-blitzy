/**
 * @file WSPIDevice.h
 * @brief Wide SPI (WSPI) device abstraction layer for ArduPilot Hardware Abstraction Layer
 *
 * This file provides hardware-independent interfaces for Wide SPI communications including
 * QuadSPI and OctoSPI protocols. The WSPI interface extends standard SPI to support
 * multi-lane data transmission (dual, quad, or octo-lane) commonly used for external
 * flash memory devices and high-bandwidth sensor communications.
 *
 * The implementation supports both QuadSPI (4-lane) and OctoSPI (8-lane) variants with
 * conditional compilation based on hardware capabilities. Configuration constants enable
 * precise control over command header programming, address phases, alternate bytes,
 * and data transfer modes.
 *
 * @author Andy Piper and Siddharth Bharat Purohit
 * @version 1.0
 * @date 2023
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include <inttypes.h>

#include "AP_HAL_Namespace.h"
#include "Device.h"
#include "utility/OwnPtr.h"

#ifndef HAL_USE_WSPI_DEFAULT_CFG
#define HAL_USE_WSPI_DEFAULT_CFG 1
#endif

namespace AP_HAL
{

/**
 * @namespace AP_HAL::WSPI
 * @brief Wide SPI configuration constants and mode bitmasks
 *
 * This namespace contains platform-specific configuration constants for Wide SPI
 * (WSPI) operations including QuadSPI and OctoSPI variants. The constants define
 * bitmasks for command headers, address modes, alternate bytes, and data transfer
 * configurations.
 *
 * @note The underlying HAL implementation can override these default configurations
 *       by defining HAL_USE_WSPI_DEFAULT_CFG=0 before including this header
 * @warning Configuration values are hardware-dependent and must match the target
 *          WSPI controller specifications (QuadSPI vs OctoSPI)
 */
#if HAL_USE_WSPI_DEFAULT_CFG
namespace WSPI
{
/**
 * @brief QuadSPI Command Phase Configuration Constants
 * 
 * Configuration bitmasks for QuadSPI command phase programming. These constants
 * define how command bytes are transmitted over the WSPI interface, supporting
 * single-line through quad-line command transmission modes.
 * 
 * @note QuadSPI variant supports up to 4 data lines for command transmission
 * @warning Command mode configuration must match target device capabilities
 */
#if HAL_USE_QUADSPI
/** @brief Command mode selection bitmask (bits 9:8) */
constexpr uint32_t CFG_CMD_MODE_MASK        =   (3LU << 8LU);
/** @brief No command phase */
constexpr uint32_t CFG_CMD_MODE_NONE        =   (0LU << 8LU);
/** @brief Single-line command transmission */
constexpr uint32_t CFG_CMD_MODE_ONE_LINE    =   (1LU << 8LU);
/** @brief Dual-line command transmission */
constexpr uint32_t CFG_CMD_MODE_TWO_LINES   =   (2LU << 8LU);
/** @brief Quad-line command transmission */
constexpr uint32_t CFG_CMD_MODE_FOUR_LINES  =   (3LU << 8LU);

/** @brief Command size bitmask (fixed 8-bit for QuadSPI) */
constexpr uint32_t CFG_CMD_SIZE_MASK     =  0LU;
/** @brief 8-bit command size (default and only option for QuadSPI) */
constexpr uint32_t CFG_CMD_SIZE_8        =  0LU;

/**
 * @brief QuadSPI Address Phase Configuration Constants
 * 
 * Configuration bitmasks for QuadSPI address phase programming. These constants
 * control how memory addresses are transmitted, including the number of data lines
 * used and the address size in bits.
 * 
 * @note Address phase is typically required for memory device operations
 * @warning Address size must match target device addressing requirements
 */
/** @brief Address mode selection bitmask (bits 11:10) */
constexpr uint32_t CFG_ADDR_MODE_MASK        =  (3LU << 10LU);
/** @brief No address phase */
constexpr uint32_t CFG_ADDR_MODE_NONE        =  (0LU << 10LU);
/** @brief Single-line address transmission */
constexpr uint32_t CFG_ADDR_MODE_ONE_LINE    =  (1LU << 10LU);
/** @brief Dual-line address transmission */
constexpr uint32_t CFG_ADDR_MODE_TWO_LINES   =  (2LU << 10LU);
/** @brief Quad-line address transmission */
constexpr uint32_t CFG_ADDR_MODE_FOUR_LINES  =  (3LU << 10LU);

/** @brief Address size selection bitmask (bits 13:12) */
constexpr uint32_t CFG_ADDR_SIZE_MASK   =  (3LU << 12LU);
/** @brief 8-bit address size (1 byte) */
constexpr uint32_t CFG_ADDR_SIZE_8      =  (0LU << 12LU);
/** @brief 16-bit address size (2 bytes) */
constexpr uint32_t CFG_ADDR_SIZE_16     =  (1LU << 12LU);
/** @brief 24-bit address size (3 bytes) - common for flash memory */
constexpr uint32_t CFG_ADDR_SIZE_24     =  (2LU << 12LU);
/** @brief 32-bit address size (4 bytes) - for large memory devices */
constexpr uint32_t CFG_ADDR_SIZE_32     =  (3LU << 12LU);

/**
 * @brief QuadSPI Alternate Bytes Phase Configuration Constants
 * 
 * Configuration bitmasks for QuadSPI alternate bytes phase programming. Alternate
 * bytes provide additional control information to the target device, commonly used
 * for mode bits, dummy bytes, or device-specific control sequences.
 * 
 * @note Alternate phase is optional and device-dependent
 * @warning DDR mode doubles the effective data rate but requires careful timing
 */
/** @brief Alternate mode selection bitmask (bits 15:14) */
constexpr uint32_t CFG_ALT_MODE_MASK        =  (3LU << 14LU);
/** @brief No alternate bytes phase */
constexpr uint32_t CFG_ALT_MODE_NONE        =  (0LU << 14LU);
/** @brief Single-line alternate bytes transmission */
constexpr uint32_t CFG_ALT_MODE_ONE_LINE    =  (1LU << 14LU);
/** @brief Dual-line alternate bytes transmission */
constexpr uint32_t CFG_ALT_MODE_TWO_LINES   =  (2LU << 14LU);
/** @brief Quad-line alternate bytes transmission */
constexpr uint32_t CFG_ALT_MODE_FOUR_LINES  =  (3LU << 14LU);

/** @brief Double Data Rate (DDR) mode for alternate phase (bit 31) */
constexpr uint32_t CFG_ALT_DDR              =  (1LU << 31LU);

/** @brief Alternate bytes size selection bitmask (bits 17:16) */
constexpr uint32_t CFG_ALT_SIZE_MASK        =  (3LU << 16LU);
/** @brief 8-bit alternate bytes size (1 byte) */
constexpr uint32_t CFG_ALT_SIZE_8           =  (0LU << 16LU);
/** @brief 16-bit alternate bytes size (2 bytes) */
constexpr uint32_t CFG_ALT_SIZE_16          =  (1LU << 16LU);
/** @brief 24-bit alternate bytes size (3 bytes) */
constexpr uint32_t CFG_ALT_SIZE_24          =  (2LU << 16LU);
/** @brief 32-bit alternate bytes size (4 bytes) */
constexpr uint32_t CFG_ALT_SIZE_32          =  (3LU << 16LU);

/**
 * @brief QuadSPI Data Phase Configuration Constants
 * 
 * Configuration bitmasks for QuadSPI data phase programming. These constants
 * control how payload data is transmitted, including multi-lane configurations
 * and double data rate (DDR) operations for maximum bandwidth utilization.
 * 
 * @note Data phase configuration determines transfer bandwidth and performance
 * @warning DDR mode timing constraints must be validated for target hardware
 */
/** @brief Data mode selection bitmask (bits 25:24) */
constexpr uint32_t CFG_DATA_MODE_MASK       =  (3LU << 24LU);
/** @brief No data phase */
constexpr uint32_t CFG_DATA_MODE_NONE       =  (0LU << 24LU);
/** @brief Single-line data transmission */
constexpr uint32_t CFG_DATA_MODE_ONE_LINE   =  (1LU << 24LU);
/** @brief Dual-line data transmission */
constexpr uint32_t CFG_DATA_MODE_TWO_LINES  =  (2LU << 24LU);
/** @brief Quad-line data transmission */
constexpr uint32_t CFG_DATA_MODE_FOUR_LINES =  (3LU << 24LU);

/** @brief Double Data Rate (DDR) mode for data phase (bit 31) */
constexpr uint32_t CFG_DATA_DDR             =  (1LU << 31LU);

/**
 * @brief Send Instruction Only Once (SIOO) mode flag (bit 28)
 * 
 * When enabled, the command instruction is sent only for the first transfer
 * in a sequence, reducing overhead for subsequent transfers to the same device.
 * 
 * @note SIOO mode improves performance for sequential operations
 * @warning Not all devices support SIOO mode - check device specifications
 */
constexpr uint32_t CFG_SIOO                 =  (1LU << 28LU);
/**
 * @brief OctoSPI Command Phase Configuration Constants
 * 
 * Configuration bitmasks for OctoSPI command phase programming. OctoSPI extends
 * QuadSPI capabilities to support up to 8 data lines for command transmission,
 * providing higher bandwidth for command-intensive operations.
 * 
 * @note OctoSPI variant supports up to 8 data lines for all phases
 * @warning Bit positions differ from QuadSPI - verify hardware compatibility
 */
#else   // OCTOSPI
/** @brief Command mode selection bitmask (bits 2:0) */
constexpr uint32_t CFG_CMD_MODE_MASK        =   (7LU << 0LU);
/** @brief No command phase */
constexpr uint32_t CFG_CMD_MODE_NONE        =   (0LU << 0LU);
/** @brief Single-line command transmission */
constexpr uint32_t CFG_CMD_MODE_ONE_LINE    =   (1LU << 0LU);
/** @brief Dual-line command transmission */
constexpr uint32_t CFG_CMD_MODE_TWO_LINES   =   (2LU << 0LU);
/** @brief Quad-line command transmission */
constexpr uint32_t CFG_CMD_MODE_FOUR_LINES  =   (3LU << 0LU);
/** @brief Octo-line command transmission (OctoSPI only) */
constexpr uint32_t CFG_CMD_MODE_EIGHT_LINES  =  (4LU << 0LU);

/** @brief Command size bitmask (bits 5:4) */
constexpr uint32_t CFG_CMD_SIZE_MASK     =  (3LU << 4LU);
/** @brief 8-bit command size (1 byte) */
constexpr uint32_t CFG_CMD_SIZE_8        =  (0LU << 4LU);

/**
 * @brief OctoSPI Address Phase Configuration Constants
 * 
 * Configuration bitmasks for OctoSPI address phase programming. OctoSPI supports
 * up to 8-line address transmission for enhanced bandwidth in memory addressing
 * operations, particularly beneficial for large capacity memory devices.
 * 
 * @note OctoSPI provides 8-line addressing capability for high-performance applications
 * @warning Address phase timing must account for signal integrity at high speeds
 */
/** @brief Address mode selection bitmask (bits 10:8) */
constexpr uint32_t CFG_ADDR_MODE_MASK        =  (7LU << 8LU);
/** @brief No address phase */
constexpr uint32_t CFG_ADDR_MODE_NONE        =  (0LU << 8LU);
/** @brief Single-line address transmission */
constexpr uint32_t CFG_ADDR_MODE_ONE_LINE    =  (1LU << 8LU);
/** @brief Dual-line address transmission */
constexpr uint32_t CFG_ADDR_MODE_TWO_LINES   =  (2LU << 8LU);
/** @brief Quad-line address transmission */
constexpr uint32_t CFG_ADDR_MODE_FOUR_LINES  =  (3LU << 8LU);
/** @brief Octo-line address transmission (OctoSPI only) */
constexpr uint32_t CFG_ADDR_MODE_EIGHT_LINES  = (4LU << 8LU);

/** @brief Address size selection bitmask (bits 13:12) */
constexpr uint32_t CFG_ADDR_SIZE_MASK   =  (3LU << 12LU);
/** @brief 8-bit address size (1 byte) */
constexpr uint32_t CFG_ADDR_SIZE_8      =  (0LU << 12LU);
/** @brief 16-bit address size (2 bytes) */
constexpr uint32_t CFG_ADDR_SIZE_16     =  (1LU << 12LU);
/** @brief 24-bit address size (3 bytes) - common for flash memory */
constexpr uint32_t CFG_ADDR_SIZE_24     =  (2LU << 12LU);
/** @brief 32-bit address size (4 bytes) - for large memory devices */
constexpr uint32_t CFG_ADDR_SIZE_32     =  (3LU << 12LU);

/**
 * @brief OctoSPI Alternate Bytes Phase Configuration Constants
 * 
 * Configuration bitmasks for OctoSPI alternate bytes phase programming. OctoSPI
 * extends alternate byte capabilities to 8-line transmission, enabling high-speed
 * device control and configuration operations.
 * 
 * @note OctoSPI alternate phase supports 8-line transmission for enhanced bandwidth
 * @warning DDR bit position differs from QuadSPI (bit 19 vs bit 31)
 */
/** @brief Alternate mode selection bitmask (bits 18:16) */
constexpr uint32_t CFG_ALT_MODE_MASK        =  (7LU << 16LU);
/** @brief No alternate bytes phase */
constexpr uint32_t CFG_ALT_MODE_NONE        =  (0LU << 16LU);
/** @brief Single-line alternate bytes transmission */
constexpr uint32_t CFG_ALT_MODE_ONE_LINE    =  (1LU << 16LU);
/** @brief Dual-line alternate bytes transmission */
constexpr uint32_t CFG_ALT_MODE_TWO_LINES   =  (2LU << 16LU);
/** @brief Quad-line alternate bytes transmission */
constexpr uint32_t CFG_ALT_MODE_FOUR_LINES  =  (3LU << 16LU);
/** @brief Octo-line alternate bytes transmission (OctoSPI only) */
constexpr uint32_t CFG_ALT_MODE_EIGHT_LINES  = (4LU << 16LU);

/** @brief Double Data Rate (DDR) mode for alternate phase (bit 19) */
constexpr uint32_t CFG_ALT_DDR              =  (1LU << 19LU);

/** @brief Alternate bytes size selection bitmask (bits 21:20) */
constexpr uint32_t CFG_ALT_SIZE_MASK        =  (3LU << 20LU);
/** @brief 8-bit alternate bytes size (1 byte) */
constexpr uint32_t CFG_ALT_SIZE_8           =  (0LU << 20LU);
/** @brief 16-bit alternate bytes size (2 bytes) */
constexpr uint32_t CFG_ALT_SIZE_16          =  (1LU << 20LU);
/** @brief 24-bit alternate bytes size (3 bytes) */
constexpr uint32_t CFG_ALT_SIZE_24          =  (2LU << 20LU);
/** @brief 32-bit alternate bytes size (4 bytes) */
constexpr uint32_t CFG_ALT_SIZE_32          =  (3LU << 20LU);

/**
 * @brief OctoSPI Data Phase Configuration Constants
 * 
 * Configuration bitmasks for OctoSPI data phase programming. OctoSPI provides
 * maximum bandwidth through 8-line data transmission, ideal for high-speed
 * memory operations and data-intensive sensor communications.
 * 
 * @note OctoSPI data phase achieves maximum transfer bandwidth with 8-line support
 * @warning DDR bit position differs from QuadSPI (bit 27 vs bit 31)
 */
/** @brief Data mode selection bitmask (bits 26:24) */
constexpr uint32_t CFG_DATA_MODE_MASK       =  (7LU << 24LU);
/** @brief No data phase */
constexpr uint32_t CFG_DATA_MODE_NONE       =  (0LU << 24LU);
/** @brief Single-line data transmission */
constexpr uint32_t CFG_DATA_MODE_ONE_LINE   =  (1LU << 24LU);
/** @brief Dual-line data transmission */
constexpr uint32_t CFG_DATA_MODE_TWO_LINES  =  (2LU << 24LU);
/** @brief Quad-line data transmission */
constexpr uint32_t CFG_DATA_MODE_FOUR_LINES =  (3LU << 24LU);
/** @brief Octo-line data transmission (OctoSPI only) */
constexpr uint32_t CFG_DATA_MODE_EIGHT_LINES=  (4LU << 24LU);

/** @brief Double Data Rate (DDR) mode for data phase (bit 27) */
constexpr uint32_t CFG_DATA_DDR             =  (1LU << 27LU);

/**
 * @brief Send Instruction Only Once (SIOO) mode flag (bit 31)
 * 
 * When enabled, the command instruction is sent only for the first transfer
 * in a sequence, reducing overhead for subsequent transfers to the same device.
 * 
 * @note SIOO mode improves performance for sequential operations
 * @warning Not all devices support SIOO mode - check device specifications
 */
constexpr uint32_t CFG_SIOO                 =  (1LU << 31LU);
#endif // HAL_USE_QUADSPI
}
#endif //#if HAL_USE_WSPI_DEFAULT_CFG

/**
 * @class WSPIDevice
 * @brief Wide SPI (WSPI) device interface for multi-lane SPI communications
 *
 * The WSPIDevice class provides a hardware-independent interface for Wide SPI
 * communications, extending standard SPI to support multi-lane data transmission
 * including dual, quad, and octo-lane configurations. This interface is commonly
 * used for external flash memory devices, high-bandwidth sensor communications,
 * and other peripherals requiring enhanced data throughput.
 *
 * Key capabilities:
 * - Command header programming for complex device protocols
 * - Multi-phase transactions (command, address, alternate, data)
 * - Support for both QuadSPI (4-lane) and OctoSPI (8-lane) variants
 * - Double Data Rate (DDR) operations for maximum bandwidth
 * - Device busy status monitoring and synchronization
 *
 * @note Inherits from Device base class providing common bus interface
 * @warning WSPI timing constraints are more stringent than standard SPI
 * @see Device base class for common device interface methods
 */
class WSPIDevice : public Device
{
public:

    /**
     * @brief Default constructor for WSPI device
     * 
     * Initializes the WSPIDevice with bus type BUS_TYPE_WSPI for proper
     * device identification and HAL routing.
     * 
     * @note Sets bus type to WSPI for hardware abstraction layer identification
     */
    WSPIDevice() : Device(BUS_TYPE_WSPI) { }

    /**
     * @brief Execute WSPI data transfer with command header configuration
     * 
     * Performs a complete WSPI transaction using the command header configuration
     * set by set_cmd_header(). The transfer executes all configured phases
     * (command, address, alternate, dummy cycles) followed by the data phase
     * with the specified send and receive buffers.
     * 
     * The transaction phases are executed in this order:
     * 1. Command phase (if configured in command header)
     * 2. Address phase (if configured in command header)
     * 3. Alternate bytes phase (if configured in command header)
     * 4. Dummy cycles (if specified in command header)
     * 5. Data phase (send_len bytes transmitted, recv_len bytes received)
     * 
     * @param[in] send Pointer to transmit data buffer (may be nullptr if send_len is 0)
     * @param[in] send_len Number of bytes to transmit in data phase
     * @param[out] recv Pointer to receive data buffer (may be nullptr if recv_len is 0)
     * @param[in] recv_len Number of bytes to receive in data phase
     * 
     * @return true on successful transfer completion, false on failure
     * 
     * @note Command header must be configured via set_cmd_header() before transfer
     * @note Transaction is half-duplex - send phase followed by receive phase
     * @warning Device must not be busy (check with is_busy()) before calling
     * @warning Buffers must remain valid throughout the entire transfer operation
     * 
     * @see set_cmd_header() for command header configuration
     * @see is_busy() for device status checking
     * @see Device::transfer() for base class interface documentation
     */
    virtual bool transfer(const uint8_t *send, uint32_t send_len,
                          uint8_t *recv, uint32_t recv_len) override = 0;

    /**
     * @brief Configure WSPI command header for subsequent transfer operations
     * 
     * Sets the command header configuration that will be used for subsequent
     * transfer() calls. The command header defines all transaction phases
     * including command bytes, addressing, alternate bytes, and dummy cycles.
     * 
     * Command Header Structure:
     * - cmd: Command phase data (typically device instruction byte)
     * - cfg: Transfer configuration bitmask (see WSPI namespace constants)
     * - addr: Address phase data (memory/register address)
     * - alt: Alternate bytes phase data (mode bits, device-specific control)
     * - dummy: Number of dummy clock cycles between address and data phases
     * 
     * Configuration Bitmask (cfg) Controls:
     * - Command transmission mode (none, 1-line, 2-line, 4-line, 8-line)
     * - Address transmission mode and size (8/16/24/32-bit addressing)
     * - Alternate bytes transmission mode and size
     * - Data transmission mode (determines transfer bandwidth)
     * - DDR mode flags for double data rate operation
     * - SIOO mode for instruction optimization
     * 
     * @param[in] cmd_hdr Command header structure containing all phase configurations
     * 
     * @note Command header remains active until explicitly changed or device reset
     * @note Configuration constants are available in the WSPI namespace
     * @note QuadSPI and OctoSPI variants use different bit positions in cfg field
     * @warning Invalid configurations may cause device communication failures
     * @warning Command header must be set before calling transfer()
     * 
     * @see CommandHeader structure in Device.h for field definitions
     * @see WSPI namespace constants for configuration bitmasks
     * @see transfer() method that uses the configured command header
     * 
     * Example usage:
     * @code
     * CommandHeader hdr;
     * hdr.cmd = 0x03;  // READ command
     * hdr.cfg = WSPI::CFG_CMD_MODE_ONE_LINE | WSPI::CFG_ADDR_MODE_ONE_LINE | 
     *           WSPI::CFG_ADDR_SIZE_24 | WSPI::CFG_DATA_MODE_FOUR_LINES;
     * hdr.addr = 0x123456;  // 24-bit address
     * hdr.alt = 0;          // No alternate bytes
     * hdr.dummy = 0;        // No dummy cycles
     * device->set_cmd_header(hdr);
     * @endcode
     */
    virtual void set_cmd_header(const CommandHeader& cmd_hdr) override = 0;

    /**
     * @brief Check if WSPI device is currently busy with an operation
     * 
     * Queries the WSPI controller and/or device to determine if a transfer
     * operation is currently in progress. This method should be called before
     * initiating new transfers to avoid conflicts and ensure proper operation
     * sequencing.
     * 
     * The busy status may indicate:
     * - WSPI controller is executing a previous transfer
     * - Device is processing an internal operation (erase, write, etc.)
     * - Hardware FIFOs are not ready for new data
     * - DMA transfer is in progress
     * 
     * @return true if device/controller is busy and cannot accept new transfers
     * @return false if device is ready for new transfer operations
     * 
     * @note Busy status checking is critical for WSPI timing compliance
     * @note Some devices require polling busy status after write/erase operations
     * @warning Calling transfer() while device is busy may cause data corruption
     * @warning Busy status polling should include timeout mechanisms to prevent deadlock
     * 
     * Example usage:
     * @code
     * // Wait for device to become ready (with timeout)
     * uint32_t timeout = 1000;  // 1 second timeout
     * uint32_t start_time = AP_HAL::millis();
     * while (device->is_busy()) {
     *     if (AP_HAL::millis() - start_time > timeout) {
     *         // Handle timeout error
     *         return false;
     *     }
     *     AP_HAL::scheduler->delay_microseconds(10);
     * }
     * // Device is ready, proceed with transfer
     * device->transfer(send_buf, send_len, recv_buf, recv_len);
     * @endcode
     */
    virtual bool is_busy() = 0;

    /**
     * @brief Get device semaphore for thread-safe access control
     * 
     * Returns a pointer to the semaphore object used for synchronizing access
     * to this WSPI device across multiple threads or interrupt contexts. The
     * semaphore must be acquired before performing any device operations and
     * released when operations are complete.
     * 
     * Thread safety considerations:
     * - Multiple threads may access the same WSPI device
     * - Semaphore prevents concurrent access conflicts
     * - Command header state is shared and requires protection
     * - Device busy status checking needs synchronization
     * 
     * @return Pointer to device semaphore for thread synchronization
     * @return nullptr if semaphore is not available or device doesn't support threading
     * 
     * @note Semaphore must be acquired before set_cmd_header() and transfer() calls
     * @note Semaphore should be released as soon as device operations complete
     * @warning Failure to acquire semaphore may result in data corruption
     * @warning Semaphore must be released to prevent deadlock conditions
     * 
     * @see AP_HAL::Semaphore for semaphore interface documentation
     * @see Device::get_semaphore() for base class semaphore interface
     * 
     * Example usage:
     * @code
     * auto sem = device->get_semaphore();
     * if (sem != nullptr && sem->take(HAL_SEMAPHORE_BLOCK_FOREVER)) {
     *     // Perform device operations with semaphore protection
     *     device->set_cmd_header(cmd_hdr);
     *     bool result = device->transfer(send_buf, send_len, recv_buf, recv_len);
     *     sem->give();  // Always release semaphore
     *     return result;
     * }
     * return false;  // Semaphore acquisition failed
     * @endcode
     */
    virtual AP_HAL::Semaphore* get_semaphore() override = 0;

protected:
    /**
     * @brief Transaction flags for internal WSPI operation control
     * 
     * Internal flags used by the WSPI implementation to control transaction
     * behavior, timing, and hardware-specific optimizations. These flags
     * are managed internally by the device implementation and should not
     * be accessed directly by client code.
     * 
     * @note For internal use by WSPI device implementation only
     * @warning Direct modification may cause unpredictable device behavior
     */
    uint32_t _trx_flags;
};

/**
 * @class WSPIDeviceManager
 * @brief Manager class for Wide SPI device enumeration and instantiation
 *
 * The WSPIDeviceManager provides a factory interface for creating and managing
 * WSPI device instances. It handles device enumeration, name-based device lookup,
 * and provides information about available WSPI devices in the system.
 *
 * This manager follows the ArduPilot HAL pattern where device managers provide
 * a hardware-independent interface for device discovery and instantiation. The
 * actual device implementations are platform-specific and hidden behind the
 * common WSPIDevice interface.
 *
 * Key responsibilities:
 * - Device enumeration and discovery
 * - Name-based device lookup and instantiation
 * - Device lifecycle management through smart pointers
 * - Platform-specific device configuration abstraction
 *
 * @note Default implementation returns null/empty for all operations
 * @note Platform-specific HAL implementations override these methods
 * @warning Device enumeration order may vary between hardware platforms
 * @see WSPIDevice for the device interface
 * @see OwnPtr for smart pointer memory management
 */
class WSPIDeviceManager
{
public:
    /**
     * @brief Get WSPI device instance by name
     * 
     * Creates and returns a WSPIDevice instance for the specified device name.
     * The device name is platform-specific and typically corresponds to hardware
     * designations like "external_flash", "sensor_spi", or numbered instances
     * like "wspi0", "wspi1".
     * 
     * Device name resolution:
     * - Names are case-sensitive and platform-specific
     * - Hardware abstraction layer maps names to physical devices
     * - Invalid names return nullptr
     * - Same name may return different instances (not cached)
     * 
     * @param[in] name Device name string (null-terminated)
     * 
     * @return OwnPtr<WSPIDevice> Smart pointer to device instance on success
     * @return nullptr if device name is invalid or device unavailable
     * 
     * @note Returned device is owned by caller via smart pointer
     * @note Device instances are not cached - each call creates new instance
     * @warning Device name validity is platform-dependent
     * @warning Caller must check return value before using device
     * 
     * @see get_device_name() for available device names
     * @see get_count() for number of available devices
     * 
     * Example usage:
     * @code
     * auto device = wspi_mgr->get_device("external_flash");
     * if (device != nullptr) {
     *     // Device successfully created, configure and use
     *     CommandHeader hdr = {};
     *     hdr.cmd = FLASH_READ_CMD;
     *     device->set_cmd_header(hdr);
     *     device->transfer(nullptr, 0, read_buffer, sizeof(read_buffer));
     * } else {
     *     // Device creation failed - handle error
     *     printf("Failed to create WSPI device 'external_flash'\n");
     * }
     * @endcode
     */
    virtual OwnPtr<WSPIDevice> get_device(const char *name)
    {
        return nullptr;
    }

    /**
     * @brief Get the number of WSPI devices currently registered
     * 
     * Returns the total count of WSPI devices available on the current platform.
     * This count includes all hardware WSPI controllers and associated devices
     * that can be accessed through this manager.
     * 
     * Device counting considerations:
     * - Count includes all accessible WSPI hardware instances
     * - Disabled or non-functional devices may still be counted
     * - Count is determined at HAL initialization time
     * - Dynamic device addition/removal not typically supported
     * 
     * @return Number of available WSPI devices (0 if none available)
     * 
     * @note Default implementation returns 0 (no devices)
     * @note Count may include devices that fail during get_device() calls
     * @warning Device count does not guarantee successful device creation
     * 
     * @see get_device_name() to iterate through available devices
     * @see get_device() to instantiate specific devices
     * 
     * Example usage:
     * @code
     * uint8_t device_count = wspi_mgr->get_count();
     * printf("Found %d WSPI devices:\n", device_count);
     * for (uint8_t i = 0; i < device_count; i++) {
     *     const char* name = wspi_mgr->get_device_name(i);
     *     printf("  Device %d: %s\n", i, name ? name : "Unknown");
     * }
     * @endcode
     */
    virtual uint8_t get_count() const
    {
        return 0;
    }

    /**
     * @brief Get WSPI device name by index
     * 
     * Returns the device name string for the WSPI device at the specified index.
     * Device indices range from 0 to (get_count()-1) and provide a way to
     * enumerate all available WSPI devices in the system.
     * 
     * Index-to-name mapping:
     * - Indices are 0-based and sequential
     * - Index ordering is platform-dependent but consistent
     * - Invalid indices return nullptr
     * - Device names are platform-specific strings
     * 
     * @param[in] idx Device index (0 to get_count()-1)
     * 
     * @return Device name string if index is valid
     * @return nullptr if index is out of range or device unavailable
     * 
     * @note Device name strings are managed by the HAL implementation
     * @note Name strings remain valid throughout program execution
     * @warning Index validity should be checked against get_count()
     * @warning Returned pointer may be nullptr even for valid indices
     * 
     * @see get_count() for valid index range
     * @see get_device() to create device instances using returned names
     * 
     * Example usage:
     * @code
     * // Enumerate and create all available WSPI devices
     * uint8_t count = wspi_mgr->get_count();
     * for (uint8_t i = 0; i < count; i++) {
     *     const char* name = wspi_mgr->get_device_name(i);
     *     if (name != nullptr) {
     *         auto device = wspi_mgr->get_device(name);
     *         if (device != nullptr) {
     *             printf("Successfully created WSPI device: %s\n", name);
     *             // Use device...
     *         }
     *     }
     * }
     * @endcode
     */
    virtual const char *get_device_name(uint8_t idx) const
    {
        return nullptr;
    }
};

} // namespace AP_HAL

/**
 * @brief Usage Notes and Best Practices for WSPI Implementation
 * 
 * General WSPI Usage Guidelines:
 * 
 * 1. **Device Initialization Sequence:**
 *    - Get device manager from HAL
 *    - Enumerate available devices with get_count() and get_device_name()
 *    - Create device instance with get_device()
 *    - Acquire device semaphore before operations
 *    - Configure command header with set_cmd_header()
 *    - Execute transfers with transfer()
 *    - Release semaphore after operations
 * 
 * 2. **Command Header Programming:**
 *    - Use appropriate configuration constants from WSPI namespace
 *    - QuadSPI and OctoSPI have different bit field positions
 *    - Verify target device supports selected transmission modes
 *    - Include necessary dummy cycles for device timing requirements
 * 
 * 3. **Timing Considerations:**
 *    - Always check is_busy() before initiating transfers
 *    - Implement timeout mechanisms for busy status polling
 *    - DDR mode requires careful signal integrity analysis
 *    - Multi-lane modes may have different setup/hold timing
 * 
 * 4. **Error Handling:**
 *    - Check all function return values for success/failure
 *    - Implement retry mechanisms for transient failures
 *    - Validate device responses for protocol compliance
 *    - Handle busy timeout conditions gracefully
 * 
 * 5. **Thread Safety:**
 *    - Always acquire device semaphore before operations
 *    - Keep semaphore hold time minimal to avoid blocking
 *    - Command header state is shared across threads
 *    - Release semaphore in all code paths (including error cases)
 * 
 * @warning WSPI interfaces require precise timing and configuration
 * @warning Incorrect parameters may damage connected devices
 * @note Platform-specific documentation may provide additional requirements
 */
