/*
 * Copyright (C) 2020 Siddharth B Purohit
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

#include <stdint.h>
#include "AP_HAL_Namespace.h"
#include "AP_HAL_Boards.h"

class ExpandingString;

/**
 * @brief Raw CAN frame structure for communication with CAN driver
 * 
 * @details This structure represents a complete CAN frame including both standard
 *          and extended frame formats, with support for CAN-FD when available.
 *          The frame includes ID, data payload, data length code (DLC), and various
 *          control flags for frame type identification and arbitration.
 * 
 * @note Frame arbitration follows CAN 2.0 specification where lower ID values
 *       have higher priority, with standard frames having priority over extended
 *       frames when ID values are equal.
 */
struct AP_HAL::CANFrame {
    /** @brief Standard CAN ID mask (11-bit identifier) */
    static const uint32_t MaskStdID = 0x000007FFU;
    /** @brief Extended CAN ID mask (29-bit identifier) */
    static const uint32_t MaskExtID = 0x1FFFFFFFU;
    /** @brief Extended frame format flag - indicates 29-bit identifier usage */
    static const uint32_t FlagEFF = 1U << 31;
    /** @brief Remote transmission request flag - indicates data request frame */
    static const uint32_t FlagRTR = 1U << 30;
    /** @brief Error frame flag - indicates bus error condition */
    static const uint32_t FlagERR = 1U << 29;

#if HAL_CANFD_SUPPORTED
    /** @brief Maximum data length for traditional CAN frames (8 bytes) */
    static const uint8_t NonFDCANMaxDataLen = 8;
    /** @brief Maximum data length for CAN-FD frames (64 bytes) */
    static const uint8_t MaxDataLen = 64;
#else
    /** @brief Maximum data length for traditional CAN frames (8 bytes) */
    static const uint8_t NonFDCANMaxDataLen = 8;
    /** @brief Maximum data length when CAN-FD not supported (8 bytes) */
    static const uint8_t MaxDataLen = 8;
#endif
    /** @brief CAN identifier with control flags (FlagEFF, FlagRTR, FlagERR) */
    uint32_t id;
    /** @brief Frame data payload - accessible as byte array or 32-bit words */
    union {
        uint8_t data[MaxDataLen];        ///< Data as byte array
        uint32_t data_32[MaxDataLen/4];  ///< Data as 32-bit word array for efficient access
    };
    /** @brief Data Length Code - indicates number of data bytes in frame */
    uint8_t dlc;
    /** @brief CAN-FD frame flag - true for CAN-FD format, false for classic CAN */
    bool canfd;

    /**
     * @brief Default constructor - creates empty CAN frame
     * 
     * @details Initializes all fields to zero/false and clears data buffer.
     *          Creates a standard format frame with no data.
     */
    CANFrame() :
        id(0),
        dlc(0),
        canfd(false)
    {
        memset(data,0, MaxDataLen);
    }

    /**
     * @brief Parametrized constructor for creating CAN frame with data
     * 
     * @param[in] can_id        CAN identifier (without control flags)
     * @param[in] can_data      Pointer to data bytes to copy into frame
     * @param[in] data_len      Number of data bytes (0-8 for CAN, 0-64 for CAN-FD)
     * @param[in] canfd_frame   True for CAN-FD format, false for classic CAN
     * 
     * @note Data length is automatically validated and clamped to maximum
     *       supported length based on CAN-FD capability
     */
    CANFrame(uint32_t can_id, const uint8_t* can_data, uint8_t data_len, bool canfd_frame = false);

    /**
     * @brief Inequality operator
     * 
     * @param[in] rhs Reference frame for comparison
     * @return true if frames differ in ID, DLC, or data content
     */
    bool operator!=(const CANFrame& rhs) const
    {
        return !operator==(rhs);
    }
    
    /**
     * @brief Equality operator
     * 
     * @param[in] rhs Reference frame for comparison
     * @return true if frames have identical ID, DLC, and data content
     * 
     * @note Only compares data up to DLC length for efficiency
     */
    bool operator==(const CANFrame& rhs) const
    {
        return (id == rhs.id) && (dlc == rhs.dlc) && (memcmp(data, rhs.data, dlc) == 0);
    }

    /**
     * @brief Get signed representation of CAN ID for scripting compatibility
     * 
     * @return Signed integer representation of frame identifier
     * 
     * @details Returns masked ID value as signed integer, handling both
     *          standard (11-bit) and extended (29-bit) frame formats.
     *          Used by scripting interfaces where uint32_t handling is expensive.
     */
    int32_t id_signed(void) const {
        return isExtended()? int32_t(id & MaskExtID) : int32_t(id & MaskStdID);
    }

    /**
     * @brief Check if frame uses extended identifier format
     * 
     * @return true if frame uses 29-bit extended ID, false for 11-bit standard ID
     * 
     * @note Extended frames have lower arbitration priority than standard frames
     *       with the same base ID value
     */
    bool isExtended() const
    {
        return id & FlagEFF;
    }
    
    /**
     * @brief Check if frame is a remote transmission request
     * 
     * @return true if frame requests data transmission, false for data frame
     * 
     * @note RTR frames contain no data payload and are used to request
     *       data transmission from other nodes
     */
    bool isRemoteTransmissionRequest() const
    {
        return id & FlagRTR;
    }
    
    /**
     * @brief Check if frame indicates a bus error condition
     * 
     * @return true if frame represents an error frame from CAN controller
     * 
     * @warning Error frames indicate bus-off or other serious CAN bus issues
     *          and should trigger error handling procedures
     */
    bool isErrorFrame() const
    {
        return id & FlagERR;
    }
    
    /**
     * @brief Set CAN-FD frame format flag
     * 
     * @param[in] canfd_frame true to enable CAN-FD format, false for classic CAN
     * 
     * @note CAN-FD frames support up to 64 bytes data length and faster bit rates
     *       for data phase transmission
     */
    void setCanFD(bool canfd_frame)
    {
        canfd = canfd_frame;
    }

    /**
     * @brief Check if frame is in CAN-FD format
     * 
     * @return true if frame uses CAN-FD format, false for classic CAN
     */
    bool isCanFDFrame() const
    {
        return canfd;
    }

    /**
     * @brief Convert DLC value to actual data length in bytes
     * 
     * @param[in] dlc Data Length Code from CAN frame
     * @return Actual number of data bytes represented by DLC
     * 
     * @details For CAN-FD frames, DLC values >8 map to specific data lengths:
     *          DLC 9-15 map to 12, 16, 20, 24, 32, 48, 64 bytes respectively.
     *          For classic CAN, DLC values >8 are clamped to 8 bytes.
     * 
     * @note This mapping follows CAN-FD specification for data length encoding
     */
    static uint8_t dlcToDataLength(uint8_t dlc);

    /**
     * @brief Convert data length in bytes to appropriate DLC value
     * 
     * @param[in] data_length Number of data bytes to encode
     * @return DLC value representing the data length
     * 
     * @details For lengths >8 bytes, returns DLC corresponding to next higher
     *          valid CAN-FD data length (12, 16, 20, 24, 32, 48, or 64 bytes).
     *          For classic CAN, values >8 are clamped to DLC=8.
     */
    static uint8_t dataLengthToDlc(uint8_t data_length);
    
    /**
     * @brief Compare frame arbitration priority according to CAN specification
     * 
     * @param[in] rhs Reference frame for priority comparison
     * @return true if this frame has higher arbitration priority than rhs
     * 
     * @details CAN arbitration rules (lower ID = higher priority):
     *          1. Standard frames have priority over extended frames with same base ID
     *          2. Among same format frames, lower ID values win arbitration
     *          3. RTR frames have lower priority than data frames with same ID
     * 
     * @note Reference: Marco Di Natale - "Understanding and using the Controller Area Network"
     *       http://www6.in.tum.de/pub/Main/TeachingWs2013MSE/CANbus.pdf
     */
    bool priorityHigherThan(const CANFrame& rhs) const;
    
    /**
     * @brief Check if frame has lower arbitration priority
     * 
     * @param[in] rhs Reference frame for priority comparison
     * @return true if this frame has lower arbitration priority than rhs
     */
    bool priorityLowerThan(const CANFrame& rhs) const
    {
        return rhs.priorityHigherThan(*this);
    }
};

/**
 * @brief Abstract CAN interface for hardware-independent CAN communication
 * 
 * @details This class provides a standardized interface for CAN bus communication
 *          across different hardware platforms. It handles frame transmission,
 *          reception, filtering, and bus management while abstracting hardware
 *          implementation details.
 * 
 * @note This is a pure virtual base class that must be implemented by
 *       platform-specific CAN drivers for each supported hardware backend.
 */
class AP_HAL::CANIface
{
public:

    /**
     * @brief CAN interface operating modes
     * 
     * @details Defines different operational modes for CAN interface behavior:
     *          PassThroughMode: Forward all frames without processing
     *          NormalMode: Standard CAN operation with full protocol support
     *          SilentMode: Listen-only mode for monitoring without transmission
     *          FilteredMode: Hardware filtering enabled to reduce CPU load
     */
    enum OperatingMode {
        PassThroughMode,    ///< Forward all frames without filtering or processing
        NormalMode,         ///< Standard CAN operation with ACK generation
        SilentMode,         ///< Listen-only mode, no ACK or error frames sent
        FilteredMode        ///< Hardware acceptance filtering enabled
    };

    /**
     * @brief Get current operating mode of CAN interface
     * 
     * @return Current OperatingMode setting
     */
    OperatingMode get_operating_mode() { return mode_; }

    /** @brief Type definition for CAN I/O control flags */
    typedef uint16_t CanIOFlags;
    /** @brief Loopback flag - frame should be echoed back to sender */
    static const CanIOFlags Loopback = 1;
    /** @brief Abort transmission on any error condition */
    static const CanIOFlags AbortOnError = 2;
    /** @brief Frame was forwarded from another CAN interface */
    static const CanIOFlags IsForwardedFrame = 4;

    /**
     * @brief Received CAN frame container with metadata
     * 
     * @details Contains a received CAN frame along with reception timestamp
     *          and processing flags for complete frame context information.
     */
    struct CanRxItem {
        uint64_t timestamp_us = 0;  ///< Reception timestamp in microseconds
        CanIOFlags flags = 0;       ///< Frame processing flags
        CANFrame frame;             ///< The received CAN frame data
    };

    /**
     * @brief Transmit CAN frame container with scheduling metadata
     * 
     * @details Contains a CAN frame for transmission along with deadline,
     *          priority information, and transmission control flags.
     *          Used for prioritized transmission queue management.
     */
    struct CanTxItem {
        uint64_t deadline = 0;      ///< Transmission deadline in microseconds
        CANFrame frame;             ///< The CAN frame to transmit
        uint32_t index = 0;         ///< Queue index for priority ordering
        bool loopback:1;            ///< Echo frame back to sender
        bool abort_on_error:1;      ///< Abort transmission on error
        bool aborted:1;             ///< Transmission was aborted
        bool pushed:1;              ///< Frame pushed to hardware queue
        bool setup:1;               ///< Frame setup completed
        bool canfd_frame:1;         ///< Frame uses CAN-FD format

        /**
         * @brief Priority comparison operator for transmission queue ordering
         * 
         * @param[in] rhs Reference transmission item for comparison
         * @return true if this item should be transmitted after rhs
         * 
         * @details Implements CAN arbitration-based priority ordering:
         *          1. Higher CAN priority frames transmitted first
         *          2. For equal priority frames, higher index transmitted last (FIFO)
         */
        bool operator<(const CanTxItem& rhs) const
        {
            if (frame.priorityLowerThan(rhs.frame)) {
                return true;
            }
            if (frame.priorityHigherThan(rhs.frame)) {
                return false;
            }
            return index > rhs.index;
        }
    };

    /**
     * @brief Hardware acceptance filter configuration
     * 
     * @details Defines a single hardware filter for CAN frame acceptance.
     *          Only frames matching (frame_id & mask) == (id & mask) will
     *          be received by the interface, reducing CPU interrupt load.
     * 
     * @note Hardware filters are limited in number - check getNumFilters()
     *       for available filter count on specific hardware platforms.
     */
    struct CanFilterConfig {
        uint32_t id = 0;    ///< Filter ID value (with format flags if needed)
        uint32_t mask = 0;  ///< Filter mask (1 bits must match, 0 bits ignored)

        /**
         * @brief Equality comparison for filter configurations
         * 
         * @param[in] rhs Reference filter configuration
         * @return true if both filters have identical ID and mask values
         */
        bool operator==(const CanFilterConfig& rhs) const
        {
            return rhs.id == id && rhs.mask == mask;
        }
    };

    /**
     * @brief Initialize CAN interface with CAN-FD support
     * 
     * @param[in] bitrate     Classical CAN bit rate in bits per second (typically 125k-1M)
     * @param[in] fdbitrate   CAN-FD data phase bit rate in bits per second (up to 8M)
     * @param[in] mode        Operating mode for interface behavior control
     * @return true if initialization successful, false on hardware error
     * 
     * @note Default implementation falls back to classic CAN initialization.
     *       Platforms supporting CAN-FD should override this method.
     */
    virtual bool init(const uint32_t bitrate, const uint32_t fdbitrate, const OperatingMode mode) {
        return init(bitrate, mode);
    }

    /**
     * @brief Initialize CAN interface with hardware configuration
     * 
     * @param[in] bitrate CAN bit rate in bits per second (e.g., 125000, 250000, 500000, 1000000)
     * @param[in] mode    Operating mode controlling interface behavior
     * @return true if initialization successful, false on hardware failure
     * 
     * @details Configures CAN controller hardware including:
     *          - Bit timing parameters for specified bitrate
     *          - Operating mode (normal, silent, filtered, etc.)
     *          - Hardware acceptance filters if supported
     *          - Interrupt configuration for frame reception
     * 
     * @note This is a pure virtual method that must be implemented by
     *       platform-specific CAN drivers. Call before any other operations.
     * 
     * @warning Interface must be successfully initialized before frame
     *          transmission or reception operations will function.
     */
    virtual bool init(const uint32_t bitrate, const OperatingMode mode) = 0;

    /**
     * @brief Check buffer availability and wait for I/O events
     * 
     * @param[in,out] read_select  Input: true to check/wait for RX data
     *                            Output: true if RX data available
     * @param[in,out] write_select Input: true to check/wait for TX space
     *                            Output: true if TX space available
     * @param[in] pending_tx      Optional frame to check transmission feasibility
     * @param[in] timeout         Maximum wait time in microseconds
     * @return true if requested event occurred within timeout, false if timed out
     * 
     * @details This method provides non-blocking status check and blocking wait
     *          functionality for CAN I/O events. It immediately updates the
     *          select flags with current buffer status, then optionally waits
     *          for the requested events to occur.
     * 
     * @note Default implementation returns false (not supported). Override
     *       in platform-specific drivers for event-driven operation.
     */
    virtual bool select(bool &read_select, bool &write_select,
                        const CANFrame* const pending_tx, uint64_t timeout)
    {
        return false;
    }

    /**
     * @brief Set binary semaphore for asynchronous event notification
     * 
     * @param[in] sem_handle Pointer to binary semaphore for event signaling
     * @return true if event handle successfully registered, false if not supported
     * 
     * @details Registers a binary semaphore that will be signaled when CAN
     *          events occur (frame reception, transmission completion, errors).
     *          Enables efficient event-driven CAN processing without polling.
     * 
     * @note Default implementation returns true (no-op). Platform-specific
     *       drivers should override to provide actual event signaling.
     */
    virtual bool set_event_handle(AP_HAL::BinarySemaphore *sem_handle)
    {
        return true;
    }

    /**
     * @brief Queue CAN frame for transmission
     * 
     * @param[in] frame        CAN frame to transmit
     * @param[in] tx_deadline  Transmission deadline in microseconds (0 = no deadline)
     * @param[in] flags        Transmission control flags (Loopback, AbortOnError)
     * @return 1 if successfully queued, 0 if no buffer space, negative on error
     * 
     * @details Queues frame for hardware transmission with priority-based ordering.
     *          Frames with higher CAN arbitration priority (lower ID) are transmitted
     *          first. Deadline enforcement depends on hardware capabilities.
     * 
     * @note This method is implemented in child classes. Base class provides
     *       common frame validation and queue management logic.
     * 
     * @warning Frame transmission is not guaranteed - check return value and
     *          monitor transmission completion through event mechanisms.
     */
    virtual int16_t send(const CANFrame& frame, uint64_t tx_deadline, CanIOFlags flags);

    /**
     * @brief Receive CAN frame from hardware buffer (non-blocking)
     * 
     * @param[out] out_frame         Received CAN frame data
     * @param[out] out_ts_monotonic  Frame reception timestamp in microseconds
     * @param[out] out_flags         Reception flags and processing information
     * @return 1 if frame received, 0 if no frame available, negative on error
     * 
     * @details Retrieves the oldest frame from the reception buffer with complete
     *          metadata including precise timestamp and processing flags. This
     *          method never blocks - returns immediately with status.
     * 
     * @note This method is implemented in child classes with platform-specific
     *       buffer management and timestamp capture mechanisms.
     * 
     * @warning Reception buffer overflow may cause frame loss - monitor buffer
     *          levels and process frames promptly to prevent data loss.
     */
    virtual int16_t receive(CANFrame& out_frame, uint64_t& out_ts_monotonic, CanIOFlags& out_flags);

    /**
     * @brief Configure hardware acceptance filters
     * 
     * @param[in] filter_configs Array of filter configurations to apply
     * @param[in] num_configs   Number of filters in the array
     * @return true if filters successfully configured, false on error
     * 
     * @details Programs hardware acceptance filters to reduce CPU load by
     *          rejecting unwanted frames at the hardware level. Only frames
     *          matching the configured ID/mask combinations will generate
     *          reception interrupts and be placed in the receive buffer.
     * 
     * @note Hardware filter support varies by platform. Check getNumFilters()
     *       for available filter count. Default implementation returns false.
     * 
     * @warning Improper filter configuration may block reception of expected
     *          frames. Ensure filter masks accommodate all required frame IDs.
     */
    virtual bool configureFilters(const CanFilterConfig* filter_configs, uint16_t num_configs)
    {
        return 0;
    }

    /**
     * @brief Get number of available hardware acceptance filters
     * 
     * @return Number of hardware filters supported by this interface
     * 
     * @details Different CAN hardware implementations support varying numbers
     *          of acceptance filters. This method returns the maximum number
     *          of filter configurations that can be applied simultaneously.
     * 
     * @note Default implementation returns 0 (no hardware filtering).
     *       Platform-specific drivers override with actual hardware capabilities.
     */
    virtual uint16_t getNumFilters() const
    {
        return 0;
    }

    /**
     * @brief Get cumulative error count for this CAN interface
     * 
     * @return Total number of CAN errors detected since initialization
     * 
     * @details Returns cumulative count of all CAN protocol errors including:
     *          - Bit errors, stuff errors, CRC errors
     *          - Form errors and acknowledgment errors
     *          - Bus-off recovery events
     * 
     * @note Error counting behavior varies by hardware. Some platforms may
     *       reset counts periodically or implement weighted error algorithms.
     */
    virtual uint32_t getErrorCount() const
    {
        return 0;
    }

    /**
     * @brief Comprehensive CAN bus statistics structure
     * 
     * @details Contains detailed statistics for CAN interface performance
     *          monitoring, error tracking, and bus health assessment.
     *          Statistics are cumulative since interface initialization.
     */
    typedef struct {
        uint32_t tx_requests;      ///< Total transmission requests received
        uint32_t tx_rejected;      ///< Transmissions rejected due to validation errors  
        uint32_t tx_overflow;      ///< Transmissions dropped due to full buffers
        uint32_t tx_success;       ///< Successfully transmitted frames
        uint32_t tx_timedout;      ///< Transmissions that exceeded deadline
        uint32_t tx_abort;         ///< Transmissions aborted due to errors
        uint32_t rx_received;      ///< Total frames successfully received
        uint32_t rx_overflow;      ///< Frames lost due to full receive buffers
        uint32_t rx_errors;        ///< Frames received with protocol errors
        uint32_t num_busoff_err;   ///< Number of bus-off error states entered
        uint64_t last_transmit_us; ///< Timestamp of most recent transmission
    } bus_stats_t;

#if !defined(HAL_BOOTLOADER_BUILD)
    /**
     * @brief Get human-readable interface status information
     * 
     * @param[out] str ExpandingString to receive formatted status information
     * 
     * @details Appends detailed interface status including configuration,
     *          performance statistics, error counts, and hardware state
     *          information in human-readable format for debugging.
     * 
     * @note Not available in bootloader builds due to code size constraints.
     *       Default implementation provides no output - override in drivers.
     */
    virtual void get_stats(ExpandingString &str) {}

    /**
     * @brief Get bus statistics structure for data logging
     * 
     * @return Pointer to current statistics structure, nullptr if unavailable
     * 
     * @details Returns pointer to internal statistics structure for efficient
     *          access by logging systems. Statistics are updated continuously
     *          during interface operation.
     * 
     * @note Not available in bootloader builds. Statistics collection may
     *       be disabled on resource-constrained platforms - check return value.
     * 
     * @warning Returned pointer may become invalid after interface reconfiguration.
     *          Copy data if long-term storage is required.
     */
    virtual const bus_stats_t *get_statistics(void) const { return nullptr; };
#endif

    /**
     * @brief Check if interface is in bus-off error state
     * 
     * @return true if bus-off condition exists and has not been cleared
     * 
     * @details Bus-off is a serious error condition where the CAN controller
     *          has detected excessive errors and stopped participating in bus
     *          communication. Recovery typically requires interface reset.
     * 
     * @warning Bus-off condition prevents all frame transmission and reception.
     *          Monitor this status and implement recovery procedures for
     *          mission-critical applications.
     */
    virtual bool is_busoff() const
    {
        return false;
    }

    /**
     * @brief Flush all pending transmissions (testing only)
     * 
     * @warning This method is intended only for testing and debugging.
     *          Do not use in normal operational code as it may cause
     *          frame loss and protocol violations.
     * 
     * @note Default implementation is no-op. Override in test-enabled drivers.
     */
    virtual void flush_tx() {}
    
    /**
     * @brief Clear receive buffer (testing only)
     * 
     * @warning This method is intended only for testing and debugging.
     *          Do not use in normal operational code as it will cause
     *          data loss and may disrupt communication protocols.
     * 
     * @note Default implementation is no-op. Override in test-enabled drivers.
     */
    virtual void clear_rx() {}

    /**
     * @brief Check if interface has been successfully initialized
     * 
     * @return true if init() was called and completed successfully
     * 
     * @details This method verifies that the CAN interface has been properly
     *          initialized and is ready for frame transmission and reception.
     *          All other interface operations require successful initialization.
     * 
     * @note This is a pure virtual method that must be implemented by
     *       platform-specific drivers to track initialization state.
     */
    virtual bool is_initialized() const = 0;

    /** @brief Frame callback function type definition */
    FUNCTOR_TYPEDEF(FrameCb, void, uint8_t, const AP_HAL::CANFrame &, CanIOFlags);

    /**
     * @brief Register callback function for frame reception events
     * 
     * @param[in] cb     Callback function to register for frame notifications
     * @param[out] cb_id Unique callback ID assigned for this registration
     * @return true if callback successfully registered, false if no slots available
     * 
     * @details Registers a callback function that will be invoked whenever a CAN
     *          frame is received by this interface. Callback receives interface
     *          number, frame data, and processing flags.
     * 
     * @note Maximum of 3 callbacks can be registered per interface. Registration
     *       fails if all callback slots are occupied.
     * 
     * @warning Callbacks are executed in interrupt context - keep processing
     *          minimal and avoid blocking operations to prevent bus timing issues.
     */
    virtual bool register_frame_callback(FrameCb cb, uint8_t &cb_id);
    
    /**
     * @brief Unregister previously registered frame callback
     * 
     * @param[in] cb_id Callback ID returned by register_frame_callback()
     * 
     * @details Removes callback function from the notification list using the
     *          ID returned during registration. Invalid IDs are ignored.
     * 
     * @note Safe to call with invalid callback IDs - method will silently ignore
     *       unregistered or already-removed callback identifiers.
     */
    virtual void unregister_frame_callback(uint8_t cb_id);

protected:
    /**
     * @brief Get interface number for this CAN instance
     * 
     * @return Interface number (0-based index)
     * 
     * @details Returns the hardware interface number for this CAN instance,
     *          used for callback identification and logging purposes.
     *          Must be implemented by platform-specific drivers.
     */
    virtual int8_t get_iface_num() const = 0;
    
    /**
     * @brief Add received frame to internal processing queue
     * 
     * @param[in] rx_item Complete received frame with metadata
     * @return true if frame successfully queued, false if buffer full
     * 
     * @details Internal method for driver implementations to queue received
     *          frames for upper-layer processing. Handles buffer management
     *          and overflow detection.
     * 
     * @note This method is called from interrupt context - implementations
     *       must be interrupt-safe and avoid blocking operations.
     */
    virtual bool add_to_rx_queue(const CanRxItem &rx_item) = 0;

    /**
     * @brief Frame callback management structure
     * 
     * @details Contains synchronization primitive and callback function array
     *          for managing frame reception notifications. Callback array
     *          supports up to 3 simultaneous registrations per interface.
     * 
     * @note Semaphore not available in bootloader builds due to size constraints.
     *       Callback limit prevents memory exhaustion on resource-constrained systems.
     */
    struct {
#ifndef HAL_BOOTLOADER_BUILD
        HAL_Semaphore sem;          ///< Synchronization for callback operations
#endif
        FrameCb cb[3];              ///< Callback function array (max 3 callbacks)
    } callbacks;

    /** @brief Configured bit rate in bits per second */
    uint32_t bitrate_;
    /** @brief Current operating mode of the interface */
    OperatingMode mode_;
};
