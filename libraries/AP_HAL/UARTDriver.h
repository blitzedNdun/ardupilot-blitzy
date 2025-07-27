#pragma once

#include <stdint.h>

#include "AP_HAL_Namespace.h"
#include "utility/BetterStream.h"
#include <AP_Logger/AP_Logger_config.h>

#ifndef HAL_UART_STATS_ENABLED
#define HAL_UART_STATS_ENABLED AP_HAL_UARTDRIVER_ENABLED
#endif

#ifndef AP_UART_MONITOR_ENABLED
#define AP_UART_MONITOR_ENABLED 0
#endif

class ExpandingString;
class ByteBuffer;

/**
 * @class AP_HAL::UARTDriver
 * @brief Hardware abstraction layer for UART/serial communication interfaces
 * 
 * @details The UARTDriver class provides a unified interface for serial communication
 *          across different hardware platforms in the ArduPilot ecosystem. This abstraction
 *          enables consistent serial I/O operations regardless of the underlying hardware
 *          implementation (ChibiOS, Linux, SITL, etc.).
 * 
 *          Key features include:
 *          - Thread-safe port locking for exclusive access
 *          - Configurable baud rates, parity, stop bits, and flow control
 *          - Buffered and unbuffered write operations
 *          - Hardware flow control support (RTS/CTS)
 *          - DMA optimization capabilities
 *          - Real-time timing constraints for packet reception
 *          - Comprehensive statistics tracking for performance monitoring
 * 
 * @note    This is a pure virtual class that must be implemented by hardware-specific backends.
 *          All concrete implementations must provide the protected _begin(), _write(), _read(),
 *          _end(), _flush(), _available(), and _discard_input() methods.
 * 
 * @warning UART operations are not inherently thread-safe. Use the lock_port() mechanism
 *          for multi-threaded access or when atomic operations are required across multiple
 *          method calls.
 * 
 * @example Basic UART initialization and usage:
 * @code
 * // Initialize UART at 57600 baud with default buffer sizes
 * hal.uartA->begin(57600);
 * 
 * // Send a string message
 * hal.uartA->printf("System status: %d\n", status_code);
 * 
 * // Read incoming data with timeout
 * uint8_t buffer[64];
 * if (hal.uartA->wait_timeout(10, 1000)) {  // Wait for 10 bytes, 1 second timeout
 *     ssize_t bytes_read = hal.uartA->read(buffer, sizeof(buffer));
 *     if (bytes_read > 0) {
 *         // Process received data
 *     }
 * }
 * 
 * // Configure for exclusive access (thread-safe operations)
 * uint32_t write_key = 0x12345678;
 * uint32_t read_key = 0x87654321;
 * if (hal.uartA->lock_port(write_key, read_key)) {
 *     hal.uartA->write_locked((uint8_t*)"Critical data", 13, write_key);
 *     hal.uartA->lock_port(0, 0);  // Unlock port
 * }
 * @endcode
 * 
 * @see BetterStream Base stream interface providing printf() and basic I/O methods
 * @see AP_SerialManager Central management of all serial ports in the system
 */
class AP_HAL::UARTDriver : public AP_HAL::BetterStream {
public:
    /**
     * @brief Default constructor for UARTDriver
     * 
     * @details Initializes the UART driver instance with default values.
     *          The port is not configured for communication until begin() is called.
     */
    UARTDriver() {}
    
    /* Do not allow copies */
    CLASS_NO_COPY(UARTDriver);

    /**
     * @brief Initialize UART communication with specified baud rate
     * 
     * @details Configures the UART port for communication using default buffer sizes.
     *          This method performs hardware initialization and allocates buffers for
     *          transmit and receive operations. The actual buffer sizes are determined
     *          by the hardware-specific backend implementation.
     * 
     * @param[in] baud Baud rate in bits per second (e.g., 9600, 57600, 115200)
     *                 Valid range: typically 1200-4000000 depending on hardware
     * 
     * @note This method is not thread-safe. Ensure exclusive access during initialization.
     * @note Calling begin() multiple times will reinitialize the port with new settings.
     * 
     * @warning Some hardware implementations may have minimum/maximum baud rate limitations.
     *          Check hardware documentation for platform-specific constraints.
     * 
     * @see begin(uint32_t, uint16_t, uint16_t) For custom buffer size control
     * @see is_initialized() To verify successful initialization
     */
    void begin(uint32_t baud);

    /**
     * @brief Initialize UART with custom transmit and receive buffer sizes
     * 
     * @details Configures the UART port with explicit buffer size requirements.
     *          Larger buffers improve performance for high-throughput applications
     *          but consume more memory. The actual allocated buffer sizes may be
     *          rounded up to hardware-optimal values by the backend implementation.
     * 
     * @param[in] baud     Baud rate in bits per second (1200-4000000 typical range)
     * @param[in] rxSpace  Minimum receive buffer size in bytes (16-8192 typical range)
     * @param[in] txSpace  Minimum transmit buffer size in bytes (16-8192 typical range)
     * 
     * @note Buffer sizes are treated as minimum requirements. Actual allocated sizes
     *       may be larger based on hardware constraints and memory alignment.
     * 
     * @warning Large buffer sizes may exceed available memory on resource-constrained
     *          platforms. Monitor memory usage during system initialization.
     * 
     * @example High-throughput telemetry configuration:
     * @code
     * // Configure for high-speed telemetry with large buffers
     * hal.uartA->begin(921600, 2048, 1024);  // 921600 baud, 2KB RX, 1KB TX
     * 
     * if (hal.uartA->is_initialized()) {
     *     // Port ready for high-throughput operations
     * }
     * @endcode
     */
    void begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace);

    /**
     * @brief Initialize UART for locked port operations
     * 
     * @details Initializes the UART when the port is already write-locked for exclusive
     *          access. This method enables initialization within a locked context without
     *          requiring unlock/relock sequences that could introduce race conditions.
     * 
     * @param[in] baud       Baud rate in bits per second
     * @param[in] rxSpace    Minimum receive buffer size in bytes
     * @param[in] txSpace    Minimum transmit buffer size in bytes  
     * @param[in] write_key  Valid write key from previous lock_port() call
     * 
     * @note This method does NOT lock the port - it assumes the port is already locked
     *       with the provided write_key. The lock must be acquired separately.
     * 
     * @warning If write_key is invalid or the port is not properly locked, behavior
     *          is undefined and may result in initialization failure.
     * 
     * @see lock_port() For acquiring exclusive port access
     * @see begin(uint32_t, uint16_t, uint16_t) For standard initialization
     * 
     * @example Thread-safe initialization sequence:
     * @code
     * uint32_t write_key = 0x12345678;
     * uint32_t read_key = 0x87654321;
     * 
     * if (hal.uartB->lock_port(write_key, read_key)) {
     *     hal.uartB->begin_locked(115200, 512, 256, write_key);
     *     
     *     // Perform locked operations...
     *     hal.uartB->write_locked(init_data, sizeof(init_data), write_key);
     *     
     *     hal.uartB->lock_port(0, 0);  // Release lock
     * }
     * @endcode
     */
    void begin_locked(uint32_t baud, uint16_t rxSpace, uint16_t txSpace, uint32_t write_key);

    /**
     * @brief Write a single byte to the UART transmit buffer
     * 
     * @details Adds a single byte to the transmit buffer for asynchronous transmission.
     *          The byte is queued for transmission and actual hardware transmission
     *          occurs based on baud rate and buffer availability.
     * 
     * @param[in] c Byte value to transmit (0-255)
     * 
     * @return Number of bytes written (0 or 1)
     * @retval 1 Byte successfully queued for transmission
     * @retval 0 Transmit buffer full or port not initialized
     * 
     * @note This method uses buffered transmission for optimal performance.
     *       Use flush() to force immediate transmission of queued data.
     * 
     * @warning If the transmit buffer is full, the byte will be discarded.
     *          Check return value or use txspace() to verify buffer availability.
     */
    size_t write(uint8_t c) override;
    
    /**
     * @brief Write multiple bytes to the UART transmit buffer
     * 
     * @details Queues multiple bytes for transmission using buffered I/O for optimal
     *          performance. The method attempts to write all requested bytes but may
     *          write fewer if the transmit buffer becomes full.
     * 
     * @param[in] buffer Pointer to data buffer containing bytes to transmit
     * @param[in] size   Number of bytes to write from buffer
     * 
     * @return Number of bytes actually written to transmit buffer (0 to size)
     * 
     * @note Partial writes may occur if the transmit buffer fills during the operation.
     *       The caller should check the return value and handle partial writes appropriately.
     * 
     * @warning The buffer pointer must remain valid until this method returns.
     *          Do not pass stack-allocated buffers from interrupt context.
     * 
     * @example Reliable multi-byte transmission:
     * @code
     * uint8_t data[] = {0x01, 0x02, 0x03, 0x04};
     * size_t bytes_written = 0;
     * size_t total_bytes = sizeof(data);
     * 
     * while (bytes_written < total_bytes) {
     *     size_t written = hal.uartA->write(&data[bytes_written], 
     *                                       total_bytes - bytes_written);
     *     bytes_written += written;
     *     
     *     if (written == 0) {
     *         // Buffer full, wait or handle error
     *         hal.scheduler->delay(1);
     *     }
     * }
     * @endcode
     */
    size_t write(const uint8_t *buffer, size_t size) override;
    
    /**
     * @brief Write a null-terminated string to the UART
     * 
     * @details Convenience method for transmitting null-terminated C strings.
     *          The string length is calculated automatically and the null terminator
     *          is not transmitted.
     * 
     * @param[in] str Pointer to null-terminated C string
     * 
     * @return Number of characters written (excluding null terminator)
     * 
     * @note This is equivalent to write((uint8_t*)str, strlen(str))
     * 
     * @warning The string pointer must remain valid during transmission.
     *          String length should not exceed available transmit buffer space.
     */
    size_t write(const char *str) override;

    /**
     * @brief Read a single byte from the UART receive buffer
     * 
     * @details Retrieves one byte from the receive buffer if available.
     *          This method does not block and returns immediately.
     * 
     * @return Received byte value or -1 if no data available
     * @retval 0-255 Valid received byte value
     * @retval -1    No data available in receive buffer
     * 
     * @note Use available() to check for pending data before calling this method
     *       to avoid unnecessary polling.
     * 
     * @see available() Check number of bytes available for reading
     */
    int16_t read(void) override;
    
    /**
     * @brief Read a single byte with boolean success indication
     * 
     * @details Attempts to read one byte from the receive buffer and indicates
     *          success through the return value. The received byte is stored
     *          in the reference parameter.
     * 
     * @param[out] b Reference to byte variable for storing received data
     * 
     * @return Success status of read operation
     * @retval true  Byte successfully read and stored in 'b'
     * @retval false No data available in receive buffer
     * 
     * @note This method is preferred over read(void) when distinguishing between
     *       received zero bytes and no data available is important.
     * 
     * @warning The parameter 'b' is only valid when the method returns true.
     */
    bool read(uint8_t &b) override WARN_IF_UNUSED;
    
    /**
     * @brief Read multiple bytes from the UART receive buffer
     * 
     * @details Reads up to 'count' bytes from the receive buffer into the provided
     *          buffer. The method returns the actual number of bytes read, which
     *          may be less than requested if insufficient data is available.
     * 
     * @param[out] buffer Pointer to destination buffer for received data
     * @param[in]  count  Maximum number of bytes to read
     * 
     * @return Number of bytes actually read
     * @retval >0  Number of bytes successfully read
     * @retval 0   No data available
     * @retval -1  Error condition (e.g., port locked with wrong key)
     * 
     * @warning The buffer must be large enough to hold 'count' bytes.
     *          Ensure buffer remains valid until method returns.
     * 
     * @example Packet-based protocol implementation:
     * @code
     * uint8_t packet_buffer[64];
     * 
     * // Wait for minimum packet size
     * if (hal.uartA->available() >= 8) {
     *     ssize_t bytes_read = hal.uartA->read(packet_buffer, sizeof(packet_buffer));
     *     
     *     if (bytes_read > 0) {
     *         process_packet(packet_buffer, bytes_read);
     *     }
     * }
     * @endcode
     */
    ssize_t read(uint8_t *buffer, uint16_t count) override;
    
    /**
     * @brief Terminate UART communication and free resources
     * 
     * @details Stops UART communication, flushes any pending data, and releases
     *          allocated buffers and hardware resources. After calling this method,
     *          the port must be reinitialized with begin() before use.
     * 
     * @note Any pending transmit data will be flushed before termination.
     *       Receive buffer contents will be discarded.
     * 
     * @warning Calling end() while other threads are accessing the port may result
     *          in undefined behavior. Ensure exclusive access before termination.
     * 
     * @see begin() To reinitialize the port after termination
     */
    void end();
    
    /**
     * @brief Force transmission of all buffered data
     * 
     * @details Blocks until all data in the transmit buffer has been sent to the
     *          hardware UART. This ensures data integrity when timing is critical
     *          or before system shutdown/sleep operations.
     * 
     * @note This method may block for several milliseconds depending on baud rate
     *       and the amount of buffered data.
     * 
     * @warning Do not call from interrupt context or time-critical code paths.
     *          Consider using tx_pending() for non-blocking status checks.
     * 
     * @see tx_pending() Non-blocking check for pending transmission
     */
    void flush();

    /**
     * @brief Check if UART port is properly initialized
     * 
     * @details Verifies that the UART hardware and software components are
     *          successfully initialized and ready for communication operations.
     * 
     * @return Initialization status
     * @retval true  Port is initialized and ready for use
     * @retval false Port is not initialized or initialization failed
     * 
     * @note This should be checked after begin() to verify successful initialization.
     *       Some hardware failures may not be detected until actual I/O operations.
     */
    virtual bool is_initialized() = 0;
    
    /**
     * @brief Check if data is pending transmission
     * 
     * @details Non-blocking check to determine if there is data queued in the
     *          transmit buffer waiting to be sent. Useful for timing-sensitive
     *          operations and flow control decisions.
     * 
     * @return Transmission status
     * @retval true  Data is pending transmission in buffer or hardware FIFO
     * @retval false No data pending, transmission complete
     * 
     * @note This method returns immediately and does not affect ongoing transmission.
     *       Use flush() if you need to wait for transmission completion.
     * 
     * @see flush() Block until transmission complete
     * @see txspace() Check available transmit buffer space
     */
    virtual bool tx_pending() = 0;

    /**
     * @brief Lock port for exclusive access with read/write keys
     * 
     * @details Provides thread-safe exclusive access to the UART port using cryptographic-style
     *          keys. Once locked, only operations with matching keys will succeed, preventing
     *          race conditions and ensuring atomic sequences of operations across multiple
     *          method calls.
     * 
     * @param[in] write_key Unique key for write operations (use 0 to unlock write access)
     * @param[in] read_key  Unique key for read operations (use 0 to unlock read access)
     * 
     * @return Lock acquisition status
     * @retval true  Port successfully locked with provided keys
     * @retval false Port already locked or lock acquisition failed
     * 
     * @note Lock keys should be unique, non-zero values. Using 0 for both keys unlocks the port.
     *       Separate read and write keys allow independent control of access permissions.
     * 
     * @warning Choose keys carefully to avoid conflicts with other code modules.
     *          Lost keys cannot be recovered - the entire system may need restart.
     * 
     * @example Thread-safe critical section:
     * @code
     * uint32_t my_write_key = 0xDEADBEEF;
     * uint32_t my_read_key = 0xCAFEBABE;
     * 
     * if (hal.uartA->lock_port(my_write_key, my_read_key)) {
     *     // Port is now exclusively locked
     *     hal.uartA->write_locked(cmd_data, cmd_size, my_write_key);
     *     
     *     // Wait for and read response atomically
     *     if (hal.uartA->wait_timeout(expected_bytes, 1000)) {
     *         hal.uartA->read_locked(response_buf, sizeof(response_buf), my_read_key);
     *     }
     *     
     *     // Always unlock when done
     *     hal.uartA->lock_port(0, 0);
     * } else {
     *     // Port busy - handle error or retry
     * }
     * @endcode
     * 
     * @see write_locked() Write data with key verification
     * @see read_locked() Read data with key verification
     * @see is_write_locked() Check current lock status
     */
    bool lock_port(uint32_t write_key, uint32_t read_key);

    /**
     * @brief Get number of bytes available for reading
     * 
     * @details Returns the number of bytes currently in the receive buffer that
     *          can be read immediately without blocking. This count includes data
     *          in both software buffers and hardware FIFOs.
     * 
     * @return Number of bytes available for immediate reading
     * 
     * @note The returned count may change between the call and subsequent read
     *       operations due to ongoing data reception from the hardware.
     * 
     * @see available_locked() Check availability with locked port access
     */
    uint32_t available() override;
    
    /**
     * @brief Get bytes available for reading with key verification
     * 
     * @details Returns available byte count for locked ports. If the port is locked
     *          and the provided key doesn't match the read key, returns 0 to prevent
     *          unauthorized access to buffer status information.
     * 
     * @param[in] key Read key for locked port access
     * 
     * @return Number of bytes available for reading
     * @retval >0 Number of bytes available (port unlocked or key valid)
     * @retval 0  No data available OR invalid key for locked port
     * 
     * @note This method provides the same information as available() but respects
     *       port locking for secure operation.
     * 
     * @warning Cannot distinguish between "no data" and "invalid key" from return value.
     *          Use is_write_locked() to check lock status if needed.
     */
    uint32_t available_locked(uint32_t key);

    /**
     * @brief Discard all pending input data
     * 
     * @details Clears the receive buffer of all pending data. Useful for
     *          protocol synchronization and error recovery when stale data
     *          needs to be discarded before starting fresh communication.
     * 
     * @return Operation success status
     * @retval true  Input buffer successfully cleared
     * @retval false Operation failed (e.g., port locked)
     * 
     * @note This operation affects only buffered data, not data currently
     *       being received by hardware.
     * 
     * @warning Discarded data cannot be recovered. Ensure this operation
     *          is appropriate for your protocol requirements.
     */
    bool discard_input() override;

    /**
     * @brief Write data to locked port with key verification
     * 
     * @details Secure write operation that requires a valid write key for locked ports.
     *          This ensures only authorized code can transmit data, preventing
     *          interference in critical communication sequences.
     * 
     * @param[in] buffer Pointer to data buffer for transmission
     * @param[in] size   Number of bytes to write from buffer
     * @param[in] key    Write key for locked port access
     * 
     * @return Number of bytes actually written
     * @retval >0 Number of bytes successfully written to transmit buffer
     * @retval 0  Write failed (buffer full, port locked with wrong key, or error)
     * 
     * @note If the port is unlocked, the key parameter is ignored and the write
     *       proceeds normally. If locked, the key must exactly match the write key
     *       provided to lock_port().
     * 
     * @warning Invalid keys result in complete write failure with no partial writes.
     *          Data is silently discarded for security reasons.
     * 
     * @example Secure command transmission:
     * @code
     * uint32_t secure_key = 0x12345678;
     * uint8_t command[] = {0xA5, 0x5A, 0x01, 0x02, 0x03};
     * 
     * if (hal.uartB->lock_port(secure_key, 0)) {
     *     size_t written = hal.uartB->write_locked(command, sizeof(command), secure_key);
     *     
     *     if (written == sizeof(command)) {
     *         // Command sent successfully
     *     } else {
     *         // Handle partial write or key error
     *     }
     *     
     *     hal.uartB->lock_port(0, 0);  // Unlock
     * }
     * @endcode
     * 
     * @see lock_port() Acquire exclusive write access
     * @see write() Standard unlocked write operation
     */
    size_t write_locked(const uint8_t *buffer, size_t size, uint32_t key);

    /**
     * @brief Read data from locked port with key verification
     * 
     * @details Secure read operation that requires a valid read key for locked ports.
     *          Provides controlled access to received data in multi-threaded or
     *          security-sensitive environments.
     * 
     * @param[out] buf   Destination buffer for received data
     * @param[in]  count Maximum number of bytes to read
     * @param[in]  key   Read key for locked port access
     * 
     * @return Number of bytes actually read or error code
     * @retval >0 Number of bytes successfully read
     * @retval 0  No data available
     * @retval -1 Read failed (port locked with invalid key)
     * 
     * @note Unlike write_locked(), this method uses -1 to explicitly indicate
     *       authentication failure, allowing distinction from "no data available".
     * 
     * @warning Buffer must be large enough to hold 'count' bytes. Invalid keys
     *          result in immediate failure with no data transfer.
     * 
     * @example Secure response reading:
     * @code
     * uint32_t read_key = 0x87654321;
     * uint8_t response[32];
     * 
     * // Assuming port is already locked with read_key
     * ssize_t bytes_read = hal.uartC->read_locked(response, sizeof(response), read_key);
     * 
     * if (bytes_read > 0) {
     *     // Process received data
     *     process_response(response, bytes_read);
     * } else if (bytes_read == -1) {
     *     // Key authentication failed
     *     handle_security_error();
     * }
     * // bytes_read == 0 means no data available
     * @endcode
     * 
     * @see lock_port() Acquire exclusive read access
     * @see read() Standard unlocked read operation
     */
    ssize_t read_locked(uint8_t *buf, size_t count, uint32_t key) WARN_IF_UNUSED;

    /**
     * @brief Get current parity setting
     * 
     * @details Retrieves the current parity configuration for the UART port.
     *          This is commonly used for passthrough operations where the exact
     *          serial configuration must be maintained.
     * 
     * @return Current parity setting
     * @retval 0 No parity (8N1 format)
     * @retval 1 Odd parity (8O1 format)  
     * @retval 2 Even parity (8E1 format)
     * 
     * @note The parity setting is established during port initialization
     *       and typically remains constant during operation.
     * 
     * @see configure_parity() Set parity configuration
     * @see get_usb_parity() Get parity setting for USB serial ports
     */
    uint8_t get_parity(void);
    
    /**
     * @brief Configure hardware-specific optional features
     * 
     * @details Sets various hardware options using a bitmask of Option flags.
     *          These options control advanced hardware features like line inversion,
     *          pin swapping, pull-up/pull-down resistors, and DMA usage.
     * 
     * @param[in] options Bitmask of Option enumeration values
     * 
     * @return Configuration success status
     * @retval true  All requested options successfully configured
     * @retval false Some options not supported or configuration failed
     * 
     * @note Not all options are supported on every hardware platform.
     *       Check hardware documentation for platform-specific limitations.
     * 
     * @warning Some options may conflict with each other or affect signal
     *          integrity. Test thoroughly when using advanced options.
     * 
     * @example Configure half-duplex RS-485 communication:
     * @code
     * uint16_t rs485_options = AP_HAL::UARTDriver::OPTION_HDPLEX | 
     *                          AP_HAL::UARTDriver::OPTION_PULLUP_TX;
     * 
     * if (hal.uartD->set_options(rs485_options)) {
     *     // RS-485 mode configured successfully
     *     hal.uartD->begin(115200);
     * } else {
     *     // Hardware doesn't support requested options
     * }
     * @endcode
     * 
     * @see Option Hardware option enumeration
     * @see get_options() Retrieve current option settings
     */
    virtual bool set_options(uint16_t options) { _last_options = options; return options==0; }
    
    /**
     * @brief Get current hardware option settings
     * 
     * @details Retrieves the currently configured hardware options as a bitmask.
     *          Useful for saving/restoring configurations or verifying settings.
     * 
     * @return Current option bitmask
     * 
     * @see set_options() Configure hardware options
     * @see option_is_set() Check if specific option is enabled
     */
    virtual uint16_t get_options(void) const { return _last_options; }

    /**
     * @brief Hardware-specific configuration options
     * 
     * @details Bitmask enumeration for advanced UART hardware features.
     *          These options control electrical characteristics, pin configurations,
     *          and performance optimizations specific to different hardware platforms.
     */
    enum Option {
        OPTION_RXINV              = (1U<<0),  /**< Invert RX line logic (idle low) */
        OPTION_TXINV              = (1U<<1),  /**< Invert TX line logic (idle low) */
        OPTION_HDPLEX             = (1U<<2),  /**< Half-duplex (one-wire) mode for RS-485 */
        OPTION_SWAP               = (1U<<3),  /**< Swap RX and TX pins for PCB routing */
        OPTION_PULLDOWN_RX        = (1U<<4),  /**< Apply internal pull-down to RX pin */
        OPTION_PULLUP_RX          = (1U<<5),  /**< Apply internal pull-up to RX pin */
        OPTION_PULLDOWN_TX        = (1U<<6),  /**< Apply internal pull-down to TX pin */
        OPTION_PULLUP_TX          = (1U<<7),  /**< Apply internal pull-up to TX pin */
        OPTION_NODMA_RX           = (1U<<8),  /**< Disable DMA for RX, use interrupt mode */
        OPTION_NODMA_TX           = (1U<<9),  /**< Disable DMA for TX, use interrupt mode */
        OPTION_MAVLINK_NO_FORWARD_old = (1U<<10), /**< Deprecated - moved to GCS_MAVLINK::Option */
        OPTION_NOFIFO             = (1U<<11), /**< Disable hardware FIFO buffering */
        OPTION_NOSTREAMOVERRIDE_old   = (1U<<12), /**< Deprecated - moved to GCS_MAVLINK::Option */
    };

    /**
     * @brief Check if a specific hardware option is enabled
     * 
     * @details Tests whether a particular Option flag is set in the current
     *          configuration. Useful for conditional behavior based on hardware
     *          capabilities.
     * 
     * @param[in] option Option flag to test
     * 
     * @return Option status
     * @retval true  Specified option is enabled
     * @retval false Specified option is disabled
     * 
     * @example Check for half-duplex configuration:
     * @code
     * if (hal.uartE->option_is_set(AP_HAL::UARTDriver::OPTION_HDPLEX)) {
     *     // Handle half-duplex communication protocol
     *     setup_rs485_timing();
     * }
     * @endcode
     */
    bool option_is_set(Option option) const {
        return (_last_options & (uint16_t)option) != 0;
    }


    /**
     * @brief Hardware flow control configuration modes
     * 
     * @details Enumeration of flow control options for managing data flow
     *          between UART endpoints. Flow control prevents buffer overruns
     *          by allowing receivers to signal when they cannot accept more data.
     */
    enum flow_control {
        FLOW_CONTROL_DISABLE=0, /**< No flow control - fastest but least reliable */
        FLOW_CONTROL_ENABLE=1,  /**< Standard RTS/CTS hardware flow control */
        FLOW_CONTROL_AUTO=2,    /**< Automatic flow control detection */
        FLOW_CONTROL_RTS_DE=3,  /**< RTS pin used as RS-485 driver enable */
    };
    
    /**
     * @brief Configure hardware flow control behavior
     * 
     * @details Sets the flow control mode for the UART connection. Hardware flow
     *          control uses additional pins (RTS/CTS) to manage data flow and
     *          prevent buffer overruns during high-speed communication.
     * 
     * @param[in] flow_control_setting Flow control mode from flow_control enum
     * 
     * @note Not all hardware platforms support all flow control modes.
     *       Check hardware documentation for supported configurations.
     * 
     * @warning Enabling flow control requires proper wiring of RTS/CTS lines.
     *          Incorrect wiring may cause communication failure.
     * 
     * @example Configure RTS/CTS flow control for high-speed link:
     * @code
     * hal.uartA->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_ENABLE);
     * hal.uartA->begin(921600, 4096, 4096);  // High speed with large buffers
     * 
     * if (hal.uartA->flow_control_enabled()) {
     *     // Flow control active - can safely use maximum baud rates
     * }
     * @endcode
     * 
     * @see get_flow_control() Get current flow control setting
     * @see flow_control_enabled() Check if flow control is active
     */
    virtual void set_flow_control(enum flow_control flow_control_setting) {};
    
    /**
     * @brief Get current flow control configuration
     * 
     * @details Retrieves the current flow control mode setting for the port.
     * 
     * @return Current flow control mode
     * 
     * @see set_flow_control() Configure flow control mode
     * @see flow_control_enabled() Check if flow control is currently active
     */
    virtual enum flow_control get_flow_control(void) { return FLOW_CONTROL_DISABLE; }

    /**
     * @brief Check if flow control is currently active
     * 
     * @details Determines whether flow control is enabled based on current configuration.
     *          This is a convenience method that interprets the flow_control setting.
     * 
     * @return Flow control status
     * @retval true  Flow control is active (ENABLE, AUTO, or RTS_DE modes)
     * @retval false Flow control is disabled
     * 
     * @note AUTO mode may dynamically enable/disable flow control based on
     *       runtime detection of peer capabilities.
     */
    bool flow_control_enabled() { return flow_control_enabled(get_flow_control()); }

    /**
     * @brief Configure serial parity checking
     * 
     * @details Sets the parity mode for error detection in serial communication.
     *          Parity adds an extra bit to each character for simple error detection.
     * 
     * @param[in] v Parity configuration value
     *              - 0: No parity (8N1 - most common)
     *              - 1: Odd parity (8O1)  
     *              - 2: Even parity (8E1)
     * 
     * @note Parity settings must match on both ends of the communication.
     *       Most modern protocols use no parity with higher-level error detection.
     * 
     * @warning Changing parity on an active connection will cause communication
     *          errors until both ends are reconfigured.
     * 
     * @example Configure even parity for legacy protocol:
     * @code
     * hal.uartB->configure_parity(2);  // Even parity
     * hal.uartB->begin(9600);          // 9600 8E1 format
     * @endcode
     * 
     * @see get_parity() Get current parity setting
     * @see set_stop_bits() Configure stop bit count
     */
    virtual void configure_parity(uint8_t v){};
    
    /**
     * @brief Configure number of stop bits
     * 
     * @details Sets the number of stop bits transmitted after each character.
     *          Stop bits provide timing margins and synchronization between
     *          characters in asynchronous serial communication.
     * 
     * @param[in] n Number of stop bits
     *              - 1: One stop bit (standard for most applications)
     *              - 2: Two stop bits (legacy/slow devices, improved reliability)
     * 
     * @note Stop bit configuration must match on both communication endpoints.
     *       Two stop bits provide better noise immunity at the cost of reduced
     *       throughput (approximately 10% slower).
     * 
     * @warning Invalid stop bit counts (0, >2) may cause hardware malfunction
     *          or communication failure.
     * 
     * @example Configure for legacy equipment requiring 2 stop bits:
     * @code
     * hal.uartC->set_stop_bits(2);     // Two stop bits
     * hal.uartC->configure_parity(0);  // No parity  
     * hal.uartC->begin(4800);          // 4800 8N2 format
     * @endcode
     * 
     * @see configure_parity() Set parity configuration
     */
    virtual void set_stop_bits(int n){};

    /**
     * @brief Enable/disable unbuffered write operations
     * 
     * @details Controls whether write operations bypass the internal ring buffer
     *          and write directly to the hardware UART. Unbuffered writes provide
     *          lower latency but sacrifice throughput optimization and may block
     *          the calling thread during transmission.
     * 
     * @param[in] on Enable unbuffered writes
     *               - true: Enable direct hardware writes (lower latency)
     *               - false: Use buffered writes (higher throughput)
     * 
     * @return Configuration success status
     * @retval true  Unbuffered mode successfully configured
     * @retval false Unbuffered mode not supported on this platform
     * 
     * @warning Unbuffered writes may block the calling thread until hardware
     *          transmission completes. This can disrupt real-time control loops
     *          and should be used carefully in time-critical applications.
     * 
     * @warning When DMA is enabled (default on most platforms), unbuffered writes
     *          may interfere with DMA operations, potentially causing data corruption
     *          or system instability. Consider using OPTION_NODMA_TX if unbuffered
     *          writes are required.
     * 
     * @warning Mixing buffered and unbuffered writes on the same port may result
     *          in out-of-order data transmission. Choose one mode and use consistently.
     * 
     * @note Unbuffered writes are primarily useful for low-latency protocols where
     *       deterministic timing is more important than throughput optimization.
     * 
     * @example Enable unbuffered writes for low-latency servo control:
     * @code
     * // Disable DMA first to avoid conflicts
     * hal.uartF->set_options(AP_HAL::UARTDriver::OPTION_NODMA_TX);
     * 
     * if (hal.uartF->set_unbuffered_writes(true)) {
     *     hal.uartF->begin(100000);  // High-speed servo protocol
     *     
     *     // Each write now goes directly to hardware
     *     hal.uartF->write(servo_command, command_size);  // Direct transmission
     * } else {
     *     // Platform doesn't support unbuffered writes
     *     // Use standard buffered mode with flush() for lower latency
     *     hal.uartF->write(servo_command, command_size);
     *     hal.uartF->flush();
     * }
     * @endcode
     * 
     * @see set_options() Configure DMA and other hardware options
     * @see flush() Force transmission of buffered data
     */
    virtual bool set_unbuffered_writes(bool on){ return false; };

    /**
     * @brief Wait for minimum number of bytes with timeout
     * 
     * @details Blocks until at least 'n' bytes are available for reading or
     *          the timeout expires. This is useful for packet-based protocols
     *          where a minimum amount of data must be available before processing.
     * 
     * @param[in] n          Minimum number of bytes to wait for (1-65535)
     * @param[in] timeout_ms Timeout in milliseconds (0 = no timeout)
     * 
     * @return Wait operation result
     * @retval true  At least 'n' bytes are available for reading
     * @retval false Timeout expired before sufficient data arrived
     * 
     * @note This method blocks the calling thread and should not be used in
     *       interrupt context or time-critical control loops.
     * 
     * @warning Receive timing constraints may be violated during this wait.
     *          The receive_time_constraint_us() timestamp becomes less accurate
     *          for data that arrives during the wait period.
     * 
     * @warning Long timeouts may cause watchdog timer violations in systems
     *          with aggressive watchdog monitoring. Consider using shorter
     *          timeouts with retry loops for better system responsiveness.
     * 
     * @example Packet-based protocol with fixed header size:
     * @code
     * const uint16_t PACKET_HEADER_SIZE = 8;
     * const uint32_t PACKET_TIMEOUT_MS = 100;
     * 
     * // Wait for complete packet header
     * if (hal.uartA->wait_timeout(PACKET_HEADER_SIZE, PACKET_TIMEOUT_MS)) {
     *     uint8_t header[PACKET_HEADER_SIZE];
     *     
     *     // Read header - guaranteed to succeed
     *     ssize_t bytes_read = hal.uartA->read(header, PACKET_HEADER_SIZE);
     *     
     *     // Parse header to determine payload size
     *     uint16_t payload_size = parse_packet_size(header);
     *     
     *     // Wait for payload with separate timeout
     *     if (hal.uartA->wait_timeout(payload_size, PACKET_TIMEOUT_MS)) {
     *         // Process complete packet
     *     }
     * } else {
     *     // Timeout - handle partial packet or protocol error
     *     hal.uartA->discard_input();  // Clear stale data
     * }
     * @endcode
     * 
     * @see available() Check current data availability
     * @see receive_time_constraint_us() Get timing constraints for received data
     */
    virtual bool wait_timeout(uint16_t n, uint32_t timeout_ms) { return false; }

    /**
     * @brief HAL-specific timer tick callback
     * 
     * @details Optional method that derived HAL implementations can override
     *          to perform periodic maintenance tasks. Called from the system
     *          timer interrupt or scheduler at regular intervals.
     * 
     * @note This method may be called from interrupt context depending on
     *       the HAL implementation. Keep processing minimal and avoid
     *       blocking operations.
     * 
     * @warning Do not perform long-running operations in this callback as
     *          it may interfere with real-time system requirements.
     */
    virtual void _timer_tick(void) { }

    /**
     * @brief Get timestamp constraint for received packet data
     * 
     * @details Returns an estimated timestamp in microseconds for when a packet
     *          of specified size started arriving at the UART. This provides
     *          timing information for protocols that require precise timing
     *          correlation between received data and system events.
     * 
     * @param[in] nbytes Size of the received packet in bytes
     * 
     * @return Timestamp constraint in microseconds since system boot
     * 
     * @note This is a time CONSTRAINT, not an exact timestamp. The actual
     *       packet reception started at or before this time, but could have
     *       been earlier due to system buffering.
     * 
     * @warning For transports without defined baud rates (USB, Ethernet),
     *          the timestamp accuracy may be significantly reduced. Use with
     *          caution for precise timing requirements.
     * 
     * @warning System buffer delays, interrupt latency, and DMA transfers
     *          can affect timestamp accuracy. The constraint becomes less
     *          reliable for larger packets and higher system loads.
     * 
     * @details The timestamp calculation accounts for:
     *          - Serial transmission time based on baud rate and packet size
     *          - Hardware FIFO and DMA buffer delays
     *          - System interrupt processing latency
     * 
     * @example Timestamp-sensitive GPS message processing:
     * @code
     * uint8_t gps_packet[32];
     * ssize_t bytes_received = hal.uartB->read(gps_packet, sizeof(gps_packet));
     * 
     * if (bytes_received > 0) {
     *     // Get timing constraint for this packet
     *     uint64_t receive_time = hal.uartB->receive_time_constraint_us(bytes_received);
     *     
     *     // Process GPS data with timing information
     *     process_gps_packet(gps_packet, bytes_received, receive_time);
     *     
     *     // Log timing for analysis
     *     uint64_t current_time = AP_HAL::micros64();
     *     uint64_t processing_delay = current_time - receive_time;
     *     
     *     if (processing_delay > GPS_MAX_DELAY_US) {
     *         // Warn about timing constraint violations
     *     }
     * }
     * @endcode
     * 
     * @see get_baud_rate() Get current baud rate for timing calculations
     * @see is_dma_enabled() Check DMA status affecting timing accuracy
     */
    virtual uint64_t receive_time_constraint_us(uint16_t nbytes);

    /**
     * @brief Get effective bandwidth in bytes per second
     * 
     * @details Returns the practical data throughput considering protocol
     *          overhead, flow control, and hardware limitations. This is
     *          typically lower than the raw baud rate due to framing bits
     *          and protocol overhead.
     * 
     * @return Effective bandwidth in bytes per second
     * 
     * @note Default implementation returns 5760 bytes/second (approximately
     *       57600 baud with standard 8N1 framing). Derived classes should
     *       override with actual measured or calculated values.
     * 
     * @see get_baud_rate() Get configured baud rate
     */
    virtual uint32_t bw_in_bytes_per_second() const {
        return 5760;
    }

    /**
     * @brief Get currently configured baud rate
     * 
     * @details Returns the baud rate setting established during port
     *          initialization. For variable-rate transports (USB), may
     *          return 0 or a nominal value.
     * 
     * @return Current baud rate in bits per second, or 0 if not applicable
     * 
     * @note USB serial ports may return 0 since they don't have a fixed
     *       baud rate in the traditional sense.
     * 
     * @see bw_in_bytes_per_second() Get effective data throughput
     * @see get_usb_baud() Get USB-specific baud rate setting
     */
    virtual uint32_t get_baud_rate() const { return 0; }

    /**
     * @brief Check if DMA is enabled for both transmit and receive
     * 
     * @details Indicates whether Direct Memory Access (DMA) is active for
     *          both TX and RX operations. DMA provides higher performance
     *          and lower CPU utilization but may affect timing precision.
     * 
     * @return DMA status
     * @retval true  DMA enabled for both TX and RX operations
     * @retval false DMA disabled or only partially enabled
     * 
     * @note DMA status affects the accuracy of timing constraints and
     *       the behavior of unbuffered write operations.
     * 
     * @warning DMA may introduce additional buffering delays that affect
     *          real-time performance. Consider disabling DMA (OPTION_NODMA_RX,
     *          OPTION_NODMA_TX) for time-critical applications.
     * 
     * @see set_options() Configure DMA usage
     * @see receive_time_constraint_us() Timing accuracy with DMA
     * @see set_unbuffered_writes() DMA interaction with unbuffered writes
     */
    virtual bool is_dma_enabled() const { return false; }

#if HAL_UART_STATS_ENABLED
    /**
     * @brief Statistics tracking for UART performance monitoring
     * 
     * @details Helper structure to track data usage rates and dropped packets
     *          for performance analysis and system health monitoring.
     */
    struct StatsTracker {
        /**
         * @brief Byte counter with delta calculation
         * 
         * @details Tracks cumulative byte counts and calculates changes
         *          since the last update call for rate calculations.
         */
        class ByteTracker {
        public:
            /**
             * @brief Update counter and return delta since last call
             * 
             * @param[in] bytes Current cumulative byte count
             * 
             * @return Number of bytes added since last update() call
             * 
             * @note First call after initialization returns the full count
             *       since there's no previous reference.
             */
            uint32_t update(uint32_t bytes);
        private:
            uint32_t last_bytes; /**< Previous byte count for delta calculation */
        };
        ByteTracker tx;         /**< Transmitted bytes tracker */
        ByteTracker rx;         /**< Received bytes tracker */
        ByteTracker rx_dropped; /**< Dropped receive bytes tracker */
    };

    /**
     * @brief Generate UART statistics information string
     * 
     * @details Formats comprehensive UART statistics into a human-readable
     *          string for system monitoring and diagnostics. Used by the
     *          @SYS/uarts.txt system file for runtime analysis.
     * 
     * @param[out] str     Expanding string to append statistics
     * @param[in]  stats   Statistics tracker for rate calculations  
     * @param[in]  dt_ms   Time delta in milliseconds since last call
     * 
     * @note Statistics include baud rate, buffer utilization, data rates,
     *       error counts, and hardware configuration details.
     * 
     * @see log_stats() Binary logging of statistics data
     */
    virtual void uart_info(ExpandingString &str, StatsTracker &stats, const uint32_t dt_ms) {}

#if HAL_LOGGING_ENABLED
    /**
     * @brief Log UART statistics to flight data logs
     * 
     * @details Records binary statistics data to the flight log system
     *          for post-flight analysis and long-term performance tracking.
     * 
     * @param[in] inst   UART instance number for log identification
     * @param[in] stats  Statistics tracker with current data
     * @param[in] dt_ms  Time delta in milliseconds since last log
     * 
     * @note Logged data includes data rates, buffer utilization, error
     *       counts, and timing information for detailed analysis.
     * 
     * @see uart_info() Human-readable statistics formatting
     */
    void log_stats(const uint8_t inst, StatsTracker &stats, const uint32_t dt_ms);
#endif
#endif // HAL_UART_STATS_ENABLED

    /**
     * @brief Manually control RTS (Request To Send) pin state
     * 
     * @details Provides direct software control over the RTS pin when hardware
     *          flow control is not used or when implementing custom protocols
     *          that require manual RTS control (e.g., RS-485 driver enable).
     * 
     * @param[in] high RTS pin state
     *                 - true: Set RTS high (inactive for flow control)
     *                 - false: Set RTS low (active for flow control)
     * 
     * @return Control operation success
     * @retval true  RTS pin state successfully set
     * @retval false RTS control not available on this platform
     * 
     * @note RTS pin meaning depends on the protocol:
     *       - Flow control: Low = ready to receive, High = not ready
     *       - RS-485: High = transmit enable, Low = receive enable
     * 
     * @warning Manual RTS control conflicts with automatic hardware flow control.
     *          Disable flow control before using manual RTS control.
     * 
     * @example RS-485 half-duplex communication:
     * @code
     * // Configure for manual RTS control (RS-485 driver enable)
     * hal.uartD->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
     * 
     * // Transmit phase - enable RS-485 driver
     * if (hal.uartD->set_RTS_pin(true)) {
     *     hal.uartD->write(tx_data, tx_size);
     *     hal.uartD->flush();  // Wait for transmission complete
     *     
     *     // Small delay for line settling
     *     hal.scheduler->delay_microseconds(100);
     *     
     *     // Receive phase - disable RS-485 driver  
     *     hal.uartD->set_RTS_pin(false);
     * }
     * @endcode
     * 
     * @see set_CTS_pin() Manual CTS pin control
     * @see set_flow_control() Configure automatic flow control
     */
    virtual bool set_RTS_pin(bool high) { return false; };
    
    /**
     * @brief Manually control CTS (Clear To Send) pin state
     * 
     * @details Provides direct software control over the CTS pin for custom
     *          protocols or manual flow control implementation.
     * 
     * @param[in] high CTS pin state
     *                 - true: Set CTS high (not clear to send)
     *                 - false: Set CTS low (clear to send)
     * 
     * @return Control operation success
     * @retval true  CTS pin state successfully set
     * @retval false CTS control not available on this platform
     * 
     * @note CTS control is less commonly needed than RTS control since
     *       CTS is typically an input signal from the peer device.
     * 
     * @warning Manual CTS control may interfere with automatic flow control
     *          mechanisms. Use with caution.
     * 
     * @see set_RTS_pin() Manual RTS pin control  
     * @see set_flow_control() Configure automatic flow control
     */
    virtual bool set_CTS_pin(bool high) { return false; };

    /**
     * @brief Get USB serial port baud rate setting
     * 
     * @details Returns the baud rate requested by the USB host for USB serial
     *          ports. This may differ from the actual data rate since USB
     *          doesn't have traditional baud rate limitations.
     * 
     * @return USB host requested baud rate
     * @retval 0 Not a USB port or baud rate not available
     * @retval >0 USB host requested baud rate value
     * 
     * @note USB serial implementations may use this value for protocol
     *       compatibility or timing calculations even though the physical
     *       USB connection operates at fixed high speeds.
     * 
     * @see get_baud_rate() Get configured baud rate for hardware UARTs
     * @see get_usb_parity() Get USB parity setting
     */
    virtual uint32_t get_usb_baud(void) const { return 0; }

    /**
     * @brief Get USB serial port parity setting
     * 
     * @details Returns the parity configuration requested by the USB host
     *          for USB serial ports that emulate traditional UART characteristics.
     * 
     * @return USB host requested parity setting
     * @retval 0 No parity (8N1)
     * @retval 1 Odd parity (8O1) 
     * @retval 2 Even parity (8E1)
     * 
     * @note USB serial implementations typically ignore parity since USB
     *       has built-in error detection, but this setting may be used
     *       for protocol compatibility.
     * 
     * @see get_parity() Get parity setting for hardware UARTs
     * @see get_usb_baud() Get USB baud rate setting
     */
    virtual uint8_t get_usb_parity(void) const { return parity; }

    /**
     * @brief Disable unused UART TX/RX pins
     * 
     * @details Disables the transmit and receive pins for unused UART ports
     *          to reduce power consumption and prevent electromagnetic interference.
     *          The pins may be reconfigured as GPIO or placed in high-impedance state.
     * 
     * @note This is typically called during system initialization for ports
     *       that are configured but not actively used.
     * 
     * @warning Once disabled, the UART port cannot be used for communication
     *          until reinitialized. Use only for permanently unused ports.
     * 
     * @example Disable unused telemetry port to save power:
     * @code
     * // If telemetry port not configured for use
     * if (!telemetry_enabled) {
     *     hal.uartC->disable_rxtx();  // Disable pins, reduce power
     * }
     * @endcode
     */
    virtual void disable_rxtx(void) const {}

#if AP_UART_MONITOR_ENABLED
    /**
     * @brief Enable monitoring of all UART read operations
     * 
     * @details Configures a buffer to capture copies of all data read from
     *          the UART port for debugging and analysis purposes. This is
     *          primarily used for GPS debugging in AP_Periph applications.
     * 
     * @param[in] buffer Pointer to ByteBuffer for storing monitored data
     *                   - nullptr: Disable monitoring
     *                   - Valid pointer: Enable monitoring to buffer
     * 
     * @return Monitoring configuration success
     * @retval true  Monitoring successfully configured
     * @retval false Configuration failed (should not occur in current implementation)
     * 
     * @note Monitored data is copied to the buffer in addition to normal
     *       read operations. This doubles memory usage for read data.
     * 
     * @warning Monitor buffers can consume significant memory for high-rate
     *          data streams. Ensure adequate buffer size and periodic draining.
     * 
     * @warning Monitoring adds processing overhead to every read operation.
     *          Use only for debugging and disable for production operation.
     * 
     * @example GPS debugging setup:
     * @code
     * #if AP_UART_MONITOR_ENABLED
     * static ByteBuffer gps_monitor_buffer(1024);  // 1KB debug buffer
     * 
     * // Enable GPS monitoring
     * hal.uartB->set_monitor_read_buffer(&gps_monitor_buffer);
     * 
     * // Later, retrieve and analyze monitored data
     * uint8_t debug_data[256];
     * uint32_t available = gps_monitor_buffer.available();
     * if (available > 0) {
     *     uint32_t read = gps_monitor_buffer.read(debug_data, 
     *                                           MIN(available, sizeof(debug_data)));
     *     analyze_gps_stream(debug_data, read);
     * }
     * #endif
     * @endcode
     * 
     * @see ByteBuffer Buffer implementation for monitored data storage
     */
    bool set_monitor_read_buffer(ByteBuffer *buffer) {
        _monitor_read_buffer = buffer;
        return true;
    }
#endif

    /**
     * @brief Check if port is currently write-locked
     * 
     * @details Determines whether the UART port is currently locked for
     *          exclusive write access. This is useful for coordinating
     *          access between multiple threads or code modules.
     * 
     * @return Write lock status
     * @retval true  Port is write-locked (write_key != 0)
     * @retval false Port is not write-locked (available for normal writes)
     * 
     * @note This method only checks write lock status. Read locks are
     *       tracked separately and not exposed through this interface.
     * 
     * @example Coordinated port access:
     * @code
     * if (!hal.uartA->is_write_locked()) {
     *     // Port available for normal write operations
     *     hal.uartA->printf("Status: %d\n", current_status);
     * } else {
     *     // Port locked - defer or queue message for later
     *     queue_status_message(current_status);
     * }
     * @endcode
     * 
     * @see lock_port() Acquire exclusive port access
     * @see write_locked() Write to locked port with key
     */
    bool is_write_locked(void) const {
        return lock_write_key != 0;
    }

protected:
    // Lock keys for exclusive port access
    uint32_t lock_write_key; /**< Current write lock key (0 = unlocked) */
    uint32_t lock_read_key;  /**< Current read lock key (0 = unlocked) */

    uint8_t parity; /**< Current parity setting (0=none, 1=odd, 2=even) */

    /**
     * @brief Backend port initialization method
     * 
     * @details Hardware-specific implementation of UART initialization.
     *          Must be implemented by all concrete HAL backends to configure
     *          the physical UART hardware and allocate required buffers.
     * 
     * @param[in] baud    Baud rate in bits per second
     * @param[in] rxSpace Minimum receive buffer size in bytes
     * @param[in] txSpace Minimum transmit buffer size in bytes
     * 
     * @note This method is called by the public begin() methods after
     *       validation and lock checking. Implementation should configure
     *       hardware registers, allocate buffers, and initialize state.
     * 
     * @warning Must be implemented by all derived classes. Failure to
     *          implement will result in linking errors.
     */
    virtual void _begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace) = 0;

    /**
     * @brief Backend data transmission method
     * 
     * @details Hardware-specific implementation of data transmission.
     *          Must handle buffering, DMA setup, and actual hardware
     *          data transfer according to the platform capabilities.
     * 
     * @param[in] buffer Pointer to data to transmit
     * @param[in] size   Number of bytes to transmit
     * 
     * @return Number of bytes actually queued for transmission
     * 
     * @note This method is called by public write methods after lock
     *       validation. Implementation should be thread-safe and handle
     *       partial writes gracefully.
     * 
     * @warning Buffer pointer must remain valid until method returns.
     *          Implementation must not block for extended periods.
     */
    virtual size_t _write(const uint8_t *buffer, size_t size) = 0;

    /**
     * @brief Backend data reception method
     * 
     * @details Hardware-specific implementation of data reception.
     *          Must retrieve data from hardware buffers, FIFOs, or DMA
     *          and return the actual number of bytes read.
     * 
     * @param[out] buffer Destination buffer for received data
     * @param[in]  count  Maximum number of bytes to read
     * 
     * @return Number of bytes actually read, or -1 on error
     * 
     * @note This method is called by public read methods after lock
     *       validation. Implementation should be non-blocking and
     *       return immediately if no data is available.
     * 
     * @warning Buffer must be large enough to hold 'count' bytes.
     *          Implementation must handle receive errors gracefully.
     */
    virtual ssize_t _read(uint8_t *buffer, uint16_t count)  WARN_IF_UNUSED = 0;

    /**
     * @brief Backend port termination method
     * 
     * @details Hardware-specific cleanup when ending UART communication.
     *          Must disable hardware, free allocated buffers, and reset
     *          the port to a safe idle state.
     * 
     * @note This method is called by the public end() method.
     *       Implementation should ensure all pending data is transmitted
     *       before termination.
     * 
     * @warning Must properly release all allocated resources to prevent
     *          memory leaks during port reconfiguration.
     */
    virtual void _end() = 0;

    /**
     * @brief Backend data flush method
     * 
     * @details Hardware-specific implementation of transmit buffer flushing.
     *          Must block until all queued data has been transmitted by
     *          the hardware UART.
     * 
     * @note This method is called by the public flush() method.
     *       Implementation should monitor hardware transmit status
     *       and return only when transmission is complete.
     * 
     * @warning May block for several milliseconds depending on baud rate
     *          and pending data amount. Avoid calling from interrupt context.
     */
    virtual void _flush() = 0;

    /**
     * @brief Backend available data check method
     * 
     * @details Hardware-specific implementation for checking receive buffer
     *          status. Must return the number of bytes immediately available
     *          for reading without blocking.
     * 
     * @return Number of bytes available in receive buffer
     * 
     * @note This method is called by public available() methods.
     *       Implementation should check all receive buffers including
     *       hardware FIFOs and DMA buffers.
     * 
     * @warning Count may change rapidly due to ongoing reception.
     *          Use for estimation purposes only.
     */
    virtual uint32_t _available() = 0;

    /**
     * @brief Backend input discard method
     * 
     * @details Hardware-specific implementation for discarding all pending
     *          receive data. Must clear software buffers and hardware FIFOs.
     * 
     * @return Operation success status
     * @retval true  Input successfully discarded
     * @retval false Discard operation failed
     * 
     * @note This method is called by public discard_input() method.
     *       Implementation should clear all receive buffers and reset
     *       receive state machines.
     * 
     * @warning Discarded data cannot be recovered. Ensure this operation
     *          is appropriate for the current protocol state.
     */
    virtual bool _discard_input(void) = 0;

    /**
     * @brief Helper method to interpret flow control settings
     * 
     * @details Determines whether a given flow control setting results
     *          in active flow control. Used internally for consistent
     *          flow control interpretation across the codebase.
     * 
     * @param[in] flow_control_setting Flow control mode to evaluate
     * 
     * @return Flow control active status
     * @retval true  Flow control is active for this setting
     * @retval false Flow control is inactive for this setting
     * 
     * @note AUTO mode is considered active since it may enable flow
     *       control dynamically based on runtime conditions.
     */
    bool flow_control_enabled(enum flow_control flow_control_setting) const;

#if HAL_UART_STATS_ENABLED
    /**
     * @brief Get cumulative transmitted byte count
     * 
     * @details Returns the total number of bytes transmitted since port
     *          initialization or last statistics reset. Used for bandwidth
     *          monitoring and performance analysis.
     * 
     * @return Total bytes transmitted
     * 
     * @note Default implementation returns 0. Hardware-specific backends
     *       should override with actual counters for accurate statistics.
     * 
     * @see get_total_rx_bytes() Get received byte count
     * @see log_stats() Statistics logging functionality
     */
    virtual uint32_t get_total_tx_bytes() const { return 0; }
    
    /**
     * @brief Get cumulative received byte count
     * 
     * @details Returns the total number of bytes successfully received
     *          since port initialization or last statistics reset.
     * 
     * @return Total bytes received
     * 
     * @note Default implementation returns 0. Hardware-specific backends
     *       should override with actual counters for accurate statistics.
     * 
     * @see get_total_tx_bytes() Get transmitted byte count
     * @see get_total_dropped_rx_bytes() Get dropped byte count
     */
    virtual uint32_t get_total_rx_bytes() const { return 0; }
    
    /**
     * @brief Get cumulative dropped receive byte count
     * 
     * @details Returns the total number of bytes lost due to receive
     *          buffer overruns or other reception errors since port
     *          initialization or last statistics reset.
     * 
     * @return Total bytes dropped during reception
     * 
     * @note High dropped byte counts indicate buffer overflow conditions
     *       or hardware problems that may require attention.
     * 
     * @warning Non-zero dropped counts may indicate system performance
     *          issues or insufficient buffer sizing for the application.
     * 
     * @see get_total_rx_bytes() Get successfully received byte count
     */
    virtual uint32_t get_total_dropped_rx_bytes() const { return 0; }
#endif

    uint16_t _last_options; /**< Current hardware option bitmask */

private:

#if AP_UART_MONITOR_ENABLED
    ByteBuffer *_monitor_read_buffer; /**< Optional read monitoring buffer */
#endif
};
