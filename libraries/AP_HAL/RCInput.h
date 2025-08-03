/**
 * @file RCInput.h
 * @brief Radio Control (RC) input decoder interface for manual pilot command processing
 * 
 * @details This header defines the abstract interface for radio control input processing within
 * ArduPilot's Hardware Abstraction Layer. The RCInput class provides a unified interface for
 * decoding various RC receiver protocols and converting analog control inputs into digital
 * channel values suitable for flight control processing.
 * 
 * The interface supports a comprehensive range of RC protocols commonly used in unmanned vehicle
 * applications, including legacy PWM/PPM systems and modern digital protocols such as SBUS,
 * DSM/DSMX, CRSF, and FPort. All protocols are abstracted through a common channel-based
 * interface that provides pulse width measurements in microseconds, following traditional
 * RC servo control conventions.
 * 
 * Key capabilities provided by this interface:
 * - **Multi-Protocol Support**: Automatic detection and decoding of RC protocols
 * - **Real-time Processing**: Low-latency input processing for responsive manual control
 * - **Failsafe Detection**: Signal loss monitoring with timeout-based failsafe triggering
 * - **Quality Monitoring**: RSSI and link quality reporting for telemetry feedback
 * - **Channel Mapping**: Support for up to 16+ channels with flexible assignment
 * - **Range Validation**: Pulse width bounds checking and sanitization
 * 
 * The implementation must maintain strict real-time performance characteristics, as RC input
 * processing directly affects vehicle controllability and pilot responsiveness. Input latency
 * should remain below 20ms from physical control input to digital channel availability.
 * 
 * @note This interface is implemented by platform-specific backends in each HAL implementation
 * @warning RC input processing is safety-critical - failures can result in loss of manual control
 * 
 * @see AP_HAL_Namespace.h for the complete HAL architecture overview
 * @see RCOutput.h for the complementary RC output generation interface
 * 
 * Source: libraries/AP_HAL/RCInput.h
 */

#pragma once

#include "AP_HAL_Namespace.h"

/**
 * @brief Minimum valid RC pulse width in microseconds
 * 
 * @details Defines the lower bound for valid RC channel pulse widths. Pulses shorter than
 * this value are considered invalid and will be rejected by input validation routines.
 * This value represents the minimum servo position in traditional RC systems, corresponding
 * to full reverse/minimum throttle positions.
 * 
 * This constant ensures compatibility with standard RC servo specifications while providing
 * protection against noise-induced false triggers and invalid signal conditions that could
 * compromise flight safety.
 * 
 * @note Value chosen for broad compatibility with RC equipment manufacturers
 * @warning Values below this threshold indicate signal corruption or hardware failure
 */
#define RC_INPUT_MIN_PULSEWIDTH 900

/**
 * @brief Maximum valid RC pulse width in microseconds
 * 
 * @details Defines the upper bound for valid RC channel pulse widths. Pulses longer than
 * this value are considered invalid and will be rejected by input validation routines.
 * This value represents the maximum servo position in traditional RC systems, corresponding
 * to full forward/maximum throttle positions.
 * 
 * The maximum value provides protection against signal glitches, hardware malfunctions,
 * and protocol errors that could result in dangerously high control outputs. Values
 * exceeding this threshold typically indicate receiver malfunction or electromagnetic
 * interference requiring immediate failsafe activation.
 * 
 * @note Standard RC servo range extends from 900-2100μs with 1500μs center position
 * @warning Values above this threshold may indicate hardware failure requiring failsafe response
 */
#define RC_INPUT_MAX_PULSEWIDTH 2100

/**
 * @brief Abstract radio control input decoder interface for manual pilot command processing
 * 
 * @details The RCInput class provides the fundamental interface for all radio control input
 * processing within ArduPilot. This abstract base class defines the contract that concrete
 * implementations must fulfill to provide RC input services across different hardware platforms
 * and communication protocols.
 * 
 * The interface abstracts the complexity of various RC protocols into a unified channel-based
 * model where each control input (roll, pitch, yaw, throttle, auxiliary switches, etc.) is
 * represented as a pulse width measurement in microseconds. This approach maintains compatibility
 * with traditional analog servo control systems while supporting modern digital protocols.
 * 
 * **Protocol Support and Detection:**
 * The implementation handles automatic protocol detection and decoding for major RC protocols:
 * - **PWM/PPM**: Traditional pulse position modulation with individual channel wires
 * - **SBUS**: Futaba digital serial protocol (100kbps inverted UART)
 * - **DSM/DSMX**: Spektrum digital spread spectrum protocols
 * - **CRSF/ELRS**: CrossFire and ExpressLRS high-speed protocols (400-1Mbps)
 * - **FPort**: FrSky bidirectional telemetry protocol
 * - **SRXL**: Spektrum Remote Receiver Extension Link
 * 
 * **Real-time Performance Requirements:**
 * RC input processing operates under strict timing constraints to maintain pilot responsiveness:
 * - Input latency: <20ms from physical control movement to channel availability
 * - Update frequency: 50-333Hz depending on protocol capabilities
 * - Jitter tolerance: <1ms timing variation for stable control feel
 * - Failsafe detection: <100ms timeout for rapid safety response
 * 
 * **Channel Management and Validation:**
 * The interface provides comprehensive channel management with built-in safety features:
 * - Channel enumeration supporting 4-16+ channels depending on protocol
 * - Pulse width validation within 900-2100μs bounds per RC standards
 * - Center position detection and calibration support
 * - Channel mapping and assignment flexibility
 * - Auxiliary channel support for mode switches and payload control
 * 
 * **Signal Quality and Reliability:**
 * Advanced implementations provide signal quality metrics for telemetry and diagnostics:
 * - RSSI (Received Signal Strength Indicator) reporting in dBm or percentage
 * - Link quality percentage based on packet success rate
 * - Frame rate monitoring for protocol performance assessment
 * - Error detection and recovery from corrupted transmissions
 * 
 * **Failsafe Integration:**
 * The interface integrates closely with ArduPilot's multi-layer failsafe systems:
 * - Signal timeout detection with configurable thresholds
 * - Invalid channel value detection and rejection
 * - Receiver battery low warnings where supported
 * - Graceful degradation to autonomous modes when signal is lost
 * 
 * **Hardware Integration Considerations:**
 * Concrete implementations must consider platform-specific hardware characteristics:
 * - UART configuration for serial protocols (baud rate, inversion, half-duplex)
 * - GPIO interrupt handling for PWM/PPM protocols
 * - DMA utilization for high-bandwidth digital protocols
 * - CPU overhead minimization for real-time control loop performance
 * 
 * @note All pulse width values follow standard RC conventions: 1500μs = neutral, 900-2100μs range
 * @warning This interface is safety-critical - implementation errors can cause loss of vehicle control
 * @warning Implementations must handle signal corruption gracefully to prevent unsafe behavior
 * 
 * @see RC_Channel.h for high-level RC channel processing and mixing
 * @see RCOutput.h for the complementary servo/motor output generation interface
 * @see AP_HAL::Scheduler for real-time task scheduling and timing requirements
 * 
 * Implementation requirements:
 * - Thread-safe access to channel data from multiple consumers
 * - Atomic updates to prevent partial channel reads during updates
 * - Minimal memory allocation for embedded system compatibility
 * - Graceful handling of protocol transitions and receiver reconnection
 * - Comprehensive error logging for diagnostic and debugging purposes
 */
class AP_HAL::RCInput {
public:
    // ============================================================================
    // LIFECYCLE MANAGEMENT
    // ============================================================================

    /**
     * @brief Initialize the RC input subsystem and configure hardware interfaces
     * 
     * @details Performs complete initialization of the radio control input system, including
     * hardware resource allocation, protocol detection setup, interrupt configuration, and
     * internal state initialization. This method must be called during the HAL initialization
     * sequence before any other RCInput methods are invoked.
     * 
     * The initialization process typically involves:
     * - UART/GPIO resource allocation for the configured RC input pin/port
     * - Interrupt service routine registration for PWM/PPM protocols
     * - DMA channel setup for high-bandwidth serial protocols
     * - Protocol detection state machine initialization
     * - Internal buffer and timing structure allocation
     * - Hardware-specific receiver configuration (baud rates, signal inversion)
     * 
     * Platform-specific implementations may require additional initialization parameters
     * such as ISR registry references, GPIO pin assignments, or DMA channel specifications.
     * These platform dependencies are resolved at compile time through the HAL backend
     * selection mechanism, ensuring type safety while accommodating hardware diversity.
     * 
     * **Initialization Timing Requirements:**
     * - Must complete within 100ms to prevent system startup delays
     * - Should not block during receiver detection/synchronization
     * - Must establish failsafe state if no receiver is detected
     * - Should log initialization status for diagnostic purposes
     * 
     * **Error Handling:**
     * Initialization failures should be handled gracefully by establishing a failsafe
     * state where all channels report neutral/failsafe values. The system should remain
     * functional in manual flight modes even if advanced RC features are unavailable.
     * 
     * @note This method is called during HAL initialization before vehicle setup()
     * @note Implementation must be idempotent - multiple calls should be safe
     * @warning Failure to initialize properly will disable manual pilot control
     * @warning Must not allocate dynamic memory - use static/stack allocation only
     * 
     * @see teardown() for complementary cleanup operations
     * @see AP_HAL::HAL::init() for complete HAL initialization sequence
     * 
     * Typical implementation pattern:
     * @code
     * void ConcreteRCInput::init() {
     *     // Configure hardware resources
     *     setup_uart_for_sbus();
     *     register_pwm_interrupts();
     *     
     *     // Initialize protocol detection
     *     protocol_state = PROTOCOL_NONE;
     *     last_input_time = 0;
     *     
     *     // Establish failsafe defaults
     *     for (int i = 0; i < MAX_CHANNELS; i++) {
     *         channels[i] = 1500; // Neutral position
     *     }
     *     
     *     initialized = true;
     * }
     * @endcode
     */
    virtual void init() = 0;

    /**
     * @brief Clean up resources and prepare for system shutdown
     * 
     * @details Performs orderly cleanup of RC input resources including interrupt
     * deregistration, hardware resource release, and internal state cleanup. This
     * method is called during system shutdown or HAL reconfiguration to ensure
     * proper resource management and prevent resource leaks.
     * 
     * The teardown process should reverse all operations performed during init():
     * - Disable and deregister interrupt service routines
     * - Release UART/GPIO resources allocated for RC input
     * - Free DMA channels and associated buffers
     * - Reset hardware configuration to safe defaults
     * - Clear internal state and timing information
     * 
     * **Graceful Shutdown Requirements:**
     * - Must complete within 50ms to prevent system shutdown delays
     * - Should not generate spurious interrupts or hardware events
     * - Must leave hardware in a safe, low-power state
     * - Should preserve debug information for post-shutdown analysis
     * 
     * **Thread Safety:**
     * This method may be called concurrently with ongoing RC input processing.
     * Implementations must ensure thread-safe resource cleanup and prevent
     * access to deallocated resources by interrupt handlers or polling threads.
     * 
     * @note Default implementation is empty - cleanup is optional for simple backends
     * @note Multiple calls should be safe (idempotent operation)
     * @warning Must not be called while vehicle is armed or in flight
     * @warning Interrupt handlers must be disabled before resource deallocation
     * 
     * @see init() for complementary initialization operations
     * @see AP_HAL::HAL::teardown() for complete HAL shutdown sequence
     * 
     * Example implementation:
     * @code
     * void ConcreteRCInput::teardown() {
     *     // Disable interrupts first
     *     disable_pwm_interrupts();
     *     
     *     // Release hardware resources
     *     close_uart_port();
     *     free_dma_channels();
     *     
     *     // Clear state
     *     initialized = false;
     *     protocol_state = PROTOCOL_NONE;
     * }
     * @endcode
     */
    virtual void teardown() {};

    // ============================================================================
    // INPUT DETECTION AND STATUS
    // ============================================================================

    /**
     * @brief Check for new RC input data availability since last query
     * 
     * @details Determines whether fresh RC input data has been received and processed
     * since the last call to this method. This function provides the primary mechanism
     * for detecting when RC channel values have been updated and are ready for processing
     * by the flight control system.
     * 
     * The method implements a state-tracking mechanism that automatically resets after
     * each call, ensuring that new input is detected only once per update cycle. This
     * prevents duplicate processing of the same RC frame and enables efficient polling
     * of the RC input subsystem without missing data or wasting CPU cycles.
     * 
     * **Update Detection Logic:**
     * - Returns true when fresh RC data has been decoded since last call
     * - Automatically clears the "new input" flag upon query
     * - Remains false during periods of signal loss or receiver inactivity
     * - Transitions to true immediately upon successful frame reception
     * 
     * **Timing Characteristics:**
     * - Update frequency varies by protocol: 50Hz (PWM/PPM) to 333Hz (CRSF/ELRS)
     * - Detection latency: <1ms from frame reception to flag setting
     * - Flag persistence: Until next call to new_input() or system reset
     * - Thread-safe operation with atomic flag management
     * 
     * **Protocol Considerations:**
     * Different RC protocols provide varying update rates and timing characteristics:
     * - PWM: 50Hz per channel, sequential updates
     * - PPM: 50Hz frame rate, all channels in single frame
     * - SBUS: 100-125Hz frame rate, 16 channels per frame
     * - CRSF: 150-500Hz depending on configuration
     * - DSM: 22-125Hz depending on resolution mode
     * 
     * **Integration with Control Loops:**
     * This method is typically called from the main control loop to determine when
     * RC input processing should occur. It enables the flight control system to
     * respond immediately to pilot inputs while avoiding unnecessary processing
     * during periods of stable input.
     * 
     * @return true if new RC input data is available for processing
     * @return false if no new data has been received since last call
     * 
     * @note This method has side effects - it clears the new input flag upon query
     * @note Thread-safe operation suitable for use from multiple contexts
     * @warning Do not call more frequently than the RC update rate (wastes CPU)
     * @warning Always check this before reading channel values for optimal performance
     * 
     * @see read(uint8_t ch) for individual channel value retrieval
     * @see read(uint16_t* periods, uint8_t len) for bulk channel reading
     * @see num_channels() for determining valid channel count
     * 
     * Usage pattern:
     * @code
     * if (hal.rcin->new_input()) {
     *     // Process fresh RC input
     *     uint16_t throttle = hal.rcin->read(2);  // Channel 3 (0-indexed)
     *     uint16_t roll = hal.rcin->read(0);      // Channel 1
     *     // ... process other channels
     * }
     * @endcode
     */
    virtual bool new_input(void) = 0;

    /**
     * @brief Get the count of valid RC channels in the most recent frame
     * 
     * @details Returns the number of RC channels that contain valid data in the most
     * recently received RC frame. This count represents channels that have been
     * successfully decoded and validated, excluding any channels that may be corrupted,
     * missing, or outside acceptable pulse width bounds.
     * 
     * The channel count varies significantly between RC protocols and transmitter
     * configurations. Modern digital protocols typically support more channels than
     * legacy analog systems, with some protocols offering 16 or more channels for
     * advanced vehicle control and payload management.
     * 
     * **Channel Count by Protocol:**
     * - PWM: Typically 4-8 channels (limited by available GPIO pins)
     * - PPM: Usually 8-12 channels (depends on frame timing)
     * - SBUS: Standard 16 channels plus 2 digital channels
     * - CRSF: Up to 16 analog channels plus telemetry data
     * - DSM: 6-12 channels depending on resolution mode
     * - FPort: 16 channels plus bidirectional telemetry
     * 
     * **Channel Validation:**
     * Only channels meeting validation criteria are included in the count:
     * - Pulse width within valid range (900-2100μs typical)
     * - Successful protocol decode without corruption
     * - Within receiver's advertised channel capacity
     * - Not marked as invalid by protocol-specific error detection
     * 
     * **Dynamic Channel Discovery:**
     * Some protocols support dynamic channel discovery where the channel count
     * may vary based on transmitter configuration or signal conditions. The
     * returned count reflects the actual number of usable channels at the time
     * of the most recent frame reception.
     * 
     * **Integration with Channel Mapping:**
     * The channel count provides the upper bound for valid channel indices when
     * calling read() methods. Attempting to read channels beyond this count will
     * typically return default/failsafe values or trigger error conditions.
     * 
     * @return uint8_t Number of valid channels in range [0, 32]
     * 
     * @note Channel count may change during runtime due to protocol negotiation
     * @note Zero channels indicates signal loss or receiver initialization
     * @warning Do not access channels beyond the returned count
     * @warning Channel count may be zero during failsafe conditions
     * 
     * @see read(uint8_t ch) for individual channel access with bounds checking
     * @see read(uint16_t* periods, uint8_t len) for bulk channel reading
     * @see new_input() for detecting when channel data has been updated
     * 
     * Usage example:
     * @code
     * uint8_t ch_count = hal.rcin->num_channels();
     * if (ch_count >= 4) {
     *     // Sufficient channels for basic flight control
     *     uint16_t throttle = hal.rcin->read(2);
     *     uint16_t roll = hal.rcin->read(0);
     *     uint16_t pitch = hal.rcin->read(1);
     *     uint16_t yaw = hal.rcin->read(3);
     * } else {
     *     // Insufficient channels - engage failsafe
     *     engage_rc_failsafe();
     * }
     * @endcode
     */
    virtual uint8_t  num_channels() = 0;

    // ============================================================================
    // CHANNEL VALUE READING
    // ============================================================================

    /**
     * @brief Read pulse width value for a specific RC channel
     * 
     * @details Retrieves the current pulse width measurement for the specified RC channel,
     * returned as a value in microseconds following standard RC servo conventions. The
     * pulse width represents the duration of the high portion of the PWM signal, with
     * 1500μs typically representing the neutral/center position.
     * 
     * **Channel Indexing:**
     * Channels are indexed starting from 0, following the standard ArduPilot convention:
     * - Channel 0: Roll (aileron) control
     * - Channel 1: Pitch (elevator) control  
     * - Channel 2: Throttle control
     * - Channel 3: Yaw (rudder) control
     * - Channels 4+: Auxiliary functions (flight modes, payload control, etc.)
     * 
     * **Pulse Width Interpretation:**
     * - 900μs: Minimum position (full reverse/minimum throttle)
     * - 1500μs: Neutral position (center stick/mid throttle)
     * - 2100μs: Maximum position (full forward/maximum throttle)
     * - Values outside 900-2100μs range indicate signal corruption or protocol errors
     * 
     * **Error Handling and Failsafe Values:**
     * When invalid channel indices are requested or during signal loss conditions,
     * implementations should return appropriate failsafe values:
     * - Channels 0-3: 1500μs (neutral position for control surfaces)
     * - Throttle channel: 900μs (minimum throttle for safety)
     * - Auxiliary channels: Last known good value or configured failsafe setting
     * 
     * **Thread Safety and Atomicity:**
     * Channel reads must be atomic to prevent partial updates during frame reception.
     * Implementations should use appropriate synchronization mechanisms to ensure
     * consistent channel values even when called concurrently with input processing.
     * 
     * **Performance Considerations:**
     * This method is called frequently from control loops and should minimize overhead:
     * - Execution time: <10μs typical for single channel access
     * - No dynamic memory allocation or blocking operations
     * - Bounds checking should be optimized for common valid cases
     * - Cache-friendly memory access patterns where possible
     * 
     * @param[in] ch Channel index to read (0-based indexing)
     * 
     * @return uint16_t Pulse width in microseconds [900-2100μs valid range]
     * @return 1500 Default neutral value for invalid channels or signal loss
     * 
     * @note Channel indexing is 0-based: channel 0 = first RC channel
     * @note Returned values outside 900-2100μs indicate signal problems
     * @warning Reading channels beyond num_channels() may return stale or invalid data
     * @warning High-frequency calls from multiple threads may impact performance
     * 
     * @see num_channels() for determining valid channel count before reading
     * @see read(uint16_t* periods, uint8_t len) for efficient bulk channel reading
     * @see new_input() for detecting when channel values have been updated
     * 
     * Example usage:
     * @code
     * // Read primary flight control channels
     * uint16_t roll_input = hal.rcin->read(0);      // Channel 1
     * uint16_t pitch_input = hal.rcin->read(1);     // Channel 2  
     * uint16_t throttle_input = hal.rcin->read(2);  // Channel 3
     * uint16_t yaw_input = hal.rcin->read(3);       // Channel 4
     * 
     * // Validate input ranges
     * if (roll_input < 900 || roll_input > 2100) {
     *     // Handle invalid input - engage failsafe
     *     roll_input = 1500;  // Neutral position
     * }
     * @endcode
     */
    virtual uint16_t read(uint8_t ch) = 0;

    /**
     * @brief Read multiple RC channel values efficiently in a single operation
     * 
     * @details Performs bulk reading of RC channel pulse width values into a caller-provided
     * array, enabling efficient access to multiple channels with minimal function call overhead.
     * This method is optimized for applications that need to process multiple channels
     * simultaneously, such as complete vehicle state updates or telemetry transmission.
     * 
     * **Bulk Reading Advantages:**
     * - Reduced function call overhead compared to individual channel reads
     * - Atomic snapshot of all channels at a single point in time
     * - More efficient for processing complete RC frames
     * - Better cache locality for sequential channel access
     * - Consistent timing for channels read in the same operation
     * 
     * **Buffer Management:**
     * The caller must provide a pre-allocated buffer of sufficient size to hold the
     * requested channel values. The method will populate this buffer with pulse width
     * values in microseconds, using the same format as the single-channel read() method.
     * 
     * **Channel Population Logic:**
     * - Channels are written to the buffer in sequential order starting from channel 0
     * - Only channels with valid data (within num_channels() count) are guaranteed accurate
     * - Channels beyond the available count may contain stale or default values
     * - Invalid or corrupted channels are populated with failsafe values (typically 1500μs)
     * 
     * **Error Handling:**
     * - Null buffer pointer: Returns 0 without modifying memory
     * - Zero length request: Returns 0 without buffer access
     * - Insufficient channels: Populates available channels, returns actual count
     * - Buffer overflow protection: Never writes beyond specified length
     * 
     * **Performance Optimization:**
     * This method is designed for high-frequency operation in control loops:
     * - Minimizes memory allocations and copies
     * - Uses efficient memory access patterns
     * - Provides consistent timing characteristics
     * - Scales linearly with requested channel count
     * 
     * @param[out] periods Pre-allocated array to receive channel pulse widths
     * @param[in] len Maximum number of channels to read (array size limit)
     * 
     * @return uint8_t Actual number of channels populated in the output array
     * @return 0 if buffer is null, length is zero, or no valid channels available
     * 
     * @note Output array must be allocated by caller with sufficient size
     * @note Returned count may be less than requested length if fewer channels available
     * @warning Buffer must have space for at least 'len' uint16_t values
     * @warning No bounds checking on output buffer - caller must ensure adequate size
     * 
     * @see read(uint8_t ch) for single channel access with individual error handling
     * @see num_channels() for determining available channel count before bulk read
     * @see new_input() for optimal timing of bulk read operations
     * 
     * Usage example:
     * @code
     * // Allocate buffer for up to 8 channels
     * uint16_t channels[8];
     * 
     * // Read all available channels efficiently
     * uint8_t num_read = hal.rcin->read(channels, 8);
     * 
     * // Process the received channels
     * if (num_read >= 4) {
     *     // Sufficient channels for flight control
     *     process_flight_channels(channels[0],  // Roll
     *                           channels[1],    // Pitch
     *                           channels[2],    // Throttle
     *                           channels[3]);   // Yaw
     *     
     *     // Process auxiliary channels if available
     *     for (int i = 4; i < num_read; i++) {
     *         process_aux_channel(i, channels[i]);
     *     }
     * }
     * @endcode
     */
    virtual uint8_t read(uint16_t* periods, uint8_t len) = 0;

    // ============================================================================
    // SIGNAL QUALITY AND PROTOCOL INFORMATION
    // ============================================================================

    /**
     * @brief Get Received Signal Strength Indicator (RSSI) from the RC receiver
     * 
     * @details Retrieves the current signal strength measurement from the RC receiver,
     * if supported by the active protocol. RSSI provides a quantitative measure of
     * the radio link quality between the transmitter and receiver, enabling pilots
     * and ground control systems to monitor communication reliability and implement
     * range-based safety procedures.
     * 
     * **RSSI Value Interpretation:**
     * - **-1**: RSSI measurement not available or not supported by current protocol
     * - **0**: Complete signal loss - no communication link established
     * - **1-254**: Signal strength on linear scale (1=weakest, 254=strongest)  
     * - **255**: Maximum signal strength - optimal communication conditions
     * 
     * **Protocol Support Variations:**
     * Different RC protocols provide varying levels of RSSI support and accuracy:
     * - **CRSF/ELRS**: High-resolution RSSI in dBm, updated at frame rate (150-500Hz)
     * - **FrSky SBUS**: 8-bit RSSI value embedded in telemetry data
     * - **DSM**: Signal strength reported in protocol-specific format
     * - **PWM/PPM**: No RSSI support - method returns -1
     * - **SBUS (standard)**: Limited RSSI depending on receiver capabilities
     * 
     * **Update Frequency and Latency:**
     * RSSI measurements are typically updated at the RC frame rate, providing
     * real-time signal strength monitoring:
     * - Update rate: Matches protocol frame rate (50-500Hz)
     * - Measurement latency: <10ms from signal reception to availability
     * - Smoothing: May include receiver-side filtering to reduce noise
     * 
     * **Range and Safety Applications:**
     * RSSI monitoring enables intelligent range management and safety procedures:
     * - Pre-flight range testing and link validation
     * - In-flight range monitoring with distance-based alerts
     * - Automatic failsafe trigger thresholds based on signal strength
     * - Telemetry transmission for ground station monitoring
     * - Post-flight link quality analysis and logging
     * 
     * **Calibration and Environmental Factors:**
     * RSSI values can be affected by environmental conditions and hardware variations:
     * - Antenna orientation and polarization effects
     * - Interference from other 2.4GHz sources (WiFi, Bluetooth)
     * - Temperature-dependent receiver sensitivity
     * - Multipath propagation in urban or mountainous environments
     * - Transmitter power settings and battery voltage
     * 
     * @return int16_t RSSI value with the following meanings:
     * @return -1 RSSI not supported by current protocol or unavailable
     * @return 0 Complete signal loss - no communication link
     * @return 1-254 Signal strength on linear scale (higher = stronger)
     * @return 255 Maximum signal strength - optimal conditions
     * 
     * @note RSSI scale is protocol-dependent - refer to receiver documentation
     * @note Value may lag actual signal conditions due to receiver filtering
     * @warning RSSI alone may not indicate link reliability - consider link quality too
     * @warning Environmental factors can cause rapid RSSI fluctuations
     * 
     * @see get_rx_link_quality() for complementary packet success rate information
     * @see protocol() for determining which protocol is providing RSSI data
     * 
     * Usage example:
     * @code
     * int16_t rssi = hal.rcin->get_rssi();
     * if (rssi >= 0) {
     *     // RSSI is available
     *     if (rssi < 50) {
     *         // Weak signal - warn pilot
     *         gcs().send_text(MAV_SEVERITY_WARNING, "RC signal weak: %d", rssi);
     *     }
     *     
     *     // Log RSSI for post-flight analysis
     *     AP::logger().Write("RSSI", "TimeUS,Value", "Qh", 
     *                        AP_HAL::micros64(), rssi);
     * }
     * @endcode
     */
    virtual int16_t get_rssi(void) { return -1; }

    /**
     * @brief Get RC receiver link quality percentage based on packet success rate
     * 
     * @details Retrieves the communication link quality metric from the RC receiver,
     * providing a percentage-based measure of successful packet reception over a
     * recent time window. Unlike RSSI which measures signal strength, link quality
     * directly indicates the reliability of data transmission and is often a better
     * predictor of impending communication failures.
     * 
     * **Link Quality Calculation:**
     * Link quality is typically calculated as a rolling average of successful packet
     * reception over a defined time window:
     * - Measurement window: Usually 1-10 seconds depending on protocol
     * - Update frequency: Real-time, updated with each received frame
     * - Algorithm: (Successful packets / Total expected packets) × 100
     * - Smoothing: Moving average to reduce short-term fluctuations
     * 
     * **Value Interpretation:**
     * - **-1**: Link quality measurement not available or not supported
     * - **0**: Complete communication failure - no packets received
     * - **1-99**: Percentage of successful packet reception (1%=poor, 99%=excellent)
     * - **100**: Perfect link - all expected packets received successfully
     * 
     * **Protocol-Specific Implementation:**
     * Different protocols implement link quality measurement with varying sophistication:
     * - **CRSF/ELRS**: Advanced LQ with per-antenna diversity statistics
     * - **FrSky**: Link quality integrated with telemetry feedback
     * - **Spektrum DSM**: Frame loss detection and reporting
     * - **SBUS**: Basic packet validation and error counting
     * - **PWM/PPM**: No link quality concept - returns -1
     * 
     * **Advantages Over RSSI:**
     * Link quality provides several advantages for reliability assessment:
     * - Direct measurement of communication success rather than signal strength
     * - Better predictor of impending failures due to interference or range limits
     * - Less sensitive to environmental factors like multipath or fading
     * - More consistent across different receiver hardware implementations
     * - Better correlation with actual control reliability
     * 
     * **Integration with Failsafe Systems:**
     * Link quality measurements can enhance failsafe trigger logic:
     * - Predictive failsafe activation before complete signal loss
     * - Graduated response based on link quality degradation
     * - Hysteresis to prevent failsafe oscillation during marginal conditions
     * - Combined metrics with RSSI for comprehensive link assessment
     * 
     * **Monitoring and Diagnostics:**
     * Link quality enables proactive communication management:
     * - Real-time link health monitoring during flight operations
     * - Telemetry transmission for ground station awareness
     * - Post-flight analysis of communication performance
     * - Range testing and validation procedures
     * - Interference source identification and mitigation
     * 
     * @return int16_t Link quality percentage with the following meanings:
     * @return -1 Link quality not supported by current protocol or unavailable
     * @return 0 Complete communication failure - no successful packet reception
     * @return 1-99 Percentage of successful packets received (higher = better)
     * @return 100 Perfect communication - all packets received successfully
     * 
     * @note Link quality window and calculation method vary by protocol
     * @note May lag actual conditions due to averaging algorithms
     * @warning Rapid drops in link quality may indicate imminent communication failure
     * @warning Consider both RSSI and link quality for comprehensive assessment
     * 
     * @see get_rssi() for complementary signal strength information
     * @see protocol() for determining which protocol provides link quality data
     * 
     * Usage example:
     * @code
     * int16_t link_quality = hal.rcin->get_rx_link_quality();
     * int16_t rssi = hal.rcin->get_rssi();
     * 
     * if (link_quality >= 0) {
     *     // Link quality is available
     *     if (link_quality < 70) {
     *         // Poor link quality - consider preventive action
     *         if (link_quality < 50) {
     *             // Very poor - recommend RTL
     *             gcs().send_text(MAV_SEVERITY_CRITICAL, 
     *                           "RC link quality critical: %d%%", link_quality);
     *         } else {
     *             // Moderate degradation - warn pilot
     *             gcs().send_text(MAV_SEVERITY_WARNING,
     *                           "RC link quality low: %d%%", link_quality);
     *         }
     *     }
     *     
     *     // Log combined metrics for analysis
     *     AP::logger().Write("RCLINK", "TimeUS,RSSI,LQ", "Qhh",
     *                        AP_HAL::micros64(), rssi, link_quality);
     * }
     * @endcode
     */
    virtual int16_t get_rx_link_quality(void) { return -1; }

    /**
     * @brief Get descriptive string identifying the active RC input protocol
     * 
     * @details Returns a human-readable string describing the currently active radio
     * control protocol that has been detected and is being used for input processing.
     * This information is valuable for configuration verification, diagnostic purposes,
     * and ensuring that the expected RC system is operational.
     * 
     * **Protocol Identification:**
     * The returned string identifies the specific protocol variant being decoded:
     * - **"PPM"**: Pulse Position Modulation (legacy multi-channel format)
     * - **"SBUS"**: Futaba S.BUS serial protocol (100kbps inverted UART)
     * - **"SBUS_NI"**: S.BUS protocol with non-inverted signal levels
     * - **"DSM"**: Spektrum DSM/DSM2/DSMX digital spread spectrum
     * - **"CRSF"**: TBS CrossFire high-speed protocol (420kbps)
     * - **"ELRS"**: ExpressLRS long-range protocol (various speeds)
     * - **"FPort"**: FrSky F.Port bidirectional telemetry protocol
     * - **"SRXL"**: Spektrum Remote Receiver Link protocol
     * - **"SUMD"**: Graupner SUMD serial protocol
     * - **"ST24"**: Yuneec ST24 protocol for commercial applications
     * - **"PWM"**: Individual PWM channels (legacy analog)
     * 
     * **Protocol Detection Process:**
     * Protocol identification occurs through automatic detection mechanisms:
     * - Signal timing analysis for PWM/PPM protocols
     * - UART data pattern recognition for serial protocols
     * - Header and frame structure validation
     * - Checksum and error detection confirmation
     * - Multi-protocol detection with priority ordering
     * 
     * **Dynamic Protocol Switching:**
     * Some implementations support dynamic protocol switching during runtime:
     * - Automatic fallback from digital to analog protocols
     * - Hot-swap capability for different receiver types
     * - Protocol priority and preference management
     * - Seamless transition without control interruption
     * 
     * **Diagnostic and Configuration Uses:**
     * Protocol identification serves multiple operational purposes:
     * - Verification that expected RC equipment is connected and functional
     * - Configuration validation during system setup and testing
     * - Troubleshooting communication issues and protocol conflicts
     * - Feature availability determination (RSSI, telemetry, channel count)
     * - Documentation and logging for maintenance records
     * 
     * **Feature Correlation:**
     * Different protocols provide varying feature sets and capabilities:
     * - Channel count: PWM (4-8), PPM (8-12), SBUS/CRSF (16+)
     * - Update rates: PWM/PPM (50Hz), SBUS (100-125Hz), CRSF (150-500Hz)
     * - RSSI support: Available in CRSF, FPort, some DSM variants
     * - Telemetry: Bidirectional in FPort, CRSF, some proprietary protocols
     * - Latency: Varies significantly between analog and digital protocols
     * 
     * @return const char* Null-terminated string identifying the active protocol
     * @return nullptr No protocol detected or identification unavailable
     * 
     * @note String content is static - safe to store pointer without copying
     * @note May return nullptr during initialization or signal loss periods
     * @warning Protocol identification may be unreliable during signal transitions
     * @warning String content may change if protocol switching occurs
     * 
     * @see get_rssi() for protocol-specific signal strength information
     * @see get_rx_link_quality() for protocol-specific link quality metrics
     * @see num_channels() for protocol-dependent channel count
     * 
     * Usage example:
     * @code
     * const char* proto = hal.rcin->protocol();
     * if (proto != nullptr) {
     *     // Protocol identified successfully
     *     gcs().send_text(MAV_SEVERITY_INFO, "RC Protocol: %s", proto);
     *     
     *     // Check for specific protocol capabilities
     *     if (strcmp(proto, "CRSF") == 0 || strcmp(proto, "ELRS") == 0) {
     *         // High-rate protocols - enable advanced features
     *         enable_high_rate_rc_processing();
     *     }
     *     
     *     // Log protocol information
     *     AP::logger().Write("RCPROTO", "TimeUS,Protocol", "QN", 
     *                        AP_HAL::micros64(), proto);
     * } else {
     *     // No protocol detected - possible configuration issue
     *     gcs().send_text(MAV_SEVERITY_WARNING, "RC protocol detection failed");
     * }
     * @endcode
     */
    virtual const char *protocol() const { return nullptr; }

    // ============================================================================
    // ADVANCED CONTROL AND HARDWARE INTEGRATION
    // ============================================================================

    /**
     * @brief Control pulse input processing for RC input hardware optimization
     * 
     * @details Enables or disables pulse-based RC input processing to optimize system
     * performance and reduce CPU overhead when alternative RC input methods are active.
     * This method is particularly useful when decoding RC input via UART-based protocols
     * (SBUS, CRSF, etc.) where pulse timing interrupts are unnecessary and consume
     * valuable processing resources.
     * 
     * **Performance Optimization Context:**
     * Modern RC systems often support multiple input methods simultaneously:
     * - **Pulse-based inputs**: PWM, PPM requiring precise timing interrupt handling
     * - **Serial-based inputs**: SBUS, CRSF, DSM using UART data processing
     * - **Hybrid configurations**: Multiple protocols active with automatic fallback
     * 
     * When serial protocols are the primary input source, disabling pulse input
     * processing can significantly reduce interrupt overhead and improve real-time
     * performance for flight control loops operating at high frequencies (400-8000Hz).
     * 
     * **Hardware Resource Management:**
     * Pulse input processing typically involves:
     * - GPIO interrupt service routines for edge detection
     * - High-frequency timer capture for pulse width measurement
     * - DMA channels for automated timing capture (platform-dependent)
     * - CPU cycles for interrupt handling and timing calculation
     * 
     * **Use Cases for Disabling Pulse Input:**
     * - UART-based RC protocols are reliably established (SBUS, CRSF, DSM)
     * - CPU load optimization for high-performance flight control
     * - Power consumption reduction in battery-powered applications
     * - Electromagnetic interference mitigation by reducing active GPIO interrupts
     * - Dedicated RC input hardware offloading (specialized decoder chips)
     * 
     * **Safety and Fallback Considerations:**
     * Implementations should consider graceful fallback mechanisms:
     * - Automatic re-enable if serial protocol fails or disconnects
     * - Monitoring of primary RC input health before disabling backup methods
     * - Failsafe procedures if all RC input methods become unavailable
     * - User notification of reduced redundancy when pulse input is disabled
     * 
     * **Platform-Specific Behavior:**
     * Different HAL implementations may interpret this control differently:
     * - **STM32/ChibiOS**: Disable timer capture interrupts and GPIO edge detection
     * - **Linux**: Reduce sysfs GPIO polling frequency or disable entirely  
     * - **SITL**: Disable simulated pulse input processing for performance
     * - **ESP32**: Power down unused GPIO interrupt controllers
     * 
     * **Integration with Auto-Detection:**
     * Smart implementations may use this control in conjunction with protocol
     * auto-detection to automatically optimize resource usage based on the
     * detected RC protocol type and reliability.
     * 
     * @param[in] enable True to enable pulse input processing, false to disable
     * 
     * @note Default implementation is empty (no-op) for backends without pulse optimization
     * @note Effect may be delayed until next hardware configuration cycle
     * @warning Disabling pulse input reduces RC input redundancy and fallback options
     * @warning Should only be disabled when reliable alternative RC input is confirmed
     * @warning Re-enabling may cause brief interruption in RC input processing
     * 
     * @see protocol() for determining active RC protocol before optimization
     * @see new_input() for monitoring RC input health after configuration changes
     * 
     * Usage example:
     * @code
     * // Check if reliable serial protocol is active
     * const char* proto = hal.rcin->protocol();
     * if (proto && (strcmp(proto, "SBUS") == 0 || strcmp(proto, "CRSF") == 0)) {
     *     // Reliable serial protocol - optimize by disabling pulse input
     *     hal.rcin->pulse_input_enable(false);
     *     gcs().send_text(MAV_SEVERITY_INFO, "RC pulse input disabled for %s", proto);
     * } else {
     *     // Ensure pulse input is enabled for fallback capability
     *     hal.rcin->pulse_input_enable(true);
     * }
     * 
     * // Monitor RC health after changes
     * if (!hal.rcin->new_input()) {
     *     // No RC input - re-enable all methods
     *     hal.rcin->pulse_input_enable(true);
     * }
     * @endcode
     */
    virtual void pulse_input_enable(bool enable) { }

    // ============================================================================
    // IMPLEMENTATION NOTES AND SAFETY CONSIDERATIONS
    // ============================================================================

    /**
     * @note **Implementation Requirements:**
     * 
     * Concrete implementations of this interface must ensure:
     * - **Thread Safety**: All methods must be safe for concurrent access from multiple threads
     * - **Real-time Performance**: Method execution must complete within deterministic time bounds
     * - **Memory Safety**: No dynamic allocation in interrupt contexts or time-critical paths
     * - **Error Recovery**: Graceful handling of hardware failures and signal corruption
     * - **Protocol Compliance**: Strict adherence to RC protocol specifications and timing
     * 
     * @warning **Safety-Critical Considerations:**
     * 
     * RC input processing is safety-critical for vehicle control:
     * - Signal loss or corruption can result in loss of manual control authority
     * - Incorrect pulse width interpretation may cause violent control responses
     * - Failsafe logic must activate within 100ms of signal loss detection
     * - Protocol detection errors can prevent pilot intervention during emergencies
     * - Hardware resource conflicts may disable RC input without warning
     * 
     * @warning **Timing and Performance Constraints:**
     * 
     * - Input processing latency must remain below 20ms for acceptable pilot response
     * - Method calls from 8000Hz control loops require <10μs execution time
     * - Interrupt service routines must complete within 50μs to prevent timer overruns
     * - Protocol auto-detection should complete within 1 second of signal presence
     * - Failsafe detection must trigger within configured timeout periods (typically 100ms-3s)
     * 
     * @see RC_Channel.h for high-level RC processing and flight mode integration
     * @see AP_HAL::Scheduler for real-time task scheduling and timing requirements
     * @see AP_HAL::GPIO for hardware pin configuration and interrupt management
     */
};
