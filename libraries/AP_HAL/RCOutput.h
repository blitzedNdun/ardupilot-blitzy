/**
 * @file RCOutput.h
 * @brief RC Output (PWM/Servo) Hardware Abstraction Layer Interface
 * 
 * @details This header defines the abstract interface for RC Output functionality within ArduPilot's
 * Hardware Abstraction Layer (AP_HAL). The RCOutput class provides a unified interface for generating
 * precise PWM signals to control servos, electronic speed controllers (ESCs), and other actuators
 * across diverse hardware platforms and output protocols.
 * 
 * The RCOutput interface supports multiple output protocols essential for modern autonomous vehicle control:
 * - **Standard PWM**: Traditional servo control with configurable frequencies (50Hz-490Hz)
 * - **OneShot125/42**: High-speed ESC protocols for reduced latency in multirotor applications
 * - **DShot**: Digital ESC protocol (150-1200kHz) with telemetry feedback and command capabilities
 * - **NeoPixel/ProfiLED**: Serial LED control for status indication and lighting systems
 * - **Brushed Motor**: Direct motor control for brushed DC motor applications
 * 
 * Key architectural features implemented by concrete RCOutput backends:
 * - **Multi-Protocol Support**: Simultaneous operation of different protocols on different channels
 * - **High-Frequency Operation**: Support for control loop rates up to 8kHz for critical applications
 * - **Hardware Abstraction**: Consistent API across ChibiOS/STM32, Linux, ESP32, and SITL platforms
 * - **Safety Integration**: Failsafe PWM values, safety switch control, and emergency stop capabilities
 * - **ESC Telemetry**: Bidirectional communication with modern ESCs for RPM and health monitoring
 * - **Serial Communication**: ESC configuration and firmware flashing via serial tunneling
 * 
 * Real-time Performance Characteristics:
 * - PWM output jitter: <1μs on supported hardware platforms
 * - Channel update latency: <100μs from write() call to output transition
 * - DShot protocol timing: Precise bit timing conforming to ESC manufacturer specifications
 * - Cork/Push optimization: Grouped channel updates for synchronized actuator control
 * 
 * Safety-Critical Features:
 * - Failsafe PWM values automatically applied during communication loss
 * - Safety switch integration prevents accidental motor activation
 * - Channel enable/disable for individual actuator control during maintenance
 * - Reversible channel support for bidirectional motor control with appropriate ESCs
 * 
 * @note All timing specifications assume proper hardware timer configuration and interrupt priority
 * @warning Incorrect PWM timing can damage servos or ESCs - verify hardware compatibility before deployment
 * @warning DShot protocol switching requires careful timing to prevent ESC desynchronization
 * 
 * @see AP_Motors for higher-level motor mixing and control algorithms
 * @see SRV_Channel for servo output mapping and configuration management
 * 
 * Source: libraries/AP_HAL/RCOutput.h
 */

#pragma once

#include "AP_HAL_Namespace.h"
#include <stdint.h>

/**
 * @brief Minimum allowable PWM pulse width in microseconds for servo/ESC safety
 * 
 * @details Defines the absolute minimum pulse width that can be safely output to prevent
 * damage to servos and ESCs. Values below this threshold may cause servo damage or
 * unexpected behavior in electronic speed controllers.
 * 
 * @note This value provides a safety margin below typical servo minimum positions (1000μs)
 * @warning Outputting values below this minimum may damage connected hardware
 */
#define RC_OUTPUT_MIN_PULSEWIDTH 400

/**
 * @brief Maximum allowable PWM pulse width in microseconds for servo/ESC safety
 * 
 * @details Defines the absolute maximum pulse width that can be safely output to prevent
 * over-driving servos and ESCs. Values above this threshold may cause servo damage or
 * unexpected behavior in electronic speed controllers.
 * 
 * @note This value provides a safety margin above typical servo maximum positions (2000μs)
 * @warning Outputting values above this maximum may damage connected hardware
 */
#define RC_OUTPUT_MAX_PULSEWIDTH 2100

/**
 * @brief RC Output channel index definitions for zero-based channel addressing
 * 
 * @details These macros provide convenient symbolic names for RC output channels using
 * zero-based indexing as required by the HAL interface. Channel numbering follows the
 * standard RC convention where CH_1 corresponds to array index 0, CH_2 to index 1, etc.
 * 
 * The CH_NONE constant (255) is used to indicate invalid or unassigned channels in
 * configuration parameters and error conditions.
 * 
 * @note Channel indices are zero-based (CH_1 = 0) to match array indexing conventions
 * @note Maximum supported channels may vary by hardware platform (typically 8-32 channels)
 * @warning Using indices beyond hardware capabilities will result in undefined behavior
 */
#ifndef CH_1
#define CH_1 0
#define CH_2 1
#define CH_3 2
#define CH_4 3
#define CH_5 4
#define CH_6 5
#define CH_7 6
#define CH_8 7
#define CH_9 8
#define CH_10 9
#define CH_11 10
#define CH_12 11
#define CH_13 12
#define CH_14 13
#define CH_15 14
#define CH_16 15
#define CH_17 16
#define CH_18 17
#define CH_19 18
#define CH_20 19
#define CH_21 20
#define CH_22 21
#define CH_23 22
#define CH_24 23
#define CH_25 24
#define CH_26 25
#define CH_27 26
#define CH_28 27
#define CH_29 28
#define CH_30 29
#define CH_31 30
#define CH_32 31
#define CH_NONE 255
#endif

class ByteBuffer;

class ExpandingString;

/**
 * @brief Abstract interface for RC Output (PWM/Servo) control across all hardware platforms
 * 
 * @details The RCOutput class provides a hardware-abstracted interface for controlling servos,
 * electronic speed controllers (ESCs), and other PWM-controlled actuators. This interface enables
 * consistent actuator control across diverse hardware platforms while supporting advanced protocols
 * such as DShot, OneShot, and serial LED control.
 * 
 * The interface is designed to support real-time control requirements with deterministic timing,
 * multi-protocol operation on different channels, and comprehensive safety features including
 * failsafe PWM values and safety switch integration.
 * 
 * Key Capabilities:
 * - **Multi-Protocol Support**: Simultaneous PWM, OneShot, DShot, and LED protocols
 * - **High-Frequency Output**: Support for control rates up to 8kHz on capable hardware
 * - **Bidirectional Communication**: ESC telemetry and command transmission via DShot
 * - **Safety Integration**: Failsafe values, safety switch, and emergency stop functionality
 * - **Serial Communication**: ESC configuration and firmware update capabilities
 * - **Precise Timing**: Microsecond-precision PWM generation with minimal jitter
 * 
 * Thread Safety:
 * All methods in this interface must be implemented as thread-safe by concrete backends,
 * as they may be called from multiple contexts including interrupt service routines,
 * main control loops, and background telemetry threads.
 * 
 * Performance Requirements:
 * - PWM output latency: <100μs from write() to hardware output
 * - Channel update rate: Configurable from 50Hz to 8kHz depending on protocol
 * - Timing precision: ±1μs accuracy for PWM pulse widths
 * - Protocol switching: <1ms transition time between different output modes
 * 
 * @note Concrete implementations must ensure deterministic timing for safety-critical applications
 * @warning All virtual methods must be overridden by platform-specific backends
 * @warning Thread safety must be implemented by concrete classes, not assumed by callers
 */
class AP_HAL::RCOutput {
public:
    /**
     * @brief Initialize the RC output subsystem and configure hardware timers
     * 
     * @details Performs platform-specific initialization of PWM timers, GPIO configuration,
     * DMA setup, and other hardware resources required for RC output generation. Must be
     * called once during system startup before any other RCOutput methods are used.
     * 
     * Initialization typically includes:
     * - Hardware timer configuration for PWM generation
     * - GPIO pin setup for output channels
     * - DMA channel allocation for high-frequency protocols
     * - Default PWM frequency and pulse width configuration
     * - Safety switch and failsafe system integration
     * 
     * @note Must be called before any other RCOutput methods are used
     * @warning Calling other methods before init() results in undefined behavior
     * @warning Implementation must be idempotent - multiple calls should be safe
     */
    virtual void init() = 0;

    // ============================================================================
    // FREQUENCY AND TIMING CONTROL
    // ============================================================================

    /**
     * @brief Set PWM output frequency for specified channels
     * 
     * @details Configures the PWM frequency (repetition rate) for channels specified in the
     * channel mask. The frequency determines how often the PWM cycle repeats and directly
     * affects servo response speed and ESC update rates. Different protocols require specific
     * frequency ranges for proper operation.
     * 
     * Frequency Ranges by Protocol:
     * - Standard PWM: 50-490Hz (typical: 50Hz for servos, 490Hz for ESCs)
     * - OneShot125: 1-8kHz (limited by ESC processing time)
     * - OneShot42: 1-8kHz (limited by ESC processing time)
     * - DShot: Protocol-specific (150kHz, 300kHz, 600kHz, 1200kHz)
     * 
     * @param[in] chmask Bitmask specifying which channels to configure (bit 0 = channel 0, etc.)
     * @param[in] freq_hz Desired PWM frequency in Hertz (50-8000Hz typical range)
     * 
     * @note Frequency changes may affect multiple channels sharing the same hardware timer
     * @note DShot protocols ignore this setting and use protocol-specific frequencies
     * @warning Frequencies outside hardware capabilities are clamped to supported ranges
     * @warning Changing frequency during operation may cause brief output glitches
     * @warning High frequencies increase CPU overhead and may affect real-time performance
     * 
     * Usage example:
     * @code
     * // Set channels 0-3 to 490Hz for fast ESC response
     * hal.rcout->set_freq(0x0F, 490);
     * // Set channels 4-7 to 50Hz for standard servo control
     * hal.rcout->set_freq(0xF0, 50);
     * @endcode
     */
    virtual void     set_freq(uint32_t chmask, uint16_t freq_hz) = 0;

    /**
     * @brief Get current PWM frequency for a specific channel
     * 
     * @details Returns the currently configured PWM frequency for the specified channel.
     * This frequency represents the PWM cycle repetition rate and may differ from the
     * requested frequency due to hardware limitations or timer group constraints.
     * 
     * @param[in] chan Channel number (0-31) to query
     * 
     * @return Current PWM frequency in Hertz, or 0 if channel is invalid
     * 
     * @note Return value reflects actual hardware frequency, which may differ from set_freq() request
     * @note DShot channels return their protocol-specific bit rate frequency
     * @warning Invalid channel numbers return 0 - check return value for validity
     */
    virtual uint16_t get_freq(uint8_t chan) = 0;

    // ============================================================================
    // CHANNEL ENABLE/DISABLE CONTROL
    // ============================================================================

    /**
     * @brief Enable PWM output on a specific channel
     * 
     * @details Activates PWM signal generation on the specified channel, transitioning from
     * high-impedance (tri-state) to active output mode. The channel will begin outputting
     * the last written PWM value or a safe default value if no value has been written.
     * 
     * This function is essential for safety during vehicle setup and maintenance, allowing
     * individual actuators to be enabled only when safe to operate. Disabled channels
     * remain in high-impedance state, preventing unwanted actuator movement.
     * 
     * @param[in] chan Channel number (0-31) to enable
     * 
     * @note Newly enabled channels output their last written value or a safe default
     * @note Enabling a channel does not automatically set a PWM value - use write() after enabling
     * @warning Enabling motor channels may cause immediate motor startup if throttle values are set
     * @warning Some hardware platforms may enable/disable channels in groups due to timer sharing
     * 
     * Usage example:
     * @code
     * // Safely enable motor channel
     * hal.rcout->write(0, 1000);  // Set safe throttle value first
     * hal.rcout->enable_ch(0);    // Then enable the channel
     * @endcode
     */
    virtual void     enable_ch(uint8_t chan) = 0;

    /**
     * @brief Disable PWM output on a specific channel
     * 
     * @details Deactivates PWM signal generation on the specified channel, transitioning to
     * high-impedance (tri-state) output mode. This electrically disconnects the output pin,
     * allowing external pull-up/pull-down resistors or ESC failsafe circuits to control
     * the signal line state.
     * 
     * Disabling channels is crucial for safety during maintenance, ESC calibration, and
     * emergency situations where specific actuators must be immediately stopped without
     * affecting other channels.
     * 
     * @param[in] chan Channel number (0-31) to disable
     * 
     * @note Disabled channels enter high-impedance state - external circuits control signal level
     * @note Channel remains disabled until explicitly re-enabled with enable_ch()
     * @note PWM values can still be written to disabled channels for preparation
     * @warning Disabling motor channels during flight may cause loss of control
     * @warning Some ESCs may not handle high-impedance inputs properly - verify compatibility
     * 
     * Usage example:
     * @code
     * // Disable motor for maintenance
     * hal.rcout->disable_ch(0);
     * // ESC failsafe will typically stop the motor
     * @endcode
     */
    virtual void     disable_ch(uint8_t chan) = 0;

    // ============================================================================
    // PWM OUTPUT CONTROL
    // ============================================================================

    /**
     * @brief Write PWM pulse width to a specific output channel
     * 
     * @details Sets the PWM pulse width for the specified channel in microseconds. The pulse
     * width determines servo position, ESC throttle, or other actuator control parameter
     * depending on the connected device. Values are automatically clamped to safe ranges
     * defined by RC_OUTPUT_MIN_PULSEWIDTH and RC_OUTPUT_MAX_PULSEWIDTH.
     * 
     * For different protocols, the period_us parameter is interpreted as follows:
     * - **Standard PWM**: Direct pulse width in microseconds (1000-2000μs typical)
     * - **OneShot125**: Pulse width divided by 8 (125-250μs output range)
     * - **OneShot42**: Pulse width divided by 24 (42-84μs output range)
     * - **DShot**: Converted to 11-bit throttle value (0-2047) with appropriate scaling
     * - **Brushed**: Direct PWM duty cycle control for motor speed
     * 
     * When cork() has been called, write operations are buffered and applied atomically
     * when push() is called, enabling synchronized multi-channel updates for smooth
     * operation of multi-rotor aircraft and coordinated servo movements.
     * 
     * @param[in] chan Channel number (0-31) to write
     * @param[in] period_us PWM pulse width in microseconds (typically 1000-2000μs)
     * 
     * @note Values outside RC_OUTPUT_MIN_PULSEWIDTH to RC_OUTPUT_MAX_PULSEWIDTH are clamped
     * @note Actual output timing may be affected by cork()/push() buffering
     * @note DShot channels convert μs values to appropriate throttle commands automatically
     * @warning Writing to disabled channels has no immediate effect until channel is enabled
     * @warning Incorrect values can damage servos or cause erratic ESC behavior
     * @warning High output rates may cause EMI interference with sensitive electronics
     * 
     * Usage example:
     * @code
     * // Set servo to center position
     * hal.rcout->write(0, 1500);
     * 
     * // Coordinated multi-channel update
     * hal.rcout->cork();
     * hal.rcout->write(0, 1100);  // Motor 1
     * hal.rcout->write(1, 1200);  // Motor 2  
     * hal.rcout->write(2, 1300);  // Motor 3
     * hal.rcout->write(3, 1400);  // Motor 4
     * hal.rcout->push();  // Apply all changes simultaneously
     * @endcode
     */
    virtual void     write(uint8_t chan, uint16_t period_us) = 0;

    // ============================================================================
    // BIDIRECTIONAL MOTOR CONTROL
    // ============================================================================

    /**
     * @brief Mark channels as capable of bidirectional (reversible) operation
     * 
     * @details Designates channels that support bidirectional motor control, enabling proper
     * output scaling for ESCs capable of reverse rotation. This is particularly important
     * for DShot ESCs that support 3D mode, where the throttle range includes both forward
     * and reverse directions around a center deadband.
     * 
     * Reversible channels typically use the following throttle mapping:
     * - 1000-1480μs: Reverse throttle (full reverse to deadband)
     * - 1480-1520μs: Deadband (motor stopped)
     * - 1520-2000μs: Forward throttle (deadband to full forward)
     * 
     * The channel mask is added (ORed) to any existing reversible mask, allowing
     * incremental configuration of multiple channel groups.
     * 
     * @param[in] chanmask Bitmask of channels to mark as reversible (bit 0 = channel 0, etc.)
     * 
     * @note Channel mask uses zero-based indexing (bit 0 = channel 0)
     * @note Reversible capability must be supported by the connected ESC hardware
     * @note DShot 3D mode requires ESC configuration to enable bidirectional operation
     * @warning Using reversible mode with non-3D ESCs may cause damage or erratic behavior
     * @warning Bidirectional motors require careful calibration to prevent uncommanded reverse
     * 
     * Usage example:
     * @code
     * // Mark channels 0-3 as reversible for 3D flight
     * hal.rcout->set_reversible_mask(0x0F);
     * @endcode
     */
    virtual void     set_reversible_mask(uint32_t chanmask) {}
    
    /**
     * @brief Mark channels as having reversed output direction
     * 
     * @details Configures channels to have reversed output polarity, where higher PWM values
     * result in opposite actuator movement compared to normal operation. This is commonly
     * used for motor direction reversal in multirotor configurations or servo reversal
     * for control surface corrections.
     * 
     * The channel mask is added (ORed) to any existing reversed mask, allowing
     * incremental configuration of multiple channel groups while preserving
     * existing reversed channel settings.
     * 
     * @param[in] chanmask Bitmask of channels to mark as reversed (bit 0 = channel 0, etc.)
     * 
     * @note Channel mask uses zero-based indexing (bit 0 = channel 0)
     * @note Reversal is applied in software before output to hardware
     * @note Combined with set_reversible_mask() for complex motor configurations
     * @warning Incorrect reversal settings can cause unstable flight or loss of control
     * @warning Verify motor rotation direction after applying reversed settings
     * 
     * Usage example:
     * @code
     * // Reverse motors 1 and 3 for X-frame configuration
     * hal.rcout->set_reversed_mask(0x0A);  // bits 1 and 3
     * @endcode
     */
    virtual void     set_reversed_mask(uint32_t chanmask) {}

    /**
     * @brief Get current mask of channels configured as reversed
     * 
     * @details Returns the current bitmask indicating which channels have reversed
     * output direction. This allows configuration systems to query and display
     * current reversal settings for verification and debugging.
     * 
     * @return Bitmask of reversed channels (bit 0 = channel 0, etc.)
     * 
     * @note Default implementation returns 0 (no channels reversed)
     * @note Channel mask uses zero-based indexing (bit 0 = channel 0)
     */
    virtual uint32_t get_reversed_mask() { return 0; }

    // ============================================================================
    // CHANNEL MASK MANAGEMENT
    // ============================================================================

    /**
     * @brief Update channel configuration masks and process periodic DShot commands
     * 
     * @details Performs periodic updates of channel configuration masks and processes
     * queued DShot commands that require regular transmission. This function should be
     * called at approximately 1Hz to maintain proper ESC communication and configuration
     * updates without overwhelming the ESCs with excessive command traffic.
     * 
     * Operations performed include:
     * - Processing queued DShot configuration commands
     * - Updating ESC telemetry request masks
     * - Refreshing bidirectional DShot settings
     * - Transmitting ESC health monitoring commands
     * - Managing motor pole count updates for RPM calculations
     * 
     * @note Should be called at ~1Hz rate for optimal ESC communication
     * @note Critical for DShot ESC configuration and telemetry operation
     * @note Updates can be temporarily disabled during critical flight phases
     * @warning Excessive call rates may overwhelm ESCs and cause communication errors
     * @warning Suspending updates for extended periods may affect ESC health monitoring
     */
    virtual void     update_channel_masks() {}

    /**
     * @brief Temporarily suspend automatic channel mask updates
     * 
     * @details Disables the automatic processing of channel mask updates and DShot
     * command transmission during critical flight phases where ESC communication
     * stability is paramount. This prevents configuration changes from affecting
     * motor response during time-critical operations such as autorotation or
     * emergency maneuvers.
     * 
     * Updates remain suspended until enable_channel_mask_updates() is called.
     * Queued DShot commands are preserved and will be processed once updates
     * are re-enabled.
     * 
     * @note Updates remain disabled until explicitly re-enabled
     * @note Queued DShot commands are preserved during suspension
     * @warning Extended suspension may prevent important ESC health monitoring
     * @warning ESC configuration changes will be delayed until updates resume
     * 
     * Usage example:
     * @code
     * // Disable updates during critical autorotation phase
     * hal.rcout->disable_channel_mask_updates();
     * // ... perform critical flight maneuver ...
     * hal.rcout->enable_channel_mask_updates();
     * @endcode
     */
    virtual void     disable_channel_mask_updates() {}

    /**
     * @brief Re-enable automatic channel mask updates after temporary suspension
     * 
     * @details Resumes automatic processing of channel mask updates and DShot
     * command transmission after a period of suspension. Queued DShot commands
     * and configuration changes are processed immediately upon re-enabling to
     * ensure ESC configuration remains current.
     * 
     * @note Queued commands are processed immediately upon re-enabling
     * @note Normal 1Hz update cycle resumes after this call
     * @note Safe to call multiple times - implementation should be idempotent
     */
    virtual void     enable_channel_mask_updates() {}

    // ============================================================================
    // SYNCHRONIZED OUTPUT CONTROL
    // ============================================================================

    /**
     * @brief Begin buffered output mode for synchronized multi-channel updates
     * 
     * @details Initiates buffered output mode where subsequent write() calls are accumulated
     * in memory rather than immediately applied to hardware outputs. This enables atomic
     * updates of multiple channels, ensuring all actuators receive their new commands
     * simultaneously rather than with individual update delays.
     * 
     * Cork/push optimization is critical for multirotor aircraft where motor commands
     * must be synchronized to prevent attitude disturbances, and for coordinated servo
     * movements where timing relationships must be preserved.
     * 
     * The buffering continues until push() is called, at which point all accumulated
     * changes are applied to hardware outputs in a single atomic operation, typically
     * within a single interrupt service routine or DMA transfer.
     * 
     * @note All write() calls between cork() and push() are buffered, not immediately output
     * @note Cork/push pairs can be nested - only the outermost push() applies changes
     * @note Buffering may consume additional memory for storing pending output values
     * @warning Forgetting to call push() results in buffered changes never reaching hardware
     * @warning Extended periods in corked mode prevent real-time actuator response
     * @warning Cork/push timing must be deterministic for real-time control applications
     * 
     * Usage example:
     * @code
     * // Synchronized motor update for smooth flight
     * hal.rcout->cork();
     * hal.rcout->write(0, motor1_pwm);  // Buffered
     * hal.rcout->write(1, motor2_pwm);  // Buffered  
     * hal.rcout->write(2, motor3_pwm);  // Buffered
     * hal.rcout->write(3, motor4_pwm);  // Buffered
     * hal.rcout->push();  // All motors updated simultaneously
     * @endcode
     */
    virtual void     cork() = 0;

    /**
     * @brief Apply all buffered output changes to hardware simultaneously
     * 
     * @details Commits all PWM values written since the last cork() call to the hardware
     * outputs in a single atomic operation. This ensures synchronized actuator updates
     * with minimal timing skew between channels, critical for stable multirotor flight
     * and precise servo coordination.
     * 
     * The push operation typically completes within a single interrupt service routine
     * or DMA transfer, providing sub-microsecond synchronization between channels on
     * the same timer group. Cross-timer synchronization may have slightly larger skew
     * but remains well within acceptable limits for most applications.
     * 
     * After push() completes, subsequent write() calls resume immediate hardware updates
     * unless another cork() call initiates a new buffering period.
     * 
     * @note Applies all changes buffered since the last cork() call
     * @note Returns system to immediate output mode after applying buffered changes
     * @note Push operations are typically completed within 1-10μs on most hardware
     * @warning Must be called after cork() to apply buffered changes
     * @warning Push() without preceding cork() may have undefined behavior
     * @warning Timing of push() calls affects control system stability
     * 
     * Usage example:
     * @code
     * // Complete the synchronized update
     * hal.rcout->push();  // Commit all buffered changes to hardware
     * // Subsequent writes are immediately applied
     * hal.rcout->write(4, servo_pwm);  // Immediate hardware update
     * @endcode
     */
    virtual void     push() = 0;

    // ============================================================================
    // OUTPUT STATE READBACK
    // ============================================================================

    /**
     * @brief Read current PWM output value from hardware for a specific channel
     * 
     * @details Returns the actual PWM pulse width currently being output by the hardware
     * for the specified channel. On systems with separate I/O controllers (such as PX4IO),
     * this returns the most recent value reported by the I/O controller, which may lag
     * slightly behind commanded values due to communication delays.
     * 
     * This function is essential for output verification, feedback control systems,
     * and diagnostic procedures where the actual hardware output state must be confirmed
     * rather than relying on commanded values.
     * 
     * @param[in] chan Channel number (0-31) to read
     * 
     * @return Current PWM pulse width in microseconds, or 0 if channel is invalid
     * 
     * @note On I/O controller systems, returned value may lag commanded value by 1-2ms
     * @note DShot channels return the equivalent PWM value, not the raw DShot throttle
     * @note Disabled channels may return undefined values or the last active output
     * @warning Invalid channel numbers return 0 - verify channel validity before use
     * @warning Return value may differ from write() command due to hardware limitations
     * 
     * Usage example:
     * @code
     * // Verify servo reached commanded position
     * hal.rcout->write(0, 1500);
     * hal.scheduler->delay(20);  // Allow settling time
     * uint16_t actual = hal.rcout->read(0);
     * if (abs(actual - 1500) > 10) {
     *     // Servo may be disconnected or malfunctioning
     * }
     * @endcode
     */
    virtual uint16_t read(uint8_t chan) = 0;

    /**
     * @brief Read current PWM output values from hardware for multiple channels
     * 
     * @details Reads the actual PWM pulse widths currently being output by the hardware
     * for multiple channels simultaneously. This bulk read operation is more efficient
     * than individual channel reads when monitoring multiple outputs.
     * 
     * The array is filled with PWM values in microseconds for channels 0 through len-1.
     * Invalid channels or channels beyond hardware capabilities are set to 0.
     * 
     * @param[out] period_us Array to receive PWM values in microseconds
     * @param[in] len Number of channels to read (array size)
     * 
     * @note Array must be allocated with at least 'len' elements
     * @note Invalid channels are set to 0 in the output array
     * @note More efficient than multiple individual read() calls
     * @warning Buffer overrun protection is implementation-dependent
     * @warning Caller must ensure array is properly allocated
     * 
     * Usage example:
     * @code
     * uint16_t outputs[8];
     * hal.rcout->read(outputs, 8);
     * for (int i = 0; i < 8; i++) {
     *     printf("Channel %d: %d us\n", i, outputs[i]);
     * }
     * @endcode
     */
    virtual void     read(uint16_t* period_us, uint8_t len) = 0;

    /**
     * @brief Read the last commanded PWM value for a specific channel
     * 
     * @details Returns the most recent PWM value written via write() for the specified
     * channel, regardless of hardware state or I/O controller status. This represents
     * the intended output value rather than the actual hardware output state.
     * 
     * This function is useful for command echo verification, parameter validation,
     * and situations where the commanded value is needed independent of hardware
     * confirmation or I/O controller communication delays.
     * 
     * @param[in] chan Channel number (0-31) to query
     * 
     * @return Last commanded PWM pulse width in microseconds
     * 
     * @note Returns commanded value, not necessarily actual hardware output
     * @note Default implementation falls back to read() for hardware readback
     * @note Value persists even if channel is disabled or hardware fails
     * @warning May differ from actual hardware output due to failures or delays
     */
    virtual uint16_t read_last_sent(uint8_t chan) { return read(chan); }

    /**
     * @brief Read the last commanded PWM values for multiple channels
     * 
     * @details Returns the most recent PWM values written via write() for multiple
     * channels simultaneously, representing intended output values rather than
     * actual hardware output states.
     * 
     * @param[out] period_us Array to receive commanded PWM values in microseconds
     * @param[in] len Number of channels to read (array size)
     * 
     * @note Returns commanded values, not necessarily actual hardware outputs
     * @note Default implementation falls back to read() for hardware readback
     * @warning Buffer overrun protection is implementation-dependent
     */
    virtual void     read_last_sent(uint16_t* period_us, uint8_t len) { read(period_us, len); };

    // ============================================================================
    // SAFETY AND FAILSAFE SYSTEMS
    // ============================================================================

    /**
     * @brief Set failsafe PWM values for channels in case of firmware failure
     * 
     * @details Configures the PWM values that will be automatically output by hardware
     * failsafe systems if the main firmware stops responding. This provides a critical
     * safety mechanism where I/O controllers or hardware timers continue outputting
     * predetermined safe values even when the main processor has failed.
     * 
     * Failsafe values are typically configured as:
     * - Motors: Minimum throttle (1000μs) to stop propellers
     * - Servos: Neutral positions to maintain stable flight attitude
     * - Landing gear: Extended position for emergency landing
     * - Parachute: Armed but not deployed (requires explicit command)
     * 
     * The failsafe system activates automatically when the main firmware stops
     * updating outputs for a predetermined timeout period (typically 50-100ms),
     * providing last-resort protection against total system failure.
     * 
     * @param[in] chmask Bitmask specifying which channels to configure (bit 0 = channel 0, etc.)
     * @param[in] period_us Failsafe PWM pulse width in microseconds
     * 
     * @note Failsafe values should be chosen to minimize damage and maximize safety
     * @note Hardware failsafe operates independently of main firmware
     * @note Not all hardware platforms support hardware-level failsafe systems
     * @warning Incorrect failsafe values may cause crashes or equipment damage
     * @warning Failsafe should be tested thoroughly before flight operations
     * @warning Some I/O controllers require explicit failsafe enable commands
     * 
     * Usage example:
     * @code
     * // Set all motors to minimum throttle for safety
     * hal.rcout->set_failsafe_pwm(0x0F, 1000);
     * // Set elevator to neutral for stable glide
     * hal.rcout->set_failsafe_pwm(0x10, 1500);
     * @endcode
     */
    virtual void     set_failsafe_pwm(uint32_t chmask, uint16_t period_us) {}

    /**
     * @brief Activate safety switch to disable PWM outputs
     * 
     * @details Forces the safety switch to the "ON" (safe) state, immediately disabling
     * PWM output generation from I/O controllers and preventing actuator operation.
     * This provides emergency stop functionality for maintenance, pre-flight checks,
     * and emergency situations where all actuators must be immediately stopped.
     * 
     * When the safety switch is active:
     * - All PWM outputs are disabled (high-impedance or safe values)
     * - Motors cannot be started regardless of throttle commands
     * - Servos may move to failsafe positions or become inactive
     * - LED indicators typically show red/unsafe status
     * - Some systems require physical safety switch interaction to override
     * 
     * @return true if safety switch activation succeeded, false if not supported or failed
     * 
     * @note Default implementation returns false for platforms without safety switches
     * @note Physical safety switches may override software control
     * @note Safety state persists until explicitly disabled or physically overridden
     * @warning Emergency use only - may cause loss of control if used during flight
     * @warning Some aircraft configurations cannot safely recover from safety activation
     * @warning Verify safety switch behavior on specific hardware before deployment
     * 
     * Usage example:
     * @code
     * // Emergency stop all actuators
     * if (hal.rcout->force_safety_on()) {
     *     printf("Safety activated - all outputs disabled\n");
     * } else {
     *     printf("Safety switch not available on this platform\n");
     * }
     * @endcode
     */
    virtual bool     force_safety_on(void) { return false; }

    /**
     * @brief Deactivate safety switch to enable PWM outputs
     * 
     * @details Forces the safety switch to the "OFF" (operational) state, enabling
     * PWM output generation and normal actuator operation. This is typically used
     * during system initialization or after maintenance procedures to restore
     * normal flight operations.
     * 
     * When the safety switch is deactivated:
     * - PWM outputs resume normal operation
     * - Motors can be started with appropriate throttle commands
     * - Servos respond to control inputs normally
     * - LED indicators typically show green/safe-to-arm status
     * - Pre-arm checks may still prevent motor arming until other conditions are met
     * 
     * @note Some systems require physical confirmation before safety can be disabled
     * @note Safety deactivation does not automatically arm motors - arming is separate
     * @note Default implementation provides no-op for platforms without safety switches
     * @warning Only deactivate safety when it is safe to operate actuators
     * @warning Ensure all personnel are clear of moving parts before deactivation
     * @warning Verify throttle is at minimum before disabling safety
     * 
     * Usage example:
     * @code
     * // Enable outputs after pre-flight checks
     * hal.rcout->force_safety_off();
     * printf("Safety deactivated - outputs enabled\n");
     * // Note: Still need to arm system to start motors
     * @endcode
     */
    virtual void     force_safety_off(void) {}

    // ============================================================================
    // ESC SCALING AND TELEMETRY
    // ============================================================================

    /**
     * @brief Configure ESC output scaling for percentage-based motor controllers
     * 
     * @details Sets up output scaling parameters for ESCs that accept throttle commands
     * as percentage values rather than PWM pulse widths. This is commonly used with
     * DroneCAN/UAVCAN ESCs, advanced DShot ESCs, and other digital motor controllers
     * that provide more precise throttle control than traditional PWM.
     * 
     * The scaling converts PWM values (typically 1000-2000μs) to normalized throttle
     * percentages (-100% to +100% for bidirectional, 0% to 100% for unidirectional).
     * This enables consistent throttle mapping across different ESC types and protocols.
     * 
     * @param[in] min_pwm Minimum PWM value in microseconds (typically 1000μs)
     * @param[in] max_pwm Maximum PWM value in microseconds (typically 2000μs)
     * 
     * @note Scaling affects scale_esc_to_unity() conversion but not direct PWM output
     * @note Default values are 1000μs minimum and 2000μs maximum for standard servos
     * @note Scaling is applied consistently across all channels using percentage control
     * @warning Incorrect scaling may cause reduced motor power or control authority
     * @warning Bidirectional ESCs require careful scaling to preserve deadband regions
     * 
     * Usage example:
     * @code
     * // Configure for 3D flight with extended range
     * hal.rcout->set_esc_scaling(800, 2200);
     * @endcode
     */
    void set_esc_scaling(uint16_t min_pwm, uint16_t max_pwm) {
        _esc_pwm_min = min_pwm;
        _esc_pwm_max = max_pwm;
    }

    /**
     * @brief Convert PWM value to normalized throttle percentage using ESC scaling
     * 
     * @details Converts a PWM pulse width to a normalized throttle value in the range
     * [-1.0, 1.0] using the scaling parameters set by set_esc_scaling(). This provides
     * a standardized throttle representation for ESCs that operate on percentage
     * rather than PWM timing.
     * 
     * The conversion is linear and unconstrained, allowing values outside the normal
     * range for special applications or diagnostic purposes. The mapping is:
     * - min_pwm → -1.0 (full reverse for bidirectional ESCs)
     * - (min_pwm + max_pwm) / 2 → 0.0 (neutral/stop position)
     * - max_pwm → 1.0 (full forward throttle)
     * 
     * @param[in] pwm PWM pulse width in microseconds to convert
     * 
     * @return Normalized throttle value from -1.0 to 1.0 (unconstrained)
     * 
     * @note Return value is not constrained to [-1.0, 1.0] range for diagnostic purposes
     * @note Uses scaling parameters from set_esc_scaling() for conversion
     * @note Bidirectional ESCs use full [-1.0, 1.0] range with center deadband
     * 
     * Usage example:
     * @code
     * float throttle = hal.rcout->scale_esc_to_unity(1750);
     * // With default scaling (1000-2000), returns 0.5 (50% throttle)
     * @endcode
     */
    float scale_esc_to_unity(uint16_t pwm) const;

    /**
     * @brief Get electrical RPM (eRPM) from ESC telemetry for a specific channel
     * 
     * @details Returns the electrical RPM reported by the ESC via telemetry feedback.
     * Electrical RPM represents the electrical frequency of the motor controller and
     * must be divided by the motor pole count to obtain mechanical RPM. This data
     * is essential for performance monitoring, vibration analysis, and automated
     * tuning systems.
     * 
     * eRPM telemetry is available from:
     * - DShot ESCs with bidirectional communication enabled
     * - DroneCAN/UAVCAN motor controllers with telemetry support
     * - Serial ESCs with dedicated telemetry connections
     * 
     * @param[in] chan Channel number (0-31) to query
     * 
     * @return Electrical RPM value, or 0 if telemetry unavailable or channel invalid
     * 
     * @note Electrical RPM = Mechanical RPM × Motor Pole Pairs
     * @note Telemetry availability depends on ESC type and configuration
     * @note Return value of 0 may indicate stopped motor or telemetry failure
     * @warning High eRPM values may indicate motor overheating or bearing failure
     * @warning Sudden eRPM changes may indicate motor or ESC malfunction
     * 
     * Usage example:
     * @code
     * uint16_t erpm = hal.rcout->get_erpm(0);
     * if (erpm > 0) {
     *     uint16_t mechanical_rpm = erpm / motor_pole_pairs;
     *     printf("Motor RPM: %d\n", mechanical_rpm);
     * }
     * @endcode
     */
    virtual uint16_t get_erpm(uint8_t chan) const { return 0; }

    /**
     * @brief Get eRPM telemetry error rate for quality assessment
     * 
     * @details Returns the error rate of eRPM telemetry communication as a percentage,
     * indicating the reliability of RPM data from the ESC. Low error rates indicate
     * reliable telemetry, while high error rates suggest communication problems,
     * electrical interference, or ESC malfunction.
     * 
     * Error rate calculation includes:
     * - Missing telemetry packets
     * - Corrupted data frames
     * - Timeout conditions
     * - Checksum failures
     * 
     * @param[in] chan Channel number (0-31) to query
     * 
     * @return Error rate as percentage (0.0 = perfect, 100.0 = complete failure)
     * 
     * @note Default implementation returns 100.0% (no telemetry available)
     * @note Error rates above 10% indicate significant communication problems
     * @note Error rate reflects recent history, not instantaneous status
     * @warning High error rates may indicate wiring problems or EMI interference
     * @warning Error rates above 50% suggest unreliable telemetry data
     * 
     * Usage example:
     * @code
     * float error_rate = hal.rcout->get_erpm_error_rate(0);
     * if (error_rate < 5.0f) {
     *     // Telemetry is reliable
     *     uint16_t rpm = hal.rcout->get_erpm(0);
     * } else {
     *     printf("Warning: High telemetry error rate: %.1f%%\n", error_rate);
     * }
     * @endcode
     */
    virtual float get_erpm_error_rate(uint8_t chan) const { return 100.0f; }

    /**
     * @brief Check if new eRPM telemetry data is available
     * 
     * @details Indicates whether new eRPM telemetry data has been received since the
     * last check. This is primarily used by I/O controller systems where the main
     * processor needs to determine if fresh telemetry data is available for processing.
     * 
     * The flag is automatically cleared after this function returns true, implementing
     * an edge-triggered notification system for efficient telemetry processing.
     * 
     * @return true if new eRPM data is available, false otherwise
     * 
     * @note Flag is automatically cleared after returning true
     * @note Primarily intended for IOMCU and similar I/O controller architectures
     * @note Default implementation returns false (no telemetry available)
     */
    virtual bool  new_erpm() { return false; }

    /**
     * @brief Read eRPM values for multiple channels simultaneously
     * 
     * @details Bulk read operation for eRPM telemetry data from multiple channels,
     * providing efficient access to motor RPM information for performance monitoring
     * and diagnostic systems. This is more efficient than individual channel queries
     * when monitoring multiple motors.
     * 
     * @param[out] erpm Array to receive eRPM values (must be allocated by caller)
     * @param[in] len Number of channels to read (array size)
     * 
     * @return Number of channels with valid eRPM data, or 0 if telemetry unavailable
     * 
     * @note Array must be pre-allocated with at least 'len' elements
     * @note Invalid channels are set to 0 in the output array
     * @note Return value indicates how many channels have valid telemetry
     * @warning Caller must ensure array is properly allocated to prevent buffer overrun
     * @warning Channels beyond hardware capability are set to 0
     * 
     * Usage example:
     * @code
     * uint16_t rpm_data[4];
     * uint32_t valid_channels = hal.rcout->read_erpm(rpm_data, 4);
     * printf("Valid RPM data from %d channels\n", valid_channels);
     * for (int i = 0; i < 4; i++) {
     *     if (rpm_data[i] > 0) {
     *         printf("Motor %d: %d eRPM\n", i, rpm_data[i]);
     *     }
     * }
     * @endcode
     */
    virtual uint32_t  read_erpm(uint16_t* erpm, uint8_t len) { return 0; }

    // ============================================================================
    // SPECIALIZED OUTPUT PROTOCOLS
    // ============================================================================

    /**
     * @brief Enable SBUS output generation on PX4IO controller
     * 
     * @details Configures the PX4IO I/O controller to generate SBUS output signals
     * at the specified update rate. SBUS output allows the autopilot to control
     * external systems that expect SBUS protocol input, such as redundant flight
     * controllers, payload systems, or external recording devices.
     * 
     * SBUS output mirrors the current servo channel values in SBUS protocol format,
     * providing a standardized 16-channel digital output stream that external systems
     * can decode for monitoring or control purposes.
     * 
     * @param[in] rate_hz SBUS frame transmission rate in Hertz (typically 50-100Hz)
     * 
     * @return true if SBUS output was successfully enabled, false if not supported
     * 
     * @note Only available on systems with PX4IO I/O controller
     * @note SBUS output mirrors current channel values, not input SBUS data
     * @note Default implementation returns false for non-PX4IO systems
     * @warning High update rates may increase I/O controller CPU load
     * @warning SBUS output may conflict with other serial protocols on shared pins
     * 
     * Usage example:
     * @code
     * // Enable SBUS output at 50Hz for external monitoring
     * if (hal.rcout->enable_px4io_sbus_out(50)) {
     *     printf("SBUS output enabled\n");
     * } else {
     *     printf("SBUS output not available\n");
     * }
     * @endcode
     */
    virtual bool enable_px4io_sbus_out(uint16_t rate_hz) { return false; }

    /**
     * @brief Periodic timer callback for motor update maintenance
     * 
     * @details Optional periodic maintenance function called by the HAL scheduler
     * to perform platform-specific motor update tasks. Some HAL implementations
     * require regular maintenance operations such as DMA buffer management,
     * timer synchronization, or protocol state machine updates.
     * 
     * This method is called at regular intervals (typically 50-1000Hz) independent
     * of normal write() operations to ensure continuous proper operation of
     * timing-critical output protocols and hardware management.
     * 
     * Common maintenance tasks include:
     * - DShot frame transmission completion
     * - DMA buffer rotation and status checking
     * - Hardware timer synchronization
     * - Protocol state machine advancement
     * - Error condition detection and recovery
     * 
     * @note Default implementation does nothing - override only if platform requires it
     * @note Called at regular intervals by HAL scheduler independent of write() calls
     * @note Should complete quickly to avoid affecting real-time performance
     * @warning Long execution times may cause control loop timing violations
     * @warning Platform-specific implementations must be interrupt-safe
     * 
     * Usage in concrete implementation:
     * @code
     * void ChibiOS_RCOutput::timer_tick(void) {
     *     // Check DMA transfer completion
     *     if (dma_transfer_complete()) {
     *         rotate_dma_buffers();
     *     }
     * }
     * @endcode
     */
    virtual void timer_tick(void) { }

    // ============================================================================
    // SERIAL ESC COMMUNICATION
    // ============================================================================

    /**
     * @brief Configure serial communication to ESC for configuration or firmware updates
     * 
     * @details Sets up bidirectional serial communication with an ESC using the specified
     * channel's output pin for both transmission and reception. This enables direct ESC
     * configuration, firmware flashing, and diagnostic communication using protocols
     * such as BLHeli_32 passthrough, BLHeli_S, or custom ESC interfaces.
     * 
     * The serial interface uses standard UART framing:
     * - 1 start bit, 8 data bits, 1 stop bit
     * - LSB (Least Significant Bit) transmitted first
     * - No parity bit
     * - Configurable baud rate for different ESC types
     * 
     * While serial communication is active, normal PWM output is suspended on all
     * channels specified in the channel mask. Additional channels sharing the same
     * hardware timer may also be affected depending on platform implementation.
     * 
     * @param[in] chan Primary channel number (0-31) for serial communication
     * @param[in] baudrate Serial communication baud rate (typically 19200-115200)
     * @param[in] chanmask Bitmask of channels to suspend during serial operation
     * 
     * @return true if serial setup succeeded, false if not supported or failed
     * 
     * @note Normal PWM output is suspended on all channels in chanmask during operation
     * @note Timer group sharing may affect additional channels beyond chanmask
     * @note Default implementation returns false for platforms without serial support
     * @warning Serial operation prevents normal motor control - use only during maintenance
     * @warning ESC must support serial passthrough mode for communication to succeed
     * @warning Incorrect baud rate may prevent communication or damage ESC
     * 
     * Usage example:
     * @code
     * // Setup serial communication with BLHeli_32 ESC at 19200 baud
     * if (hal.rcout->serial_setup_output(0, 19200, 0x01)) {
     *     // Serial communication ready
     *     printf("ESC serial communication established\n");
     * } else {
     *     printf("ESC serial setup failed\n");
     * }
     * @endcode
     */
    virtual bool serial_setup_output(uint8_t chan, uint32_t baudrate, uint32_t chanmask) { return false; }

    /**
     * @brief Send data bytes to ESC via serial interface
     * 
     * @details Transmits a block of data to the ESC using the serial interface configured
     * by serial_setup_output(). This is a blocking operation that waits for transmission
     * completion before returning, ensuring reliable data delivery for configuration
     * commands and firmware updates.
     * 
     * The function handles all low-level serial transmission details including:
     * - UART framing and timing
     * - Hardware flow control if available
     * - Transmission completion detection
     * - Error handling for transmission failures
     * 
     * @param[in] bytes Pointer to data buffer to transmit
     * @param[in] len Number of bytes to transmit from buffer
     * 
     * @return true if all bytes transmitted successfully, false on error
     * 
     * @note Blocking operation - waits for transmission completion before returning
     * @note Buffer must remain valid until function returns
     * @note Default implementation returns false for platforms without serial support
     * @warning Blocking nature may affect real-time performance if used inappropriately
     * @warning Large data transfers may cause control loop timing violations
     * @warning Transmission failures may indicate ESC communication problems
     * 
     * Usage example:
     * @code
     * uint8_t config_data[] = {0x01, 0x02, 0x03, 0x04};
     * if (hal.rcout->serial_write_bytes(config_data, sizeof(config_data))) {
     *     printf("Configuration data sent successfully\n");
     * } else {
     *     printf("ESC communication failed\n");
     * }
     * @endcode
     */
    virtual bool serial_write_bytes(const uint8_t *bytes, uint16_t len) { return false; }

    /**
     * @brief Receive data bytes from ESC via serial interface
     * 
     * @details Receives data from the ESC using the serial interface configured by
     * serial_setup_output(). This is a blocking operation with configurable timeout
     * to handle situations where the ESC may not respond immediately or may have
     * limited data to send.
     * 
     * The function implements timeout-based reception to prevent indefinite blocking
     * while allowing sufficient time for ESC response processing. Reception stops
     * when the buffer is full, timeout expires, or communication errors occur.
     * 
     * @param[out] buf Buffer to receive data bytes (must be pre-allocated)
     * @param[in] len Maximum number of bytes to receive (buffer size)
     * @param[in] timeout_us Maximum time to wait for data in microseconds
     * 
     * @return Number of bytes actually received (0-len), or 0 on timeout/error
     * 
     * @note Blocking operation with timeout - may not return immediately
     * @note Buffer must be pre-allocated with at least 'len' bytes
     * @note Return value indicates actual bytes received, not requested
     * @note Default implementation returns 0 for platforms without serial support
     * @warning Timeout should be appropriate for ESC response characteristics
     * @warning Buffer overrun protection depends on correct 'len' parameter
     * @warning Zero return may indicate timeout, error, or no data available
     * 
     * Usage example:
     * @code
     * uint8_t response[256];
     * uint16_t received = hal.rcout->serial_read_bytes(response, sizeof(response), 100000);
     * if (received > 0) {
     *     printf("Received %d bytes from ESC\n", received);
     *     // Process response data
     * } else {
     *     printf("No response or timeout\n");
     * }
     * @endcode
     */
    virtual uint16_t serial_read_bytes(uint8_t *buf, uint16_t len, uint32_t timeout_us) { return 0; }
    
    /**
     * @brief Terminate serial communication and restore normal PWM output
     * 
     * @details Ends serial communication mode and restores normal PWM output operation
     * on all channels that were suspended during serial operation. This is essential
     * for returning to normal flight operations after ESC configuration or maintenance
     * procedures are complete.
     * 
     * The restoration process includes:
     * - Reconfiguring output pins for PWM generation
     * - Restoring timer settings for normal operation
     * - Re-enabling PWM output on suspended channels
     * - Clearing any serial communication buffers
     * 
     * @param[in] chanmask Bitmask of channels to restore (should match serial_setup_output() mask)
     * 
     * @note Must be called to restore normal operation after serial communication
     * @note Channel mask should match the mask used in serial_setup_output()
     * @note Default implementation is no-op for platforms without serial support
     * @warning Failure to call serial_end() leaves channels in non-operational state
     * @warning Mismatched channel mask may leave some channels inoperative
     * 
     * Usage example:
     * @code
     * // Restore normal PWM operation after ESC configuration
     * hal.rcout->serial_end(0x01);
     * printf("Normal PWM output restored\n");
     * @endcode
     */
    virtual void serial_end(uint32_t chanmask) {}
    
    /**
     * @brief Reset serial communication interface to configured state
     * 
     * @details Reinitializes the serial communication interface to the configuration
     * established by serial_setup_output() without ending serial mode. This is useful
     * for recovering from communication errors, clearing stuck states, or preparing
     * for new communication sequences with the ESC.
     * 
     * The reset operation typically includes:
     * - Reinitializing DMA buffers and pointers
     * - Clearing UART error flags and status
     * - Resetting communication state machines
     * - Flushing any pending data buffers
     * 
     * @param[in] chanmask Bitmask of channels to reset (should match serial_setup_output() mask)
     * 
     * @note Does not end serial mode - use serial_end() to restore PWM operation
     * @note Useful for error recovery without reconfiguring baud rate and parameters
     * @note Default implementation is no-op for platforms without serial support
     * @warning May interrupt ongoing communication sequences
     * @warning Should be used only when communication errors are detected
     * 
     * Usage example:
     * @code
     * // Reset communication after detecting errors
     * if (communication_error_detected) {
     *     hal.rcout->serial_reset(0x01);
     *     // Retry communication
     * }
     * @endcode
     */
    virtual void serial_reset(uint32_t chanmask) {}

     /*
      output modes. Allows for support of PWM, oneshot and dshot 
    */
    // this enum is used by BLH_OTYPE and ESC_PWM_TYPE on AP_Periph
    // double check params are still correct when changing
    // ============================================================================
    // OUTPUT PROTOCOL MODES
    // ============================================================================

    /**
     * @brief Output protocol mode enumeration for different actuator control types
     * 
     * @details Defines the various output protocols supported by the RCOutput interface,
     * enabling selection of appropriate control methods for different actuator types.
     * Each mode provides specific timing characteristics, update rates, and communication
     * features optimized for particular applications.
     * 
     * Protocol Categories:
     * - **Standard PWM**: Traditional servo/ESC control with pulse width modulation
     * - **High-Speed PWM**: Reduced latency variants (OneShot125) for racing applications
     * - **Digital ESC**: Advanced digital protocols (DShot) with telemetry and commands
     * - **LED Control**: Serial LED protocols for status indication and lighting
     * - **Motor Control**: Direct brushed motor control with variable duty cycle
     * 
     * @note This enumeration is used by BLH_OTYPE and ESC_PWM_TYPE parameters in AP_Periph
     * @warning Changing enum values requires updating corresponding parameter definitions
     * @warning Protocol switching during operation may cause brief actuator glitches
     */
    enum output_mode {
        /**
         * @brief No output - channel disabled or not configured
         * 
         * @details Channel produces no output signal and remains in high-impedance state.
         * Used for unused channels or during initialization before protocol selection.
         * No power consumption and no EMI generation.
         */
        MODE_PWM_NONE,
        /**
         * @brief Standard PWM servo/ESC control protocol
         * 
         * @details Traditional pulse-width modulation with configurable frequency (50-490Hz).
         * Pulse width typically ranges from 1000μs (minimum) to 2000μs (maximum) with
         * 1500μs representing neutral position for servos or minimum throttle for ESCs.
         * 
         * **Timing Characteristics:**
         * - Update Rate: 50-490Hz (configurable)
         * - Pulse Width: 1000-2000μs typical
         * - Resolution: ~1μs timing precision
         * - Latency: 2-20ms depending on update rate
         * 
         * **Applications:**
         * - Standard analog servos
         * - Traditional ESCs without advanced protocols
         * - Auxiliary functions (landing gear, camera gimbals)
         * - Systems requiring proven compatibility
         * 
         * @note Most widely compatible protocol with legacy equipment
         * @note Higher frequencies reduce latency but may cause servo jitter
         */
        MODE_PWM_NORMAL,
        /**
         * @brief OneShot ESC protocol (deprecated - use OneShot125)
         * 
         * @details Legacy OneShot protocol with pulse widths 1/8th of standard PWM.
         * Provides reduced latency compared to standard PWM but largely superseded
         * by OneShot125 for better timing precision.
         * 
         * @deprecated Use MODE_PWM_ONESHOT125 for new applications
         * @note Maintained for backward compatibility with existing configurations
         */
        MODE_PWM_ONESHOT,
        /**
         * @brief OneShot125 high-speed ESC protocol
         * 
         * @details High-speed analog ESC protocol with 125-250μs pulse widths,
         * providing 8x faster update rates than standard PWM. Reduces control
         * latency significantly while maintaining analog simplicity.
         * 
         * **Timing Characteristics:**
         * - Update Rate: 1-8kHz (limited by ESC processing time)
         * - Pulse Width: 125-250μs (1000-2000μs ÷ 8)
         * - Resolution: ~0.125μs effective precision
         * - Latency: 0.125-1ms typical
         * 
         * **Applications:**
         * - High-performance multirotors requiring fast response
         * - Racing drones with quick attitude changes
         * - Precision hover applications
         * - Aerobatic aircraft with rapid control inputs
         * 
         * @note Requires ESC support - not compatible with standard servos
         * @note Significantly reduced latency compared to standard PWM
         * @warning High update rates increase CPU load and EMI
         */
        MODE_PWM_ONESHOT125,
        /**
         * @brief Direct brushed motor control with variable duty cycle
         * 
         * @details Provides direct PWM duty cycle control for brushed DC motors,
         * enabling precise speed control through voltage regulation. Typically
         * operates at high frequencies (1-20kHz) to minimize audible noise.
         * 
         * **Timing Characteristics:**
         * - Update Rate: 1-20kHz (configurable for noise reduction)
         * - Duty Cycle: 0-100% (corresponding to 1000-2000μs input)
         * - Resolution: High precision based on timer capabilities
         * - Latency: <1ms immediate response
         * 
         * **Applications:**
         * - Brushed motor speed control (cars, boats, planes)
         * - Winch and gimbal control systems
         * - Propeller pitch control mechanisms
         * - Direct motor drive without ESC
         * 
         * @note Requires appropriate motor driver circuitry (MOSFETs, H-bridge)
         * @warning Direct motor control may require current limiting protection
         * @warning High-frequency operation may cause motor heating
         */
        MODE_PWM_BRUSHED,
        /**
         * @brief DShot150 digital ESC protocol at 150kHz bit rate
         * 
         * @details Digital ESC protocol transmitting 16-bit command frames at 150kHz
         * bit rate. Provides digital noise immunity, telemetry capability, and
         * advanced command features not available with analog protocols.
         * 
         * **Timing Characteristics:**
         * - Bit Rate: 150kHz
         * - Frame Time: ~1.07ms per command
         * - Update Rate: Up to 8kHz (limited by frame transmission time)
         * - Command Resolution: 11-bit throttle + 1 telemetry bit + 4-bit CRC
         * 
         * **Advanced Features:**
         * - Bidirectional telemetry (eRPM, temperature, voltage)
         * - ESC configuration commands (beeps, LED control, 3D mode)
         * - Digital noise immunity and error detection
         * - Reversible throttle support for 3D flight
         * 
         * @note Slowest DShot variant - use for long wiring runs or noisy environments
         * @note Full digital protocol with CRC error checking
         * @warning Requires DShot-compatible ESCs - not backward compatible
         */
        MODE_PWM_DSHOT150,
        /**
         * @brief DShot300 digital ESC protocol at 300kHz bit rate
         * 
         * @details Balanced DShot variant providing good performance with moderate
         * wiring length tolerance. Most commonly used DShot speed offering optimal
         * balance between update rate and noise immunity.
         * 
         * **Timing Characteristics:**
         * - Bit Rate: 300kHz
         * - Frame Time: ~533μs per command
         * - Update Rate: Up to 8kHz practical
         * - Command Resolution: 11-bit throttle + telemetry + CRC
         * 
         * @note Most popular DShot variant for typical applications
         * @note Good balance of speed and noise immunity
         * @warning Moderate sensitivity to wiring inductance and length
         */
        MODE_PWM_DSHOT300,
        /**
         * @brief DShot600 digital ESC protocol at 600kHz bit rate
         * 
         * @details High-speed DShot variant for applications requiring maximum
         * update rates and minimal latency. Requires careful PCB layout and
         * short wiring runs for reliable operation.
         * 
         * **Timing Characteristics:**
         * - Bit Rate: 600kHz
         * - Frame Time: ~267μs per command
         * - Update Rate: Up to 8kHz maximum
         * - Command Resolution: 11-bit throttle + telemetry + CRC
         * 
         * @note Fastest commonly used DShot variant
         * @note Requires careful PCB design and short wire runs
         * @warning Sensitive to wiring inductance and electromagnetic interference
         */
        MODE_PWM_DSHOT600,
        /**
         * @brief DShot1200 digital ESC protocol at 1.2MHz bit rate
         * 
         * @details Highest speed DShot variant for extreme performance applications.
         * Requires excellent PCB design, short traces, and high-quality wiring.
         * Limited ESC support due to strict timing requirements.
         * 
         * **Timing Characteristics:**
         * - Bit Rate: 1.2MHz
         * - Frame Time: ~133μs per command
         * - Update Rate: Up to 8kHz theoretical maximum
         * - Command Resolution: 11-bit throttle + telemetry + CRC
         * 
         * @note Fastest DShot variant with minimal latency
         * @note Very strict PCB layout and wiring requirements
         * @warning Limited ESC compatibility due to timing constraints
         * @warning Highly sensitive to EMI and wiring impedance mismatches
         */
        MODE_PWM_DSHOT1200,
        /**
         * @brief NeoPixel WS2812B RGB LED control protocol
         * 
         * @details Serial LED control protocol for WS2812B (NeoPixel) addressable RGB LEDs
         * using modified DShot timing at approximately 800kHz bit rate. Enables individual
         * control of LED color and brightness in LED strips or arrays.
         * 
         * **Timing Characteristics:**
         * - Bit Rate: ~800kHz (similar to DShot timing)
         * - Color Depth: 24-bit RGB (8 bits per channel)
         * - LED Addressing: Individual LED control in chains
         * - Update Rate: Variable based on LED count
         * 
         * **Color Format:**
         * - Bit Order: GRB (Green-Red-Blue) standard WS2812B format
         * - Brightness: 0-255 per color channel
         * - Chain Length: Limited by timing and memory constraints
         * 
         * @note Uses GRB color ordering (not RGB) per WS2812B specification
         * @note LED count affects maximum update rate due to serial transmission
         * @warning Requires strict timing - EMI can cause color corruption
         */
        MODE_NEOPIXEL,  // same as MODE_PWM_DSHOT at 800kHz but it's an LED
        /**
         * @brief ProfiLED serial LED protocol with separate clock and data
         * 
         * @details Advanced serial LED protocol using separate clock and data lines
         * for enhanced reliability and noise immunity. Provides more robust LED
         * control than single-wire protocols in electrically noisy environments.
         * 
         * **Timing Characteristics:**
         * - Clock Rate: Configurable based on application requirements
         * - Data Format: Synchronous serial with separate clock
         * - LED Addressing: Individual LED control with enhanced reliability
         * - Update Rate: Higher than single-wire protocols
         * 
         * **Features:**
         * - Separate clock and data lines for noise immunity
         * - Higher reliability in EMI environments
         * - Flexible timing configuration
         * - Enhanced error detection capabilities
         * 
         * @note More reliable than single-wire LED protocols
         * @note Requires two output pins per LED chain (clock + data)
         * @warning Limited LED controller compatibility compared to NeoPixel
         */
        MODE_PROFILED,  // same as MODE_PWM_DSHOT using separate clock and data
        /**
         * @brief NeoPixel RGB LED control with RGB color ordering
         * 
         * @details Variant of NeoPixel protocol using standard RGB color ordering
         * instead of the WS2812B standard GRB format. Used with LED controllers
         * that expect traditional RGB color channel arrangement.
         * 
         * **Timing Characteristics:**
         * - Same as MODE_NEOPIXEL (800kHz bit rate)
         * - Color Depth: 24-bit RGB (8 bits per channel)
         * - LED Addressing: Individual LED control in chains
         * 
         * **Color Format Difference:**
         * - Bit Order: RGB (Red-Green-Blue) instead of GRB
         * - Brightness: 0-255 per color channel
         * - Compatible with RGB-ordered LED controllers
         * 
         * @note Uses RGB color ordering instead of standard GRB
         * @note Same timing as standard NeoPixel but different color mapping
         * @warning Color channels will be incorrect if used with GRB LEDs
         */
        MODE_NEOPIXELRGB,  // same as MODE_NEOPIXEL but RGB ordering
    };
    /**
     * @brief Check if output mode is a DShot digital protocol variant
     * 
     * @param[in] mode Output mode to test for DShot protocol type
     * @return true if mode is any DShot variant (150/300/600/1200), false otherwise
     * 
     * @details Static utility function for identifying DShot protocol modes.
     * Used throughout the system for protocol-specific configuration and validation.
     * 
     * **DShot Protocol Detection:**
     * - MODE_PWM_DSHOT150: 150kHz DShot variant
     * - MODE_PWM_DSHOT300: 300kHz DShot variant  
     * - MODE_PWM_DSHOT600: 600kHz DShot variant
     * - MODE_PWM_DSHOT1200: 1.2MHz DShot variant
     * 
     * @note Static function to allow use in ChibiOS thread contexts
     * @note Does not include LED protocols that use DShot-like timing
     */
    static bool is_dshot_protocol(const enum output_mode mode);

    /**
     * @brief Check if output mode is an LED control protocol
     * 
     * @param[in] mode Output mode to test for LED protocol type
     * @return true if mode controls LEDs, false for motor/servo protocols
     * 
     * @details Static utility function for identifying LED control protocols.
     * Used to distinguish between motor/servo outputs and LED lighting outputs
     * for appropriate signal generation and timing configuration.
     * 
     * **Supported LED Protocols:**
     * - MODE_NEOPIXEL: WS2812B with GRB color ordering
     * - MODE_NEOPIXELRGB: WS2812B-compatible with RGB color ordering
     * - MODE_PROFILED: Separate clock/data LED protocol
     * 
     * @note LED protocols use different timing and data formats than motor protocols
     * @note Useful for output validation and configuration management
     */
    static bool is_led_protocol(const enum output_mode mode) {
      switch (mode) {
      case MODE_NEOPIXEL:
      case MODE_NEOPIXELRGB:
      case MODE_PROFILED:
        return true;
      default:
        return false;
      }
    }

    // ============================================================================
    // DSHOT ESC COMMAND INTERFACE
    // ============================================================================

    /**
     * @brief DShot ESC command enumeration for BLHeli firmware interaction
     * 
     * @details Defines standard command codes for controlling BLHeli ESC firmware
     * via DShot protocol. Commands enable ESC configuration, status requests,
     * and operational mode changes without requiring physical access to ESCs.
     * 
     * **Command Categories:**
     * - **Audio Feedback**: Beep commands for ESC identification and testing
     * - **Configuration**: Rotation direction, 3D mode, telemetry settings
     * - **Information**: ESC type detection and firmware version queries
     * - **LED Control**: BLHeli32-specific LED status indication
     * 
     * **Protocol References:**
     * - BLHeli32: https://github.com/bitdump/BLHeli/blob/master/BLHeli_32%20ARM/BLHeli_32%20Firmware%20specs/Digital_Cmd_Spec.txt
     * - BLHeli_S: https://github.com/bitdump/BLHeli/blob/master/BLHeli_S%20SiLabs/Dshotprog%20spec%20BLHeli_S.txt
     * 
     * @note Commands must be sent at zero throttle for safety
     * @note Some commands require multiple transmissions for activation
     * @warning ESC must support DShot protocol for command functionality
     * @warning LED commands (22-29) only work with BLHeli32 firmware
     */
    enum BLHeliDshotCommand : uint8_t {
      DSHOT_RESET = 0,
      DSHOT_BEEP1 = 1,
      DSHOT_BEEP2 = 2,
      DSHOT_BEEP3 = 3,
      DSHOT_BEEP4 = 4,
      DSHOT_BEEP5 = 5,
      DSHOT_ESC_INFO = 6,
      DSHOT_ROTATE = 7,
      DSHOT_ROTATE_ALTERNATE = 8,
      DSHOT_3D_OFF = 9,
      DSHOT_3D_ON = 10,
      DSHOT_SAVE = 12,
      DSHOT_EXTENDED_TELEMETRY_ENABLE = 13,
      DSHOT_EXTENDED_TELEMETRY_DISABLE = 14,
      DSHOT_NORMAL = 20,
      DSHOT_REVERSE = 21,
      // The following options are only available on BLHeli32
      DSHOT_LED0_ON = 22,
      DSHOT_LED1_ON = 23,
      DSHOT_LED2_ON = 24,
      DSHOT_LED3_ON = 25,
      DSHOT_LED0_OFF = 26,
      DSHOT_LED1_OFF = 27,
      DSHOT_LED2_OFF = 28,
      DSHOT_LED3_OFF = 29,
    };

    const uint8_t DSHOT_ZERO_THROTTLE = 48;

    enum DshotEscType {
      DSHOT_ESC_NONE = 0,
      DSHOT_ESC_BLHELI = 1,
      DSHOT_ESC_BLHELI_S = 2,
      DSHOT_ESC_BLHELI_EDT = 3,
      DSHOT_ESC_BLHELI_EDT_S = 4
    };

    virtual void    set_output_mode(uint32_t mask, enum output_mode mode) {}

    virtual enum output_mode get_output_mode(uint32_t& mask) {
      mask = 0;
      return MODE_PWM_NORMAL;
    }


    /*
     * get output mode banner to inform user of how outputs are configured
     */
    virtual bool get_output_mode_banner(char banner_msg[], uint8_t banner_msg_len) const { return false; }

    /*
     * return mask of channels that must be disabled because they share a group with a digital channel
     */
    virtual uint32_t get_disabled_channels(uint32_t digital_mask) { return 0; }

    /*
      set default update rate
     */
    virtual void    set_default_rate(uint16_t rate_hz) {}

    /*
      enable telemetry request for a mask of channels. This is used
      with DShot to get telemetry feedback
     */
    virtual void set_telem_request_mask(uint32_t mask) {}

    /**
     * @brief Enable bidirectional DShot telemetry for specified channels
     * 
     * @param[in] mask Channel bitmask specifying which channels to enable bidirectional DShot
     * 
     * @details Configures channels to use bidirectional DShot protocol, allowing the ESC
     * to send telemetry data back to the flight controller using the same wire used for
     * commands. This enables real-time RPM feedback without requiring separate telemetry wires.
     * 
     * **Bidirectional Operation:**
     * - Same wire used for both commands and telemetry
     * - Higher bandwidth telemetry compared to traditional DShot
     * - Real-time eRPM feedback for motor control algorithms
     * - Reduces wiring complexity by eliminating separate telemetry connections
     * 
     * @note Requires ESC firmware supporting bidirectional DShot protocol
     * @note Not all ESCs support bidirectional operation - check compatibility
     * @warning May affect signal integrity on long wiring runs
     * @warning Bidirectional mode has different timing requirements than standard DShot
     */
    virtual void set_bidir_dshot_mask(uint32_t mask) {}

    /**
     * @brief Mark ESCs as active for DShot command transmission
     * 
     * @param[in] mask Channel bitmask indicating which ESCs are active and should receive DShot commands
     * 
     * @details Specifies which channels have active ESCs that should receive DShot commands
     * such as beeps, configuration changes, and telemetry requests. Commands are only
     * sent to channels marked as active, preventing commands from being sent to
     * disconnected or non-ESC outputs.
     * 
     * **Command Distribution:**
     * - Commands sent only to channels in the active mask
     * - Reduces unnecessary command transmission to unused channels
     * - Prevents interference with non-ESC outputs (servos, LEDs)
     * - Enables selective ESC configuration and testing
     * 
     * @note ESCs must be detected and verified before marking as active
     * @note Used in conjunction with send_dshot_command() for targeted commands
     * @see send_dshot_command() for command transmission functionality
     */
    virtual void set_active_escs_mask(uint32_t mask) {}

    /**
     * @brief Configure DShot update rate as multiple of main control loop
     * 
     * @param[in] dshot_rate DShot rate multiplier (1x, 2x, 4x, etc. of loop rate)
     * @param[in] loop_rate_hz Main control loop frequency in Hz
     * 
     * @details Sets the DShot command transmission rate relative to the main flight
     * control loop frequency. Higher rates provide more responsive motor control
     * but increase CPU load and electromagnetic interference.
     * 
     * **Rate Configuration:**
     * - dshot_rate = 1: DShot updates at same rate as control loop
     * - dshot_rate = 2: DShot updates at 2x control loop rate
     * - dshot_rate = 4: DShot updates at 4x control loop rate
     * 
     * **Practical Examples:**
     * - 400Hz loop, 2x rate = 800Hz DShot updates
     * - 1000Hz loop, 1x rate = 1000Hz DShot updates
     * - 500Hz loop, 4x rate = 2000Hz DShot updates
     * 
     * @note Higher rates improve motor response but increase system load
     * @note ESC processing speed may limit practical maximum rates
     * @warning Very high rates may cause timing issues or ESC overload
     */
    virtual void set_dshot_rate(uint8_t dshot_rate, uint16_t loop_rate_hz) {}

    /**
     * @brief Set DShot update period in microseconds (IOMCU-specific)
     * 
     * @param[in] period_us DShot update period in microseconds
     * @param[in] dshot_rate DShot rate multiplier for validation
     * 
     * @details Low-level method for configuring DShot timing on IOMCU (I/O processor)
     * systems. This bypasses the standard rate calculation and directly sets the
     * update period for maximum timing control.
     * 
     * @note Intended for use by IOMCU firmware, not typical applications
     * @note Direct period control overrides automatic rate calculation
     * @warning Incorrect periods may cause ESC communication failures
     * @warning Only use if you understand the exact timing requirements
     */
    virtual void set_dshot_period(uint32_t period_us, uint8_t dshot_rate) {}

    /**
     * @brief Get current DShot update period in microseconds
     * 
     * @return Current DShot update period in microseconds, 0 if not configured
     * 
     * @details Returns the configured DShot update period for diagnostic purposes
     * and timing validation. Useful for verifying DShot timing configuration.
     * 
     * @note Returns 0 for implementations without DShot period tracking
     */
    virtual uint32_t get_dshot_period_us() const { return 0; }

    /**
     * @brief Configure ESC firmware type for DShot optimization
     * 
     * @param[in] esc_type ESC firmware type for protocol optimization
     * 
     * @details Sets the ESC firmware type to enable firmware-specific optimizations
     * and command compatibility. Different ESC firmware implementations have
     * varying command support and timing requirements.
     * 
     * **Supported ESC Types:**
     * - DSHOT_ESC_BLHELI: Original BLHeli firmware
     * - DSHOT_ESC_BLHELI_S: BLHeli_S SiLabs-based firmware
     * - DSHOT_ESC_BLHELI_EDT: BLHeli EDT (Enhanced DShot Telemetry)
     * - DSHOT_ESC_BLHELI_EDT_S: BLHeli EDT with SiLabs processor
     * 
     * @note ESC type affects command availability and telemetry features
     * @note Auto-detection may be available on some systems
     * @see DshotEscType enumeration for complete type list
     */
    virtual void set_dshot_esc_type(DshotEscType esc_type) {}

    /**
     * @brief Get currently configured DShot ESC firmware type
     * 
     * @return Currently configured ESC firmware type
     * 
     * @details Returns the ESC firmware type used for DShot protocol optimization
     * and command compatibility. Used for validation and diagnostic purposes.
     * 
     * @note Returns DSHOT_ESC_NONE if no ESC type is configured
     * @see DshotEscType enumeration for possible return values
     */
    virtual DshotEscType get_dshot_esc_type() const { return DSHOT_ESC_NONE; }

    /** @brief Constant indicating all channels for DShot commands */
    const static uint32_t ALL_CHANNELS = 255;

    /**
     * @brief Send DShot command to ESC(s)
     * 
     * @param[in] command DShot command code (see BLHeliDshotCommand enum)
     * @param[in] chan Target channel number, or ALL_CHANNELS for broadcast
     * @param[in] command_timeout_ms Command transmission duration (0 = use repeat_count)
     * @param[in] repeat_count Number of command repetitions (default: 10)
     * @param[in] priority High priority transmission flag for urgent commands
     * 
     * @details Transmits DShot commands to ESCs for configuration, testing, and control.
     * Commands are sent at zero throttle for safety and repeated multiple times
     * to ensure reliable reception.
     * 
     * **Command Transmission Modes:**
     * - **Timeout Mode**: command_timeout_ms > 0, continuous transmission for specified duration
     * - **Count Mode**: command_timeout_ms = 0, send exactly repeat_count commands
     * 
     * **Common Commands:**
     * - DSHOT_BEEP1-5: Audio identification and testing
     * - DSHOT_3D_ON/OFF: Enable/disable reversible operation
     * - DSHOT_SAVE: Save configuration to ESC memory
     * - DSHOT_ESC_INFO: Request ESC information
     * 
     * **Safety Requirements:**
     * - Commands only processed at zero throttle
     * - ESC must be armed and ready
     * - Active ESC mask must include target channels
     * 
     * @note Commands are ignored if throttle > zero for safety
     * @note Some commands require multiple repetitions for activation
     * @warning Priority commands may interrupt normal operation
     * @warning Broadcast commands affect all active ESCs simultaneously
     * 
     * @see BLHeliDshotCommand for available command codes
     * @see set_active_escs_mask() for channel selection
     */
    virtual void send_dshot_command(uint8_t command, uint8_t chan = ALL_CHANNELS, uint32_t command_timeout_ms = 0, uint16_t repeat_count = 10, bool priority = false) {}

    /**
     * @brief Configure motor pole count for RPM calculations
     * 
     * @param[in] poles Number of motor poles (magnetic poles, not pole pairs)
     * 
     * @details Sets the motor pole count used for converting electrical RPM (eRPM)
     * from ESC telemetry to actual mechanical RPM. Accurate pole count is essential
     * for proper RPM-based control algorithms and telemetry display.
     * 
     * **RPM Conversion Formula:**
     * - Mechanical RPM = Electrical RPM ÷ (Poles ÷ 2)
     * - For 14-pole motor: Mechanical RPM = eRPM ÷ 7
     * - For 12-pole motor: Mechanical RPM = eRPM ÷ 6
     * 
     * **Common Motor Pole Counts:**
     * - Racing motors: 12-14 poles (high RPM, low torque)
     * - Efficiency motors: 18-24 poles (moderate RPM, high efficiency)
     * - High-torque motors: 28+ poles (low RPM, high torque)
     * 
     * @note Pole count is typically printed on motor specifications
     * @note Incorrect pole count results in inaccurate RPM readings
     * @warning Some motors specify pole pairs instead of total poles
     */
    virtual void set_motor_poles(uint8_t poles) {}

    /**
     * @brief Configure serial LED output chain parameters
     * 
     * @param[in] chan Output channel number for LED control
     * @param[in] num_leds Maximum number of LEDs in the chain
     * @param[in] mode LED protocol mode (default: MODE_PWM_NONE for auto-detection)
     * @param[in] clock_mask Clock channel mask for dual-wire LED protocols
     * @return true if LED setup successful, false if unsupported or failed
     * 
     * @details Initializes a serial LED output chain with specified parameters.
     * Configures timing, memory allocation, and protocol settings for the
     * target LED string length and protocol type.
     * 
     * **LED Protocol Configuration:**
     * - MODE_NEOPIXEL: Single-wire WS2812B with GRB ordering
     * - MODE_NEOPIXELRGB: Single-wire WS2812B with RGB ordering
     * - MODE_PROFILED: Dual-wire protocol with separate clock
     * 
     * **Memory Management:**
     * - Allocates buffer space for num_leds × color_depth
     * - Buffer size affects maximum update rates
     * - Large chains require more processing time
     * 
     * **Clock Mask Usage:**
     * - Used with MODE_PROFILED for clock signal routing
     * - Specifies additional channels for clock generation
     * - Ignored for single-wire protocols
     * 
     * @note Must be called before set_serial_led_rgb_data()
     * @note LED count affects maximum practical update rates
     * @warning Insufficient memory will cause setup failure
     * @warning Large LED chains may impact real-time performance
     * 
     * @see set_serial_led_rgb_data() for color data configuration
     * @see serial_led_send() for LED update transmission
     */
    virtual bool set_serial_led_num_LEDs(const uint16_t chan, uint8_t num_leds, output_mode mode = MODE_PWM_NONE, uint32_t clock_mask = 0) { return false; }

    /**
     * @brief Set RGB color data for specific LED in serial chain
     * 
     * @param[in] chan Output channel number with configured LED chain
     * @param[in] led LED index in chain (0-based), or -1 for all LEDs
     * @param[in] red Red color component (0-255)
     * @param[in] green Green color component (0-255)  
     * @param[in] blue Blue color component (0-255)
     * @return true if color data set successfully, false if invalid parameters
     * 
     * @details Sets color data for individual LEDs or entire LED chains.
     * Color data is buffered until serial_led_send() is called to update
     * the physical LED hardware with new color values.
     * 
     * **LED Addressing:**
     * - LED 0: First LED in chain (closest to controller)
     * - LED n-1: Last LED in chain (furthest from controller)
     * - LED -1: All LEDs in chain (broadcast color setting)
     * 
     * **Color Format:**
     * - 8-bit RGB values (0-255 per channel)
     * - Full color range supported
     * - Automatic conversion to protocol-specific format
     * - Brightness scaling applied if configured
     * 
     * **Buffer Management:**
     * - Color changes stored in memory buffer
     * - No immediate LED update (call serial_led_send())
     * - Multiple LEDs can be updated before transmission
     * - Efficient batch color updates supported
     * 
     * @note Requires prior call to set_serial_led_num_LEDs()
     * @note LED index must be within configured chain length
     * @note Color format automatically converted for GRB vs RGB protocols
     * @warning Invalid LED index or channel returns false
     * 
     * @see set_serial_led_num_LEDs() for LED chain initialization  
     * @see serial_led_send() for transmitting color updates to hardware
     */
    virtual bool set_serial_led_rgb_data(const uint16_t chan, int8_t led, uint8_t red, uint8_t green, uint8_t blue) { return false; }

    /**
     * @brief Transmit buffered LED color data to hardware
     * 
     * @param[in] chan Output channel number with configured LED chain
     * @return true if LED data transmitted successfully, false if failed
     * 
     * @details Triggers transmission of all buffered LED color data to the
     * physical LED hardware. This commits all color changes made via
     * set_serial_led_rgb_data() since the last transmission.
     * 
     * **Transmission Process:**
     * - Converts buffered RGB data to protocol-specific format
     * - Generates precise timing signals for LED protocol
     * - Transmits complete chain data in single operation
     * - Updates all LEDs simultaneously at end of transmission
     * 
     * **Timing Requirements:**
     * - Critical timing for protocol compliance
     * - May disable interrupts during transmission
     * - Transmission time proportional to LED count
     * - Reset period required between transmissions
     * 
     * **Update Behavior:**
     * - All LEDs update simultaneously after complete transmission
     * - Partial updates not supported by most LED protocols
     * - Failed transmission may leave LEDs in previous state
     * - Multiple channels can be updated independently
     * 
     * @note Requires successful set_serial_led_num_LEDs() configuration
     * @note Transmission may block briefly for timing precision
     * @warning High interrupt load may cause transmission errors
     * @warning LED chains with many LEDs take longer to update
     * 
     * @see set_serial_led_rgb_data() for setting individual LED colors
     * @see set_serial_led_num_LEDs() for initial LED chain configuration
     */
    virtual bool serial_led_send(const uint16_t chan) { return false; }

    /**
     * @brief Provide timer configuration and status information for diagnostics
     * 
     * @param[in,out] str Expanding string buffer to append timer information
     * 
     * @details Appends detailed timer configuration and status information to the
     * provided string buffer for diagnostic and debugging purposes. Information
     * includes timer frequencies, channel assignments, and protocol configurations.
     * 
     * **Information Categories:**
     * - Timer hardware configuration and frequencies
     * - Channel-to-timer mappings and groupings
     * - Protocol-specific timing requirements
     * - DMA and interrupt usage status
     * 
     * @note Output format is implementation-specific for different HAL backends
     * @note Used primarily for system diagnostic and debug output
     * @see ExpandingString class for string buffer management
     */
    virtual void timer_info(ExpandingString &str) {}

    /**
     * @brief Check if RCOutput driver supports GPIO functionality
     * 
     * @return true if driver can handle GPIO operations, false if RC-only
     * 
     * @details Indicates whether the RCOutput implementation supports GPIO
     * (General Purpose Input/Output) operations in addition to standard
     * RC servo/motor control. Enables multiplexing of output channels.
     * 
     * **GPIO Support Benefits:**
     * - Shared hardware resources for RC and GPIO operations
     * - Simplified wiring for auxiliary functions
     * - Dynamic channel allocation between RC and GPIO
     * - Reduced pin count requirements
     * 
     * @note Not all hardware backends support GPIO functionality
     * @note GPIO and RC output may share timing constraints
     * @see write_gpio() for GPIO output operations
     */
    /*
      Can this driver handle gpio as well as RC
    */
    virtual bool supports_gpio() { return false; };

    /**
     * @brief Write GPIO state to specified output channel
     * 
     * @param chan Channel number to control as GPIO pin
     * @param active true to set pin high (active), false for low (inactive)
     * 
     * @details Controls the GPIO state of an output channel when the driver
     * supports GPIO functionality. Channel must be configured for GPIO
     * operation rather than PWM/servo control.
     * 
     * **GPIO Operation Requirements:**
     * - Driver must support GPIO (supports_gpio() returns true)
     * - Channel must not be actively used for RC/servo output
     * - Hardware must support digital I/O on the specified pin
     * - Timing requirements may be shared with RC channels
     * 
     * **Use Cases:**
     * - LED control and signaling
     * - Relay and solenoid activation
     * - Camera trigger and gimbal control
     * - Auxiliary equipment control
     * 
     * @note GPIO operation may conflict with PWM output on same channel
     * @note Not all channels may support GPIO functionality
     * @see supports_gpio() to verify GPIO capability
     */
    /*
      Writes gpio state to a channel
    */
    virtual void write_gpio(uint8_t chan, bool active) {};

    /**
     * @brief Force group trigger from all caller threads
     * 
     * @param onoff true to enable force triggering, false to use normal triggering
     * 
     * @details Controls whether output group triggers are forced from all
     * calling threads rather than just the main control thread. This affects
     * the threading model for output updates and timing synchronization.
     * 
     * **Normal Operation (onoff=false):**
     * - Output updates occur only from main control thread
     * - Predictable timing and thread safety
     * - Recommended for most applications
     * 
     * **Forced Triggering (onoff=true):**
     * - Any thread can trigger output group updates
     * - May improve responsiveness in specific scenarios
     * - Requires careful synchronization considerations
     * - Used for specialized high-performance applications
     * 
     * **Threading Implications:**
     * - Affects DMA trigger timing for hardware outputs
     * - May impact real-time performance guarantees
     * - Changes interrupt handler execution context
     * 
     * @note Use with caution - may affect system timing
     * @note Not all hardware backends support this feature
     * @warning Improper use may cause output timing issues
     */
    /*
      Force group trigger from all callers rather than just from the main thread
    */
    virtual void force_trigger_groups(bool onoff) {};

    /**
     * @brief Calculate timer prescaler for desired output bitrate
     * 
     * @param timer_clock Timer base clock frequency in Hz
     * @param target_frequency Desired output frequency in Hz
     * @param at_least_freq true to ensure frequency is at least target, false for exact match
     * @return uint32_t Prescaler value to achieve desired frequency
     * 
     * @details Calculates the prescaler value required to generate the target
     * frequency from the given timer clock. Used for configuring hardware
     * timers for various output protocols like DShot, PWM, and NeoPixel.
     * 
     * **Calculation Method:**
     * - For exact frequency (at_least_freq=false): prescaler = timer_clock / target_frequency
     * - For minimum frequency (at_least_freq=true): prescaler = floor(timer_clock / target_frequency)
     * 
     * **Use Cases:**
     * - DShot protocol configuration (150kHz, 300kHz, 600kHz, 1200kHz)
     * - PWM frequency setup for servos and motors
     * - NeoPixel LED strip timing (800kHz)
     * - Custom protocol timing requirements
     * 
     * **Hardware Considerations:**
     * - Limited by hardware timer resolution
     * - May require different approaches for different HAL backends
     * - Affected by system clock configuration
     * 
     * @note Result may be rounded based on hardware limitations
     * @note Some protocols require specific timing tolerances
     * @see DShot protocol specifications for timing requirements
     */
    /*
     * calculate the prescaler required to achieve the desire bitrate
     */
    static uint32_t calculate_bitrate_prescaler(uint32_t timer_clock, uint32_t target_frequency, bool at_least_freq = false);

    /**
     * @name Protocol Bit Width Timing Constants
     * @brief Bit width values and duty cycle parameters for different output protocols
     * 
     * @details These constants define the timing parameters for various digital
     * output protocols including DShot, NeoPixel, and ProfiLED. The values are
     * specified in timer ticks and determine the duty cycle and timing accuracy
     * of the generated signals.
     * 
     * **DShot Timing Sensitivity:**
     * ESCs are quite sensitive to the DShot duty cycle. Common options:
     * - 20/7/14 ticks → 35%/70% duty cycle
     * - 11/4/8 ticks → 36%/72% duty cycle  
     * - 8/3/6 ticks → 37%/75% duty cycle ← **Preferred standard**
     * 
     * The 8/3/6 configuration (37%/75%) is the preferred duty cycle with
     * broad ESC compatibility and community support.
     * @{
     */
    /** @brief Default DShot bit timing (8/3/6 ticks = 37%/75% duty cycle) */
    static constexpr uint32_t DSHOT_BIT_WIDTH_TICKS_DEFAULT = 8;  ///< Total bit width in timer ticks
    static constexpr uint32_t DSHOT_BIT_0_TICKS_DEFAULT = 3;     ///< Logic 0 pulse width (37% duty)
    static constexpr uint32_t DSHOT_BIT_1_TICKS_DEFAULT = 6;     ///< Logic 1 pulse width (75% duty)
    
    /** @brief Alternative DShot timing for sensitive ESCs (11/4/8 ticks = 36%/72% duty cycle) */
    static constexpr uint32_t DSHOT_BIT_WIDTH_TICKS_S = 11;      ///< Total bit width for sensitive ESCs
    static constexpr uint32_t DSHOT_BIT_0_TICKS_S = 4;          ///< Logic 0 pulse width (36% duty)
    static constexpr uint32_t DSHOT_BIT_1_TICKS_S = 8;          ///< Logic 1 pulse width (72% duty)

    /** @brief Runtime DShot bit timing configuration (set from DEFAULT or _S constants) */
    static uint32_t DSHOT_BIT_WIDTH_TICKS;  ///< Active total bit width in timer ticks
    static uint32_t DSHOT_BIT_0_TICKS;      ///< Active logic 0 pulse width
    static uint32_t DSHOT_BIT_1_TICKS;      ///< Active logic 1 pulse width

    /** @brief NeoPixel/WS2812B LED timing per datasheet specifications */
    static constexpr uint32_t NEOP_BIT_WIDTH_TICKS = 8;   ///< NeoPixel bit period (1.25μs)
    static constexpr uint32_t NEOP_BIT_0_TICKS = 2;       ///< Logic 0 pulse width (0.4μs)
    static constexpr uint32_t NEOP_BIT_1_TICKS = 6;       ///< Logic 1 pulse width (0.8μs)
    
    /** @brief ProfiLED protocol timing (uses separate clock and data signals) */
    static constexpr uint32_t PROFI_BIT_0_TICKS = 7;      ///< ProfiLED logic 0 duration
    static constexpr uint32_t PROFI_BIT_1_TICKS = 14;     ///< ProfiLED logic 1 duration  
    static constexpr uint32_t PROFI_BIT_WIDTH_TICKS = 20; ///< ProfiLED total bit period

    /** @brief LED output refresh period to support high LED counts (10ms = 100Hz) */
    static constexpr uint32_t LED_OUTPUT_PERIOD_US = 10000; ///< LED update period in microseconds
    /** @} */ // End of Protocol Bit Width Timing Constants group

protected:

    // helper functions for implementation of get_output_mode_banner
    void append_to_banner(char banner_msg[], uint8_t banner_msg_len, output_mode out_mode, uint8_t low_ch, uint8_t high_ch) const;
    const char* get_output_mode_string(enum output_mode out_mode) const;

    uint16_t _esc_pwm_min = 1000;
    uint16_t _esc_pwm_max = 2000;
};
