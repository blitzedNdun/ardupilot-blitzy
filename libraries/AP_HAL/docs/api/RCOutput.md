# AP_HAL::RCOutput API Documentation

## Overview

The `AP_HAL::RCOutput` class provides a comprehensive hardware abstraction interface for servo and ESC (Electronic Speed Controller) output across multiple protocols and configurations. This interface serves as the primary mechanism for controlling motors, servos, and LED outputs in ArduPilot vehicles, supporting traditional PWM as well as modern digital protocols like DShot, and advanced features including NeoPixel LED control.

## Architecture

The RCOutput interface operates as an abstract base class within the Hardware Abstraction Layer (HAL), enabling platform-independent control output functionality. Platform-specific implementations handle the underlying hardware details while maintaining consistent behavior across different flight controllers.

```mermaid
classDiagram
    class RCOutput {
        <<abstract>>
        +init() void
        +write(chan, period_us) void
        +read(chan) uint16_t
        +set_freq(chmask, freq_hz) void
        +cork() void
        +push() void
        +set_output_mode(mask, mode) void
        +send_dshot_command(command, chan) void
    }
    
    class ChibiOS_RCOutput {
        +init() void
        +write(chan, period_us) void
        +timer_tick() void
    }
    
    class Linux_RCOutput {
        +init() void
        +write(chan, period_us) void
        +set_freq(chmask, freq_hz) void
    }
    
    RCOutput <|-- ChibiOS_RCOutput
    RCOutput <|-- Linux_RCOutput
```

## Core Constants and Definitions

### Channel Definitions
```cpp
#define RC_OUTPUT_MIN_PULSEWIDTH 400    // Minimum safe pulse width in microseconds
#define RC_OUTPUT_MAX_PULSEWIDTH 2100   // Maximum safe pulse width in microseconds

// Channel constants (CH_1 through CH_32)
#define CH_1 0     // First output channel
#define CH_2 1     // Second output channel
// ... continuing through CH_32
#define CH_NONE 255 // Invalid/no channel indicator
```

### Safety Considerations
- **Pulse Width Limits**: All output values are constrained between 400-2100μs to prevent damage to servos and ESCs
- **Channel Range**: Supports up to 32 individual output channels with zero-based indexing
- **Failsafe Protection**: Built-in mechanisms prevent dangerous output states during system failures

## Output Modes and Protocols

### Supported Output Modes

The interface supports multiple output protocols optimized for different actuator types:

```cpp
enum output_mode {
    MODE_PWM_NONE,        // No output (disabled)
    MODE_PWM_NORMAL,      // Standard PWM (50Hz-490Hz)
    MODE_PWM_ONESHOT,     // OneShot (1-2ms pulse at arbitrary frequency)
    MODE_PWM_ONESHOT125,  // OneShot125 (125-250μs pulse width)
    MODE_PWM_BRUSHED,     // Brushed motor PWM
    MODE_PWM_DSHOT150,    // DShot at 150kbit/s
    MODE_PWM_DSHOT300,    // DShot at 300kbit/s
    MODE_PWM_DSHOT600,    // DShot at 600kbit/s
    MODE_PWM_DSHOT1200,   // DShot at 1200kbit/s
    MODE_NEOPIXEL,        // NeoPixel LED (WS2812B protocol)
    MODE_PROFILED,        // ProfiLED with clock and data lines
    MODE_NEOPIXELRGB,     // NeoPixel with RGB ordering
};
```

### Protocol Characteristics

| Protocol | Frequency Range | Use Case | Advantages | Limitations |
|----------|-----------------|----------|------------|-------------|
| **PWM_NORMAL** | 50Hz-490Hz | Standard servos/ESCs | Universal compatibility | Limited precision |
| **PWM_ONESHOT** | Variable | Racing ESCs | Reduced latency | Requires compatible ESCs |
| **PWM_ONESHOT125** | 4kHz-8kHz | High-performance ESCs | Higher update rates | Specialized hardware |
| **PWM_DSHOT** | 150kHz-1.2MHz | Modern ESCs | Bidirectional telemetry | Digital protocol only |
| **MODE_NEOPIXEL** | 800kHz | LED strips | Color control | One-way communication |

## Core Interface Methods

### Initialization and Configuration

#### init()
```cpp
/**
 * @brief Initialize the RCOutput hardware subsystem
 * 
 * @details Performs hardware-specific initialization including timer setup,
 *          GPIO configuration, and protocol initialization. Must be called
 *          before any other RCOutput operations.
 * 
 * @note This is typically called once during system startup
 * @warning Failure to call init() before other operations results in undefined behavior
 */
virtual void init() = 0;
```

#### set_freq()
```cpp
/**
 * @brief Configure output frequency for specified channels
 * 
 * @details Sets the PWM frequency for channels specified in the channel mask.
 *          Frequency directly affects servo response characteristics and ESC
 *          performance. Higher frequencies reduce servo jitter but may increase
 *          power consumption.
 * 
 * @param[in] chmask    Bitmask specifying affected channels (bit 0 = CH_1)
 * @param[in] freq_hz   Desired frequency in Hz (typically 50-490Hz for PWM)
 * 
 * @note Frequency changes may affect multiple channels sharing timer resources
 * @warning Some protocols (DShot) ignore frequency settings
 * 
 * @code
 * // Set channels 1-4 to 400Hz for racing ESCs
 * rcout->set_freq(0x0F, 400);
 * @endcode
 */
virtual void set_freq(uint32_t chmask, uint16_t freq_hz) = 0;
```

#### get_freq()
```cpp
/**
 * @brief Retrieve current output frequency for a channel
 * 
 * @param[in] chan  Channel number (0-31)
 * @return Current frequency in Hz, or 0 if channel is invalid
 * 
 * @note Returned frequency may differ from requested due to hardware limitations
 */
virtual uint16_t get_freq(uint8_t chan) = 0;
```

### Channel Control and Management

#### enable_ch() / disable_ch()
```cpp
/**
 * @brief Enable output on a specific channel
 * 
 * @details Activates PWM generation on the specified channel. Channel must
 *          be enabled before write() operations take effect.
 * 
 * @param[in] chan  Channel number to enable (0-31)
 * 
 * @note Newly enabled channels default to failsafe pulse width
 * @warning Enabling channels during flight may cause unexpected vehicle behavior
 */
virtual void enable_ch(uint8_t chan) = 0;

/**
 * @brief Disable output on a specific channel
 * 
 * @details Places the specified channel in high-impedance state, stopping
 *          PWM generation. Used for safety during system initialization
 *          and emergency conditions.
 * 
 * @param[in] chan  Channel number to disable (0-31)
 * 
 * @note Disabled channels do not respond to write() operations
 */
virtual void disable_ch(uint8_t chan) = 0;
```

### Primary Output Operations

#### write()
```cpp
/**
 * @brief Output pulse width to a specific channel
 * 
 * @details Writes a PWM pulse width value to the specified channel. The actual
 *          hardware update timing depends on whether cork() has been called
 *          to group multiple writes together.
 * 
 * @param[in] chan       Channel number (0-31)
 * @param[in] period_us  Pulse width in microseconds (400-2100)
 * 
 * @note Values outside 400-2100μs range are automatically clamped
 * @note For DShot protocols, period_us represents throttle value (0-2000)
 * @warning Writing to disabled channels has no effect
 * 
 * @code
 * // Set servo to center position (1500μs)
 * rcout->write(CH_1, 1500);
 * 
 * // Set ESC to 50% throttle
 * rcout->write(CH_3, 1500);
 * @endcode
 */
virtual void write(uint8_t chan, uint16_t period_us) = 0;
```

#### read() / read_last_sent()
```cpp
/**
 * @brief Read current output state from hardware
 * 
 * @details Returns the actual pulse width being output by the hardware.
 *          On boards with separate IO controllers, this reflects the last
 *          value reported by the IO controller.
 * 
 * @param[in] chan  Channel number to read (0-31)
 * @return Current pulse width in microseconds
 * 
 * @note May differ from written value due to hardware limitations or IO latency
 */
virtual uint16_t read(uint8_t chan) = 0;

/**
 * @brief Read multiple channels simultaneously
 * 
 * @param[out] period_us  Array to store pulse width values
 * @param[in]  len        Number of channels to read
 * 
 * @note Array must be pre-allocated with sufficient space
 */
virtual void read(uint16_t* period_us, uint8_t len) = 0;

/**
 * @brief Read the last value written to a channel
 * 
 * @details Returns the most recent value written via write(), regardless
 *          of actual hardware output state. Useful for debugging and
 *          state tracking.
 * 
 * @param[in] chan  Channel number (0-31)
 * @return Last written pulse width in microseconds
 */
virtual uint16_t read_last_sent(uint8_t chan) { return read(chan); }
```

### Transaction Management

#### cork() / push()
```cpp
/**
 * @brief Begin grouped write transaction
 * 
 * @details Delays hardware updates for subsequent write() calls until push()
 *          is called. This enables atomic updates of multiple channels,
 *          reducing motor timing jitter and improving control precision.
 * 
 * @note Multiple cork() calls without push() are safe but unnecessary
 * @warning Forgetting to call push() prevents hardware updates
 * 
 * @code
 * // Atomic update of all four motors
 * rcout->cork();
 * rcout->write(CH_1, motor1_pwm);
 * rcout->write(CH_2, motor2_pwm);
 * rcout->write(CH_3, motor3_pwm);
 * rcout->write(CH_4, motor4_pwm);
 * rcout->push();  // All channels update simultaneously
 * @endcode
 */
virtual void cork() = 0;

/**
 * @brief Commit grouped write transaction
 * 
 * @details Pushes all pending write() operations to hardware simultaneously.
 *          Ensures all channels in a motor group update with minimal timing
 *          skew, critical for stable vehicle control.
 * 
 * @note Safe to call push() without prior cork()
 * @warning High-frequency push() calls may impact system performance
 */
virtual void push() = 0;
```

## Advanced Protocol Support

### DShot Digital Protocol

DShot is a robust digital protocol providing bidirectional communication with ESCs, including telemetry feedback and configuration commands.

#### DShot Commands
```cpp
enum BLHeliDshotCommand : uint8_t {
    DSHOT_RESET = 0,                        // Reset ESC
    DSHOT_BEEP1 = 1,                        // Beep pattern 1
    DSHOT_BEEP2 = 2,                        // Beep pattern 2
    DSHOT_BEEP3 = 3,                        // Beep pattern 3
    DSHOT_BEEP4 = 4,                        // Beep pattern 4
    DSHOT_BEEP5 = 5,                        // Beep pattern 5
    DSHOT_ESC_INFO = 6,                     // Request ESC information
    DSHOT_ROTATE = 7,                       // Set motor rotation direction
    DSHOT_ROTATE_ALTERNATE = 8,             // Alternate rotation direction
    DSHOT_3D_OFF = 9,                       // Disable 3D mode
    DSHOT_3D_ON = 10,                       // Enable 3D mode
    DSHOT_SAVE = 12,                        // Save settings to EEPROM
    DSHOT_EXTENDED_TELEMETRY_ENABLE = 13,   // Enable extended telemetry
    DSHOT_EXTENDED_TELEMETRY_DISABLE = 14,  // Disable extended telemetry
    DSHOT_NORMAL = 20,                      // Normal rotation
    DSHOT_REVERSE = 21,                     // Reverse rotation
    // BLHeli32-specific commands
    DSHOT_LED0_ON = 22,                     // Turn on LED 0
    DSHOT_LED1_ON = 23,                     // Turn on LED 1
    DSHOT_LED2_ON = 24,                     // Turn on LED 2
    DSHOT_LED3_ON = 25,                     // Turn on LED 3
    DSHOT_LED0_OFF = 26,                    // Turn off LED 0
    DSHOT_LED1_OFF = 27,                    // Turn off LED 1
    DSHOT_LED2_OFF = 28,                    // Turn off LED 2
    DSHOT_LED3_OFF = 29,                    // Turn off LED 3
};
```

#### send_dshot_command()
```cpp
/**
 * @brief Send DShot command to ESC(s)
 * 
 * @details Transmits a DShot command for ESC configuration or action.
 *          Commands are sent repeatedly to ensure reliable delivery over
 *          the digital protocol.
 * 
 * @param[in] command           DShot command to send (see BLHeliDshotCommand)
 * @param[in] chan             Target channel (ALL_CHANNELS for broadcast)
 * @param[in] command_timeout_ms Command timeout in milliseconds (0 = default)
 * @param[in] repeat_count     Number of repetitions (default: 10)
 * @param[in] priority         High priority command flag
 * 
 * @note Commands may take several milliseconds to complete
 * @warning Some commands (like SAVE) permanently modify ESC settings
 * 
 * @code
 * // Configure ESC for reverse rotation
 * rcout->send_dshot_command(DSHOT_REVERSE, CH_1);
 * 
 * // Make all ESCs beep for identification
 * rcout->send_dshot_command(DSHOT_BEEP1, ALL_CHANNELS);
 * @endcode
 */
virtual void send_dshot_command(uint8_t command, uint8_t chan = ALL_CHANNELS, 
                               uint32_t command_timeout_ms = 0, uint16_t repeat_count = 10, 
                               bool priority = false) {}
```

#### DShot Configuration Methods
```cpp
/**
 * @brief Enable bidirectional DShot telemetry
 * 
 * @details Configures specified channels for bidirectional DShot communication,
 *          enabling ESC telemetry feedback including RPM, temperature, and
 *          voltage measurements.
 * 
 * @param[in] mask  Channel bitmask for bidirectional telemetry
 * 
 * @note Bidirectional DShot requires compatible ESCs and may reduce update rates
 * @warning Improper configuration can cause communication errors
 */
virtual void set_bidir_dshot_mask(uint32_t mask) {}

/**
 * @brief Request telemetry from DShot ESCs
 * 
 * @param[in] mask  Channel bitmask requesting telemetry
 * 
 * @note Telemetry requests are rate-limited to prevent bus saturation
 */
virtual void set_telem_request_mask(uint32_t mask) {}

/**
 * @brief Set DShot update rate multiplier
 * 
 * @details Configures DShot transmission rate as a multiple of the main
 *          control loop rate. Higher rates provide better control precision
 *          but increase CPU and bandwidth usage.
 * 
 * @param[in] dshot_rate    Rate multiplier (1-4 typical)
 * @param[in] loop_rate_hz  Main loop frequency in Hz
 * 
 * @note Higher rates may not be achievable on all hardware platforms
 */
virtual void set_dshot_rate(uint8_t dshot_rate, uint16_t loop_rate_hz) {}
```

### ESC Telemetry Integration

#### get_erpm() / get_erpm_error_rate()
```cpp
/**
 * @brief Get electrical RPM from ESC telemetry
 * 
 * @details Returns the most recent electrical RPM value received from
 *          the ESC via bidirectional DShot or other telemetry protocols.
 *          ERPM must be converted to mechanical RPM using motor pole count.
 * 
 * @param[in] chan  Channel number (0-31)
 * @return Electrical RPM value, or 0 if no telemetry available
 * 
 * @note ERPM = mechanical_RPM × (motor_poles / 2)
 * @warning Telemetry data may be stale if communication errors occur
 */
virtual uint16_t get_erpm(uint8_t chan) const { return 0; }

/**
 * @brief Get telemetry error rate for a channel
 * 
 * @details Returns the percentage of failed telemetry communications for
 *          the specified channel, useful for monitoring link quality and
 *          diagnosing communication issues.
 * 
 * @param[in] chan  Channel number (0-31)
 * @return Error rate as percentage (0.0-100.0)
 */
virtual float get_erpm_error_rate(uint8_t chan) const { return 100.0f; }

/**
 * @brief Set motor pole count for RPM calculations
 * 
 * @details Configures the number of magnetic poles in the motor for
 *          accurate mechanical RPM calculation from electrical RPM values.
 * 
 * @param[in] poles  Number of motor poles (typically 14 for multirotor motors)
 * 
 * @note Incorrect pole count results in inaccurate RPM readings
 */
virtual void set_motor_poles(uint8_t poles) {}
```

## LED Control and NeoPixel Support

### Serial LED Configuration

#### set_serial_led_num_LEDs()
```cpp
/**
 * @brief Configure serial LED chain length
 * 
 * @details Sets up a channel for serial LED output (NeoPixel/WS2812B) with
 *          the specified number of LEDs in the chain. Must be called before
 *          LED color data can be set.
 * 
 * @param[in] chan       Output channel number
 * @param[in] num_leds   Number of LEDs in the chain (1-144 typical)
 * @param[in] mode       LED protocol mode (MODE_NEOPIXEL/MODE_NEOPIXELRGB)
 * @param[in] clock_mask Clock signal mask for profiled LEDs
 * @return true if configuration successful, false otherwise
 * 
 * @note Higher LED counts increase update time and memory usage
 * @warning Exceeding hardware limits may cause system instability
 * 
 * @code
 * // Configure 8 NeoPixels on channel 9
 * if (rcout->set_serial_led_num_LEDs(CH_9, 8, MODE_NEOPIXEL)) {
 *     // Configuration successful
 * }
 * @endcode
 */
virtual bool set_serial_led_num_LEDs(const uint16_t chan, uint8_t num_leds, 
                                     output_mode mode = MODE_PWM_NONE, 
                                     uint32_t clock_mask = 0) { return false; }
```

#### set_serial_led_rgb_data()
```cpp
/**
 * @brief Set RGB color data for serial LEDs
 * 
 * @details Sets the RGB color values for a specific LED in the chain.
 *          Colors are 8-bit values (0-255) for each channel. LED numbering
 *          starts from 0 for the first LED in the chain.
 * 
 * @param[in] chan   Output channel number
 * @param[in] led    LED index in chain (-1 for all LEDs)
 * @param[in] red    Red intensity (0-255)
 * @param[in] green  Green intensity (0-255)
 * @param[in] blue   Blue intensity (0-255)
 * @return true if successful, false if invalid parameters
 * 
 * @note Color changes take effect after serial_led_send() is called
 * @warning Setting led=-1 affects all LEDs in the chain
 * 
 * @code
 * // Set first LED to bright red
 * rcout->set_serial_led_rgb_data(CH_9, 0, 255, 0, 0);
 * 
 * // Set all LEDs to dim white
 * rcout->set_serial_led_rgb_data(CH_9, -1, 64, 64, 64);
 * @endcode
 */
virtual bool set_serial_led_rgb_data(const uint16_t chan, int8_t led, 
                                     uint8_t red, uint8_t green, uint8_t blue) { return false; }
```

#### serial_led_send()
```cpp
/**
 * @brief Transmit LED color data to hardware
 * 
 * @details Sends all previously configured LED color data to the serial
 *          LED chain. This operation takes several milliseconds to complete
 *          and should not be called more frequently than necessary.
 * 
 * @param[in] chan  Output channel number
 * @return true if transmission successful, false otherwise
 * 
 * @note LED update frequency is limited by hardware protocol timing
 * @warning High-frequency updates may impact system performance
 */
virtual bool serial_led_send(const uint16_t chan) { return false; }
```

## Safety and Failsafe Systems

### Failsafe PWM Configuration

#### set_failsafe_pwm()
```cpp
/**
 * @brief Configure failsafe PWM values
 * 
 * @details Sets the PWM output values that will be automatically applied
 *          if the main processor fails or communication is lost. These
 *          values should be configured for safe vehicle behavior during
 *          emergencies.
 * 
 * @param[in] chmask    Channel bitmask specifying affected channels
 * @param[in] period_us Failsafe pulse width in microseconds
 * 
 * @note Failsafe values are typically set to motor-off or neutral positions
 * @warning Incorrect failsafe values may cause dangerous vehicle behavior
 * 
 * @code
 * // Set motors to off position (1000μs) for failsafe
 * rcout->set_failsafe_pwm(0x0F, 1000);  // Channels 1-4
 * 
 * // Set control surfaces to neutral for failsafe
 * rcout->set_failsafe_pwm(0xF0, 1500);  // Channels 5-8
 * @endcode
 */
virtual void set_failsafe_pwm(uint32_t chmask, uint16_t period_us) {}
```

### Safety Switch Control

#### force_safety_on() / force_safety_off()
```cpp
/**
 * @brief Force safety switch to on state
 * 
 * @details Disables PWM output by forcing the safety switch to the "on"
 *          (safe) state. This prevents motor activation regardless of
 *          software commands, providing hardware-level safety protection.
 * 
 * @return true if safety switch activated, false if not supported
 * 
 * @note Not all hardware platforms support software safety switch control
 * @warning Safety switch state affects all motor outputs
 */
virtual bool force_safety_on(void) { return false; }

/**
 * @brief Force safety switch to off state
 * 
 * @details Enables PWM output by forcing the safety switch to the "off"
 *          (armed) state. This allows normal motor and servo operation
 *          according to software commands.
 * 
 * @note Should only be called after comprehensive pre-flight checks
 * @warning Bypassing safety switch requires careful consideration
 */
virtual void force_safety_off(void) {}
```

### Channel Masking and Reversal

#### set_reversible_mask() / set_reversed_mask()
```cpp
/**
 * @brief Mark channels as reversible
 * 
 * @details Identifies channels that support bidirectional operation,
 *          particularly important for DShot ESCs that can reverse motor
 *          rotation. This information is used for proper output scaling
 *          and command generation.
 * 
 * @param[in] chanmask  Bitmask of reversible channels
 * 
 * @note Reversible capability depends on ESC firmware and configuration
 */
virtual void set_reversible_mask(uint32_t chanmask) {}

/**
 * @brief Mark channels as reversed
 * 
 * @details Specifies channels that should operate with reversed output
 *          scaling. This is commonly used for motor mixing algorithms
 *          and control surface configurations.
 * 
 * @param[in] chanmask  Bitmask of reversed channels
 * 
 * @note Reversed scaling affects all output calculations for marked channels
 */
virtual void set_reversed_mask(uint32_t chanmask) {}

/**
 * @brief Get current reversed channel mask
 * 
 * @return Bitmask indicating which channels are currently reversed
 */
virtual uint32_t get_reversed_mask() { return 0; }
```

## Serial Passthrough Support

### ESC Configuration Interface

The RCOutput interface provides serial passthrough capabilities for direct ESC configuration and firmware updates, commonly used with BLHeli and similar ESC firmware.

#### serial_setup_output()
```cpp
/**
 * @brief Configure serial passthrough mode
 * 
 * @details Sets up serial communication through the specified output channel
 *          for direct ESC communication. This is used for ESC configuration,
 *          firmware updates, and direct parameter access.
 * 
 * @param[in] chan      Output channel for serial communication
 * @param[in] baudrate  Serial communication baud rate
 * @param[in] chanmask  Mask of channels to suspend during serial mode
 * @return true if serial mode configured successfully
 * 
 * @note Normal PWM output is suspended on affected channels during serial mode
 * @warning Vehicle should be disarmed before entering serial passthrough mode
 * 
 * @code
 * // Configure 19200 baud passthrough on channel 1
 * if (rcout->serial_setup_output(CH_1, 19200, 0x01)) {
 *     // Serial mode ready for ESC communication
 * }
 * @endcode
 */
virtual bool serial_setup_output(uint8_t chan, uint32_t baudrate, uint32_t chanmask) { return false; }
```

#### serial_write_bytes() / serial_read_bytes()
```cpp
/**
 * @brief Write data to ESC via serial passthrough
 * 
 * @details Transmits a byte array to the ESC using the serial configuration
 *          established by serial_setup_output(). This is a blocking operation
 *          that completes when all data has been transmitted.
 * 
 * @param[in] bytes  Data buffer to transmit
 * @param[in] len    Number of bytes to transmit
 * @return true if all data transmitted successfully
 * 
 * @note This is a blocking call that may take several milliseconds
 * @warning Long transmissions may affect real-time system performance
 */
virtual bool serial_write_bytes(const uint8_t *bytes, uint16_t len) { return false; }

/**
 * @brief Read data from ESC via serial passthrough
 * 
 * @details Receives data from the ESC using previously configured serial
 *          parameters. This is a blocking operation with configurable timeout
 *          to prevent indefinite waiting.
 * 
 * @param[out] buf        Buffer to store received data
 * @param[in]  len        Maximum bytes to receive
 * @param[in]  timeout_us Timeout in microseconds
 * @return Number of bytes actually received
 * 
 * @note Returns fewer bytes than requested if timeout occurs
 * @warning Extended timeouts may impact system responsiveness
 */
virtual uint16_t serial_read_bytes(uint8_t *buf, uint16_t len, uint32_t timeout_us) { return 0; }
```

#### serial_end() / serial_reset()
```cpp
/**
 * @brief End serial passthrough mode
 * 
 * @details Terminates serial communication mode and restores normal PWM
 *          output operation on affected channels. All previously suspended
 *          channels resume their configured output modes.
 * 
 * @param[in] chanmask  Mask of channels to restore
 * 
 * @note Channels return to their previous output configuration
 */
virtual void serial_end(uint32_t chanmask) {}

/**
 * @brief Reset serial passthrough configuration
 * 
 * @details Reinitializes the serial passthrough system with the same
 *          parameters as the last serial_setup_output() call. Used for
 *          error recovery and communication reestablishment.
 * 
 * @param[in] chanmask  Mask of channels to reset
 */
virtual void serial_reset(uint32_t chanmask) {}
```

## Utility and Helper Methods

### ESC Scaling and Conversion

#### set_esc_scaling() / scale_esc_to_unity()
```cpp
/**
 * @brief Configure ESC output scaling parameters
 * 
 * @details Sets the PWM range that will be mapped to ESC percentage values
 *          for protocols that accept throttle as a percentage rather than
 *          absolute PWM values (such as UAVCAN/DroneCAN ESCs).
 * 
 * @param[in] min_pwm  Minimum PWM value (typically 1000μs)
 * @param[in] max_pwm  Maximum PWM value (typically 2000μs)
 * 
 * @note Default range is 1000-2000μs for standard ESC calibration
 */
void set_esc_scaling(uint16_t min_pwm, uint16_t max_pwm) {
    _esc_pwm_min = min_pwm;
    _esc_pwm_max = max_pwm;
}

/**
 * @brief Convert PWM value to normalized ESC scale
 * 
 * @details Converts a PWM pulse width to a normalized range [-1.0, 1.0]
 *          based on the scaling parameters set by set_esc_scaling().
 *          This is used internally for ESC protocols that require
 *          percentage-based throttle values.
 * 
 * @param[in] pwm  PWM value to convert
 * @return Normalized value from -1.0 to 1.0
 * 
 * @code
 * // Configure standard ESC range
 * rcout->set_esc_scaling(1000, 2000);
 * 
 * // Convert 1500μs to normalized value (returns 0.0)
 * float normalized = rcout->scale_esc_to_unity(1500);
 * @endcode
 */
float scale_esc_to_unity(uint16_t pwm) const;
```

### Protocol Detection and Information

#### is_dshot_protocol() / is_led_protocol()
```cpp
/**
 * @brief Check if output mode is DShot protocol
 * 
 * @details Static utility function to determine if a given output mode
 *          represents a DShot digital protocol variant. Used for protocol-specific
 *          handling and validation.
 * 
 * @param[in] mode  Output mode to check
 * @return true if mode is any DShot variant, false otherwise
 * 
 * @note Static function - can be called without object instance
 */
static bool is_dshot_protocol(const enum output_mode mode);

/**
 * @brief Check if output mode is LED protocol
 * 
 * @details Static utility function to determine if a given output mode
 *          is designed for LED control rather than motor/servo control.
 * 
 * @param[in] mode  Output mode to check
 * @return true if mode is LED-specific, false otherwise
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
```

### Diagnostic and Debug Support

#### get_output_mode_banner()
```cpp
/**
 * @brief Generate human-readable output mode description
 * 
 * @details Creates a formatted string describing the current output modes
 *          configured for all channels. Used for diagnostic output and
 *          user interface display.
 * 
 * @param[out] banner_msg     Buffer for formatted output string
 * @param[in]  banner_msg_len Buffer size in bytes
 * @return true if banner generated successfully
 * 
 * @note Output format: "PWM:1-4 DS600:5-8 NeoP:9"
 * @code
 * char banner[100];
 * if (rcout->get_output_mode_banner(banner, sizeof(banner))) {
 *     printf("Output modes: %s\n", banner);
 * }
 * @endcode
 */
virtual bool get_output_mode_banner(char banner_msg[], uint8_t banner_msg_len) const { return false; }
```

#### timer_info()
```cpp
/**
 * @brief Append timer configuration information to string
 * 
 * @details Provides detailed information about hardware timer configuration,
 *          channel assignments, and timing parameters for debugging and
 *          system analysis.
 * 
 * @param[out] str  Expanding string object for appending information
 * 
 * @note Output format is implementation-specific
 */
virtual void timer_info(ExpandingString &str) {}
```

## Hardware-Specific Features

### GPIO Integration

#### supports_gpio() / write_gpio()
```cpp
/**
 * @brief Check GPIO capability
 * 
 * @details Determines if the RCOutput implementation supports general-purpose
 *          digital I/O in addition to PWM output. Some implementations can
 *          switch channels between PWM and GPIO modes.
 * 
 * @return true if GPIO functionality is available
 */
virtual bool supports_gpio() { return false; }

/**
 * @brief Write GPIO state to channel
 * 
 * @details Sets a channel to digital output mode and writes the specified
 *          logic level. Channel must support GPIO mode and be properly
 *          configured before use.
 * 
 * @param[in] chan    Channel number (0-31)
 * @param[in] active  Logic level (true = high, false = low)
 * 
 * @note Channel cannot output PWM while in GPIO mode
 * @warning Switching between PWM and GPIO modes may affect timing
 */
virtual void write_gpio(uint8_t chan, bool active) {}
```

### Platform-Specific Extensions

#### enable_px4io_sbus_out()
```cpp
/**
 * @brief Enable PX4IO SBUS output
 * 
 * @details Configures PX4IO board for SBUS protocol output at the specified
 *          rate. This allows RC receiver input to be passed through to
 *          external devices or for redundant control paths.
 * 
 * @param[in] rate_hz  SBUS output frequency in Hz
 * @return true if SBUS output enabled successfully
 * 
 * @note Only available on PX4IO-equipped flight controllers
 */
virtual bool enable_px4io_sbus_out(uint16_t rate_hz) { return false; }
```

## Performance and Timing Considerations

### Update Rate Management

The RCOutput interface supports configurable update rates optimized for different applications:

| Application | Typical Rate | Considerations |
|-------------|--------------|----------------|
| **Standard Servos** | 50Hz | Low bandwidth, high torque |
| **Digital Servos** | 200-300Hz | Improved precision, higher power |
| **Racing ESCs** | 400-1000Hz | Reduced latency, requires OneShot/DShot |
| **High-Performance ESCs** | 2-8kHz | Maximum precision, DShot required |
| **LED Strips** | 50-100Hz | Visual updates, limited by protocol |

### Memory and CPU Usage

- **Baseline Overhead**: ~2KB RAM for core functionality
- **DShot Buffers**: +1KB per 4 channels for digital protocols
- **LED Support**: +24 bytes per LED for color data storage
- **CPU Impact**: <1% at standard rates, up to 5% for 8kHz DShot

### Real-Time Performance

The interface is designed for deterministic real-time operation:
- **Cork/Push Latency**: <50μs for atomic updates
- **DShot Generation**: <100μs for 4-channel update
- **LED Updates**: 1-10ms depending on LED count
- **Serial Operations**: Blocking with configurable timeouts

## Integration Examples

### Basic Motor Control
```cpp
// Initialize and configure four motors for multirotor
rcout->init();
rcout->set_freq(0x0F, 400);  // Channels 1-4 at 400Hz
rcout->set_output_mode(0x0F, MODE_PWM_DSHOT600);

// Enable channels
for (int i = 0; i < 4; i++) {
    rcout->enable_ch(i);
}

// Atomic motor update
rcout->cork();
rcout->write(CH_1, 1200);  // 20% throttle
rcout->write(CH_2, 1200);
rcout->write(CH_3, 1200);
rcout->write(CH_4, 1200);
rcout->push();
```

### Advanced DShot Configuration
```cpp
// Configure DShot with telemetry
rcout->set_output_mode(0x0F, MODE_PWM_DSHOT600);
rcout->set_bidir_dshot_mask(0x0F);  // Enable bidirectional
rcout->set_dshot_rate(2, 400);      // 2x main loop rate
rcout->set_motor_poles(14);         // 14-pole motors

// Configure ESC settings
rcout->send_dshot_command(DSHOT_EXTENDED_TELEMETRY_ENABLE);
rcout->send_dshot_command(DSHOT_SAVE);

// Monitor telemetry
uint16_t rpm = rcout->get_erpm(CH_1);
float error_rate = rcout->get_erpm_error_rate(CH_1);
```

### LED Status Display
```cpp
// Configure 8 NeoPixels for status indication
rcout->set_serial_led_num_LEDs(CH_9, 8, MODE_NEOPIXEL);

// Set startup pattern (blue fade)
for (int i = 0; i < 8; i++) {
    uint8_t intensity = 32 + i * 16;
    rcout->set_serial_led_rgb_data(CH_9, i, 0, 0, intensity);
}
rcout->serial_led_send(CH_9);

// Update for armed state (solid green)
rcout->set_serial_led_rgb_data(CH_9, -1, 0, 255, 0);  // All LEDs
rcout->serial_led_send(CH_9);
```

## Safety Guidelines and Best Practices

### Initialization Sequence
1. **Hardware Initialization**: Call `init()` before any other operations
2. **Mode Configuration**: Set appropriate output modes for all channels
3. **Safety Setup**: Configure failsafe PWM values for all motor channels
4. **Channel Enable**: Enable only required channels after configuration
5. **Testing**: Verify output with low/safe values before normal operation

### Operational Safety
- **Always cork/push motor updates** for synchronized timing
- **Check return values** for critical operations like mode changes
- **Monitor telemetry error rates** for communication health
- **Use appropriate failsafe values** for each vehicle configuration
- **Limit LED update frequency** to prevent system impact

### Protocol-Specific Considerations
- **DShot**: Requires compatible ESCs and proper timing configuration
- **OneShot**: Needs careful frequency coordination with main loop
- **PWM**: Universal compatibility but limited precision
- **NeoPixel**: High current draw may require external power supply

### Debugging and Troubleshooting
- **Use banner output** to verify mode configuration
- **Monitor timer info** for hardware resource conflicts
- **Check error rates** for communication issues
- **Verify scaling parameters** for UAVCAN/percentage ESCs

This comprehensive API documentation provides complete coverage of the AP_HAL::RCOutput interface, including safety-critical features, advanced protocol support, and practical integration examples essential for ArduPilot's autonomous vehicle control capabilities.