# AP_HAL GPIO and PWM Interface Documentation

## Overview

The AP_HAL GPIO subsystem provides a hardware-abstracted interface for digital I/O operations, interrupt handling, and PWM signal measurement across all supported ArduPilot platforms. This comprehensive API enables safe and efficient control of general-purpose input/output pins, interrupt-driven event handling, and precise PWM signal acquisition for flight control applications.

## Architecture

The GPIO interface is structured around three primary classes that provide different levels of abstraction and functionality:

```mermaid
classDiagram
    AP_HAL_GPIO <|-- Platform_GPIO
    AP_HAL_GPIO --> DigitalSource
    AP_HAL_GPIO --> PWMSource
    AP_HAL_GPIO --> InterruptHandler
    
    class AP_HAL_GPIO {
        +init()
        +pinMode(pin, mode)
        +read(pin)
        +write(pin, value)
        +toggle(pin)
        +attach_interrupt(pin, handler, mode)
        +channel(n) DigitalSource
    }
    
    class DigitalSource {
        +mode(output)
        +read()
        +write(value)
        +toggle()
    }
    
    class PWMSource {
        +set_pin(pin, subsystem)
        +get_pwm_us()
        +get_pwm_avg_us()
        -irq_handler(pin, state, timestamp)
    }
```

## Pin Mode Constants

### GPIO Pin Modes

| Constant | Value | Description | Safety Considerations |
|----------|-------|-------------|----------------------|
| `HAL_GPIO_INPUT` | 0 | Configure pin as digital input | Default safe state for most pins |
| `HAL_GPIO_OUTPUT` | 1 | Configure pin as digital output | Verify pin capabilities before use |
| `HAL_GPIO_ALT` | 2 | Configure pin for alternate function | Platform-specific alternate functions |

**Safety Note:** Always verify pin capabilities using `valid_pin()` before configuration to prevent hardware damage.

## Class Reference

### AP_HAL::GPIO

The main GPIO interface providing system-wide digital I/O control and interrupt management.

#### Initialization

```cpp
/**
 * @brief Initialize the GPIO subsystem
 * 
 * @details Initializes hardware-specific GPIO controllers and prepares
 *          the system for digital I/O operations. Must be called once
 *          during system startup before any GPIO operations.
 * 
 * @note This method is called automatically by the HAL initialization
 * @warning Calling this method multiple times may cause unpredictable behavior
 */
virtual void init() = 0;
```

#### Pin Configuration

```cpp
/**
 * @brief Configure pin mode for digital I/O operations
 * 
 * @details Sets the specified pin to input, output, or alternate function mode.
 *          Input mode configures the pin with high impedance for reading digital
 *          signals. Output mode enables the pin to drive logic levels.
 * 
 * @param[in] pin      GPIO pin number (platform-specific numbering)
 * @param[in] output   Pin mode: HAL_GPIO_INPUT, HAL_GPIO_OUTPUT, or HAL_GPIO_ALT
 * 
 * @note Pin numbering varies by platform - consult board documentation
 * @warning Verify pin availability with valid_pin() before configuration
 * @warning Setting output mode on input-only pins may damage hardware
 * 
 * @see HAL_GPIO_INPUT, HAL_GPIO_OUTPUT, HAL_GPIO_ALT
 */
virtual void pinMode(uint8_t pin, uint8_t output) = 0;

/**
 * @brief Configure pin mode with alternate function selection
 * 
 * @details Extended pin configuration supporting alternate functions such as
 *          PWM output, UART, SPI, or I2C interfaces. The alt parameter
 *          specifies the alternate function number (platform-specific).
 * 
 * @param[in] pin      GPIO pin number
 * @param[in] output   Base pin mode (HAL_GPIO_ALT typically)
 * @param[in] alt      Platform-specific alternate function identifier
 * 
 * @note Optional interface - not all platforms support alternate functions
 * @warning Alternate function numbers are platform-specific
 */
virtual void pinMode(uint8_t pin, uint8_t output, uint8_t alt) {};
```

#### Digital I/O Operations

```cpp
/**
 * @brief Read digital state from input pin
 * 
 * @details Reads the current logic level of the specified pin. Returns 1 for
 *          logic high (typically 3.3V or 5V) and 0 for logic low (0V).
 *          Pin must be configured as input or alternate function.
 * 
 * @param[in] pin GPIO pin number to read
 * 
 * @return uint8_t Digital state: 1 for high, 0 for low
 * 
 * @note Reading output pins returns the driven state, not external voltage
 * @warning Reading unconfigured pins may return undefined values
 */
virtual uint8_t read(uint8_t pin) = 0;

/**
 * @brief Write digital state to output pin
 * 
 * @details Sets the specified pin to logic high (1) or logic low (0). Pin must
 *          be configured as output mode. High state drives pin to VCC level,
 *          low state drives pin to ground potential.
 * 
 * @param[in] pin   GPIO pin number to write
 * @param[in] value Digital state: 1 for high, 0 for low
 * 
 * @note Pin must be configured as HAL_GPIO_OUTPUT before writing
 * @warning Writing to input-configured pins has no effect
 * @warning Verify current sink/source capabilities before connecting loads
 */
virtual void write(uint8_t pin, uint8_t value) = 0;

/**
 * @brief Toggle output pin state
 * 
 * @details Inverts the current output state of the specified pin. If pin is
 *          currently high, it becomes low, and vice versa. Provides atomic
 *          toggle operation for efficient state switching.
 * 
 * @param[in] pin GPIO pin number to toggle
 * 
 * @note Pin must be configured as HAL_GPIO_OUTPUT
 * @warning Toggling input pins has no effect
 */
virtual void toggle(uint8_t pin) = 0;
```

#### Pin Validation and Utility Functions

```cpp
/**
 * @brief Validate pin number for GPIO operations
 * 
 * @details Checks if the specified pin number is valid for GPIO operations
 *          on the current platform. Returns true for valid pins that can
 *          be safely configured and used for digital I/O.
 * 
 * @param[in] pin GPIO pin number to validate
 * 
 * @return bool true if pin is valid, false otherwise
 * 
 * @note Always check pin validity before configuration to prevent errors
 * @warning Using invalid pins may cause system instability
 */
virtual bool valid_pin(uint8_t pin) const { return true; }

/**
 * @brief Get servo channel associated with GPIO pin
 * 
 * @details Maps a GPIO pin number to its corresponding servo output channel
 *          if available. This mapping enables coordination between GPIO
 *          operations and servo output functions on shared pins.
 * 
 * @param[in]  pin      GPIO pin number to map
 * @param[out] servo_ch Servo channel number (zero-based indexing)
 * 
 * @return bool true on successful mapping, false if no association exists
 * 
 * @note Not all pins have servo channel associations
 * @warning Servo channel numbers use zero-based indexing
 */
virtual bool pin_to_servo_channel(uint8_t pin, uint8_t& servo_ch) const { return false; }
```

#### Pin State Management

```cpp
/**
 * @brief Save current pin configuration mode
 * 
 * @details Retrieves the current configuration mode of the specified pin
 *          including direction, pull-up/pull-down settings, and alternate
 *          function selections. Enables state preservation for temporary
 *          configuration changes.
 * 
 * @param[in]  pin  GPIO pin number
 * @param[out] mode Current pin configuration (platform-specific format)
 * 
 * @return bool true if mode retrieved successfully, false otherwise
 * 
 * @note Mode format is platform-specific - use only with set_mode()
 * @warning Not all platforms support pin state save/restore
 */
virtual bool get_mode(uint8_t pin, uint32_t &mode) { return false; }

/**
 * @brief Restore previously saved pin configuration
 * 
 * @details Restores pin configuration from a previously saved mode value.
 *          Used in conjunction with get_mode() to temporarily change pin
 *          configuration and then restore original settings.
 * 
 * @param[in] pin  GPIO pin number
 * @param[in] mode Previously saved pin configuration
 * 
 * @note Mode value must be obtained from previous get_mode() call
 * @warning Using invalid mode values may cause unpredictable behavior
 */
virtual void set_mode(uint8_t pin, uint32_t mode) {}
```

### Interrupt Handling

#### Interrupt Types

```cpp
/**
 * @brief Interrupt trigger type enumeration
 * 
 * Defines the edge or level conditions that trigger GPIO interrupts.
 * These constants specify when the interrupt handler function is called.
 */
enum INTERRUPT_TRIGGER_TYPE {
    INTERRUPT_NONE,    ///< No interrupt - disables interrupt on pin
    INTERRUPT_FALLING, ///< Trigger on falling edge (high to low transition)
    INTERRUPT_RISING,  ///< Trigger on rising edge (low to high transition)
    INTERRUPT_BOTH,    ///< Trigger on both rising and falling edges
};
```

#### Interrupt Handler Function Type

```cpp
/**
 * @brief GPIO interrupt handler function signature
 * 
 * @details Function signature for GPIO interrupt callbacks. Handler functions
 *          must match this signature to receive interrupt notifications.
 *          Handlers execute in interrupt context with strict timing constraints.
 * 
 * @param[in] pin       GPIO pin number that triggered the interrupt
 * @param[in] state     New pin state: true for high, false for low
 * @param[in] timestamp Microsecond timestamp when interrupt occurred
 * 
 * @warning Handlers execute in interrupt context - keep execution time minimal
 * @warning Avoid blocking operations, memory allocation, or complex logic
 * @warning Use volatile variables for data shared between handler and main code
 */
FUNCTOR_TYPEDEF(irq_handler_fn_t, void, uint8_t, bool, uint32_t);
```

#### Interrupt Attachment

```cpp
/**
 * @brief Attach interrupt handler to GPIO pin
 * 
 * @details Registers an interrupt handler function to be called when the
 *          specified pin changes state according to the trigger mode. Only
 *          one handler can be attached per pin. Handler executes in interrupt
 *          context with microsecond-precision timestamps.
 * 
 * @param[in] pin  GPIO pin number for interrupt attachment
 * @param[in] fn   Interrupt handler function matching irq_handler_fn_t signature
 * @param[in] mode Trigger condition (INTERRUPT_RISING, INTERRUPT_FALLING, etc.)
 * 
 * @return bool true if interrupt attached successfully, false on failure
 * 
 * @note Pin must be configured as input before attaching interrupt
 * @warning Handler functions must complete quickly to avoid system disruption
 * @warning Only one handler per pin - multiple attachments will fail
 * 
 * @see irq_handler_fn_t, INTERRUPT_TRIGGER_TYPE
 */
virtual bool attach_interrupt(uint8_t pin,
                              irq_handler_fn_t fn,
                              INTERRUPT_TRIGGER_TYPE mode) {
    return false;
}

/**
 * @brief Attach simple interrupt handler to GPIO pin
 * 
 * @details Alternative interrupt attachment using AP_HAL::Proc function
 *          signature. This simpler interface provides interrupt notification
 *          without pin state or timestamp information.
 * 
 * @param[in] pin  GPIO pin number for interrupt attachment
 * @param[in] proc Simple interrupt handler function
 * @param[in] mode Trigger condition for interrupt
 * 
 * @return bool true if interrupt attached successfully, false on failure
 * 
 * @note Use irq_handler_fn_t version for applications requiring timing data
 * @warning Proc handlers receive no parameters - use global variables for state
 */
virtual bool attach_interrupt(uint8_t pin,
                              AP_HAL::Proc proc,
                              INTERRUPT_TRIGGER_TYPE mode) {
    return false;
}

/**
 * @brief Detach interrupt handler from GPIO pin
 * 
 * @details Removes any interrupt handler attached to the specified pin,
 *          disabling interrupt generation. Pin remains configured but
 *          no longer triggers interrupt events.
 * 
 * @param[in] pin GPIO pin number to detach
 * 
 * @return bool true if interrupt detached successfully, false on failure
 * 
 * @note Safe to call on pins without attached interrupts
 * @warning Pending interrupts may still execute after detachment
 */
bool detach_interrupt(uint8_t pin) {
    if (attach_interrupt(pin, (irq_handler_fn_t)nullptr, AP_HAL::GPIO::INTERRUPT_NONE)) {
        return true;
    }
    return attach_interrupt(pin, (AP_HAL::Proc)nullptr, AP_HAL::GPIO::INTERRUPT_NONE);
}
```

#### Blocking Pin Wait

```cpp
/**
 * @brief Block waiting for pin state change
 * 
 * @details Suspends execution until the specified pin changes state according
 *          to the trigger mode, or until the timeout expires. Provides
 *          synchronous waiting for GPIO events without interrupt overhead.
 * 
 * @param[in] pin        GPIO pin number to monitor
 * @param[in] mode       Trigger condition to wait for
 * @param[in] timeout_us Maximum wait time in microseconds (0 = wait forever)
 * 
 * @return bool true if pin changed within timeout, false on timeout
 * 
 * @note Blocks calling thread until pin change or timeout
 * @warning Long waits may affect real-time system performance
 * @warning Timeout of 0 means infinite wait - use with caution
 */
virtual bool wait_pin(uint8_t pin, INTERRUPT_TRIGGER_TYPE mode, uint32_t timeout_us) { 
    return false; 
}
```

### DigitalSource Interface

The DigitalSource class provides an object-oriented interface for controlling individual GPIO pins with simplified state management.

```cpp
/**
 * @brief Object-oriented digital pin interface
 * 
 * @details Provides a simplified, object-oriented interface for controlling
 *          individual GPIO pins. Each DigitalSource instance manages a single
 *          pin with integrated state tracking and convenience methods.
 */
class AP_HAL::DigitalSource {
public:
    /**
     * @brief Configure pin direction
     * 
     * @details Sets the pin associated with this DigitalSource to input or
     *          output mode. This is equivalent to calling GPIO::pinMode()
     *          but operates on the pin bound to this object instance.
     * 
     * @param[in] output Pin mode: 0 for input, 1 for output
     * 
     * @note Pin number is set when DigitalSource object is created
     * @warning Verify pin capabilities before setting output mode
     */
    virtual void mode(uint8_t output) = 0;

    /**
     * @brief Read current pin state
     * 
     * @details Reads the digital state of the pin associated with this
     *          DigitalSource instance. Returns logic level as 0 or 1.
     * 
     * @return uint8_t Pin state: 1 for high, 0 for low
     * 
     * @note Reading output pins returns driven state
     * @warning Undefined behavior if pin not properly configured
     */
    virtual uint8_t read() = 0;

    /**
     * @brief Write pin state
     * 
     * @details Sets the digital output state of the pin associated with
     *          this DigitalSource instance. Pin must be configured as output.
     * 
     * @param[in] value Digital state: 1 for high, 0 for low
     * 
     * @note Pin must be configured as output before writing
     * @warning No effect if pin configured as input
     */
    virtual void write(uint8_t value) = 0;

    /**
     * @brief Toggle pin output state
     * 
     * @details Inverts the current output state of the pin. Provides atomic
     *          toggle operation equivalent to reading current state and
     *          writing the opposite value.
     * 
     * @note Pin must be configured as output
     * @warning No effect if pin configured as input
     */
    virtual void toggle() = 0;
};
```

### PWMSource Interface

The PWMSource class provides precise PWM signal measurement capabilities with interrupt-driven acquisition and statistical analysis.

```cpp
/**
 * @brief PWM signal measurement and analysis
 * 
 * @details Provides high-precision PWM signal measurement using interrupt-driven
 *          edge detection. Measures pulse width timing with microsecond resolution
 *          and maintains statistical averages for signal analysis.
 * 
 * @note PWMSource automatically detaches interrupts on destruction
 * @warning Only one PWMSource should be attached to each pin
 */
class AP_HAL::PWMSource {
public:
    /**
     * @brief PWMSource destructor
     * 
     * @details Automatically detaches any interrupt handler and cleans up
     *          resources when PWMSource object is destroyed. Ensures proper
     *          resource cleanup and prevents interrupt handler corruption.
     * 
     * @note Destructor calls detach_interrupt() if interrupt was attached
     * @warning Destructor assumes detach_interrupt() always succeeds
     */
    ~PWMSource();
```

#### Pin Management

```cpp
    /**
     * @brief Attach PWMSource to GPIO pin
     * 
     * @details Configures the specified pin for PWM input measurement by
     *          setting input mode and attaching interrupt handlers for both
     *          rising and falling edges. Automatically detaches from previous
     *          pin if already configured.
     * 
     * @param[in] new_pin   GPIO pin number for PWM measurement
     * @param[in] subsystem Subsystem name for error reporting
     * 
     * @return bool true if successfully attached, false on failure
     * 
     * @note Pin numbers ≤ 0 are considered invalid
     * @note Subsystem string used in GCS error messages for debugging
     * @warning Automatically detaches from previous pin before attaching to new pin
     * @warning Pin must support interrupt attachment
     * 
     * Source: libraries/AP_HAL/GPIO.cpp:18-64
     */
    bool set_pin(int16_t new_pin, const char *subsystem);

    /**
     * @brief Get currently attached pin number
     * 
     * @details Returns the GPIO pin number currently associated with this
     *          PWMSource instance, or -1 if no pin is attached.
     * 
     * @return int16_t Pin number or -1 if not attached
     * 
     * @note Pin number set by successful set_pin() call
     * @note Returns -1 for uninitialized PWMSource instances
     */
    int16_t pin() const { return _pin; }
```

#### PWM Measurement

```cpp
    /**
     * @brief Get last measured PWM pulse width
     * 
     * @details Returns the most recently measured PWM pulse width in microseconds.
     *          This value represents the time between rising and falling edges
     *          of the most recent complete pulse. Reading this value clears
     *          the internal measurement.
     * 
     * @return uint16_t Pulse width in microseconds, 0 if no new measurement
     * 
     * @note Reading this value clears internal measurement to 0
     * @note Returns 0 if no complete pulse measured since last read
     * @warning Interrupt disable during read may affect system timing
     * 
     * Source: libraries/AP_HAL/GPIO.cpp:88-97
     */
    uint16_t get_pwm_us();

    /**
     * @brief Get average PWM pulse width
     * 
     * @details Returns the arithmetic mean of all PWM pulse measurements
     *          since the last call to this function. Provides statistical
     *          averaging for noise reduction and signal stability analysis.
     *          Reading this value resets the averaging statistics.
     * 
     * @return uint16_t Average pulse width in microseconds, 0 if no measurements
     * 
     * @note Reading this value resets average calculation
     * @note Returns 0 if no pulses measured since last call
     * @warning Interrupt disable during calculation may affect system timing
     * 
     * Source: libraries/AP_HAL/GPIO.cpp:99-114
     */
    uint16_t get_pwm_avg_us();
```

#### Internal Implementation

```cpp
private:
    /**
     * @brief Interrupt handler for PWM edge detection
     * 
     * @details Internal interrupt handler called on both rising and falling
     *          edges of the PWM signal. Calculates pulse width by measuring
     *          time between rising edge (pulse start) and falling edge
     *          (pulse end). Updates measurement statistics for averaging.
     * 
     * @param[in] pin           GPIO pin number (unused in current implementation)
     * @param[in] pin_state     Pin state: true for rising edge, false for falling
     * @param[in] timestamp_us  Microsecond timestamp of edge occurrence
     * 
     * @note Handler executes in interrupt context with timing constraints
     * @note Missing interrupts may cause measurement errors
     * @warning Handler must complete quickly to avoid system disruption
     * 
     * Source: libraries/AP_HAL/GPIO.cpp:67-85
     */
    void irq_handler(uint8_t pin, bool pin_state, uint32_t timestamp);

    // Internal state variables
    uint16_t _irq_value_us;         ///< Last calculated PWM value (interrupt copy)
    uint32_t _pulse_start_us;       ///< System time of pulse start (rising edge)
    int16_t _pin = -1;              ///< Currently attached pin number
    uint32_t _irq_value_us_sum;     ///< Sum for average calculation
    uint32_t _irq_value_us_count;   ///< Count for average calculation
    bool interrupt_attached;        ///< Flag indicating interrupt attachment status
};
```

## Usage Examples

### Basic Digital I/O

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void setup_basic_gpio() {
    // Initialize GPIO subsystem
    hal.gpio->init();
    
    // Configure pin 13 as output (LED)
    if (hal.gpio->valid_pin(13)) {
        hal.gpio->pinMode(13, HAL_GPIO_OUTPUT);
        hal.gpio->write(13, 1);  // Turn on LED
    }
    
    // Configure pin 12 as input (button)
    if (hal.gpio->valid_pin(12)) {
        hal.gpio->pinMode(12, HAL_GPIO_INPUT);
    }
}

void blink_led() {
    static uint32_t last_toggle = 0;
    uint32_t now = AP_HAL::millis();
    
    if (now - last_toggle > 500) {  // Toggle every 500ms
        hal.gpio->toggle(13);
        last_toggle = now;
    }
}

bool read_button() {
    if (hal.gpio->valid_pin(12)) {
        return hal.gpio->read(12) == 0;  // Active low button
    }
    return false;
}
```

### Interrupt-Driven GPIO

```cpp
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

// Interrupt handler variables (must be volatile)
static volatile uint32_t interrupt_count = 0;
static volatile uint32_t last_interrupt_time = 0;

// Interrupt handler function
void gpio_interrupt_handler(uint8_t pin, bool pin_state, uint32_t timestamp) {
    // Keep handler minimal - just update counters
    interrupt_count++;
    last_interrupt_time = timestamp;
}

void setup_interrupt_gpio() {
    const uint8_t interrupt_pin = 14;
    
    // Validate pin and configure as input
    if (!hal.gpio->valid_pin(interrupt_pin)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid interrupt pin %d", interrupt_pin);
        return;
    }
    
    hal.gpio->pinMode(interrupt_pin, HAL_GPIO_INPUT);
    
    // Attach interrupt handler for rising edges
    if (!hal.gpio->attach_interrupt(interrupt_pin, 
                                   gpio_interrupt_handler,
                                   AP_HAL::GPIO::INTERRUPT_RISING)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Failed to attach interrupt to pin %d", interrupt_pin);
        return;
    }
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Interrupt attached to pin %d", interrupt_pin);
}

void check_interrupt_status() {
    static uint32_t last_count = 0;
    
    // Read volatile variables atomically
    void *irqstate = hal.scheduler->disable_interrupts_save();
    uint32_t current_count = interrupt_count;
    uint32_t last_time = last_interrupt_time;
    hal.scheduler->restore_interrupts(irqstate);
    
    if (current_count != last_count) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                      "Interrupt count: %u, last at %u us", 
                      (unsigned)current_count, 
                      (unsigned)last_time);
        last_count = current_count;
    }
}
```

### PWM Signal Measurement

```cpp
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

// PWM measurement instance
static AP_HAL::PWMSource pwm_input;

void setup_pwm_measurement() {
    const int16_t pwm_pin = 15;
    const char* subsystem = "PWM_TEST";
    
    // Attach PWMSource to pin
    if (pwm_input.set_pin(pwm_pin, subsystem)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PWM measurement attached to pin %d", pwm_pin);
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Failed to attach PWM measurement to pin %d", pwm_pin);
    }
}

void read_pwm_signals() {
    static uint32_t last_report = 0;
    uint32_t now = AP_HAL::millis();
    
    if (now - last_report > 1000) {  // Report every second
        // Get latest PWM measurement
        uint16_t latest_pwm = pwm_input.get_pwm_us();
        
        // Get average PWM over last second
        uint16_t average_pwm = pwm_input.get_pwm_avg_us();
        
        if (latest_pwm > 0 || average_pwm > 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, 
                          "PWM - Latest: %u us, Average: %u us", 
                          latest_pwm, average_pwm);
        }
        
        last_report = now;
    }
}

// Check for typical RC PWM signal range
bool is_valid_rc_pwm(uint16_t pwm_us) {
    return (pwm_us >= 900 && pwm_us <= 2100);
}

void validate_pwm_signal() {
    uint16_t pwm = pwm_input.get_pwm_us();
    if (pwm > 0) {
        if (is_valid_rc_pwm(pwm)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Valid RC PWM: %u us", pwm);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Invalid RC PWM: %u us", pwm);
        }
    }
}
```

### DigitalSource Usage

```cpp
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

void setup_digital_source() {
    // Get DigitalSource for pin 16
    AP_HAL::DigitalSource* led_pin = hal.gpio->channel(16);
    
    if (led_pin != NULL) {
        // Configure as output
        led_pin->mode(HAL_GPIO_OUTPUT);
        
        // Turn on LED
        led_pin->write(1);
        
        // Demonstrate toggle operation
        for (int i = 0; i < 5; i++) {
            hal.scheduler->delay(200);
            led_pin->toggle();
        }
    }
}
```

## Safety Considerations

### Interrupt Handler Safety

**Critical Safety Requirements:**
- **Minimal Execution Time**: Interrupt handlers must complete within microseconds to avoid disrupting real-time control loops
- **No Blocking Operations**: Never call delay(), wait functions, or perform I/O operations in interrupt context
- **Volatile Variables**: Use `volatile` keyword for all variables shared between interrupt handlers and main code
- **Atomic Operations**: Disable interrupts when accessing shared data structures from main code

### Pin Configuration Safety

**Hardware Protection:**
- **Pin Validation**: Always call `valid_pin()` before configuring or using GPIO pins
- **Current Limits**: Verify GPIO current sink/source capabilities before connecting external loads
- **Voltage Levels**: Ensure signal levels match GPIO specifications (typically 3.3V or 5V logic)
- **Pull-up/Pull-down**: Configure appropriate pull resistors for floating inputs to prevent undefined states

### PWM Measurement Safety

**Signal Integrity:**
- **Noise Filtering**: Use averaging functions to reduce noise impact on measurements
- **Range Validation**: Validate PWM measurements against expected ranges (e.g., 1000-2000µs for RC signals)
- **Timeout Handling**: Implement timeouts for PWM signal loss detection
- **Debouncing**: Consider software debouncing for mechanical switch inputs

## Platform-Specific Considerations

### ChibiOS (STM32) Platforms

- **Pin Mapping**: GPIO pin numbers may differ from physical pin numbers - consult board schematics
- **Alternate Functions**: Many pins support multiple functions (GPIO, PWM, UART, SPI, I2C)
- **Interrupt Priority**: GPIO interrupts operate at configurable priority levels
- **DMA Support**: Some platforms support DMA-based GPIO operations for high-speed I/O

### Linux Platforms

- **sysfs Interface**: GPIO operations may use Linux sysfs interface under the hood
- **Root Privileges**: Some GPIO operations may require elevated privileges
- **Device Tree**: Pin availability depends on device tree configuration
- **Real-time Constraints**: Linux scheduling may affect interrupt timing precision

### SITL (Simulation) Platform

- **Virtual GPIO**: GPIO operations are simulated - no actual hardware interaction
- **Testing Framework**: Ideal for algorithm development and testing without hardware
- **Unlimited Pins**: All pin numbers considered valid for testing purposes
- **Deterministic Timing**: Interrupt timing is simulated for reproducible testing

## Performance Characteristics

### GPIO Operation Timing

| Operation | Typical Latency | Platform Dependency |
|-----------|----------------|-------------------|
| Pin Read | 0.1-1.0 µs | Low |
| Pin Write | 0.1-1.0 µs | Low |
| Pin Toggle | 0.1-1.0 µs | Low |
| Mode Configuration | 1-10 µs | Medium |
| Interrupt Attachment | 10-100 µs | High |

### PWM Measurement Accuracy

| Parameter | Specification | Notes |
|-----------|--------------|-------|
| **Resolution** | 1 µs | Limited by system timer resolution |
| **Range** | 10 µs - 65535 µs | 16-bit measurement storage |
| **Accuracy** | ±1 µs typical | Depends on interrupt latency |
| **Update Rate** | Signal dependent | Limited by PWM signal frequency |

### Memory Usage

| Component | RAM Usage | Flash Usage |
|-----------|-----------|-------------|
| **GPIO Base Class** | ~100 bytes | ~2KB |
| **PWMSource Instance** | ~20 bytes | ~1KB |
| **DigitalSource Instance** | ~4 bytes | ~500 bytes |
| **Interrupt Handler** | ~50 bytes | ~1KB |

## Error Handling and Diagnostics

### Common Error Conditions

1. **Invalid Pin Numbers**: Use `valid_pin()` to check pin availability
2. **Interrupt Attachment Failures**: Pin may not support interrupts or already in use
3. **PWM Signal Loss**: Implement timeout detection for signal monitoring
4. **Mode Configuration Errors**: Verify pin supports requested mode before configuration

### Diagnostic Messages

The GPIO subsystem integrates with ArduPilot's GCS messaging system for error reporting:

```cpp
// PWM attachment failure
GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s: Failed to attach interrupt to %d", subsystem, pin);

// PWM detachment failure  
GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s: Failed to detach interrupt from %d", subsystem, pin);
```

### Debug Techniques

1. **GCS Messages**: Use `GCS_SEND_TEXT()` for runtime diagnostics
2. **Pin State Monitoring**: Regularly check pin states in main loop
3. **Interrupt Counting**: Monitor interrupt frequency for signal validation
4. **Performance Monitoring**: Track interrupt handler execution time

## Integration with ArduPilot Systems

### Flight Control Integration

- **Servo Output Coordination**: GPIO pins may share resources with servo output channels
- **Sensor Integration**: GPIO interrupts used for external sensor data acquisition
- **Failsafe Systems**: GPIO inputs monitor external safety switches and kill switches
- **Status Indication**: GPIO outputs drive status LEDs and external indicators

### Communication Systems

- **Serial Port Control**: GPIO pins control serial port enables and flow control
- **Radio Module Interface**: GPIO controls external radio module power and configuration
- **CAN Bus Integration**: GPIO pins provide CAN transceiver control and status monitoring

### Safety Systems

- **Emergency Stop**: GPIO inputs provide hardware emergency stop capability
- **Arm/Disarm Switch**: GPIO monitors external arming/disarming controls
- **Parachute Deployment**: GPIO outputs trigger emergency parachute systems
- **Landing Gear Control**: GPIO interfaces control retractable landing gear

## References

### Source Files
- `libraries/AP_HAL/GPIO.h` - GPIO interface definitions and class declarations
- `libraries/AP_HAL/GPIO.cpp` - PWMSource implementation and interrupt handling

### Related Documentation
- AP_HAL Hardware Abstraction Layer Architecture
- ArduPilot Interrupt System Design
- Platform-Specific GPIO Implementation Guides
- ArduPilot Safety System Integration

### External Standards
- ARM Cortex-M GPIO Programming Reference
- STMicroelectronics HAL GPIO Documentation  
- Linux GPIO sysfs Interface Specification
- RC PWM Signal Standard (1000-2000µs pulse width)

---

**Note**: This documentation reflects the current ArduPilot GPIO interface as implemented in the AP_HAL subsystem. Platform-specific implementations may provide additional features and capabilities beyond this base interface specification.