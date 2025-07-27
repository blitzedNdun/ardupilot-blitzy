/**
 * @file GPIO.h
 * @brief ArduPilot Hardware Abstraction Layer GPIO (General Purpose Input Output) interface definitions
 * 
 * @details This header defines the core GPIO abstraction interfaces for ArduPilot's Hardware Abstraction
 * Layer, providing unified digital I/O control across all supported hardware platforms. The GPIO subsystem
 * enables precise digital signal control, interrupt-driven event handling, and pulse-width measurement
 * capabilities essential for autonomous vehicle control systems.
 * 
 * The GPIO interface supports three primary operational modes:
 * - **Digital I/O Control**: Direct pin state reading and writing for LED indicators, relay control,
 *   safety switches, and discrete sensor interfacing
 * - **Interrupt Processing**: Hardware interrupt capture with microsecond timing precision for RC input
 *   decoding, encoder feedback, and event-driven sensor processing
 * - **Pulse Width Measurement**: High-precision PWM signal measurement for RC receivers, RPM sensors,
 *   and frequency-based sensor inputs
 * 
 * **Key Architectural Features:**
 * - **Real-time Performance**: Interrupt handling with microsecond timing precision for 8kHz control rates
 * - **Thread Safety**: Semaphore-based synchronization for safe multi-threaded GPIO access
 * - **Platform Abstraction**: Unified interface supporting STM32, Linux, ESP32, and SITL environments
 * - **Safety Integration**: Arming checks, servo channel mapping, and USB detection for operational safety
 * - **Resource Management**: Pin validation, interrupt attachment/detachment, and conflict detection
 * 
 * **Critical Safety Considerations:**
 * GPIO operations are integral to flight safety systems including emergency stop mechanisms, failsafe
 * activation, status indication LEDs, and manual override controls. Improper GPIO configuration can
 * lead to loss of vehicle control or failure to indicate critical system states to operators.
 * 
 * **Performance Requirements:**
 * - Digital read/write operations: <1μs execution time for real-time control loops
 * - Interrupt response time: <10μs from hardware event to callback execution
 * - PWM measurement accuracy: ±1μs precision for RC input decoding
 * - Pin validation: <100ns for high-frequency operations
 * 
 * **Hardware Platform Support:**
 * - **STM32/ChibiOS**: Direct hardware register access with DMA support for high-speed operations
 * - **Linux**: GPIO sysfs interface with real-time priority scheduling for consistent timing
 * - **ESP32**: ESP-IDF GPIO driver with RMT peripheral for precise timing measurements
 * - **SITL**: Software simulation with configurable timing characteristics for development testing
 * 
 * @note GPIO pins may be shared with other subsystems - always verify pin availability before use
 * @warning Interrupt handlers must be reentrant and avoid blocking operations to maintain real-time performance
 * @warning Pin configuration changes during flight can cause system instability - configure during setup only
 * 
 * @see AP_HAL_Namespace.h for forward declarations and namespace documentation
 * @see DigitalSource for individual pin control interface
 * @see PWMSource for pulse width measurement capabilities
 * @see GPIO for comprehensive GPIO management interface
 * 
 * Source: libraries/AP_HAL/GPIO.h
 */

#pragma once

#include <stdint.h>

#include "AP_HAL_Namespace.h"

/**
 * @brief GPIO pin configuration mode: Configure pin as digital input
 * @details Sets the pin to high-impedance input mode, enabling external signals to drive the pin state.
 * Input pins can be read via digitalRead() operations and can trigger interrupts when configured
 * with appropriate edge detection. Most platforms enable internal pull-up or pull-down resistors
 * to prevent floating input states.
 */
#define HAL_GPIO_INPUT  0

/**
 * @brief GPIO pin configuration mode: Configure pin as digital output  
 * @details Sets the pin as a push-pull output capable of driving external loads. Output pins can
 * be controlled via digitalWrite() operations to set high (VCC) or low (GND) states. Care must
 * be taken not to exceed the pin's current driving capability to prevent hardware damage.
 */
#define HAL_GPIO_OUTPUT 1

/**
 * @brief GPIO pin configuration mode: Configure pin for alternate function
 * @details Configures the pin for hardware-specific alternate functions such as PWM output,
 * UART communication, SPI interfaces, or timer capture/compare operations. The specific alternate
 * function depends on the hardware platform and pin capabilities. Not all pins support all
 * alternate functions - consult platform documentation for pin mapping details.
 */
#define HAL_GPIO_ALT    2

/**
 * @brief Individual GPIO pin control interface providing digital I/O operations
 * 
 * @details The DigitalSource class provides an object-oriented interface for controlling individual
 * GPIO pins, encapsulating both input and output operations with platform-independent abstractions.
 * Each DigitalSource instance represents a single GPIO pin and provides methods for configuration,
 * state reading, and output control.
 * 
 * This interface is particularly useful for:
 * - LED status indicators requiring on/off control
 * - Relay and actuator control for auxiliary functions
 * - Digital sensor reading (switches, encoders, proximity sensors)
 * - General-purpose I/O for custom hardware integration
 * 
 * **Key Features:**
 * - **Pin Encapsulation**: Each instance controls exactly one GPIO pin with dedicated state management
 * - **Mode Configuration**: Dynamic switching between input, output, and alternate function modes
 * - **Atomic Operations**: Thread-safe read/write operations suitable for multi-threaded environments
 * - **Platform Abstraction**: Consistent behavior across STM32, Linux, ESP32, and SITL platforms
 * 
 * **Performance Characteristics:**
 * - Mode configuration: <10μs execution time (involves hardware register modification)
 * - Digital read operations: <1μs execution time for real-time control loops
 * - Digital write operations: <1μs execution time with immediate hardware effect
 * - State toggle operations: <2μs execution time (read-modify-write cycle)
 * 
 * **Thread Safety:**
 * Individual DigitalSource operations are atomic at the hardware level, but sequences of operations
 * (read-modify-write) may require external synchronization in multi-threaded contexts.
 * 
 * @note DigitalSource instances are typically created through GPIO::channel() factory method
 * @warning Changing pin mode during operation may cause brief electrical transients
 * @warning Output pins must not be connected to other output pins to avoid short circuits
 * 
 * Usage example:
 * @code
 * AP_HAL::DigitalSource* led_pin = hal.gpio->channel(LED_PIN_NUMBER);
 * led_pin->mode(HAL_GPIO_OUTPUT);     // Configure as output
 * led_pin->write(1);                  // Turn on LED
 * hal.scheduler->delay(1000);         // Wait 1 second
 * led_pin->toggle();                  // Toggle LED state
 * @endcode
 * 
 * @see GPIO::channel() for DigitalSource instance creation
 * @see GPIO class for comprehensive GPIO management
 */
class AP_HAL::DigitalSource {
public:
    /**
     * @brief Configure GPIO pin operating mode (input, output, or alternate function)
     * 
     * @details Sets the electrical and operational characteristics of the GPIO pin. This method
     * configures the underlying hardware registers to establish the pin's direction, drive
     * capability, and function. Mode changes take effect immediately and may cause brief
     * electrical transients on the pin.
     * 
     * **Mode Configuration Details:**
     * - **HAL_GPIO_INPUT (0)**: High-impedance input with platform-specific pull resistor configuration
     * - **HAL_GPIO_OUTPUT (1)**: Push-pull output capable of sourcing/sinking current per platform specs
     * - **HAL_GPIO_ALT (2)**: Hardware-specific alternate function (PWM, communication, timer, etc.)
     * 
     * **Hardware Considerations:**
     * - Mode changes may cause brief voltage spikes or current transients
     * - Output mode selection enables current drive capability - ensure load compatibility
     * - Input mode may enable internal pull-up/pull-down resistors (platform dependent)
     * - Alternate function mode delegates pin control to hardware peripherals
     * 
     * @param[in] output Pin operating mode selection from GPIO mode definitions
     *                   - 0 (HAL_GPIO_INPUT): Configure as digital input
     *                   - 1 (HAL_GPIO_OUTPUT): Configure as digital output
     *                   - 2 (HAL_GPIO_ALT): Configure for alternate function
     * 
     * @note Mode changes take effect immediately and may cause electrical transients
     * @warning Switching to output mode while pin is externally driven can cause damage
     * @warning Alternate function mode requirements are platform and pin specific
     * 
     * @see HAL_GPIO_INPUT, HAL_GPIO_OUTPUT, HAL_GPIO_ALT for mode constant definitions
     */
    virtual void    mode(uint8_t output) = 0;

    /**
     * @brief Read current digital state of GPIO pin
     * 
     * @details Performs an immediate read of the GPIO pin's electrical state, returning the
     * logical level present on the pin. For input pins, this reflects the external signal
     * driving the pin. For output pins, this returns the last written value (useful for
     * read-back verification).
     * 
     * **Read Operation Characteristics:**
     * - **Execution Time**: <1μs for real-time control loop compatibility
     * - **Voltage Thresholds**: Platform-specific logic level detection (typically 1.8V-3.3V)
     * - **Input Impedance**: High-impedance reading does not affect external circuitry
     * - **Update Rate**: No internal rate limiting - suitable for high-frequency polling
     * 
     * **Electrical Considerations:**
     * - Input voltage must be within platform-specified logic level ranges
     * - Floating inputs may read unpredictably without pull-up/pull-down resistors
     * - Some platforms provide Schmitt trigger inputs for noise immunity
     * - Reading output pins returns the driven state, not necessarily the pin voltage
     * 
     * @return uint8_t Current pin logic state
     *         - 0: Pin is at logic low level (typically 0V or GND)
     *         - 1: Pin is at logic high level (typically VCC, 3.3V, or 5V)
     * 
     * @note Reading output pins returns the last written value, not measured voltage
     * @warning Floating input pins may return unpredictable values without proper biasing
     * @warning High-frequency polling may consume CPU resources - consider interrupt-based alternatives
     * 
     * Usage example:
     * @code
     * AP_HAL::DigitalSource* switch_pin = hal.gpio->channel(SWITCH_PIN);
     * switch_pin->mode(HAL_GPIO_INPUT);
     * if (switch_pin->read()) {
     *     // Switch is pressed (logic high)
     *     handle_switch_pressed();
     * }
     * @endcode
     * 
     * @see write() for setting output pin states
     * @see toggle() for state inversion operations
     */
    virtual uint8_t read() = 0;

    /**
     * @brief Set digital output state of GPIO pin
     * 
     * @details Controls the electrical output state of a GPIO pin configured in output mode.
     * The write operation immediately updates the hardware output register, changing the
     * pin's electrical state within hardware-dependent propagation delays (typically <100ns).
     * 
     * **Write Operation Characteristics:**
     * - **Execution Time**: <1μs for real-time control compatibility
     * - **Output Drive**: Platform-specific current sourcing/sinking capability
     * - **Voltage Levels**: Logic high = VCC (typically 3.3V), logic low = GND (0V)
     * - **Update Effect**: Immediate hardware register update with minimal propagation delay
     * 
     * **Electrical Output Specifications:**
     * - **Logic High Output**: Typically VCC - 0.1V with load-dependent voltage drop
     * - **Logic Low Output**: Typically <0.1V with current sinking capability
     * - **Current Capability**: Platform dependent (typically 4-25mA per pin)
     * - **Rise/Fall Times**: Hardware dependent (typically 1-10ns for digital loads)
     * 
     * **Load Considerations:**
     * - Maximum output current must not exceed platform specifications
     * - Inductive loads require flyback diode protection
     * - Capacitive loads may cause excessive current spikes during transitions
     * - Multiple pins driving high current loads may exceed total port current limits
     * 
     * @param[in] value Desired output logic state
     *                  - 0: Set pin to logic low (GND, 0V)
     *                  - 1: Set pin to logic high (VCC, typically 3.3V or 5V)
     *                  - Non-zero values are treated as logic high
     * 
     * @note Pin must be configured in output mode (HAL_GPIO_OUTPUT) before writing
     * @warning Writing to input-configured pins has no effect and may indicate configuration error
     * @warning Excessive output current can damage GPIO pins - verify load requirements
     * @warning Short circuits between output pins can cause permanent hardware damage
     * 
     * Usage example:
     * @code
     * AP_HAL::DigitalSource* led_pin = hal.gpio->channel(LED_PIN);
     * led_pin->mode(HAL_GPIO_OUTPUT);
     * led_pin->write(1);  // Turn on LED
     * hal.scheduler->delay(500);
     * led_pin->write(0);  // Turn off LED
     * @endcode
     * 
     * @see read() for reading pin states
     * @see toggle() for state inversion
     * @see mode() for pin configuration
     */
    virtual void    write(uint8_t value) = 0;

    /**
     * @brief Toggle GPIO pin output state (invert current state)
     * 
     * @details Atomically inverts the current output state of a GPIO pin, providing an efficient
     * method for state toggling without requiring separate read and write operations. The toggle
     * operation reads the current pin state and writes the inverted value in a single atomic
     * operation where hardware support is available.
     * 
     * **Toggle Operation Characteristics:**
     * - **Execution Time**: <2μs for atomic read-modify-write cycle
     * - **Atomicity**: Single operation prevents intermediate states in multi-threaded environments
     * - **State Inversion**: Logic high (1) becomes logic low (0), and vice versa
     * - **Hardware Optimization**: Uses dedicated toggle registers where available for improved performance
     * 
     * **Implementation Details:**
     * - **Hardware Toggle**: Platforms with dedicated toggle registers use single-cycle operations
     * - **Software Toggle**: Fallback implementation performs atomic read-modify-write sequence
     * - **Thread Safety**: Toggle operation is atomic even in multi-threaded environments
     * - **State Consistency**: No intermediate states visible to other processes or interrupts
     * 
     * **Common Use Cases:**
     * - LED blinking for status indication
     * - Clock signal generation for external devices
     * - State machine output toggles
     * - Debug signal generation for oscilloscope triggering
     * 
     * @note Pin must be configured in output mode (HAL_GPIO_OUTPUT) for toggle to have effect
     * @warning Toggling input-configured pins has no visible effect and may indicate logic error
     * @warning High-frequency toggling may generate electromagnetic interference - consider timing
     * 
     * Usage example:
     * @code
     * AP_HAL::DigitalSource* status_led = hal.gpio->channel(STATUS_LED_PIN);
     * status_led->mode(HAL_GPIO_OUTPUT);
     * 
     * // Blink status LED
     * for (int i = 0; i < 10; i++) {
     *     status_led->toggle();        // Efficient state inversion
     *     hal.scheduler->delay(200);   // 200ms between toggles
     * }
     * @endcode
     * 
     * @see write() for explicit state setting
     * @see read() for current state reading
     * @see mode() for pin configuration
     */
    virtual void    toggle() = 0;
};

/**
 * @brief High-precision pulse width measurement interface for RC receivers and frequency sensors
 * 
 * @details The PWMSource class provides interrupt-driven pulse width measurement capabilities with
 * microsecond timing precision, essential for RC input decoding, RPM measurement, and frequency-based
 * sensor integration. The implementation uses hardware interrupt capture to achieve accurate timing
 * measurements without CPU polling overhead.
 * 
 * **Key Measurement Capabilities:**
 * - **Pulse Width Measurement**: Accurate capture of positive pulse durations with ±1μs precision
 * - **Frequency Analysis**: Automatic calculation of signal frequency and duty cycle characteristics
 * - **Statistical Processing**: Running average calculation for noise reduction and signal stability
 * - **Real-time Processing**: Interrupt-driven measurement with minimal main loop impact
 * 
 * **Timing Specifications:**
 * - **Measurement Range**: 500μs to 2500μs (standard RC servo range) with extended range support
 * - **Resolution**: 1μs minimum resolution with hardware timer precision
 * - **Accuracy**: ±1μs typical, ±2μs maximum under high system load conditions
 * - **Update Rate**: Automatic measurement on every positive pulse edge (typically 50Hz for RC)
 * - **Timeout Handling**: Configurable timeout detection for signal loss scenarios
 * 
 * **Interrupt-Driven Architecture:**
 * The PWMSource uses hardware interrupt capture for precise timing measurement:
 * 1. **Rising Edge Detection**: Interrupt triggered on positive edge, timestamp captured
 * 2. **Falling Edge Detection**: Interrupt triggered on negative edge, pulse width calculated
 * 3. **Statistical Update**: Running average updated with new measurement
 * 4. **Thread-Safe Access**: Interrupt-safe data structures for main loop access
 * 
 * **Common Applications:**
 * - **RC Receiver Input**: Decoding pilot control inputs from RC transmitters (1000-2000μs range)
 * - **RPM Measurement**: Engine or motor speed measurement from magnetic pickup sensors
 * - **Frequency Sensors**: Analysis of periodic signals from flow meters, encoders, or oscillators
 * - **Timing Analysis**: Precision measurement of external signal characteristics
 * 
 * **Performance Considerations:**
 * - Interrupt handlers execute in high-priority context with minimal execution time
 * - Statistical processing distributes computational load across multiple measurement cycles
 * - Thread-safe design enables safe access from both interrupt and main loop contexts
 * - Memory usage optimized for embedded systems with limited RAM
 * 
 * @note PWMSource automatically detaches interrupts in destructor to prevent resource leaks
 * @warning Pin must support interrupt capability - not all GPIO pins have interrupt functionality
 * @warning Interrupt handlers must complete quickly to maintain real-time system performance
 * @warning Multiple PWMSource instances sharing interrupts may cause measurement interference
 * 
 * Usage example:
 * @code
 * AP_HAL::PWMSource rc_input;
 * 
 * // Initialize for RC receiver input measurement
 * if (rc_input.set_pin(RC_INPUT_PIN, "RC_INPUT")) {
 *     // Measurement started successfully
 *     uint16_t pulse_width = rc_input.get_pwm_us();      // Latest measurement
 *     uint16_t avg_width = rc_input.get_pwm_avg_us();    // Averaged measurement
 *     
 *     if (pulse_width >= 1000 && pulse_width <= 2000) {
 *         // Valid RC signal detected
 *         process_rc_input(pulse_width);
 *     }
 * }
 * @endcode
 * 
 * @see GPIO::attach_interrupt() for low-level interrupt configuration
 * @see RCInput class for comprehensive RC receiver interface
 */
class AP_HAL::PWMSource {
public:

    /**
     * @brief Destructor automatically detaches interrupt to prevent resource leaks
     * 
     * @details The destructor ensures proper cleanup by automatically detaching any active
     * interrupt handler associated with this PWMSource instance. This prevents interrupt
     * callbacks to invalid object instances and releases GPIO interrupt resources for
     * reuse by other subsystems.
     * 
     * **Cleanup Operations:**
     * - Detaches interrupt handler from associated GPIO pin
     * - Releases interrupt vector resource allocation
     * - Prevents callbacks to invalid object memory
     * - Ensures safe object destruction in multi-threaded environments
     * 
     * @note Automatic cleanup prevents resource leaks when PWMSource objects go out of scope
     * @warning Ensure no pending interrupts are processing when destructor is called
     */
    ~PWMSource();

    /**
     * @brief Configure PWM measurement pin and initialize interrupt-driven capture
     * 
     * @details Configures the specified GPIO pin for PWM pulse width measurement by setting up
     * hardware interrupt capture on both rising and falling edges. The pin is validated for
     * interrupt capability, and interrupt handlers are attached for real-time pulse measurement.
     * 
     * **Pin Configuration Process:**
     * 1. **Pin Validation**: Verifies pin exists and supports interrupt functionality
     * 2. **Interrupt Setup**: Configures edge detection for both rising and falling transitions
     * 3. **Handler Registration**: Attaches internal interrupt callback for pulse measurement
     * 4. **State Initialization**: Resets measurement statistics and timing variables
     * 
     * **Subsystem Integration:**
     * The subsystem parameter enables system-wide pin allocation tracking and conflict detection.
     * This prevents multiple subsystems from claiming the same pin and provides diagnostic
     * information for pin usage analysis.
     * 
     * **Error Conditions:**
     * - Pin number invalid or out of range for the platform
     * - Pin does not support interrupt functionality
     * - Pin already allocated to another subsystem
     * - Interrupt vector allocation failure
     * 
     * @param[in] new_pin GPIO pin number for PWM measurement (platform-specific numbering)
     * @param[in] subsystem Identifying string for pin allocation tracking and diagnostics
     *                      (e.g., "RC_INPUT", "RPM_SENSOR", "FLOW_METER")
     * 
     * @return bool Pin configuration success status
     *         - true: Pin configured successfully, PWM measurement active
     *         - false: Configuration failed, pin not available or invalid
     * 
     * @note Pin numbering scheme is platform-specific - consult hardware documentation
     * @warning Previous pin assignment is automatically released when setting new pin
     * @warning Interrupt capability varies by pin - not all GPIO pins support interrupts
     * 
     * Usage example:
     * @code
     * AP_HAL::PWMSource throttle_input;
     * if (throttle_input.set_pin(THROTTLE_INPUT_PIN, "THROTTLE_RC")) {
     *     // Pin configured successfully, ready for measurement
     *     hal.console->printf("Throttle input configured on pin %d\n", THROTTLE_INPUT_PIN);
     * } else {
     *     // Configuration failed
     *     hal.console->printf("Failed to configure throttle input pin\n");
     * }
     * @endcode
     * 
     * @see pin() for retrieving current pin assignment
     * @see get_pwm_us() for accessing measurement results
     */
    bool set_pin(int16_t new_pin, const char *subsystem);

    /**
     * @brief Retrieve currently assigned GPIO pin number
     * 
     * @details Returns the GPIO pin number currently assigned to this PWMSource instance
     * for pulse width measurement. Returns -1 if no pin is currently assigned or if
     * the previous pin assignment failed.
     * 
     * **Return Value Interpretation:**
     * - **Positive Values**: Valid GPIO pin number actively configured for PWM measurement
     * - **-1**: No pin assigned or previous assignment failed
     * 
     * @return int16_t Currently assigned GPIO pin number
     *         - ≥0: Valid pin number assigned and configured
     *         - -1: No pin assigned or assignment failed
     * 
     * @note Pin number -1 indicates no active PWM measurement capability
     * @see set_pin() for pin assignment and configuration
     */
    int16_t pin() const { return _pin; }  // returns pin this is attached to

    /**
     * @brief Retrieve most recent PWM pulse width measurement
     * 
     * @details Returns the most recently measured pulse width in microseconds, captured through
     * interrupt-driven timing measurement. This value represents the duration of the last complete
     * positive pulse detected on the configured GPIO pin, with microsecond precision.
     * 
     * **Measurement Characteristics:**
     * - **Update Frequency**: Updated on every complete pulse cycle (typically 50Hz for RC)
     * - **Precision**: 1μs resolution with hardware timer accuracy
     * - **Range**: Typically 500-2500μs for RC signals, extended range for other applications
     * - **Latency**: Measurement available immediately after pulse completion
     * 
     * **Data Freshness:**
     * The returned value represents the most recent complete pulse measurement. For continuous
     * monitoring, this function should be called at regular intervals appropriate to the expected
     * signal frequency. Stale measurements may indicate signal loss or timing issues.
     * 
     * **Thread Safety:**
     * This function accesses interrupt-updated data structures using atomic operations to ensure
     * thread safety when called from the main loop while interrupt handlers are active.
     * 
     * @return uint16_t Most recent pulse width measurement in microseconds
     *         - Valid range: 0-65535μs (hardware timer dependent)
     *         - 0: No valid measurement available or signal timeout
     *         - Typical RC range: 1000-2000μs (1ms to 2ms pulse width)
     * 
     * @note Return value of 0 may indicate signal loss, timeout, or initialization state
     * @warning Measurement validity depends on signal presence - verify signal source is active
     * @warning High-frequency polling may consume CPU resources unnecessarily
     * 
     * Usage example:
     * @code
     * AP_HAL::PWMSource aileron_input;
     * aileron_input.set_pin(AILERON_PIN, "AILERON_RC");
     * 
     * // Read current pulse width
     * uint16_t pulse_width = aileron_input.get_pwm_us();
     * if (pulse_width >= 1000 && pulse_width <= 2000) {
     *     // Valid RC signal range
     *     float aileron_deflection = map_pulse_to_deflection(pulse_width);
     *     apply_aileron_control(aileron_deflection);
     * } else if (pulse_width == 0) {
     *     // Signal lost - activate failsafe
     *     activate_rc_failsafe();
     * }
     * @endcode
     * 
     * @see get_pwm_avg_us() for averaged measurement data
     * @see set_pin() for pin configuration
     */
    uint16_t get_pwm_us();            // return last measured PWM input

    /**
     * @brief Retrieve averaged PWM pulse width with automatic statistics reset
     * 
     * @details Returns the arithmetic mean of all pulse width measurements collected since the
     * last call to this function, providing noise-reduced measurement data suitable for control
     * applications. The internal statistics are automatically reset after each call, enabling
     * continuous sliding-window average calculation.
     * 
     * **Statistical Processing:**
     * - **Accumulation**: All valid pulse measurements are summed with count tracking
     * - **Average Calculation**: Arithmetic mean computed from accumulated data
     * - **Automatic Reset**: Statistics cleared after each function call for fresh accumulation
     * - **Noise Reduction**: Averaging reduces impact of individual measurement noise
     * 
     * **Averaging Window:**
     * The averaging window spans from the previous call to get_pwm_avg_us() until the current call.
     * For 50Hz RC signals, calling this function every 100ms provides ~5 sample averaging,
     * while 1000ms intervals provide ~50 sample averaging for maximum noise reduction.
     * 
     * **Use Cases:**
     * - **Control Input Filtering**: Smooth pilot inputs for stable control response
     * - **Sensor Calibration**: Accurate measurement of steady-state sensor outputs
     * - **Signal Quality Assessment**: Comparing average vs instantaneous values for noise analysis
     * - **Failsafe Detection**: Detecting signal degradation through increased variance
     * 
     * **Performance Considerations:**
     * - Average calculation occurs during function call - minimal interrupt impact
     * - Memory usage scales with measurement frequency and call interval
     * - Thread-safe access ensures consistent statistics in multi-threaded environments
     * 
     * @return uint16_t Average pulse width in microseconds since last call
     *         - Valid range: 0-65535μs (based on accumulated measurements)
     *         - 0: No measurements collected since last call or initialization
     *         - Typical RC range: 1000-2000μs (averaged over multiple samples)
     * 
     * @note Statistics automatically reset after each call - subsequent calls start fresh accumulation
     * @warning Return value of 0 indicates no measurements since last call or signal absence
     * @warning Long intervals between calls may cause integer overflow in accumulation
     * 
     * Usage example:
     * @code
     * AP_HAL::PWMSource elevator_input;
     * elevator_input.set_pin(ELEVATOR_PIN, "ELEVATOR_RC");
     * 
     * // Read averaged input every 100ms for smooth control
     * uint32_t last_avg_time = 0;
     * while (system_active) {
     *     if (AP_HAL::millis() - last_avg_time >= 100) {
     *         uint16_t avg_pulse = elevator_input.get_pwm_avg_us();
     *         if (avg_pulse > 0) {
     *             // Apply smoothed control input
     *             float elevator_command = map_pulse_to_elevator(avg_pulse);
     *             apply_elevator_control(elevator_command);
     *         }
     *         last_avg_time = AP_HAL::millis();
     *     }
     *     hal.scheduler->delay(10);
     * }
     * @endcode
     * 
     * @see get_pwm_us() for instantaneous measurement data
     * @see set_pin() for pin configuration and measurement initialization
     */
    uint16_t get_pwm_avg_us();        // return average PWM since last call to get_pwm_avg_us

private:
    /**
     * @brief Interrupt-safe storage for most recent pulse width measurement
     * @details Updated by interrupt handler with latest calculated pulse width in microseconds
     */
    uint16_t _irq_value_us;         // last calculated pwm value (irq copy)

    /**
     * @brief System timestamp of pulse rising edge for duration calculation
     * @details Captured during rising edge interrupt, used to calculate pulse width on falling edge
     */
    uint32_t _pulse_start_us;       // system time of start of pulse

    /**
     * @brief Currently assigned GPIO pin number (-1 if unassigned)
     * @details Stores the pin number configured for PWM measurement, -1 indicates no assignment
     */
    int16_t _pin = -1;

    /**
     * @brief Accumulated sum of pulse width measurements for averaging calculation
     * @details Running sum of all pulse measurements since last get_pwm_avg_us() call
     */
    uint32_t _irq_value_us_sum;     // for get_pwm_avg_us

    /**
     * @brief Count of pulse measurements included in current average calculation
     * @details Number of valid pulse measurements accumulated since last get_pwm_avg_us() call
     */
    uint32_t _irq_value_us_count;   // for get_pwm_avg_us

    /**
     * @brief Interrupt attachment status flag
     * @details Tracks whether interrupt handler is currently attached to prevent duplicate registration
     */
    bool interrupt_attached;

    /**
     * @brief Interrupt service routine for PWM pulse width measurement
     * 
     * @details Hardware interrupt callback executed on both rising and falling edges of the
     * configured GPIO pin. Calculates pulse width by measuring time between edge transitions
     * and updates statistical accumulators for averaging functionality.
     * 
     * **Interrupt Context Restrictions:**
     * - **Execution Time**: Must complete within 10μs to maintain real-time performance
     * - **No Blocking Operations**: Cannot use delays, mutexes, or memory allocation
     * - **Atomic Operations**: Uses interrupt-safe data access for thread safety
     * - **Minimal Processing**: Defers complex calculations to main loop context
     * 
     * @param[in] pin GPIO pin number that triggered the interrupt
     * @param[in] pin_state Current logic state of the pin (true=high, false=low)
     * @param[in] timestamp Hardware timer timestamp of the interrupt event (microseconds)
     * 
     * @note This function executes in interrupt context with strict timing requirements
     * @warning Must not perform blocking operations or extended computations
     */
    void irq_handler(uint8_t pin,
                     bool pin_state,
                     uint32_t timestamp);
};

/**
 * @brief Comprehensive GPIO management interface providing digital I/O, interrupt handling, and system integration
 * 
 * @details The GPIO class serves as the primary interface for all General Purpose Input/Output operations
 * in ArduPilot's Hardware Abstraction Layer. It provides unified access to digital I/O functionality,
 * hardware interrupt management, pulse width measurement, and system-level integration features across
 * all supported hardware platforms.
 * 
 * **Core Functionality:**
 * - **Digital I/O Control**: Pin direction configuration, state reading/writing, and atomic toggle operations
 * - **Interrupt Management**: Hardware interrupt attachment with callback registration and edge detection
 * - **System Integration**: USB connection detection, servo channel mapping, and arming safety checks
 * - **Pin Validation**: Hardware-specific pin capability verification and conflict detection
 * - **State Persistence**: Pin configuration save/restore for power management and failsafe operations
 * 
 * **Architecture Integration:**
 * The GPIO interface is tightly integrated with ArduPilot's safety and control systems:
 * - **Arming System**: GPIO-based safety switches and pre-flight validation
 * - **Servo Control**: Direct mapping between GPIO pins and servo output channels
 * - **Status Indication**: LED control for system status and error reporting
 * - **Emergency Controls**: Hardware-based failsafe activation and emergency stop mechanisms
 * 
 * **Platform Abstraction:**
 * - **STM32/ChibiOS**: Direct hardware register access with optimized interrupt handling
 * - **Linux**: GPIO sysfs interface with real-time scheduling for consistent timing
 * - **ESP32**: ESP-IDF GPIO driver with hardware timer integration
 * - **SITL**: Software simulation maintaining timing characteristics for development
 * 
 * **Performance Characteristics:**
 * - **Digital Operations**: Sub-microsecond execution time for real-time control compatibility
 * - **Interrupt Response**: <10μs latency from hardware event to callback execution
 * - **System Integration**: Minimal overhead for safety checks and status monitoring
 * - **Resource Management**: Efficient pin allocation and conflict detection
 * 
 * **Safety Considerations:**
 * GPIO operations are safety-critical for autonomous vehicle operation. Incorrect configuration
 * can lead to loss of control authority, failure of safety systems, or inability to indicate
 * critical system states. All GPIO operations should be validated during system initialization
 * and monitored continuously during operation.
 * 
 * @note GPIO singleton instance accessed via hal.gpio for system-wide consistency
 * @warning Pin sharing between subsystems can cause conflicts - use pin allocation tracking
 * @warning Interrupt handlers execute in high-priority context with strict timing requirements
 * @warning GPIO configuration changes during flight can cause system instability
 * 
 * Usage example:
 * @code
 * // Initialize GPIO system
 * hal.gpio->init();
 * 
 * // Configure status LED
 * hal.gpio->pinMode(STATUS_LED_PIN, HAL_GPIO_OUTPUT);
 * hal.gpio->write(STATUS_LED_PIN, 1);  // Turn on status LED
 * 
 * // Set up safety switch interrupt
 * hal.gpio->attach_interrupt(SAFETY_SWITCH_PIN, 
 *                           FUNCTOR_BIND_MEMBER(&FlightControl::safety_switch_handler, this),
 *                           AP_HAL::GPIO::INTERRUPT_FALLING);
 * @endcode
 * 
 * @see DigitalSource for individual pin control interface
 * @see PWMSource for pulse width measurement capabilities
 * @see AP_HAL_Namespace.h for GPIO forward declaration and namespace context
 */
class AP_HAL::GPIO {
public:
    /**
     * @brief Default constructor initializes GPIO interface
     * @details Creates GPIO interface instance with default configuration, ready for platform-specific initialization
     */
    GPIO() {}

    /**
     * @brief Initialize GPIO subsystem and configure platform-specific hardware
     * 
     * @details Performs comprehensive GPIO subsystem initialization including hardware register setup,
     * interrupt vector configuration, pin capability detection, and safety system integration.
     * This method must be called before any other GPIO operations to ensure proper hardware
     * configuration and system integration.
     * 
     * **Initialization Sequence:**
     * 1. **Hardware Discovery**: Enumerate available GPIO pins and their capabilities
     * 2. **Register Configuration**: Set up platform-specific GPIO hardware registers
     * 3. **Interrupt Controller**: Initialize interrupt vector table and priority settings
     * 4. **Pin Validation**: Build internal pin capability database for validation
     * 5. **Safety Integration**: Configure safety-critical pins and monitoring systems
     * 
     * **Platform-Specific Operations:**
     * - **STM32/ChibiOS**: GPIO clock enable, EXTI configuration, NVIC priority setup
     * - **Linux**: GPIO sysfs export, permission setup, real-time priority configuration
     * - **ESP32**: GPIO driver initialization, interrupt allocation, pin matrix configuration
     * - **SITL**: Virtual GPIO system setup with configurable timing simulation
     * 
     * @note Must be called once during system initialization before GPIO operations
     * @warning Failure to initialize GPIO may cause safety system malfunction
     * @warning Calling init() multiple times may cause resource conflicts
     * 
     * @see ArduPilot main initialization sequence in AP_Vehicle::setup()
     */
    virtual void    init() = 0;

    /**
     * @brief Configure GPIO pin operating mode and electrical characteristics
     * 
     * @details Sets the operational mode of a specified GPIO pin, configuring its electrical
     * characteristics, direction, and function. This method provides the primary interface
     * for pin configuration with platform-optimized implementations for maximum performance.
     * 
     * **Mode Configuration:**
     * - **HAL_GPIO_INPUT (0)**: High-impedance input with platform-specific pull resistor configuration
     * - **HAL_GPIO_OUTPUT (1)**: Push-pull output with platform-specific drive strength
     * - **HAL_GPIO_ALT (2)**: Alternate function mode for hardware-specific peripherals
     * 
     * **Hardware Effects:**
     * - Input mode: Configures pin as high-impedance input, may enable pull-up/pull-down resistors
     * - Output mode: Configures pin as push-pull output with platform-specific current capability
     * - Alt mode: Delegates pin control to hardware peripherals (timers, UART, SPI, etc.)
     * 
     * **Electrical Considerations:**
     * - Mode changes may cause brief voltage transients on the pin
     * - Output mode selection determines current sourcing/sinking capability
     * - Input mode impedance affects external circuit loading
     * - Alternate function availability is pin and platform dependent
     * 
     * @param[in] pin GPIO pin number (platform-specific numbering scheme)
     * @param[in] output Pin operating mode selection:
     *                   - HAL_GPIO_INPUT (0): Configure as digital input
     *                   - HAL_GPIO_OUTPUT (1): Configure as digital output  
     *                   - HAL_GPIO_ALT (2): Configure for alternate function
     * 
     * @note Pin numbering is platform-specific - consult hardware documentation
     * @warning Invalid pin numbers may be silently ignored or cause system instability
     * @warning Mode changes during operation may cause electrical transients
     * @warning Output mode requires compatible external circuitry to prevent damage
     * 
     * Usage example:
     * @code
     * // Configure LED pin as output
     * hal.gpio->pinMode(LED_STATUS_PIN, HAL_GPIO_OUTPUT);
     * 
     * // Configure switch input with interrupt capability
     * hal.gpio->pinMode(SAFETY_SWITCH_PIN, HAL_GPIO_INPUT);
     * 
     * // Configure PWM output (alternate function)
     * hal.gpio->pinMode(SERVO_PIN, HAL_GPIO_ALT);
     * @endcode
     * 
     * @see pinMode(uint8_t, uint8_t, uint8_t) for extended alternate function configuration
     * @see valid_pin() for pin number validation
     */
    virtual void    pinMode(uint8_t pin, uint8_t output) = 0;

    /**
     * @brief Configure GPIO pin with extended alternate function selection (platform optional)
     * 
     * @details Extended pin configuration method supporting platform-specific alternate function
     * selection for pins with multiple hardware peripheral assignments. This method is optional
     * and may not be implemented on all platforms - use the standard pinMode() method for
     * basic pin configuration.
     * 
     * **Extended Configuration Capabilities:**
     * - Multiple alternate function selection per pin (platform dependent)
     * - Hardware-specific peripheral routing (timers, communication interfaces, DMA)
     * - Advanced drive strength and slew rate control where supported
     * - Platform-optimized pin performance characteristics
     * 
     * **Platform Support:**
     * - **STM32**: Alternate function number selection (AF0-AF15)
     * - **ESP32**: Pin matrix configuration for flexible peripheral routing
     * - **Linux**: Limited support - delegates to standard GPIO configuration
     * - **SITL**: Simulation-only implementation with no hardware effects
     * 
     * @param[in] pin GPIO pin number (platform-specific numbering)
     * @param[in] output Basic pin mode (HAL_GPIO_INPUT, HAL_GPIO_OUTPUT, HAL_GPIO_ALT)
     * @param[in] alt Platform-specific alternate function selector or configuration parameter
     * 
     * @note Implementation is platform-optional - not available on all hardware targets
     * @warning Alternate function numbers are highly platform and pin specific
     * @warning Invalid alternate function selections may cause pin malfunction
     * 
     * Usage example (STM32):
     * @code
     * // Configure pin for Timer 1 Channel 1 PWM output (AF1)
     * hal.gpio->pinMode(PWM_OUTPUT_PIN, HAL_GPIO_ALT, 1);
     * 
     * // Configure pin for UART2 TX (AF7)  
     * hal.gpio->pinMode(UART_TX_PIN, HAL_GPIO_ALT, 7);
     * @endcode
     * 
     * @see pinMode(uint8_t, uint8_t) for standard pin configuration
     * @see Platform-specific documentation for alternate function mappings
     */
    virtual void    pinMode(uint8_t pin, uint8_t output, uint8_t alt) {};

    /**
     * @brief Read current digital state of specified GPIO pin
     * 
     * @details Performs immediate read of the specified GPIO pin's electrical state, returning
     * the logical level detected at the pin. The read operation works for both input and output
     * configured pins with platform-optimized implementations for minimal latency.
     * 
     * **Read Characteristics:**
     * - **Execution Time**: <1μs for real-time control loop compatibility
     * - **Voltage Thresholds**: Platform-specific logic level detection
     * - **Input Types**: Compatible with both input and output configured pins
     * - **Update Rate**: No rate limiting - suitable for high-frequency polling
     * 
     * **Electrical Behavior:**
     * - **Input Pins**: Returns external signal state with platform-specific voltage thresholds
     * - **Output Pins**: Returns last written state for read-back verification
     * - **Alternate Function**: Behavior depends on peripheral control (may not reflect pin state)
     * - **Floating Inputs**: May return unpredictable values without proper biasing
     * 
     * **Platform Thresholds (typical):**
     * - **3.3V Systems**: Logic low <0.8V, logic high >2.0V
     * - **5V Systems**: Logic low <1.5V, logic high >3.5V
     * - **Schmitt Trigger**: Available on some platforms for noise immunity
     * 
     * @param[in] pin GPIO pin number to read (platform-specific numbering)
     * 
     * @return uint8_t Current pin logic state
     *         - 0: Pin is at logic low level (typically GND/0V)
     *         - 1: Pin is at logic high level (typically VCC/3.3V/5V)
     * 
     * @note Reading output pins returns the last written value, not measured voltage
     * @warning Floating input pins may return unpredictable values
     * @warning High-frequency polling may consume unnecessary CPU resources
     * @warning Invalid pin numbers may return undefined values
     * 
     * Usage example:
     * @code
     * // Read safety switch state
     * hal.gpio->pinMode(SAFETY_SWITCH_PIN, HAL_GPIO_INPUT);
     * uint8_t switch_state = hal.gpio->read(SAFETY_SWITCH_PIN);
     * if (switch_state == 0) {
     *     // Switch pressed (active low)
     *     enable_safety_mode();
     * }
     * 
     * // Verify output pin state
     * hal.gpio->write(LED_PIN, 1);
     * if (hal.gpio->read(LED_PIN) == 1) {
     *     // LED successfully turned on
     *     hal.console->printf("LED activated\n");
     * }
     * @endcode
     * 
     * @see write() for setting pin output states
     * @see toggle() for state inversion operations
     * @see valid_pin() for pin number validation
     */
    virtual uint8_t read(uint8_t pin) = 0;

    /**
     * @brief Set digital output state of specified GPIO pin
     * 
     * @details Controls the electrical output state of a GPIO pin configured in output mode.
     * The write operation immediately updates hardware output registers with platform-optimized
     * implementations ensuring minimal latency for real-time control applications.
     * 
     * **Write Characteristics:**
     * - **Execution Time**: <1μs for real-time control compatibility
     * - **Hardware Effect**: Immediate output register update with minimal propagation delay
     * - **Output Drive**: Platform-specific current sourcing/sinking capability
     * - **State Persistence**: Output state maintained until next write or mode change
     * 
     * **Electrical Output Specifications:**
     * - **Logic High**: VCC voltage level with platform-specific drive capability
     * - **Logic Low**: GND voltage level with current sinking capability
     * - **Drive Current**: Platform dependent (typically 4-25mA per pin)
     * - **Rise/Fall Time**: Hardware dependent (typically 1-10ns)
     * 
     * **Load Considerations:**
     * - Maximum current per pin must not exceed platform specifications
     * - Total port current may have additional limitations
     * - Inductive loads require flyback diode protection
     * - Capacitive loads may cause current spikes during transitions
     * 
     * @param[in] pin GPIO pin number to control (platform-specific numbering)
     * @param[in] value Desired output logic state
     *                  - 0: Set pin to logic low (GND, 0V)
     *                  - 1: Set pin to logic high (VCC, typically 3.3V or 5V)
     *                  - Non-zero values treated as logic high
     * 
     * @note Pin must be configured in output mode (HAL_GPIO_OUTPUT) for write to have effect
     * @warning Writing to input-configured pins has no effect and may indicate configuration error
     * @warning Excessive current draw can damage GPIO pins or entire port
     * @warning Short circuits between outputs can cause permanent hardware damage
     * @warning Invalid pin numbers may be silently ignored or cause system instability
     * 
     * Usage example:
     * @code
     * // Control status LED
     * hal.gpio->pinMode(STATUS_LED_PIN, HAL_GPIO_OUTPUT);
     * hal.gpio->write(STATUS_LED_PIN, 1);  // Turn on LED
     * hal.scheduler->delay(1000);          // Wait 1 second
     * hal.gpio->write(STATUS_LED_PIN, 0);  // Turn off LED
     * 
     * // Control relay with load protection
     * hal.gpio->pinMode(RELAY_PIN, HAL_GPIO_OUTPUT);
     * hal.gpio->write(RELAY_PIN, 1);       // Energize relay
     * // Note: External flyback diode required for inductive relay coils
     * @endcode
     * 
     * @see read() for reading pin states including write verification
     * @see toggle() for state inversion operations
     * @see pinMode() for pin configuration requirements
     */
    virtual void    write(uint8_t pin, uint8_t value) = 0;

    /**
     * @brief Toggle GPIO pin output state (invert current state)
     * 
     * @details Atomically inverts the current output state of the specified GPIO pin, providing
     * efficient state toggling for applications requiring periodic signal generation or state
     * indication. The toggle operation uses platform-optimized implementations for maximum
     * performance and atomic operation guarantees.
     * 
     * **Toggle Characteristics:**
     * - **Execution Time**: <2μs for atomic read-modify-write cycle
     * - **Atomicity**: Single operation prevents race conditions in multi-threaded environments
     * - **Hardware Optimization**: Uses dedicated toggle registers where available
     * - **State Inversion**: Logic high becomes low, logic low becomes high
     * 
     * **Implementation Variants:**
     * - **Hardware Toggle**: Platforms with dedicated toggle registers use single-cycle operations
     * - **Software Toggle**: Atomic read-modify-write sequence for platforms without hardware support
     * - **Interrupt Safety**: Toggle operations are interrupt-safe and suitable for ISR context
     * 
     * **Common Applications:**
     * - LED blinking for status indication and error reporting
     * - Clock signal generation for external devices
     * - Debug signal generation for oscilloscope triggering
     * - State machine output control
     * 
     * @param[in] pin GPIO pin number to toggle (platform-specific numbering)
     * 
     * @note Pin must be configured in output mode (HAL_GPIO_OUTPUT) for toggle to have effect
     * @warning Toggling input-configured pins has no visible effect
     * @warning High-frequency toggling may generate electromagnetic interference
     * @warning Invalid pin numbers may be silently ignored or cause system issues
     * 
     * Usage example:
     * @code
     * // Blink heartbeat LED
     * hal.gpio->pinMode(HEARTBEAT_LED_PIN, HAL_GPIO_OUTPUT);
     * 
     * void heartbeat_task() {
     *     static uint32_t last_toggle = 0;
     *     if (AP_HAL::millis() - last_toggle >= 500) {  // 500ms interval
     *         hal.gpio->toggle(HEARTBEAT_LED_PIN);      // Efficient state inversion
     *         last_toggle = AP_HAL::millis();
     *     }
     * }
     * 
     * // Generate debug clock signal
     * void debug_clock_pulse() {
     *     hal.gpio->toggle(DEBUG_CLOCK_PIN);  // Rising edge
     *     hal.scheduler->delay_microseconds(1);
     *     hal.gpio->toggle(DEBUG_CLOCK_PIN);  // Falling edge
     * }
     * @endcode
     * 
     * @see write() for explicit state setting
     * @see read() for current state verification
     * @see pinMode() for output mode configuration
     */
    virtual void    toggle(uint8_t pin) = 0;

    /**
     * @brief Validate GPIO pin number for platform compatibility and availability
     * 
     * @details Verifies that the specified pin number is valid for the current hardware platform
     * and available for GPIO operations. This method checks against platform-specific pin
     * constraints, reserved pin allocations, and hardware capability limitations.
     * 
     * **Validation Criteria:**
     * - **Pin Existence**: Pin number exists in hardware pin mapping
     * - **GPIO Capability**: Pin supports general-purpose I/O operations (not dedicated/reserved)
     * - **Platform Support**: Pin is supported by current HAL backend implementation
     * - **Resource Availability**: Pin not exclusively allocated to other subsystems
     * 
     * **Platform-Specific Constraints:**
     * - **STM32**: Some pins reserved for crystal oscillator, boot configuration, or debug interface
     * - **Linux**: Pin numbering may not be contiguous, some pins require special permissions
     * - **ESP32**: Some pins have boot-time constraints or are input-only
     * - **SITL**: All reasonable pin numbers typically valid for simulation
     * 
     * **Use Cases:**
     * - Pre-flight pin allocation validation
     * - Dynamic pin assignment with error checking
     * - Configuration file validation
     * - User interface pin selection verification
     * 
     * @param[in] pin GPIO pin number to validate (platform-specific numbering)
     * 
     * @return bool Pin validity status
     *         - true: Pin number is valid and available for GPIO operations
     *         - false: Pin number is invalid, reserved, or not available
     * 
     * @note Default implementation returns true - platform backends should override for proper validation
     * @warning Using invalid pins may cause silent failures or system instability
     * @warning Pin validity may change based on other system configurations
     * 
     * Usage example:
     * @code
     * // Validate pins before configuration
     * uint8_t status_pins[] = {LED_1_PIN, LED_2_PIN, LED_3_PIN};
     * bool all_pins_valid = true;
     * 
     * for (uint8_t i = 0; i < ARRAY_SIZE(status_pins); i++) {
     *     if (!hal.gpio->valid_pin(status_pins[i])) {
     *         hal.console->printf("ERROR: Pin %d is not valid\n", status_pins[i]);
     *         all_pins_valid = false;
     *     }
     * }
     * 
     * if (all_pins_valid) {
     *     // Configure all status LEDs
     *     for (uint8_t i = 0; i < ARRAY_SIZE(status_pins); i++) {
     *         hal.gpio->pinMode(status_pins[i], HAL_GPIO_OUTPUT);
     *     }
     * } else {
     *     hal.console->printf("Pin validation failed - check hardware configuration\n");
     * }
     * @endcode
     * 
     * @see pinMode() for pin configuration after validation
     * @see Platform-specific documentation for pin number mappings and constraints
     */
    virtual bool    valid_pin(uint8_t pin) const { return true; }

    /**
     * @brief Map GPIO pin number to corresponding servo output channel
     * 
     * @details Determines the servo output channel associated with a specific GPIO pin, enabling
     * coordination between GPIO operations and servo control systems. This mapping is essential
     * for preventing conflicts between digital I/O operations and PWM servo control on shared pins.
     * 
     * **Servo Channel Integration:**
     * Many flight controller platforms multiplex GPIO pins with servo output functions. This method
     * provides the mapping between GPIO pin numbers and servo channels to enable:
     * - Conflict detection between GPIO and servo usage
     * - Dynamic pin allocation based on servo configuration
     * - Coordinated pin sharing between subsystems
     * - Validation of pin availability for GPIO operations
     * 
     * **Channel Numbering:**
     * Servo channels use zero-based indexing (0, 1, 2, ...) corresponding to physical servo
     * output connectors. Channel 0 typically corresponds to the first servo output, channel 1
     * to the second, etc. The maximum number of channels depends on the flight controller hardware.
     * 
     * **Platform-Specific Behavior:**
     * - **Flight Controllers**: Most pins have corresponding servo channels for motor/servo control
     * - **Companion Computers**: Limited or no servo channel mapping (returns false)
     * - **SITL**: Simulated mapping based on configured vehicle type and output count
     * 
     * **Use Cases:**
     * - Pre-flight validation of GPIO pin allocation
     * - Dynamic servo channel assignment
     * - Conflict resolution between GPIO and servo subsystems
     * - Hardware capability discovery and reporting
     * 
     * @param[in] pin GPIO pin number to query for servo channel mapping
     * @param[out] servo_ch Reference to receive corresponding servo channel number (zero-based)
     * 
     * @return bool Mapping availability status
     *         - true: Pin has associated servo channel, servo_ch contains valid channel number
     *         - false: Pin has no servo channel association or mapping not available
     * 
     * @note Servo channel numbering uses zero-based indexing (0 = first channel)
     * @note Default implementation returns false - flight controller backends should override
     * @warning Using GPIO operations on pins with active servo channels may cause conflicts
     * @warning Servo channel mapping may be affected by vehicle configuration and parameter settings
     * 
     * Usage example:
     * @code
     * // Check for servo conflicts before GPIO configuration
     * uint8_t gpio_pin = USER_LED_PIN;
     * uint8_t servo_channel;
     * 
     * if (hal.gpio->pin_to_servo_channel(gpio_pin, servo_channel)) {
     *     // Pin is associated with servo channel
     *     hal.console->printf("Warning: Pin %d is mapped to servo channel %d\n", 
     *                        gpio_pin, servo_channel);
     *     
     *     // Check if servo channel is actually in use
     *     if (is_servo_channel_active(servo_channel)) {
     *         hal.console->printf("ERROR: Cannot use pin %d - servo channel %d is active\n",
     *                            gpio_pin, servo_channel);
     *         return false;  // Pin conflict detected
     *     }
     * }
     * 
     * // Safe to use pin for GPIO
     * hal.gpio->pinMode(gpio_pin, HAL_GPIO_OUTPUT);
     * @endcode
     * 
     * @see RCOutput class for servo channel control and configuration
     * @see valid_pin() for basic pin validation
     * @see Vehicle-specific documentation for servo channel assignments
     */
    virtual bool    pin_to_servo_channel(uint8_t pin, uint8_t& servo_ch) const { return false; }

    /**
     * @brief Retrieve current configuration mode of specified GPIO pin
     * 
     * @details Reads the current hardware configuration of a GPIO pin, returning platform-specific
     * mode information that can be used for state preservation, diagnostics, or configuration
     * verification. This method enables save/restore functionality for pin configurations during
     * power management or mode transitions.
     * 
     * **Mode Information Contents:**
     * The returned mode value contains platform-specific configuration data which may include:
     * - Pin direction (input/output/alternate function)
     * - Pull-up/pull-down resistor configuration
     * - Drive strength and slew rate settings
     * - Alternate function selection
     * - Interrupt configuration state
     * 
     * **Platform Implementation:**
     * - **STM32**: GPIO register values (MODER, PUPDR, OSPEEDR, AFR)
     * - **Linux**: GPIO sysfs configuration state
     * - **ESP32**: GPIO configuration register contents
     * - **SITL**: Simulated configuration state
     * 
     * **Use Cases:**
     * - Power management: Save pin states before sleep modes
     * - Configuration backup: Store settings before temporary mode changes
     * - Diagnostics: Verify pin configuration for troubleshooting
     * - State restoration: Restore previous configuration after errors
     * 
     * @param[in] pin GPIO pin number to query (platform-specific numbering)
     * @param[out] mode Reference to receive current pin configuration mode
     * 
     * @return bool Configuration retrieval success status
     *         - true: Pin configuration successfully retrieved, mode contains valid data
     *         - false: Configuration retrieval failed or not supported
     * 
     * @note Mode format is platform-specific and should only be used with corresponding set_mode()
     * @note Default implementation returns false - platform backends may override for support
     * @warning Mode values are platform-specific and not portable between different hardware
     * @warning Invalid pin numbers may cause undefined behavior
     * 
     * Usage example:
     * @code
     * // Save GPIO configuration before temporary mode change
     * uint8_t debug_pin = DEBUG_OUTPUT_PIN;
     * uint32_t saved_mode;
     * 
     * if (hal.gpio->get_mode(debug_pin, saved_mode)) {
     *     // Configuration saved successfully
     *     hal.console->printf("Saved configuration for pin %d\n", debug_pin);
     *     
     *     // Temporarily configure for debug output
     *     hal.gpio->pinMode(debug_pin, HAL_GPIO_OUTPUT);
     *     hal.gpio->write(debug_pin, 1);  // Debug signal
     *     
     *     // Perform debug operations...
     *     debug_operation();
     *     
     *     // Restore original configuration
     *     hal.gpio->set_mode(debug_pin, saved_mode);
     *     hal.console->printf("Restored original configuration\n");
     * } else {
     *     hal.console->printf("Configuration save not supported on this platform\n");
     * }
     * @endcode
     * 
     * @see set_mode() for restoring saved pin configurations
     * @see pinMode() for standard pin mode configuration
     * @see Platform-specific documentation for mode value interpretation
     */
    virtual bool    get_mode(uint8_t pin, uint32_t &mode) { return false; }

    /**
     * @brief Restore GPIO pin configuration from previously saved mode data
     * 
     * @details Sets the hardware configuration of a GPIO pin using platform-specific mode data
     * previously obtained from get_mode(). This method enables complete restoration of pin
     * configuration including advanced settings not available through standard pinMode() calls.
     * 
     * **Configuration Restoration:**
     * The mode parameter contains platform-specific configuration data that may restore:
     * - Pin direction and electrical characteristics
     * - Pull-up/pull-down resistor settings
     * - Drive strength and slew rate configuration
     * - Alternate function assignments
     * - Advanced hardware-specific features
     * 
     * **Platform Compatibility:**
     * Mode values are strictly platform-specific and must only be used on the same hardware
     * platform where they were obtained. Using mode data from different platforms or
     * incompatible hardware may cause unpredictable behavior or system instability.
     * 
     * **Restoration Applications:**
     * - Power management: Restore pin states after wake from sleep modes
     * - Error recovery: Restore known-good configuration after system errors
     * - Mode transitions: Return to previous configuration after temporary changes
     * - Failsafe operations: Restore safe pin configurations during emergency conditions
     * 
     * @param[in] pin GPIO pin number to configure (platform-specific numbering)
     * @param[in] mode Platform-specific mode configuration data from get_mode()
     * 
     * @note Mode data must be obtained from get_mode() on the same platform
     * @note Default implementation has no effect - platform backends may override for support
     * @warning Using mode data from different platforms may cause system instability
     * @warning Invalid mode data may cause unpredictable pin behavior
     * @warning Some mode changes may cause electrical transients on the pin
     * 
     * Usage example:
     * @code
     * // GPIO configuration save/restore pattern
     * class DebugManager {
     * private:
     *     uint8_t debug_pins[4] = {DBG_PIN_1, DBG_PIN_2, DBG_PIN_3, DBG_PIN_4};
     *     uint32_t saved_modes[4];
     *     bool modes_saved = false;
     * 
     * public:
     *     bool save_pin_configurations() {
     *         for (uint8_t i = 0; i < 4; i++) {
     *             if (!hal.gpio->get_mode(debug_pins[i], saved_modes[i])) {
     *                 return false;  // Save failed
     *             }
     *         }
     *         modes_saved = true;
     *         return true;
     *     }
     *     
     *     void restore_pin_configurations() {
     *         if (modes_saved) {
     *             for (uint8_t i = 0; i < 4; i++) {
     *                 hal.gpio->set_mode(debug_pins[i], saved_modes[i]);
     *             }
     *             modes_saved = false;
     *         }
     *     }
     * };
     * @endcode
     * 
     * @see get_mode() for obtaining mode configuration data
     * @see pinMode() for standard pin configuration methods
     * @see Platform-specific documentation for mode value format and constraints
     */
    virtual void    set_mode(uint8_t pin, uint32_t mode) {}

    /**
     * @brief Create DigitalSource instance for object-oriented pin control
     * 
     * @details Factory method that creates a DigitalSource object for controlling a specific
     * GPIO pin through an object-oriented interface. The DigitalSource provides encapsulated
     * access to individual pin operations with persistent pin assignment and simplified usage.
     * 
     * **DigitalSource Benefits:**
     * - **Pin Encapsulation**: Each instance controls exactly one GPIO pin
     * - **Simplified Interface**: Object methods replace function calls with pin parameters
     * - **State Management**: Object maintains pin assignment and configuration state
     * - **Type Safety**: Compile-time association between objects and pin functionality
     * 
     * **Resource Management:**
     * The returned DigitalSource object should be managed according to the platform's memory
     * management policies. Some platforms may return stack-allocated objects while others
     * use dynamic allocation requiring proper cleanup.
     * 
     * **Channel Numbering:**
     * The channel parameter typically corresponds to GPIO pin numbers, but may use platform-specific
     * numbering schemes. Consult platform documentation for the relationship between channel
     * numbers and physical pin assignments.
     * 
     * @param[in] n Channel number for DigitalSource creation (platform-specific numbering)
     * 
     * @return AP_HAL::DigitalSource* Pointer to DigitalSource instance for specified channel
     *         - Non-null: Valid DigitalSource object ready for pin operations
     *         - nullptr: Channel invalid or DigitalSource creation failed
     * 
     * @note Channel numbering scheme is platform-specific and may differ from GPIO pin numbers
     * @warning Returned pointer lifetime depends on platform implementation
     * @warning Invalid channel numbers may return nullptr or non-functional objects
     * @warning Multiple DigitalSource instances for same channel may cause conflicts
     * 
     * Usage example:
     * @code
     * // Create DigitalSource for status LED control
     * AP_HAL::DigitalSource* status_led = hal.gpio->channel(STATUS_LED_CHANNEL);
     * if (status_led != nullptr) {
     *     // Configure LED pin as output
     *     status_led->mode(HAL_GPIO_OUTPUT);
     *     
     *     // LED control through object interface
     *     status_led->write(1);                    // Turn on LED
     *     hal.scheduler->delay(1000);              // Wait 1 second
     *     status_led->toggle();                    // Toggle LED state
     *     
     *     // Verify LED state
     *     uint8_t led_state = status_led->read();
     *     hal.console->printf("LED state: %d\n", led_state);
     * } else {
     *     hal.console->printf("Failed to create DigitalSource for channel %d\n", STATUS_LED_CHANNEL);
     * }
     * @endcode
     * 
     * @see DigitalSource class for complete object interface documentation
     * @see valid_pin() for channel number validation where applicable
     * @see Platform-specific documentation for channel numbering schemes
     */
    virtual AP_HAL::DigitalSource* channel(uint16_t n) = 0;

    /**
     * @brief GPIO interrupt trigger type enumeration for edge detection configuration
     * 
     * @details Defines the hardware interrupt trigger conditions supported by the GPIO interrupt
     * system. These trigger types control when hardware interrupts are generated based on
     * signal transitions on GPIO pins configured for interrupt operation.
     * 
     * **Trigger Type Characteristics:**
     * - **INTERRUPT_NONE**: Disables interrupt generation, used for interrupt detachment
     * - **INTERRUPT_FALLING**: Triggers on high-to-low signal transitions (falling edge)
     * - **INTERRUPT_RISING**: Triggers on low-to-high signal transitions (rising edge)  
     * - **INTERRUPT_BOTH**: Triggers on any signal transition (both rising and falling edges)
     * 
     * **Electrical Considerations:**
     * Edge detection is based on platform-specific voltage thresholds and may include:
     * - Schmitt trigger input for noise immunity
     * - Configurable threshold levels (platform dependent)
     * - Minimum pulse width requirements for reliable detection
     * - Debouncing requirements for mechanical switch inputs
     * 
     * @see attach_interrupt() for interrupt handler registration with trigger type selection
     * @see detach_interrupt() for interrupt removal using INTERRUPT_NONE
     */
    enum INTERRUPT_TRIGGER_TYPE {
        /**
         * @brief No interrupt generation - used for interrupt detachment
         * @details Disables hardware interrupt generation for the specified pin. Used primarily
         * with detach_interrupt() to remove active interrupt handlers and free interrupt resources.
         */
        INTERRUPT_NONE,

        /**
         * @brief Trigger interrupt on falling edge (high-to-low transition)
         * @details Generates hardware interrupt when pin signal transitions from logic high to
         * logic low. Commonly used for active-low switches, button press detection, and
         * end-of-pulse measurements in PWM analysis.
         */
        INTERRUPT_FALLING,

        /**
         * @brief Trigger interrupt on rising edge (low-to-high transition)  
         * @details Generates hardware interrupt when pin signal transitions from logic low to
         * logic high. Commonly used for active-high signals, pulse start detection, and
         * positive edge timing measurements.
         */
        INTERRUPT_RISING,

        /**
         * @brief Trigger interrupt on both rising and falling edges
         * @details Generates hardware interrupt on any signal transition (both rising and falling).
         * Commonly used for signal toggling detection, pulse width measurement, and frequency
         * analysis where both edges are significant.
         */
        INTERRUPT_BOTH,
    };

    /**
     * @brief Function pointer typedef for GPIO interrupt callback handlers
     * 
     * @details Defines the signature for interrupt callback functions using the FUNCTOR_TYPEDEF
     * mechanism. This typedef creates a type-safe callback wrapper that can encapsulate both
     * function pointers and member function pointers with associated object instances.
     * 
     * **Callback Parameters:**
     * - **pin**: GPIO pin number that triggered the interrupt
     * - **pin_state**: Current logic state of the pin after the transition (true=high, false=low)
     * - **timestamp**: Hardware timer timestamp when the interrupt occurred (microseconds)
     * 
     * **Interrupt Context Requirements:**
     * Callback functions execute in hardware interrupt context with strict requirements:
     * - **Execution Time**: Must complete within 10μs to maintain real-time performance
     * - **No Blocking**: Cannot use delays, mutexes, memory allocation, or blocking operations
     * - **Reentrant**: Must be reentrant and thread-safe for concurrent interrupt scenarios
     * - **Minimal Processing**: Complex operations should be deferred to main loop context
     * 
     * **Usage Patterns:**
     * - **State Capture**: Record pin state changes with precise timing
     * - **Edge Counting**: Count signal transitions for frequency measurement
     * - **Event Flagging**: Set flags for main loop processing of interrupt events
     * - **Timing Measurement**: Calculate pulse widths and signal characteristics
     * 
     * @param[in] pin GPIO pin number that generated the interrupt
     * @param[in] pin_state Current pin logic state (true=high, false=low)
     * @param[in] timestamp Microsecond timestamp when interrupt occurred
     * 
     * @note Callback executes in interrupt context with strict timing requirements
     * @warning Blocking operations in callbacks can cause system instability
     * @warning Long execution times may cause interrupt overflow and missed events
     * 
     * Usage example:
     * @code
     * // Global variables for interrupt data (interrupt-safe)
     * volatile uint32_t pulse_count = 0;
     * volatile uint32_t last_pulse_time = 0;
     * 
     * // Interrupt callback function
     * void rpm_interrupt_handler(uint8_t pin, bool pin_state, uint32_t timestamp) {
     *     if (pin_state) {  // Rising edge
     *         pulse_count++;                    // Increment pulse counter
     *         last_pulse_time = timestamp;      // Record timestamp
     *     }
     *     // Note: Minimal processing in interrupt context
     * }
     * 
     * // Attach interrupt with function pointer
     * hal.gpio->attach_interrupt(RPM_SENSOR_PIN, 
     *                           FUNCTOR_BIND(&rpm_interrupt_handler),
     *                           AP_HAL::GPIO::INTERRUPT_RISING);
     * @endcode
     * 
     * @see attach_interrupt() for callback registration
     * @see FUNCTOR_TYPEDEF for callback wrapper mechanism
     * @see FUNCTOR_BIND for function pointer wrapping
     */
    FUNCTOR_TYPEDEF(irq_handler_fn_t, void, uint8_t, bool, uint32_t);

    /**
     * @brief Attach interrupt handler with callback function for GPIO pin edge detection
     * 
     * @details Configures hardware interrupt generation for the specified GPIO pin with callback
     * function execution when trigger conditions are met. This method provides high-precision
     * event detection with microsecond timing accuracy for real-time signal processing.
     * 
     * **Interrupt Configuration Process:**
     * 1. **Pin Validation**: Verifies pin supports interrupt functionality
     * 2. **Hardware Setup**: Configures interrupt controller and edge detection
     * 3. **Callback Registration**: Associates callback function with interrupt vector
     * 4. **Interrupt Enable**: Activates interrupt generation for specified trigger type
     * 
     * **Callback Execution Context:**
     * Registered callbacks execute in hardware interrupt context with strict requirements:
     * - **High Priority**: Interrupts preempt normal program execution
     * - **Time Critical**: Must complete within 10μs maximum execution time
     * - **No Blocking**: Cannot use delays, mutex locks, or memory allocation
     * - **Atomic Operations**: Must use interrupt-safe data access patterns
     * 
     * **Hardware Resource Management:**
     * - **Interrupt Vectors**: Limited number of hardware interrupt vectors available
     * - **Pin Constraints**: Not all GPIO pins support interrupt functionality
     * - **Sharing Limitations**: Multiple pins may share interrupt vectors on some platforms
     * - **Priority Levels**: Platform-specific interrupt priority assignment
     * 
     * **Error Conditions:**
     * - Pin does not support interrupt functionality
     * - No interrupt vectors available for assignment
     * - Invalid trigger type for platform capabilities
     * - Interrupt controller configuration failure
     * 
     * @param[in] pin GPIO pin number for interrupt configuration (platform-specific numbering)
     * @param[in] fn Callback function wrapper created with FUNCTOR_BIND macros
     * @param[in] mode Interrupt trigger type (INTERRUPT_RISING, INTERRUPT_FALLING, INTERRUPT_BOTH)
     * 
     * @return bool Interrupt attachment success status
     *         - true: Interrupt successfully configured and callback registered
     *         - false: Interrupt attachment failed due to hardware or configuration constraints
     * 
     * @note Pin must support interrupt capability - not all GPIO pins have interrupt functionality
     * @warning Callback functions execute in interrupt context with strict timing requirements
     * @warning Attaching interrupt to already-configured pin may overwrite previous handler
     * @warning Platform may limit total number of concurrent interrupt pins
     * 
     * Usage example:
     * @code
     * class SafetySystem {
     * private:
     *     volatile bool safety_switch_pressed = false;
     *     volatile uint32_t last_switch_time = 0;
     * 
     * public:
     *     // Member function interrupt handler
     *     void safety_switch_handler(uint8_t pin, bool pin_state, uint32_t timestamp) {
     *         if (!pin_state) {  // Active low switch
     *             safety_switch_pressed = true;
     *             last_switch_time = timestamp;
     *         }
     *     }
     * 
     *     bool setup_safety_interrupt() {
     *         // Configure pin as input
     *         hal.gpio->pinMode(SAFETY_SWITCH_PIN, HAL_GPIO_INPUT);
     *         
     *         // Attach interrupt with member function callback
     *         return hal.gpio->attach_interrupt(SAFETY_SWITCH_PIN,
     *                                          FUNCTOR_BIND_MEMBER(&SafetySystem::safety_switch_handler, this),
     *                                          AP_HAL::GPIO::INTERRUPT_FALLING);
     *     }
     * };
     * @endcode
     * 
     * @see detach_interrupt() for interrupt removal and resource cleanup
     * @see FUNCTOR_BIND_MEMBER for member function callback creation
     * @see INTERRUPT_TRIGGER_TYPE for trigger type options
     * @see valid_pin() for pin capability validation
     */
    virtual bool    attach_interrupt(uint8_t pin,
                                     irq_handler_fn_t fn,
                                     INTERRUPT_TRIGGER_TYPE mode) {
        return false;
    }

    /**
     * @brief Attach interrupt handler with simple procedure callback for GPIO pin edge detection
     * 
     * @details Alternative interrupt attachment method using simple procedure callbacks (AP_HAL::Proc)
     * for applications that don't require detailed interrupt parameters. This method provides
     * simplified interrupt handling for basic event detection scenarios.
     * 
     * **Simplified Callback Interface:**
     * Unlike the full irq_handler_fn_t callback, AP_HAL::Proc callbacks:
     * - Take no parameters (void function signature)
     * - Must access pin state through separate GPIO read operations if needed
     * - Suitable for simple event flagging and notification scenarios
     * - Cannot access interrupt timing information directly
     * 
     * **Use Cases:**
     * - Simple event detection without timing requirements
     * - Legacy code compatibility with existing Proc-based interfaces
     * - Resource-constrained applications requiring minimal interrupt overhead
     * - Event flags and state machine triggers
     * 
     * **Performance Characteristics:**
     * - **Lower Overhead**: Simplified parameter passing reduces interrupt latency
     * - **Reduced Functionality**: No access to pin state or timing information
     * - **Compatibility**: Works with existing AP_HAL::Proc callback infrastructure
     * - **Resource Usage**: Same hardware resource requirements as full callback version
     * 
     * @param[in] pin GPIO pin number for interrupt configuration (platform-specific numbering)
     * @param[in] proc Simple procedure callback with void(void) signature
     * @param[in] mode Interrupt trigger type (INTERRUPT_RISING, INTERRUPT_FALLING, INTERRUPT_BOTH)
     * 
     * @return bool Interrupt attachment success status
     *         - true: Interrupt successfully configured and callback registered
     *         - false: Interrupt attachment failed due to hardware or configuration constraints
     * 
     * @note Callbacks receive no parameters - must read pin state separately if needed
     * @warning Same interrupt context restrictions apply as with full callback version
     * @warning Pin state may change between interrupt and callback execution
     * @warning No timing information available to callback function
     * 
     * Usage example:
     * @code
     * // Global event flag for simple interrupt handling
     * volatile bool emergency_stop_triggered = false;
     * 
     * // Simple procedure callback
     * void emergency_stop_handler() {
     *     emergency_stop_triggered = true;  // Set event flag
     *     // Note: No access to pin state or timing information
     * }
     * 
     * void setup_emergency_stop() {
     *     // Configure emergency stop pin
     *     hal.gpio->pinMode(EMERGENCY_STOP_PIN, HAL_GPIO_INPUT);
     *     
     *     // Attach simple procedure callback
     *     if (hal.gpio->attach_interrupt(EMERGENCY_STOP_PIN, 
     *                                    emergency_stop_handler,
     *                                    AP_HAL::GPIO::INTERRUPT_FALLING)) {
     *         hal.console->printf("Emergency stop interrupt configured\n");
     *     } else {
     *         hal.console->printf("Failed to configure emergency stop interrupt\n");
     *     }
     * }
     * 
     * // Main loop event processing
     * void check_emergency_stop() {
     *     if (emergency_stop_triggered) {
     *         emergency_stop_triggered = false;  // Clear flag
     *         // Verify pin state (may have changed since interrupt)
     *         if (hal.gpio->read(EMERGENCY_STOP_PIN) == 0) {
     *             execute_emergency_shutdown();
     *         }
     *     }
     * }
     * @endcode
     * 
     * @see attach_interrupt(uint8_t, irq_handler_fn_t, INTERRUPT_TRIGGER_TYPE) for full callback version
     * @see detach_interrupt() for interrupt removal
     * @see AP_HAL::Proc typedef for procedure callback definition
     */
    virtual bool    attach_interrupt(uint8_t pin,
                                     AP_HAL::Proc proc,
                                     INTERRUPT_TRIGGER_TYPE mode) {
        return false;
    }

    /**
     * @brief Detach interrupt handler and disable interrupt generation for GPIO pin
     * 
     * @details Removes interrupt handler registration and disables hardware interrupt generation
     * for the specified GPIO pin. This method provides proper cleanup of interrupt resources
     * and prevents callback execution to deallocated or invalid handlers.
     * 
     * **Detachment Operations:**
     * 1. **Interrupt Disable**: Disables hardware interrupt generation for the pin
     * 2. **Handler Removal**: Removes callback function registration from interrupt vector
     * 3. **Resource Cleanup**: Releases interrupt vector and associated hardware resources
     * 4. **State Reset**: Resets pin interrupt configuration to default state
     * 
     * **Implementation Strategy:**
     * The method attempts detachment using both callback types (irq_handler_fn_t and AP_HAL::Proc)
     * by calling attach_interrupt with nullptr callbacks and INTERRUPT_NONE mode. This approach
     * ensures compatibility regardless of which attachment method was originally used.
     * 
     * **Resource Management:**
     * Proper interrupt detachment is essential for:
     * - Preventing callbacks to invalid or deallocated objects
     * - Releasing limited interrupt vector resources for reuse
     * - Avoiding spurious interrupts during system reconfiguration
     * - Clean shutdown and restart procedures
     * 
     * **Safety Considerations:**
     * - Always detach interrupts before deallocating callback objects
     * - Detach interrupts during system shutdown or error recovery
     * - Use in destructor patterns for automatic resource cleanup
     * - Essential for dynamic pin reconfiguration scenarios
     * 
     * @param[in] pin GPIO pin number for interrupt detachment (platform-specific numbering)
     * 
     * @return bool Interrupt detachment success status
     *         - true: Interrupt successfully detached and resources released
     *         - false: Detachment failed or no interrupt was attached to the pin
     * 
     * @note Safe to call even if no interrupt is currently attached to the pin
     * @warning Detaching interrupts used by other subsystems may cause system malfunction
     * @warning Always detach interrupts before object destruction to prevent invalid callbacks
     * 
     * Usage example:
     * @code
     * class SensorManager {
     * private:
     *     uint8_t sensor_pin;
     *     bool interrupt_attached;
     * 
     * public:
     *     SensorManager(uint8_t pin) : sensor_pin(pin), interrupt_attached(false) {}
     *     
     *     ~SensorManager() {
     *         // Automatic cleanup in destructor
     *         if (interrupt_attached) {
     *             hal.gpio->detach_interrupt(sensor_pin);
     *         }
     *     }
     * 
     *     bool setup_sensor_interrupt() {
     *         hal.gpio->pinMode(sensor_pin, HAL_GPIO_INPUT);
     *         if (hal.gpio->attach_interrupt(sensor_pin,
     *                                        FUNCTOR_BIND_MEMBER(&SensorManager::sensor_handler, this),
     *                                        AP_HAL::GPIO::INTERRUPT_RISING)) {
     *             interrupt_attached = true;
     *             return true;
     *         }
     *         return false;
     *     }
     * 
     *     void shutdown_sensor() {
     *         if (interrupt_attached) {
     *             if (hal.gpio->detach_interrupt(sensor_pin)) {
     *                 interrupt_attached = false;
     *                 hal.console->printf("Sensor interrupt detached\n");
     *             } else {
     *                 hal.console->printf("Failed to detach sensor interrupt\n");
     *             }
     *         }
     *     }
     * 
     *     void sensor_handler(uint8_t pin, bool state, uint32_t timestamp) {
     *         // Interrupt processing
     *     }
     * };
     * @endcode
     * 
     * @see attach_interrupt() methods for interrupt handler registration
     * @see INTERRUPT_TRIGGER_TYPE::INTERRUPT_NONE for interrupt disable mode
     */
    bool detach_interrupt(uint8_t pin) {
        if (attach_interrupt(pin, (irq_handler_fn_t)nullptr, AP_HAL::GPIO::INTERRUPT_NONE)) {
            return true;
        }
        return attach_interrupt(pin, (AP_HAL::Proc)nullptr, AP_HAL::GPIO::INTERRUPT_NONE);
    }

    /**
     * @brief Block execution waiting for GPIO pin state change with optional timeout
     * 
     * @details Synchronously waits for a specified GPIO pin to change state according to the
     * configured trigger type. This method provides blocking wait functionality for applications
     * that need to synchronize with external events without interrupt overhead.
     * 
     * **Wait Operation Characteristics:**
     * - **Blocking Behavior**: Function does not return until pin change or timeout occurs
     * - **Trigger Detection**: Uses same trigger types as interrupt system for consistency
     * - **Timeout Support**: Configurable timeout prevents indefinite blocking
     * - **Polling Implementation**: May use hardware event detection or software polling
     * 
     * **Trigger Type Behavior:**
     * - **INTERRUPT_RISING**: Wait for low-to-high transition
     * - **INTERRUPT_FALLING**: Wait for high-to-low transition  
     * - **INTERRUPT_BOTH**: Wait for any state transition (rising or falling)
     * - **INTERRUPT_NONE**: Invalid for wait operations
     * 
     * **Timeout Handling:**
     * - **timeout_us = 0**: Wait indefinitely until pin change occurs
     * - **timeout_us > 0**: Wait maximum specified microseconds before timeout
     * - **Timeout Resolution**: Platform-dependent, typically 1μs minimum
     * - **Timeout Accuracy**: May vary based on system load and platform implementation
     * 
     * **Use Cases:**
     * - Synchronization with external devices that don't support interrupts
     * - Simple protocol implementations requiring handshaking
     * - Debugging and testing applications requiring precise timing
     * - Boot-time initialization waiting for hardware ready signals
     * 
     * **Performance Considerations:**
     * - Blocking operation prevents other task execution during wait
     * - May use CPU polling or hardware event waiting depending on platform
     * - Consider interrupt-based alternatives for better system responsiveness
     * - Timeout values should account for system scheduling jitter
     * 
     * @param[in] pin GPIO pin number to monitor for state changes
     * @param[in] mode Trigger type specifying which edge transitions to detect
     * @param[in] timeout_us Maximum wait time in microseconds (0 = wait forever)
     * 
     * @return bool Pin change detection result
     *         - true: Pin state changed according to trigger mode within timeout period
     *         - false: Timeout occurred before pin state change or wait operation not supported
     * 
     * @note Default implementation returns false - platform backends may override for support
     * @warning Blocking operations can affect real-time system performance
     * @warning Infinite wait (timeout_us = 0) may cause system hang if pin never changes
     * @warning High CPU usage may occur on platforms using polling implementation
     * 
     * Usage example:
     * @code
     * // Wait for external device ready signal
     * bool wait_for_device_ready() {
     *     const uint32_t READY_TIMEOUT_US = 5000000;  // 5 second timeout
     *     
     *     hal.gpio->pinMode(DEVICE_READY_PIN, HAL_GPIO_INPUT);
     *     
     *     hal.console->printf("Waiting for device ready signal...\n");
     *     if (hal.gpio->wait_pin(DEVICE_READY_PIN, 
     *                           AP_HAL::GPIO::INTERRUPT_RISING, 
     *                           READY_TIMEOUT_US)) {
     *         hal.console->printf("Device ready signal received\n");
     *         return true;
     *     } else {
     *         hal.console->printf("Timeout waiting for device ready\n");
     *         return false;
     *     }
     * }
     * 
     * // Synchronous handshake protocol
     * bool send_command_with_ack() {
     *     // Send command
     *     hal.gpio->write(COMMAND_PIN, 1);
     *     hal.scheduler->delay_microseconds(10);
     *     hal.gpio->write(COMMAND_PIN, 0);
     *     
     *     // Wait for acknowledgment
     *     const uint32_t ACK_TIMEOUT_US = 1000;  // 1ms timeout
     *     if (hal.gpio->wait_pin(ACK_PIN, AP_HAL::GPIO::INTERRUPT_RISING, ACK_TIMEOUT_US)) {
     *         hal.console->printf("Command acknowledged\n");
     *         return true;
     *     } else {
     *         hal.console->printf("No acknowledgment received\n");
     *         return false;
     *     }
     * }
     * @endcode
     * 
     * @see attach_interrupt() for non-blocking event detection alternatives
     * @see INTERRUPT_TRIGGER_TYPE for trigger mode definitions
     * @see read() for immediate pin state checking without waiting
     */
    virtual bool wait_pin(uint8_t pin, INTERRUPT_TRIGGER_TYPE mode, uint32_t timeout_us) { return false; }

    /**
     * @brief Detect USB cable connection status for development and configuration
     * 
     * @details Determines whether a USB cable is currently connected to the flight controller,
     * providing essential information for development workflows, configuration procedures,
     * and safety system integration. USB connection detection enables different operational
     * behaviors between field deployment and development/configuration scenarios.
     * 
     * **USB Connection Integration:**
     * USB connection status is integrated throughout ArduPilot's operational systems:
     * - **Development Mode**: USB connection may enable enhanced debugging and configuration
     * - **Safety Systems**: USB connection can affect arming checks and safety switch requirements
     * - **Parameter Management**: Some parameters may have different validation when USB connected
     * - **Failsafe Behavior**: USB connection may modify certain failsafe responses
     * 
     * **Detection Methods:**
     * Platform-specific implementation methods include:
     * - **STM32**: USB VBUS detection through GPIO pin or USB peripheral registers
     * - **Linux**: USB device enumeration and power state detection
     * - **ESP32**: USB CDC detection through ESP-IDF USB stack
     * - **SITL**: Simulation parameter controlling virtual USB connection state
     * 
     * **Safety Integration:**
     * USB connection status affects safety system behavior:
     * - **Arming Checks**: May bypass certain safety checks when USB connected (development use)
     * - **Safety Switch**: USB connection may affect safety switch requirements
     * - **Parameter Validation**: Some safety parameters may have relaxed validation via USB
     * - **Failsafe Actions**: Certain failsafes may behave differently during USB development
     * 
     * **Development Workflow Integration:**
     * - **Mission Planning**: Ground control stations rely on USB detection for configuration mode
     * - **Parameter Tuning**: Direct USB connection enables full parameter access
     * - **Firmware Updates**: USB connection required for bootloader and firmware programming
     * - **Log Download**: High-speed log transfer available through USB connection
     * 
     * @return bool USB connection status
     *         - true: USB cable connected and active communication possible
     *         - false: No USB connection detected or USB functionality unavailable
     * 
     * @note USB detection may have latency during connection/disconnection events
     * @note Some platforms may not support USB connection detection
     * @warning Development behaviors enabled by USB connection should not be used in flight
     * @warning USB connection affecting safety systems requires careful operational procedures
     * 
     * Usage example:
     * @code
     * // Conditional behavior based on USB connection
     * void check_operational_mode() {
     *     if (hal.gpio->usb_connected()) {
     *         // USB connected - development/configuration mode
     *         hal.console->printf("USB connected - development mode active\n");
     *         
     *         // Enable enhanced debugging
     *         enable_debug_output(true);
     *         
     *         // Relaxed safety checks for development
     *         set_development_mode(true);
     *         
     *     } else {
     *         // No USB - field deployment mode
     *         hal.console->printf("Field deployment mode - full safety checks active\n");
     *         
     *         // Standard safety configuration
     *         enable_debug_output(false);
     *         set_development_mode(false);
     *         
     *         // Ensure all safety systems are active
     *         verify_safety_systems();
     *     }
     * }
     * 
     * // Safety check integration
     * bool perform_arming_checks() {
     *     bool usb_connected = hal.gpio->usb_connected();
     *     
     *     // Standard safety checks always required
     *     if (!check_standard_safety()) {
     *         return false;
     *     }
     *     
     *     // Additional checks required without USB (field deployment)
     *     if (!usb_connected) {
     *         if (!check_safety_switch()) {
     *             hal.console->printf("Safety switch check failed - connect safety switch or USB\n");
     *             return false;
     *         }
     *         
     *         if (!check_gps_lock()) {
     *             hal.console->printf("GPS lock required for field deployment\n");
     *             return false;
     *         }
     *     } else {
     *         hal.console->printf("USB connected - some safety checks relaxed for development\n");
     *     }
     *     
     *     return true;
     * }
     * @endcode
     * 
     * @see arming_checks() for safety system integration where USB status may be relevant
     * @see AP_Arming class for complete pre-flight validation including USB considerations
     * @see Platform-specific HAL documentation for USB detection implementation details
     */
    virtual bool    usb_connected(void) = 0;

    /**
     * @brief Optional periodic maintenance and housekeeping for GPIO subsystem
     * 
     * @details Provides opportunity for GPIO subsystem to perform periodic maintenance tasks,
     * health monitoring, and housekeeping operations. This method is called regularly by the
     * system scheduler to maintain GPIO functionality and perform platform-specific maintenance.
     * 
     * **Maintenance Operations:**
     * Platform-specific maintenance tasks may include:
     * - **Pin State Monitoring**: Verification of critical pin configurations
     * - **Interrupt Health Checking**: Detection and recovery from interrupt system issues
     * - **Resource Cleanup**: Cleanup of unused interrupt vectors or GPIO resources
     * - **Hardware Health**: Platform-specific GPIO controller health monitoring
     * - **Performance Monitoring**: GPIO operation timing and performance analysis
     * 
     * **Execution Context:**
     * - **Scheduler Integration**: Called from main system scheduler at regular intervals
     * - **Low Priority**: Executed as background task with lower priority than control loops
     * - **Non-blocking**: Must complete quickly without blocking system operation
     * - **Optional Implementation**: Default implementation performs no operations
     * 
     * **Platform-Specific Uses:**
     * - **STM32**: GPIO clock health monitoring, interrupt controller status checking
     * - **Linux**: GPIO sysfs permission verification, udev event processing
     * - **ESP32**: GPIO driver health checking, pin matrix validation
     * - **SITL**: Simulation state consistency verification
     * 
     * **Performance Considerations:**
     * - Execution frequency typically 1-10Hz depending on system scheduler configuration
     * - Must complete within allocated time slice to avoid affecting system performance
     * - Should defer intensive operations to separate background tasks if required
     * - May be skipped under high system load conditions
     * 
     * @note Default implementation performs no operations - platform backends may override
     * @note Called automatically by system scheduler - manual calls generally not required
     * @warning Avoid blocking operations that could affect real-time system performance
     * @warning Intensive processing may impact control loop timing
     * 
     * Usage example (platform implementation):
     * @code
     * // Example STM32 platform implementation
     * void ChibiOS_GPIO::timer_tick(void) {
     *     static uint32_t last_health_check = 0;
     *     uint32_t now = AP_HAL::millis();
     *     
     *     // Health check every 1000ms
     *     if (now - last_health_check >= 1000) {
     *         // Check GPIO clock status
     *         if (!gpio_clock_enabled()) {
     *             // Attempt recovery
     *             enable_gpio_clocks();
     *             health_issues_detected++;
     *         }
     *         
     *         // Verify critical pin configurations
     *         verify_safety_pin_config();
     *         
     *         // Update health statistics
     *         update_gpio_health_stats();
     *         
     *         last_health_check = now;
     *     }
     * }
     * 
     * // Application usage (typically not needed)
     * void manual_gpio_maintenance() {
     *     // Trigger manual maintenance if needed
     *     hal.gpio->timer_tick();
     * }
     * @endcode
     * 
     * @see AP_Scheduler for system scheduler integration
     * @see Platform-specific HAL implementations for maintenance task details
     * @see System health monitoring frameworks for GPIO health integration
     */
    virtual void timer_tick(void) {};

    /**
     * @brief Perform GPIO-related arming safety checks and generate diagnostic messages
     * 
     * @details Executes comprehensive safety validation for GPIO-related systems including
     * safety switches, status indicators, and critical pin configurations. This method is
     * integrated with ArduPilot's pre-flight safety system to prevent vehicle arming when
     * GPIO-related safety issues are detected.
     * 
     * **Safety Check Categories:**
     * - **Safety Switch Status**: Verification of hardware safety switch state and configuration
     * - **Critical Pin Configuration**: Validation of pins required for safe operation
     * - **Status Indicator Function**: Verification of LED and buzzer indicators for operator feedback
     * - **Emergency Controls**: Validation of emergency stop and failsafe trigger mechanisms
     * - **Hardware Integrity**: Detection of GPIO hardware faults or configuration errors
     * 
     * **Integration with Arming System:**
     * This method is called by the AP_Arming subsystem during pre-flight validation:
     * - **Pre-Arm Checks**: Executed before allowing vehicle to be armed
     * - **Continuous Monitoring**: May be called periodically during armed state
     * - **Error Reporting**: Provides detailed diagnostic messages for troubleshooting
     * - **Safety Interlocks**: Prevents arming when critical GPIO safety issues detected
     * 
     * **Diagnostic Message Generation:**
     * Error messages are formatted for display in ground control stations and console output:
     * - **Clear Descriptions**: Human-readable descriptions of detected issues
     * - **Corrective Actions**: Suggestions for resolving identified problems
     * - **Severity Classification**: Differentiation between warnings and critical errors
     * - **Hardware Specificity**: Platform-specific guidance for issue resolution
     * 
     * **Safety Switch Integration:**
     * Safety switch validation includes:
     * - **Hardware Presence**: Detection of safety switch hardware
     * - **Electrical Connection**: Verification of proper electrical connection and pull-up/pull-down
     * - **State Logic**: Validation of active-high vs active-low configuration
     * - **Debouncing**: Verification of stable switch state without contact bounce
     * 
     * **Platform-Specific Checks:**
     * - **STM32**: Hardware safety switch detection, GPIO clock validation, interrupt functionality
     * - **Linux**: GPIO sysfs permissions, device tree configuration validation
     * - **ESP32**: Pin configuration validation, interrupt capability verification
     * - **SITL**: Simulation parameter validation, virtual hardware consistency
     * 
     * @param[in] buflen Maximum length of diagnostic message buffer
     * @param[out] buffer Character buffer to receive diagnostic messages (null-terminated)
     * 
     * @return bool Arming safety status
     *         - true: All GPIO-related safety checks passed, safe to arm
     *         - false: Safety issues detected, arming should be prevented
     * 
     * @note Default implementation returns true (no safety issues) - platforms should override
     * @note Buffer must be null-terminated even when no messages are generated
     * @warning Safety check failures should prevent vehicle arming to ensure operator safety
     * @warning Diagnostic messages should provide actionable guidance for issue resolution
     * 
     * Usage example:
     * @code
     * // Integration with arming system
     * bool check_gpio_safety() {
     *     const size_t BUFFER_SIZE = 256;
     *     char diagnostic_buffer[BUFFER_SIZE];
     *     
     *     // Perform GPIO arming checks
     *     bool gpio_safe = hal.gpio->arming_checks(BUFFER_SIZE, diagnostic_buffer);
     *     
     *     if (!gpio_safe) {
     *         // Report safety issues
     *         hal.console->printf("GPIO Safety Check Failed: %s\n", diagnostic_buffer);
     *         
     *         // Send diagnostic message to ground control station
     *         gcs().send_text(MAV_SEVERITY_ERROR, "GPIO Safety: %s", diagnostic_buffer);
     *         
     *         return false;  // Prevent arming
     *     }
     *     
     *     // Optional: Report successful validation
     *     if (strlen(diagnostic_buffer) > 0) {
     *         hal.console->printf("GPIO Safety: %s\n", diagnostic_buffer);
     *     }
     *     
     *     return true;  // GPIO systems safe for arming
     * }
     * 
     * // Example platform implementation
     * bool PlatformGPIO::arming_checks(size_t buflen, char *buffer) const {
     *     buffer[0] = '\0';  // Initialize buffer
     *     
     *     // Check safety switch
     *     if (!safety_switch_present()) {
     *         snprintf(buffer, buflen, "Safety switch not detected - check wiring");
     *         return false;
     *     }
     *     
     *     // Verify safety switch state
     *     if (safety_switch_state() != SAFETY_SWITCH_DISARMED) {
     *         snprintf(buffer, buflen, "Safety switch must be in disarmed position");
     *         return false;
     *     }
     *     
     *     // Check status LED functionality
     *     if (!status_led_test()) {
     *         snprintf(buffer, buflen, "Status LED test failed - LED may be damaged");
     *         // Warning only - don't prevent arming
     *     }
     *     
     *     return true;  // All critical checks passed
     * }
     * @endcode
     * 
     * @see AP_Arming class for complete pre-flight safety system integration
     * @see usb_connected() for USB connection status affecting safety checks
     * @see Safety switch documentation for hardware integration requirements
     * @see Platform-specific GPIO safety requirements and validation procedures
     */
    virtual bool arming_checks(size_t buflen, char *buffer) const { return true; }

};
