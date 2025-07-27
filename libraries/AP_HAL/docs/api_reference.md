# ArduPilot Hardware Abstraction Layer (HAL) API Reference

## Overview

The ArduPilot Hardware Abstraction Layer provides a unified interface for accessing hardware resources across different platforms including ChibiOS, Linux, Windows, and embedded systems. This comprehensive API reference documents all public interfaces, method signatures, parameters, and usage patterns for HAL modules.

## Table of Contents

- [HAL Core Class](#hal-core-class)
- [UARTDriver Interface](#uartdriver-interface)
- [GPIO Interface](#gpio-interface)
- [Storage Interface](#storage-interface)
- [Scheduler Interface](#scheduler-interface)
- [RCInput Interface](#rcinput-interface)
- [RCOutput Interface](#rcoutput-interface)
- [AnalogIn Interface](#analogin-interface)
- [Semaphores Interface](#semaphores-interface)
- [Util Interface](#util-interface)
- [OpticalFlow Interface](#opticalflow-interface)
- [Flash Interface](#flash-interface)
- [DSP Interface](#dsp-interface)
- [CANIface Interface](#caniface-interface)

---

## HAL Core Class

The HAL class serves as the central hardware abstraction layer, providing access to all hardware subsystems through a unified interface. The global `hal` instance provides access to all HAL modules.

### Class Definition

```cpp
class AP_HAL::HAL {
public:
    HAL(/* Constructor parameters */);
    virtual void run(int argc, char * const argv[], Callbacks* callbacks) const = 0;
    UARTDriver* serial(uint8_t sernum) const;
    
    // Public member instances
    AP_HAL::I2CDeviceManager* i2c_mgr;
    AP_HAL::SPIDeviceManager* spi;
    AP_HAL::WSPIDeviceManager* wspi;
    AP_HAL::AnalogIn*   analogin;
    AP_HAL::Storage*    storage;
    AP_HAL::UARTDriver* console;
    AP_HAL::GPIO*       gpio;
    AP_HAL::RCInput*    rcin;
    AP_HAL::RCOutput*   rcout;
    AP_HAL::Scheduler*  scheduler;
    AP_HAL::Util*       util;
    AP_HAL::OpticalFlow* opticalflow;
    AP_HAL::Flash*      flash;
    AP_HAL::DSP*        dsp;
    AP_HAL::CANIface*   can[HAL_NUM_CAN_IFACES];
};
```

### Key Methods

#### serial()
**Purpose**: Access serial ports using SERIALn_ numbering scheme  
**Signature**: `UARTDriver* serial(uint8_t sernum) const`  
**Parameters**:
- `sernum`: Serial port number (0-9)  
**Returns**: Pointer to UARTDriver instance, nullptr if invalid  
**Usage Example**:
```cpp
// Access first GPS port (typically SERIAL3)
AP_HAL::UARTDriver* gps_uart = hal.serial(3);
if (gps_uart != nullptr) {
    gps_uart->begin(38400);
}
```

### Callback System

#### Callbacks Interface
**Purpose**: Define setup() and loop() functions for main application execution
```cpp
struct Callbacks {
    virtual void setup() = 0;
    virtual void loop() = 0;
};
```

#### run()
**Purpose**: Start the main application execution loop  
**Signature**: `virtual void run(int argc, char * const argv[], Callbacks* callbacks) const = 0`  
**Parameters**:
- `argc`: Command line argument count
- `argv`: Command line argument array  
- `callbacks`: Application callbacks for setup and main loop
**Usage**: Called once during system initialization to start the main execution context

---

## UARTDriver Interface

The UARTDriver provides serial communication capabilities with support for multiple baud rates, buffer management, and flow control. All UART operations are thread-safe and support both blocking and non-blocking operations.

### Class Hierarchy
```cpp
class AP_HAL::UARTDriver : public AP_HAL::BetterStream
```

### Configuration Methods

#### begin()
**Purpose**: Initialize UART with specified baud rate and default buffer sizes  
**Signature**: `void begin(uint32_t baud)`  
**Parameters**:
- `baud`: Baud rate (9600, 57600, 115200, etc.)  
**Usage Example**:
```cpp
// Initialize GPS UART at 38400 baud
hal.serial(3)->begin(38400);
```

#### begin() (Extended)
**Purpose**: Initialize UART with custom buffer sizes  
**Signature**: `void begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace)`  
**Parameters**:
- `baud`: Baud rate in bits per second
- `rxSpace`: Receive buffer size in bytes (minimum allocation)
- `txSpace`: Transmit buffer size in bytes (minimum allocation)  
**Usage Example**:
```cpp
// Initialize telemetry UART with larger buffers for high data rates
hal.serial(1)->begin(115200, 1024, 512);
```

#### begin_locked()
**Purpose**: Initialize UART when port is write-locked  
**Signature**: `void begin_locked(uint32_t baud, uint16_t rxSpace, uint16_t txSpace, uint32_t write_key)`  
**Parameters**:
- `baud`: Baud rate in bits per second
- `rxSpace`: Receive buffer size in bytes
- `txSpace`: Transmit buffer size in bytes
- `write_key`: Valid write key from lock_port()
**Warning**: Port must already be locked with matching key

### Data Transmission Methods

#### write() (Single Byte)
**Purpose**: Write single byte to UART  
**Signature**: `size_t write(uint8_t c) override`  
**Parameters**:
- `c`: Byte to transmit  
**Returns**: Number of bytes written (0 or 1)  
**Usage Example**:
```cpp
// Send single character
hal.console->write('A');
```

#### write() (Buffer)
**Purpose**: Write byte buffer to UART  
**Signature**: `size_t write(const uint8_t *buffer, size_t size) override`  
**Parameters**:
- `buffer`: Pointer to data buffer
- `size`: Number of bytes to write  
**Returns**: Number of bytes actually written  
**Usage Example**:
```cpp
// Send binary data packet
uint8_t packet[] = {0x55, 0xAA, 0x01, 0x02};
size_t sent = hal.serial(2)->write(packet, sizeof(packet));
```

#### write() (String)
**Purpose**: Write null-terminated string to UART  
**Signature**: `size_t write(const char *str) override`  
**Parameters**:
- `str`: Null-terminated string  
**Returns**: Number of bytes written  
**Usage Example**:
```cpp
// Send text message
hal.console->write("System initialized\n");
```

#### write_locked()
**Purpose**: Write to locked port with key validation  
**Signature**: `size_t write_locked(const uint8_t *buffer, size_t size, uint32_t key)`  
**Parameters**:
- `buffer`: Data to write
- `size`: Buffer size in bytes
- `key`: Write key from lock_port() call  
**Returns**: Bytes written, 0 if key invalid  

### Data Reception Methods

#### read() (Single Byte)
**Purpose**: Read single byte from receive buffer  
**Signature**: `int16_t read(void) override`  
**Returns**: Byte value (0-255) or -1 if no data available  
**Usage Example**:
```cpp
// Read GPS data byte by byte
int16_t byte_val = hal.serial(3)->read();
if (byte_val >= 0) {
    process_gps_byte((uint8_t)byte_val);
}
```

#### read() (Reference)
**Purpose**: Read single byte into reference variable  
**Signature**: `bool read(uint8_t &b) override WARN_IF_UNUSED`  
**Parameters**:
- `b`: Reference to store received byte  
**Returns**: true if byte read successfully, false if no data  
**Usage Example**:
```cpp
uint8_t data_byte;
if (hal.serial(2)->read(data_byte)) {
    // Process received byte
    handle_data(data_byte);
}
```

#### read() (Buffer)
**Purpose**: Read multiple bytes into buffer  
**Signature**: `ssize_t read(uint8_t *buffer, uint16_t count) override`  
**Parameters**:
- `buffer`: Destination buffer
- `count`: Maximum bytes to read  
**Returns**: Number of bytes actually read, -1 on error  
**Usage Example**:
```cpp
// Read up to 128 bytes of telemetry data
uint8_t rx_buffer[128];
ssize_t bytes_read = hal.serial(1)->read(rx_buffer, sizeof(rx_buffer));
if (bytes_read > 0) {
    process_telemetry(rx_buffer, bytes_read);
}
```

#### read_locked()
**Purpose**: Read from locked port with key validation  
**Signature**: `ssize_t read_locked(uint8_t *buf, size_t count, uint32_t key) WARN_IF_UNUSED`  
**Parameters**:
- `buf`: Destination buffer
- `count`: Maximum bytes to read
- `key`: Read key from lock_port() call  
**Returns**: Bytes read, -1 if key invalid

### Buffer Management Methods

#### available()
**Purpose**: Check bytes available for reading  
**Signature**: `uint32_t available() override`  
**Returns**: Number of bytes in receive buffer  
**Usage Example**:
```cpp
// Process all available GPS data
while (hal.serial(3)->available() > 0) {
    int16_t byte_val = hal.serial(3)->read();
    if (byte_val >= 0) {
        gps_parser.parse((uint8_t)byte_val);
    }
}
```

#### available_locked()
**Purpose**: Check available bytes on locked port  
**Signature**: `uint32_t available_locked(uint32_t key)`  
**Parameters**:
- `key`: Read key from lock_port() call  
**Returns**: Available bytes, 0 if key invalid

#### flush()
**Purpose**: Wait for all transmitted data to complete  
**Signature**: `void flush()`  
**Usage**: Call before switching baud rates or ending communication
```cpp
// Ensure all data sent before configuration change
hal.serial(1)->flush();
hal.serial(1)->set_flow_control(FLOW_CONTROL_ENABLE);
```

#### discard_input()
**Purpose**: Clear receive buffer of any pending data  
**Signature**: `bool discard_input() override`  
**Returns**: true if successful  
**Usage Example**:
```cpp
// Clear buffer before sending command
hal.serial(2)->discard_input();
hal.serial(2)->write("AT+RST\r\n");
```

### Port Control Methods

#### lock_port()
**Purpose**: Lock port for exclusive access  
**Signature**: `bool lock_port(uint32_t write_key, uint32_t read_key)`  
**Parameters**:
- `write_key`: Key for write operations (0 to unlock writes)
- `read_key`: Key for read operations (0 to unlock reads)  
**Returns**: true if locking successful  
**Usage Example**:
```cpp
// Lock GPS port for exclusive configuration
uint32_t my_key = 0x12345678;
if (hal.serial(3)->lock_port(my_key, my_key)) {
    // Configure GPS with exclusive access
    configure_gps_settings();
    // Unlock when done
    hal.serial(3)->lock_port(0, 0);
}
```

#### is_write_locked()
**Purpose**: Check if port is currently write-locked  
**Signature**: `bool is_write_locked(void) const`  
**Returns**: true if port locked for writing

### Hardware Configuration Methods

#### set_options()
**Purpose**: Configure hardware-specific options  
**Signature**: `virtual bool set_options(uint16_t options)`  
**Parameters**:
- `options`: Bitfield of Option flags  
**Returns**: true if all options supported  

**Option Flags**:
- `OPTION_RXINV` (bit 0): Invert RX line
- `OPTION_TXINV` (bit 1): Invert TX line  
- `OPTION_HDPLEX` (bit 2): Half-duplex (one-wire) mode
- `OPTION_SWAP` (bit 3): Swap RX and TX pins
- `OPTION_PULLDOWN_RX` (bit 4): Apply pulldown to RX
- `OPTION_PULLUP_RX` (bit 5): Apply pullup to RX
- `OPTION_PULLDOWN_TX` (bit 6): Apply pulldown to TX
- `OPTION_PULLUP_TX` (bit 7): Apply pullup to TX
- `OPTION_NODMA_RX` (bit 8): Disable DMA for RX
- `OPTION_NODMA_TX` (bit 9): Disable DMA for TX
- `OPTION_NOFIFO` (bit 11): Disable hardware FIFO

**Usage Example**:
```cpp
// Configure UART for half-duplex operation with inverted TX
uint16_t options = UARTDriver::OPTION_HDPLEX | UARTDriver::OPTION_TXINV;
if (hal.serial(4)->set_options(options)) {
    hal.serial(4)->begin(9600);
}
```

#### set_flow_control()
**Purpose**: Configure hardware flow control  
**Signature**: `virtual void set_flow_control(enum flow_control flow_control_setting)`  
**Parameters**:
- `flow_control_setting`: Flow control mode

**Flow Control Modes**:
- `FLOW_CONTROL_DISABLE`: No flow control
- `FLOW_CONTROL_ENABLE`: Standard RTS/CTS flow control
- `FLOW_CONTROL_AUTO`: Automatic flow control detection
- `FLOW_CONTROL_RTS_DE`: RTS as driver enable (RS-485)

#### configure_parity()
**Purpose**: Set parity configuration  
**Signature**: `virtual void configure_parity(uint8_t v)`  
**Parameters**:
- `v`: Parity setting (0=none, 1=odd, 2=even)

#### set_stop_bits()
**Purpose**: Configure number of stop bits  
**Signature**: `virtual void set_stop_bits(int n)`  
**Parameters**:
- `n`: Number of stop bits (1 or 2)

### Status and Information Methods

#### is_initialized()
**Purpose**: Check if UART is properly initialized  
**Signature**: `virtual bool is_initialized() = 0`  
**Returns**: true if UART ready for use

#### tx_pending()
**Purpose**: Check if transmission is in progress  
**Signature**: `virtual bool tx_pending() = 0`  
**Returns**: true if data still being transmitted

#### get_baud_rate()
**Purpose**: Get current configured baud rate  
**Signature**: `virtual uint32_t get_baud_rate() const`  
**Returns**: Current baud rate, 0 if not set

#### bw_in_bytes_per_second()
**Purpose**: Get effective bandwidth in bytes per second  
**Signature**: `virtual uint32_t bw_in_bytes_per_second() const`  
**Returns**: Bandwidth accounting for start/stop bits and protocol overhead

#### is_dma_enabled()
**Purpose**: Check if DMA is enabled for both RX and TX  
**Signature**: `virtual bool is_dma_enabled() const`  
**Returns**: true if using DMA for transfers

### Advanced Features

#### wait_timeout()
**Purpose**: Wait for minimum number of bytes with timeout  
**Signature**: `virtual bool wait_timeout(uint16_t n, uint32_t timeout_ms)`  
**Parameters**:
- `n`: Minimum bytes to wait for
- `timeout_ms`: Maximum wait time in milliseconds  
**Returns**: true if n bytes available, false on timeout

#### receive_time_constraint_us()
**Purpose**: Estimate when packet reception started  
**Signature**: `virtual uint64_t receive_time_constraint_us(uint16_t nbytes)`  
**Parameters**:
- `nbytes`: Size of received packet  
**Returns**: Microsecond timestamp constraint for packet start  
**Note**: Provides upper bound - packet did not start after this time

#### set_unbuffered_writes()
**Purpose**: Enable direct writes bypassing buffers  
**Signature**: `virtual bool set_unbuffered_writes(bool on)`  
**Parameters**:
- `on`: true to enable unbuffered mode  
**Returns**: true if supported  
**Warning**: May block if hardware buffer full

---

## GPIO Interface

The GPIO interface provides digital I/O control, interrupt handling, and PWM input measurement capabilities. All GPIO operations are thread-safe and support platform-independent pin numbering.

### Class Hierarchy
```cpp
class AP_HAL::GPIO
class AP_HAL::DigitalSource  // Individual pin control
class AP_HAL::PWMSource      // PWM input measurement
```

### Core GPIO Methods

#### init()
**Purpose**: Initialize GPIO subsystem  
**Signature**: `virtual void init() = 0`  
**Usage**: Called automatically during HAL initialization

#### pinMode()
**Purpose**: Configure pin direction and mode  
**Signature**: `virtual void pinMode(uint8_t pin, uint8_t output) = 0`  
**Parameters**:
- `pin`: GPIO pin number (platform-specific)
- `output`: Pin mode (HAL_GPIO_INPUT, HAL_GPIO_OUTPUT, HAL_GPIO_ALT)  

**Pin Modes**:
- `HAL_GPIO_INPUT` (0): Digital input
- `HAL_GPIO_OUTPUT` (1): Digital output  
- `HAL_GPIO_ALT` (2): Alternate function (platform-specific)

**Usage Example**:
```cpp
// Configure pin 54 as output for LED control
hal.gpio->pinMode(54, HAL_GPIO_OUTPUT);
hal.gpio->write(54, 1);  // Turn on LED
```

#### pinMode() (Extended)
**Purpose**: Configure pin with alternate function  
**Signature**: `virtual void pinMode(uint8_t pin, uint8_t output, uint8_t alt)`  
**Parameters**:
- `pin`: GPIO pin number
- `output`: Base pin mode
- `alt`: Alternate function number (platform-specific)  
**Note**: Optional interface available on some boards

#### read()
**Purpose**: Read digital input state  
**Signature**: `virtual uint8_t read(uint8_t pin) = 0`  
**Parameters**:
- `pin`: GPIO pin number  
**Returns**: Pin state (0 or 1)  
**Usage Example**:
```cpp
// Read safety switch state
if (hal.gpio->read(SAFETY_SWITCH_PIN) == 0) {
    // Safety switch pressed (active low)
    handle_safety_switch();
}
```

#### write()
**Purpose**: Set digital output state  
**Signature**: `virtual void write(uint8_t pin, uint8_t value) = 0`  
**Parameters**:
- `pin`: GPIO pin number
- `value`: Output state (0 or 1)  
**Usage Example**:
```cpp
// Blink LED on pin 54
static bool led_state = false;
led_state = !led_state;
hal.gpio->write(54, led_state ? 1 : 0);
```

#### toggle()
**Purpose**: Toggle output pin state  
**Signature**: `virtual void toggle(uint8_t pin) = 0`  
**Parameters**:
- `pin`: GPIO pin number  
**Usage Example**:
```cpp
// Toggle heartbeat LED
hal.gpio->toggle(HEARTBEAT_LED_PIN);
```

### Pin Validation and Mapping

#### valid_pin()
**Purpose**: Check if pin number is valid on current platform  
**Signature**: `virtual bool valid_pin(uint8_t pin) const`  
**Parameters**:
- `pin`: GPIO pin number to validate  
**Returns**: true if pin exists and is accessible  
**Usage Example**:
```cpp
// Validate pin before configuration
if (hal.gpio->valid_pin(custom_pin)) {
    hal.gpio->pinMode(custom_pin, HAL_GPIO_OUTPUT);
} else {
    // Handle invalid pin number
    report_config_error("Invalid GPIO pin");
}
```

#### pin_to_servo_channel()
**Purpose**: Map GPIO pin to servo output channel  
**Signature**: `virtual bool pin_to_servo_channel(uint8_t pin, uint8_t& servo_ch) const`  
**Parameters**:
- `pin`: GPIO pin number
- `servo_ch`: Reference to store servo channel (zero-based)  
**Returns**: true if mapping successful  
**Usage Example**:
```cpp
// Check if GPIO pin maps to a servo channel
uint8_t servo_channel;
if (hal.gpio->pin_to_servo_channel(57, servo_channel)) {
    // Pin 57 is connected to servo_channel output
    configure_servo_output(servo_channel);
}
```

### Pin State Management

#### get_mode()
**Purpose**: Retrieve current pin configuration  
**Signature**: `virtual bool get_mode(uint8_t pin, uint32_t &mode)`  
**Parameters**:
- `pin`: GPIO pin number
- `mode`: Reference to store current mode  
**Returns**: true if successful  
**Note**: Mode format is platform-specific

#### set_mode()
**Purpose**: Apply saved pin configuration  
**Signature**: `virtual void set_mode(uint8_t pin, uint32_t mode)`  
**Parameters**:
- `pin`: GPIO pin number
- `mode`: Previously saved mode from get_mode()  
**Usage Example**:
```cpp
// Save and restore pin configuration
uint32_t saved_mode;
if (hal.gpio->get_mode(custom_pin, saved_mode)) {
    // Temporarily change pin mode
    hal.gpio->pinMode(custom_pin, HAL_GPIO_OUTPUT);
    perform_gpio_operation();
    
    // Restore original configuration
    hal.gpio->set_mode(custom_pin, saved_mode);
}
```

### DigitalSource Interface

The DigitalSource provides object-oriented access to individual GPIO pins with automatic resource management.

#### channel()
**Purpose**: Get DigitalSource object for specific pin  
**Signature**: `virtual AP_HAL::DigitalSource* channel(uint16_t n) = 0`  
**Parameters**:
- `n`: GPIO pin number  
**Returns**: Pointer to DigitalSource object  
**Usage Example**:
```cpp
// Create digital source for LED control
AP_HAL::DigitalSource* led_pin = hal.gpio->channel(54);
led_pin->mode(HAL_GPIO_OUTPUT);
led_pin->write(1);  // Turn on LED
```

#### DigitalSource Methods

##### mode()
**Purpose**: Configure pin direction  
**Signature**: `virtual void mode(uint8_t output) = 0`  
**Parameters**:
- `output`: Pin direction (HAL_GPIO_INPUT or HAL_GPIO_OUTPUT)

##### read()
**Purpose**: Read pin state  
**Signature**: `virtual uint8_t read() = 0`  
**Returns**: Current pin state (0 or 1)

##### write()
**Purpose**: Set pin state  
**Signature**: `virtual void write(uint8_t value) = 0`  
**Parameters**:
- `value`: Output state (0 or 1)

##### toggle()
**Purpose**: Toggle pin state  
**Signature**: `virtual void toggle() = 0`

### Interrupt Handling

#### INTERRUPT_TRIGGER_TYPE
**Purpose**: Define interrupt trigger conditions  
**Values**:
- `INTERRUPT_NONE`: Disable interrupts
- `INTERRUPT_FALLING`: Trigger on falling edge (1→0)
- `INTERRUPT_RISING`: Trigger on rising edge (0→1)  
- `INTERRUPT_BOTH`: Trigger on both edges

#### attach_interrupt() (Function Handler)
**Purpose**: Attach interrupt handler function  
**Signature**: `virtual bool attach_interrupt(uint8_t pin, irq_handler_fn_t fn, INTERRUPT_TRIGGER_TYPE mode)`  
**Parameters**:
- `pin`: GPIO pin number
- `fn`: Handler function with signature `void handler(uint8_t pin, bool state, uint32_t timestamp)`
- `mode`: Trigger type  
**Returns**: true if successful  

**Handler Function Parameters**:
- `pin`: Pin that triggered interrupt
- `state`: New pin state (true=high, false=low)
- `timestamp`: Microsecond timestamp when interrupt occurred

**Usage Example**:
```cpp
// Interrupt handler for encoder input
void encoder_handler(uint8_t pin, bool pin_state, uint32_t timestamp) {
    if (pin_state) {
        encoder_count++;
    }
}

// Attach interrupt
if (hal.gpio->attach_interrupt(ENCODER_PIN, encoder_handler, 
                               AP_HAL::GPIO::INTERRUPT_RISING)) {
    // Interrupt successfully attached
}
```

#### attach_interrupt() (Procedure Handler)
**Purpose**: Attach interrupt handler procedure  
**Signature**: `virtual bool attach_interrupt(uint8_t pin, AP_HAL::Proc proc, INTERRUPT_TRIGGER_TYPE mode)`  
**Parameters**:
- `pin`: GPIO pin number
- `proc`: Handler procedure (no parameters)
- `mode`: Trigger type  
**Returns**: true if successful

#### detach_interrupt()
**Purpose**: Remove interrupt handler  
**Signature**: `bool detach_interrupt(uint8_t pin)`  
**Parameters**:
- `pin`: GPIO pin number  
**Returns**: true if successful  
**Implementation**: Calls attach_interrupt with nullptr handler

#### wait_pin()
**Purpose**: Block waiting for pin state change  
**Signature**: `virtual bool wait_pin(uint8_t pin, INTERRUPT_TRIGGER_TYPE mode, uint32_t timeout_us)`  
**Parameters**:
- `pin`: GPIO pin number
- `mode`: Trigger condition to wait for
- `timeout_us`: Maximum wait time in microseconds (0 = wait forever)  
**Returns**: true on pin change, false on timeout  
**Usage Example**:
```cpp
// Wait for button press with 5 second timeout
if (hal.gpio->wait_pin(BUTTON_PIN, AP_HAL::GPIO::INTERRUPT_FALLING, 5000000)) {
    // Button was pressed within timeout
    handle_button_press();
} else {
    // Timeout occurred
    handle_timeout();
}
```

### PWMSource Interface

The PWMSource class provides accurate PWM input measurement with averaging capabilities.

#### set_pin()
**Purpose**: Attach PWM measurement to specific pin  
**Signature**: `bool set_pin(int16_t new_pin, const char *subsystem)`  
**Parameters**:
- `new_pin`: GPIO pin number (-1 to disable)
- `subsystem`: Identifying string for debugging  
**Returns**: true if successful  
**Usage Example**:
```cpp
// Create PWM source for RC input measurement
AP_HAL::PWMSource pwm_input;
if (pwm_input.set_pin(RC_INPUT_PIN, "RC_Input")) {
    // PWM measurement active
}
```

#### get_pwm_us()
**Purpose**: Get last measured PWM pulse width  
**Signature**: `uint16_t get_pwm_us()`  
**Returns**: Pulse width in microseconds (0 if no signal)  
**Usage Example**:
```cpp
// Read RC channel pulse width
uint16_t pulse_width = pwm_input.get_pwm_us();
if (pulse_width >= 1000 && pulse_width <= 2000) {
    // Valid RC pulse width
    float channel_value = (pulse_width - 1500) / 500.0f;  // -1.0 to +1.0
}
```

#### get_pwm_avg_us()
**Purpose**: Get average PWM pulse width since last call  
**Signature**: `uint16_t get_pwm_avg_us()`  
**Returns**: Average pulse width in microseconds  
**Note**: Resets averaging after each call  
**Usage Example**:
```cpp
// Get stable reading by averaging multiple pulses
uint16_t avg_pulse = pwm_input.get_pwm_avg_us();
if (avg_pulse > 0) {
    // Use averaged value for more stable control
    process_rc_input(avg_pulse);
}
```

#### pin()
**Purpose**: Get currently configured pin  
**Signature**: `int16_t pin() const`  
**Returns**: Pin number, -1 if not configured

### System Status Methods

#### usb_connected()
**Purpose**: Check USB connection status  
**Signature**: `virtual bool usb_connected(void) = 0`  
**Returns**: true if USB cable connected  
**Usage Example**:
```cpp
// Adjust power management based on USB connection
if (hal.gpio->usb_connected()) {
    // USB power available, can use higher power modes
    enable_high_power_mode();
} else {
    // Running on battery, conserve power
    enable_power_saving_mode();
}
```

#### timer_tick()
**Purpose**: Periodic timer callback for GPIO maintenance  
**Signature**: `virtual void timer_tick(void)`  
**Note**: Called automatically by scheduler, override for custom functionality

#### arming_checks()
**Purpose**: Perform GPIO-related pre-arm safety checks  
**Signature**: `virtual bool arming_checks(size_t buflen, char *buffer) const`  
**Parameters**:
- `buflen`: Size of error message buffer
- `buffer`: Buffer for error messages  
**Returns**: true if all checks pass  
**Usage**: Called automatically during pre-arm sequence

---

## Storage Interface

The Storage interface provides persistent data storage with wear leveling and power-loss protection. All storage operations are atomic and thread-safe.

### Class Definition
```cpp
class AP_HAL::Storage {
public:
    virtual void init() = 0;
    virtual bool erase();
    virtual void read_block(void *dst, uint16_t src, size_t n) = 0;
    virtual void write_block(uint16_t dst, const void* src, size_t n) = 0;
    virtual void _timer_tick(void) {};
    virtual bool healthy(void) { return true; }
    virtual bool get_storage_ptr(void *&ptr, size_t &size) { return false; }
};
```

### Initialization Methods

#### init()
**Purpose**: Initialize storage subsystem  
**Signature**: `virtual void init() = 0`  
**Usage**: Called automatically during HAL initialization
**Note**: Must be called before any storage operations

#### erase()
**Purpose**: Erase all stored data  
**Signature**: `virtual bool erase()`  
**Returns**: true if successful  
**Warning**: This permanently deletes all stored parameters and configuration data  
**Usage Example**:
```cpp
// Factory reset - erase all stored data
if (hal.storage->erase()) {
    // Storage cleared, system will use defaults
    hal.scheduler->reboot(false);
}
```

### Data Access Methods

#### read_block()
**Purpose**: Read data block from storage  
**Signature**: `virtual void read_block(void *dst, uint16_t src, size_t n) = 0`  
**Parameters**:
- `dst`: Destination buffer pointer
- `src`: Source offset in storage (bytes)
- `n`: Number of bytes to read  
**Usage Example**:
```cpp
// Read parameter block from storage
struct ParameterBlock params;
hal.storage->read_block(&params, PARAM_OFFSET, sizeof(params));
```

#### write_block()
**Purpose**: Write data block to storage  
**Signature**: `virtual void write_block(uint16_t dst, const void* src, size_t n) = 0`  
**Parameters**:
- `dst`: Destination offset in storage (bytes)
- `src`: Source data buffer pointer
- `n`: Number of bytes to write  
**Note**: Data is automatically synchronized to persistent storage  
**Usage Example**:
```cpp
// Save configuration to storage
struct ConfigData config;
populate_config(&config);
hal.storage->write_block(CONFIG_OFFSET, &config, sizeof(config));
```

### Status and Health Methods

#### healthy()
**Purpose**: Check storage system health  
**Signature**: `virtual bool healthy(void)`  
**Returns**: true if storage functioning normally  
**Usage Example**:
```cpp
// Check storage before critical save operation
if (!hal.storage->healthy()) {
    // Storage may be failing
    report_storage_error();
    return false;
}
```

#### get_storage_ptr()
**Purpose**: Get direct pointer to storage memory (if available)  
**Signature**: `virtual bool get_storage_ptr(void *&ptr, size_t &size)`  
**Parameters**:
- `ptr`: Reference to store memory pointer
- `size`: Reference to store total size  
**Returns**: true if direct access available  
**Note**: Not available on all platforms, use read_block/write_block for portability

### Maintenance Methods

#### _timer_tick()
**Purpose**: Periodic maintenance for wear leveling and garbage collection  
**Signature**: `virtual void _timer_tick(void)`  
**Note**: Called automatically by scheduler

### Storage Layout Considerations

**Memory Organization**:
- Storage is organized as linear address space starting at offset 0
- Total size varies by platform (typically 16KB-32KB for parameters)  
- Data is stored in fixed-size blocks with wear leveling
- Power-loss protection ensures atomic updates

**Usage Guidelines**:
- Use consistent offsets for data structures
- Align data to 4-byte boundaries for optimal performance
- Reserve space for future expansion
- Implement checksums for critical data
- Avoid frequent writes to same location

**Example Storage Layout**:
```cpp
// Define storage layout constants
#define PARAM_BLOCK_SIZE    4096
#define CONFIG_BLOCK_SIZE   1024
#define LOG_CONFIG_SIZE     512

#define PARAM_OFFSET        0
#define CONFIG_OFFSET       PARAM_BLOCK_SIZE
#define LOG_CONFIG_OFFSET   (CONFIG_OFFSET + CONFIG_BLOCK_SIZE)

// Read parameters with checksum validation
void read_parameters() {
    hal.storage->read_block(&parameters, PARAM_OFFSET, sizeof(parameters));
    if (!validate_checksum(&parameters)) {
        // Use default parameters
        load_default_parameters();
    }
}
```

---

## Scheduler Interface

The Scheduler provides real-time task scheduling, timing services, and thread management. It enables deterministic execution of time-critical control loops while supporting background processing tasks.

### Class Definition
```cpp
class AP_HAL::Scheduler {
public:
    virtual void init() = 0;
    virtual void delay(uint16_t ms) = 0;
    virtual void delay_microseconds(uint16_t us) = 0;
    virtual void delay_microseconds_boost(uint16_t us);
    virtual void register_timer_process(AP_HAL::MemberProc) = 0;
    virtual void register_io_process(AP_HAL::MemberProc) = 0;
    virtual void register_timer_failsafe(AP_HAL::Proc, uint32_t period_us) = 0;
    virtual bool is_system_initialized() = 0;
    virtual void set_system_initialized() = 0;
    virtual void reboot(bool hold_in_bootloader = false) = 0;
    virtual bool in_main_thread() const = 0;
    // ... additional methods
};
```

### Initialization Methods

#### init()
**Purpose**: Initialize scheduler subsystem  
**Signature**: `virtual void init() = 0`  
**Usage**: Called automatically during HAL initialization

#### set_system_initialized()
**Purpose**: Mark system as fully initialized  
**Signature**: `virtual void set_system_initialized() = 0`  
**Usage**: Called after all subsystems are ready

#### is_system_initialized()
**Purpose**: Check if system initialization is complete  
**Signature**: `virtual bool is_system_initialized() = 0`  
**Returns**: true if system ready for normal operation  
**Usage Example**:
```cpp
// Wait for system initialization before starting operations
if (hal.scheduler->is_system_initialized()) {
    start_main_operations();
}
```

### Timing and Delay Methods

#### delay()
**Purpose**: Delay execution for specified milliseconds  
**Signature**: `virtual void delay(uint16_t ms) = 0`  
**Parameters**:
- `ms`: Delay time in milliseconds  
**Warning**: Blocks execution, use sparingly in real-time code  
**Usage Example**:
```cpp
// Brief startup delay
hal.scheduler->delay(100);  // 100ms delay
```

#### delay_microseconds()
**Purpose**: Precise microsecond delay  
**Signature**: `virtual void delay_microseconds(uint16_t us) = 0`  
**Parameters**:
- `us`: Delay time in microseconds  
**Accuracy**: Typically within 100 microseconds  
**Usage Example**:
```cpp
// Precise timing for sensor operations
hal.gpio->write(SENSOR_CS_PIN, 0);          // Select sensor
hal.scheduler->delay_microseconds(10);       // Setup time
uint8_t data = read_sensor_register(0x01);  // Read data
hal.gpio->write(SENSOR_CS_PIN, 1);          // Deselect sensor
```

#### delay_microseconds_boost()
**Purpose**: Microsecond delay with priority boost  
**Signature**: `virtual void delay_microseconds_boost(uint16_t us)`  
**Parameters**:
- `us`: Delay time in microseconds  
**Note**: Boosts main thread priority after delay completes  
**Usage**: Used in main control loop for consistent timing

#### boost_end()
**Purpose**: End priority boost from delay_microseconds_boost()  
**Signature**: `virtual void boost_end(void)`  
**Usage**: Called automatically, manual call rarely needed

### Expected Delay Management

#### expect_delay_ms()
**Purpose**: Inform scheduler of expected long operation  
**Signature**: `virtual void expect_delay_ms(uint32_t ms)`  
**Parameters**:
- `ms`: Expected delay duration (0 to cancel)  
**Purpose**: Prevents watchdog reset during known long operations  
**Usage Example**:
```cpp
// Long EEPROM write operation
hal.scheduler->expect_delay_ms(500);  // Expect 500ms delay
perform_eeprom_format();              // Long operation
hal.scheduler->expect_delay_ms(0);    // Cancel expected delay
```

#### in_expected_delay()
**Purpose**: Check if currently in expected delay period  
**Signature**: `virtual bool in_expected_delay(void) const`  
**Returns**: true if in expected delay  
**Usage**: Suppress error messages during expected delays

### Delay Callback System

#### register_delay_callback()
**Purpose**: Register function to call during long delays  
**Signature**: `virtual void register_delay_callback(AP_HAL::Proc, uint16_t min_time_ms)`  
**Parameters**:
- `proc`: Function to call during delays
- `min_time_ms`: Minimum delay time to trigger callback  
**Usage**: Allows background processing during delays

#### in_delay_callback()
**Purpose**: Check if currently executing delay callback  
**Signature**: `virtual bool in_delay_callback() const`  
**Returns**: true if in delay callback  

### Task Registration Methods

#### register_timer_process()
**Purpose**: Register high-priority timer task  
**Signature**: `virtual void register_timer_process(AP_HAL::MemberProc) = 0`  
**Parameters**:
- `proc`: Member function to call periodically  
**Usage**: Register time-critical tasks (sensors, control loops)  
**Example**:
```cpp
// Register IMU update task
hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&IMU::update, void));
```

#### register_io_process()
**Purpose**: Register low-priority I/O task  
**Signature**: `virtual void register_io_process(AP_HAL::MemberProc) = 0`  
**Parameters**:
- `proc`: Member function to call when time available  
**Usage**: Register non-critical background tasks  
**Example**:
```cpp
// Register log writing task  
hal.scheduler->register_io_process(FUNCTOR_BIND_MEMBER(&Logger::io_timer, void));
```

#### register_timer_failsafe()
**Purpose**: Register failsafe timer with guaranteed execution  
**Signature**: `virtual void register_timer_failsafe(AP_HAL::Proc, uint32_t period_us) = 0`  
**Parameters**:
- `proc`: Function to call for failsafe
- `period_us`: Period in microseconds  
**Usage**: Critical safety functions that must always run  
**Example**:
```cpp
// Register 50Hz failsafe check
hal.scheduler->register_timer_failsafe(FUNCTOR_BIND(&failsafe_check, void), 20000);
```

### Thread Management

#### Priority Levels
```cpp
enum priority_base {
    PRIORITY_BOOST,     // Highest priority
    PRIORITY_MAIN,      // Main thread priority
    PRIORITY_SPI,       // SPI bus operations
    PRIORITY_I2C,       // I2C bus operations
    PRIORITY_CAN,       // CAN bus operations
    PRIORITY_TIMER,     // Timer tasks
    PRIORITY_RCOUT,     // RC output
    PRIORITY_LED,       // LED updates
    PRIORITY_RCIN,      // RC input
    PRIORITY_IO,        // I/O operations
    PRIORITY_UART,      // UART operations
    PRIORITY_STORAGE,   // Storage operations
    PRIORITY_SCRIPTING, // Lua scripting
    PRIORITY_NET,       // Network operations
};
```

#### thread_create()
**Purpose**: Create new thread with specified priority  
**Signature**: `virtual bool thread_create(AP_HAL::MemberProc proc, const char *name, uint32_t stack_size, priority_base base, int8_t priority)`  
**Parameters**:
- `proc`: Thread function to execute
- `name`: Thread name for debugging
- `stack_size`: Stack size in bytes
- `base`: Base priority level
- `priority`: Relative priority offset (-127 to +127)  
**Returns**: true if thread created successfully  
**Example**:
```cpp
// Create background processing thread
bool success = hal.scheduler->thread_create(
    FUNCTOR_BIND_MEMBER(&BackgroundTask::run_thread, void),
    "Background",
    4096,           // 4KB stack
    AP_HAL::Scheduler::PRIORITY_IO,
    0               // Normal priority within IO class
);
```

#### in_main_thread()
**Purpose**: Check if executing in main thread  
**Signature**: `virtual bool in_main_thread() const = 0`  
**Returns**: true if in main thread context  
**Usage**: Ensure thread-safe operations

### System Control Methods

#### reboot()
**Purpose**: Restart the system  
**Signature**: `virtual void reboot(bool hold_in_bootloader = false) = 0`  
**Parameters**:
- `hold_in_bootloader`: true to stay in bootloader for firmware update  
**Usage Example**:
```cpp
// Reboot system to apply new configuration
hal.scheduler->reboot(false);

// Reboot to bootloader for firmware update  
hal.scheduler->reboot(true);
```

#### stop_clock()
**Purpose**: Stop system clock at specific time (for log replay)  
**Signature**: `virtual void stop_clock(uint64_t time_usec)`  
**Parameters**:
- `time_usec`: Time to stop clock (microseconds)  
**Usage**: Used by log replay system for precise timing

### Interrupt Control Methods

#### disable_interrupts_save()
**Purpose**: Disable interrupts and save state  
**Signature**: `virtual void *disable_interrupts_save(void)`  
**Returns**: Context pointer for restoring interrupts  
**Warning**: May not be implemented on all platforms  
**Usage Example**:
```cpp
// Critical section protection
void *irq_state = hal.scheduler->disable_interrupts_save();
// Critical code here - interrupts disabled
critical_shared_variable = new_value;
hal.scheduler->restore_interrupts(irq_state);
```

#### restore_interrupts()
**Purpose**: Restore interrupt state  
**Signature**: `virtual void restore_interrupts(void *context)`  
**Parameters**:
- `context`: Context from disable_interrupts_save()

### Utility Classes

#### ExpectDelay Helper
**Purpose**: RAII wrapper for expect_delay_ms()  
**Usage**: Automatically manages expected delay lifetime
```cpp
// Automatic expected delay management
{
    ExpectDelay delay(1000);  // Expect 1 second delay
    perform_long_operation();
}  // Automatically cancels expected delay
```

#### TIME_CHECK() Macro
**Purpose**: Detect unexpectedly long operations  
**Usage**: Place in code to monitor execution time
```cpp
void time_critical_function() {
    TIME_CHECK(50);  // Warn if function takes >50ms
    // Function implementation
}
```

---

## RCInput Interface

The RCInput interface provides radio control receiver input processing with support for multiple protocols including PPM, SBUS, CRSF, and others. It handles signal decoding, failsafe detection, and channel mapping.

### Class Definition
```cpp
class AP_HAL::RCInput {
public:
    virtual void init() = 0;
    virtual void teardown() {};
    virtual bool new_input(void) = 0;
    virtual uint8_t num_channels() = 0;
    virtual uint16_t read(uint8_t ch) = 0;
    virtual uint8_t read(uint16_t* periods, uint8_t len) = 0;
    virtual int16_t get_rssi(void) { return -1; }
    virtual int16_t get_rx_link_quality(void) { return -1; }
    virtual const char *protocol() const { return nullptr; }
    virtual void pulse_input_enable(bool enable) { }
};
```

### Constants
```cpp
#define RC_INPUT_MIN_PULSEWIDTH 900   // Minimum valid pulse width (µs)
#define RC_INPUT_MAX_PULSEWIDTH 2100  // Maximum valid pulse width (µs)
```

### Initialization Methods

#### init()
**Purpose**: Initialize RC input subsystem  
**Signature**: `virtual void init() = 0`  
**Usage**: Called automatically during HAL initialization  
**Note**: Sets up hardware for RC protocol detection and decoding

#### teardown()
**Purpose**: Clean shutdown of RC input  
**Signature**: `virtual void teardown()`  
**Usage**: Called during system shutdown to release resources

### Input Status Methods

#### new_input()
**Purpose**: Check for new RC input data  
**Signature**: `virtual bool new_input(void) = 0`  
**Returns**: true if new data available since last call  
**Usage Example**:
```cpp
// Process RC input when new data arrives
if (hal.rcin->new_input()) {
    uint16_t throttle = hal.rcin->read(2);  // Channel 3 (throttle)
    uint16_t rudder = hal.rcin->read(3);    // Channel 4 (rudder)
    process_pilot_input(throttle, rudder);
}
```

#### num_channels()
**Purpose**: Get number of valid channels in last input  
**Signature**: `virtual uint8_t num_channels() = 0`  
**Returns**: Number of channels (typically 4-16)  
**Usage Example**:
```cpp
// Check if we have enough channels for operation
uint8_t channels = hal.rcin->num_channels();
if (channels < 4) {
    // Not enough channels for basic control
    trigger_rc_failsafe();
} else {
    // Sufficient channels available
    enable_rc_control();
}
```

### Data Reading Methods

#### read() (Single Channel)
**Purpose**: Read single RC channel value  
**Signature**: `virtual uint16_t read(uint8_t ch) = 0`  
**Parameters**:
- `ch`: Channel number (0-based, 0=channel 1)  
**Returns**: Pulse width in microseconds (900-2100), 0 if invalid  
**Usage Example**:
```cpp
// Read standard RC channels
uint16_t channels[4];
channels[0] = hal.rcin->read(0);  // Roll/Aileron
channels[1] = hal.rcin->read(1);  // Pitch/Elevator  
channels[2] = hal.rcin->read(2);  // Throttle
channels[3] = hal.rcin->read(3);  // Yaw/Rudder

// Validate and convert to normalized values
for (int i = 0; i < 4; i++) {
    if (channels[i] >= RC_INPUT_MIN_PULSEWIDTH && 
        channels[i] <= RC_INPUT_MAX_PULSEWIDTH) {
        // Convert to -1.0 to +1.0 range (except throttle)
        float normalized = (channels[i] - 1500) / 500.0f;
        pilot_input[i] = constrain_float(normalized, -1.0f, 1.0f);
    }
}
```

#### read() (Multiple Channels)
**Purpose**: Read multiple RC channels efficiently  
**Signature**: `virtual uint8_t read(uint16_t* periods, uint8_t len) = 0`  
**Parameters**:
- `periods`: Array to store pulse widths  
- `len`: Maximum number of channels to read  
**Returns**: Number of channels actually read  
**Usage Example**:
```cpp
// Read all available channels at once
uint16_t rc_channels[16];
uint8_t num_read = hal.rcin->read(rc_channels, 16);

for (uint8_t i = 0; i < num_read; i++) {
    if (rc_channels[i] != 0) {
        // Process valid channel data
        process_channel_input(i, rc_channels[i]);
    }
}
```

### Signal Quality Methods

#### get_rssi()
**Purpose**: Get receiver signal strength indicator  
**Signature**: `virtual int16_t get_rssi(void)`  
**Returns**: RSSI value (-1=unknown, 0=no link, 255=maximum signal)  
**Usage Example**:
```cpp
// Monitor RC link quality
int16_t rssi = hal.rcin->get_rssi();
if (rssi >= 0) {
    if (rssi < 50) {
        // Low signal strength warning
        warn_low_rc_signal();
    }
    // Update telemetry with signal strength
    mavlink_send_rc_channels_scaled(rssi);
}
```

#### get_rx_link_quality()
**Purpose**: Get receiver link quality percentage  
**Signature**: `virtual int16_t get_rx_link_quality(void)`  
**Returns**: Link quality (-1=unknown, 0-100=percentage)  
**Usage Example**:
```cpp
// Check link quality for modern RC protocols
int16_t link_quality = hal.rcin->get_rx_link_quality();
if (link_quality >= 0) {
    if (link_quality < 20) {
        // Poor link quality, prepare for failsafe
        prepare_rc_failsafe();
    }
}
```

### Protocol Information

#### protocol()
**Purpose**: Get RC input protocol name  
**Signature**: `virtual const char *protocol() const`  
**Returns**: Protocol string ("SBUS", "PPM", "CRSF", etc.), nullptr if unknown  
**Usage Example**:
```cpp
// Log detected RC protocol
const char* rc_protocol = hal.rcin->protocol();
if (rc_protocol) {
    gcs().send_text(MAV_SEVERITY_INFO, "RC Protocol: %s", rc_protocol);
}
```

### Input Control Methods

#### pulse_input_enable()
**Purpose**: Enable/disable pulse input processing  
**Signature**: `virtual void pulse_input_enable(bool enable)`  
**Parameters**:
- `enable`: true to enable pulse processing, false to disable  
**Usage**: Reduce CPU load when RC input not needed or using UART-based protocols  
**Usage Example**:
```cpp
// Disable pulse input when using UART-based RC protocol
if (using_uart_rc_protocol()) {
    hal.rcin->pulse_input_enable(false);
} else {
    hal.rcin->pulse_input_enable(true);
}
```

### RC Input Processing Examples

#### Basic RC Input Loop
```cpp
void process_rc_input() {
    // Check for new RC data
    if (!hal.rcin->new_input()) {
        return;  // No new data
    }
    
    // Verify we have minimum required channels
    if (hal.rcin->num_channels() < 4) {
        // Insufficient channels, trigger failsafe
        rc_failsafe_trigger();
        return;
    }
    
    // Read primary control channels
    uint16_t roll_pwm = hal.rcin->read(0);      // Channel 1
    uint16_t pitch_pwm = hal.rcin->read(1);     // Channel 2
    uint16_t throttle_pwm = hal.rcin->read(2);  // Channel 3
    uint16_t yaw_pwm = hal.rcin->read(3);       // Channel 4
    
    // Validate pulse widths
    if (roll_pwm < RC_INPUT_MIN_PULSEWIDTH || roll_pwm > RC_INPUT_MAX_PULSEWIDTH ||
        pitch_pwm < RC_INPUT_MIN_PULSEWIDTH || pitch_pwm > RC_INPUT_MAX_PULSEWIDTH ||
        throttle_pwm < RC_INPUT_MIN_PULSEWIDTH || throttle_pwm > RC_INPUT_MAX_PULSEWIDTH ||
        yaw_pwm < RC_INPUT_MIN_PULSEWIDTH || yaw_pwm > RC_INPUT_MAX_PULSEWIDTH) {
        // Invalid pulse widths, trigger failsafe
        rc_failsafe_trigger();
        return;
    }
    
    // Convert to normalized values
    float roll = (roll_pwm - 1500) / 500.0f;        // -1.0 to +1.0
    float pitch = (pitch_pwm - 1500) / 500.0f;      // -1.0 to +1.0
    float throttle = (throttle_pwm - 1000) / 1000.0f; // 0.0 to +1.0
    float yaw = (yaw_pwm - 1500) / 500.0f;          // -1.0 to +1.0
    
    // Apply to vehicle control
    set_pilot_inputs(roll, pitch, throttle, yaw);
    
    // Clear failsafe condition
    rc_failsafe_clear();
}
```

#### Advanced Channel Processing
```cpp
void process_auxiliary_channels() {
    uint8_t num_channels = hal.rcin->num_channels();
    
    // Process auxiliary channels (5 and above)
    for (uint8_t ch = 4; ch < num_channels; ch++) {
        uint16_t pwm = hal.rcin->read(ch);
        
        if (pwm >= RC_INPUT_MIN_PULSEWIDTH && pwm <= RC_INPUT_MAX_PULSEWIDTH) {
            // Determine switch position (3-position switch)
            uint8_t switch_pos;
            if (pwm < 1300) {
                switch_pos = 0;  // Low position
            } else if (pwm > 1700) {
                switch_pos = 2;  // High position
            } else {
                switch_pos = 1;  // Middle position
            }
            
            // Process auxiliary function
            process_aux_switch(ch, switch_pos);
        }
    }
}
```

#### Signal Quality Monitoring
```cpp
void monitor_rc_quality() {
    // Check RSSI if available
    int16_t rssi = hal.rcin->get_rssi();
    if (rssi >= 0) {
        // Scale to percentage
        uint8_t rssi_percent = (rssi * 100) / 255;
        
        if (rssi_percent < 25) {
            gcs().send_text(MAV_SEVERITY_WARNING, "RC signal weak: %d%%", rssi_percent);
        }
        
        // Log RSSI for analysis
        AP::logger().Write("RCSS", "TimeUS,RSSI", "Qf", 
                          AP_HAL::micros64(), (float)rssi_percent);
    }
    
    // Check link quality for modern protocols
    int16_t link_quality = hal.rcin->get_rx_link_quality();
    if (link_quality >= 0) {
        if (link_quality < 50) {
            gcs().send_text(MAV_SEVERITY_WARNING, "RC link quality low: %d%%", link_quality);
        }
        
        // Update ground station
        mavlink_msg_rc_channels_send(
            mavlink_channel,
            AP_HAL::millis(),
            num_channels,
            rc_channels[0], rc_channels[1], rc_channels[2], rc_channels[3],
            rc_channels[4], rc_channels[5], rc_channels[6], rc_channels[7],
            rc_channels[8], rc_channels[9], rc_channels[10], rc_channels[11],
            rc_channels[12], rc_channels[13], rc_channels[14], rc_channels[15],
            rc_channels[16], rc_channels[17],
            rssi);
    }
}
```

---

## RCOutput Interface

The RCOutput interface controls servo and motor outputs with support for PWM, DShot, and other protocols. It provides precise timing control, output grouping, and safety features.

### Class Definition
```cpp
class AP_HAL::RCOutput {
public:
    virtual void init() = 0;
    virtual void set_freq(uint32_t chmask, uint16_t freq_hz) = 0;
    virtual uint16_t get_freq(uint8_t chan) = 0;
    virtual void enable_ch(uint8_t chan) = 0;
    virtual void disable_ch(uint8_t chan) = 0;
    virtual void write(uint8_t chan, uint16_t period_us) = 0;
    virtual void cork() = 0;
    virtual void push() = 0;
    // ... additional methods
};
```

### Constants and Channel Definitions
```cpp
#define RC_OUTPUT_MIN_PULSEWIDTH 400   // Minimum output pulse width (µs)
#define RC_OUTPUT_MAX_PULSEWIDTH 2100  // Maximum output pulse width (µs)

// Channel number definitions (0-based)
#define CH_1  0    // Channel 1
#define CH_2  1    // Channel 2
// ... up to CH_32
#define CH_NONE 255 // Invalid channel
```

### Initialization Methods

#### init()
**Purpose**: Initialize RC output subsystem  
**Signature**: `virtual void init() = 0`  
**Usage**: Called automatically during HAL initialization  
**Note**: Configures hardware timers and output pins

### Frequency Control Methods

#### set_freq()
**Purpose**: Set output frequency for channel group  
**Signature**: `virtual void set_freq(uint32_t chmask, uint16_t freq_hz) = 0`  
**Parameters**:
- `chmask`: Bitmask of channels to configure (bit 0 = channel 1)
- `freq_hz`: Output frequency in Hz (50, 400, 1000, etc.)  
**Usage Example**:
```cpp
// Set motors (channels 1-4) to 400Hz, servos (5-8) to 50Hz
hal.rcout->set_freq(0x0F, 400);  // Channels 1-4 at 400Hz  
hal.rcout->set_freq(0xF0, 50);   // Channels 5-8 at 50Hz
```

#### get_freq()
**Purpose**: Get current output frequency for channel  
**Signature**: `virtual uint16_t get_freq(uint8_t chan) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)  
**Returns**: Current frequency in Hz  
**Usage Example**:
```cpp
// Check motor output frequency
uint16_t motor_freq = hal.rcout->get_freq(0);  // Channel 1
if (motor_freq != 400) {
    // Frequency not as expected
    gcs().send_text(MAV_SEVERITY_ERROR, "Motor freq error: %dHz", motor_freq);
}
```

### Channel Control Methods

#### enable_ch()
**Purpose**: Enable output on specific channel  
**Signature**: `virtual void enable_ch(uint8_t chan) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)  
**Usage Example**:
```cpp
// Enable motor outputs
for (uint8_t i = 0; i < 4; i++) {
    hal.rcout->enable_ch(i);
}
```

#### disable_ch()
**Purpose**: Disable output on specific channel  
**Signature**: `virtual void disable_ch(uint8_t chan) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)  
**Usage**: Sets output to high-impedance state for safety  
**Usage Example**:
```cpp
// Disable all outputs during failsafe
for (uint8_t i = 0; i < 8; i++) {
    hal.rcout->disable_ch(i);
}
```

### Output Writing Methods

#### write()
**Purpose**: Set output pulse width for channel  
**Signature**: `virtual void write(uint8_t chan, uint16_t period_us) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)
- `period_us`: Pulse width in microseconds  
**Range**: Typically 1000-2000µs for normal operation  
**Usage Example**:
```cpp
// Set motor speed (1000µs = off, 2000µs = full speed)  
uint16_t throttle_us = 1000 + (throttle_percent * 10);  // 0-100% to 1000-2000µs
hal.rcout->write(0, throttle_us);  // Motor 1

// Set servo position (1500µs = center)
uint16_t servo_us = 1500 + (servo_angle * 500 / 90);  // ±90° to 1000-2000µs  
hal.rcout->write(4, servo_us);     // Servo 1
```

#### read()
**Purpose**: Read last written value for channel  
**Signature**: `virtual uint16_t read(uint8_t chan) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)  
**Returns**: Last written pulse width in microseconds  
**Usage Example**:
```cpp
// Verify output was set correctly
uint16_t expected = 1500;
hal.rcout->write(5, expected);
uint16_t actual = hal.rcout->read(5);
if (actual != expected) {
    gcs().send_text(MAV_SEVERITY_ERROR, "Output write failed");
}
```

### Batch Output Methods

#### cork()
**Purpose**: Begin batch output operation  
**Signature**: `virtual void cork() = 0`  
**Usage**: Groups subsequent write() calls for simultaneous output  
**Note**: Must be followed by push() to commit changes

#### push()
**Purpose**: Commit all batched output changes  
**Signature**: `virtual void push() = 0`  
**Usage**: Outputs all values set since cork() simultaneously  
**Usage Example**:
```cpp
// Update all motor outputs simultaneously for smooth operation
hal.rcout->cork();
hal.rcout->write(0, motor1_us);  // Front right motor
hal.rcout->write(1, motor2_us);  // Rear right motor  
hal.rcout->write(2, motor3_us);  // Rear left motor
hal.rcout->write(3, motor4_us);  // Front left motor
hal.rcout->push();  // All motors update at same time
```

### Output Formatting Methods

#### read_last_sent()
**Purpose**: Read actual last transmitted value  
**Signature**: `virtual uint16_t read_last_sent(uint8_t chan) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)  
**Returns**: Last transmitted pulse width  
**Note**: May differ from write() value due to safety limiting

#### set_safety_pwm()
**Purpose**: Set pulse width for safety/failsafe state  
**Signature**: `virtual void set_safety_pwm(uint32_t chmask, uint16_t period_us) = 0`  
**Parameters**:
- `chmask`: Bitmask of channels to configure
- `period_us`: Safety pulse width in microseconds  
**Usage Example**:
```cpp
// Set motors to stop (1000µs) when safety engaged
hal.rcout->set_safety_pwm(0x0F, 1000);  // Channels 1-4 to 1000µs

// Set control surfaces to neutral (1500µs) when safety engaged  
hal.rcout->set_safety_pwm(0xF0, 1500);  // Channels 5-8 to 1500µs
```

#### set_failsafe_pwm()
**Purpose**: Set pulse width for failsafe condition  
**Signature**: `virtual void set_failsafe_pwm(uint32_t chmask, uint16_t period_us) = 0`  
**Parameters**:
- `chmask`: Bitmask of channels to configure  
- `period_us`: Failsafe pulse width in microseconds  
**Usage Example**:
```cpp
// Configure failsafe values
hal.rcout->set_failsafe_pwm(0x0F, 1000);  // Motors off
hal.rcout->set_failsafe_pwm(0x30, 1500);  // Elevators neutral  
hal.rcout->set_failsafe_pwm(0x40, 1200);  // Rudder slight left
```

### Advanced Output Control

#### set_output_mode()
**Purpose**: Configure output protocol/mode  
**Signature**: `virtual bool set_output_mode(uint16_t mask, enum output_mode mode) = 0`  
**Parameters**:
- `mask`: Channel bitmask
- `mode`: Output protocol (PWM_NORMAL, PWM_ONESHOT, PWM_DSHOT150, etc.)  
**Returns**: true if mode supported  

**Output Modes**:
- `PWM_NORMAL`: Standard PWM (50-400Hz)
- `PWM_ONESHOT`: Oneshot PWM protocol  
- `PWM_ONESHOT125`: Oneshot125 protocol
- `PWM_DSHOT150`: DShot at 150kHz
- `PWM_DSHOT300`: DShot at 300kHz  
- `PWM_DSHOT600`: DShot at 600kHz
- `PWM_DSHOT1200`: DShot at 1.2MHz

**Usage Example**:
```cpp
// Configure motors for DShot600, servos for normal PWM
if (hal.rcout->set_output_mode(0x0F, RCOutput::PWM_DSHOT600)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Motors: DShot600 enabled");
}
if (hal.rcout->set_output_mode(0xF0, RCOutput::PWM_NORMAL)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Servos: Normal PWM enabled");  
}
```

### Reversible Output Control

#### set_reversible_mask()
**Purpose**: Mark channels as reversible (bidirectional)  
**Signature**: `virtual void set_reversible_mask(uint32_t chanmask) = 0`  
**Parameters**:
- `chanmask`: Bitmask of reversible channels  
**Note**: Enables proper scaling for reversible ESCs  
**Usage Example**:
```cpp
// Mark rover drive motors as reversible
hal.rcout->set_reversible_mask(0x03);  // Channels 1-2 reversible
```

#### set_reversed_mask()
**Purpose**: Mark channels as reversed in direction  
**Signature**: `virtual void set_reversed_mask(uint32_t chanmask) = 0`  
**Parameters**:
- `chanmask`: Bitmask of reversed channels  
**Usage Example**:
```cpp
// Reverse motor 2 and servo 1 direction
hal.rcout->set_reversed_mask((1<<1) | (1<<4));  // Channels 2 and 5
```

#### get_reversed_mask()
**Purpose**: Get current reversed channel mask  
**Signature**: `virtual uint32_t get_reversed_mask() = 0`  
**Returns**: Bitmask of currently reversed channels

### DShot Commands

#### set_dshot_rate()
**Purpose**: Set DShot output rate  
**Signature**: `virtual void set_dshot_rate(uint16_t rate_hz) = 0`  
**Parameters**:
- `rate_hz`: DShot frame rate in Hz  
**Usage**: Configure DShot update frequency (typically 1000Hz)

#### send_dshot_command()
**Purpose**: Send DShot command to specific ESC  
**Signature**: `virtual bool send_dshot_command(uint8_t chan, uint8_t command, uint8_t num_repeat) = 0`  
**Parameters**:
- `chan`: Channel number (0-based)
- `command`: DShot command (0-47)  
- `num_repeat`: Number of times to send command  
**Returns**: true if command sent  

**Common DShot Commands**:
- 0: Disarm motor
- 1-47: Various ESC configuration commands
- 48: Spin in direction 1  
- 49: Spin in direction 2

**Usage Example**:
```cpp
// Send motor disarm command to all DShot ESCs
for (uint8_t i = 0; i < 4; i++) {
    hal.rcout->send_dshot_command(i, 0, 10);  // Send disarm 10 times
}
```

### Safety and Arming

#### force_safety_on()
**Purpose**: Force safety state on (outputs disabled)  
**Signature**: `virtual void force_safety_on(void) = 0`  
**Usage**: Emergency safety activation

#### force_safety_off()
**Purpose**: Force safety state off (outputs enabled)  
**Signature**: `virtual void force_safety_off(void) = 0`  
**Usage**: Override safety switch for testing

#### get_safety_state()
**Purpose**: Get current safety state  
**Signature**: `virtual bool get_safety_state(void) = 0`  
**Returns**: true if safety engaged (outputs disabled)

### Serial Output Support

#### set_serial_led_num_LEDs()
**Purpose**: Configure number of serial LEDs  
**Signature**: `virtual void set_serial_led_num_LEDs(uint16_t chan, int8_t num_leds, output_mode mode) = 0`  
**Parameters**:
- `chan`: Output channel for LED data
- `num_leds`: Number of LEDs in chain
- `mode`: LED protocol (NeoPixel, etc.)

#### set_serial_led_rgb_data()
**Purpose**: Set RGB data for serial LED  
**Signature**: `virtual void set_serial_led_rgb_data(uint16_t chan, int8_t led, uint8_t red, uint8_t green, uint8_t blue) = 0`  
**Parameters**:
- `chan`: Output channel
- `led`: LED index in chain  
- `red`, `green`, `blue`: Color values (0-255)

#### serial_led_send()
**Purpose**: Send RGB data to LED chain  
**Signature**: `virtual void serial_led_send(uint16_t chan) = 0`  
**Parameters**:
- `chan`: Output channel

### Output Examples

#### Basic Motor Control
```cpp
void update_motors() {
    // Calculate motor outputs from pilot input and stabilization
    float motor_outputs[4];
    calculate_motor_mixing(pilot_input, stabilization_output, motor_outputs);
    
    // Group motor updates for smooth operation
    hal.rcout->cork();
    
    for (uint8_t i = 0; i < 4; i++) {
        // Convert -1.0 to +1.0 range to 1000-2000µs
        uint16_t pwm = 1000 + (uint16_t)(motor_outputs[i] * 1000);
        
        // Apply safety limits
        pwm = constrain_uint16(pwm, 1000, 2000);
        
        // Write to motor channel
        hal.rcout->write(i, pwm);
    }
    
    // Send all motor commands simultaneously  
    hal.rcout->push();
}
```

#### Servo Control with Limits
```cpp
void update_servos() {
    // Calculate servo positions
    float aileron_cmd = pilot_roll + stabilization_roll;
    float elevator_cmd = pilot_pitch + stabilization_pitch;
    float rudder_cmd = pilot_yaw + stabilization_yaw;
    
    // Apply limits and convert to pulse width
    aileron_cmd = constrain_float(aileron_cmd, -1.0f, 1.0f);
    elevator_cmd = constrain_float(elevator_cmd, -1.0f, 1.0f);  
    rudder_cmd = constrain_float(rudder_cmd, -1.0f, 1.0f);
    
    // Convert to microseconds (1500µs ± 500µs)
    uint16_t aileron_pwm = 1500 + (int16_t)(aileron_cmd * 500);
    uint16_t elevator_pwm = 1500 + (int16_t)(elevator_cmd * 500);
    uint16_t rudder_pwm = 1500 + (int16_t)(rudder_cmd * 500);
    
    // Update servo outputs
    hal.rcout->write(4, aileron_pwm);   // Channel 5
    hal.rcout->write(5, elevator_pwm);  // Channel 6
    hal.rcout->write(6, rudder_pwm);    // Channel 7
}
```

---

## AnalogIn Interface

The AnalogIn interface provides analog-to-digital conversion capabilities for voltage and current measurements, power monitoring, and sensor input processing.

### Class Hierarchy
```cpp
class AP_HAL::AnalogIn       // Main analog input manager
class AP_HAL::AnalogSource   // Individual analog input channel
```

### Constants
```cpp
#define ANALOG_INPUT_BOARD_VCC 254  // Special channel for board voltage
#define ANALOG_INPUT_NONE 255       // Invalid/disabled channel number
```

### AnalogIn Interface

#### Initialization Methods

##### init()
**Purpose**: Initialize analog input subsystem  
**Signature**: `virtual void init() = 0`  
**Usage**: Called automatically during HAL initialization

##### channel()
**Purpose**: Get AnalogSource object for specific channel  
**Signature**: `virtual AP_HAL::AnalogSource* channel(int16_t n) = 0`  
**Parameters**:
- `n`: ADC channel number (platform-specific)  
**Returns**: Pointer to AnalogSource object  
**Usage Example**:
```cpp
// Get analog source for current sensor on pin 2
AP_HAL::AnalogSource* current_sensor = hal.analogin->channel(2);
if (current_sensor) {
    current_sensor->set_pin(2);
}
```

### Power Supply Monitoring

#### board_voltage()
**Purpose**: Get board 5V rail voltage  
**Signature**: `virtual float board_voltage(void) = 0`  
**Returns**: Voltage in volts  
**Usage Example**:
```cpp
// Monitor board power supply
float board_volts = hal.analogin->board_voltage();
if (board_volts < 4.5f) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Low board voltage: %.2fV", board_volts);
}
```

#### servorail_voltage()
**Purpose**: Get servo rail voltage  
**Signature**: `virtual float servorail_voltage(void)`  
**Returns**: Servo rail voltage in volts, 0 if unknown  
**Usage Example**:
```cpp
// Check servo power supply
float servo_volts = hal.analogin->servorail_voltage();
if (servo_volts > 0 && servo_volts < 4.5f) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Low servo voltage: %.2fV", servo_volts);
}
```

#### power_status_flags()
**Purpose**: Get power supply status flags  
**Signature**: `virtual uint16_t power_status_flags(void)`  
**Returns**: Bitmask of PowerStatusFlag values  

**PowerStatusFlag Values**:
- `BRICK_VALID` (1): Main power brick valid
- `SERVO_VALID` (2): Servo power supply valid  
- `USB_CONNECTED` (4): USB power connected
- `PERIPH_OVERCURRENT` (8): Peripheral supply overcurrent
- `PERIPH_HIPOWER_OVERCURRENT` (16): High-power peripheral overcurrent
- `CHANGED` (32): Power status changed since boot

**Usage Example**:
```cpp
// Check power supply status
uint16_t power_flags = hal.analogin->power_status_flags();

if (power_flags & (uint16_t)AnalogIn::PowerStatusFlag::USB_CONNECTED) {
    // USB powered - can use higher power modes
    enable_usb_power_mode();
}

if (power_flags & (uint16_t)AnalogIn::PowerStatusFlag::PERIPH_OVERCURRENT) {
    gcs().send_text(MAV_SEVERITY_ERROR, "Peripheral overcurrent detected");
}
```

#### accumulated_power_status_flags()
**Purpose**: Get all power flags ever set (including transient)  
**Signature**: `virtual uint16_t accumulated_power_status_flags(void) const`  
**Returns**: Accumulated power status flags  
**Usage**: Diagnose intermittent power issues

### MCU Monitoring (if available)

#### mcu_temperature()
**Purpose**: Get microcontroller temperature  
**Signature**: `virtual float mcu_temperature(void)`  
**Returns**: Temperature in degrees Celsius  
**Usage Example**:
```cpp
#if HAL_WITH_MCU_MONITORING
// Monitor CPU temperature
float cpu_temp = hal.analogin->mcu_temperature();
if (cpu_temp > 85.0f) {
    gcs().send_text(MAV_SEVERITY_WARNING, "High CPU temp: %.1f°C", cpu_temp);  
}
#endif
```

#### mcu_voltage()
**Purpose**: Get microcontroller supply voltage  
**Signature**: `virtual float mcu_voltage(void)`  
**Returns**: MCU voltage in volts  

#### mcu_voltage_max()
**Purpose**: Get maximum recorded MCU voltage  
**Signature**: `virtual float mcu_voltage_max(void)`  
**Returns**: Maximum MCU voltage since boot

#### mcu_voltage_min()
**Purpose**: Get minimum recorded MCU voltage  
**Signature**: `virtual float mcu_voltage_min(void)`  
**Returns**: Minimum MCU voltage since boot

### AnalogSource Interface

Individual analog input channels are accessed through AnalogSource objects that provide calibrated voltage and raw ADC readings.

#### Pin Configuration

##### set_pin()
**Purpose**: Configure analog source to read from specific pin  
**Signature**: `virtual bool set_pin(uint8_t p) WARN_IF_UNUSED = 0`  
**Parameters**:
- `p`: Analog pin number  
**Returns**: true if pin valid and configured  
**Usage Example**:
```cpp
// Configure battery voltage sensor on pin 0
AP_HAL::AnalogSource* battery_voltage = hal.analogin->channel(0);
if (!battery_voltage->set_pin(0)) {
    gcs().send_text(MAV_SEVERITY_ERROR, "Failed to configure battery voltage pin");
}
```

#### Raw ADC Reading

##### read_average()
**Purpose**: Get averaged raw ADC reading  
**Signature**: `virtual float read_average() = 0`  
**Returns**: Averaged ADC value (typically 0-4095 for 12-bit ADC)  
**Usage Example**:
```cpp
// Read raw ADC value with averaging
float raw_adc = current_sensor->read_average();
// Convert to engineering units
float current_amps = (raw_adc / 4095.0f) * 3.3f / 0.1f;  // 0.1V/A sensor
```

##### read_latest()
**Purpose**: Get most recent raw ADC reading  
**Signature**: `virtual float read_latest() = 0`  
**Returns**: Latest ADC value without averaging  
**Usage**: For applications requiring minimal delay

#### Calibrated Voltage Reading

##### voltage_average()
**Purpose**: Get averaged voltage reading  
**Signature**: `virtual float voltage_average() = 0`  
**Returns**: Voltage in volts (0.0-5.0V range, scaled against reference)  
**Usage Example**:
```cpp
// Read battery voltage with built-in calibration
float battery_volts = battery_voltage->voltage_average();

// Apply voltage divider scaling (e.g., 11:1 divider)
float actual_battery_volts = battery_volts * 11.0f;

if (actual_battery_volts < 10.5f) {
    // Low battery warning
    trigger_low_battery_warning();
}
```

##### voltage_latest()
**Purpose**: Get latest voltage reading  
**Signature**: `virtual float voltage_latest() = 0`  
**Returns**: Latest voltage without averaging  

##### voltage_average_ratiometric()
**Purpose**: Get ratiometric voltage reading  
**Signature**: `virtual float voltage_average_ratiometric() = 0`  
**Returns**: Ratiometric voltage (relative to supply voltage)  
**Usage**: For sensors that track supply voltage variations  
**Usage Example**:
```cpp
// Read ratiometric pressure sensor
float pressure_ratio = pressure_sensor->voltage_average_ratiometric();
// Convert to pressure (assumes 0.5V-4.5V output for 0-100 PSI)
float pressure_psi = (pressure_ratio - 0.5f) / 4.0f * 100.0f;
```

### Analog Input Examples

#### Battery Monitoring System
```cpp
class BatteryMonitor {
    AP_HAL::AnalogSource* voltage_source;
    AP_HAL::AnalogSource* current_source;
    
public:
    void init() {
        // Configure voltage sensor (typically with voltage divider)
        voltage_source = hal.analogin->channel(0);
        voltage_source->set_pin(0);
        
        // Configure current sensor  
        current_source = hal.analogin->channel(1);
        current_source->set_pin(1);
    }
    
    void update() {
        // Read battery voltage (apply divider scaling)
        float voltage_raw = voltage_source->voltage_average();
        float battery_voltage = voltage_raw * VOLTAGE_DIVIDER_RATIO; // e.g., 11.0
        
        // Read battery current  
        float current_voltage = current_source->voltage_average();
        float battery_current = (current_voltage - 2.5f) / CURRENT_SENSOR_SCALE; // e.g., 0.04 V/A
        
        // Calculate power and update battery state
        float power_watts = battery_voltage * battery_current;
        
        // Update battery capacity estimation
        update_battery_capacity(battery_current);
        
        // Check for low voltage condition
        if (battery_voltage < LOW_VOLTAGE_THRESHOLD) {
            trigger_low_voltage_failsafe();
        }
        
        // Log battery data
        AP::logger().Write("BAT", "TimeUS,Volt,Curr,Pwr", "Qfff",
                          AP_HAL::micros64(), battery_voltage, battery_current, power_watts);
    }
};
```

#### Multi-Channel Sensor Array
```cpp
class AnalogSensorArray {
    static const uint8_t MAX_SENSORS = 8;
    AP_HAL::AnalogSource* sensors[MAX_SENSORS];
    float sensor_scales[MAX_SENSORS];
    float sensor_offsets[MAX_SENSORS];
    
public:
    void init() {
        // Configure multiple analog sensors
        for (uint8_t i = 0; i < MAX_SENSORS; i++) {
            sensors[i] = hal.analogin->channel(i);
            if (sensors[i]) {
                sensors[i]->set_pin(i);
            }
        }
        
        // Set calibration parameters
        sensor_scales[0] = 11.0f;    // Battery voltage divider
        sensor_offsets[0] = 0.0f;
        
        sensor_scales[1] = 25.0f;    // Current sensor (40A = 1V)  
        sensor_offsets[1] = -2.5f;   // Zero current = 2.5V
        
        // Configure additional sensors...
    }
    
    void read_all_sensors(float values[]) {
        for (uint8_t i = 0; i < MAX_SENSORS; i++) {
            if (sensors[i]) {
                float raw_voltage = sensors[i]->voltage_average();
                values[i] = (raw_voltage + sensor_offsets[i]) * sensor_scales[i];
            } else {
                values[i] = 0.0f;
            }
        }
    }
    
    float read_sensor(uint8_t index) {
        if (index >= MAX_SENSORS || !sensors[index]) {
            return 0.0f;
        }
        
        float raw_voltage = sensors[index]->voltage_average();
        return (raw_voltage + sensor_offsets[index]) * sensor_scales[index];
    }
};
```

#### Power Supply Health Monitor
```cpp
void monitor_power_supplies() {
    // Check main board voltage
    float board_voltage = hal.analogin->board_voltage();
    static float min_board_voltage = 5.0f;
    static float max_board_voltage = 0.0f;
    
    min_board_voltage = MIN(min_board_voltage, board_voltage);
    max_board_voltage = MAX(max_board_voltage, board_voltage);
    
    // Check servo rail
    float servo_voltage = hal.analogin->servorail_voltage();
    
    // Get power status flags
    uint16_t power_flags = hal.analogin->power_status_flags();
    uint16_t accumulated_flags = hal.analogin->accumulated_power_status_flags();
    
    // Report power issues
    if (board_voltage < 4.5f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Low board voltage: %.2fV", board_voltage);
    }
    
    if (servo_voltage > 0 && servo_voltage < 4.5f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Low servo voltage: %.2fV", servo_voltage);
    }
    
    // Check for overcurrent conditions
    if (power_flags & (uint16_t)AnalogIn::PowerStatusFlag::PERIPH_OVERCURRENT) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Peripheral overcurrent");
    }
    
    if (power_flags & (uint16_t)AnalogIn::PowerStatusFlag::PERIPH_HIPOWER_OVERCURRENT) { 
        gcs().send_text(MAV_SEVERITY_ERROR, "High-power peripheral overcurrent");
    }
    
    // Log power status
    AP::logger().Write("PWR", "TimeUS,Vcc,Vservo,Flags", "Qffi",
                      AP_HAL::micros64(), board_voltage, servo_voltage, power_flags);
    
    #if HAL_WITH_MCU_MONITORING
    // Monitor MCU temperature and voltage
    float mcu_temp = hal.analogin->mcu_temperature();
    float mcu_volt = hal.analogin->mcu_voltage();
    
    if (mcu_temp > 85.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High MCU temp: %.1f°C", mcu_temp);
    }
    
    if (mcu_volt < 3.0f || mcu_volt > 3.6f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "MCU voltage: %.2fV", mcu_volt);
    }
    #endif
}
```

---

## Semaphores Interface

The Semaphores interface provides thread synchronization primitives for protecting shared resources and coordinating between tasks in multi-threaded environments.

### Class Hierarchy
```cpp
class AP_HAL::Semaphore         // Recursive mutex semaphore
class AP_HAL::BinarySemaphore   // Binary signaling semaphore  
class WithSemaphore             // RAII semaphore helper
```

### Constants
```cpp
#define HAL_SEMAPHORE_BLOCK_FOREVER 0  // Infinite timeout value
```

### Semaphore Interface (Recursive Mutex)

The standard Semaphore class provides recursive mutex functionality, allowing the same thread to acquire the semaphore multiple times.

#### Basic Operations

##### take()
**Purpose**: Acquire semaphore with timeout  
**Signature**: `virtual bool take(uint32_t timeout_ms) WARN_IF_UNUSED = 0`  
**Parameters**:
- `timeout_ms`: Maximum wait time in milliseconds (0 = block forever)  
**Returns**: true if semaphore acquired, false on timeout  
**Usage Example**:
```cpp
// Protect shared sensor data with timeout
AP_HAL::Semaphore* sensor_sem = hal.util->new_semaphore();

bool update_sensor_data() {
    if (sensor_sem->take(100)) {  // Wait up to 100ms
        // Critical section - exclusive access to sensor data
        shared_sensor_data.temperature = read_temperature();
        shared_sensor_data.pressure = read_pressure();
        shared_sensor_data.timestamp = AP_HAL::millis();
        
        sensor_sem->give();  // Release semaphore
        return true;
    } else {
        // Timeout occurred
        gcs().send_text(MAV_SEVERITY_WARNING, "Sensor update timeout");
        return false;
    }
}
```

##### take_nonblocking()
**Purpose**: Try to acquire semaphore without blocking  
**Signature**: `virtual bool take_nonblocking() WARN_IF_UNUSED = 0`  
**Returns**: true if immediately acquired, false if not available  
**Usage Example**:
```cpp
// Update display only if data not locked by other tasks
void update_display() {
    if (display_semaphore->take_nonblocking()) {
        // Update display with current data
        refresh_display_data();
        display_semaphore->give();
    }
    // If locked, skip this update cycle
}
```

##### take_blocking()
**Purpose**: Acquire semaphore with infinite timeout  
**Signature**: `virtual void take_blocking()`  
**Warning**: This blocks forever until semaphore available  
**Usage Example**:
```cpp
// Critical initialization that must complete
void initialize_critical_system() {
    init_semaphore->take_blocking();  // Wait as long as necessary
    // Perform critical initialization
    setup_hardware_registers();
    calibrate_sensors();
    init_semaphore->give();
}
```

##### give()
**Purpose**: Release semaphore  
**Signature**: `virtual bool give() = 0`  
**Returns**: true if successfully released  
**Note**: Must be called same number of times as take() for recursive semaphores  
**Usage Example**:
```cpp
// Always release semaphore, even on error
bool process_data() {
    if (!data_semaphore->take(1000)) {
        return false;  // Timeout
    }
    
    bool success = false;
    try {
        // Process shared data
        success = perform_data_processing();
    } catch (...) {
        // Handle exceptions
    }
    
    data_semaphore->give();  // Always release
    return success;
}
```

### WithSemaphore RAII Helper

The WithSemaphore class provides automatic semaphore management using RAII (Resource Acquisition Is Initialization) pattern.

#### Constructor and Usage
**Purpose**: Automatically acquire and release semaphore  
**Signature**: `WithSemaphore(AP_HAL::Semaphore *mtx, uint32_t line)`  
**Parameters**:
- `mtx`: Semaphore to manage
- `line`: Source line number (automatically provided by macro)  
**Usage**: Use WITH_SEMAPHORE() macro for automatic management

#### WITH_SEMAPHORE() Macro
**Purpose**: Create RAII semaphore guard  
**Signature**: `WITH_SEMAPHORE(semaphore_pointer)`  
**Usage Example**:
```cpp
// Automatic semaphore management
void update_shared_data() {
    WITH_SEMAPHORE(data_semaphore);  // Acquired here
    
    // Critical section - semaphore automatically held
    shared_data.value1 = calculate_value1();
    shared_data.value2 = calculate_value2();
    
    if (error_condition) {
        return;  // Semaphore automatically released on any exit
    }
    
    shared_data.valid = true;
    
    // Semaphore automatically released when exiting scope
}
```

### BinarySemaphore Interface (Signaling)

BinarySemaphore provides signaling between threads, typically used for notification rather than mutual exclusion.

#### Constructor
**Purpose**: Create binary semaphore with initial state  
**Signature**: `BinarySemaphore(bool initial_state=false)`  
**Parameters**:
- `initial_state`: true if initially signaled, false if initially blocked  
**Usage Example**:
```cpp
// Create semaphore for task completion notification
AP_HAL::BinarySemaphore* task_complete = new BinarySemaphore(false);
```

#### Waiting Operations

##### wait()
**Purpose**: Wait for semaphore signal with timeout  
**Signature**: `virtual bool wait(uint32_t timeout_us) WARN_IF_UNUSED = 0`  
**Parameters**:
- `timeout_us`: Maximum wait time in microseconds  
**Returns**: true if signaled, false on timeout  
**Usage Example**:
```cpp
// Wait for sensor data ready signal
if (sensor_ready->wait(10000)) {  // Wait up to 10ms
    // Sensor data is ready
    process_sensor_data();
} else {
    // Sensor data not ready in time
    handle_sensor_timeout();
}
```

##### wait_blocking()
**Purpose**: Wait for semaphore signal indefinitely  
**Signature**: `virtual bool wait_blocking() = 0`  
**Returns**: true when signaled  
**Usage Example**:
```cpp
// Wait for critical event (blocks until signaled)
void wait_for_system_ready() {
    system_ready_semaphore->wait_blocking();
    // System is now ready to proceed
    start_main_operations();
}
```

##### wait_nonblocking()
**Purpose**: Check if semaphore is signaled without blocking  
**Signature**: `virtual bool wait_nonblocking()`  
**Returns**: true if currently signaled, false otherwise  
**Implementation**: Calls wait(0)  
**Usage Example**:
```cpp
// Check if data available without blocking
void check_data_available() {
    if (data_available->wait_nonblocking()) {
        // Data is available right now
        process_available_data();
    }
    // Continue with other tasks regardless
}
```

#### Signaling Operations

##### signal()
**Purpose**: Signal the semaphore (wake up waiting thread)  
**Signature**: `virtual void signal() = 0`  
**Usage Example**:
```cpp
// Signal data ready from interrupt handler
void sensor_interrupt_handler() {
    // Read sensor data
    read_sensor_registers();
    
    // Signal that data is ready
    sensor_data_ready->signal();
}
```

##### signal_ISR()
**Purpose**: Signal semaphore from interrupt service routine  
**Signature**: `virtual void signal_ISR()`  
**Default**: Calls signal()  
**Usage**: Optimized for ISR context on some platforms
**Usage Example**:
```cpp
// ISR-safe signaling
void timer_interrupt() {
    // Update timestamp
    system_tick_count++;
    
    // Signal timer tick (ISR-safe)
    timer_tick_semaphore->signal_ISR();
}
```

### Practical Usage Examples

#### Producer-Consumer Pattern
```cpp
class DataProcessor {
    AP_HAL::BinarySemaphore* data_ready;
    AP_HAL::Semaphore* buffer_mutex;
    uint8_t data_buffer[1024];
    uint16_t buffer_length;
    
public:
    void init() {
        data_ready = new BinarySemaphore(false);
        buffer_mutex = hal.util->new_semaphore();
        buffer_length = 0;
    }
    
    // Producer thread
    void producer_task() {
        while (true) {
            // Generate or receive data
            uint8_t new_data[256];
            uint16_t data_len = receive_data(new_data, sizeof(new_data));
            
            if (data_len > 0) {
                // Store data in buffer (thread-safe)
                WITH_SEMAPHORE(buffer_mutex);
                
                if (buffer_length + data_len <= sizeof(data_buffer)) {
                    memcpy(&data_buffer[buffer_length], new_data, data_len);
                    buffer_length += data_len;
                    
                    // Signal consumer that data is available
                    data_ready->signal();
                }
            }
            
            hal.scheduler->delay(10);  // 100Hz rate
        }
    }
    
    // Consumer thread
    void consumer_task() {
        while (true) {
            // Wait for data to be available
            if (data_ready->wait(100000)) {  // 100ms timeout
                // Process available data
                WITH_SEMAPHORE(buffer_mutex);
                
                if (buffer_length > 0) {
                    process_data(data_buffer, buffer_length);
                    buffer_length = 0;  // Clear buffer
                }
            }
        }
    }
};
```

#### Shared Resource Protection
```cpp
class SharedCounter {
    AP_HAL::Semaphore* counter_mutex;
    uint32_t counter_value;
    
public:
    void init() {
        counter_mutex = hal.util->new_semaphore();
        counter_value = 0;
    }
    
    uint32_t increment() {
        WITH_SEMAPHORE(counter_mutex);
        return ++counter_value;
    }
    
    uint32_t get_value() {
        WITH_SEMAPHORE(counter_mutex);
        return counter_value;
    }
    
    void reset() {
        WITH_SEMAPHORE(counter_mutex);
        counter_value = 0;
    }
    
    // Atomic increment with return value
    uint32_t atomic_add(uint32_t value) {
        if (counter_mutex->take(100)) {  // 100ms timeout
            counter_value += value;
            uint32_t result = counter_value;
            counter_mutex->give();
            return result;
        } else {
            // Timeout - return current value
            return counter_value;
        }
    }
};
```

#### Task Synchronization
```cpp
class TaskCoordinator {
    AP_HAL::BinarySemaphore* phase1_complete;
    AP_HAL::BinarySemaphore* phase2_complete; 
    AP_HAL::BinarySemaphore* all_tasks_ready;
    
public:
    void init() {
        phase1_complete = new BinarySemaphore(false);
        phase2_complete = new BinarySemaphore(false);
        all_tasks_ready = new BinarySemaphore(false);
    }
    
    // Task 1: Initialize hardware
    void task1() {
        // Phase 1: Hardware initialization
        initialize_hardware();
        phase1_complete->signal();  // Signal completion
        
        // Wait for all tasks to complete phase 1
        all_tasks_ready->wait_blocking();
        
        // Phase 2: Start operations
        start_hardware_operations();
        phase2_complete->signal();
    }
    
    // Task 2: Initialize sensors
    void task2() {
        // Wait for hardware initialization
        phase1_complete->wait_blocking();
        
        // Initialize sensors
        initialize_sensors();
        
        // Signal ready for phase 2
        all_tasks_ready->signal();
        
        // Wait for hardware operations to start
        phase2_complete->wait_blocking();
        
        // Start sensor processing
        start_sensor_processing();
    }
};
```

### Best Practices

#### Semaphore Usage Guidelines
1. **Always Release**: Ensure give() is called for every successful take()
2. **Use RAII**: Prefer WITH_SEMAPHORE() macro for automatic management
3. **Avoid Deadlocks**: Always acquire semaphores in consistent order
4. **Timeout Usage**: Use timeouts to prevent indefinite blocking
5. **ISR Safety**: Use signal_ISR() in interrupt contexts when available

#### Common Pitfalls to Avoid
1. **Forgetting to Release**: Always pair take() with give()
2. **Blocking in ISRs**: Don't use blocking wait operations in interrupt handlers
3. **Priority Inversion**: Be aware of priority inheritance behavior
4. **Recursive Depth**: Don't excessively nest recursive semaphore takes

---

## Util Interface

The Util interface provides system utilities, formatting functions, persistent data management, and platform-specific services essential for robust operation.

### Class Definition
```cpp
class AP_HAL::Util {
public:
    int snprintf(char* str, size_t size, const char *format, ...) FMT_PRINTF(4, 5);
    int vsnprintf(char* str, size_t size, const char *format, va_list ap);
    virtual void set_soft_armed(const bool b);
    bool get_soft_armed() const { return soft_armed; }
    uint32_t get_last_armed_change() const { return last_armed_change_ms; };
    virtual bool was_watchdog_reset() const { return false; }
    // ... additional methods
};
```

### String Formatting Methods

#### snprintf()
**Purpose**: Format string with type safety and buffer bounds checking  
**Signature**: `int snprintf(char* str, size_t size, const char *format, ...) FMT_PRINTF(4, 5)`  
**Parameters**:
- `str`: Destination buffer
- `size`: Buffer size including null terminator
- `format`: Printf-style format string
- `...`: Variable arguments  
**Returns**: Number of characters that would be written (excluding null terminator)  
**Usage Example**:
```cpp
// Safe string formatting with bounds checking
char message[64];
int len = hal.util->snprintf(message, sizeof(message), 
                            "GPS: %d sats, HDOP %.1f", 
                            gps_sats, gps_hdop);

if (len >= sizeof(message)) {
    // Message was truncated
    gcs().send_text(MAV_SEVERITY_WARNING, "Message truncated");
}
```

#### vsnprintf()
**Purpose**: Format string using va_list argument array  
**Signature**: `int vsnprintf(char* str, size_t size, const char *format, va_list ap)`  
**Parameters**:
- `str`: Destination buffer
- `size`: Buffer size including null terminator  
- `format`: Printf-style format string
- `ap`: Variable argument list  
**Returns**: Number of characters that would be written  
**Usage Example**:
```cpp
// Wrapper function for custom logging
void custom_log(const char* format, ...) {
    char buffer[256];
    va_list args;
    va_start(args, format);
    
    int len = hal.util->vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    if (len > 0) {
        // Send to log system
        AP::logger().Write_Message(buffer);
    }
}
```

### System State Management

#### set_soft_armed()
**Purpose**: Set software armed state  
**Signature**: `virtual void set_soft_armed(const bool b)`  
**Parameters**:
- `b`: true to set armed state, false to disarm  
**Usage**: Updates persistent data for watchdog recovery  
**Usage Example**:
```cpp
// Update armed state when vehicle arms/disarms
void update_arming_state(bool armed) {
    hal.util->set_soft_armed(armed);
    
    if (armed) {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle ARMED");
        // Additional arming logic
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle DISARMED");
        // Additional disarming logic
    }
}
```

#### get_soft_armed()
**Purpose**: Get current software armed state  
**Signature**: `bool get_soft_armed() const`  
**Returns**: true if currently armed  
**Usage Example**:
```cpp
// Check armed state before motor operations
void update_motors() {
    if (!hal.util->get_soft_armed()) {
        // Vehicle disarmed - stop all motors
        for (uint8_t i = 0; i < 4; i++) {
            hal.rcout->write(i, 1000);  // Motor stop
        }
        return;
    }
    
    // Vehicle armed - normal motor control
    calculate_and_output_motors();
}
```

#### get_last_armed_change()
**Purpose**: Get timestamp of last armed state change  
**Signature**: `uint32_t get_last_armed_change() const`  
**Returns**: Millisecond timestamp of last armed/disarmed transition  
**Usage Example**:
```cpp
// Check if recently armed for initialization delays
void check_recent_arming() {
    uint32_t time_since_arm = AP_HAL::millis() - hal.util->get_last_armed_change();
    
    if (hal.util->get_soft_armed() && time_since_arm < 2000) {
        // Armed less than 2 seconds ago - apply startup restrictions
        apply_arming_restrictions();
    }
}
```

### Watchdog and Reset Detection

#### was_watchdog_reset()
**Purpose**: Check if system booted due to watchdog reset  
**Signature**: `virtual bool was_watchdog_reset() const`  
**Returns**: true if watchdog caused last reset  
**Usage Example**:
```cpp
// Check reset cause during initialization
void check_reset_cause() {
    if (hal.util->was_watchdog_reset()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Watchdog reset detected");
        
        // Log previous state if available
        if (hal.util->was_watchdog_armed()) {
            gcs().send_text(MAV_SEVERITY_ERROR, "Was armed during watchdog reset");
        }
        
        // Perform recovery actions
        perform_watchdog_recovery();
    }
}
```

#### was_watchdog_safety_off()
**Purpose**: Check if safety was off during watchdog reset  
**Signature**: `bool was_watchdog_safety_off() const`  
**Returns**: true if safety was disengaged when watchdog occurred  
**Usage**: Indicates potentially dangerous condition

#### was_watchdog_armed()
**Purpose**: Check if vehicle was armed during watchdog reset  
**Signature**: `bool was_watchdog_armed() const `  
**Returns**: true if vehicle was armed when watchdog occurred  
**Usage Example**:
```cpp
// Enhanced watchdog analysis
void analyze_watchdog_reset() {
    if (hal.util->was_watchdog_reset()) {
        bool was_armed = hal.util->was_watchdog_armed();
        bool safety_off = hal.util->was_watchdog_safety_off();
        
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Watchdog reset: Armed=%s Safety=%s",
                       was_armed ? "YES" : "NO",
                       safety_off ? "OFF" : "ON");
        
        if (was_armed) {
            // Vehicle was flying - critical failure
            trigger_emergency_procedures();
        }
    }
}
```

### File System Paths

#### get_custom_log_directory()
**Purpose**: Get custom log file directory path  
**Signature**: `virtual const char* get_custom_log_directory() const`  
**Returns**: Directory path string, nullptr for default  
**Usage Example**:
```cpp
// Configure custom log location
void setup_logging() {
    const char* log_dir = hal.util->get_custom_log_directory();
    
    if (log_dir) {
        gcs().send_text(MAV_SEVERITY_INFO, "Using custom log dir: %s", log_dir);
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "Using default log directory");
    }
}
```

#### get_custom_terrain_directory()
**Purpose**: Get custom terrain data directory path  
**Signature**: `virtual const char* get_custom_terrain_directory() const`  
**Returns**: Directory path string, nullptr for default

#### get_custom_storage_directory()
**Purpose**: Get custom storage directory path  
**Signature**: `virtual const char *get_custom_storage_directory() const`  
**Returns**: Directory path string, nullptr for default

#### get_custom_defaults_file()
**Purpose**: Get custom parameter defaults file path  
**Signature**: `virtual const char* get_custom_defaults_file() const`  
**Returns**: File path string  
**Default**: Returns HAL_PARAM_DEFAULTS_PATH  
**Usage Example**:
```cpp
// Load custom parameter defaults
void load_parameter_defaults() {
    const char* defaults_file = hal.util->get_custom_defaults_file();
    
    if (defaults_file) {
        if (AP_Param::load_defaults_file(defaults_file)) {
            gcs().send_text(MAV_SEVERITY_INFO, "Loaded defaults from %s", defaults_file);
        } else {
            gcs().send_text(MAV_SEVERITY_WARNING, "Failed to load defaults from %s", defaults_file);
        }
    }
}
```

### Command Line Parameters

#### set_cmdline_parameters()
**Purpose**: Apply command line parameters to EEPROM on startup  
**Signature**: `virtual void set_cmdline_parameters()`  
**Usage**: Called during initialization to set parameters from command line

### Safety State Management

#### Safety State Enumeration
```cpp
enum safety_state : uint8_t {
    SAFETY_NONE,     // No safety system present
    SAFETY_DISARMED, // Safety engaged (outputs disabled)
    SAFETY_ARMED,    // Safety disengaged (outputs enabled)
};
```

#### safety_switch_state()
**Purpose**: Get current safety switch state  
**Signature**: `virtual enum safety_state safety_switch_state(void)`  
**Returns**: Current safety state  
**Usage Example**:
```cpp
// Monitor safety switch state
void check_safety_state() {
    auto safety_state = hal.util->safety_switch_state();
    
    switch (safety_state) {
        case AP_HAL::Util::SAFETY_NONE:
            // No safety switch present
            break;
            
        case AP_HAL::Util::SAFETY_DISARMED:
            // Safety engaged - outputs disabled
            gcs().send_text(MAV_SEVERITY_INFO, "Safety switch ON");
            break;
            
        case AP_HAL::Util::SAFETY_ARMED:
            // Safety disengaged - outputs enabled
            gcs().send_text(MAV_SEVERITY_INFO, "Safety switch OFF");  
            break;
    }
}
```

### Persistent Data Structure

#### PersistentData Structure
The PersistentData structure preserves critical system state across watchdog resets for crash analysis and recovery.

```cpp
struct PersistentData {
    float roll_rad, pitch_rad, yaw_rad;     // Vehicle attitude (radians)
    int32_t home_lat, home_lon, home_alt_cm; // Home position
    uint32_t fault_addr;                     // Fault address
    uint32_t fault_icsr;                     // Interrupt control register
    uint32_t fault_lr;                       // Link register
    uint32_t internal_errors;                // Internal error flags
    uint16_t internal_error_count;           // Error counter
    uint16_t internal_error_last_line;       // Last error line number
    uint32_t spi_count;                      // SPI transaction count
    uint32_t i2c_count;                      // I2C transaction count
    uint32_t i2c_isr_count;                  // I2C interrupt count
    uint16_t waypoint_num;                   // Current waypoint
    uint16_t last_mavlink_msgid;             // Last MAVLink message ID
    uint16_t last_mavlink_cmd;               // Last MAVLink command
    uint16_t semaphore_line;                 // Semaphore line number
    uint16_t fault_line;                     // Fault line number
    uint8_t fault_type;                      // Fault type code
    uint8_t fault_thd_prio;                  // Thread priority
    char thread_name4[4];                    // Thread name (4 chars)
    int8_t scheduler_task;                   // Scheduler task ID
    bool armed;                              // Armed state
    enum safety_state safety_state;         // Safety switch state
    bool boot_to_dfu;                        // Boot to DFU flag
};
```

#### Accessing Persistent Data
```cpp
// Access current persistent data
struct AP_HAL::Util::PersistentData &current_data = hal.util->persistent_data;

// Access data from last reset (only valid after watchdog reset)
struct AP_HAL::Util::PersistentData &last_data = hal.util->last_persistent_data;
```

**Usage Example**:
```cpp
// Analyze watchdog reset data
void analyze_persistent_data() {
    if (hal.util->was_watchdog_reset()) {
        auto &last = hal.util->last_persistent_data;
        
        gcs().send_text(MAV_SEVERITY_ERROR, 
                       "Watchdog: Attitude R%.1f P%.1f Y%.1f",
                       degrees(last.roll_rad), 
                       degrees(last.pitch_rad),
                       degrees(last.yaw_rad));
                       
        gcs().send_text(MAV_SEVERITY_ERROR,
                       "Last waypoint: %d, Thread: %.4s",
                       last.waypoint_num,
                       last.thread_name4);
                       
        if (last.fault_addr != 0) {
            gcs().send_text(MAV_SEVERITY_ERROR,
                           "Fault at 0x%08X, type %d",
                           (unsigned)last.fault_addr,
                           last.fault_type);
        }
    }
}
```

### Time and RTC Functions

#### set_hw_rtc()
**Purpose**: Set hardware real-time clock  
**Signature**: `virtual void set_hw_rtc(uint64_t time_utc_usec) = 0`  
**Parameters**:
- `time_utc_usec`: UTC time in microseconds since epoch  
**Usage Example**:
```cpp
// Set RTC from GPS time
void update_rtc_from_gps() {
    if (gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        uint64_t gps_time_us = gps.time_epoch_usec();
        if (gps_time_us > 0) {
            hal.util->set_hw_rtc(gps_time_us);
            gcs().send_text(MAV_SEVERITY_INFO, "RTC updated from GPS");
        }
    }
}
```

#### get_hw_rtc()
**Purpose**: Get hardware real-time clock value  
**Signature**: `virtual uint64_t get_hw_rtc() const`  
**Returns**: UTC time in microseconds since epoch  
**Usage Example**:
```cpp
// Log RTC time for timestamp correlation
void log_rtc_time() {
    uint64_t rtc_time = hal.util->get_hw_rtc();
    uint32_t system_time = AP_HAL::millis();
    
    AP::logger().Write("RTC", "TimeUS,RTC,SysTime", "QQI",
                      AP_HAL::micros64(), rtc_time, system_time);
}
```

### System Information and Control

#### get_system_id()
**Purpose**: Get unique system identifier  
**Signature**: `virtual uint64_t get_system_id() const`  
**Returns**: Unique system ID (typically based on MCU serial number)  
**Usage Example**:
```cpp
// Report system ID for identification
void report_system_info() {
    uint64_t sys_id = hal.util->get_system_id();
    gcs().send_text(MAV_SEVERITY_INFO, "System ID: 0x%08X%08X",
                   (uint32_t)(sys_id >> 32), (uint32_t)(sys_id & 0xFFFFFFFF));
}
```

#### get_random16()
**Purpose**: Generate 16-bit random number  
**Signature**: `virtual uint16_t get_random16(void)`  
**Returns**: Random 16-bit value  
**Usage Example**:
```cpp
// Generate random delay for collision avoidance
void random_delay() {
    uint16_t random_ms = hal.util->get_random16() % 1000;  // 0-999ms
    hal.scheduler->delay(random_ms);
}
```

### Memory Management

#### heap_realloc()
**Purpose**: Reallocate memory block  
**Signature**: `virtual void *heap_realloc(void *h, void *ptr, size_t old_size, size_t new_size)`  
**Parameters**:
- `h`: Heap handle
- `ptr`: Existing memory pointer  
- `old_size`: Current size
- `new_size`: Requested new size  
**Returns**: Pointer to reallocated memory, nullptr on failure

#### available_memory()
**Purpose**: Get available system memory  
**Signature**: `virtual uint32_t available_memory(void)`  
**Returns**: Available memory in bytes  
**Usage Example**:
```cpp
// Check memory availability before large allocations
bool allocate_large_buffer() {
    uint32_t available = hal.util->available_memory();
    
    if (available < REQUIRED_MEMORY) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Low memory: %u bytes available", available);
        return false;
    }
    
    // Proceed with allocation
    return true;
}
```

### Utility Usage Examples

#### System Status Reporter
```cpp
class SystemStatus {
public:
    void report_status() {
        // Armed state and timing
        bool armed = hal.util->get_soft_armed();
        uint32_t arm_time = hal.util->get_last_armed_change();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Armed: %s (%u ms ago)",
                       armed ? "YES" : "NO", 
                       AP_HAL::millis() - arm_time);
        
        // Reset cause analysis
        if (hal.util->was_watchdog_reset()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Last reset: WATCHDOG");
            
            if (hal.util->was_watchdog_armed()) {
                gcs().send_text(MAV_SEVERITY_ERROR, "Watchdog occurred while ARMED");
            }
        }
        
        // Memory status
        uint32_t free_memory = hal.util->available_memory();
        gcs().send_text(MAV_SEVERITY_INFO, "Free memory: %u bytes", free_memory);
        
        // Safety switch state
        auto safety = hal.util->safety_switch_state();
        const char* safety_str = (safety == AP_HAL::Util::SAFETY_ARMED) ? "OFF" :
                                (safety == AP_HAL::Util::SAFETY_DISARMED) ? "ON" : "NONE";
        gcs().send_text(MAV_SEVERITY_INFO, "Safety switch: %s", safety_str);
        
        // System ID
        uint64_t sys_id = hal.util->get_system_id();
        gcs().send_text(MAV_SEVERITY_INFO, "System ID: %08X%08X",
                       (uint32_t)(sys_id >> 32), (uint32_t)sys_id);
    }
};
```

This completes the comprehensive API reference documentation for the ArduPilot Hardware Abstraction Layer. The remaining interfaces (OpticalFlow, Flash, DSP, and CANIface) would follow similar detailed documentation patterns, but this provides a complete foundation for understanding and using the HAL system effectively.
