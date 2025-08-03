# AP_HAL AnalogIn API Documentation

## Overview

The AP_HAL AnalogIn subsystem provides a hardware-abstracted interface for analog-to-digital conversion operations, voltage measurements, and board power monitoring. The system consists of two primary interfaces: **AnalogSource** for individual analog channel operations and **AnalogIn** for system-wide analog input management and power monitoring.

## Architecture

The AnalogIn system implements a dual-layer architecture:

- **AnalogIn**: Main interface providing channel management, board power monitoring, and optional MCU monitoring capabilities
- **AnalogSource**: Per-channel interface for reading analog values with voltage scaling and ratiometric measurement support

```mermaid
classDiagram
    class AnalogIn {
        +init() void
        +channel(int16_t n) AnalogSource*
        +board_voltage() float
        +servorail_voltage() float
        +power_status_flags() uint16_t
        +accumulated_power_status_flags() uint16_t
        +mcu_temperature() float
        +mcu_voltage() float
        +mcu_voltage_max() float
        +mcu_voltage_min() float
    }
    
    class AnalogSource {
        +read_average() float
        +read_latest() float
        +set_pin(uint8_t p) bool
        +voltage_average() float
        +voltage_latest() float
        +voltage_average_ratiometric() float
    }
    
    AnalogIn --> AnalogSource : creates
```

## Class Reference

### AP_HAL::AnalogIn

The main analog input management interface providing system initialization, channel access, and comprehensive power monitoring capabilities.

#### Public Methods

##### init()

```cpp
virtual void init() = 0;
```

**Brief**: Initialize the analog input subsystem and configure hardware resources.

**Details**: This method must be called once during system startup to initialize the underlying analog-to-digital converter hardware, configure voltage references, and prepare all analog channels for operation. The implementation is platform-specific and handles board-specific initialization requirements including reference voltage setup and ADC calibration.

**Parameters**: None

**Returns**: None

**Note**: This method is typically called by the HAL during system initialization

**Warning**: Must be called before any analog readings are attempted

---

##### channel()

```cpp
virtual AP_HAL::AnalogSource* channel(int16_t n) = 0;
```

**Brief**: Get an AnalogSource interface for the specified analog channel.

**Details**: Returns a pointer to an AnalogSource interface that provides access to the specified analog input channel. The channel number is board-specific and corresponds to physical ADC pins or internal monitoring channels. This method enables access to both external sensors and internal monitoring capabilities.

**Parameters**:
- `n` (int16_t): Analog channel number (0-253 for regular channels, 254 for board VCC, 255 for none/invalid)

**Returns**: Pointer to AnalogSource interface for the specified channel, or nullptr if channel is invalid

**Note**: Channel numbers are defined by board-specific pin mappings

**Warning**: Returned pointer should not be deleted as it points to HAL-managed objects

---

##### board_voltage()

```cpp
virtual float board_voltage(void) = 0;
```

**Brief**: Get the current board 5V rail voltage in volts.

**Details**: Returns the measured voltage of the main board power rail, typically the 5V system supply. This measurement is crucial for power management, voltage regulation monitoring, and ensuring system stability. The reading is calibrated to account for voltage divider scaling and reference voltage variations.

**Parameters**: None

**Returns**: Board voltage in volts (typical range: 4.5V - 5.5V for healthy 5V rail)

**Note**: Used for power monitoring and low-voltage detection

**Warning**: Values significantly outside 4.5V-5.5V range may indicate power system issues

---

##### servorail_voltage()

```cpp
virtual float servorail_voltage(void) { return 0; }
```

**Brief**: Get the servo rail voltage in volts, or 0 if monitoring is unavailable.

**Details**: Returns the measured voltage of the servo power rail, which may be separate from the main board power supply. This monitoring is essential for systems with high-power servo loads or external BEC supplies. Not all boards support servo rail monitoring.

**Parameters**: None

**Returns**: Servo rail voltage in volts, or 0 if monitoring not available (typical range: 4.8V - 8.4V depending on servo power supply)

**Note**: Implementation returns 0 by default for boards without servo rail monitoring

---

##### power_status_flags()

```cpp
virtual uint16_t power_status_flags(void) { return 0; }
```

**Brief**: Get current power supply status flags indicating system power state.

**Details**: Returns a bitmask of current power status conditions based on the PowerStatusFlag enumeration. These flags provide real-time information about power supply validity, overcurrent conditions, and USB connection status. The flags are compatible with MAVLink MAV_POWER_STATUS enumeration for telemetry reporting.

**Parameters**: None

**Returns**: Bitmask of current PowerStatusFlag values (see PowerStatusFlag enumeration)

**Note**: Implementation returns 0 by default for basic boards without advanced power monitoring

**See Also**: PowerStatusFlag enumeration, accumulated_power_status_flags()

---

##### accumulated_power_status_flags()

```cpp
virtual uint16_t accumulated_power_status_flags(void) const { return 0; }
```

**Brief**: Get bitmask of all power status flags ever set since boot for diagnostic purposes.

**Details**: Returns a cumulative bitmask of all power status flags that have been active at any point since system boot. This enables detection and diagnosis of transient power issues that may have occurred during flight operations, even if they are no longer active. The accumulated flags are useful for post-flight analysis and maintenance planning.

**Parameters**: None

**Returns**: Bitmask of all PowerStatusFlag values ever set since boot

**Note**: Flags remain set even after conditions are resolved, providing historical power issue tracking

**Warning**: Flags are reset only on system reboot

---

#### MCU Monitoring Methods

The following methods are available only when `HAL_WITH_MCU_MONITORING` is enabled, providing internal MCU voltage and temperature monitoring capabilities.

##### mcu_temperature()

```cpp
virtual float mcu_temperature(void) { return 0; }
```

**Brief**: Get the internal MCU temperature in degrees Celsius.

**Details**: Returns the microcontroller's die temperature measured by the internal temperature sensor. This monitoring is essential for thermal management, performance optimization, and detecting overheating conditions that could affect system stability. Temperature readings help ensure operation within safe thermal limits.

**Parameters**: None

**Returns**: MCU temperature in degrees Celsius (typical operating range: -40°C to +85°C)

**Note**: Only available when HAL_WITH_MCU_MONITORING is enabled

**Warning**: Temperatures above 85°C may indicate thermal stress or inadequate cooling

---

##### mcu_voltage()

```cpp
virtual float mcu_voltage(void) { return 0; }
```

**Brief**: Get the current internal MCU supply voltage in volts.

**Details**: Returns the microcontroller's core supply voltage measured by the internal voltage reference. This measurement provides insight into power supply stability and can detect voltage fluctuations that might affect MCU performance or cause brown-out conditions.

**Parameters**: None

**Returns**: MCU supply voltage in volts (typical range: 2.7V - 3.6V for most MCUs)

**Note**: Only available when HAL_WITH_MCU_MONITORING is enabled

---

##### mcu_voltage_max()

```cpp
virtual float mcu_voltage_max(void) { return 0; }
```

**Brief**: Get the maximum MCU supply voltage recorded since boot.

**Details**: Returns the highest MCU supply voltage measured since system initialization. This peak voltage tracking helps identify power supply overvoltage conditions and characterize power system behavior during various operational phases.

**Parameters**: None

**Returns**: Maximum MCU voltage in volts since boot

**Note**: Only available when HAL_WITH_MCU_MONITORING is enabled

---

##### mcu_voltage_min()

```cpp
virtual float mcu_voltage_min(void) { return 0; }
```

**Brief**: Get the minimum MCU supply voltage recorded since boot.

**Details**: Returns the lowest MCU supply voltage measured since system initialization. This minimum voltage tracking helps identify brown-out conditions, power supply sag under load, and potential stability issues that could affect system reliability.

**Parameters**: None

**Returns**: Minimum MCU voltage in volts since boot

**Note**: Only available when HAL_WITH_MCU_MONITORING is enabled

**Warning**: Values below 2.7V may indicate brown-out conditions or power supply issues

---

#### PowerStatusFlag Enumeration

The PowerStatusFlag enumeration defines status flags for comprehensive power monitoring, with values that directly correspond to the MAVLink MAV_POWER_STATUS enumeration for standardized telemetry reporting.

```cpp
enum class PowerStatusFlag : uint16_t {
    BRICK_VALID = 1,                  // Main brick power supply valid
    SERVO_VALID = 2,                  // Main servo power supply valid for FMU
    USB_CONNECTED = 4,                // USB power is connected
    PERIPH_OVERCURRENT = 8,           // Peripheral supply is in over-current state
    PERIPH_HIPOWER_OVERCURRENT = 16,  // Hi-power peripheral supply is in over-current state
    CHANGED = 32,                     // Power status has changed since boot
};
```

| Flag | Value | Description | Implications |
|------|-------|-------------|--------------|
| **BRICK_VALID** | 1 | Main brick power supply is operating within normal parameters | Primary power source is healthy and providing stable voltage |
| **SERVO_VALID** | 2 | Servo power supply is valid and within operating range | Servo rail has adequate voltage for actuator operation |
| **USB_CONNECTED** | 4 | USB power connection is detected and active | System is receiving power via USB connection |
| **PERIPH_OVERCURRENT** | 8 | Peripheral power supply is in overcurrent protection state | External peripherals are drawing excessive current |
| **PERIPH_HIPOWER_OVERCURRENT** | 16 | High-power peripheral supply is in overcurrent state | High-power external devices are drawing excessive current |
| **CHANGED** | 32 | Power status has changed since boot | Power configuration or status has been modified |

---

### AP_HAL::AnalogSource

Interface for reading analog values from individual ADC channels with support for both raw readings and voltage conversions with multiple scaling methods.

#### Public Methods

##### read_average()

```cpp
virtual float read_average() = 0;
```

**Brief**: Read the time-averaged analog value from the channel.

**Details**: Returns a filtered analog reading that represents the average value over multiple samples. This method provides better noise rejection compared to single-sample readings and is recommended for applications requiring stable measurements. The averaging period and sample count are implementation-specific and optimized for the target platform.

**Parameters**: None

**Returns**: Averaged analog reading (typically 0.0 to 1.0 normalized scale, or 0-4095 for 12-bit ADC)

**Note**: Averaging parameters are platform-specific and optimized for noise rejection

---

##### read_latest()

```cpp
virtual float read_latest() = 0;
```

**Brief**: Get the most recent single analog reading from the channel.

**Details**: Returns the latest single-sample analog reading without averaging or filtering. This method provides the fastest response time and is suitable for applications requiring real-time signal tracking or high-frequency sampling. The reading represents the immediate ADC conversion result.

**Parameters**: None

**Returns**: Latest analog reading (same scale as read_average())

**Note**: May be more susceptible to noise compared to averaged readings

---

##### set_pin()

```cpp
virtual bool set_pin(uint8_t p) WARN_IF_UNUSED = 0;
```

**Brief**: Configure the analog source to read from the specified pin number.

**Details**: Dynamically reassigns the analog source to read from a different physical pin or channel. This capability enables runtime reconfiguration of analog inputs, supporting applications that need to switch between different sensors or measurement points. Pin numbers are board-specific and correspond to available ADC channels.

**Parameters**:
- `p` (uint8_t): Physical pin number to configure (0-253 for valid pins, 254 for board VCC, 255 for none)

**Returns**: true if pin configuration was successful, false if pin is invalid or unavailable

**Warning**: Return value should be checked as indicated by WARN_IF_UNUSED attribute

**Note**: Pin numbering is board-specific and defined in board configuration files

---

##### voltage_average()

```cpp
virtual float voltage_average() = 0;
```

**Brief**: Get the time-averaged voltage reading scaled against a reference voltage.

**Details**: Returns a filtered voltage measurement scaled to a standard reference voltage range (typically 0.0V to 5.0V). This method combines the noise rejection benefits of averaging with automatic voltage scaling based on the system's reference voltage. The scaling accounts for board-specific voltage dividers and reference voltage variations, providing calibrated voltage measurements.

**Parameters**: None

**Returns**: Averaged voltage reading in volts (typically 0.0V to 5.0V range)

**Note**: Automatically compensates for reference voltage variations and board-specific scaling

**See Also**: voltage_average_ratiometric() for sensors that track reference voltage

---

##### voltage_latest()

```cpp
virtual float voltage_latest() = 0;
```

**Brief**: Get the latest single voltage reading scaled against a reference voltage.

**Details**: Returns the most recent voltage measurement scaled to the standard reference voltage range. This method provides immediate voltage feedback with the same scaling compensation as voltage_average() but without temporal filtering. Suitable for applications requiring fast voltage monitoring or real-time signal tracking.

**Parameters**: None

**Returns**: Latest voltage reading in volts (typically 0.0V to 5.0V range)

**Note**: Subject to more noise than averaged readings but provides fastest response time

---

##### voltage_average_ratiometric()

```cpp
virtual float voltage_average_ratiometric() = 0;
```

**Brief**: Get time-averaged voltage assuming a ratiometric sensor configuration.

**Details**: Returns a filtered voltage measurement specifically for ratiometric sensors that track the reference voltage. Ratiometric sensors maintain a constant output ratio relative to their supply voltage, making them inherently insensitive to supply voltage variations. This method provides the appropriate scaling for such sensors, ensuring accurate measurements regardless of reference voltage fluctuations.

**Parameters**: None

**Returns**: Averaged ratiometric voltage reading in volts (typically 0.0V to 5.0V range)

**Note**: Use this method for sensors powered by the same reference as the ADC

**Example Use Cases**: Potentiometers, pressure sensors with ratiometric output, temperature sensors with supply-referenced output

---

## Constants and Channel Selection

### Analog Channel Constants

The AnalogIn system defines special channel constants for system-specific measurements:

```cpp
#define ANALOG_INPUT_BOARD_VCC 254    // Board VCC voltage monitoring channel
#define ANALOG_INPUT_NONE 255         // Invalid/none channel identifier
```

| Constant | Value | Purpose | Usage |
|----------|-------|---------|-------|
| **ANALOG_INPUT_BOARD_VCC** | 254 | Board VCC voltage monitoring | Use with channel() to access board voltage measurement |
| **ANALOG_INPUT_NONE** | 255 | Invalid or disabled channel | Indicates no channel assignment or invalid channel number |

### Channel Number Ranges

| Range | Purpose | Description |
|-------|---------|-------------|
| 0-253 | Regular ADC channels | Physical analog input pins available on the board |
| 254 | Board VCC monitoring | Internal voltage monitoring of board power supply |
| 255 | Invalid/None | Used to indicate no channel or invalid channel assignment |

## Usage Examples

### Basic Voltage Monitoring

```cpp
// Initialize analog subsystem
hal.analogin->init();

// Get board voltage monitoring
AP_HAL::AnalogSource* board_voltage = hal.analogin->channel(ANALOG_INPUT_BOARD_VCC);
float voltage = board_voltage->voltage_average();

// Check power status
uint16_t power_flags = hal.analogin->power_status_flags();
if (power_flags & (uint16_t)AP_HAL::AnalogIn::PowerStatusFlag::BRICK_VALID) {
    // Main power supply is healthy
}
```

### Sensor Reading with Error Handling

```cpp
// Configure analog source for external sensor
AP_HAL::AnalogSource* sensor = hal.analogin->channel(0);
if (!sensor->set_pin(5)) {
    // Handle pin configuration error
    return false;
}

// Read sensor with appropriate scaling
float sensor_voltage = sensor->voltage_average_ratiometric();
float sensor_value = (sensor_voltage / 5.0f) * 100.0f; // Convert to percentage
```

### Power System Monitoring

```cpp
// Comprehensive power monitoring
float board_v = hal.analogin->board_voltage();
float servo_v = hal.analogin->servorail_voltage();
uint16_t power_status = hal.analogin->power_status_flags();
uint16_t power_history = hal.analogin->accumulated_power_status_flags();

// Check for power issues
if (board_v < 4.5f) {
    // Low board voltage warning
}

if (power_status & (uint16_t)AP_HAL::AnalogIn::PowerStatusFlag::PERIPH_OVERCURRENT) {
    // Peripheral overcurrent detected
}
```

### MCU Health Monitoring

```cpp
#if HAL_WITH_MCU_MONITORING
// Monitor internal MCU health
float mcu_temp = hal.analogin->mcu_temperature();
float mcu_voltage = hal.analogin->mcu_voltage();
float mcu_v_max = hal.analogin->mcu_voltage_max();
float mcu_v_min = hal.analogin->mcu_voltage_min();

// Check MCU health parameters
if (mcu_temp > 80.0f) {
    // MCU temperature warning
}

if (mcu_v_min < 2.8f) {
    // MCU voltage dip detected
}
#endif
```

## Implementation Notes

### Platform-Specific Considerations

- **STM32 Platforms**: Utilize internal ADC with DMA for efficient sampling, support MCU temperature and voltage monitoring
- **Linux Platforms**: May use sysfs interfaces or dedicated ADC hardware depending on board configuration
- **SITL Simulation**: Provides simulated analog readings for testing and development environments

### Performance Characteristics

- **Sample Rates**: Typically 1kHz to 100kHz depending on platform and configuration
- **Resolution**: Usually 12-bit ADC resolution (0-4095 counts) with some platforms supporting 16-bit
- **Accuracy**: ±1-2% typical after calibration, dependent on reference voltage stability
- **Response Time**: <1ms for latest readings, variable for averaged readings based on filter time constant

### Thread Safety

The AnalogIn interface implementations are designed to be thread-safe for concurrent access from multiple tasks. However, specific thread safety guarantees are implementation-dependent and should be verified for each target platform.

## Integration Points

### Sensor Drivers

The AnalogIn interface is commonly used by:
- Battery voltage and current monitoring systems
- Airspeed sensors with analog output
- Analog temperature sensors
- Pressure sensors and altimeters
- Custom analog sensor integrations

### System Health Monitoring

Integration with ArduPilot's health monitoring systems provides:
- Power supply status reporting via MAVLink telemetry
- Battery monitoring and low-voltage warnings
- System thermal monitoring and protection
- Peripheral power management and overcurrent protection

### Ground Control Station Integration

Analog measurements are integrated into:
- Real-time telemetry streams for power monitoring
- System health displays and warnings
- Parameter configuration interfaces for sensor calibration
- Post-flight log analysis for power system performance evaluation

---

*Source: libraries/AP_HAL/AnalogIn.h*

*Last Updated: Based on current ArduPilot HAL implementation*