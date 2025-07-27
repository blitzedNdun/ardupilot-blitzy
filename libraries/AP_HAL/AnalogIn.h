/**
 * @file AnalogIn.h
 * @brief Hardware Abstraction Layer for Analog-to-Digital Converter (ADC) interfaces
 * 
 * @details This header defines the abstract interfaces for analog input functionality
 *          across different hardware platforms in ArduPilot. The HAL provides a unified
 *          API for reading analog voltages from ADC channels, board voltage monitoring,
 *          and power status detection. The abstraction supports both direct voltage
 *          measurements and ratiometric sensor readings with configurable reference
 *          voltages and scaling factors.
 * 
 *          The analog input system consists of two main interfaces:
 *          - AnalogSource: Individual ADC channel management with voltage scaling
 *          - AnalogIn: System-wide analog interface with power monitoring capabilities
 * 
 * @note ADC reference voltages and measurement accuracy vary by hardware platform.
 *       Consult platform-specific documentation for precision specifications.
 * 
 * @warning Voltage measurements assume specific ADC reference voltages. Incorrect
 *          reference voltage configuration can lead to inaccurate readings and
 *          potential system failures in battery monitoring applications.
 */

#pragma once

#include <inttypes.h>

#include "AP_HAL_Namespace.h"
#include "AP_HAL_Boards.h"

/**
 * @brief Abstract interface for individual analog input channel management
 * 
 * @details AnalogSource provides access to a single ADC channel with support for
 *          both raw ADC readings and voltage-scaled measurements. This interface
 *          abstracts the underlying hardware differences between platforms while
 *          maintaining consistent voltage scaling and measurement capabilities.
 * 
 *          The interface supports three measurement modes:
 *          - Raw ADC values: Platform-specific digital counts
 *          - Absolute voltage: Scaled against fixed reference voltage
 *          - Ratiometric voltage: Scaled for sensors powered by reference voltage
 * 
 * @note Measurements are internally filtered to reduce noise and provide stable
 *       readings for control algorithms. The averaging window size is platform-dependent.
 * 
 * @warning Pin assignment changes may require re-initialization of the analog subsystem.
 *          Ensure proper sequencing when switching pin assignments during operation.
 */
class AP_HAL::AnalogSource {
public:
    /**
     * @brief Read filtered average ADC value from the analog channel
     * 
     * @details Returns a filtered average of recent ADC samples to provide stable
     *          readings suitable for control algorithms. The averaging window and
     *          filtering method are platform-specific but typically use a moving
     *          average or low-pass filter to reduce measurement noise.
     * 
     * @return float Averaged ADC reading in platform-specific units (typically 0-4095 for 12-bit ADC)
     * 
     * @note The returned value is in raw ADC counts, not voltage. Use voltage_average()
     *       for calibrated voltage measurements.
     */
    virtual float read_average() = 0;

    /**
     * @brief Read the most recent ADC sample from the analog channel
     * 
     * @details Returns the latest single ADC measurement without filtering or averaging.
     *          This provides the fastest response time but may contain more measurement
     *          noise compared to the averaged reading.
     * 
     * @return float Latest ADC reading in platform-specific units (typically 0-4095 for 12-bit ADC)
     * 
     * @note Use this method when fast response time is more important than measurement
     *       stability, such as for detecting rapid voltage transients.
     */
    virtual float read_latest() = 0;

    /**
     * @brief Configure the physical ADC pin for this analog source
     * 
     * @details Associates this AnalogSource instance with a specific hardware ADC pin.
     *          Pin numbers are platform-specific and defined in board configuration files.
     *          Special pin values include ANALOG_INPUT_BOARD_VCC for board voltage monitoring
     *          and ANALOG_INPUT_NONE to disable the channel.
     * 
     * @param[in] p ADC pin number (0-255, platform-specific mapping)
     * 
     * @return true if pin assignment successful, false if pin invalid or unavailable
     * 
     * @warning Changing pin assignments during operation may cause measurement discontinuities.
     *          Verify pin availability and conflicts before assignment.
     * 
     * @note Pin assignment may fail if the requested pin is already in use by another
     *       subsystem or if the pin number exceeds platform capabilities.
     */
    virtual bool set_pin(uint8_t p) WARN_IF_UNUSED = 0;

    /**
     * @brief Read filtered average voltage with reference voltage scaling
     * 
     * @details Converts averaged ADC readings to voltage using the configured ADC reference
     *          voltage. The measurement is scaled to provide absolute voltage readings
     *          suitable for battery monitoring, sensor interface voltage measurement,
     *          and other applications requiring accurate voltage values.
     * 
     * @return float Averaged voltage measurement in volts (typically 0.0 to 5.0V range)
     * 
     * @note Voltage scaling assumes a fixed ADC reference voltage (typically 3.3V or 5.0V).
     *       The actual measurement range depends on any external voltage dividers
     *       and the ADC reference configuration.
     * 
     * @warning Measurement accuracy depends on ADC reference voltage stability and
     *          external circuitry calibration. Temperature variations may affect precision.
     */
    virtual float voltage_average() = 0;

    /**
     * @brief Read latest voltage measurement with reference voltage scaling
     * 
     * @details Converts the most recent ADC sample to voltage using the configured
     *          ADC reference voltage. Provides the fastest voltage measurement response
     *          time but with potentially higher noise compared to the averaged measurement.
     * 
     * @return float Latest voltage measurement in volts (typically 0.0 to 5.0V range)
     * 
     * @note Use this method for applications requiring fast detection of voltage changes,
     *       such as power supply fault monitoring or transient event detection.
     * 
     * @warning Single-sample measurements may contain significant noise. Consider using
     *          voltage_average() for control algorithms requiring stable measurements.
     */
    virtual float voltage_latest() = 0;

    /**
     * @brief Read filtered average voltage for ratiometric sensors
     * 
     * @details Provides voltage measurements optimized for ratiometric sensors that are
     *          powered by the same reference voltage used for ADC conversion. This method
     *          compensates for reference voltage variations that affect both the sensor
     *          power supply and ADC reference, providing more accurate measurements for
     *          sensors like potentiometers, pressure sensors, and other analog transducers.
     * 
     * @return float Averaged ratiometric voltage measurement in volts (typically 0.0 to 5.0V range)
     * 
     * @note Ratiometric measurements provide better accuracy for sensors powered by the
     *       ADC reference voltage because both the sensor output and ADC reference
     *       scale proportionally with voltage variations.
     * 
     * @warning This method assumes the sensor is powered by the ADC reference voltage.
     *          Using it with sensors that have independent power supplies may result
     *          in incorrect measurements.
     */
    virtual float voltage_average_ratiometric() = 0;
};

/**
 * @brief System-wide analog input interface with power monitoring capabilities
 * 
 * @details AnalogIn manages the complete analog input subsystem including ADC channel
 *          allocation, board power monitoring, and system health reporting. This interface
 *          provides centralized access to all analog measurement capabilities and maintains
 *          power supply status information for flight safety systems.
 * 
 *          Key responsibilities include:
 *          - ADC subsystem initialization and configuration
 *          - AnalogSource channel management and allocation
 *          - Board and servo rail voltage monitoring
 *          - Power supply status flag management
 *          - MCU internal voltage and temperature monitoring (when supported)
 * 
 * @note Power monitoring capabilities vary by hardware platform. Some boards may not
 *       support all voltage measurement features or power status flags.
 * 
 * @warning Power status flags are critical for flight safety. Ensure proper handling
 *          of power failure conditions to prevent vehicle loss or damage.
 */
class AP_HAL::AnalogIn {
public:
    /**
     * @brief Initialize the analog input subsystem
     * 
     * @details Performs platform-specific initialization of the ADC hardware, configures
     *          reference voltages, enables internal voltage monitoring, and prepares
     *          the analog input subsystem for operation. This method must be called
     *          before any analog measurements can be performed.
     * 
     * @note Initialization timing is critical and should occur early in the boot sequence
     *       before other subsystems attempt to use analog inputs.
     */
    virtual void init() = 0;

    /**
     * @brief Get an AnalogSource for the specified ADC channel
     * 
     * @details Allocates and returns an AnalogSource interface for accessing the
     *          specified ADC channel. Channel numbers are platform-specific and
     *          defined in board configuration files. The returned AnalogSource
     *          provides filtered access to the ADC channel with voltage scaling.
     * 
     * @param[in] n ADC channel number (platform-specific, typically 0-15)
     * 
     * @return AP_HAL::AnalogSource* Pointer to AnalogSource interface, or nullptr if channel unavailable
     * 
     * @note Channel availability depends on hardware configuration and pin usage by
     *       other subsystems. Verify the returned pointer before use.
     * 
     * @warning Invalid channel numbers may return nullptr or cause undefined behavior.
     *          Always validate channel numbers against platform specifications.
     */
    virtual AP_HAL::AnalogSource* channel(int16_t n) = 0;

    /**
     * @brief Read main board 5V rail voltage
     * 
     * @details Measures the voltage of the main 5V power supply rail used for board
     *          electronics. This measurement is critical for power supply monitoring
     *          and helps detect power system failures that could affect flight safety.
     *          The measurement typically includes voltage divider scaling to bring
     *          the 5V rail into the ADC measurement range.
     * 
     * @return float Board 5V rail voltage in volts (typically 4.5V to 5.5V for healthy systems)
     * 
     * @note Measurement accuracy depends on voltage divider precision and ADC reference
     *       voltage stability. Typical accuracy is ±2% for properly calibrated systems.
     * 
     * @warning Low board voltage may indicate power supply failure, high power consumption,
     *          or wiring problems. Monitor this value for flight safety decision making.
     */
    virtual float board_voltage(void) = 0;

    /**
     * @brief Read servo rail voltage measurement
     * 
     * @details Measures the voltage of the servo power rail that supplies power to
     *          servos and other actuators. This rail may be separate from the main
     *          board power supply and is critical for actuator operation. Some
     *          flight controllers may not have separate servo rail monitoring.
     * 
     * @return float Servo rail voltage in volts, or 0.0 if measurement unavailable
     * 
     * @note A return value of 0.0 indicates that servo rail voltage monitoring is
     *       not available on this hardware platform, not that the voltage is actually zero.
     * 
     * @warning Low servo rail voltage may prevent proper actuator operation and affect
     *          vehicle control. Monitor this value when available for system health.
     */
    virtual float servorail_voltage(void) { return 0; }

    /**
     * @brief Get current power supply status flags
     * 
     * @details Returns a bitmask of current power supply status conditions based on
     *          the MAVLink MAV_POWER_STATUS enumeration. These flags indicate the
     *          operational state of various power supplies and can be used to detect
     *          power system failures, overcurrent conditions, and USB connection status.
     * 
     * @return uint16_t Bitmask of PowerStatusFlag values indicating current power status
     * 
     * @note Status flags are updated continuously and reflect the current power system
     *       state. Use accumulated_power_status_flags() to detect transient conditions.
     * 
     * @warning Power status flags are essential for flight safety. Implement proper
     *          handling of power failure conditions in flight control systems.
     * 
     * @see PowerStatusFlag enumeration for individual flag definitions
     * @see MAVLink MAV_POWER_STATUS message specification
     */
    virtual uint16_t power_status_flags(void) { return 0; }

    /**
     * @brief Get accumulated power status flags since boot
     * 
     * @details Returns a bitmask of all power status flags that have been set since
     *          system boot, including transient conditions that may no longer be active.
     *          This allows detection and diagnosis of intermittent power problems that
     *          could affect flight safety even if they are not currently present.
     * 
     * @return uint16_t Bitmask of all PowerStatusFlag values ever set since boot
     * 
     * @note Accumulated flags persist until system reset and provide a historical
     *       record of power system events for post-flight analysis and troubleshooting.
     * 
     * @warning Accumulated flags indicating serious power problems should be investigated
     *          even if the current power status appears normal. Intermittent power
     *          issues may indicate impending component failure.
     */
    virtual uint16_t accumulated_power_status_flags(void) const { return 0; }

    /**
     * @brief Power supply status flag enumeration
     * 
     * @details Defines individual power supply status conditions that can be monitored
     *          and reported by the analog input system. These flags correspond directly
     *          to the MAVLink MAV_POWER_STATUS enumeration to ensure compatibility with
     *          ground control stations and telemetry systems.
     * 
     * @note This enumeration maintains 1:1 correspondence with MAVLink's MAV_POWER_STATUS
     *       to ensure protocol compatibility. Do not modify values without updating
     *       the corresponding MAVLink specification.
     * 
     * @warning Power status flags are critical for flight safety. Proper handling of
     *          power failure conditions is essential to prevent vehicle loss.
     */
    enum class PowerStatusFlag : uint16_t {
        /**
         * @brief Main power brick supply is valid and operating normally
         * 
         * @details Indicates that the primary power supply (typically battery through
         *          a power module) is connected, within acceptable voltage range, and
         *          capable of supplying adequate current for system operation. This
         *          flag should be set when the main power supply is healthy.
         */
        BRICK_VALID = 1,

        /**
         * @brief Servo power supply is valid and operating normally  
         * 
         * @details Indicates that the servo power rail is operational and within
         *          acceptable voltage range for powering servos and other actuators.
         *          This flag is critical for ensuring actuator operation and vehicle
         *          control capability. May not be available on all hardware platforms.
         */
        SERVO_VALID = 2,

        /**
         * @brief USB power connection is detected
         * 
         * @details Indicates that USB power is connected and available. This flag
         *          is typically set when the flight controller is connected to a
         *          computer via USB cable, providing power for bench testing and
         *          configuration without requiring main battery power.
         */
        USB_CONNECTED = 4,

        /**
         * @brief Peripheral power supply is in overcurrent protection state
         * 
         * @details Indicates that the peripheral power supply has detected an
         *          overcurrent condition and may have activated protection circuits.
         *          This typically affects sensors, telemetry radios, and other
         *          low-power peripherals. The overcurrent condition should be
         *          investigated and resolved to restore full system functionality.
         */
        PERIPH_OVERCURRENT = 8,

        /**
         * @brief High-power peripheral supply is in overcurrent protection state
         * 
         * @details Indicates that the high-power peripheral supply has detected an
         *          overcurrent condition. This typically affects power-hungry devices
         *          like cameras, gimbals, or companion computers. The overcurrent
         *          condition may cause these devices to shut down or operate improperly.
         */
        PERIPH_HIPOWER_OVERCURRENT = 16,

        /**
         * @brief Power status has changed since system boot
         * 
         * @details Indicates that one or more power status conditions have changed
         *          since the system was powered on. This flag serves as a general
         *          indicator that power system events have occurred and may warrant
         *          investigation, even if the current power status appears normal.
         */
        CHANGED = 32,
    };

#if HAL_WITH_MCU_MONITORING
    /**
     * @brief Read microcontroller internal temperature sensor
     * 
     * @details Provides access to the MCU's internal temperature sensor for thermal
     *          monitoring and performance characterization. The internal temperature
     *          sensor measures the silicon die temperature, which reflects both
     *          ambient temperature and internal power dissipation from CPU activity.
     * 
     * @return float MCU temperature in degrees Celsius, or 0.0 if measurement unavailable
     * 
     * @note Internal temperature sensors typically have ±5°C accuracy and may have
     *       significant offset errors that require calibration for absolute measurements.
     *       Use primarily for relative temperature monitoring and thermal protection.
     * 
     * @warning High MCU temperatures may indicate insufficient cooling, excessive
     *          computational load, or environmental stress. Monitor for thermal
     *          protection and performance optimization.
     */
    virtual float mcu_temperature(void) { return 0; }

    /**
     * @brief Read current microcontroller supply voltage
     * 
     * @details Measures the MCU's core supply voltage using internal voltage monitoring
     *          capabilities. This measurement provides insight into power supply stability
     *          and can help detect voltage droop under load or power supply degradation.
     * 
     * @return float Current MCU supply voltage in volts, or 0.0 if measurement unavailable
     * 
     * @note MCU voltage measurements typically have ±2% accuracy and reflect the
     *       regulated voltage supplied to the microcontroller core, which may differ
     *       from external supply voltages due to onboard regulation.
     * 
     * @warning Significant deviations from nominal MCU voltage may indicate power
     *          supply problems or regulator failure that could affect system reliability.
     */
    virtual float mcu_voltage(void) { return 0; }

    /**
     * @brief Read maximum MCU supply voltage recorded since boot
     * 
     * @details Returns the highest MCU supply voltage measurement recorded since
     *          system initialization. This value helps identify voltage spikes
     *          or transients that may stress the microcontroller or indicate
     *          power supply regulation problems.
     * 
     * @return float Maximum MCU voltage in volts since boot, or 0.0 if monitoring unavailable
     * 
     * @note The maximum voltage value is continuously updated and persists until
     *       system reset, providing a historical record of voltage excursions.
     * 
     * @warning Voltage spikes significantly above nominal values may indicate
     *          power supply regulation failure or electrical noise that could
     *          affect system stability and component longevity.
     */
    virtual float mcu_voltage_max(void) { return 0; }

    /**
     * @brief Read minimum MCU supply voltage recorded since boot
     * 
     * @details Returns the lowest MCU supply voltage measurement recorded since
     *          system initialization. This value helps identify voltage sags
     *          or brownout conditions that may cause system instability or
     *          indicate inadequate power supply capacity.
     * 
     * @return float Minimum MCU voltage in volts since boot, or 0.0 if monitoring unavailable
     * 
     * @note The minimum voltage value is continuously updated and persists until
     *       system reset, providing a historical record of voltage sags that
     *       may have affected system operation.
     * 
     * @warning Voltage sags significantly below nominal values may indicate
     *          insufficient power supply capacity, wiring problems, or impending
     *          component failure that could cause system resets or data corruption.
     */
    virtual float mcu_voltage_min(void) { return 0; }
#endif
};

/**
 * @brief Special ADC pin number for board VCC voltage monitoring
 * 
 * @details This constant defines a special pin number used to access the board's
 *          main power supply voltage measurement through the AnalogSource interface.
 *          When this pin number is used with set_pin(), the AnalogSource will
 *          provide readings from the board voltage monitoring circuit rather than
 *          an external ADC pin.
 * 
 * @note The actual voltage measurement method is platform-specific and may use
 *       internal ADC channels or dedicated voltage monitoring circuits.
 */
#define ANALOG_INPUT_BOARD_VCC 254

/**
 * @brief Special ADC pin number indicating no analog input assignment
 * 
 * @details This constant defines a special pin number used to disable analog
 *          input on an AnalogSource channel. When this pin number is used with
 *          set_pin(), the AnalogSource will be disconnected from any physical
 *          ADC pin and readings will return zero or undefined values.
 * 
 * @note Use this value to explicitly disable analog channels that are not
 *       needed, which may help reduce ADC conversion overhead on some platforms.
 * 
 * @warning AnalogSource readings will be invalid when set to ANALOG_INPUT_NONE.
 *          Ensure proper validation before using readings from disabled channels.
 */
#define ANALOG_INPUT_NONE 255
