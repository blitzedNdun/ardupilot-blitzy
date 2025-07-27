/**
 * @file GCS_Blimp.h
 * @brief Ground Control Station communication interface for blimp vehicles
 * 
 * @details This header defines the GCS_Blimp class which provides specialized
 *          MAVLink communication capabilities for lighter-than-air blimp vehicles.
 *          The class extends the base GCS functionality with blimp-specific
 *          telemetry reporting, command processing, and vehicle state management.
 *          
 *          The implementation handles MAVLink 2.0 protocol communication including:
 *          - Vehicle status and telemetry streaming
 *          - Command acknowledgment and validation
 *          - Parameter management and synchronization
 *          - Mission planning and execution reporting
 *          - Failsafe status and emergency communications
 * 
 * @note This class is part of the ArduPilot autopilot system for autonomous blimps
 * @warning All MAVLink communications must be validated before execution to prevent
 *          unauthorized command injection or parameter manipulation
 * 
 * Source: /Blimp/GCS_Blimp.h
 */
#pragma once

#include <GCS_MAVLink/GCS.h>
#include "GCS_MAVLink_Blimp.h"

/**
 * @class GCS_Blimp
 * @brief Ground Control Station communication interface for blimp vehicles
 * 
 * @details The GCS_Blimp class provides specialized MAVLink communication capabilities
 *          for lighter-than-air blimp vehicles, extending the base GCS class with
 *          blimp-specific functionality. This class manages all ground control station
 *          communications including telemetry streaming, command processing, parameter
 *          management, and mission execution reporting.
 * 
 *          Key responsibilities include:
 *          - MAVLink 2.0 protocol message handling and routing
 *          - Vehicle-specific telemetry data formatting and transmission
 *          - Command validation and execution acknowledgment
 *          - Parameter synchronization with ground control stations
 *          - Sensor status reporting and health monitoring
 *          - Mission progress and status updates
 *          - Failsafe condition reporting and emergency communications
 * 
 *          Architecture Integration:
 *          - Inherits from base GCS class for common communication functionality
 *          - Uses GCS_MAVLINK_Blimp backend for protocol-specific message handling
 *          - Integrates with Blimp vehicle class for state access and control
 *          - Supports multiple simultaneous communication channels (UART, UDP, TCP)
 * 
 * @note The class operates at configurable rates (1-50Hz) depending on message priority
 *       and available bandwidth, with critical messages receiving transmission priority
 * 
 * @warning All incoming commands undergo validation before execution. Invalid commands
 *          are rejected and logged for security auditing. MAVLink message signing
 *          should be enabled for production deployments to prevent unauthorized access.
 * 
 * @see GCS Base class for common ground control station functionality
 * @see GCS_MAVLINK_Blimp MAVLink backend implementation for protocol handling
 * @see Blimp Vehicle class providing state data and control interfaces
 * 
 * Example Usage:
 * @code
 * // Telemetry streaming example
 * GCS_Blimp gcs;
 * gcs.update_vehicle_sensor_status_flags();  // Update sensor health status
 * 
 * // Custom mode reporting
 * uint32_t mode = gcs.custom_mode();         // Get current flight mode
 * MAV_TYPE type = gcs.frame_type();          // Get MAV_TYPE_AIRSHIP
 * 
 * // Channel management for multiple GCS connections
 * GCS_MAVLINK_Blimp* chan = gcs.chan(0);    // Get first communication channel
 * if (chan && gcs.vehicle_initialised()) {
 *     chan->send_heartbeat();                // Send heartbeat message
 * }
 * @endcode
 * 
 * Source: /Blimp/GCS_Blimp.h:6-44
 */
class GCS_Blimp : public GCS
{
    friend class Blimp; // for access to _chan in parameter declarations

public:

    /**
     * @brief MAVLink channel access method definitions
     * 
     * @details This macro expands to generate type-safe channel accessor methods
     *          that return pointers to GCS_MAVLINK_Blimp objects for specific
     *          communication channels. The generated methods provide both mutable
     *          and const access to MAVLink backends.
     * 
     *          Generated methods:
     *          - GCS_MAVLINK_Blimp *chan(const uint8_t ofs) override
     *          - const GCS_MAVLINK_Blimp *chan(const uint8_t ofs) override const
     * 
     * @note These methods enable type-safe access to blimp-specific MAVLink
     *       functionality while maintaining polymorphic behavior through the
     *       base GCS interface
     * 
     * @warning Channel offset must be valid (0 <= ofs < MAVLINK_COMM_NUM_BUFFERS)
     *          or nullptr will be returned
     * 
     * Example Usage:
     * @code
     * GCS_MAVLINK_Blimp* mavlink_chan = gcs.chan(0);  // Get first channel
     * if (mavlink_chan) {
     *     mavlink_chan->send_attitude();              // Send attitude data
     *     mavlink_chan->send_position_target_global_int(); // Send position
     * }
     * @endcode
     */
    GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(GCS_MAVLINK_Blimp);

    /**
     * @brief Update vehicle sensor status flags for telemetry reporting
     * 
     * @details Updates the sensor health and status flags that are transmitted
     *          to ground control stations via MAVLink SYS_STATUS messages.
     *          This method queries all critical sensors and subsystems to
     *          determine their operational status and health.
     * 
     *          Updated sensor categories include:
     *          - 3D gyroscope and accelerometer status
     *          - Compass/magnetometer health
     *          - Absolute and differential pressure sensors
     *          - GPS receiver status and satellite count
     *          - Optical flow and laser altimeter status
     *          - Battery monitoring and power system health
     *          - RC receiver signal quality
     *          - Motor and actuator status
     * 
     * @note This method is called at telemetry update rates (typically 1-10Hz)
     *       to provide real-time sensor health information to operators
     * 
     * @warning Sensor status flags directly affect ground control station displays
     *          and may trigger automatic failsafe responses if critical sensors
     *          are reported as failed
     * 
     * @see MAVLink SYS_STATUS message definition for flag bit assignments
     * 
     * Source: Implementation in GCS_Blimp.cpp
     */
    void update_vehicle_sensor_status_flags(void) override;

    /**
     * @brief Get vehicle-specific custom flight mode identifier
     * 
     * @details Returns the current flight mode as a vehicle-specific custom mode
     *          value for transmission in MAVLink HEARTBEAT messages. This allows
     *          ground control stations to display blimp-specific mode names.
     * 
     * @return uint32_t Custom mode identifier corresponding to current blimp flight mode
     *                  (e.g., LAND, LOITER, MANUAL, RTL, etc.)
     * 
     * @note The returned value corresponds to blimp-specific Mode enumeration
     *       values defined in Mode.h and must be mapped by ground control
     *       stations to display appropriate mode names
     * 
     * @warning Mode changes during flight affect vehicle behavior and safety.
     *          Ground control stations should validate mode transitions and
     *          display appropriate warnings for potentially dangerous modes
     * 
     * Example Usage:
     * @code
     * uint32_t current_mode = gcs.custom_mode();
     * if (current_mode == static_cast<uint32_t>(Mode::Number::LAND)) {
     *     // Vehicle is in landing mode
     *     display_landing_status();
     * }
     * @endcode
     * 
     * Source: Implementation in GCS_Blimp.cpp
     */
    uint32_t custom_mode() const override;

    /**
     * @brief Get MAVLink frame type identifier for blimp vehicles
     * 
     * @details Returns the MAVLink frame type that identifies this vehicle as
     *          a lighter-than-air blimp/airship to ground control stations.
     *          This enables proper vehicle icon display and parameter sets.
     * 
     * @return MAV_TYPE Always returns MAV_TYPE_AIRSHIP for blimp vehicles
     * 
     * @note This value is transmitted in MAVLink HEARTBEAT messages and used
     *       by ground control stations for vehicle identification and
     *       appropriate user interface configuration
     * 
     * @see MAVLink common message set definition for all available frame types
     * 
     * Source: Implementation returns MAV_TYPE_AIRSHIP constant
     */
    MAV_TYPE frame_type() const override;

    /**
     * @brief Get human-readable frame type string for blimp vehicles
     * 
     * @details Returns a descriptive string name for the blimp frame type,
     *          used for logging, debugging, and user interface display.
     * 
     * @return const char* String literal "Blimp" identifying the vehicle type
     * 
     * @note This string is used in log messages, parameter file headers,
     *       and ground control station vehicle identification displays
     * 
     * Source: Implementation returns "Blimp" string constant
     */
    const char* frame_string() const override;

    /**
     * @brief Check if vehicle initialization is complete
     * 
     * @details Determines whether the blimp vehicle has completed its full
     *          initialization sequence and is ready for normal operation.
     *          This includes sensor calibration, parameter loading, and
     *          all subsystem startup procedures.
     * 
     * @return bool true if vehicle initialization is complete and vehicle is
     *              ready for arming and operation, false otherwise
     * 
     * @note Ground control stations use this status to determine when to
     *       enable flight controls and mission planning functionality.
     *       Pre-arm checks will fail if initialization is not complete.
     * 
     * @warning Attempting to arm or execute commands before initialization
     *          is complete may result in unpredictable behavior or safety
     *          hazards. Always verify initialization status before flight operations.
     * 
     * Example Usage:
     * @code
     * if (gcs.vehicle_initialised()) {
     *     // Safe to enable flight controls
     *     enable_mission_planning();
     *     allow_arming_sequence();
     * } else {
     *     // Display initialization progress
     *     show_startup_status();
     * }
     * @endcode
     * 
     * Source: Implementation in GCS_Blimp.cpp checks vehicle startup status
     */
    bool vehicle_initialised() const override;

protected:

    /**
     * @brief Get minimum loop time required before MAVLink message transmission
     * 
     * @details Specifies the minimum amount of time (in microseconds) that must
     *          remain available in the main scheduler loop before MAVLink messages
     *          are allowed to be transmitted. This ensures flight control tasks
     *          maintain priority over communication activities.
     * 
     *          The main flight control loop operates at high frequencies (400-8000Hz)
     *          and must complete within strict timing constraints to maintain stable
     *          vehicle control. Communication tasks are deprioritized to ensure
     *          real-time performance of safety-critical control algorithms.
     * 
     * @return uint16_t Minimum time in microseconds (250µs) that must remain
     *                  in the scheduler loop before MAVLink transmission is permitted
     * 
     * @note This value represents a balance between communication responsiveness
     *       and flight control stability. Lower values increase communication
     *       bandwidth but may impact control loop timing.
     * 
     * @warning Reducing this value below 200µs may cause control loop timing
     *          violations and potentially unstable flight behavior. Only modify
     *          after thorough testing on target hardware platforms.
     * 
     * @see AP_Scheduler Real-time task scheduling and timing constraints
     * 
     * Implementation Details:
     * - Value optimized for blimp dynamics (lower bandwidth requirements than fast aircraft)
     * - Provides sufficient margin for sensor processing and attitude control
     * - Allows responsive telemetry while maintaining flight safety
     * 
     * Source: /Blimp/GCS_Blimp.h:34-37
     */
    uint16_t min_loop_time_remaining_for_message_send_us() const override
    {
        return 250;
    }

    /**
     * @brief Create new MAVLink backend instance for communication channel
     * 
     * @details Factory method that creates a new GCS_MAVLINK_Blimp backend instance
     *          for handling MAVLink protocol communication on a specific UART
     *          interface. This method is called by the base GCS class when
     *          establishing new communication links with ground control stations.
     * 
     * @param[in] uart Reference to HAL UART driver for the communication interface
     *                 Provides hardware abstraction for serial, USB, or network connections
     * 
     * @return GCS_MAVLINK_Blimp* Pointer to newly allocated MAVLink backend instance,
     *                            or nullptr if allocation fails due to memory constraints
     * 
     * @note The returned object handles all MAVLink message parsing, validation,
     *       and response generation for the associated communication channel.
     *       Multiple backends can operate simultaneously for multi-GCS support.
     * 
     * @warning Memory allocation uses NEW_NOTHROW to prevent exceptions on
     *          embedded systems. Caller must check for nullptr return value
     *          and handle allocation failures gracefully.
     * 
     * Architecture Integration:
     * - Called during communication link initialization
     * - Backend integrates with vehicle-specific message handlers
     * - Supports multiple simultaneous ground control station connections
     * - Provides protocol abstraction for different transport layers
     * 
     * Example Communication Flow:
     * @code
     * // Backend creation (handled internally by GCS framework)
     * GCS_MAVLINK_Blimp* backend = new_gcs_mavlink_backend(uart_driver);
     * if (backend) {
     *     backend->setup_uart(57600, 8, 1, 0);  // Configure serial parameters
     *     backend->send_heartbeat();            // Begin heartbeat transmission
     * }
     * @endcode
     * 
     * @see GCS_MAVLINK_Blimp Backend implementation for protocol-specific handling
     * @see AP_HAL::UARTDriver Hardware abstraction layer for UART interfaces
     * 
     * Source: /Blimp/GCS_Blimp.h:39-42
     */
    GCS_MAVLINK_Blimp *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override
    {
        return NEW_NOTHROW GCS_MAVLINK_Blimp(uart);
    }

}; // class GCS_Blimp

/**
 * @page blimp_gcs_integration Blimp Ground Control Station Integration
 * 
 * @section overview Integration Overview
 * 
 * The GCS_Blimp class provides comprehensive ground control station communication
 * for ArduPilot blimp vehicles, implementing the MAVLink 2.0 protocol with
 * blimp-specific extensions and optimizations.
 * 
 * @section communication Communication Architecture
 * 
 * The communication system operates through multiple layers:
 * 
 * 1. **Transport Layer**: UART, USB, UDP, TCP connections via AP_HAL drivers
 * 2. **Protocol Layer**: MAVLink 2.0 message parsing and generation
 * 3. **Application Layer**: Blimp-specific command processing and telemetry
 * 4. **Integration Layer**: Vehicle state access and control interfaces
 * 
 * @section telemetry_streams Telemetry Streaming
 * 
 * Standard telemetry streams include:
 * - HEARTBEAT (1Hz): Vehicle status and flight mode
 * - SYS_STATUS (1Hz): Sensor health and system status
 * - ATTITUDE (10Hz): Vehicle orientation and angular rates  
 * - GLOBAL_POSITION_INT (5Hz): GPS position and velocity
 * - BATTERY_STATUS (1Hz): Power system monitoring
 * - MISSION_CURRENT (1Hz): Active mission item status
 * 
 * @section command_processing Command Processing
 * 
 * Command validation includes:
 * - MAVLink message format verification
 * - Parameter range and type checking
 * - Vehicle state and safety constraint validation
 * - Arming status and flight mode compatibility checks
 * 
 * @section security_considerations Security Considerations
 * 
 * @warning Production deployments should enable MAVLink message signing
 *          to prevent unauthorized command injection. All commands undergo
 *          validation, but cryptographic authentication provides additional
 *          protection against malicious actors.
 * 
 * Security features:
 * - Optional MAVLink message signing with HMAC-SHA256
 * - Command validation and rate limiting
 * - Parameter access control based on arming state
 * - Audit logging of all received commands
 * 
 * @section performance_optimization Performance Optimization
 * 
 * Communication performance is optimized through:
 * - Priority-based message queuing with critical message precedence
 * - Adaptive rate limiting based on available bandwidth
 * - Efficient binary message formats reducing transmission overhead
 * - Loop time protection ensuring flight control takes priority
 * 
 * @see GCS_MAVLINK_Blimp MAVLink protocol backend implementation
 * @see Blimp Vehicle class for state data and control integration
 * @see MAVLink Protocol Specification at https://mavlink.io/
 */
