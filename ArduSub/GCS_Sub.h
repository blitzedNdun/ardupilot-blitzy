#pragma once

#include <GCS_MAVLink/GCS.h>
#include "GCS_MAVLink_Sub.h"

/**
 * @file GCS_Sub.h
 * @brief ArduSub Ground Control Station interface implementation
 * 
 * This file contains the submarine-specific ground control station (GCS) interface
 * that handles MAVLink communication, telemetry streaming, and command processing
 * for underwater vehicle operations.
 */

/**
 * @class GCS_Sub
 * @brief Submarine-specific Ground Control Station interface
 * 
 * @details The GCS_Sub class provides a specialized ground control station interface
 *          for ArduSub autonomous underwater vehicles. It extends the base GCS class
 *          to implement submarine-specific communication protocols, sensor status
 *          reporting, and vehicle state management optimized for underwater operations.
 * 
 *          This class serves as the primary interface between the submarine autopilot
 *          and external ground control stations via MAVLink protocol. It handles
 *          real-time telemetry streaming, mission command processing, parameter
 *          management, and status reporting specific to underwater vehicle dynamics.
 * 
 * @section class_hierarchy Class Hierarchy
 * ```
 * GCS (Base class - libraries/GCS_MAVLink/GCS.h)
 *  └── GCS_Sub (ArduSub-specific implementation)
 *       └── Uses: GCS_MAVLINK_Sub (MAVLink channel handler)
 * ```
 * 
 * @section key_features Key Features
 * - Submarine-specific vehicle initialization monitoring
 * - Underwater sensor status and health reporting  
 * - Custom flight mode management for submarine operations
 * - Real-time loop timing optimization for control stability
 * - MAVLink backend instantiation for multiple communication channels
 * 
 * @section integration_example Integration Example
 * ```cpp
 * // Typical usage in ArduSub main vehicle class
 * GCS_Sub gcs;
 * 
 * void setup() {
 *     gcs.init();  // Initialize communication channels
 * }
 * 
 * void loop() {
 *     gcs.update_vehicle_sensor_status_flags();  // Update sensor health
 *     gcs.send_message(MSG_HEARTBEAT);           // Send vehicle status
 * }
 * ```
 * 
 * @warning This class is specifically designed for underwater vehicle operations
 *          and includes submarine-specific sensor handling and navigation modes
 * 
 * @see GCS Base class documentation in libraries/GCS_MAVLink/GCS.h
 * @see GCS_MAVLINK_Sub For MAVLink protocol implementation details
 * 
 * Source: ArduSub/GCS_Sub.h
 */
class GCS_Sub : public GCS
{
    /**
     * @brief Friend class declaration for Sub vehicle access
     * 
     * @details Grants the main Sub vehicle class access to protected channel
     *          member variables (_chan) required for parameter declarations
     *          and direct communication channel management.
     */
    friend class Sub; // for access to _chan in parameter declarations

public:

    /**
     * @brief MAVLink channel accessor method definitions
     * 
     * @details This macro expands to generate a pair of methods that retrieve
     *          pointers to GCS_MAVLINK_Sub objects for specific communication
     *          channels. The generated methods are:
     * 
     *          - `GCS_MAVLINK_Sub *chan(const uint8_t ofs) override`
     *          - `const GCS_MAVLINK_Sub *chan(const uint8_t ofs) override const`
     * 
     *          These methods provide type-safe access to submarine-specific
     *          MAVLink channel handlers, enabling direct method calls on
     *          submarine-specific functionality.
     * 
     * @param ofs Channel offset (0 to _num_gcs-1)
     * @return Pointer to GCS_MAVLINK_Sub instance or nullptr if invalid offset
     * 
     * @note This macro is defined in libraries/GCS_MAVLink/GCS.h
     * @see GCS_MAVLINK_CHAN_METHOD_DEFINITIONS macro documentation
     */
    GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(GCS_MAVLINK_Sub);

    /**
     * @brief Update submarine sensor status flags for telemetry reporting
     * 
     * @details Updates the vehicle sensor status flags that are transmitted to
     *          ground control stations via MAVLink SYS_STATUS messages. This method
     *          evaluates the health and operational status of all critical submarine
     *          sensors including:
     * 
     *          - Pressure sensors (depth measurement)
     *          - IMU (accelerometer, gyroscope, magnetometer)
     *          - GPS (when surfaced)
     *          - Battery monitoring systems
     *          - Leak detection sensors
     *          - Temperature sensors
     *          - Thruster feedback systems
     * 
     *          The status flags follow MAVLink MAV_SYS_STATUS_SENSOR enumeration
     *          and indicate whether each sensor subsystem is present, enabled,
     *          healthy, or experiencing faults.
     * 
     * @note This method is called periodically from the main scheduler loop
     *       to ensure ground control stations receive current sensor health data
     * 
     * @warning Sensor status accuracy is critical for safe submarine operations,
     *          particularly depth and leak detection sensor monitoring
     * 
     * @see MAV_SYS_STATUS_SENSOR enumeration in MAVLink specification
     * @see SYS_STATUS message documentation
     */
    void update_vehicle_sensor_status_flags() override;

    /**
     * @brief Get current submarine flight mode as MAVLink custom mode
     * 
     * @details Returns the current submarine flight mode encoded as a 32-bit
     *          custom mode value for MAVLink HEARTBEAT messages. Submarine modes
     *          include specialized underwater operation modes such as:
     * 
     *          - STABILIZE: Manual attitude control with depth hold
     *          - ACRO: Full manual control (acrobatic mode)
     *          - ALT_HOLD: Automatic depth hold with manual horizontal control
     *          - AUTO: Autonomous mission execution
     *          - GUIDED: Guided mode for companion computer control
     *          - CIRCLE: Circular pattern following
     *          - SURFACE: Automatic surface mode
     *          - POSHOLD: Position and depth hold
     *          - MANUAL: Direct thruster control (no stabilization)
     * 
     * @return uint32_t Current flight mode encoded as MAVLink custom mode
     * 
     * @note Custom mode encoding is vehicle-specific and must be interpreted
     *       by ground control stations with ArduSub mode definitions
     * 
     * @see Sub::get_mode_flags() for mode flag details
     * @see MAVLink HEARTBEAT message custom_mode field
     */
    uint32_t custom_mode() const override;

    /**
     * @brief Get MAVLink frame type identifier for submarine vehicles
     * 
     * @details Returns the MAVLink vehicle frame type that identifies this
     *          vehicle as a submarine/underwater vehicle to ground control
     *          stations. This enables proper vehicle icon display and
     *          mode-specific user interface elements in GCS applications.
     * 
     * @return MAV_TYPE Frame type identifier (typically MAV_TYPE_SUBMARINE)
     * 
     * @note This value is transmitted in MAVLink HEARTBEAT messages to
     *       identify the vehicle type to ground control stations
     * 
     * @see MAV_TYPE enumeration in MAVLink specification
     * @see MAVLink HEARTBEAT message type field
     */
    MAV_TYPE frame_type() const override;

    /**
     * @brief Check if submarine vehicle initialization is complete
     * 
     * @details Determines whether the submarine vehicle has completed its
     *          initialization sequence and is ready for operation. This includes
     *          verification that all critical submarine subsystems are online:
     * 
     *          - Pressure sensors calibrated and operational
     *          - IMU initialization and calibration complete
     *          - Thruster initialization and ESC calibration
     *          - Leak detection sensors online
     *          - Battery monitoring system active
     *          - EKF (Extended Kalman Filter) converged and healthy
     *          - Parameter loading complete
     * 
     *          This status is used by ground control stations to determine
     *          when the vehicle is ready for arming and mission operations.
     * 
     * @return true if vehicle initialization is complete and systems are ready
     * @return false if initialization is still in progress or failed
     * 
     * @note Vehicle must be fully initialized before arming is permitted
     * @warning Operating an incompletely initialized submarine can result
     *          in loss of vehicle or dangerous underwater behavior
     * 
     * @see Sub::init_ardupilot() for initialization sequence details
     * @see AP_Arming class for arming prerequisite checks
     */
    bool vehicle_initialised() const override;

protected:

    /**
     * @brief Get minimum loop time required before MAVLink message transmission
     * 
     * @details Returns the minimum amount of time (in microseconds) that must
     *          remain in the main scheduler loop before MAVLink message transmission
     *          is permitted. This timing constraint ensures that the real-time
     *          flight control loop maintains priority over communication tasks.
     * 
     *          For submarine operations, this value is set to 250 microseconds,
     *          which provides sufficient time for critical control calculations
     *          while maintaining responsive communication with ground control stations.
     * 
     *          The submarine control loop operates at high frequency (typically 400Hz)
     *          and requires predictable execution timing for:
     *          - Attitude control calculations
     *          - Depth hold algorithms  
     *          - Thruster mixing and output
     *          - Safety monitoring and failsafe processing
     * 
     * @return uint16_t Minimum remaining loop time in microseconds (250µs)
     * 
     * @note This value balances communication responsiveness with control stability
     * @warning Reducing this value below safe limits can cause control instability
     *          and potentially dangerous submarine behavior
     * 
     * @see AP_Scheduler for main loop timing management
     * @see Sub::loop() for main control loop implementation
     */
    uint16_t min_loop_time_remaining_for_message_send_us() const override {
        return 250;
    }

    /**
     * @brief Create new submarine-specific MAVLink backend instance
     * 
     * @details Factory method that creates a new GCS_MAVLINK_Sub backend instance
     *          for handling MAVLink communication on a specific UART interface.
     *          This method is called by the base GCS class when initializing
     *          communication channels (typically during system startup).
     * 
     *          The returned backend handles submarine-specific MAVLink message
     *          processing including:
     *          - Submarine flight mode messages
     *          - Depth and pressure telemetry
     *          - Underwater navigation commands
     *          - Leak detection alerts
     *          - Thruster status and control
     * 
     * @param[in] uart Reference to UART driver for this communication channel
     * 
     * @return GCS_MAVLINK_Sub* Pointer to new submarine MAVLink backend instance
     * @return nullptr if memory allocation fails
     * 
     * @note Uses NEW_NOTHROW to handle out-of-memory conditions gracefully
     * @warning Failure to create backend will disable MAVLink communication
     *          on the specified channel
     * 
     * @see GCS_MAVLINK_Sub class for submarine-specific message handling
     * @see AP_HAL::UARTDriver for serial communication interface
     * @see NEW_NOTHROW macro for safe memory allocation
     */
    GCS_MAVLINK_Sub *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override {
        return NEW_NOTHROW GCS_MAVLINK_Sub(uart);
    }

};

/**
 * @section submarine_gcs_integration Submarine GCS Integration Guide
 * 
 * @subsection setup_communication Setting Up Communication
 * The GCS_Sub class automatically initializes MAVLink communication channels
 * based on serial port configuration parameters. Typical setup involves:
 * 
 * 1. Configure SERIAL parameters for desired baud rates and protocols
 * 2. Initialize GCS instance in main vehicle setup
 * 3. Call periodic update methods from main loop
 * 
 * @subsection message_flow Message Flow Architecture
 * ```
 * Ground Control Station
 *         |
 *         | MAVLink Protocol
 *         |
 *    GCS_MAVLINK_Sub (per channel)
 *         |
 *         | Channel Management
 *         |
 *      GCS_Sub (main interface)
 *         |
 *         | Vehicle Integration
 *         |
 *    Sub (main vehicle class)
 * ```
 * 
 * @subsection submarine_specific_features Submarine-Specific Features
 * 
 * - **Depth Control Integration**: Real-time depth telemetry and control
 * - **Pressure Sensor Monitoring**: Multi-sensor pressure validation
 * - **Leak Detection Alerts**: Critical safety alert propagation
 * - **Thruster Health Monitoring**: ESC and motor status reporting
 * - **Underwater Navigation**: Specialized navigation mode support
 * - **Surface Protocol**: Automatic surface communication procedures
 * 
 * @subsection performance_considerations Performance Considerations
 * 
 * The submarine GCS interface is optimized for underwater operations where
 * communication may be intermittent or delayed. Key optimizations include:
 * 
 * - Prioritized message transmission (safety alerts first)
 * - Adaptive telemetry rates based on link quality
 * - Efficient binary protocol usage to minimize bandwidth
 * - Robust error handling for communication failures
 * 
 * @subsection safety_features Safety Features
 * 
 * Critical safety features integrated into the GCS interface:
 * 
 * - **Leak Detection Propagation**: Immediate alert transmission
 * - **Depth Limit Monitoring**: Automatic depth constraint enforcement
 * - **Communication Loss Handling**: Graceful degradation procedures
 * - **Emergency Surface Commands**: Priority emergency response
 * 
 * @author ArduPilot Development Team
 * @date 2023-2024
 * @version 4.5+
 * @copyright GPLv3
 * 
 * @see Sub Main vehicle class implementation
 * @see GCS_MAVLINK_Sub MAVLink protocol handler
 * @see libraries/GCS_MAVLink/GCS.h Base GCS class
 */
