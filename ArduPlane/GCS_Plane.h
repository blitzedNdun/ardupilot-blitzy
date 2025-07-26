/**
 * @file GCS_Plane.h
 * @brief ArduPlane Ground Control Station (GCS) Interface Implementation
 * 
 * @details This header defines the GCS_Plane class, which provides the primary
 *          interface between ArduPlane and ground control stations using the
 *          MAVLink protocol. The class handles telemetry streaming, command 
 *          processing, parameter management, and mission coordination specific
 *          to fixed-wing aircraft operations.
 * 
 * The GCS_Plane class extends the base GCS functionality with fixed-wing
 * specific features including:
 * - Airspeed and altitude telemetry reporting
 * - Fixed-wing flight mode status communication
 * - VTOL transition state reporting (for QuadPlanes)
 * - Fixed-wing specific sensor health monitoring
 * - Aerodynamic control surface status reporting
 * 
 * @author ArduPilot Development Team
 * @date 2023
 * @version 4.4+
 * 
 * @see GCS Base class for core ground station functionality
 * @see GCS_MAVLINK_Plane MAVLink message handling implementation
 * @see MAVLink Protocol Specification for message formats
 * 
 * Source: ArduPlane/GCS_Plane.h
 */

#pragma once

#include <GCS_MAVLink/GCS.h>
#include "GCS_MAVLink_Plane.h"

/**
 * @class GCS_Plane
 * @brief ArduPlane-specific Ground Control Station interface
 * 
 * @details The GCS_Plane class provides the primary communication interface
 *          between ArduPlane and ground control stations. It extends the base
 *          GCS class with fixed-wing aircraft specific functionality for
 *          telemetry streaming, command processing, and status reporting.
 * 
 * Key Responsibilities:
 * - Managing MAVLink communication channels for telemetry and commands
 * - Processing ground control station commands specific to fixed-wing operations
 * - Streaming telemetry data including airspeed, altitude, and navigation status
 * - Reporting aircraft-specific sensor health and system status
 * - Handling mission upload, download, and execution coordination
 * - Managing parameter synchronization between aircraft and ground station
 * - Processing real-time flight mode changes and control inputs
 * 
 * Communication Features:
 * - Multi-channel MAVLink support for redundant communication links
 * - Adaptive telemetry streaming based on link capacity and priority
 * - Command authentication and validation for flight safety
 * - Emergency communication handling during failsafe conditions
 * - Integration with companion computers and external navigation systems
 * 
 * Fixed-Wing Specific Features:
 * - Airspeed monitoring and reporting with stall warnings
 * - Fixed-wing flight mode status (Manual, FBWA, Auto, RTL, etc.)
 * - VTOL transition state communication for QuadPlane configurations
 * - Aerodynamic surface control status and servo health monitoring
 * - Wind estimation and atmospheric condition reporting
 * - Landing approach and runway alignment status
 * 
 * @note This class is designed for real-time operation with deterministic
 *       message processing to maintain flight control loop performance.
 * 
 * @warning Proper initialization and continuous operation of this class is
 *          critical for maintaining ground station communication. Loss of
 *          communication may trigger autonomous failsafe procedures.
 * 
 * @see GCS Base class implementation
 * @see GCS_MAVLINK_Plane Backend MAVLink message handler
 * @see Plane Main vehicle class for integration context
 * 
 * Source: ArduPlane/GCS_Plane.cpp, ArduPlane/GCS_Plane.h
 */
class GCS_Plane : public GCS
{
    friend class Plane;  ///< Friend access for parameter declarations and private member access

public:

    /**
     * @brief MAVLink channel access method definitions
     * 
     * @details This macro expands to generate a pair of channel access methods
     *          that provide type-safe access to ArduPlane-specific MAVLink
     *          communication channels. The generated methods return properly
     *          typed pointers to GCS_MAVLINK_Plane objects for each active
     *          communication link.
     * 
     * Generated Method Signatures:
     * - `GCS_MAVLINK_Plane *chan(const uint8_t ofs) override`
     * - `const GCS_MAVLINK_Plane *chan(const uint8_t ofs) override const`
     * 
     * Usage:
     * ```cpp
     * GCS_MAVLINK_Plane *gcs_chan = gcs().chan(0);  // Get primary telemetry channel
     * if (gcs_chan != nullptr) {
     *     gcs_chan->send_attitude();  // Send attitude telemetry
     * }
     * ```
     * 
     * @param ofs Channel offset (0-based index) for the desired communication link
     * @return Pointer to GCS_MAVLINK_Plane instance for the specified channel,
     *         or nullptr if the channel is not available or invalid
     * 
     * @note The macro generates both const and non-const versions for
     *       comprehensive access control and const-correctness.
     * 
     * @warning Always validate the returned pointer before use as channels
     *          may not be initialized or may become unavailable during runtime.
     * 
     * @see GCS_MAVLINK_CHAN_METHOD_DEFINITIONS Macro definition
     * @see GCS_MAVLINK_Plane Backend implementation class
     */
    GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(GCS_MAVLINK_Plane);

protected:

    /**
     * @brief Update vehicle-specific sensor status flags for telemetry reporting
     * 
     * @details This method updates the MAVLink SYS_STATUS message sensor flags
     *          to reflect the current health and availability of ArduPlane-specific
     *          sensors and subsystems. It provides ground control stations with
     *          detailed information about the aircraft's sensor health for
     *          pre-flight checks and in-flight monitoring.
     * 
     * Updated Sensor Flags:
     * - 3D Gyroscope status and health indicators
     * - 3D Accelerometer status and calibration state
     * - 3D Magnetometer (compass) health and interference levels
     * - Barometric pressure sensor (altitude) availability
     * - Differential pressure sensor (airspeed) status
     * - GPS receiver health and fix quality
     * - Optical flow sensor availability (if equipped)
     * - Vision position estimate status (if configured)
     * - Laser altimeter/rangefinder health
     * - Fixed-wing specific sensors (pitot tube, AOA sensors)
     * 
     * Health Assessment Criteria:
     * - Sensor data freshness and update rates
     * - Calibration status and accuracy validation
     * - Hardware communication integrity
     * - Cross-sensor consistency checks
     * - Environmental condition impacts
     * 
     * @note This method is called periodically by the GCS telemetry system
     *       to maintain current sensor status information for ground stations.
     * 
     * @warning Sensor status flags directly impact pre-arm checks and may
     *          prevent vehicle arming if critical sensors report unhealthy status.
     * 
     * @see MAVLink SYS_STATUS message specification
     * @see AP_Vehicle::get_sensor_status_flags() Base implementation
     * 
     * Source: ArduPlane/GCS_Plane.cpp:update_vehicle_sensor_status_flags()
     */
    void update_vehicle_sensor_status_flags(void) override;

    /**
     * @brief Get the current custom flight mode for MAVLink reporting
     * 
     * @details Returns the ArduPlane-specific flight mode as a 32-bit custom
     *          mode value for transmission to ground control stations. This
     *          enables ground stations to display the correct flight mode
     *          name and provide appropriate control interfaces for the current
     *          operational state.
     * 
     * @return uint32_t Custom mode value representing the current ArduPlane flight mode
     * 
     * ArduPlane Flight Mode Mappings:
     * - MANUAL (0): Direct pilot control of all surfaces
     * - CIRCLE (1): Automatic circling around a point
     * - STABILIZE (2): Attitude stabilization with manual throttle
     * - TRAINING (3): Manual control with envelope protection
     * - ACRO (4): Acrobatic mode with rate control
     * - FLY_BY_WIRE_A (5): Attitude hold with manual throttle
     * - FLY_BY_WIRE_B (6): Attitude and altitude hold
     * - CRUISE (7): Airspeed and altitude hold with manual steering
     * - AUTOTUNE (8): Automatic PID parameter tuning
     * - AUTO (10): Autonomous mission execution
     * - RTL (11): Return to launch location
     * - LOITER (12): Autonomous loitering at current position
     * - TAKEOFF (13): Autonomous takeoff sequence
     * - AVOID_ADSB (14): Automatic collision avoidance
     * - GUIDED (15): Guided mode for companion computer control
     * - INITIALISING (16): System initialization state
     * - QSTABILIZE (17): QuadPlane stabilize mode
     * - QHOVER (18): QuadPlane hover mode
     * - QLOITER (19): QuadPlane loiter mode
     * - QLAND (20): QuadPlane autonomous landing
     * - QRTL (21): QuadPlane return to launch
     * - QAUTOTUNE (22): QuadPlane automatic tuning
     * - QACRO (23): QuadPlane acrobatic mode
     * - THERMAL (24): Thermal soaring mode
     * 
     * @note The custom mode is transmitted in the HEARTBEAT message and
     *       used by ground control stations for mode display and validation.
     * 
     * @warning Mode changes should only occur through proper flight mode
     *          transition mechanisms to ensure safe operation.
     * 
     * @see Plane::Mode Enum definition for complete mode list
     * @see MAVLink HEARTBEAT message custom_mode field specification
     * 
     * Source: ArduPlane/GCS_Plane.cpp:custom_mode()
     */
    uint32_t custom_mode() const override;

    /**
     * @brief Get the MAVLink frame type for this vehicle
     * 
     * @details Returns the appropriate MAVLink frame type that identifies
     *          this vehicle as a fixed-wing aircraft to ground control
     *          stations. This information is used by ground stations to
     *          provide appropriate user interfaces, flight planning
     *          capabilities, and operational constraints.
     * 
     * @return MAV_TYPE Frame type identifier for ArduPlane vehicles
     * 
     * Possible Return Values:
     * - MAV_TYPE_FIXED_WING: Standard fixed-wing aircraft
     * - MAV_TYPE_VTOL_DUOROTOR: VTOL with two lift rotors
     * - MAV_TYPE_VTOL_QUADROTOR: VTOL with four lift rotors (QuadPlane)
     * - MAV_TYPE_VTOL_TILTROTOR: Tiltrotor VTOL configuration
     * - MAV_TYPE_VTOL_RESERVED2: Reserved VTOL type
     * - MAV_TYPE_VTOL_RESERVED3: Reserved VTOL type
     * - MAV_TYPE_VTOL_RESERVED4: Reserved VTOL type
     * - MAV_TYPE_VTOL_RESERVED5: Reserved VTOL type
     * 
     * Frame Type Determination:
     * The method analyzes the vehicle configuration to determine the
     * most appropriate frame type:
     * - Checks for QuadPlane (VTOL) configuration
     * - Identifies specific VTOL subtypes based on motor layout
     * - Defaults to MAV_TYPE_FIXED_WING for conventional aircraft
     * 
     * @note This frame type is transmitted in the HEARTBEAT message and
     *       affects how ground control stations interact with the vehicle.
     * 
     * @warning Incorrect frame type reporting may cause ground control
     *          stations to provide inappropriate control interfaces or
     *          mission planning constraints.
     * 
     * @see MAVLink MAV_TYPE enumeration for complete type definitions
     * @see QuadPlane configuration parameters for VTOL detection
     * @see MAVLink HEARTBEAT message type field specification
     * 
     * Source: ArduPlane/GCS_Plane.cpp:frame_type()
     */
    MAV_TYPE frame_type() const override;

    /**
     * @brief Factory method to create ArduPlane-specific MAVLink backend instances
     * 
     * @details Creates and returns a new GCS_MAVLINK_Plane instance configured
     *          for the specified UART communication interface. This factory method
     *          enables the GCS system to instantiate ArduPlane-specific MAVLink
     *          handlers that provide fixed-wing aircraft telemetry and command
     *          processing capabilities.
     * 
     * Backend Capabilities:
     * - ArduPlane-specific telemetry message formatting and transmission
     * - Fixed-wing flight mode command processing and validation
     * - Airspeed and altitude-specific parameter management
     * - VTOL transition state monitoring and control (QuadPlane)
     * - Fixed-wing mission command interpretation and execution
     * - Aircraft-specific sensor data streaming and health monitoring
     * 
     * @param[in] uart Reference to the UART driver for this communication link
     *                 Must be a valid, initialized UART driver instance
     * 
     * @return GCS_MAVLINK_Plane* Pointer to newly created MAVLink backend instance,
     *                             or nullptr if memory allocation fails
     * 
     * Memory Management:
     * - Uses NEW_NOTHROW for safe memory allocation without exceptions
     * - Caller is responsible for managing the lifetime of the returned instance
     * - Automatic cleanup handled by the GCS destructor
     * 
     * @note This method is called during GCS initialization for each
     *       configured communication channel (telemetry ports).
     * 
     * @warning If memory allocation fails, the returned pointer will be nullptr
     *          and the communication channel will not be available. Always
     *          validate the return value before use.
     * 
     * @see GCS_MAVLINK_Plane Backend implementation class
     * @see AP_HAL::UARTDriver UART interface specification
     * @see NEW_NOTHROW Memory allocation macro for embedded systems
     * 
     * Source: ArduPlane/GCS_Plane.h:new_gcs_mavlink_backend()
     */
    GCS_MAVLINK_Plane *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override {
        return NEW_NOTHROW GCS_MAVLINK_Plane(uart);
    }

    /**
     * @brief Define minimum GPS status required for healthy GPS indication
     * 
     * @details Specifies the minimum GPS fix quality that ArduPlane considers
     *          acceptable for normal navigation operations. This threshold
     *          affects pre-arm checks, navigation mode availability, and
     *          failsafe system behavior related to GPS health monitoring.
     * 
     * @return AP_GPS::GPS_Status Minimum acceptable GPS status for healthy operation
     * 
     * GPS Status Requirements:
     * - GPS_OK_FIX_3D: Requires a 3D position fix with at least 4 satellites
     * - Excludes GPS_NO_GPS (no GPS hardware detected)
     * - Excludes GPS_NO_FIX (GPS hardware present but no position fix)
     * - Excludes GPS_OK_FIX_2D (insufficient for 3D navigation)
     * 
     * Impact on Vehicle Operations:
     * - Pre-arm checks require 3D GPS fix before allowing arming
     * - AUTO, GUIDED, RTL, and LOITER modes require healthy GPS
     * - GPS failsafe triggers when fix quality drops below this threshold
     * - Navigation accuracy and reliability depend on maintaining this standard
     * 
     * Fixed-Wing Considerations:
     * - Fixed-wing aircraft can glide safely during GPS loss
     * - Dead reckoning navigation possible for short periods
     * - Return-to-launch requires accurate position information
     * - Autonomous landing approaches need precise positioning
     * 
     * @note This requirement ensures reliable autonomous navigation for
     *       fixed-wing aircraft operating in 3D space with altitude control.
     * 
     * @warning Lowering this requirement may compromise navigation accuracy
     *          and increase the risk of position estimation errors during
     *          autonomous flight operations.
     * 
     * @see AP_GPS::GPS_Status Enumeration for complete GPS status definitions
     * @see GPS health monitoring in AP_GPS library
     * @see Pre-arm check implementation in AP_Arming
     * 
     * Source: ArduPlane/GCS_Plane.h:min_status_for_gps_healthy()
     */
    AP_GPS::GPS_Status min_status_for_gps_healthy() const override {
        // GPS_OK_FIX_3D ensures 3D position fix with adequate satellite count
        // This excludes GPS_NO_GPS, GPS_NO_FIX, and GPS_OK_FIX_2D states
        return AP_GPS::GPS_OK_FIX_3D;
    }

}; // End of GCS_Plane class

/**
 * @example GCS_Plane Usage Example
 * 
 * @code{.cpp}
 * // Access the global GCS instance for ArduPlane
 * GCS_Plane &gcs_plane = gcs();
 * 
 * // Get a specific MAVLink channel for telemetry transmission
 * GCS_MAVLINK_Plane *primary_channel = gcs_plane.chan(0);
 * if (primary_channel != nullptr && primary_channel->initialised()) {
 *     // Send aircraft attitude information
 *     primary_channel->send_attitude();
 *     
 *     // Send airspeed and altitude telemetry
 *     primary_channel->send_vfr_hud();
 *     
 *     // Report current flight mode to ground station
 *     primary_channel->send_heartbeat();
 * }
 * 
 * // Check if GPS meets minimum requirements for navigation
 * if (gps.status() >= gcs_plane.min_status_for_gps_healthy()) {
 *     // GPS is healthy for autonomous navigation
 *     // Enable AUTO, GUIDED, RTL modes
 * }
 * 
 * // Update sensor status for ground station display
 * gcs_plane.update_vehicle_sensor_status_flags();
 * @endcode
 */
