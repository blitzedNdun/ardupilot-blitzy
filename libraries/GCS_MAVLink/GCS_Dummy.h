/**
 * @file GCS_Dummy.h
 * @brief Dummy Ground Control Station (GCS) implementation for testing and examples
 * 
 * @details This file provides lightweight GCS implementation classes designed specifically
 *          for testing, simulation, and example applications where full GCS functionality
 *          is not required but MAVLink protocol compliance is needed.
 * 
 * The dummy GCS implementation serves as a crucial component in the ArduPilot
 * testing and development ecosystem, enabling:
 * 
 * **Core Functionality:**
 * - MAVLink protocol compliance without complex telemetry processing
 * - Minimal resource footprint suitable for embedded testing environments
 * - Consistent API implementation matching production GCS interfaces
 * - Predictable behavior patterns for automated testing scenarios
 * 
 * **Integration Points:**
 * - **Example Applications**: Provides GCS infrastructure for educational examples
 *   and demonstration code without requiring complex setup procedures
 * - **Unit Testing**: Enables isolated testing of vehicle control algorithms,
 *   parameter systems, and mission planning components
 * - **SITL Simulation**: Supports Software-In-The-Loop testing with realistic
 *   MAVLink communication patterns but simplified implementation complexity
 * - **Development Tools**: Forms the foundation for specialized development
 *   utilities that need basic GCS functionality without full feature sets
 * - **CI/CD Pipelines**: Provides lightweight GCS implementation for automated
 *   testing systems where resource constraints are critical
 * 
 * **Architecture Overview:**
 * The file defines two main classes that work together:
 * - GCS_MAVLINK_Dummy: Handles individual MAVLink communication channels
 * - GCS_Dummy: Manages the overall GCS system and channel coordination
 * 
 * Both classes inherit from their respective base classes (GCS_MAVLINK and GCS)
 * ensuring full API compatibility while providing minimal implementations that
 * satisfy interface requirements without complex processing overhead.
 * 
 * **Testing Patterns Supported:**
 * - Parameter system validation and configuration testing
 * - MAVLink message handling and protocol compliance verification
 * - Vehicle state reporting and ground control station integration
 * - Communication channel management and error handling scenarios
 * - Mission planning and execution workflow testing
 * 
 * @note This implementation prioritizes simplicity, predictability, and resource
 *       efficiency over feature completeness. It provides the minimal functionality
 *       required to satisfy ArduPilot's GCS interface requirements while avoiding
 *       the complexity of production ground control station implementations.
 * 
 * @warning These classes are designed exclusively for testing and development
 *          purposes. They should never be used in actual vehicle operations,
 *          safety-critical systems, or production deployments where full GCS
 *          functionality and redundancy are required.
 * 
 * @version 3.1.4-dev
 * @author ArduPilot Development Team
 * @since ArduPilot 3.0
 * 
 * @see GCS for the base GCS interface definition
 * @see GCS_MAVLINK for the base MAVLink backend interface
 * @see examples/ directory for usage patterns and integration examples
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"
#include <AP_Common/AP_FWVersion.h>

#define THISFIRMWARE "GCSDummy V3.1.4-dev"

#define FW_MAJOR 3
#define FW_MINOR 1
#define FW_PATCH 4
#define FW_TYPE FIRMWARE_VERSION_TYPE_DEV
/**
 * @brief Dummy MAVLink communication backend for testing and simulation
 * 
 * @details This class provides a minimal implementation of the GCS_MAVLINK interface
 *          designed for use in testing environments, example applications, and
 *          simulation scenarios where full ground control station functionality
 *          is not required. The dummy backend provides stub implementations of
 *          all required virtual methods while maintaining MAVLink protocol
 *          compliance for basic communication tasks.
 * 
 * Key characteristics:
 * - Always reports successful message transmission (try_send_message returns true)
 * - Returns fixed dummy values for vehicle state queries
 * - Implements no-op versions of complex telemetry functions
 * - Maintains minimal resource footprint for embedded testing
 * 
 * @note This class is primarily intended for:
 *       - Unit testing of MAVLink message handling
 *       - Example applications demonstrating ArduPilot integration
 *       - SITL (Software In The Loop) simulation environments
 *       - Development tools requiring basic MAVLink communication
 * 
 * @warning Not suitable for actual vehicle control or safety-critical operations
 */
class GCS_MAVLINK_Dummy : public GCS_MAVLINK
{
public:

    /**
     * @brief Constructor using parent class constructor
     * 
     * @details Inherits the standard GCS_MAVLINK constructor which initializes
     *          the MAVLink communication channel with the provided UART driver.
     *          This maintains compatibility with the standard GCS backend
     *          instantiation pattern.
     */
    using GCS_MAVLINK::GCS_MAVLINK;

private:

    /**
     * @brief Always reports successful message transmission for testing
     * 
     * @param id The message ID to send (ignored in dummy implementation)
     * @return true Always returns success to prevent message queue buildup
     * 
     * @details This override provides a stub implementation that always reports
     *          successful message transmission regardless of the actual message
     *          type or system state. This prevents message queues from backing
     *          up during testing while maintaining the expected API contract.
     * 
     * @note In real implementations, this method handles complex message
     *       prioritization, rate limiting, and actual transmission logic.
     */
    bool try_send_message(enum ap_message id) override { return true; }

protected:

    /**
     * @brief Returns dummy base mode indicating custom mode capability
     * 
     * @return uint8_t MAV_MODE_FLAG_CUSTOM_MODE_ENABLED flag
     * 
     * @details Provides a fixed base mode value that indicates the vehicle
     *          supports custom flight modes. This satisfies ground control
     *          station expectations for mode enumeration without requiring
     *          actual flight mode implementation.
     */
    uint8_t base_mode() const override { return (uint8_t)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED; }
    
    /**
     * @brief Returns dummy vehicle system status for testing
     * 
     * @return MAV_STATE Always returns MAV_STATE_CALIBRATING
     * 
     * @details Returns a fixed system state that indicates the vehicle is
     *          in calibration mode. This state is commonly used during
     *          testing and setup phases, making it appropriate for dummy
     *          implementations where the actual system state is irrelevant.
     */
    MAV_STATE vehicle_system_status() const override { return MAV_STATE_CALIBRATING; }

    /**
     * @brief No-operation navigation controller output transmission
     * 
     * @details Provides an empty implementation of navigation controller
     *          telemetry transmission. Real implementations would send
     *          detailed navigation state including waypoint progress,
     *          cross-track error, and controller outputs.
     * 
     * @note This stub prevents errors during telemetry processing while
     *       avoiding the complexity of generating realistic navigation data.
     */
    void send_nav_controller_output() const override {};
    
    /**
     * @brief No-operation PID tuning parameter transmission
     * 
     * @details Provides an empty implementation of PID tuning telemetry
     *          transmission. Real implementations would send current PID
     *          controller gains, setpoints, and performance metrics for
     *          ground station tuning interfaces.
     * 
     * @note This stub is sufficient for testing scenarios where PID tuning
     *       functionality is not required or relevant.
     */
    void send_pid_tuning() override {};
    
    /**
     * @brief Returns dummy available flight mode information
     * 
     * @param index Mode index being queried (unused in dummy implementation)
     * @return uint8_t Always returns 0 indicating no modes available
     * 
     * @details Provides a stub implementation for flight mode enumeration
     *          queries. Real implementations would return actual flight mode
     *          identifiers based on vehicle configuration and capabilities.
     *          Returning 0 indicates no additional modes are available.
     */
    uint8_t send_available_mode(uint8_t index) const override { return 0; }
};

extern const AP_HAL::HAL& hal;

/**
 * @brief Dummy Ground Control Station singleton for testing and examples
 * 
 * @details This class provides a complete but minimal implementation of the
 *          ArduPilot Ground Control Station (GCS) subsystem, designed specifically
 *          for testing environments, example applications, and development tools.
 *          It implements all required abstract methods from the base GCS class
 *          while maintaining minimal functionality and resource usage.
 * 
 * The GCS_Dummy class serves as the central coordination point for MAVLink
 * communication in testing scenarios, managing multiple communication channels
 * and providing consistent behavior patterns expected by ArduPilot libraries.
 * 
 * **Primary Use Cases:**
 * - **Unit Testing**: Provides MAVLink infrastructure for testing vehicle
 *   control algorithms without requiring actual ground control station software
 * - **Example Applications**: Demonstrates ArduPilot integration patterns in
 *   minimal applications and educational examples
 * - **SITL Simulation**: Supports Software-In-The-Loop testing environments
 *   where simplified GCS behavior is sufficient
 * - **Development Tools**: Enables creation of specialized tools that need
 *   basic MAVLink communication without full GCS complexity
 * - **CI/CD Testing**: Provides lightweight GCS implementation for automated
 *   testing pipelines and continuous integration systems
 * 
 * **Architecture Integration:**
 * This singleton integrates with the ArduPilot architecture by:
 * - Implementing the abstract GCS interface required by vehicle classes
 * - Managing GCS_MAVLINK_Dummy backend instances for each communication channel
 * - Providing consistent vehicle identification and status reporting
 * - Supporting parameter system integration for basic configuration
 * 
 * **Testing Patterns:**
 * The dummy implementation supports common testing patterns:
 * ```cpp
 * // Basic initialization in test setup
 * GCS_Dummy gcs;
 * gcs.init();
 * 
 * // Message handling verification
 * mavlink_message_t msg;
 * gcs.handle_message(msg);
 * 
 * // Parameter system testing
 * gcs.send_parameter_value("TEST_PARAM", AP_PARAM_FLOAT, 1.0f);
 * ```
 * 
 * @note This implementation prioritizes simplicity and predictability over
 *       feature completeness. It provides stable, deterministic behavior
 *       essential for reliable testing while avoiding the complexity of
 *       full ground control station implementations.
 * 
 * @warning This class is NOT suitable for:
 *         - Actual vehicle operations or flight control
 *         - Safety-critical systems requiring redundancy
 *         - Performance-critical applications with real-time constraints
 *         - Production deployments requiring full GCS functionality
 * 
 * @see GCS_MAVLINK_Dummy for the specific MAVLink backend implementation
 * @see GCS for the base class interface definition
 */
class GCS_Dummy : public GCS
{
public:

    /**
     * @brief Constructor using parent class constructor
     * 
     * @details Inherits the standard GCS constructor which initializes the
     *          singleton pattern, parameter system integration, and core
     *          GCS infrastructure. This ensures compatibility with standard
     *          ArduPilot initialization sequences.
     * 
     * The constructor automatically:
     * - Establishes the GCS singleton reference
     * - Initializes parameter object defaults
     * - Sets up communication channel management
     * - Prepares the MAVLink backend allocation system
     */
    using GCS::GCS;

protected:

    /**
     * @brief Factory method for creating dummy MAVLink backend instances
     * 
     * @param uart UART driver instance for the communication channel
     * @return GCS_MAVLINK_Dummy* Pointer to new dummy backend instance
     * 
     * @details This factory method is called by the base GCS class when
     *          establishing new MAVLink communication channels. It creates
     *          GCS_MAVLINK_Dummy instances instead of full-featured backends,
     *          maintaining consistency with the dummy implementation pattern.
     * 
     * The method uses NEW_NOTHROW allocation to handle memory constraints
     * gracefully in embedded environments, returning nullptr if allocation
     * fails rather than throwing exceptions.
     * 
     * **Channel Management:**
     * Each created backend corresponds to a specific communication channel
     * (USB, telemetry radio, companion computer, etc.) and maintains
     * independent message queues and transmission state.
     * 
     * @note Memory allocation failure is handled gracefully by the base
     *       class, which will disable the corresponding communication channel
     *       if backend creation fails.
     */
    GCS_MAVLINK_Dummy *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override {
        return NEW_NOTHROW GCS_MAVLINK_Dummy(uart);
    }

private:
    /**
     * @brief Channel access method definitions for type-safe backend retrieval
     * 
     * @details This macro expands to generate two methods for accessing
     *          MAVLink backend instances with proper type casting:
     * 
     * ```cpp
     * GCS_MAVLINK_Dummy *chan(const uint8_t ofs) override;
     * const GCS_MAVLINK_Dummy *chan(const uint8_t ofs) const override;
     * ```
     * 
     * These methods provide type-safe access to communication channel backends,
     * allowing calling code to access dummy-specific functionality while
     * maintaining the polymorphic interface pattern used throughout ArduPilot.
     * 
     * **Usage Pattern:**
     * ```cpp
     * GCS_Dummy *gcs = static_cast<GCS_Dummy*>(gcs_singleton());
     * GCS_MAVLINK_Dummy *backend = gcs->chan(0);  // Get first channel
     * if (backend != nullptr) {
     *     // Access dummy-specific methods
     * }
     * ```
     * 
     * @param ofs Channel offset (0-based index)
     * @return Pointer to dummy backend or nullptr if invalid offset
     */
    GCS_MAVLINK_CHAN_METHOD_DEFINITIONS(GCS_MAVLINK_Dummy);

    /**
     * @brief Text message transmission with variable arguments
     * 
     * @param severity Message severity level (INFO, WARNING, ERROR, etc.)
     * @param fmt Printf-style format string
     * @param arg_list Variable argument list for format string
     * @param dest_bitmask Bitmask indicating destination channels
     * 
     * @details Handles transmission of text messages to ground control stations
     *          with printf-style formatting support. This method is called by
     *          the ArduPilot messaging system when sending status updates,
     *          warnings, and diagnostic information.
     * 
     * The dummy implementation forwards messages to all active communication
     * channels specified by the destination bitmask, maintaining the expected
     * behavior for logging and debugging scenarios.
     * 
     * **Message Severity Levels:**
     * - MAV_SEVERITY_EMERGENCY: System unusable
     * - MAV_SEVERITY_ALERT: Action required immediately  
     * - MAV_SEVERITY_CRITICAL: Critical conditions
     * - MAV_SEVERITY_ERROR: Error conditions
     * - MAV_SEVERITY_WARNING: Warning conditions
     * - MAV_SEVERITY_NOTICE: Normal but significant condition
     * - MAV_SEVERITY_INFO: Informational messages
     * - MAV_SEVERITY_DEBUG: Debug-level messages
     * 
     * @note Implementation declared here but defined in corresponding .cpp file
     *       to handle the complex message formatting and channel distribution.
     */
    void send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list, uint8_t dest_bitmask) override;

    /**
     * @brief Returns dummy vehicle frame type for MAVLink identification
     * 
     * @return MAV_TYPE Always returns MAV_TYPE_FIXED_WING
     * 
     * @details Provides a fixed vehicle frame type that identifies this
     *          dummy implementation as a fixed-wing aircraft for MAVLink
     *          protocol purposes. This satisfies ground control station
     *          requirements for vehicle classification while maintaining
     *          simplicity in the dummy implementation.
     * 
     * Ground control stations use this information to:
     * - Display appropriate vehicle icons and interface elements
     * - Enable relevant control modes and parameters
     * - Configure telemetry display layouts
     * - Apply vehicle-specific operational constraints
     * 
     * @note The choice of MAV_TYPE_FIXED_WING is arbitrary but consistent,
     *       providing predictable behavior across different testing scenarios.
     */
    MAV_TYPE frame_type() const override { return MAV_TYPE_FIXED_WING; }
    
    /**
     * @brief Returns dummy custom mode identifier
     * 
     * @return uint32_t Always returns 3 (magic number for testing)
     * 
     * @details Provides a fixed custom mode value used for MAVLink protocol
     *          compliance and ground control station interface compatibility.
     *          The custom mode supplements the base mode to provide specific
     *          vehicle behavior identification.
     * 
     * In real implementations, custom modes correspond to specific flight
     * modes (e.g., MANUAL, STABILIZE, AUTO) with vehicle-specific semantics.
     * The dummy implementation uses a constant value (3) that represents
     * a generic operational mode suitable for testing scenarios.
     * 
     * **Ground Control Station Usage:**
     * This value is transmitted in HEARTBEAT messages and used by ground
     * control stations to:
     * - Display current flight mode status
     * - Enable appropriate control interfaces
     * - Validate mode change requests
     * - Log operational state transitions
     * 
     * @note The magic number 3 was chosen arbitrarily but remains consistent
     *       across all dummy implementations to provide predictable behavior
     *       in testing environments.
     */
    uint32_t custom_mode() const override { return 3; } // magic number
};

/**
 * @section testing_patterns Testing and Simulation Usage Patterns
 * 
 * The GCS_Dummy implementation supports several common testing and simulation
 * patterns used throughout the ArduPilot development ecosystem:
 * 
 * @subsection unit_testing Unit Testing Integration
 * 
 * For unit tests requiring GCS functionality:
 * ```cpp
 * class TestVehicleWithGCS : public ::testing::Test {
 * protected:
 *     void SetUp() override {
 *         gcs = new GCS_Dummy();
 *         gcs->init();
 *     }
 *     
 *     void TearDown() override {
 *         delete gcs;
 *     }
 *     
 *     GCS_Dummy *gcs;
 * };
 * 
 * TEST_F(TestVehicleWithGCS, ParameterHandling) {
 *     // Test parameter get/set through MAVLink
 *     EXPECT_TRUE(gcs->handle_parameter_request("TEST_PARAM"));
 * }
 * ```
 * 
 * @subsection sitl_simulation SITL Simulation Support
 * 
 * Software-In-The-Loop testing with realistic communication:
 * ```cpp
 * // Custom dummy for specific vehicle types
 * class PlaneGCS_Dummy : public GCS_Dummy {
 *     MAV_TYPE frame_type() const override { return MAV_TYPE_FIXED_WING; }
 *     uint32_t custom_mode() const override { return plane.control_mode; }
 * };
 * 
 * // Integration with SITL physics simulation
 * void sitl_setup() {
 *     gcs.init();
 *     sitl_physics.connect_gcs(&gcs);
 * }
 * ```
 * 
 * @subsection example_applications Example Application Patterns
 * 
 * For educational examples and demonstrations:
 * ```cpp
 * // Minimal setup for example applications
 * static GCS_Dummy gcs;
 * 
 * void example_main() {
 *     hal.init();
 *     gcs.init();
 *     
 *     while (true) {
 *         gcs.update();              // Process MAVLink messages
 *         example_control_logic();   // Custom application logic
 *         hal.scheduler->delay(10);  // 100Hz update rate
 *     }
 * }
 * ```
 * 
 * @subsection performance_testing Performance and Load Testing
 * 
 * For testing system behavior under various load conditions:
 * ```cpp
 * void test_message_throughput() {
 *     GCS_Dummy gcs;
 *     const uint32_t start_time = hal.scheduler->millis();
 *     
 *     // Send high-rate messages
 *     for (int i = 0; i < 1000; i++) {
 *         gcs.send_message(MSG_ATTITUDE);
 *         gcs.send_message(MSG_GPS_RAW_INT);
 *     }
 *     
 *     const uint32_t elapsed = hal.scheduler->millis() - start_time;
 *     // Verify performance characteristics
 * }
 * ```
 * 
 * @subsection integration_testing Integration Testing Support
 * 
 * For testing interactions between ArduPilot subsystems:
 * ```cpp
 * class SystemIntegrationTest {
 *     GCS_Dummy gcs;
 *     AP_Vehicle *vehicle;
 *     AP_Mission mission;
 *     
 * public:
 *     void test_mission_upload() {
 *         // Test complete mission upload/execution cycle
 *         mavlink_message_t mission_msg;
 *         // ... populate mission message ...
 *         
 *         gcs.handle_message(mission_msg);
 *         EXPECT_TRUE(mission.num_commands() > 0);
 *     }
 * };
 * ```
 * 
 * @note These patterns demonstrate the flexibility of the dummy implementation
 *       while maintaining compatibility with ArduPilot's architectural patterns
 *       and testing requirements.
 */

/**
 * @example Using GCS_Dummy in Test Applications
 * 
 * Basic usage pattern for integrating GCS_Dummy in test applications:
 * 
 * ```cpp
 * #include "GCS_Dummy.h"
 * 
 * // Global GCS instance
 * static GCS_Dummy gcs;
 * 
 * void setup() {
 *     // Initialize hardware abstraction layer
 *     hal.init();
 *     
 *     // Initialize dummy GCS with console output
 *     gcs.init();
 *     
 *     // Enable basic telemetry streams
 *     gcs.setup_console();
 * }
 * 
 * void loop() {
 *     // Process incoming MAVLink messages
 *     gcs.update();
 *     
 *     // Send periodic heartbeat
 *     gcs.send_message(MSG_HEARTBEAT);
 *     
 *     // Handle parameter requests
 *     if (gcs.parameters_requested()) {
 *         gcs.send_parameters();
 *     }
 * }
 * ```
 * 
 * @example SITL Integration Pattern
 * 
 * Integration with Software-In-The-Loop simulation environments:
 * 
 * ```cpp
 * // Vehicle-specific dummy GCS
 * class CopterGCS_Dummy : public GCS_Dummy {
 * public:
 *     MAV_TYPE frame_type() const override { 
 *         return MAV_TYPE_QUADROTOR; 
 *     }
 *     
 *     uint32_t custom_mode() const override {
 *         return vehicle.control_mode;  // Use actual vehicle mode
 *     }
 * };
 * 
 * static CopterGCS_Dummy gcs;
 * ```
 * 
 * @note These examples demonstrate integration patterns but may require
 *       additional setup depending on the specific testing environment
 *       and ArduPilot vehicle configuration.
 */

#endif  // HAL_GCS_ENABLED
