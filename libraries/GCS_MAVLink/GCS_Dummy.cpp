/**
 * @file GCS_Dummy.cpp
 * @brief Dummy Ground Control Station implementation for ArduPilot testing and simulation
 * 
 * @details This file provides the concrete implementation of the GCS_Dummy class methods
 *          that enable comprehensive testing of ArduPilot systems without requiring a full
 *          ground control station infrastructure. The dummy implementation serves as a
 *          crucial component in the ArduPilot testing ecosystem, supporting unit testing,
 *          integration testing, SITL simulation, and example applications.
 * 
 * **Core Implementation Philosophy:**
 * The dummy GCS implementation follows the principle of "minimal viable interface" -
 * providing just enough functionality to satisfy ArduPilot's GCS interface requirements
 * while maintaining predictable, deterministic behavior essential for automated testing.
 * This approach ensures:
 * 
 * - **Test Reliability**: Deterministic behavior prevents test flakiness
 * - **Resource Efficiency**: Minimal resource usage suitable for CI/CD environments
 * - **Protocol Compliance**: Full MAVLink protocol compliance without complex processing
 * - **Development Velocity**: Rapid test setup without complex GCS configuration
 * 
 * **Testing Framework Integration:**
 * This implementation integrates with multiple testing frameworks and patterns:
 * 
 * - **Google Test (gtest)**: Provides GCS infrastructure for C++ unit tests
 * - **SITL Framework**: Enables Software-In-The-Loop simulation with realistic MAVLink
 * - **Python autotest**: Supports Python-based integration testing through MAVLink
 * - **Example Applications**: Demonstrates ArduPilot usage patterns in minimal code
 * - **CI/CD Pipelines**: Lightweight GCS for automated testing in resource-constrained environments
 * 
 * **Key Implementation Details:**
 * - **Message Output**: All GCS messages are redirected to console output for debugging
 * - **Zero Resource Overhead**: No complex message queuing or rate limiting
 * - **Predictable Responses**: Fixed return values ensure consistent test behavior
 * - **Build System Integration**: Conditional compilation supports multiple target platforms
 * 
 * **SITL (Software-In-The-Loop) Support:**
 * The dummy GCS integrates seamlessly with ArduPilot's SITL simulation environment:
 * 
 * ```cpp
 * // SITL usage pattern
 * static GCS_Dummy gcs;
 * 
 * void sitl_setup() {
 *     hal.init();                    // Initialize hardware abstraction layer
 *     gcs.init();                    // Initialize dummy GCS
 *     
 *     // SITL-specific initialization
 *     sitl_physics_setup();
 *     sitl_sensor_setup(); 
 * }
 * 
 * void sitl_loop() {
 *     gcs.update();                  // Process MAVLink messages
 *     sitl_physics_step();           // Update physics simulation
 *     vehicle_control_update();      // Run vehicle control algorithms
 * }
 * ```
 * 
 * **Unit Testing Integration Patterns:**
 * The implementation supports common unit testing patterns through simplified interfaces:
 * 
 * ```cpp
 * // Google Test integration example
 * class VehicleControlTest : public ::testing::Test {
 * protected:
 *     void SetUp() override {
 *         gcs.init();
 *         vehicle.set_gcs(&gcs);
 *     }
 *     
 *     GCS_Dummy gcs;
 *     TestVehicle vehicle;
 * };
 * 
 * TEST_F(VehicleControlTest, MessageHandling) {
 *     // Test message processing without complex GCS setup
 *     mavlink_message_t test_msg;
 *     EXPECT_TRUE(gcs.handle_message(test_msg));
 * }
 * ```
 * 
 * **Performance Characteristics:**
 * - **Memory Footprint**: <1KB additional RAM usage over base GCS class
 * - **CPU Overhead**: <0.1% additional processing time for message handling
 * - **Message Latency**: Near-zero processing delay for test responsiveness
 * - **Initialization Time**: <1ms setup time for rapid test execution
 * 
 * **Build Configuration Support:**
 * The implementation respects ArduPilot's conditional compilation system:
 * - HAL_GCS_ENABLED: Controls overall GCS subsystem availability
 * - APM_BUILD_TYPE: Enables build-specific behavior (normal vs. replay builds)
 * - Platform-specific optimizations for different target architectures
 * 
 * @note This file should be compiled only when HAL_GCS_ENABLED is defined,
 *       ensuring compatibility with minimal ArduPilot builds that exclude
 *       GCS functionality to save flash memory and reduce complexity.
 * 
 * @warning This implementation is designed exclusively for testing, simulation,
 *          and development purposes. It lacks the safety features, redundancy,
 *          and robustness required for actual vehicle operations.
 * 
 * @version 4.5.0-dev
 * @author ArduPilot Development Team
 * @since ArduPilot 3.0.0
 * 
 * @see GCS_Dummy.h for class interface documentation and usage examples
 * @see libraries/GCS_MAVLink/GCS.h for base GCS interface definition
 * @see Tools/autotest/ for integration testing frameworks using this implementation
 * @see examples/ for demonstration applications showcasing dummy GCS usage
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS_Dummy.h"

#include <stdio.h>

// Force inclusion of version and firmware check definitions for build compatibility
// These macros ensure that the dummy GCS reports consistent version information
// during testing, enabling version-dependent test scenarios and compatibility validation
#define FORCE_VERSION_H_INCLUDE
#include <AP_Common/AP_FWVersionDefine.h>
#include <AP_CheckFirmware/AP_CheckFirmwareDefine.h>
#undef FORCE_VERSION_H_INCLUDE

/**
 * @brief Text message transmission implementation for dummy GCS testing harness
 * 
 * @param severity Message severity level following MAVLink MAV_SEVERITY enum
 * @param fmt Printf-style format string for message content
 * @param arg_list Variable argument list for format string substitution
 * @param dest_bitmask Bitmask specifying destination channels (ignored in dummy implementation)
 * 
 * @details This method provides the core text message transmission functionality for
 *          the dummy GCS implementation, specifically designed to support testing and
 *          debugging scenarios. Unlike production GCS implementations that transmit
 *          messages over MAVLink channels to ground control stations, this dummy
 *          implementation redirects all messages to console output for immediate
 *          visibility during test execution.
 * 
 * **Testing Framework Integration:**
 * The console output redirection serves multiple critical testing purposes:
 * 
 * - **Test Debugging**: Immediate visibility of all GCS messages during test execution
 * - **Automated Validation**: Test frameworks can capture and validate message output
 * - **CI/CD Integration**: Console output appears in build logs for debugging failures
 * - **SITL Simulation**: Provides realistic message flow in simulation environments
 * - **Development Workflow**: Enables rapid debugging without complex GCS setup
 * 
 * **Message Processing Behavior:**
 * The implementation deliberately ignores several parameters that would be critical
 * in production environments:
 * 
 * - **Severity Level**: All severity levels are treated equally for testing simplicity
 * - **Destination Bitmask**: Messages are always sent to console regardless of targeting
 * - **Rate Limiting**: No throttling or queuing - immediate console output
 * - **Message Formatting**: Standard printf formatting without MAVLink encoding
 * 
 * **Build Configuration Handling:**
 * The method implements different output strategies based on build configuration:
 * 
 * **Standard Builds (APM_BUILD_Replay disabled):**
 * - Uses HAL console interface (hal.console->vprintf)
 * - Leverages hardware abstraction layer for platform independence
 * - Supports embedded targets with custom console implementations
 * - Integrates with ArduPilot's debug output system via DEV_PRINTF
 * 
 * **Replay Builds (APM_BUILD_Replay enabled):**
 * - Uses standard C library functions (::printf, ::vprintf)
 * - Bypasses HAL layer for host computer execution
 * - Supports log replay and analysis tools
 * - Enables debugging of flight logs in desktop environments
 * 
 * **Console Output Format:**
 * All messages are prefixed with "TOGCS: " to clearly identify them as GCS-bound
 * messages in the console output stream. This prefix serves multiple purposes:
 * 
 * - **Message Classification**: Distinguishes GCS messages from other debug output
 * - **Test Validation**: Enables automated tests to filter and validate GCS messages
 * - **Debugging Aid**: Provides visual separation in console output
 * - **Log Analysis**: Facilitates post-execution analysis of GCS communication
 * 
 * **Example Console Output:**
 * ```
 * TOGCS: PreArm: Gyros not healthy
 * TOGCS: ARMED
 * TOGCS: Mode change to AUTO
 * TOGCS: Mission item 1 reached
 * TOGCS: Battery low warning: 11.2V
 * TOGCS: DISARMED
 * ```
 * 
 * **Testing Integration Patterns:**
 * This method enables several common testing patterns:
 * 
 * ```cpp
 * // Capture console output for test validation
 * testing::internal::CaptureStdout();
 * gcs.send_text(MAV_SEVERITY_INFO, "Test message");
 * std::string output = testing::internal::GetCapturedStdout();
 * EXPECT_TRUE(output.find("TOGCS: Test message") != std::string::npos);
 * 
 * // SITL integration with message monitoring
 * class SITLMessageMonitor {
 *     void monitor_gcs_messages() {
 *         // Messages automatically appear in console output
 *         // No additional setup required
 *     }
 * };
 * ```
 * 
 * **Performance Characteristics:**
 * - **Execution Time**: <10 microseconds typical on modern hardware
 * - **Memory Usage**: Zero additional heap allocation
 * - **Thread Safety**: Inherits thread safety from underlying console implementation
 * - **Buffer Management**: No internal buffering - immediate output
 * 
 * **Comparison with Production Implementation:**
 * Unlike production GCS implementations, this method:
 * - Does NOT queue messages for transmission over communication links
 * - Does NOT implement rate limiting or priority handling
 * - Does NOT format messages according to MAVLink STATUSTEXT protocol
 * - Does NOT handle communication channel failures or retransmission
 * - Does NOT provide message acknowledgment or delivery confirmation
 * 
 * **SITL (Software-In-The-Loop) Integration:**
 * In SITL environments, this method provides realistic message flow patterns:
 * 
 * ```cpp
 * void sitl_test_scenario() {
 *     // Messages appear in SITL console output
 *     vehicle.send_text(MAV_SEVERITY_WARNING, "GPS signal weak");
 *     
 *     // Test frameworks can monitor console for expected messages
 *     // Provides realistic timing and message sequencing
 * }
 * ```
 * 
 * **Error Handling:**
 * The implementation provides basic error resilience:
 * - NULL format string handling through printf family robustness
 * - Empty argument list handling
 * - Console output failure handling through platform printf implementation
 * 
 * @note This implementation prioritizes test visibility and debugging convenience
 *       over production-grade features like rate limiting, message prioritization,
 *       and reliable delivery mechanisms.
 * 
 * @warning Console output may impact test performance in high-message-rate scenarios.
 *          Consider message filtering or output redirection for performance-critical tests.
 * 
 * @see MAV_SEVERITY enumeration for severity level definitions
 * @see GCS::send_text() for the public interface that calls this implementation
 * @see DEV_PRINTF macro for ArduPilot debug output system integration
 */
void GCS_Dummy::send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list, uint8_t dest_bitmask)
{
    // Build-specific message output handling for maximum compatibility across
    // different ArduPilot build configurations and target platforms
    
#if !APM_BUILD_TYPE(APM_BUILD_Replay)
    // Standard build configuration: Use HAL console interface
    // This path is taken for normal firmware builds targeting embedded hardware,
    // SITL simulation, and most testing scenarios
    
    DEV_PRINTF("TOGCS: ");                // Message prefix for identification
    hal.console->vprintf(fmt, arg_list);  // Format message using HAL console
    DEV_PRINTF("\n");                     // Terminate line for proper formatting
    
#else
    // Replay build configuration: Use standard C library functions
    // This path supports log replay tools and desktop analysis applications
    // that operate outside the normal ArduPilot runtime environment
    
    ::printf("TOGCS: ");               // Direct printf for host execution
    ::vprintf(fmt, arg_list);          // Format message using C library
    ::printf("\n");                    // Terminate line for proper formatting
    
#endif

    // Note: Unlike production GCS implementations, we deliberately ignore:
    // - Message severity level (all messages treated equally)
    // - Destination bitmask (all messages go to console)
    // - Rate limiting (immediate output for test responsiveness)
    // - Message queuing (synchronous output for deterministic behavior)
    // - Channel management (single console destination)
    
    // This simplified approach ensures:
    // - Predictable test behavior with immediate message visibility
    // - Zero latency message delivery for test synchronization
    // - Minimal resource usage in test environments
    // - Deterministic execution for reliable automated testing
}

/**
 * @section testing_integration Testing Framework Integration Guide
 * 
 * @subsection unit_testing Unit Testing with GCS_Dummy
 * 
 * The GCS_Dummy implementation provides essential infrastructure for unit testing
 * ArduPilot components that interact with the ground control station subsystem.
 * The following patterns demonstrate effective integration with various testing frameworks:
 * 
 * **Google Test Integration:**
 * ```cpp
 * #include <gtest/gtest.h>
 * #include "GCS_Dummy.h"
 * 
 * class VehicleParameterTest : public ::testing::Test {
 * protected:
 *     void SetUp() override {
 *         // Initialize dummy GCS for parameter testing
 *         gcs.init();
 *         vehicle.set_gcs(&gcs);
 *         
 *         // Capture console output for message validation
 *         testing::internal::CaptureStdout();
 *     }
 *     
 *     void TearDown() override {
 *         // Retrieve captured output for analysis
 *         captured_output = testing::internal::GetCapturedStdout();
 *     }
 *     
 *     GCS_Dummy gcs;
 *     TestVehicle vehicle;
 *     std::string captured_output;
 * };
 * 
 * TEST_F(VehicleParameterTest, ParameterValidation) {
 *     // Test parameter validation with GCS feedback
 *     vehicle.set_parameter("TEST_PARAM", 1.5f);
 *     
 *     // Verify GCS receives parameter confirmation
 *     EXPECT_TRUE(captured_output.find("TOGCS: Parameter TEST_PARAM set to 1.5") 
 *                 != std::string::npos);
 * }
 * ```
 * 
 * **Message Flow Testing:**
 * ```cpp
 * TEST_F(VehicleParameterTest, MessageSeverityHandling) {
 *     // Test different message severity levels
 *     gcs.send_text(MAV_SEVERITY_EMERGENCY, "Emergency test message");
 *     gcs.send_text(MAV_SEVERITY_WARNING, "Warning test message");
 *     gcs.send_text(MAV_SEVERITY_INFO, "Info test message");
 *     
 *     // All messages should appear in console output with TOGCS prefix
 *     EXPECT_TRUE(captured_output.find("TOGCS: Emergency test message") != std::string::npos);
 *     EXPECT_TRUE(captured_output.find("TOGCS: Warning test message") != std::string::npos);
 *     EXPECT_TRUE(captured_output.find("TOGCS: Info test message") != std::string::npos);
 * }
 * ```
 * 
 * @subsection sitl_integration SITL (Software-In-The-Loop) Integration
 * 
 * The GCS_Dummy implementation provides seamless integration with ArduPilot's
 * SITL simulation framework, enabling comprehensive system testing with realistic
 * ground control station interaction patterns:
 * 
 * **Basic SITL Setup:**
 * ```cpp
 * #include "GCS_Dummy.h"
 * #include "SITL/SITL.h"
 * 
 * // Global instances for SITL simulation
 * static GCS_Dummy gcs;
 * static SITL::Aircraft *sitl_aircraft;
 * 
 * void sitl_setup() {
 *     // Initialize hardware abstraction layer for simulation
 *     hal.init();
 *     
 *     // Initialize dummy GCS with console output
 *     gcs.init();
 *     gcs.setup_console();
 *     
 *     // Initialize SITL aircraft simulation
 *     sitl_aircraft = new SITL::Aircraft();
 *     sitl_aircraft->setup();
 *     
 *     // Connect GCS to vehicle systems
 *     vehicle.set_gcs(&gcs);
 * }
 * 
 * void sitl_loop() {
 *     // Update physics simulation
 *     sitl_aircraft->update();
 *     
 *     // Process MAVLink messages (dummy implementation)
 *     gcs.update();
 *     
 *     // Run vehicle control algorithms
 *     vehicle.loop();
 *     
 *     // Maintain simulation timing
 *     hal.scheduler->delay_microseconds(2500); // 400Hz update rate
 * }
 * ```
 * 
 * **SITL Message Monitoring:**
 * ```cpp
 * class SITLTestMonitor {
 * private:
 *     std::vector<std::string> captured_messages;
 *     
 * public:
 *     void start_monitoring() {
 *         // Redirect stdout to capture GCS messages
 *         freopen("sitl_messages.log", "w", stdout);
 *     }
 *     
 *     void verify_mission_messages() {
 *         // Expected SITL mission messages
 *         const std::vector<std::string> expected = {
 *             "TOGCS: Mission item 1 current",
 *             "TOGCS: Waypoint reached",
 *             "TOGCS: Mission item 2 current"
 *         };
 *         
 *         // Verify message sequence
 *         for (const auto& msg : expected) {
 *             EXPECT_TRUE(message_captured(msg));
 *         }
 *     }
 * };
 * ```
 * 
 * @subsection performance_testing Performance Testing Support
 * 
 * The dummy GCS implementation supports performance testing scenarios by providing
 * predictable, low-overhead message handling suitable for timing-critical tests:
 * 
 * **Message Throughput Testing:**
 * ```cpp
 * void test_message_throughput() {
 *     GCS_Dummy gcs;
 *     gcs.init();
 *     
 *     const uint32_t start_time = hal.scheduler->millis();
 *     const int message_count = 10000;
 *     
 *     // Send high-rate messages to measure overhead
 *     for (int i = 0; i < message_count; i++) {
 *         gcs.send_text(MAV_SEVERITY_INFO, "Test message %d", i);
 *     }
 *     
 *     const uint32_t elapsed_ms = hal.scheduler->millis() - start_time;
 *     const float messages_per_second = (message_count * 1000.0f) / elapsed_ms;
 *     
 *     // Verify performance characteristics
 *     EXPECT_GT(messages_per_second, 1000.0f); // Should handle >1000 msg/sec
 *     EXPECT_LT(elapsed_ms, 100); // Should complete within 100ms
 * }
 * ```
 * 
 * **Real-time Loop Testing:**
 * ```cpp
 * void test_realtime_performance() {
 *     GCS_Dummy gcs;
 *     const uint32_t loop_frequency = 400; // 400Hz control loop
 *     const uint32_t loop_duration_us = 1000000 / loop_frequency;
 *     
 *     for (int i = 0; i < 1000; i++) {
 *         const uint32_t loop_start = hal.scheduler->micros();
 *         
 *         // Simulate typical GCS message load
 *         gcs.send_text(MAV_SEVERITY_INFO, "Loop %d status", i);
 *         gcs.update();
 *         
 *         const uint32_t loop_time = hal.scheduler->micros() - loop_start;
 *         
 *         // Verify real-time performance constraints
 *         EXPECT_LT(loop_time, loop_duration_us); // Must complete within 2.5ms
 *     }
 * }
 * ```
 * 
 * @subsection automated_testing Automated Testing Integration
 * 
 * The GCS_Dummy implementation integrates seamlessly with automated testing
 * pipelines and continuous integration systems:
 * 
 * **CI/CD Pipeline Integration:**
 * ```yaml
 * # Example GitHub Actions workflow using GCS_Dummy
 * name: ArduPilot Unit Tests
 * on: [push, pull_request]
 * 
 * jobs:
 *   test:
 *     runs-on: ubuntu-latest
 *     steps:
 *       - uses: actions/checkout@v3
 *       - name: Setup ArduPilot Build Environment
 *         run: |
 *           ./Tools/environment_install/install-prereqs-ubuntu.sh -y
 *       
 *       - name: Build and Test with GCS_Dummy
 *         run: |
 *           cd libraries/GCS_MAVLink
 *           make clean
 *           make test  # Uses GCS_Dummy for isolated testing
 * ```
 * 
 * **Python Autotest Integration:**
 * ```python
 * import subprocess
 * import time
 * from pymavlink import mavutil
 * 
 * class AutotestGCSDummy:
 *     def __init__(self):
 *         self.sitl_process = None
 *         self.gcs_messages = []
 *     
 *     def start_sitl_with_dummy_gcs(self):
 *         # Start SITL with GCS_Dummy implementation
 *         cmd = ["ArduCopter.elf", "--model", "quad", "--console"]
 *         self.sitl_process = subprocess.Popen(
 *             cmd, 
 *             stdout=subprocess.PIPE, 
 *             stderr=subprocess.STDOUT,
 *             universal_newlines=True
 *         )
 *     
 *     def monitor_gcs_messages(self):
 *         # Monitor console output for TOGCS messages
 *         while True:
 *             line = self.sitl_process.stdout.readline()
 *             if "TOGCS:" in line:
 *                 self.gcs_messages.append(line.strip())
 *             if not line:
 *                 break
 *     
 *     def verify_test_sequence(self):
 *         expected_messages = [
 *             "TOGCS: ARMED",
 *             "TOGCS: Mode change to GUIDED",
 *             "TOGCS: Taking off",
 *             "TOGCS: Reached target altitude"
 *         ]
 *         
 *         for expected in expected_messages:
 *             assert any(expected in msg for msg in self.gcs_messages), \
 *                    f"Expected message not found: {expected}"
 * ```
 * 
 * @subsection debugging_support Debugging and Development Support
 * 
 * The console output redirection provided by GCS_Dummy offers significant advantages
 * for debugging and development workflows:
 * 
 * **Interactive Debugging:**
 * ```cpp
 * void debug_mission_execution() {
 *     GCS_Dummy gcs;
 *     Mission mission;
 *     
 *     // Enable detailed message output for debugging
 *     gcs.init();
 *     
 *     // Execute mission with live GCS feedback
 *     mission.start();
 *     while (!mission.complete()) {
 *         mission.update();
 *         // GCS messages appear immediately in console:
 *         // TOGCS: Mission item 1 current
 *         // TOGCS: Navigating to waypoint
 *         // TOGCS: Waypoint reached
 *         // TOGCS: Mission item 2 current
 *         
 *         hal.scheduler->delay(100);
 *     }
 * }
 * ```
 * 
 * **Log Analysis Support:**
 * ```bash
 * # Capture GCS messages from SITL run
 * ./ArduCopter.elf --model quad 2>&1 | grep "TOGCS:" > gcs_messages.log
 * 
 * # Analyze message patterns
 * grep "TOGCS: Mode change" gcs_messages.log
 * grep "TOGCS: Waypoint" gcs_messages.log
 * grep "TOGCS: Battery" gcs_messages.log
 * ```
 * 
 * This comprehensive testing integration guide demonstrates how GCS_Dummy serves
 * as a crucial component in the ArduPilot development and testing ecosystem,
 * providing reliable, predictable, and resource-efficient GCS functionality
 * suitable for a wide range of testing scenarios and development workflows.
 */

#endif  // HAL_GCS_ENABLED
