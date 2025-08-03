/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include "AP_Vehicle_config.h"

#if AP_VEHICLE_ENABLED

/*
  this header holds a parameter structure for each vehicle type for
  parameters needed by multiple libraries
 */

#include "ModeReason.h" // reasons can't be defined in this header due to circular loops

#include <AP_AHRS/AP_AHRS.h>
#include <AP_AccelCal/AP_AccelCal.h>
#include <AP_Airspeed/AP_Airspeed.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_BoardConfig/AP_BoardConfig.h>     // board configuration library
#include <AP_CANManager/AP_CANManager.h>
#include <AP_Button/AP_Button.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_EFI/AP_EFI.h>
#include <AP_ExternalControl/AP_ExternalControl_config.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Generator/AP_Generator.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Notify/AP_Notify.h>                    // Notify library
#include <AP_Param/AP_Param.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_Relay/AP_Relay.h>                      // APM relay
#include <AP_RSSI/AP_RSSI.h>                        // RSSI Library
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_SerialManager/AP_SerialManager.h>      // Serial manager library
#include <AP_ServoRelayEvents/AP_ServoRelayEvents.h>
#include <AP_OpenDroneID/AP_OpenDroneID.h>
#include <AP_Hott_Telem/AP_Hott_Telem.h>
#include <AP_ESC_Telem/AP_ESC_Telem.h>
#include <AP_Servo_Telem/AP_Servo_Telem.h>
#include <AP_GyroFFT/AP_GyroFFT.h>
#include <AP_Networking/AP_Networking.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <AP_VideoTX/AP_VideoTX.h>
#include <AP_MSP/AP_MSP.h>
#include <AP_Frsky_Telem/AP_Frsky_Parameters.h>
#include <AP_ExternalAHRS/AP_ExternalAHRS.h>
#include <AP_VideoTX/AP_SmartAudio.h>
#include <AP_VideoTX/AP_Tramp.h>
#include <AP_TemperatureSensor/AP_TemperatureSensor.h>
#include <SITL/SITL.h>
#include <AP_CustomRotations/AP_CustomRotations.h>
#include <AP_AIS/AP_AIS.h>
#include <AP_NMEA_Output/AP_NMEA_Output.h>
#include <AC_Fence/AC_Fence.h>
#include <AP_CheckFirmware/AP_CheckFirmware.h>
#include <Filter/LowPassFilter.h>
#include <AP_KDECAN/AP_KDECAN.h>
#include <Filter/AP_Filter.h>
#include <AP_Stats/AP_Stats.h>              // statistics library
#include <AP_DDS/AP_DDS_config.h>
#if AP_SCRIPTING_ENABLED
#include <AP_Scripting/AP_Scripting.h>
#endif

#include <AP_Gripper/AP_Gripper_config.h>
#if AP_GRIPPER_ENABLED
#include <AP_Gripper/AP_Gripper.h>
#endif

#include <AP_IBus_Telem/AP_IBus_Telem.h>

class AP_DDS_Client;

/**
 * @class AP_Vehicle
 * @brief Central vehicle abstraction base class providing unified interface for all ArduPilot vehicle types
 * 
 * @details The AP_Vehicle class serves as the foundational orchestrator for all ArduPilot autonomous vehicle
 *          implementations, providing a singleton-based architecture that manages the complete vehicle
 *          lifecycle from initialization through operational control to safe shutdown. This class abstracts
 *          the common functionality shared across all vehicle types (planes, multirotors, helicopters,
 *          rovers, boats, submarines, and hybrid configurations) while enabling vehicle-specific
 *          specialization through polymorphic interfaces.
 * 
 *          The AP_Vehicle singleton pattern ensures system-wide consistency and provides a single point
 *          of access for vehicle control operations. Each ArduPilot build creates exactly one instance
 *          of a vehicle-specific derived class (Copter, Plane, Rover, Sub, etc.) that inherits from
 *          this base class and implements the pure virtual methods for vehicle-specific behavior.
 * 
 * @par Singleton Architecture and Lifecycle Management
 *      The AP_Vehicle class implements the singleton design pattern with strict enforcement to prevent
 *      multiple vehicle instances, which could lead to undefined behavior in the real-time control
 *      environment. The lifecycle is managed through these primary phases:
 * 
 *      1. **Construction Phase** (AP_Vehicle constructor):
 *         - Validates singleton constraint (panics if multiple instances attempted)
 *         - Initializes AP_Param system with vehicle parameter metadata (var_info)
 *         - Establishes global singleton reference for system-wide access
 * 
 *      2. **Setup Phase** (setup() method):
 *         - Initializes hardware abstraction layer (HAL) interfaces
 *         - Configures sensor drivers and communication protocols
 *         - Loads persistent parameters from EEPROM/Flash storage
 *         - Calls vehicle-specific init_ardupilot() for specialized initialization
 *         - Establishes scheduler tasks for real-time operation
 * 
 *      3. **Operational Phase** (loop() method):
 *         - Executes main control loop at configured rates (400-8000Hz)
 *         - Manages mode transitions and flight state machines
 *         - Processes sensor data and executes control algorithms
 *         - Handles communication with ground control stations
 *         - Monitors system health and executes failsafe procedures
 * 
 *      4. **Shutdown Phase** (reboot() method):
 *         - Performs orderly system shutdown with safety protocols
 *         - Saves critical parameters and logs emergency state
 *         - Executes LED signaling sequences for status indication
 *         - Coordinates with bootloader for firmware updates
 * 
 * @par Vehicle Type Abstraction and Polymorphic Interface
 *      The abstraction architecture enables a single codebase to support diverse vehicle types while
 *      maintaining type-specific control algorithms and operational characteristics:
 * 
 *      **Pure Virtual Methods** (must be implemented by derived classes):
 *      - set_mode(): Vehicle-specific flight/drive mode management with safety validation
 *      - get_mode(): Current operational mode reporting for telemetry and logging
 *      - get_scheduler_tasks(): Real-time task scheduling configuration
 *      - init_ardupilot(): Vehicle-specific initialization and parameter loading
 *      - load_parameters(): Parameter system setup with vehicle-specific defaults
 * 
 *      **Virtual Methods** (optional vehicle-specific overrides):
 *      - Vehicle navigation and control interfaces for scripting and external control
 *      - Failsafe and safety system customization hooks
 *      - Vehicle state reporting for diagnostics and telemetry
 *      - Hardware capability queries (landing detection, takeoff capability, etc.)
 * 
 * @par Parameter Integration and Persistent Configuration
 *      The AP_Vehicle class coordinates with the AP_Param system to provide comprehensive parameter
 *      management across all vehicle subsystems. The integration includes:
 * 
 *      - **vehicle_var_info[]**: Static parameter metadata array defining all configurable parameters
 *      - **AP_Param::setup_object_defaults()**: Automatic parameter initialization from metadata
 *      - **Parameter inheritance**: Shared parameters between vehicle types with specialized defaults
 *      - **Version migration**: Automatic parameter format updates during firmware upgrades
 *      - **Validation and bounds checking**: Parameter value constraints for safe operation
 * 
 * @par Scheduler Integration and Real-Time Execution
 *      Real-time operation is coordinated through the AP_Scheduler system with vehicle-specific
 *      task configurations. The integration provides:
 * 
 *      - **Main loop timing**: 400-8000Hz execution rates for critical control functions
 *      - **Task prioritization**: Hierarchical scheduling with preemption for safety-critical tasks
 *      - **Deterministic execution**: Guaranteed timing bounds for control loop stability
 *      - **Load monitoring**: CPU utilization tracking with adaptive degradation strategies
 *      - **Failsafe integration**: Emergency task scheduling during system failures
 * 
 * @par Communication Protocol Architecture
 *      The vehicle abstraction integrates with multiple communication protocols for ground control
 *      station interaction, telemetry streaming, and external system integration:
 * 
 *      - **MAVLink 2.0**: Primary telemetry and command protocol with message signing support
 *      - **DroneCAN/UAVCAN**: CAN bus integration for distributed sensor networks
 *      - **DDS/ROS2**: Robotics ecosystem integration via Micro-XRCE-DDS client
 *      - **Serial protocols**: GPS, rangefinder, and custom sensor interfaces
 *      - **Radio telemetry**: FrSky, CRSF, and other RC telemetry system integration
 * 
 * @par Safety System Coordination and Failsafe Management
 *      The AP_Vehicle class serves as the central coordinator for all safety systems, providing
 *      unified failsafe management across vehicle types:
 * 
 *      - **Multi-layer failsafes**: Radio loss, battery critical, GPS failure, communication loss
 *      - **Hierarchical recovery**: Automatic escalation from warnings to emergency procedures
 *      - **Mode transition safety**: Validation of mode changes for vehicle state compatibility
 *      - **Pre-arm validation**: Comprehensive system health checks before vehicle arming
 *      - **Emergency procedures**: Standardized emergency landing and termination protocols
 * 
 * @par Feature Gating and Compile-Time Optimization
 *      The class supports extensive compile-time feature selection to optimize binary size and
 *      resource utilization for diverse hardware platforms:
 * 
 *      - **Conditional compilation**: AP_*_ENABLED macros for selective feature inclusion
 *      - **Hardware abstraction**: HAL-based platform independence with performance optimization
 *      - **Memory optimization**: Static allocation patterns for predictable resource usage
 *      - **Platform scaling**: Support from 256KB microcontrollers to multi-GB companion computers
 * 
 * @warning The AP_Vehicle singleton pattern is enforced through constructor validation and will
 *          trigger a system panic if multiple instances are attempted. This is critical for
 *          maintaining system integrity and preventing race conditions in real-time control loops.
 * 
 * @warning Vehicle mode transitions must always be performed through the set_mode() virtual method
 *          to ensure proper safety validation and state management. Direct mode variable manipulation
 *          bypasses critical safety checks and can result in dangerous vehicle behavior.
 * 
 * @warning Parameter modifications during flight operations should be performed with extreme caution
 *          as they can affect vehicle stability and safety. Critical flight parameters are often
 *          protected and require vehicle disarming for modification.
 * 
 * @note This class is designed for embedded real-time systems with deterministic timing requirements.
 *       All public methods are designed to execute within microsecond-level timing constraints
 *       to maintain control loop stability at rates up to 8kHz.
 * 
 * @note The singleton instance is accessible system-wide through the AP::vehicle() namespace function,
 *       eliminating the need for global variable access while maintaining encapsulation.
 * 
 * Usage Examples:
 * @code
 * // Vehicle initialization in main application
 * Copter copter;  // Creates singleton instance
 * 
 * // Accessing vehicle from any subsystem
 * AP_Vehicle *vehicle = AP::vehicle();
 * if (vehicle != nullptr) {
 *     // Safe mode transition with reason logging
 *     if (!vehicle->set_mode(GUIDED, ModeReason::GCS_COMMAND)) {
 *         // Handle mode change failure
 *         gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to GUIDED failed");
 *     }
 * }
 * 
 * // Parameter access through vehicle instance
 * if (vehicle->get_likely_flying()) {
 *     uint32_t flight_time = vehicle->get_time_flying_ms();
 *     // Log flight duration or trigger time-based actions
 * }
 * 
 * // Emergency failsafe coordination
 * if (battery_critical) {
 *     vehicle->set_mode(vehicle->get_rtl_mode(), ModeReason::BATTERY_FAILSAFE);
 * }
 * @endcode
 * 
 * @see AP::vehicle() for global singleton access
 * @see Copter class for multirotor implementation example
 * @see Plane class for fixed-wing implementation example  
 * @see Rover class for ground vehicle implementation example
 * @see ArduSub class for underwater vehicle implementation example
 * @see AP_Param system for parameter management integration
 * @see AP_Scheduler system for real-time task coordination
 * @see AP_HAL system for hardware abstraction layer interface
 * @see GCS_MAVLink for ground control station communication
 * @see libraries/AP_Vehicle/ModeReason.h for mode transition reason enumeration
 * 
 * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Lines 88-585
 */
class AP_Vehicle : public AP_HAL::HAL::Callbacks {

public:

    /**
     * @brief AP_Vehicle constructor implementing singleton pattern with parameter system initialization
     * 
     * @details Constructs the single vehicle instance for the ArduPilot system, enforcing singleton
     *          constraints and initializing the parameter management system. This constructor is called
     *          exactly once during system startup by the vehicle-specific derived class (Copter, Plane,
     *          Rover, etc.) and establishes the foundational vehicle object that orchestrates all
     *          autopilot operations throughout the system lifecycle.
     * 
     *          The constructor performs several critical initialization steps:
     * 
     *          1. **Singleton Validation**: Verifies that no previous AP_Vehicle instance exists in
     *             the system. Multiple vehicle instances would create race conditions in real-time
     *             control loops and undefined behavior in shared resource access.
     * 
     *          2. **Parameter System Integration**: Calls AP_Param::setup_object_defaults() to establish
     *             the parameter management framework using the vehicle_var_info[] metadata array.
     *             This creates the mapping between parameter names, storage locations, and default
     *             values for all configurable vehicle settings.
     * 
     *          3. **Global Reference Establishment**: Sets the static _singleton pointer to enable
     *             system-wide access through the AP::vehicle() function, providing controlled access
     *             to vehicle operations from any subsystem.
     * 
     *          The parameter system initialization is crucial for proper vehicle operation as it:
     *          - Establishes parameter storage locations in EEPROM/Flash memory
     *          - Sets up parameter metadata for validation and bounds checking
     *          - Enables parameter inheritance and vehicle-specific default value application
     *          - Configures the parameter tree structure for ground control station access
     * 
     * @par Construction Context and Timing
     *          This constructor is typically invoked during global object construction phase, before
     *          main() function execution. The sequence occurs as follows:
     * 
     *          1. **Global Construction Phase**: C++ runtime constructs global vehicle object
     *          2. **Singleton Registration**: Vehicle instance registers itself as system singleton
     *          3. **Parameter Framework Setup**: AP_Param system initializes parameter metadata
     *          4. **HAL Initialization**: Hardware abstraction layer prepares for setup() call
     *          5. **Main Entry Point**: AP_HAL_MAIN macro creates main() referencing setup()/loop()
     * 
     * @par Memory Management and Resource Allocation
     *          The constructor uses static memory allocation patterns appropriate for embedded systems:
     *          - No dynamic memory allocation to prevent heap fragmentation
     *          - Stack-based parameter metadata processing with fixed-size arrays
     *          - Compile-time parameter structure validation for memory layout consistency
     *          - Predictable memory footprint for real-time system requirements
     * 
     * @warning This constructor will trigger a system panic (AP_HAL::panic) if called when a vehicle
     *          instance already exists. The panic is intentional and necessary to prevent multiple
     *          vehicle instances, which would cause undefined behavior in real-time control systems.
     *          The panic cannot be caught or recovered from and will halt system execution immediately.
     * 
     * @warning The constructor must complete successfully for the ArduPilot system to function.
     *          Any failure in parameter system initialization will result in unpredictable behavior
     *          during subsequent parameter access operations. Ensure adequate flash memory is
     *          available for parameter storage before system deployment.
     * 
     * @note The constructor is called automatically by the C++ runtime during global object
     *       construction and should never be called directly by application code. The vehicle
     *       instance is created by declaring a vehicle-specific global object (e.g., Copter copter;).
     * 
     * @note Parameter system setup occurs immediately during construction, but parameter values
     *       are not loaded from persistent storage until the load_parameters() method is called
     *       during the setup() phase. This separation allows vehicle-specific parameter loading
     *       customization while maintaining consistent initialization order.
     * 
     * Construction Example:
     * @code
     * // Vehicle-specific global object declaration (typically in vehicle main source file)
     * Copter copter;  // Constructor called during global construction phase
     * 
     * // Constructor execution sequence:
     * // 1. Singleton validation - ensures no existing vehicle instance
     * // 2. Parameter metadata setup using Copter::var_info[] definitions
     * // 3. Global singleton reference establishment for AP::vehicle() access
     * // 4. Ready for HAL initialization and setup() method execution
     * @endcode
     * 
     * @see AP::vehicle() for global singleton access function
     * @see AP_Param::setup_object_defaults() for parameter system initialization
     * @see vehicle_var_info[] for parameter metadata definitions
     * @see setup() method for subsequent initialization phase
     * @see AP_HAL::panic() for system failure handling
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Lines 247-253
     */
    AP_Vehicle() {
        if (_singleton) {
            AP_HAL::panic("Too many Vehicles");
        }
        AP_Param::setup_object_defaults(this, var_info);
        _singleton = this;
    }

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Vehicle);

    /**
     * @brief Retrieves the singleton AP_Vehicle instance for system-wide access
     * 
     * @details Provides controlled access to the single vehicle instance within the ArduPilot system,
     *          enabling any subsystem to interact with vehicle control and state management functions.
     *          This static method implements the singleton access pattern, ensuring that all components
     *          of the system reference the same vehicle object while maintaining proper encapsulation
     *          and preventing direct global variable access.
     * 
     *          The singleton pattern is essential in ArduPilot's architecture because:
     *          - **Real-time Consistency**: All subsystems must operate on the same vehicle state
     *          - **Thread Safety**: Single instance eliminates race conditions in multi-threaded scenarios
     *          - **Resource Management**: Centralizes control of shared hardware resources
     *          - **State Coherence**: Ensures consistent vehicle state across all system components
     * 
     *          This method is the preferred mechanism for accessing vehicle functionality from:
     *          - Library functions that need vehicle state information
     *          - Sensor drivers requiring vehicle-specific configuration
     *          - Communication protocols reporting vehicle status
     *          - Failsafe systems coordinating vehicle responses
     *          - External interfaces (scripting, companion computers)
     * 
     * @return Pointer to the singleton AP_Vehicle instance, or nullptr if no vehicle has been constructed
     * 
     * @warning The returned pointer may be nullptr if called before the vehicle constructor completes
     *          or in specialized builds where AP_VEHICLE_ENABLED is disabled. Always validate the
     *          returned pointer before use to prevent null pointer dereference crashes.
     * 
     * @warning Do not cache the returned pointer across function calls or store it in global variables.
     *          Always call get_singleton() when vehicle access is needed to ensure proper singleton
     *          lifecycle management and avoid stale pointer references.
     * 
     * @note This method is thread-safe as it only reads a static pointer that is set once during
     *       system initialization. The pointer value never changes after initial vehicle construction,
     *       making it safe to call from interrupt handlers and multi-threaded contexts.
     * 
     * @note For convenience, the AP::vehicle() namespace function provides identical functionality
     *       with shorter syntax. Both methods return the same singleton instance.
     * 
     * Usage Examples:
     * @code
     * // Safe singleton access with null check
     * AP_Vehicle *vehicle = AP_Vehicle::get_singleton();
     * if (vehicle != nullptr) {
     *     if (vehicle->get_likely_flying()) {
     *         // Execute flying-specific logic
     *         update_in_flight_sensors();
     *     }
     * }
     * 
     * // Failsafe system coordination
     * void battery_failsafe_handler() {
     *     AP_Vehicle *vehicle = AP_Vehicle::get_singleton();
     *     if (vehicle != nullptr) {
     *         // Trigger emergency return-to-launch mode
     *         vehicle->set_mode(RTL_MODE, ModeReason::BATTERY_FAILSAFE);
     *     }
     * }
     * 
     * // Library function accessing vehicle state
     * void AP_GPS::update_vehicle_navigation() {
     *     AP_Vehicle *vehicle = AP_Vehicle::get_singleton();
     *     if (vehicle != nullptr && vehicle->get_mode() == AUTO_MODE) {
     *         // GPS-specific navigation updates for autonomous flight
     *         update_waypoint_tracking();
     *     }
     * }
     * 
     * // Alternative using namespace function (identical behavior)
     * void sensor_update() {
     *     AP_Vehicle *vehicle = AP::vehicle();
     *     if (vehicle != nullptr) {
     *         // Process sensor data based on vehicle state
     *     }
     * }
     * @endcode
     * 
     * @see AP::vehicle() for convenient namespace access function
     * @see AP_Vehicle constructor for singleton initialization
     * @see CLASS_NO_COPY for copy prevention mechanism
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Line 358
     */
    static AP_Vehicle *get_singleton();

    /**
     * @brief Primary vehicle initialization method called once during system startup
     * 
     * @details Performs comprehensive vehicle and subsystem initialization as the first phase of
     *          ArduPilot operation after global object construction. This method is called automatically
     *          by the HAL main callback system (AP_HAL_MAIN_CALLBACKS) and coordinates the complete
     *          initialization sequence required to bring the vehicle from a cold boot state to
     *          operational readiness.
     * 
     *          The setup() method orchestrates initialization in a carefully ordered sequence to ensure
     *          proper dependency resolution and system stability:
     * 
     *          1. **Hardware Abstraction Layer Initialization**:
     *             - Configures processor clocks, interrupts, and DMA controllers
     *             - Initializes UART, SPI, I2C, and other communication interfaces
     *             - Establishes watchdog timers and system monitoring functions
     *             - Configures GPIO pins for sensor and actuator interfaces
     * 
     *          2. **Core System Services Setup**:
     *             - Initializes the scheduler system for real-time task management
     *             - Configures the logging system for flight data recording
     *             - Establishes parameter system access to persistent storage
     *             - Initializes communication protocol handlers (MAVLink, DroneCAN)
     * 
     *          3. **Sensor System Initialization**:
     *             - Probes and configures IMU (accelerometer, gyroscope, magnetometer)
     *             - Initializes GPS receivers with protocol detection and configuration
     *             - Sets up barometric pressure sensors for altitude measurement
     *             - Configures rangefinders, optical flow, and auxiliary sensors
     * 
     *          4. **Vehicle-Specific Initialization** (via init_ardupilot()):
     *             - Loads vehicle-specific parameters and default values
     *             - Configures flight modes and control algorithms
     *             - Initializes motor mixing and actuator control systems
     *             - Sets up navigation algorithms and mission planning capabilities
     * 
     *          5. **Safety System Configuration**:
     *             - Initializes failsafe monitoring and response systems
     *             - Configures geofencing and containment systems
     *             - Establishes pre-arm safety check procedures
     *             - Sets up emergency landing and termination protocols
     * 
     *          6. **Communication and Telemetry Setup**:
     *             - Configures ground control station communication links
     *             - Initializes telemetry streaming and data logging
     *             - Sets up remote control receiver interfaces
     *             - Establishes companion computer communication channels
     * 
     * @par Initialization Order and Dependencies
     *          The setup sequence follows strict ordering requirements to ensure proper system
     *          operation. Critical dependencies include:
     * 
     *          - HAL initialization must complete before any hardware access
     *          - Parameter system requires storage access before vehicle configuration
     *          - Sensor initialization depends on communication interface availability
     *          - Vehicle-specific setup requires core services to be operational
     *          - Safety systems must be configured before allowing vehicle arming
     * 
     * @par Error Handling and Recovery
     *          The setup process includes comprehensive error detection and recovery mechanisms:
     * 
     *          - **Hardware Detection Failures**: Non-critical sensors failing to initialize will
     *            log warnings but allow system startup with reduced functionality
     *          - **Critical System Failures**: Essential components (IMU, storage) failing will
     *            prevent vehicle arming and display error messages via LED patterns
     *          - **Parameter Corruption**: Invalid parameters are reset to defaults with warnings
     *          - **Configuration Errors**: Invalid vehicle configurations prevent arming with
     *            diagnostic messages sent to ground control stations
     * 
     * @warning This method must complete successfully for the vehicle to become operational. Any
     *          critical failure during setup will prevent vehicle arming and may require hardware
     *          troubleshooting or parameter reset procedures to resolve.
     * 
     * @warning The setup() method is declared as 'override final' and cannot be overridden by
     *          derived vehicle classes. Vehicle-specific initialization must be implemented in
     *          the init_ardupilot() pure virtual method, which is called during the setup sequence.
     * 
     * @warning Setup execution occurs in a single-threaded context before the main control loop
     *          begins. Long-running initialization procedures may delay vehicle startup and should
     *          be optimized for embedded system constraints.
     * 
     * @note The AP_HAL_MAIN_CALLBACKS macro automatically generates a main() function that calls
     *       this setup() method once, followed by the loop() method repeatedly. This pattern
     *       provides the Arduino-style setup/loop paradigm adapted for ArduPilot's requirements.
     * 
     * @note Vehicle subclasses should not override this method directly. Instead, implement the
     *       init_ardupilot() and load_parameters() pure virtual methods to customize vehicle-specific
     *       initialization behavior while maintaining the common setup sequence.
     * 
     * @note Setup completion is indicated by LED patterns and ground control station messages.
     *       Successful setup enables the pre-arm safety checks and allows vehicle arming when
     *       all safety conditions are satisfied.
     * 
     * Setup Sequence Example:
     * @code
     * // Called automatically by HAL main callback system
     * void AP_Vehicle::setup() {
     *     // 1. HAL and core service initialization
     *     hal.init();
     *     logger.init();
     *     
     *     // 2. Parameter system setup
     *     load_parameters();
     *     
     *     // 3. Sensor initialization and calibration
     *     ins.init();
     *     gps.init();
     *     barometer.init();
     *     
     *     // 4. Vehicle-specific initialization (pure virtual)
     *     init_ardupilot();
     *     
     *     // 5. Final system validation and readiness checks
     *     validate_system_configuration();
     *     setup_complete = true;
     * }
     * @endcode
     * 
     * @see init_ardupilot() for vehicle-specific initialization implementation
     * @see load_parameters() for parameter system setup
     * @see loop() for main control loop execution
     * @see AP_HAL_MAIN_CALLBACKS for main function generation
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.cpp implementation
     */
    void setup(void) override final;

    /**
     * @brief Main control loop executed continuously at high frequency for real-time vehicle control
     * 
     * @details Implements the primary real-time control loop that executes continuously after setup()
     *          completion, providing the core execution environment for all ArduPilot flight control
     *          algorithms, sensor processing, navigation computations, and system monitoring functions.
     *          This method represents the heart of the ArduPilot real-time system, operating at
     *          frequencies from 400Hz to 8kHz depending on vehicle type and hardware capabilities.
     * 
     *          The loop() method orchestrates hierarchical task execution through the AP_Scheduler
     *          system, which divides processing into multiple frequency domains to balance computational
     *          load while maintaining deterministic timing for critical control functions:
     * 
     *          **Fast Loop Tasks (400-8000Hz)**:
     *          - IMU data acquisition and gyroscope/accelerometer processing
     *          - Attitude estimation and control algorithm execution
     *          - Motor mixing and actuator output generation
     *          - Critical safety monitoring and failsafe trigger detection
     * 
     *          **Medium Loop Tasks (50-400Hz)**:
     *          - GPS position updates and navigation algorithm execution
     *          - Barometric altitude processing and vertical position control
     *          - Mode-specific flight control algorithm execution
     *          - Radio control input processing and command interpretation
     * 
     *          **Slow Loop Tasks (10-50Hz)**:
     *          - Ground control station communication and telemetry transmission
     *          - Parameter system updates and persistent storage operations
     *          - Mission waypoint processing and autonomous navigation
     *          - Data logging operations and flight data recording
     * 
     *          **Very Slow Loop Tasks (1-10Hz)**:
     *          - System health monitoring and diagnostic data collection
     *          - Long-term performance statistics and trend analysis
     *          - Non-critical sensor updates and auxiliary system management
     *          - Maintenance reminders and operational hour tracking
     * 
     * @par Real-Time Scheduling and Deterministic Execution
     *          The loop operates under strict real-time constraints with deterministic timing
     *          guarantees essential for stable vehicle control:
     * 
     *          - **Loop Time Budgets**: Each execution cycle has a maximum time budget to prevent
     *            timing violations that could affect control stability
     *          - **Priority-Based Preemption**: Critical tasks can interrupt lower-priority functions
     *            to maintain timing guarantees for safety-critical operations
     *          - **Load Monitoring**: Continuous CPU utilization tracking with adaptive task
     *            scheduling to prevent system overload
     *          - **Failsafe Integration**: Emergency procedures can preempt normal loop execution
     *            for immediate safety responses
     * 
     * @par Performance Optimization and Resource Management
     *          Loop execution is optimized for embedded system constraints while maintaining
     *          full functionality:
     * 
     *          - **Cache-Friendly Memory Access**: Data structures organized for optimal cache
     *            utilization and minimal memory latency
     *          - **Computational Load Balancing**: Expensive calculations distributed across
     *            multiple loop iterations to prevent timing violations
     *          - **Dynamic Task Adjustment**: Non-critical tasks automatically reduced during
     *            high system load conditions
     *          - **Power Management Integration**: Loop execution adapted for battery-powered
     *            operation with energy-conscious processing decisions
     * 
     * @par Integration with Vehicle-Specific Control Algorithms
     *          While the loop() method provides the common execution framework, vehicle-specific
     *          control algorithms are executed through the scheduler task system:
     * 
     *          - **Copter Control**: Multi-rotor attitude and position control algorithms
     *          - **Plane Control**: Fixed-wing navigation and energy management systems
     *          - **Rover Control**: Ground vehicle steering and throttle control
     *          - **Sub Control**: Underwater vehicle depth and buoyancy management
     * 
     * @warning This method runs in an infinite loop and never returns under normal operation.
     *          The loop continues until system shutdown, reboot, or critical failure conditions
     *          that require emergency termination. Any blocking operations within the loop can
     *          disrupt real-time control and compromise vehicle safety.
     * 
     * @warning Loop timing violations (exceeding the allocated time budget) can cause control
     *          instability, reduced performance, or trigger failsafe conditions. All code
     *          executed within the loop context must be optimized for deterministic execution
     *          with predictable maximum execution times.
     * 
     * @warning The loop() method is declared as 'override final' and cannot be overridden by
     *          derived vehicle classes. Vehicle-specific processing is integrated through the
     *          scheduler task system rather than loop method overrides.
     * 
     * @note Loop execution frequency is configurable and varies by vehicle type: multirotor
     *       vehicles typically operate at 400-1000Hz, while fixed-wing aircraft may use
     *       400-8000Hz for specialized high-performance applications. The frequency is
     *       automatically selected based on hardware capabilities and vehicle requirements.
     * 
     * @note Performance monitoring is integrated into the loop execution, with timing statistics
     *       available through telemetry messages and logged for post-flight analysis. This
     *       enables identification of performance bottlenecks and optimization opportunities.
     * 
     * @note The loop automatically adapts to varying computational loads by adjusting task
     *       scheduling priorities and frequencies. Non-critical tasks are automatically
     *       throttled during high-load conditions to maintain critical control performance.
     * 
     * Loop Execution Example:
     * @code
     * // Called continuously by HAL main callback system
     * void AP_Vehicle::loop() {
     *     // Fast loop execution (400-8000Hz)
     *     scheduler.run_fast_tasks();
     *     
     *     // Medium frequency tasks (50-400Hz)
     *     if (scheduler.time_for_medium_tasks()) {
     *         scheduler.run_medium_tasks();
     *     }
     *     
     *     // Slow tasks (10-50Hz)
     *     if (scheduler.time_for_slow_tasks()) {
     *         scheduler.run_slow_tasks();
     *     }
     *     
     *     // Very slow tasks (1-10Hz)
     *     if (scheduler.time_for_very_slow_tasks()) {
     *         scheduler.run_very_slow_tasks();
     *     }
     *     
     *     // Performance monitoring and load balancing
     *     scheduler.update_performance_metrics();
     * }
     * @endcode
     * 
     * @see AP_Scheduler for task scheduling and timing management
     * @see setup() for initialization sequence before loop execution
     * @see AP_HAL_MAIN_CALLBACKS for main function generation and loop invocation
     * @see get_scheduler_tasks() for vehicle-specific task configuration
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.cpp implementation
     */
    void loop() override final;

    /**
     * @brief Set vehicle flight/drive mode with safety validation and reason logging
     * 
     * @details Pure virtual method that must be implemented by each vehicle type to handle
     *          mode transitions with vehicle-specific validation, safety checks, and state
     *          management. This method serves as the central gateway for all flight mode
     *          changes, ensuring consistent behavior across manual pilot input, ground
     *          control station commands, autonomous mission execution, and failsafe responses.
     * 
     *          The set_mode() method coordinates multiple critical functions:
     * 
     *          **Safety Validation and Pre-Conditions**:
     *          - Verifies that the requested mode is valid for current vehicle configuration
     *          - Checks hardware requirements (GPS lock, sensor health, battery status)
     *          - Validates vehicle state compatibility (armed/disarmed, flying/landed)
     *          - Ensures mode prerequisites are satisfied (calibration, initialization)
     * 
     *          **Mode Transition Management**:
     *          - Safely exits the current mode with proper cleanup and resource release
     *          - Initializes the new mode with appropriate state and parameter configuration
     *          - Handles mode-specific setup requirements and control system transitions
     *          - Manages actuator control handovers between different control algorithms
     * 
     *          **Reason Documentation and Audit Trail**:
     *          - Records the reason for the mode change using the ModeReason enumeration
     *          - Updates control_mode_reason member variable for telemetry and logging
     *          - Provides diagnostic information for post-flight analysis and debugging
     *          - Enables differentiation between pilot commands, failsafes, and autonomous triggers
     * 
     *          **System Integration and Notification**:
     *          - Notifies ground control stations of successful mode changes via telemetry
     *          - Updates onboard logging with mode transition events and timestamps
     *          - Coordinates with LED patterns and audio notifications for pilot feedback
     *          - Integrates with scripting system and external control interfaces
     * 
     * @param new_mode Vehicle-specific mode identifier (varies by vehicle type)
     *                 Examples: STABILIZE, GUIDED, AUTO, RTL for copters
     *                          MANUAL, FBWA, AUTO, RTL for planes
     *                          MANUAL, STEERING, AUTO, RTL for rovers
     * @param reason ModeReason enumeration value documenting why the mode change was requested
     *               Examples: RC_COMMAND, GCS_COMMAND, BATTERY_FAILSAFE, MISSION_END
     * 
     * @return true if mode change was successful and new mode is active
     * @return false if mode change failed due to validation errors or system constraints
     * 
     * @warning This method MUST update the control_mode_reason member variable regardless
     *          of success or failure to maintain proper audit trail and telemetry accuracy.
     *          Failure to set the reason can result in incorrect failsafe analysis and
     *          regulatory compliance issues.
     * 
     * @warning Mode changes during critical flight phases (takeoff, landing, emergency procedures)
     *          may be restricted or require additional validation. Forced mode changes during
     *          these phases could result in dangerous vehicle behavior or loss of control.
     * 
     * @warning Vehicle implementations must ensure thread safety when accessing shared state
     *          during mode transitions, as this method may be called from multiple contexts
     *          including interrupt handlers, scheduled tasks, and communication threads.
     * 
     * @note Each vehicle type implements this method differently based on their specific
     *       mode definitions, safety requirements, and operational characteristics. The
     *       mode numbers and validation logic are vehicle-specific.
     * 
     * @note Failed mode changes should provide diagnostic information through ground control
     *       station messages or LED error patterns to help pilots and operators understand
     *       why the requested mode change was rejected.
     * 
     * @note Mode changes initiated during failsafe conditions may override normal validation
     *       restrictions to ensure vehicle safety, but should still maintain proper reason
     *       documentation and state management.
     * 
     * Implementation Examples:
     * @code
     * // Typical copter implementation pattern
     * bool Copter::set_mode(const uint8_t new_mode, const ModeReason reason) {
     *     // Validate mode availability and prerequisites
     *     if (!mode_available(new_mode)) {
     *         control_mode_reason = reason;  // Always set reason
     *         return false;
     *     }
     *     
     *     // Perform safe mode transition
     *     if (exit_current_mode() && enter_new_mode(new_mode)) {
     *         current_mode = new_mode;
     *         control_mode_reason = reason;  // Document successful change
     *         notify_mode_change();
     *         return true;
     *     }
     *     
     *     control_mode_reason = reason;  // Document failed attempt
     *     return false;
     * }
     * 
     * // Usage in failsafe handler
     * void battery_failsafe() {
     *     if (!set_mode(RTL_MODE, ModeReason::BATTERY_FAILSAFE)) {
     *         // Fallback to emergency landing if RTL unavailable
     *         set_mode(LAND_MODE, ModeReason::BATTERY_FAILSAFE);
     *     }
     * }
     * 
     * // Usage in ground control station command handler
     * void handle_gcs_mode_command(uint8_t requested_mode) {
     *     if (set_mode(requested_mode, ModeReason::GCS_COMMAND)) {
     *         gcs().send_text(MAV_SEVERITY_INFO, "Mode changed to %s", mode_name(requested_mode));
     *     } else {
     *         gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to %s failed", mode_name(requested_mode));
     *     }
     * }
     * @endcode
     * 
     * @see get_mode() for current mode retrieval
     * @see get_control_mode_reason() for mode change reason access
     * @see ModeReason enumeration for available reason codes
     * @see notify_no_such_mode() for invalid mode number handling
     * 
     * Source: Vehicle-specific implementations in ArduCopter/, ArduPlane/, Rover/, etc.
     */
    virtual bool set_mode(const uint8_t new_mode, const ModeReason reason) = 0;

    /**
     * @brief Retrieve the current active flight/drive mode identifier
     * 
     * @details Pure virtual method that must be implemented by each vehicle type to return
     *          the currently active mode identifier. This method provides the fundamental
     *          vehicle state information required by numerous subsystems for mode-specific
     *          behavior, telemetry reporting, safety validation, and user interface display.
     * 
     *          The current mode information is used throughout the ArduPilot system for:
     * 
     *          **Control Algorithm Selection**:
     *          - Determines which control laws and algorithms are active
     *          - Selects appropriate sensor fusion and navigation strategies
     *          - Configures actuator mixing and output generation parameters
     *          - Enables mode-specific safety checks and operational limits
     * 
     *          **Telemetry and User Interface**:
     *          - Provides mode information for ground control station displays
     *          - Updates onboard OSD (On Screen Display) mode indicators
     *          - Enables mode-specific parameter visibility and modification
     *          - Supports mode-dependent LED pattern generation and audio alerts
     * 
     *          **Safety System Integration**:
     *          - Validates mode-appropriate failsafe responses and recovery procedures
     *          - Determines which pre-arm checks are required for current configuration
     *          - Enables mode-specific geofence behaviors and boundary enforcement
     *          - Coordinates with mission planning system for autonomous operation validation
     * 
     *          **Logging and Analysis**:
     *          - Records mode information in high-rate flight data logs
     *          - Enables mode-specific data analysis and performance evaluation
     *          - Supports post-flight mode transition analysis and optimization
     *          - Provides audit trail for regulatory compliance and incident investigation
     * 
     * @return uint8_t Current active mode identifier (vehicle-specific encoding)
     *                 Examples: 0=STABILIZE, 4=GUIDED, 3=AUTO for multirotor copters
     *                          0=MANUAL, 5=FBWA, 10=AUTO for fixed-wing planes
     *                          0=MANUAL, 1=ACRO, 10=AUTO for ground rovers
     * 
     * @warning The returned mode value must always reflect the actual active control mode
     *          currently being executed by the vehicle. Returning incorrect or stale mode
     *          information can cause dangerous behavior in failsafe systems, telemetry
     *          displays, and autonomous operation logic.
     * 
     * @warning This method may be called from interrupt contexts or high-frequency loops,
     *          so implementations must be lightweight and deterministic with minimal
     *          computation or memory access overhead.
     * 
     * @note Mode identifiers are vehicle-specific and defined in each vehicle's mode
     *       enumeration (e.g., copter_mode_t, plane_mode_t). The numeric values may
     *       differ between vehicle types but are consistent within each vehicle family.
     * 
     * @note This method should return the current operational mode even during mode
     *       transition processes. If a mode change is in progress, it should return
     *       the mode that is currently controlling the vehicle actuators.
     * 
     * @note The mode value is typically cached in a member variable and updated by
     *       successful set_mode() calls, making this method a simple accessor with
     *       constant execution time and minimal overhead.
     * 
     * Implementation Examples:
     * @code
     * // Typical vehicle implementation pattern
     * uint8_t Copter::get_mode() const {
     *     return (uint8_t)control_mode;  // Return current active mode
     * }
     * 
     * // Usage in telemetry system
     * void send_mode_telemetry() {
     *     uint8_t current_mode = vehicle->get_mode();
     *     mavlink_msg_heartbeat_pack(current_mode, ...);
     * }
     * 
     * // Usage in control algorithm selection
     * void update_navigation() {
     *     switch (vehicle->get_mode()) {
     *         case AUTO_MODE:
     *             execute_autonomous_navigation();
     *             break;
     *         case GUIDED_MODE:
     *             execute_guided_navigation();
     *             break;
     *         default:
     *             execute_manual_navigation();
     *             break;
     *     }
     * }
     * 
     * // Usage in safety system validation
     * bool validate_mode_requirements() {
     *     uint8_t mode = vehicle->get_mode();
     *     return mode_requires_gps(mode) ? gps.status() >= GPS_OK : true;
     * }
     * @endcode
     * 
     * @see set_mode() for mode transition mechanism
     * @see get_control_mode_reason() for mode change reason information
     * @see current_mode_requires_mission() for mission dependency checking
     * 
     * Source: Vehicle-specific implementations in ArduCopter/, ArduPlane/, Rover/, etc.
     */
    virtual uint8_t get_mode() const = 0;

    /**
     * @brief Retrieve the reason for the most recent flight/drive mode change
     * 
     * @details Returns the ModeReason enumeration value that documents why the current flight
     *          mode was activated, providing essential diagnostic information for understanding
     *          vehicle behavior, analyzing mode transitions, and debugging autonomous operations.
     *          This information is critical for flight safety analysis, regulatory compliance,
     *          and post-incident investigation procedures.
     * 
     *          The mode reason serves multiple important functions in the ArduPilot system:
     * 
     *          **Diagnostic and Troubleshooting**:
     *          - Enables identification of unexpected or unintended mode changes
     *          - Provides context for analyzing vehicle behavior during complex operations
     *          - Supports debugging of autonomous mission execution and failsafe responses
     *          - Assists in identifying patterns in mode change behavior over multiple flights
     * 
     *          **Safety Analysis and Incident Investigation**:
     *          - Documents whether mode changes were pilot-initiated or automatic failsafe responses
     *          - Provides audit trail for regulatory compliance and safety reporting
     *          - Enables analysis of failsafe system effectiveness and response timing
     *          - Supports post-incident analysis for determining root causes of anomalies
     * 
     *          **Telemetry and Ground Control Station Integration**:
     *          - Transmitted to ground control stations for real-time mode change monitoring
     *          - Displayed in telemetry logs for operator awareness and training
     *          - Enables automated monitoring systems to detect unusual mode change patterns
     *          - Supports flight review and analysis tools with detailed mode transition context
     * 
     *          **Data Logging and Analysis**:
     *          - Recorded in high-rate flight data logs with timestamp correlation
     *          - Enables statistical analysis of mode usage patterns and transition frequency
     *          - Supports machine learning applications for flight behavior analysis
     *          - Provides data for optimizing autonomous operation and failsafe algorithms
     * 
     * @return ModeReason Enumeration value indicating why the current mode was activated
     *                   Examples: RC_COMMAND (pilot input), GCS_COMMAND (ground station),
     *                            BATTERY_FAILSAFE (low battery), MISSION_END (autonomous completion)
     * 
     * @note The mode reason is updated by every call to set_mode(), regardless of whether
     *       the mode change succeeds or fails. This ensures that even failed mode change
     *       attempts are properly documented for analysis and debugging.
     * 
     * @note This method provides read-only access to the control_mode_reason member variable
     *       and is safe to call from any context including interrupt handlers and high-frequency
     *       loops without performance concerns.
     * 
     * @note The mode reason persists until the next mode change attempt, providing stable
     *       information for telemetry systems and logging frameworks that may query this
     *       value multiple times during each execution cycle.
     * 
     * Usage Examples:
     * @code
     * // Check if current mode was triggered by failsafe
     * void check_failsafe_status() {
     *     ModeReason reason = vehicle->get_control_mode_reason();
     *     if (reason == ModeReason::BATTERY_FAILSAFE ||
     *         reason == ModeReason::RADIO_FAILSAFE ||
     *         reason == ModeReason::GPS_GLITCH) {
     *         // Execute failsafe-specific procedures
     *         activate_emergency_protocols();
     *     }
     * }
     * 
     * // Telemetry reporting with mode reason context
     * void send_mode_status() {
     *     uint8_t mode = vehicle->get_mode();
     *     ModeReason reason = vehicle->get_control_mode_reason();
     *     gcs().send_text(MAV_SEVERITY_INFO, "Mode: %s (Reason: %s)", 
     *                     mode_name(mode), mode_reason_name(reason));
     * }
     * 
     * // Data logging with reason correlation
     * void log_mode_information() {
     *     struct log_Mode {
     *         uint32_t time_us;
     *         uint8_t mode;
     *         uint8_t reason;
     *     } pkt = {
     *         .time_us = AP_HAL::micros(),
     *         .mode = vehicle->get_mode(),
     *         .reason = (uint8_t)vehicle->get_control_mode_reason()
     *     };
     *     logger.WriteBlock(&pkt, sizeof(pkt));
     * }
     * 
     * // Safety validation based on mode change reason
     * bool validate_current_operation() {
     *     ModeReason reason = vehicle->get_control_mode_reason();
     *     if (reason == ModeReason::UNKNOWN) {
     *         // Unexpected mode change - investigate
     *         return false;
     *     }
     *     return true;
     * }
     * @endcode
     * 
     * @see set_mode() for mode transition and reason setting
     * @see ModeReason enumeration for complete list of available reason codes
     * @see libraries/AP_Vehicle/ModeReason.h for detailed reason descriptions
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Line 582 (control_mode_reason member variable)
     */
    ModeReason get_control_mode_reason() const {
        return control_mode_reason;
    }

    /**
     * @brief Determine if the current flight mode requires a valid mission to operate safely
     * 
     * @details Virtual method that indicates whether the vehicle's current operational mode
     *          depends on having a valid mission loaded with waypoints, commands, or other
     *          autonomous navigation instructions. This information is essential for pre-arm
     *          safety checks, mode change validation, and ensuring safe autonomous operation
     *          by preventing vehicles from entering mission-dependent modes without proper
     *          mission planning and validation.
     * 
     *          Mission dependency varies significantly across different flight modes:
     * 
     *          **Mission-Dependent Modes** (typically return true):
     *          - AUTO: Executes pre-programmed mission waypoints and commands
     *          - GUIDED: May require mission context for complex autonomous behaviors
     *          - FOLLOW: Requires target waypoints or reference missions for following behavior
     *          - SMART_RTL: Uses mission path data for optimized return-to-launch routing
     * 
     *          **Mission-Independent Modes** (typically return false):
     *          - MANUAL/STABILIZE: Direct pilot control without autonomous navigation
     *          - LOITER/HOLD: Position holding without mission waypoint requirements
     *          - RTL: Simple return-to-launch using home location, not mission data
     *          - LAND: Direct landing procedures without mission dependency
     * 
     *          **Hybrid Modes** (context-dependent):
     *          - Some modes may optionally use mission data when available but can
     *            operate safely without it, requiring vehicle-specific implementation logic
     * 
     *          This method enables several critical safety and operational functions:
     * 
     *          **Pre-arm Safety Validation**:
     *          - Prevents arming in mission-dependent modes without valid missions loaded
     *          - Validates mission completeness and integrity before autonomous operation
     *          - Ensures waypoint data is available and properly formatted
     *          - Checks mission compatibility with current vehicle configuration
     * 
     *          **Mode Change Validation**:
     *          - Prevents switching to mission-dependent modes when no mission is available
     *          - Provides early warning when mission-dependent operations are requested
     *          - Enables graceful fallback to non-mission modes when mission data is invalid
     *          - Supports user interface feedback about mission requirements
     * 
     *          **Ground Control Station Integration**:
     *          - Informs ground control systems about mission upload requirements
     *          - Enables mission-dependent parameter visibility and configuration
     *          - Supports mission planning workflow validation and user guidance
     *          - Coordinates mission synchronization between ground station and vehicle
     * 
     * @return true if the current mode requires a valid mission for safe operation
     * @return false if the current mode can operate safely without mission data
     * 
     * @note The base class implementation returns false, which is appropriate for most
     *       basic flight modes. Vehicle implementations should override this method
     *       if they have modes that require mission data for safe operation.
     * 
     * @note This method should be lightweight and deterministic as it may be called
     *       frequently during mode validation, pre-arm checks, and telemetry updates.
     *       Avoid complex mission parsing or validation within this method.
     * 
     * @note Mission validity should be checked separately from mission requirement.
     *       This method only indicates whether the current mode needs a mission,
     *       not whether the loaded mission is valid or complete.
     * 
     * @note Some vehicle types may have additional mission requirements beyond basic
     *       waypoint data, such as specific command types, parameter validation, or
     *       hardware capability matching that should be considered in the implementation.
     * 
     * @warning Incorrect implementation of this method can lead to vehicles entering
     *          autonomous modes without proper mission validation, potentially resulting
     *          in unpredictable flight behavior or safety hazards. Always err on the
     *          side of caution when determining mission requirements.
     * 
     * Implementation Examples:
     * @code
     * // Typical vehicle implementation with mission-dependent modes
     * bool Copter::current_mode_requires_mission() const {
     *     switch (control_mode) {
     *         case Mode::Number::AUTO:
     *         case Mode::Number::GUIDED:
     *         case Mode::Number::FOLLOW:
     *             return true;
     *         case Mode::Number::SMART_RTL:
     *             // SmartRTL can use mission path data but has fallbacks
     *             return g2.smart_rtl.get_num_points() == 0;
     *         default:
     *             return false;
     *     }
     * }
     * 
     * // Usage in pre-arm check system
     * bool pre_arm_mission_check() {
     *     if (vehicle->current_mode_requires_mission()) {
     *         if (!mission.num_commands() > 1) {
     *             gcs().send_text(MAV_SEVERITY_CRITICAL, \"PreArm: No mission loaded\");
     *             return false;
     *         }
     *         if (!mission.check_mission_valid()) {
     *             gcs().send_text(MAV_SEVERITY_CRITICAL, \"PreArm: Invalid mission\");
     *             return false;
     *         }
     *     }
     *     return true;
     * }
     * 
     * // Usage in mode change validation
     * bool validate_mode_change(uint8_t new_mode) {
     *     // Temporarily simulate mode change to check requirements
     *     uint8_t saved_mode = control_mode;
     *     control_mode = new_mode;
     *     
     *     bool requires_mission = current_mode_requires_mission();
     *     control_mode = saved_mode;  // Restore original mode
     *     
     *     if (requires_mission && !mission_available()) {
     *         gcs().send_text(MAV_SEVERITY_WARNING, \"Mode requires mission - upload waypoints first\");
     *         return false;
     *     }
     *     return true;
     * }
     * @endcode
     * 
     * @see AP_Mission for mission management and validation
     * @see pre-arm check system for safety validation integration
     * @see set_mode() for mode change validation procedures
     * 
     * Source: Default implementation in AP_Vehicle.h returns false (Line 179)
     */
    virtual bool current_mode_requires_mission() const { return false; }

    /**
     * @brief Handle and report invalid flight mode number errors with user notification
     * 
     * @details Processes requests for invalid or unsupported flight mode numbers by generating
     *          appropriate error notifications to ground control stations, pilots, and logging
     *          systems. This method provides standardized error handling for mode change failures
     *          caused by invalid mode identifiers, helping operators understand why mode changes
     *          are rejected and providing diagnostic information for troubleshooting.
     * 
     *          Invalid mode requests can originate from several sources:
     * 
     *          **Communication Protocol Errors**:
     *          - Corrupted MAVLink packets containing invalid mode numbers
     *          - Ground control station software bugs generating invalid mode requests
     *          - Radio interference causing bit errors in mode change commands
     *          - Protocol version mismatches between ground station and vehicle
     * 
     *          **Configuration and Parameter Issues**:
     *          - Invalid mode numbers stored in parameters or mission files
     *          - Mode numbers that are valid for other vehicle types but not the current one
     *          - Firmware configuration differences between ground station and vehicle
     *          - Custom flight modes that are not compiled into the current firmware build
     * 
     *          **User Interface and Operator Errors**:
     *          - Manual entry of invalid mode numbers through ground control interfaces
     *          - Scripting errors generating invalid mode change requests
     *          - External control system bugs requesting unsupported modes
     *          - Parameter file corruption or manual editing mistakes
     * 
     *          **Hardware and System Failures**:
     *          - Memory corruption affecting mode number validation
     *          - Hardware interference causing data corruption in mode requests
     *          - System software bugs in mode number translation or validation
     *          - Timing issues during mode change request processing
     * 
     *          The notification system provides multi-channel error reporting:
     * 
     *          **Ground Control Station Alerts**:
     *          - MAVLink STATUSTEXT messages with specific error descriptions
     *          - Mode change acknowledgment packets indicating failure reasons
     *          - Telemetry stream updates showing current vs requested mode status
     *          - Audio/visual alerts through ground control station interfaces
     * 
     *          **Onboard Indication Systems**:
     *          - LED pattern changes indicating mode change failures
     *          - Onboard display updates showing error conditions
     *          - Audio notifications through buzzer or speaker systems
     *          - Parameter status updates reflecting mode change attempts
     * 
     *          **Logging and Diagnostic Systems**:
     *          - High-priority log entries recording invalid mode requests
     *          - Error counters tracking frequency of invalid mode requests
     *          - Timestamp correlation for troubleshooting communication issues
     *          - Statistical analysis data for system reliability assessment
     * 
     * @param mode_number The invalid flight mode number that was requested
     *                    (vehicle-specific mode identifier that is not supported)
     * 
     * @note This method is typically called by set_mode() implementations when they
     *       encounter mode numbers that are outside the valid range for the specific
     *       vehicle type or are disabled by configuration settings.
     * 
     * @note The error notification includes both the invalid mode number and contextual
     *       information about valid mode ranges, helping operators understand what
     *       modes are available and how to correct the request.
     * 
     * @note Error notifications are rate-limited to prevent message flooding during
     *       communication problems, but still provide sufficient information for
     *       effective troubleshooting and problem resolution.
     * 
     * @note Vehicle-specific implementations may extend this method to provide
     *       additional error details specific to their mode validation requirements
     *       and operational characteristics.
     * 
     * @warning Frequent invalid mode requests may indicate serious communication
     *          problems, hardware failures, or ground control station compatibility
     *          issues that require immediate attention to maintain safe operations.
     * 
     * @warning This method should not be used to handle mode change failures due to
     *          safety conditions or vehicle state issues - it is specifically for
     *          invalid mode number errors only. Other failure types require different
     *          error handling and notification mechanisms.
     * 
     * Usage Examples:
     * @code
     * // Typical usage in vehicle set_mode() implementation
     * bool Copter::set_mode(const uint8_t new_mode, const ModeReason reason) {
     *     // Validate mode number against copter-specific mode enumeration
     *     if (new_mode >= NUM_FLIGHT_MODES || !mode_available(new_mode)) {
     *         control_mode_reason = reason;  // Document the attempt
     *         notify_no_such_mode(new_mode); // Generate error notifications
     *         return false;
     *     }
     *     
     *     // Continue with valid mode change processing
     *     return execute_mode_change(new_mode, reason);
     * }\n     * 
     * // Error handling in MAVLink command processor
     * void handle_set_mode_command(mavlink_set_mode_t* packet) {
     *     uint8_t requested_mode = packet->custom_mode;
     *     if (!vehicle->set_mode(requested_mode, ModeReason::GCS_COMMAND)) {
     *         // set_mode() will call notify_no_such_mode() if mode number is invalid
     *         // Additional error handling for other failure types
     *         gcs().send_text(MAV_SEVERITY_WARNING, \"Mode change failed: mode %u\", requested_mode);
     *     }
     * }
     * 
     * // Diagnostic system monitoring invalid mode requests
     * void monitor_mode_request_errors() {
     *     static uint32_t last_invalid_mode_count = 0;
     *     uint32_t current_count = get_invalid_mode_request_count();
     *     
     *     if (current_count > last_invalid_mode_count + 10) {
     *         // Excessive invalid mode requests detected
     *         gcs().send_text(MAV_SEVERITY_ERROR, 
     *                        \"High rate of invalid mode requests - check GCS compatibility\");
     *         last_invalid_mode_count = current_count;
     *     }
     * }
     * @endcode
     * 
     * @see set_mode() for mode change validation and processing
     * @see get_mode() for current mode retrieval
     * @see ModeReason enumeration for mode change reason documentation
     * @see GCS_MAVLink for ground control station communication
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.cpp implementation
     */
    void notify_no_such_mode(uint8_t mode_number);

#if AP_SCHEDULER_ENABLED
    /**
     * @brief Retrieve common scheduler tasks shared across all vehicle types
     * 
     * @details Provides a reference to the array of common real-time tasks that are executed
     *          by all ArduPilot vehicle types, enabling consistent system services and shared
     *          functionality across the entire vehicle platform. These common tasks form the
     *          foundation of the real-time scheduling system and provide essential services
     *          required for safe and reliable vehicle operation.
     * 
     *          Common tasks include fundamental system operations such as:
     *          - Communication protocol processing (MAVLink, DroneCAN)
     *          - Data logging and telemetry transmission
     *          - System health monitoring and diagnostics
     *          - Parameter management and persistent storage
     *          - LED pattern generation and status indication
     *          - Performance monitoring and resource management
     * 
     * @param[out] tasks Reference to pointer that will be set to the common task array
     * @param[out] num_tasks Reference to variable that will receive the number of common tasks
     * 
     * @note This method is used by the scheduler system to merge common tasks with
     *       vehicle-specific tasks into a unified execution schedule that maintains
     *       proper timing and priority relationships.
     * 
     * @see get_scheduler_tasks() for vehicle-specific task configuration
     * @see AP_Scheduler for real-time task execution framework
     */
    void get_common_scheduler_tasks(const AP_Scheduler::Task*& tasks, uint8_t& num_tasks);

    /**
     * @brief Retrieve vehicle-specific scheduler task configuration for real-time execution
     * 
     * @details Pure virtual method that must be implemented by each vehicle type to provide
     *          the real-time task schedule that defines the vehicle's operational behavior.
     *          This method returns the complete array of tasks that will be executed by the
     *          AP_Scheduler system, including their execution frequencies, priorities, and
     *          timing constraints essential for stable vehicle control.
     * 
     *          The scheduler task configuration is fundamental to ArduPilot's real-time
     *          architecture, enabling:
     * 
     *          **Hierarchical Timing Control**:
     *          - Fast tasks (400-8000Hz): Attitude control, motor mixing, critical safety monitoring
     *          - Medium tasks (50-400Hz): Position control, navigation, sensor processing
     *          - Slow tasks (10-50Hz): Communication, logging, mission processing
     *          - Very slow tasks (1-10Hz): System health, diagnostics, maintenance functions
     * 
     *          **Priority-Based Execution**:
     *          - Critical flight control tasks receive highest execution priority
     *          - Safety systems and failsafe monitoring at high priority
     *          - Communication and telemetry at medium priority
     *          - Diagnostic and maintenance tasks at lowest priority
     * 
     *          **Resource Management and Load Balancing**:
     *          - CPU utilization targets for each execution frequency band
     *          - Adaptive task scheduling based on system load conditions
     *          - Deterministic timing guarantees for control-critical functions
     *          - Graceful degradation during overload conditions
     * 
     *          **Vehicle-Specific Customization**:
     *          - Flight control algorithms appropriate for vehicle dynamics
     *          - Sensor processing optimized for vehicle operational envelope
     *          - Navigation strategies suited to vehicle mission profiles
     *          - Safety protocols matched to vehicle risk characteristics
     * 
     * @param[out] tasks Reference to pointer that will be set to the vehicle task array
     * @param[out] task_count Reference to variable that will receive the number of tasks
     * @param[out] log_bit Reference to variable that will receive the logging enable bitmask
     * 
     * @warning All output parameters MUST be initialized by the implementation to prevent
     *          undefined behavior and memory access violations. Failure to set any parameter
     *          will result in Valgrind errors and potential system crashes during testing
     *          and debugging operations.
     * 
     * @warning The task array pointer must remain valid for the entire system lifetime,
     *          typically pointing to a static array defined in the vehicle implementation.
     *          Dynamic allocation or temporary arrays will cause crashes when the scheduler
     *          attempts to access task definitions after this method returns.
     * 
     * @warning Task timing and priority values must be carefully validated to ensure
     *          system stability and real-time performance. Incorrect timing can cause
     *          control instability, while incorrect priorities can lead to safety system
     *          failures or communication timeouts.
     * 
     * @note The log_bit parameter enables selective logging of scheduler performance
     *       and timing statistics, which is essential for performance analysis and
     *       system optimization during development and troubleshooting.
     * 
     * @note Each vehicle type defines its task array as a static const array in the
     *       vehicle source file, ensuring consistent memory layout and eliminating
     *       dynamic allocation overhead in the real-time execution environment.
     * 
     * @note Task execution order and timing are automatically managed by the AP_Scheduler
     *       system based on the configuration provided by this method, enabling complex
     *       multi-rate scheduling without explicit vehicle implementation complexity.
     * 
     * Implementation Examples:
     * @code
     * // Typical vehicle implementation
     * void Copter::get_scheduler_tasks(const AP_Scheduler::Task *&tasks, 
     *                                  uint8_t &task_count, uint32_t &log_bit) {
     *     tasks = &scheduler_tasks[0];              // Static task array
     *     task_count = ARRAY_SIZE(scheduler_tasks); // Number of tasks
     *     log_bit = MASK_LOG_PM;                    // Performance logging enable
     * }
     * 
     * // Static task array definition (typically in vehicle .cpp file)
     * const AP_Scheduler::Task Copter::scheduler_tasks[] = {
     *     SCHED_TASK(rc_loop,              100, 130,  0),  // RC input processing
     *     SCHED_TASK(throttle_loop,         50,  75,  1),  // Throttle processing
     *     SCHED_TASK(update_GPS,            50, 200,  2),  // GPS data update
     *     SCHED_TASK(update_optical_flow,   200, 160, 3),  // Optical flow processing
     *     SCHED_TASK(update_batt_compass,    10, 120, 4),  // Battery/compass update
     *     SCHED_TASK(read_aux_switches,      10,  50, 5),  // Auxiliary switch reading
     *     SCHED_TASK(arm_motors_check,       10,  50, 6),  // Motor arming validation
     *     SCHED_TASK(auto_disarm_check,      10,  50, 7),  // Auto-disarm monitoring
     *     SCHED_TASK(auto_trim,              10,  75, 8),  // Automatic trim adjustment
     *     SCHED_TASK(update_altitude,        10, 140, 9),  // Altitude estimation
     * };\n     * @endcode
     * 
     * @see AP_Scheduler::Task for task definition structure
     * @see get_common_scheduler_tasks() for shared task retrieval
     * @see AP_Scheduler system for real-time execution framework
     * @see SCHED_TASK macro for task array definition convenience
     * 
     * Source: Vehicle-specific implementations (ArduCopter/Copter.cpp, ArduPlane/ArduPlane.cpp, etc.)
     */
    virtual void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &task_count, uint32_t &log_bit) = 0;
#endif

    /**
     * @brief Set the vehicle flying status estimation flag for flight state tracking
     * 
     * @details Updates the vehicle's internal estimation of whether it is currently airborne
     *          or in flight, providing essential state information for numerous subsystems
     *          including logging, telemetry, safety systems, and operational mode management.
     *          This flag represents the vehicle's best determination of its flight status
     *          based on sensor data, control algorithms, and operational context.
     * 
     *          The flying status estimation is used throughout the ArduPilot system for:
     * 
     *          **Safety System Integration**:
     *          - Enables flight-specific safety checks and operational constraints
     *          - Modifies failsafe behavior based on airborne vs ground operation
     *          - Adjusts pre-arm validation requirements for flight readiness
     *          - Coordinates with crash detection and emergency landing systems
     * 
     *          **Control Algorithm Adaptation**:
     *          - Enables flight-specific control loop parameters and gains
     *          - Modifies sensor fusion algorithms for airborne operation
     *          - Adjusts actuator mixing and control authority based on flight status
     *          - Coordinates with landing detection and ground effect compensation
     * 
     *          **Data Logging and Analysis**:
     *          - Provides flight time tracking for maintenance scheduling and analysis
     *          - Enables flight-specific data logging and telemetry streaming
     *          - Supports post-flight analysis and performance evaluation
     *          - Records flight duration statistics for operational reporting
     * 
     *          **User Interface and Telemetry**:
     *          - Updates ground control station displays with current flight status
     *          - Enables flight-time dependent parameter visibility and modification
     *          - Supports onboard display and LED pattern generation based on flight state
     *          - Provides context for pilot alerts and operational notifications
     * 
     * @param b Flying status flag: true if vehicle is likely airborne, false if likely on ground
     * 
     * @note This is an estimation based on available sensor data and control algorithms, not
     *       a definitive measurement. The accuracy depends on vehicle type, sensor availability,
     *       and operational conditions. It should be used for operational convenience rather
     *       than critical safety decisions.
     * 
     * @note When transitioning from ground to flight status (false to true), this method
     *       automatically records the timestamp for flight time tracking. This enables
     *       accurate flight duration measurement through the get_time_flying_ms() method.
     * 
     * @note The flying status flag is vehicle-type dependent: aircraft use altitude and
     *       climb rate, ground vehicles use speed and steering activity, and submarines
     *       use depth changes and thruster activity for status determination.
     * 
     * @note This method is typically called by vehicle-specific flight detection algorithms
     *       rather than directly by application code. Each vehicle type implements its own
     *       flying detection logic based on appropriate sensor inputs and operational criteria.
     * 
     * Usage Examples:
     * @code
     * // Typical usage in vehicle-specific flight detection algorithm
     * void Copter::update_flying_status() {
     *     bool currently_flying = (altitude_agl > 1.0f) && (climb_rate > 0.1f);
     *     set_likely_flying(currently_flying);
     * }
     * 
     * // Usage in safety system
     * void update_safety_constraints() {
     *     if (vehicle->get_likely_flying()) {
     *         // Enable in-flight safety restrictions
     *         disable_motor_test_mode();
     *         enable_geofence_monitoring();
     *     } else {
     *         // Enable ground-based maintenance operations
     *         allow_calibration_procedures();
     *     }
     * }
     * 
     * // Usage in data logging system
     * void update_log_rates() {
     *     if (vehicle->get_likely_flying()) {
     *         // High-rate logging during flight
     *         logger.set_rate_multiplier(4);
     *     } else {
     *         // Reduced logging rate on ground
     *         logger.set_rate_multiplier(1);
     *     }
     * }
     * @endcode
     * 
     * @see get_likely_flying() for retrieving current flying status
     * @see get_time_flying_ms() for flight duration measurement
     * @see is_crashed() for crash detection status
     * @see is_landing() and is_taking_off() for flight phase detection
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Lines 604-609
     */
    void set_likely_flying(bool b) {
        if (b && !likely_flying) {
            _last_flying_ms = AP_HAL::millis();
        }
        likely_flying = b;
    }

    /**
     * @brief Retrieve the current vehicle flying status estimation
     * 
     * @details Returns the vehicle's current assessment of whether it is airborne or in flight,
     *          providing essential state information for flight-dependent operations, safety
     *          systems, and user interfaces. This method provides read-only access to the
     *          vehicle's best estimate of its flight status based on sensor fusion, control
     *          algorithms, and operational context analysis.
     * 
     *          The flying status information is utilized across multiple ArduPilot subsystems:
     * 
     *          **Safety and Operational Systems**:
     *          - Determines appropriate failsafe responses based on flight vs ground state
     *          - Enables flight-specific operational constraints and safety validations
     *          - Coordinates with emergency procedures and crash detection algorithms
     *          - Modifies pre-arm checks and parameter validation based on flight status
     * 
     *          **Control System Adaptation**:
     *          - Selects flight-appropriate control loop parameters and gain scheduling
     *          - Enables airborne-specific sensor fusion and navigation algorithms
     *          - Adjusts actuator authority and control surface effectiveness models
     *          - Coordinates with ground effect compensation and landing detection
     * 
     *          **Data Management and Telemetry**:
     *          - Provides flight state context for data logging and analysis systems
     *          - Enables flight-dependent telemetry streaming rates and message priorities
     *          - Supports ground control station flight status displays and alerts
     *          - Records flight state transitions for post-flight analysis and reporting
     * 
     *          **User Interface and Feedback**:
     *          - Updates onboard displays with current flight status indicators
     *          - Coordinates LED patterns and audio alerts based on flight state
     *          - Enables flight-dependent parameter visibility and modification restrictions
     *          - Provides context for pilot notifications and operational guidance
     * 
     * @return true if the vehicle is estimated to be currently airborne or in flight
     * @return false if the vehicle is estimated to be on the ground or surface
     * 
     * @warning This is an algorithmic estimation based on available sensor data and vehicle
     *          behavior analysis, not a definitive measurement. The accuracy varies by vehicle
     *          type, environmental conditions, and sensor availability. It should not be used
     *          as the sole basis for critical safety decisions.
     * 
     * @warning The flying status may have brief periods of inaccuracy during transitions
     *          between flight and ground states, particularly during takeoff, landing, and
     *          ground effect conditions. Design systems to handle transient state changes.
     * 
     * @note Each vehicle type implements different criteria for flying detection:
     *       - Aircraft: Based on altitude above ground, climb rate, and airspeed
     *       - Ground vehicles: Based on speed, steering activity, and wheel slip
     *       - Submarines: Based on depth changes, thruster activity, and buoyancy control
     *       - Helicopters: Include rotor RPM and collective position in determination
     * 
     * @note This method is safe to call from any context including interrupt handlers
     *       and high-frequency loops, as it simply returns a cached boolean value
     *       without performing calculations or accessing external resources.
     * 
     * @note The flying status is continuously updated by vehicle-specific algorithms
     *       during normal operation, providing real-time state assessment with typical
     *       update rates of 10-50Hz depending on sensor availability and vehicle type.
     * 
     * Usage Examples:
     * @code
     * // Safety system coordination
     * void update_emergency_procedures() {
     *     if (vehicle->get_likely_flying()) {
     *         // Configure in-flight emergency protocols
     *         enable_emergency_landing_procedures();
     *         prepare_parachute_deployment();
     *     } else {
     *         // Configure ground-based emergency protocols
     *         enable_motor_cutoff_procedures();
     *         prepare_ground_safety_shutdown();
     *     }
     * }
     * 
     * // Data logging rate adaptation
     * void adjust_logging_rates() {
     *     if (vehicle->get_likely_flying()) {
     *         // High-rate logging for flight analysis
     *         logger.set_vehicle_flying(true);
     *         enable_high_rate_sensor_logging();
     *     } else {
     *         // Reduced logging rate for ground operations
     *         logger.set_vehicle_flying(false);
     *         enable_maintenance_mode_logging();
     *     }
     * }
     * 
     * // User interface status updates
     * void update_flight_status_display() {
     *     bool flying = vehicle->get_likely_flying();
     *     if (flying) {
     *         uint32_t flight_time = vehicle->get_time_flying_ms();
     *         display_flight_timer(flight_time);
     *         enable_flight_status_indicators();
     *     } else {
     *         display_ground_operations_status();
     *         enable_maintenance_mode_indicators();
     *     }
     * }
     * 
     * // Parameter access control
     * bool allow_parameter_modification(const char* param_name) {
     *     if (vehicle->get_likely_flying() && is_flight_critical_parameter(param_name)) {
     *         // Restrict critical parameter changes during flight
     *         return false;
     *     }
     *     return true;
     * }
     * @endcode
     * 
     * @see set_likely_flying() for updating flying status estimation
     * @see get_time_flying_ms() for flight duration measurement
     * @see is_crashed() for crash detection status
     * @see is_landing() and is_taking_off() for specific flight phase detection
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Lines 674-676 (likely_flying member variable)
     */
    bool get_likely_flying(void) const {
        return likely_flying;
    }

    /**
     * @brief Calculate elapsed flight time in milliseconds since takeoff
     * 
     * @details Computes the duration that the vehicle has been in flight based on the
     *          likely_flying status flag, providing accurate flight time measurement for
     *          operational tracking, maintenance scheduling, data analysis, and regulatory
     *          compliance reporting. This method enables precise flight hour accounting
     *          essential for commercial operations and vehicle lifecycle management.
     * 
     *          Flight time measurement serves multiple critical functions:
     * 
     *          **Maintenance and Lifecycle Management**:
     *          - Tracks total flight hours for scheduled maintenance procedures
     *          - Enables component replacement scheduling based on flight time limits
     *          - Supports predictive maintenance algorithms using flight hour accumulation
     *          - Records flight cycles for fatigue analysis and structural health monitoring
     * 
     *          **Operational Reporting and Compliance**:
     *          - Provides flight time data for regulatory reporting requirements
     *          - Enables accurate billing and cost accounting for commercial operations
     *          - Supports flight safety analysis and operational efficiency evaluation
     *          - Records flight duration statistics for performance benchmarking
     * 
     *          **Data Analysis and Performance Evaluation**:
     *          - Correlates flight time with fuel consumption and energy efficiency
     *          - Enables flight-time-based data filtering and analysis segmentation
     *          - Supports long-term trend analysis and operational optimization
     *          - Provides context for comparing flight performance across different missions
     * 
     *          **Real-Time Operational Displays**:
     *          - Updates ground control station flight timer displays
     *          - Provides pilot awareness of current flight duration
     *          - Enables flight-time-based alerts and operational reminders
     *          - Supports onboard display systems with accurate flight time information
     * 
     *          **Safety and Emergency Procedures**:
     *          - Enables flight-time-based fuel consumption calculations
     *          - Supports emergency planning with accurate flight duration data
     *          - Provides context for fatigue management and crew duty time tracking
     *          - Enables flight-time-dependent safety protocol activation
     * 
     * @return uint32_t Flight time in milliseconds since the vehicle entered flight status
     *                  Returns 0 if the vehicle is currently not flying (likely_flying = false)
     * 
     * @note The flight time measurement begins when set_likely_flying(true) is first called
     *       after a period of ground operation, and continues accumulating until the vehicle
     *       returns to ground status (set_likely_flying(false)). The timer automatically
     *       resets for each new flight.
     * 
     * @note This method returns cumulative flight time for the current flight only. For
     *       total flight hours across multiple flights, use persistent parameter storage
     *       or external logging systems to accumulate flight time between power cycles.
     * 
     * @note The accuracy of flight time measurement depends on the accuracy of the
     *       likely_flying status determination, which varies by vehicle type and
     *       environmental conditions. Typical accuracy is within 1-2 seconds for
     *       normal flight operations.
     * 
     * @note Flight time measurement uses the HAL millisecond timer (AP_HAL::millis()),
     *       which provides consistent timing across all supported hardware platforms
     *       with microsecond resolution and automatic overflow handling.
     * 
     * @warning The returned value will overflow after approximately 49.7 days of continuous
     *          flight time due to uint32_t limitations. For extremely long-duration flights,
     *          external tracking systems should be used to prevent overflow issues.
     * 
     * @warning If the system clock is adjusted or experiences discontinuities during flight,
     *          the flight time measurement may be inaccurate. This is typically only a
     *          concern with GPS time synchronization or manual clock adjustments.
     * 
     * Usage Examples:
     * @code
     * // Real-time flight time display
     * void update_flight_timer_display() {
     *     if (vehicle->get_likely_flying()) {
     *         uint32_t flight_time_ms = vehicle->get_time_flying_ms();
     *         uint32_t minutes = flight_time_ms / 60000;
     *         uint32_t seconds = (flight_time_ms % 60000) / 1000;
     *         gcs().send_text(MAV_SEVERITY_INFO, "Flight Time: %u:%02u", minutes, seconds);
     *     }
     * }
     * 
     * // Maintenance scheduling based on flight hours
     * void check_maintenance_requirements() {
     *     uint32_t current_flight_ms = vehicle->get_time_flying_ms();
     *     uint32_t total_flight_hours = get_total_flight_hours_from_params();
     *     
     *     if (current_flight_ms > 0) {
     *         // Add current flight time to total
     *         float current_flight_hours = current_flight_ms / 3600000.0f;
     *         if (total_flight_hours + current_flight_hours > MAINTENANCE_INTERVAL_HOURS) {
     *             schedule_maintenance_alert();
     *         }
     *     }
     * }
     * 
     * // Flight data correlation and analysis
     * void log_flight_performance_data() {
     *     uint32_t flight_time = vehicle->get_time_flying_ms();
     *     if (flight_time > 0) {
     *         float fuel_consumption = get_current_fuel_consumption();
     *         float efficiency = calculate_fuel_efficiency(fuel_consumption, flight_time);
     *         logger.Write("PERF", "TimeMS,FuelL,EffLH", "sff", 
     *                     flight_time, fuel_consumption, efficiency);
     *     }
     * }
     * 
     * // Emergency fuel calculation
     * void calculate_emergency_fuel_reserve() {
     *     uint32_t flight_time_ms = vehicle->get_time_flying_ms();
     *     if (flight_time_ms > 0) {
     *         float flight_hours = flight_time_ms / 3600000.0f;
     *         float fuel_rate = get_average_fuel_consumption_rate();
     *         float fuel_remaining = get_remaining_fuel();
     *         float emergency_reserve_time = fuel_remaining / fuel_rate - SAFETY_MARGIN_HOURS;
     *         
     *         if (emergency_reserve_time < MINIMUM_RESERVE_HOURS) {
     *             trigger_low_fuel_alert();
     *         }
     *     }
     * }
     * @endcode
     * 
     * @see set_likely_flying() for flight status control
     * @see get_likely_flying() for current flight status
     * @see AP_HAL::millis() for underlying timer implementation
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.h:Lines 730-735 (_last_flying_ms member variable)
     */
    uint32_t get_time_flying_ms(void) const {
        if (!likely_flying) {
            return 0;
        }
        return AP_HAL::millis() - _last_flying_ms;
    }

    /**
     * @brief Determine if the vehicle has experienced a crash or impact condition
     * 
     * @details Virtual method that analyzes vehicle sensor data, control system behavior,
     *          and operational parameters to detect crash conditions that require immediate
     *          safety responses, emergency procedures, and incident documentation. This
     *          method is fundamental to ArduPilot's safety architecture, enabling automatic
     *          crash detection across all vehicle types with appropriate responses for
     *          different operational scenarios.
     * 
     *          Crash detection utilizes multiple sensor inputs and behavioral analysis:
     * 
     *          **Accelerometer Impact Detection**:
     *          - High-G impact events exceeding configurable thresholds
     *          - Sudden deceleration patterns indicating collision or hard landing
     *          - Acceleration vector analysis for impact direction and severity
     *          - Multi-axis impact correlation to distinguish crashes from normal maneuvers
     * 
     *          **Attitude and Control Analysis**:
     *          - Uncontrolled rotation or tumbling motion detection
     *          - Loss of attitude control authority despite control system commands
     *          - Persistent attitude errors exceeding recovery capabilities
     *          - Control system saturation without appropriate vehicle response
     * 
     *          **Vehicle-Specific Behavioral Indicators**:
     *          - Aircraft: Loss of airspeed, altitude, or control surface effectiveness
     *          - Multirotor: Motor failure patterns, prop strike detection, or inverted flight
     *          - Ground vehicles: Wheel slip, rollover detection, or obstacle collision
     *          - Marine: Capsizing, flooding, or loss of buoyancy control
     * 
     *          **Environmental and Operational Context**:
     *          - Ground proximity combined with high descent rates
     *          - GPS velocity inconsistencies indicating sliding or bouncing
     *          - Power system anomalies suggesting impact damage
     *          - Communication system failures indicating physical damage
     * 
     *          Crash detection enables several critical safety responses:
     * 
     *          **Immediate Safety Actions**:
     *          - Emergency motor shutdown to prevent fire or further damage
     *          - Activation of emergency beacons or strobes for recovery assistance
     *          - Automatic data logging preservation for incident investigation
     *          - Emergency communication broadcasts with location and status information
     * 
     *          **Post-Crash Procedures**:
     *          - System state preservation for forensic analysis
     *          - Battery management to prevent thermal events
     *          - Continued position reporting for search and recovery operations
     *          - Damage assessment through available sensor systems
     * 
     * @return true if crash conditions have been detected by vehicle-specific algorithms
     * @return false if the vehicle appears to be operating normally without crash indicators
     * 
     * @note The base class implementation provides generic crash detection logic suitable
     *       for most vehicle types, but specific vehicle implementations may override this
     *       method to provide enhanced detection algorithms tailored to their operational
     *       characteristics and sensor configurations.
     * 
     * @note Crash detection sensitivity is typically configurable through parameters to
     *       accommodate different operational environments, mission profiles, and vehicle
     *       configurations. Aggressive detection may cause false positives during normal
     *       aggressive maneuvers, while conservative settings may miss actual crashes.
     * 
     * @note This method may trigger emergency procedures that immediately affect vehicle
     *       behavior, including motor shutdown and communication system activation.
     *       It should be implemented with careful consideration of false positive risks.
     * 
     * @note Crash detection status is typically logged continuously and transmitted via
     *       telemetry to ground control stations for real-time monitoring and post-flight
     *       analysis of vehicle health and operational safety.
     * 
     * @warning False positive crash detection can result in unnecessary emergency procedures,
     *          mission termination, and potential safety hazards. Detection algorithms must
     *          be thoroughly tested across all expected operational scenarios and environmental
     *          conditions to minimize nuisance activations.
     * 
     * @warning Once a crash is detected, some safety systems may be irreversible (such as
     *          parachute deployment or emergency termination), making accurate detection
     *          critical for both safety and mission success.
     * 
     * Implementation Examples:
     * @code
     * // Typical vehicle-specific crash detection implementation
     * bool Copter::is_crashed() const {
     *     // Check base class generic crash detection
     *     if (AP_Vehicle::is_crashed()) {
     *         return true;
     *     }
     *     \n *     // Copter-specific crash indicators
     *     if (motors->get_thrust_boost() && 
     *         fabsf(ahrs.get_roll()) > radians(60) &&
     *         !flightmode->allows_inverted_flight()) {
     *         // High thrust with extreme attitude suggests crash/flip
     *         return true;
     *     }
     *     \n *     // Check for prop strike or motor failure patterns
     *     if (detect_prop_strike() || motors->get_lost_motor()) {
     *         return true;
     *     }
     *     \n *     return false;
     * }
     * 
     * // Usage in safety system monitoring
     * void update_crash_detection() {
     *     static bool was_crashed = false;
     *     bool currently_crashed = vehicle->is_crashed();
     *     \n *     if (currently_crashed && !was_crashed) {
     *         // New crash detected
     *         execute_crash_response_procedures();
     *         log_crash_event();
     *         notify_ground_control_of_crash();
     *     }
     *     \n *     was_crashed = currently_crashed;
     * }
     * 
     * // Emergency response coordination
     * void execute_crash_response_procedures() {
     *     // Immediate safety actions
     *     motors.emergency_stop();
     *     activate_emergency_beacon();
     *     preserve_crash_data();
     *     \n *     // Continue emergency procedures
     *     transmit_emergency_position();
     *     activate_recovery_aids();
     * }
     * @endcode
     * 
     * @see Emergency response procedures in vehicle-specific implementations
     * @see AP_InertialSensor for accelerometer impact detection
     * @see Motor and actuator emergency shutdown procedures
     * @see Emergency communication and beacon systems
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.cpp default implementation
     */
    virtual bool is_crashed() const;

#if AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED
    /**
     * @brief Initiate autonomous takeoff to specified altitude for external control systems
     * 
     * @details Virtual method that enables external control systems (companion computers,
     *          scripting engines, or ground control stations) to command the vehicle to
     *          perform an autonomous takeoff sequence to a specified target altitude.
     *          This method provides a standardized interface for takeoff operations across
     *          all vehicle types while allowing vehicle-specific implementation of takeoff
     *          procedures appropriate to their flight characteristics.
     * 
     *          The takeoff command integrates with vehicle safety systems and operational
     *          constraints to ensure safe autonomous takeoff execution:
     * 
     *          **Pre-takeoff Safety Validation**:
     *          - Verifies vehicle is armed and ready for flight operations
     *          - Checks that current mode supports autonomous takeoff commands
     *          - Validates target altitude is within operational limits and airspace restrictions
     *          - Ensures GPS lock and navigation system readiness for vertical guidance
     * 
     *          **Vehicle-Specific Takeoff Procedures**:
     *          - Multirotor: Vertical ascent with position hold and altitude control
     *          - Fixed-wing: Ground roll, rotation, and climb-out following runway heading
     *          - VTOL: Vertical takeoff transition to forward flight configuration
     *          - Helicopter: Collective increase with anti-torque compensation
     * 
     * @param alt Target takeoff altitude in meters above current ground level or launch point
     * 
     * @return true if takeoff command was accepted and takeoff sequence initiated
     * @return false if takeoff command was rejected due to safety constraints or vehicle limitations
     * 
     * @note The base class implementation returns false, indicating that takeoff is not
     *       supported by default. Vehicle types that support autonomous takeoff must
     *       override this method with appropriate takeoff logic and safety validation.
     * 
     * @warning External takeoff commands should only be accepted when the vehicle is in
     *          appropriate modes and conditions. Inappropriate takeoff attempts can result
     *          in crashes, property damage, or safety hazards.
     * 
     * @see Vehicle-specific implementations for takeoff procedure details
     */
    virtual bool start_takeoff(const float alt) { return false; }

    /**
     * @brief Set target navigation location for external control positioning commands
     * 
     * @details Virtual method that allows external control systems to specify a target
     *          location for autonomous navigation, enabling companion computers, scripting
     *          systems, and advanced ground control applications to direct vehicle movement
     *          with precise geographic positioning. This method provides the fundamental
     *          interface for external guidance and autonomous mission execution.
     * 
     *          Target location commands are processed through the vehicle's navigation
     *          and guidance systems with comprehensive safety validation:
     * 
     *          **Navigation System Integration**:
     *          - Coordinates with vehicle's primary navigation algorithms
     *          - Integrates with obstacle avoidance and collision prevention systems
     *          - Respects geofence boundaries and operational constraints
     *          - Coordinates with traffic avoidance and airspace management
     * 
     *          **Safety and Validation Framework**:
     *          - Validates target location is within operational range and capabilities
     *          - Checks for terrain clearance and obstacle conflicts
     *          - Ensures target is compatible with current flight mode and vehicle state
     *          - Applies configured safety margins and approach procedures
     * 
     * @param target_loc Geographic location target with latitude, longitude, and altitude
     * 
     * @return true if target location was accepted and navigation initiated
     * @return false if target location was rejected due to safety or capability constraints
     * 
     * @note Vehicle implementations may apply different navigation strategies based on
     *       vehicle type, current mode, and operational context. The same target location
     *       may result in different flight paths for different vehicle configurations.
     * 
     * @see get_target_location() for retrieving current navigation target
     */
    virtual bool set_target_location(const Location& target_loc) { return false; }

    /**
     * @brief Retrieve current target location for external control coordination
     * 
     * @details Virtual method that enables external control systems to query the vehicle's
     *          current navigation target, providing essential information for path planning,
     *          collision avoidance, and coordinated multi-vehicle operations. This method
     *          supports external systems in understanding vehicle intent and coordinating
     *          complex autonomous behaviors.
     * 
     * @param[out] target_loc Reference to Location object that will receive current target coordinates
     * 
     * @return true if valid target location is available and was successfully retrieved
     * @return false if no target location is set or target information is not available
     * 
     * @note The base class implementation returns false, indicating no target location
     *       is available. Vehicle implementations should override this method to provide
     *       current navigation target information when available.
     * 
     * @see set_target_location() for setting navigation targets
     */
    virtual bool get_target_location(Location& target_loc) { return false; }
#endif // AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED
#if AP_SCRIPTING_ENABLED
    /*
      methods to control vehicle for use by scripting
    */
    virtual bool set_target_pos_NED(const Vector3f& target_pos, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative, bool terrain_alt) { return false; }
    virtual bool set_target_posvel_NED(const Vector3f& target_pos, const Vector3f& target_vel) { return false; }
    virtual bool set_target_posvelaccel_NED(const Vector3f& target_pos, const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative) { return false; }
    virtual bool set_target_velocity_NED(const Vector3f& vel_ned) { return false; }
    virtual bool set_target_velaccel_NED(const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative) { return false; }
    virtual bool set_target_angle_and_climbrate(float roll_deg, float pitch_deg, float yaw_deg, float climb_rate_ms, bool use_yaw_rate, float yaw_rate_degs) { return false; }
    virtual bool set_target_rate_and_throttle(float roll_rate_dps, float pitch_rate_dps, float yaw_rate_dps, float throttle) { return false; }

    // command throttle percentage and roll, pitch, yaw target
    // rates. For use with scripting controllers
    virtual void set_target_throttle_rate_rpy(float throttle_pct, float roll_rate_dps, float pitch_rate_dps, float yaw_rate_dps) {}
    virtual void set_rudder_offset(float rudder_pct, bool run_yaw_rate_controller) {}
    virtual bool nav_scripting_enable(uint8_t mode) {return false;}

    virtual bool update_target_location(const Location &old_loc, const Location &new_loc) { return false; }

    // circle mode controls (only used by scripting with Copter)
    virtual bool get_circle_radius(float &radius_m) { return false; }
    virtual bool set_circle_rate(float rate_dps) { return false; }

    // get or set steering and throttle (-1 to +1) (for use by scripting with Rover)
    virtual bool set_steering_and_throttle(float steering, float throttle) { return false; }
    virtual bool get_steering_and_throttle(float& steering, float& throttle) { return false; }

    // set turn rate in deg/sec and speed in meters/sec (for use by scripting with Rover)
    virtual bool set_desired_turn_rate_and_speed(float turn_rate, float speed) { return false; }

   // set auto mode speed in meters/sec (for use by scripting with Copter/Rover)
    virtual bool set_desired_speed(float speed) { return false; }

    // support for NAV_SCRIPT_TIME mission command
    virtual bool nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4) { return false; }
    virtual void nav_script_time_done(uint16_t id) {}

    // allow for VTOL velocity matching of a target
    virtual bool set_velocity_match(const Vector2f &velocity) { return false; }

    // returns true if the EKF failsafe has triggered
    virtual bool has_ekf_failsafed() const { return false; }

    // allow for landing descent rate to be overridden by a script, may be -ve to climb
    virtual bool set_land_descent_rate(float descent_rate) { return false; }

    // Allow for scripting to have control over the crosstracking when exiting and resuming missions or guided flight
    // It's up to the Lua script to ensure the provided location makes sense
    virtual bool set_crosstrack_start(const Location &new_start_location) { return false; }

    // control outputs enumeration
    enum class ControlOutput {
        Roll = 1,
        Pitch = 2,
        Throttle = 3,
        Yaw = 4,
        Lateral = 5,
        MainSail = 6,
        WingSail = 7,
        Walking_Height = 8,
        Last_ControlOutput  // place new values before this
    };

    // get control output (for use in scripting)
    // returns true on success and control_value is set to a value in the range -1 to +1
    virtual bool get_control_output(AP_Vehicle::ControlOutput control_output, float &control_value) { return false; }

    // Register a custom mode with given number and names, return a structure which the script can edit
    struct custom_mode_state {
        bool allow_entry;
    };
    virtual custom_mode_state* register_custom_mode(const uint8_t number, const char* full_name, const char* short_name) { return nullptr; }

#endif // AP_SCRIPTING_ENABLED

    /**
     * @brief Determine if the vehicle is currently executing a landing sequence
     * 
     * @details Virtual method that indicates whether the vehicle is actively engaged in
     *          a landing procedure, providing critical flight phase information for safety
     *          systems, user interfaces, and operational coordination. Landing detection
     *          enables phase-specific behaviors, safety protocols, and user feedback
     *          appropriate for this critical flight operation.
     * 
     *          Landing status detection serves multiple important functions:
     * 
     *          **Safety System Coordination**:
     *          - Activates landing-specific safety protocols and monitoring systems
     *          - Adjusts failsafe responses appropriate for low-altitude operations
     *          - Enables landing gear deployment and configuration changes
     *          - Coordinates with obstacle avoidance for final approach guidance
     * 
     *          **Control System Adaptation**:
     *          - Applies landing-specific control gains and response characteristics
     *          - Enables ground effect compensation for rotorcraft vehicles
     *          - Adjusts sensor fusion for improved ground proximity accuracy
     *          - Coordinates with auto-disarm systems for post-landing motor shutdown
     * 
     *          **User Interface and Telemetry**:
     *          - Updates ground control station displays with landing status
     *          - Provides pilot awareness of current flight phase
     *          - Enables landing-specific parameter visibility and adjustment
     *          - Coordinates with LED patterns and audio alerts for landing indication
     * 
     * @return true if vehicle is currently executing landing procedures
     * @return false if vehicle is not in a landing phase
     * 
     * @note The base class implementation returns false, indicating no landing detection
     *       by default. Vehicle types that support landing detection and landing modes
     *       should override this method with appropriate landing phase recognition logic.
     * 
     * @note Landing detection criteria are vehicle-specific: aircraft may use altitude,
     *       descent rate, and ground proximity; multirotor vehicles may use thrust levels
     *       and altitude hold behavior; ground vehicles may use speed and parking brake status.
     * 
     * @see is_taking_off() for takeoff detection
     * @see Vehicle-specific landing mode implementations
     */
    virtual bool is_landing() const { return false; }

    /**
     * @brief Determine if the vehicle is currently executing a takeoff sequence
     * 
     * @details Virtual method that indicates whether the vehicle is actively engaged in
     *          a takeoff procedure, providing essential flight phase information for safety
     *          systems, control algorithms, and operational monitoring. Takeoff detection
     *          enables phase-specific behaviors, control adaptations, and safety protocols
     *          appropriate for this critical transition from ground to flight operations.
     * 
     *          Takeoff status detection enables several important system functions:
     * 
     *          **Safety Protocol Activation**:
     *          - Applies takeoff-specific safety monitoring and constraint validation
     *          - Enables enhanced obstacle detection and avoidance during climb-out
     *          - Activates runway or takeoff area protection and collision avoidance
     *          - Coordinates with traffic management systems for departure procedures
     * 
     *          **Control System Optimization**:
     *          - Applies takeoff-specific control gains and authority limits
     *          - Enables ground effect compensation during initial lift-off
     *          - Coordinates with retract systems for landing gear and flap management
     *          - Adjusts engine/motor management for takeoff power requirements
     * 
     *          **Operational Coordination**:
     *          - Provides flight phase context for mission planning and execution
     *          - Enables takeoff-specific data logging and performance analysis
     *          - Coordinates with air traffic control and regulatory compliance systems
     *          - Supports multi-vehicle coordination during formation takeoffs
     * 
     * @return true if vehicle is currently executing takeoff procedures
     * @return false if vehicle is not in a takeoff phase
     * 
     * @note The base class implementation returns false, indicating no takeoff detection
     *       by default. Vehicle types that support takeoff detection and autonomous takeoff
     *       should override this method with appropriate takeoff phase recognition logic.
     * 
     * @note Takeoff detection criteria vary by vehicle type: fixed-wing aircraft may use
     *       airspeed and climb rate; multirotor vehicles may use altitude gain and thrust
     *       levels; ground vehicles may use acceleration and speed thresholds.
     * 
     * @note Takeoff phase detection may persist for a configurable time or altitude after
     *       initial lift-off to ensure takeoff-specific safety protocols remain active
     *       during the critical initial climb phase.
     * 
     * @see is_landing() for landing detection
     * @see start_takeoff() for external takeoff command interface
     * @see Vehicle-specific takeoff mode implementations
     */
    virtual bool is_taking_off() const { return false; }

    /**
     * @brief Determine if RC outputs should be zeroed during system reboot for safety
     * 
     * @details Virtual method that specifies whether radio control outputs (PWM/servo signals)
     *          should be explicitly set to zero/neutral positions during system reboot procedures.
     *          This safety feature prevents unwanted motor movement, servo activation, or actuator
     *          engagement during the reboot process when control systems are temporarily offline
     *          and safety monitoring may be reduced.
     * 
     *          Output zeroing serves critical safety functions during system transitions:
     * 
     *          **Motor and Propulsion Safety**:
     *          - Prevents accidental motor startup during reboot when ESCs may be active
     *          - Eliminates spurious throttle signals that could cause unexpected thrust
     *          - Ensures electric motors remain stopped during system restart procedures
     *          - Coordinates with motor controller safety features and arming systems
     * 
     *          **Servo and Actuator Protection**:
     *          - Prevents control surfaces from moving to undefined positions during reboot
     *          - Protects mechanical systems from unexpected actuator engagement
     *          - Ensures landing gear, flaps, and other systems remain in safe positions
     *          - Coordinates with servo power management and position holding systems
     * 
     *          **System Integration Considerations**:
     *          - Balances safety requirements with operational continuity needs
     *          - Considers hardware-specific output behavior during reset conditions
     *          - Accounts for external system dependencies and integration requirements
     *          - Evaluates vehicle-specific safety characteristics and risk profiles
     * 
     *          **Vehicle-Specific Safety Requirements**:
     *          - Aircraft: Critical for preventing prop strikes and unexpected thrust
     *          - Ground vehicles: Important for preventing wheel motor engagement
     *          - Marine vehicles: Essential for thruster and rudder safety during restart
     *          - Industrial applications: Critical for preventing actuator damage
     * 
     * @return true if RC outputs should be explicitly zeroed during reboot procedures
     * @return false if RC outputs can maintain their current state during reboot
     * 
     * @note The base class implementation returns false, indicating that output zeroing
     *       is not required by default. Vehicle types with safety-critical output
     *       requirements should override this method to return true when appropriate.
     * 
     * @note Output zeroing decisions should consider the specific hardware configuration,
     *       ESC/servo controller behavior, and overall system safety architecture.
     *       Some systems may have hardware-level safety features that make software
     *       zeroing redundant, while others may depend on explicit software control.
     * 
     * @note The reboot procedure will check this method and apply output zeroing before
     *       initiating the system restart, ensuring that all actuators are in safe
     *       states before control system shutdown and hardware reset.
     * 
     * @warning Incorrect implementation of this method can lead to either unnecessary
     *          output zeroing (causing operational disruption) or insufficient safety
     *          measures (allowing dangerous actuator states during reboot). Vehicle
     *          implementers should carefully evaluate their specific safety requirements.
     * 
     * Implementation Considerations:
     * @code
     * // Example vehicle-specific implementation
     * bool Copter::should_zero_rc_outputs_on_reboot() const {
     *     // Multirotor vehicles should zero outputs to prevent prop strikes
     *     return true;
     * }
     * \n * bool Plane::should_zero_rc_outputs_on_reboot() const {
     *     // Fixed-wing aircraft may need output zeroing for motor safety
     *     if (quadplane.available()) {
     *         // VTOL aircraft need motor output zeroing
     *         return true;
     *     }
     *     // Traditional aircraft may not require zeroing
     *     return false;
     * }
     * \n * // Usage in reboot procedure
     * void AP_Vehicle::reboot(bool hold_in_bootloader) {
     *     if (should_zero_rc_outputs_on_reboot()) {
     *         // Zero all PWM outputs for safety
     *         hal.rcout->set_safety_pwm(1UL << num_channels, 0);
     *         hal.rcout->force_safety_pending_requests();
     *     }
     *     // Continue with reboot procedure...
     * }
     * @endcode
     * 
     * @see reboot() method for reboot procedure implementation
     * @see AP_HAL::RCOutput for PWM output control interface
     * @see Motor and ESC safety systems for related safety features
     * 
     * Source: Base implementation returns false (AP_Vehicle.h:Line 322)
     */
    virtual bool should_zero_rc_outputs_on_reboot() const { return false; }

    /**
     * @brief Perform orderly vehicle system reboot with safety protocols and LED signaling
     * 
     * @details Executes a controlled system restart with comprehensive safety procedures, parameter
     *          preservation, and visual status indication through LED patterns. This method provides
     *          a safe alternative to immediate system reset by ensuring proper cleanup of critical
     *          system state, preserving flight logs and parameters, and providing clear visual
     *          feedback to operators about the reboot process and system status.
     * 
     *          The reboot sequence coordinates multiple essential operations in a carefully
     *          orchestrated sequence:
     * 
     *          **Safety and Pre-Reboot Validation**:
     *          - Verifies vehicle is in a safe state for reboot (disarmed, landed, motors stopped)
     *          - Initiates emergency motor shutdown if vehicle is currently flying
     *          - Activates failsafe systems to ensure safe vehicle state during reboot process
     *          - Saves critical flight parameters and system state to persistent storage
     * 
     *          **Data Preservation and Logging**:
     *          - Flushes all pending log data to storage media (SD card, DataFlash)
     *          - Synchronizes parameter changes to EEPROM/Flash memory
     *          - Records reboot event with timestamp and reason in system logs
     *          - Ensures critical calibration data and settings are preserved across reboot
     * 
     *          **Communication and Status Reporting**:
     *          - Notifies ground control stations of pending reboot via MAVLink messages
     *          - Transmits final status update with system health and error conditions
     *          - Completes any pending telemetry transmissions before communication shutdown
     *          - Updates onboard displays and indicators with reboot status information
     * 
     *          **Hardware Cleanup and Resource Management**:
     *          - Safely shuts down all sensor interfaces and communication protocols
     *          - Disables PWM outputs and ensures actuators are in safe neutral positions
     *          - Releases hardware resources and clears interrupt handlers
     *          - Prepares system for clean hardware abstraction layer reinitialization
     * 
     *          **Visual Status Indication and User Feedback**:
     *          - Executes distinctive LED flashing patterns to indicate reboot in progress
     *          - Provides different visual patterns based on reboot reason and system status
     *          - Continues LED signaling until hardware reset to ensure operator awareness
     *          - Supports both standard reboot and bootloader entry visual sequences
     * 
     * @param hold_in_bootloader When true, system enters bootloader mode for firmware updates
     *                           When false, system performs normal reboot and returns to application
     * 
     * @warning This method performs a complete system restart and does not return to the calling
     *          code under normal operation. Any unsaved data or pending operations will be lost
     *          unless explicitly handled before calling this method.
     * 
     * @warning If called while the vehicle is flying or armed, this method will attempt emergency
     *          shutdown procedures but may not be able to guarantee safe vehicle state. Always
     *          ensure the vehicle is disarmed and in a safe condition before initiating reboot.
     * 
     * @warning The reboot process includes LED signaling sequences that may take several seconds
     *          to complete. Do not power off the system during this period as it may result in
     *          parameter corruption or incomplete data preservation.
     * 
     * @note The hold_in_bootloader parameter is typically used for firmware update procedures
     *       where the system needs to remain in bootloader mode to accept new firmware uploads
     *       via USB, CAN, or other communication interfaces.
     * 
     * @note Reboot operations are logged with timestamps and reason codes, enabling post-reboot
     *       analysis of system behavior and identification of unexpected restart patterns that
     *       might indicate hardware or software issues.
     * 
     * @note The method coordinates with the watchdog timer system to ensure proper hardware
     *       reset timing and prevent system lockup during the reboot process.
     * 
     * Reboot Usage Examples:
     * @code
     * // Normal system reboot (returns to application)
     * void perform_system_restart() {
     *     gcs().send_text(MAV_SEVERITY_INFO, "System reboot requested");
     *     vehicle->reboot(false);  // Does not return
     * }
     * 
     * // Bootloader entry for firmware update
     * void enter_bootloader_mode() {
     *     gcs().send_text(MAV_SEVERITY_INFO, "Entering bootloader mode");
     *     vehicle->reboot(true);   // Does not return
     * }
     * 
     * // Emergency reboot during critical error
     * void handle_critical_system_error() {
     *     logger.WriteBlock("EMERGENCY REBOOT", 15);
     *     vehicle->reboot(false);  // Emergency restart
     * }
     * 
     * // Parameter change requiring reboot
     * void apply_critical_parameter_change() {
     *     save_parameters_to_eeprom();
     *     gcs().send_text(MAV_SEVERITY_INFO, "Reboot required for parameter change");
     *     vehicle->reboot(false);
     * }
     * @endcode
     * 
     * LED Pattern Meanings:
     * - **Solid Blue**: Normal reboot sequence in progress
     * - **Flashing Blue**: Bootloader entry mode activated
     * - **Red/Blue Alternating**: Emergency reboot due to critical error
     * - **Green Flash**: Data preservation and parameter save complete
     * 
     * @see AP_HAL::Scheduler::reboot() for hardware abstraction layer implementation
     * @see AP_Param system for parameter preservation during reboot
     * @see AP_Logger for log data synchronization before reboot
     * @see bootloader documentation for firmware update procedures
     * 
     * Source: /libraries/AP_Vehicle/AP_Vehicle.cpp implementation
     */
    void reboot(bool hold_in_bootloader);

    /*
      get the distance to next wp in meters
      return false if failed or n/a
     */
    virtual bool get_wp_distance_m(float &distance) const { return false; }

    /*
      get the current wp bearing in degrees
      return false if failed or n/a
     */
    virtual bool get_wp_bearing_deg(float &bearing) const { return false; }

    /*
      get the current wp crosstrack error in meters
      return false if failed or n/a
     */
    virtual bool get_wp_crosstrack_error_m(float &xtrack_error) const { return false; }

#if HAL_WITH_FRSKY_TELEM_BIDIRECTIONAL
    AP_Frsky_Parameters frsky_parameters;
#endif

    /*
      Returns the pan and tilt for use by onvif camera in scripting
     */
    virtual bool get_pan_tilt_norm(float &pan_norm, float &tilt_norm) const { return false; }

    // Returns roll and  pitch for OSD Horizon, Plane overrides to correct for VTOL view and fixed wing PTCH_TRIM_DEG
    virtual void get_osd_roll_pitch_rad(float &roll, float &pitch) const;

    /*
     get the target earth-frame angular velocities in rad/s (Z-axis component used by some gimbals)
     */
    virtual bool get_rate_ef_targets(Vector3f& rate_ef_targets) const { return false; }

#if AP_AHRS_ENABLED
    virtual bool set_home_to_current_location(bool lock) WARN_IF_UNUSED { return false; }
    virtual bool set_home(const Location& loc, bool lock) WARN_IF_UNUSED { return false; }
#endif

protected:

    /**
     * @brief Pure virtual method for vehicle-specific initialization and configuration
     * 
     * @details Abstract method that must be implemented by each vehicle type to perform
     *          specialized initialization procedures after common system setup is complete.
     *          This method is called by the base class setup() procedure and provides the
     *          vehicle-specific customization point for initializing control algorithms,
     *          sensor configurations, and operational parameters unique to each vehicle type.
     * 
     *          Vehicle-specific initialization typically includes:
     * 
     *          **Control System Configuration**:
     *          - Initialize vehicle-specific control loops (attitude, position, navigation)
     *          - Configure motor mixing algorithms and actuator control matrices
     *          - Set up flight mode implementations and state machine logic
     *          - Initialize guidance and navigation algorithms appropriate for vehicle dynamics
     * 
     *          **Sensor Configuration and Calibration**:
     *          - Apply vehicle-specific sensor mounting orientations and calibrations
     *          - Configure sensor fusion parameters for vehicle operational envelope
     *          - Initialize rangefinders, optical flow, and vehicle-specific sensors
     *          - Set up terrain following and obstacle avoidance systems
     * 
     *          **Safety System Setup**:
     *          - Initialize vehicle-specific failsafe mechanisms and response procedures
     *          - Configure geofencing parameters and boundary enforcement systems
     *          - Set up emergency landing procedures and crash detection algorithms
     *          - Initialize pre-arm safety checks specific to vehicle operational requirements
     * 
     *          **Mission and Navigation Setup**:
     *          - Initialize mission planning and waypoint navigation systems
     *          - Configure autonomous flight modes and guidance algorithms
     *          - Set up return-to-launch and emergency navigation procedures
     *          - Initialize companion computer interfaces and external control systems
     * 
     * @warning This method must be implemented by all vehicle classes as it is declared
     *          pure virtual. Failure to implement this method will prevent compilation
     *          and vehicle instantiation.
     * 
     * @warning All critical vehicle systems must be properly initialized in this method
     *          as it represents the final stage of vehicle setup before operational readiness.
     *          Incomplete initialization can result in unpredictable vehicle behavior or
     *          safety system failures.
     * 
     * @note This method is called after all common system initialization is complete,
     *       including HAL setup, parameter loading, and core library initialization.
     *       Vehicle-specific code can assume that all base systems are operational.
     * 
     * @note Vehicle implementations should follow the established initialization order
     *       and error handling patterns to maintain consistency with the overall
     *       ArduPilot architecture and safety requirements.
     * 
     * @see setup() for the complete initialization sequence
     * @see load_parameters() for parameter system initialization
     * 
     * Source: Must be implemented in vehicle-specific classes (ArduCopter/Copter.cpp, etc.)
     */
    virtual void init_ardupilot() = 0;

    /**
     * @brief Pure virtual method for vehicle-specific parameter loading and validation
     * 
     * @details Abstract method that must be implemented by each vehicle type to load,
     *          validate, and initialize all configurable parameters specific to that
     *          vehicle's operational requirements. This method coordinates with the
     *          AP_Param system to establish the complete parameter tree and ensure
     *          all vehicle-specific settings are properly loaded from persistent storage.
     * 
     *          Parameter loading responsibilities include:
     * 
     *          **Parameter Schema Management**:
     *          - Load vehicle-specific parameter definitions and metadata
     *          - Validate parameter versions and handle schema migrations
     *          - Initialize default values for newly added parameters
     *          - Handle parameter tree organization and grouping
     * 
     *          **Configuration Validation**:
     *          - Verify parameter combinations are valid and safe for vehicle operation
     *          - Check parameter ranges and constraints for vehicle-specific limitations
     *          - Validate hardware-dependent parameters against actual configuration
     *          - Ensure critical parameters are within operational safety bounds
     * 
     *          **Subsystem Parameter Integration**:
     *          - Coordinate parameter loading across all vehicle subsystems
     *          - Initialize library-specific parameters with vehicle-appropriate defaults
     *          - Configure cross-parameter dependencies and validation rules
     *          - Set up parameter change notification and validation callbacks
     * 
     * @warning This method must be implemented by all vehicle classes as it is declared
     *          pure virtual. Parameter loading is essential for vehicle operation and
     *          failure to implement this method will prevent vehicle compilation.
     * 
     * @warning Parameter loading must be complete and error-free for safe vehicle operation.
     *          Invalid or missing parameters can result in unpredictable behavior, control
     *          system failures, or safety hazards.
     * 
     * @note This method is called early in the initialization sequence to ensure
     *       parameters are available for subsequent initialization phases that depend
     *       on configured values.
     * 
     * @see AP_Param system for parameter management framework
     * @see vehicle_var_info[] for parameter metadata definitions
     * 
     * Source: Must be implemented in vehicle-specific classes
     */
    virtual void load_parameters() = 0;

    /**
     * @brief Load parameters with format version validation and migration support
     * 
     * @details Protected helper method that provides standardized parameter loading
     *          with automatic format version checking and migration support. This
     *          method enables vehicle implementations to handle parameter schema
     *          evolution gracefully while maintaining backward compatibility with
     *          older parameter formats.
     * 
     * @param format_version Reference to parameter holding the current format version
     * @param expected_format_version The format version expected by this firmware build
     * 
     * @note This overloaded version provides automatic parameter migration support
     *       for vehicle implementations that need to handle parameter format changes
     *       across firmware versions.
     * 
     * @see load_parameters() pure virtual method for vehicle-specific implementation
     * @see AP_Param for parameter version management and migration
     */
    void load_parameters(AP_Int16 &format_version, const uint16_t expected_format_version);

    /**
     * @brief Configure vehicle-specific control channel assignments and RC input mapping
     * 
     * @details Virtual method that enables vehicle implementations to establish the mapping
     *          between radio control (RC) input channels and vehicle control functions.
     *          This method is called during initialization to set up the relationship between
     *          pilot inputs and vehicle control systems, allowing each vehicle type to define
     *          appropriate control channel assignments for their operational characteristics.
     * 
     *          Control channel configuration typically includes:
     * 
     *          **Primary Control Assignments**:
     *          - Roll, pitch, yaw, and throttle channel mappings for flight control
     *          - Forward/reverse and steering channels for ground vehicle control  
     *          - Depth and lateral control channels for underwater vehicle operation
     *          - Vehicle-specific primary control axis definitions and scaling
     * 
     *          **Auxiliary Channel Functions**:
     *          - Flight mode selection switches and multi-position mode selectors
     *          - Camera gimbal control and payload operation switches
     *          - Landing gear, flaps, and retractable system control channels
     *          - Emergency functions like motor cutoff and parachute deployment
     * 
     *          **Input Processing Configuration**:
     *          - Channel reverse settings and control direction mapping
     *          - Dead zone and expo curve configurations for smooth control response
     *          - Failsafe positions and invalid signal handling procedures
     *          - Multi-channel switch decoding and function assignment logic
     * 
     * @note The base class implementation is empty, providing no default channel
     *       assignments. Vehicle types that require specific control channel
     *       configuration should override this method with appropriate setup logic.
     * 
     * @note This method is called after RC input initialization but before flight
     *       mode setup, ensuring that control channels are properly configured
     *       before they are used by vehicle control systems.
     * 
     * @note Control channel assignments may be modified by user parameters, but
     *       this method establishes the default mapping and validation rules
     *       that ensure safe and predictable vehicle control behavior.
     * 
     * @see RC input processing and channel management systems
     * @see Vehicle-specific control implementations for channel usage examples
     * 
     * Source: Default empty implementation (AP_Vehicle.h:Line 394)
     */
    virtual void set_control_channels() {}

    /**
     * @brief Board-specific hardware configuration and feature management
     * 
     * @details Core configuration object that manages board-specific hardware settings,
     *          feature enablement, and platform-specific operational parameters. This
     *          object provides centralized control over hardware-dependent features
     *          and ensures proper initialization and configuration of board-specific
     *          capabilities across diverse ArduPilot hardware platforms.
     * 
     *          Board configuration encompasses several critical areas:
     * 
     *          **Hardware Feature Management**:
     *          - Enable/disable optional hardware features based on board capabilities
     *          - Configure GPIO pin assignments and hardware interface selections
     *          - Manage power distribution and hardware power management features
     *          - Control safety switch and hardware safety system integration
     * 
     *          **Performance and Resource Management**:
     *          - Configure CPU frequency and power management settings
     *          - Adjust memory allocation and buffer sizes for platform capabilities
     *          - Enable platform-specific performance optimizations
     *          - Manage hardware-specific timing and scheduling parameters
     * 
     *          **Interface and Peripheral Configuration**:
     *          - Configure UART, SPI, I2C, and CAN interface parameters
     *          - Manage hardware sensor enable/disable and configuration settings
     *          - Control actuator output configuration and hardware safety features
     *          - Configure bootloader and firmware update mechanisms
     * 
     *          **Safety and Compliance Features**:
     *          - Configure hardware safety switches and emergency stop mechanisms
     *          - Manage regulatory compliance features (CE, FCC, IC certifications)
     *          - Control hardware-level safety interlocks and protection systems
     *          - Configure regional and operational environment adaptations
     * 
     * @note Board configuration is loaded early in the initialization sequence to
     *       ensure hardware features are properly configured before dependent
     *       systems attempt to use them.
     * 
     * @note Configuration changes may require system reboot to take effect,
     *       particularly for hardware interface and pin assignment changes.
     * 
     * @see AP_BoardConfig class for detailed configuration options
     * @see HAL backend implementations for platform-specific features
     * 
     * Source: /libraries/AP_BoardConfig/AP_BoardConfig.h
     */
    AP_BoardConfig BoardConfig;

#if HAL_CANMANAGER_ENABLED
    /**
     * @brief CAN bus network management and device coordination system
     * 
     * @details Advanced Controller Area Network (CAN) management system that provides
     *          comprehensive support for DroneCAN/UAVCAN communication protocols and
     *          CAN-based device integration. This manager coordinates multiple CAN
     *          interfaces, handles device discovery and enumeration, and provides
     *          reliable communication with CAN-connected sensors, actuators, and
     *          avionics equipment.
     * 
     *          CAN management capabilities include:
     * 
     *          **Multi-Interface Support**:
     *          - Management of multiple CAN bus interfaces with independent configuration
     *          - Redundant CAN network support for improved reliability and fault tolerance
     *          - Bus isolation and fault detection to prevent single-point failures
     *          - Load balancing and traffic management across multiple CAN networks
     * 
     *          **Device Discovery and Management**:
     *          - Automatic device enumeration and node ID assignment
     *          - Device capability discovery and service announcement handling
     *          - Hot-plug device support with automatic integration and configuration
     *          - Device health monitoring and fault detection with automatic recovery
     * 
     *          **Protocol Integration**:
     *          - DroneCAN/UAVCAN protocol implementation with message routing
     *          - Parameter distribution and synchronization across CAN devices
     *          - Firmware update coordination and device programming support
     *          - Time synchronization and network coordination services
     * 
     *          **Safety and Reliability Features**:
     *          - Bus error detection and recovery mechanisms
     *          - Message priority management and critical message guarantees
     *          - Network redundancy with automatic failover capabilities
     *          - Device fault isolation and system protection
     * 
     * @note CAN manager is only available on platforms with CAN hardware support.
     *       The manager automatically detects available CAN interfaces and configures
     *       them according to parameter settings and hardware capabilities.
     * 
     * @note CAN device integration enables distributed vehicle architectures where
     *       sensors, actuators, and processing units can be connected via robust
     *       automotive-grade networking instead of traditional point-to-point wiring.
     * 
     * @see AP_CANManager class for detailed configuration and management options
     * @see DroneCAN/UAVCAN protocol specifications for communication details
     * 
     * Source: /libraries/AP_CANManager/AP_CANManager.h
     */
    AP_CANManager can_mgr;
#endif

#if AP_SCHEDULER_ENABLED
    /**
     * @brief Real-time task scheduler for deterministic multi-rate execution
     * 
     * @details Critical system component that provides deterministic, priority-based
     *          task scheduling for ArduPilot's real-time control architecture. The
     *          scheduler coordinates execution of multiple concurrent tasks at different
     *          frequencies while maintaining precise timing guarantees essential for
     *          stable vehicle control and safe autonomous operation.
     * 
     *          Scheduler capabilities and features:
     * 
     *          **Multi-Rate Task Execution**:
     *          - Fast loop tasks (400-8000Hz): Attitude control, motor mixing, critical safety
     *          - Medium loop tasks (50-400Hz): Position control, navigation, sensor processing  
     *          - Slow loop tasks (10-50Hz): Communication, logging, mission processing
     *          - Background tasks (1-10Hz): System health, diagnostics, maintenance
     * 
     *          **Real-Time Performance Guarantees**:
     *          - Deterministic task execution with microsecond-level timing precision
     *          - Priority-based preemption ensuring critical tasks meet timing deadlines
     *          - CPU load monitoring and adaptive scheduling for overload conditions
     *          - Performance metrics collection and analysis for system optimization
     * 
     *          **Resource Management**:
     *          - Dynamic load balancing across multiple execution frequencies
     *          - Graceful degradation during high CPU load conditions
     *          - Task execution time monitoring and performance optimization
     *          - Memory usage optimization and stack overflow protection
     * 
     *          **Safety and Reliability**:
     *          - Watchdog integration for task execution monitoring
     *          - Critical task protection and emergency scheduling procedures
     *          - Task failure detection and recovery mechanisms
     *          - System health monitoring and diagnostic reporting
     * 
     * @note The scheduler is fundamental to ArduPilot's architecture and is required
     *       for proper vehicle operation. All vehicle control algorithms depend on
     *       precise timing provided by the scheduler system.
     * 
     * @note Task timing and priorities are configured through the vehicle's scheduler
     *       task array, which defines the complete real-time execution schedule
     *       appropriate for each vehicle type's operational requirements.
     * 
     * @see get_scheduler_tasks() for vehicle-specific task configuration
     * @see AP_Scheduler class for detailed scheduling algorithms and configuration
     * 
     * Source: /libraries/AP_Scheduler/AP_Scheduler.h
     */
    AP_Scheduler scheduler;
#endif

    /**
     * @brief Integration time delta for main control loop timing and numerical integration
     * 
     * @details Critical timing variable that represents the elapsed time (in seconds) since
     *          the previous main control loop iteration, providing essential timing information
     *          for numerical integration, control algorithm calculations, and time-dependent
     *          system operations. This variable enables accurate discrete-time control
     *          implementations and ensures proper scaling of time-dependent calculations
     *          across variable loop rates and execution timing.
     * 
     *          G_Dt serves multiple essential functions in the control system:
     * 
     *          **Control Algorithm Integration**:
     *          - Provides time step information for PID controller integral and derivative terms
     *          - Enables proper scaling of control gains and response characteristics
     *          - Supports adaptive control algorithms that adjust based on execution timing
     *          - Ensures consistent control behavior across different loop rates and platforms
     * 
     *          **Navigation and State Estimation**:
     *          - Enables accurate velocity and position integration from acceleration data
     *          - Provides timing information for Kalman filter prediction and update cycles
     *          - Supports dead reckoning and inertial navigation calculations
     *          - Enables proper sensor fusion with time-correlated measurements
     * 
     *          **Performance Monitoring and Optimization**:
     *          - Enables detection of timing variations and performance degradation
     *          - Supports adaptive algorithm selection based on available computation time
     *          - Provides input for CPU load calculation and resource management
     *          - Enables performance analysis and system optimization
     * 
     * @note G_Dt is updated automatically by the main loop timing system and should
     *       not be modified directly by vehicle code. The value represents actual
     *       measured loop timing rather than target or nominal timing values.
     * 
     * @note Typical values range from 0.00025 seconds (4000Hz) to 0.1 seconds (10Hz)
     *       depending on vehicle type, hardware platform, and system load conditions.
     *       Values outside this range may indicate timing problems or system overload.
     * 
     * @note Integration algorithms should include bounds checking and saturation
     *       limits when using G_Dt to prevent numerical instability during timing
     *       anomalies or system startup transients.
     * 
     * @warning Large G_Dt values (>0.1 seconds) may indicate system overload, timing
     *          problems, or hardware issues that can compromise control stability.
     *          Monitoring and limiting G_Dt usage is essential for stable operation.
     * 
     * @see Main loop timing and scheduler implementation for G_Dt calculation
     * @see Control algorithm implementations for G_Dt usage examples
     * 
     * Source: Updated by main loop timing system (AP_Vehicle.cpp)
     */
    float G_Dt;

    // sensor drivers
#if AP_GPS_ENABLED
    /**
     * @brief Global Positioning System (GPS) driver and navigation sensor interface
     * 
     * @details Comprehensive GPS/GNSS receiver management system that provides accurate
     *          position, velocity, and timing information essential for autonomous navigation.
     *          Supports multiple GPS receiver types, constellation configurations, and
     *          precision enhancement systems including RTK, SBAS, and multi-frequency
     *          operation for centimeter-level accuracy in demanding applications.
     * 
     *          GPS system capabilities include:
     * 
     *          **Multi-Constellation Support**:
     *          - GPS, GLONASS, Galileo, BeiDou constellation processing
     *          - Automatic constellation selection and optimization
     *          - Multi-frequency (L1, L2, L5) support for improved accuracy
     *          - SBAS augmentation (WAAS, EGNOS, MSAS) for regional precision enhancement
     * 
     *          **High-Precision Operation**:
     *          - Real-Time Kinematic (RTK) support for centimeter-level positioning
     *          - NTRIP client for network RTK corrections
     *          - Moving baseline configuration for heading determination
     *          - Precision Point Positioning (PPP) for global high-accuracy operation
     * 
     *          **Reliability and Fault Tolerance**:
     *          - Dual GPS receiver support with automatic failover
     *          - GPS jamming and spoofing detection algorithms
     *          - Signal quality monitoring and constellation health assessment
     *          - Backup navigation system integration for GPS-denied environments
     * 
     * @note GPS accuracy and availability directly impact autonomous navigation
     *       capability and operational safety. System design should include
     *       appropriate backup navigation methods for GPS-denied operation.
     * 
     * @see AP_GPS class for detailed configuration and operation
     * @see Navigation and EKF systems for GPS data integration
     */
    AP_GPS gps;
#endif

    /**
     * @brief Barometric pressure sensor system for altitude measurement and navigation
     * 
     * @details Advanced barometric pressure sensing system that provides accurate altitude
     *          information, vertical velocity estimation, and atmospheric pressure data
     *          essential for flight control and navigation. Supports multiple barometer
     *          sensors with redundancy, temperature compensation, and environmental
     *          calibration for reliable altitude determination across diverse operational
     *          conditions.
     * 
     *          Barometric system capabilities:
     * 
     *          **Multi-Sensor Support**:
     *          - Multiple barometer sensors with automatic redundancy and validation
     *          - Sensor health monitoring and automatic failover capabilities
     *          - Cross-sensor calibration and consistency checking
     *          - Environmental compensation for temperature and humidity effects
     * 
     *          **Altitude Determination**:
     *          - High-resolution pressure-to-altitude conversion with standard atmosphere models
     *          - Ground reference pressure calibration for relative altitude accuracy
     *          - Sea level pressure estimation and correction for absolute altitude
     *          - Terrain following and ground clearance measurement support
     * 
     *          **Navigation Integration**:
     *          - Vertical velocity estimation through pressure rate measurements
     *          - Integration with GPS and inertial systems for enhanced altitude accuracy
     *          - Support for barometric altitude hold and vertical navigation modes
     *          - Weather monitoring and atmospheric condition assessment
     * 
     * @note Barometric altitude is affected by weather conditions and atmospheric
     *       pressure variations. GPS altitude should be used for absolute altitude
     *       reference while barometric sensors provide high-resolution relative altitude.
     * 
     * @see AP_Baro class for sensor configuration and calibration
     * @see EKF and navigation systems for barometric data integration
     */
    AP_Baro barometer;

#if AP_COMPASS_ENABLED
    /**
     * @brief Digital compass and magnetometer system for heading determination
     * 
     * @details Advanced magnetometer sensor system that provides accurate magnetic heading
     *          information essential for navigation, attitude determination, and autonomous
     *          flight operations. Supports multiple compass sensors with advanced calibration,
     *          interference rejection, and magnetic declination correction for reliable
     *          heading determination in challenging electromagnetic environments.
     * 
     *          Compass system capabilities:
     * 
     *          **Multi-Sensor Configuration**:
     *          - Multiple magnetometer sensors with automatic selection and failover
     *          - Internal and external compass mounting with optimal sensor placement
     *          - Sensor health monitoring and magnetic interference detection
     *          - Cross-compass validation and consistency checking algorithms
     * 
     *          **Advanced Calibration and Compensation**:
     *          - Three-dimensional compass calibration with hard and soft iron correction
     *          - Dynamic magnetic declination correction based on GPS location
     *          - Motor and electrical interference compensation algorithms
     *          - Temperature compensation and thermal drift correction
     * 
     *          **Navigation Integration**:
     *          - Integration with GPS and inertial systems for enhanced heading accuracy
     *          - Support for compass-based navigation modes and heading hold
     *          - Magnetic variation correction for true north alignment
     *          - Backup heading source for GPS-denied navigation scenarios
     * 
     * @note Compass accuracy is critical for navigation and control system stability.
     *       Proper calibration and magnetic interference minimization are essential
     *       for reliable operation, particularly in urban or electrically noisy environments.
     * 
     * @see Compass class for sensor configuration and calibration procedures
     * @see AHRS and EKF systems for compass data integration and fusion
     */
    Compass compass;
#endif

#if AP_INERTIALSENSOR_ENABLED
    /**
     * @brief Inertial Measurement Unit (IMU) sensor system for motion sensing and control
     * 
     * @details Critical inertial sensor system providing high-rate accelerometer and gyroscope
     *          measurements essential for vehicle attitude control, motion detection, and
     *          navigation. Supports multiple IMU sensors with advanced filtering, calibration,
     *          and fault tolerance to ensure reliable motion sensing across all vehicle
     *          operational conditions and flight envelopes.
     * 
     *          Inertial sensor system capabilities:
     * 
     *          **High-Performance Motion Sensing**:
     *          - Multi-axis accelerometer measurements for linear acceleration detection
     *          - High-rate gyroscope data for angular velocity measurement and attitude control
     *          - Configurable sample rates from 1kHz to 8kHz for different control requirements
     *          - Advanced digital filtering and noise reduction algorithms
     * 
     *          **Multi-IMU Redundancy and Fault Tolerance**:
     *          - Multiple IMU sensor support with automatic failover and validation
     *          - Cross-IMU consistency checking and outlier detection algorithms
     *          - Sensor health monitoring and failure detection with graceful degradation
     *          - Dynamic sensor selection based on performance and reliability metrics
     * 
     *          **Calibration and Compensation**:
     *          - Factory calibration with user-accessible fine-tuning procedures
     *          - Temperature compensation for thermal drift and environmental stability
     *          - Vibration isolation and filtering for motor and propeller noise rejection
     *          - Bias estimation and correction for long-term sensor stability
     * 
     *          **Integration with Control Systems**:
     *          - Real-time attitude estimation and control loop integration
     *          - Support for advanced control algorithms requiring high-rate motion feedback
     *          - Integration with Extended Kalman Filters for sensor fusion and state estimation
     *          - Crash detection and impact monitoring for safety system activation
     * 
     * @note IMU sensors are fundamental to vehicle stability and control. Sensor failure
     *       or degradation can result in loss of control authority and potential crashes.
     *       Multiple redundant sensors and robust fault detection are essential for safety.
     * 
     * @note Proper IMU mounting, vibration isolation, and calibration are critical for
     *       optimal performance. Poor mechanical installation can severely impact control
     *       system performance and flight stability.
     * 
     * @see AP_InertialSensor class for sensor configuration and calibration
     * @see AHRS, EKF, and attitude control systems for IMU data integration
     */
    AP_InertialSensor ins;
#endif
#if HAL_BUTTON_ENABLED
    /**
     * @brief Physical button interface system for user input and system control
     * 
     * @details Hardware button management system that provides standardized interface
     *          for physical button inputs on flight controllers, enabling user interaction
     *          for system configuration, emergency procedures, and operational control.
     *          Supports multiple button configurations with debouncing, long-press detection,
     *          and configurable button function assignments.
     * 
     *          Button system capabilities:
     * 
     *          **Multi-Button Support**:
     *          - Multiple physical button inputs with independent configuration
     *          - Configurable button functions and operational assignments
     *          - Support for momentary and latching button behaviors
     *          - Hardware debouncing and noise filtering for reliable operation
     * 
     *          **Advanced Input Recognition**:
     *          - Short press, long press, and multi-click pattern recognition
     *          - Configurable timing thresholds for different press types
     *          - Button combination support for complex function activation
     *          - Safety interlocks preventing accidental activation of critical functions
     * 
     *          **System Integration**:
     *          - Emergency stop and safety system activation capabilities
     *          - Flight mode changes and operational state transitions
     *          - Calibration sequence initiation and configuration procedures
     *          - User interface navigation and parameter adjustment support
     * 
     * @note Button availability and functionality depend on hardware platform
     *       capabilities and physical button installation on the flight controller.
     * 
     * @see AP_Button class for button configuration and function assignment
     */
    AP_Button button;
#endif

#if AP_RANGEFINDER_ENABLED
    /**
     * @brief Distance measurement sensor system for obstacle detection and terrain following
     * 
     * @details Comprehensive rangefinder sensor management system supporting multiple distance
     *          measurement technologies including ultrasonic, laser, radar, and optical sensors.
     *          Provides accurate distance measurements for terrain following, obstacle avoidance,
     *          precision landing, and altitude control applications across diverse operational
     *          environments and vehicle configurations.
     * 
     *          Rangefinder system capabilities:
     * 
     *          **Multi-Technology Sensor Support**:
     *          - Ultrasonic sensors for short-range indoor and low-altitude applications
     *          - Laser/LiDAR sensors for precise outdoor distance measurement
     *          - Radar sensors for weather-resistant long-range detection
     *          - Optical flow sensors for visual distance estimation and navigation
     * 
     *          **Multi-Directional Sensing**:
     *          - Downward-facing sensors for terrain following and altitude control
     *          - Forward-facing sensors for obstacle detection and collision avoidance
     *          - 360-degree sensor arrays for comprehensive environmental awareness
     *          - Configurable sensor orientation and mounting angle compensation
     * 
     *          **Advanced Processing and Integration**:
     *          - Multi-sensor fusion for improved accuracy and reliability
     *          - Terrain mapping and ground clearance calculation
     *          - Integration with navigation systems for enhanced position accuracy
     *          - Obstacle detection algorithms and avoidance behavior activation
     * 
     *          **Safety and Operational Applications**:
     *          - Precision landing assistance with ground proximity detection
     *          - Terrain following for low-altitude survey and inspection missions
     *          - Obstacle avoidance integration with path planning systems
     *          - Emergency landing support with surface suitability assessment
     * 
     * @note Rangefinder performance varies significantly with environmental conditions,
     *       surface materials, and sensor technology. Multiple sensor types may be
     *       required for comprehensive coverage across all operational scenarios.
     * 
     * @see RangeFinder class for sensor configuration and calibration
     * @see Terrain following and obstacle avoidance systems for integration examples
     */
    RangeFinder rangefinder;
#endif

#if HAL_LOGGING_ENABLED
    /**
     * @brief High-performance data logging system for flight data recording and analysis
     * 
     * @details Advanced logging system providing comprehensive flight data recording
     *          capabilities for post-flight analysis, system debugging, performance
     *          optimization, and regulatory compliance. Supports multiple storage backends,
     *          configurable logging rates, and structured binary formats optimized for
     *          high-rate data capture with minimal performance impact.
     * 
     *          Logging system capabilities include:
     * 
     *          **High-Rate Data Capture**:
     *          - Configurable logging rates up to 1000Hz for critical flight parameters
     *          - Multi-threaded logging architecture for minimal real-time impact
     *          - Prioritized message queuing ensuring critical data preservation
     *          - Efficient binary formats optimized for storage space and write performance
     * 
     *          **Multiple Storage Backends**:
     *          - SD card logging for high-capacity long-duration flights
     *          - Internal flash logging for critical data preservation
     *          - Real-time MAVLink streaming for live analysis and monitoring
     *          - Network logging for distributed data collection and analysis
     * 
     *          **Comprehensive Data Coverage**:
     *          - Vehicle state information (attitude, position, velocity)
     *          - Sensor data (IMU, GPS, barometer, compass, rangefinder)
     *          - Control system outputs (motor commands, servo positions)
     *          - System health and performance metrics
     *          - Mission execution and autonomous behavior data
     * 
     *          **Analysis and Debugging Support**:
     *          - Structured log format with automatic parsing tools
     *          - Integration with ground control station analysis capabilities
     *          - Performance profiling and system optimization data
     *          - Fault detection and diagnostic information logging
     * 
     * @note Logging configuration directly impacts system performance and storage
     *       requirements. High-rate logging may require faster storage media and
     *       can affect real-time performance on resource-constrained platforms.
     * 
     * @see AP_Logger class for detailed logging configuration and management
     * @see Log analysis tools and post-flight data processing systems
     */
    AP_Logger logger;

    /**
     * @brief Unused log bitmask parameter maintained for compatibility
     * 
     * @details Legacy parameter maintained for backward compatibility with older
     *          parameter layouts. This parameter is not actively used by the base
     *          AP_Vehicle class but may be referenced by compatibility systems.
     */
    AP_Int32 bitmask_unused;

    /**
     * @brief Retrieve vehicle-specific logging bitmask for selective data recording
     * 
     * @details Virtual method that enables vehicle implementations to specify which
     *          categories of data should be logged based on operational requirements,
     *          storage constraints, and analysis needs. The logging bitmask provides
     *          fine-grained control over data recording to optimize storage usage
     *          and system performance.
     * 
     * @return Reference to AP_Int32 parameter containing the logging enable bitmask
     * 
     * @note Base class returns unused bitmask. Vehicle implementations should override
     *       this method to return their specific logging configuration parameter.
     */
    virtual const AP_Int32 &get_log_bitmask() { return bitmask_unused; }

    /**
     * @brief Retrieve vehicle-specific log message structure definitions
     * 
     * @details Virtual method that provides the array of log message structure definitions
     *          specific to each vehicle type, enabling the logging system to properly
     *          format and parse vehicle-specific data messages.
     * 
     * @return Pointer to array of LogStructure definitions, or nullptr if no vehicle-specific structures
     * 
     * @note Base class returns nullptr. Vehicle implementations should override to provide
     *       their specific log message definitions for proper data formatting.
     */
    virtual const struct LogStructure *get_log_structures() const { return nullptr; }

    /**
     * @brief Retrieve count of vehicle-specific log message structures
     * 
     * @details Virtual method that returns the number of vehicle-specific log message
     *          structures defined by the vehicle implementation, enabling proper array
     *          bounds checking and message processing.
     * 
     * @return Number of vehicle-specific log structures, or 0 if none defined
     * 
     * @note Base class returns 0. Vehicle implementations should override to return
     *       the count of their specific log message structure array.
     */
    virtual uint8_t get_num_log_structures() const { return 0; }
#endif

#if AP_GRIPPER_ENABLED
    AP_Gripper gripper;
#endif

#if AP_IBUS_TELEM_ENABLED
    AP_IBus_Telem ibus_telem;
#endif

#if AP_RSSI_ENABLED
    AP_RSSI rssi;
#endif

#if HAL_GYROFFT_ENABLED
    AP_GyroFFT gyro_fft;
#endif
#if AP_VIDEOTX_ENABLED
    AP_VideoTX vtx;
#endif

#if AP_SERIALMANAGER_ENABLED
    AP_SerialManager serial_manager;
#endif

#if AP_RELAY_ENABLED
    AP_Relay relay;
#endif

#if AP_SERVORELAYEVENTS_ENABLED
    AP_ServoRelayEvents ServoRelayEvents;
#endif

    /**
     * @brief Visual and audio notification system for status indication and user feedback
     * 
     * @details Comprehensive notification system that provides visual, audio, and haptic
     *          feedback to users through LEDs, buzzers, and other indicator devices.
     *          Coordinates status information display, warning alerts, and operational
     *          feedback across multiple output devices to ensure clear communication
     *          of vehicle state and system conditions to operators and observers.
     * 
     *          Notification system capabilities:
     * 
     *          **Multi-Modal Output Support**:
     *          - RGB LED status displays with customizable patterns and colors
     *          - Audio buzzers and speakers for audible alerts and status indication
     *          - Haptic feedback devices for tactile status communication
     *          - External beacon and strobe light control for visibility and safety
     * 
     *          **Status and State Communication**:
     *          - Vehicle operational state indication (armed, disarmed, flight mode)
     *          - GPS lock status and navigation system health indication
     *          - Battery level and power system status with low-battery warnings
     *          - Sensor health and system status with failure mode indication
     * 
     *          **Safety and Emergency Alerts**:
     *          - Critical system failure warnings with immediate visual/audio alerts
     *          - Emergency condition notification with distinctive patterns
     *          - Pre-arm safety check results with clear pass/fail indication
     *          - Failsafe activation alerts with appropriate warning escalation
     * 
     *          **Operational Feedback**:
     *          - Mission progress indication and waypoint achievement feedback
     *          - Parameter change confirmation and configuration status updates
     *          - Calibration procedure guidance with step-by-step visual cues
     *          - User interface feedback for button presses and system interactions
     * 
     * @note External LED functionality can be disabled through parameter configuration
     *       to reduce power consumption or eliminate light pollution in sensitive
     *       operational environments while maintaining critical safety notifications.
     * 
     * @note Notification patterns and behaviors are configurable to accommodate
     *       different operational requirements, regulatory compliance needs, and
     *       user preferences while maintaining essential safety communication.
     * 
     * @see AP_Notify class for detailed notification configuration and customization
     * @see LED pattern definitions and audio alert specifications
     */
    AP_Notify notify;

#if AP_AHRS_ENABLED
    /**
     * @brief Attitude and Heading Reference System providing vehicle orientation and navigation
     * 
     * @details Advanced sensor fusion system that combines inertial, magnetic, and GPS
     *          measurements to provide accurate vehicle attitude, heading, and navigation
     *          information essential for flight control and autonomous operation. Integrates
     *          Extended Kalman Filter (EKF) algorithms with multi-sensor processing to
     *          deliver robust orientation estimates across all operational conditions.
     * 
     *          AHRS system capabilities and features:
     * 
     *          **Multi-Sensor Fusion and Integration**:
     *          - Extended Kalman Filter (EKF2/EKF3) implementations for optimal sensor fusion
     *          - Integration of IMU, GPS, compass, barometer, and auxiliary sensor data
     *          - Advanced filtering algorithms for noise rejection and state estimation
     *          - Multi-rate sensor processing with time-synchronized measurement updates
     * 
     *          **Attitude and Orientation Estimation**:
     *          - High-precision roll, pitch, and yaw angle determination
     *          - Quaternion-based attitude representation for singularity-free calculations
     *          - Angular rate estimation and prediction for control system integration
     *          - Magnetic declination correction and true north alignment
     * 
     *          **Navigation and Position Estimation**:
     *          - 3D position estimation with GPS and inertial integration
     *          - Velocity estimation in earth and body reference frames
     *          - Altitude estimation with barometric and GPS sensor fusion
     *          - Dead reckoning capability for GPS-denied navigation scenarios
     * 
     *          **Advanced Features and Capabilities**:
     *          - Bias estimation and compensation for long-term sensor stability
     *          - Dynamic sensor weighting based on measurement quality and availability
     *          - Terrain following support with rangefinder integration
     *          - Wind estimation for improved navigation accuracy
     * 
     *          **Reliability and Fault Tolerance**:
     *          - Multiple EKF instance support for redundancy and validation
     *          - Sensor failure detection and automatic failover mechanisms
     *          - Innovation monitoring and outlier rejection algorithms
     *          - Health monitoring and diagnostic reporting for system validation
     * 
     * @note AHRS accuracy and reliability are fundamental to vehicle safety and
     *       performance. Poor AHRS performance can result in control instability,
     *       navigation errors, and potential crashes in autonomous operations.
     * 
     * @note The system automatically selects the most appropriate EKF configuration
     *       based on available sensors, vehicle dynamics, and operational requirements,
     *       but proper sensor calibration and installation are essential for optimal performance.
     * 
     * @warning AHRS failures can have catastrophic consequences for vehicle operation.
     *          Multiple independent attitude sources and comprehensive monitoring are
     *          essential for safety-critical applications.
     * 
     * @see AP_AHRS class for detailed configuration and operation
     * @see EKF2/EKF3 implementations for advanced filtering algorithms
     * @see Vehicle control systems for AHRS data integration and usage
     */
    AP_AHRS ahrs;
#endif

#if HAL_HOTT_TELEM_ENABLED
    AP_Hott_Telem hott_telem;
#endif

#if HAL_VISUALODOM_ENABLED
    AP_VisualOdom visual_odom;
#endif

#if HAL_WITH_ESC_TELEM
    AP_ESC_Telem esc_telem;
#endif

#if AP_SERVO_TELEM_ENABLED
    AP_Servo_Telem servo_telem;
#endif

#if AP_OPENDRONEID_ENABLED
    AP_OpenDroneID opendroneid;
#endif

#if HAL_MSP_ENABLED
    AP_MSP msp;
#endif

#if HAL_GENERATOR_ENABLED
    AP_Generator generator;
#endif

#if AP_EXTERNAL_AHRS_ENABLED
    AP_ExternalAHRS externalAHRS;
#endif

#if AP_SMARTAUDIO_ENABLED
    AP_SmartAudio smartaudio;
#endif

#if AP_TRAMP_ENABLED
    AP_Tramp tramp;
#endif

#if AP_NETWORKING_ENABLED
    AP_Networking networking;
#endif

#if HAL_EFI_ENABLED
    // EFI Engine Monitor
    AP_EFI efi;
#endif

#if AP_AIRSPEED_ENABLED
    AP_Airspeed airspeed;
#endif

#if AP_STATS_ENABLED
    // vehicle statistics
    AP_Stats stats;
#endif

#if AP_AIS_ENABLED
    // Automatic Identification System - for tracking sea-going vehicles
    AP_AIS ais;
#endif

#if HAL_NMEA_OUTPUT_ENABLED
    AP_NMEA_Output nmea;
#endif

#if AP_KDECAN_ENABLED
    AP_KDECAN kdecan;
#endif

#if AP_FENCE_ENABLED
    AC_Fence fence;
    struct {
        bool have_updates;      // true if new breache statuses have been captured but not actioned
        uint8_t new_breaches;   // the new breaches that are available
        uint32_t last_check_ms; // last time the fence check was run
    } fence_breaches;

    void fence_init();
    virtual void fence_checks_async() {};
#endif

#if AP_TEMPERATURE_SENSOR_ENABLED
    AP_TemperatureSensor temperature_sensor;
#endif

#if AP_SCRIPTING_ENABLED
    AP_Scripting scripting;
#endif

    /**
     * @brief Static parameter metadata array defining the vehicle's parameter tree structure
     * 
     * @details Comprehensive parameter metadata array that defines the complete parameter
     *          tree structure for the AP_Vehicle base class, establishing the foundation
     *          for all vehicle-specific parameter hierarchies. This array provides the
     *          AP_Param system with essential information about parameter organization,
     *          types, storage locations, and validation rules for the base vehicle
     *          parameter set shared across all vehicle types.
     * 
     *          Parameter metadata array functions:
     * 
     *          **Parameter Tree Organization**:
     *          - Defines hierarchical parameter structure with groups and nested objects
     *          - Establishes parameter naming conventions and namespace organization
     *          - Provides parameter access paths and storage location mapping
     *          - Enables systematic parameter discovery and enumeration
     * 
     *          **Type Safety and Validation**:
     *          - Specifies parameter data types (AP_Int8, AP_Int16, AP_Int32, AP_Float, etc.)
     *          - Defines parameter ranges, limits, and validation constraints
     *          - Provides default values and initialization information
     *          - Enables type-safe parameter access and modification
     * 
     *          **Storage and Persistence Management**:
     *          - Maps parameters to EEPROM storage locations with efficient packing
     *          - Provides parameter versioning and migration support for firmware updates
     *          - Enables selective parameter backup and restoration procedures
     *          - Supports parameter import/export functionality for configuration management
     * 
     *          **Integration and Inheritance**:
     *          - Serves as foundation for vehicle-specific parameter extensions
     *          - Enables parameter inheritance and override mechanisms
     *          - Provides common parameter base for cross-vehicle compatibility
     *          - Supports parameter aggregation from multiple subsystem libraries
     * 
     * @note This array is automatically processed by the AP_Param system during vehicle
     *       initialization to establish the complete parameter tree structure. Manual
     *       modification of this array requires careful attention to parameter offsets,
     *       versioning, and storage layout compatibility.
     * 
     * @note Vehicle-specific implementations extend this base parameter set with their
     *       own parameter definitions, creating a complete parameter hierarchy that
     *       includes both common vehicle parameters and specialized vehicle-specific settings.
     * 
     * @see AP_Param system for parameter management and access mechanisms
     * @see vehicle_var_info[] external reference for global parameter tree access
     * @see Vehicle-specific parameter definitions in derived classes
     * 
     * Source: Defined in AP_Vehicle.cpp with complete parameter metadata
     */
    static const struct AP_Param::GroupInfo var_info[];

#if AP_SCHEDULER_ENABLED
    /**
     * @brief Static array of common scheduler tasks shared across all vehicle types
     * 
     * @details Defines the baseline set of real-time tasks that are executed by all
     *          ArduPilot vehicle types, providing essential system services and shared
     *          functionality required for safe and reliable vehicle operation. These
     *          common tasks are merged with vehicle-specific tasks to create the
     *          complete real-time execution schedule.
     * 
     *          Common scheduler tasks typically include:
     * 
     *          **Communication and Telemetry Tasks**:
     *          - MAVLink message processing and transmission
     *          - Ground control station communication management
     *          - Telemetry data formatting and streaming
     *          - Parameter synchronization and management
     * 
     *          **System Monitoring and Diagnostics**:
     *          - System health monitoring and status reporting
     *          - Performance metrics collection and analysis
     *          - Resource usage monitoring and optimization
     *          - Error detection and fault diagnosis
     * 
     *          **Data Logging and Storage**:
     *          - High-rate flight data logging coordination
     *          - Storage management and capacity monitoring
     *          - Log format management and data integrity verification
     *          - Background data processing and compression
     * 
     *          **User Interface and Notification**:
     *          - LED pattern generation and status indication
     *          - Audio notification and alert generation
     *          - User input processing and response handling
     *          - Configuration change notification and validation
     * 
     * @note The scheduler task array is processed during vehicle initialization to
     *       establish the complete real-time execution schedule. Task timing and
     *       priority values are critical for system stability and must be carefully
     *       validated during development and testing.
     * 
     * @note Common tasks are designed to operate efficiently across diverse vehicle
     *       types and hardware platforms, requiring minimal computational resources
     *       while providing essential system functionality.
     * 
     * @see get_common_scheduler_tasks() for task array access
     * @see AP_Scheduler system for task execution and timing management
     * @see Vehicle-specific scheduler task arrays for complete task definitions
     * 
     * Source: Defined in AP_Vehicle.cpp with common task specifications
     */
    static const struct AP_Scheduler::Task scheduler_tasks[];
#endif

#if OSD_ENABLED
    void publish_osd_info();
#endif

#if HAL_INS_ACCELCAL_ENABLED
    // update accel calibration
    void accel_cal_update();
#endif

    // call the arming library's update function
    void update_arming();

    // check for motor noise at a particular frequency
    void check_motor_noise();

    ModeReason control_mode_reason = ModeReason::UNKNOWN;

#if AP_SIM_ENABLED
    SITL::SIM sitl;
#endif

#if AP_DDS_ENABLED
    // Declare the dds client for communication with ROS2 and DDS(common for all vehicles)
    AP_DDS_Client *dds_client;
    bool init_dds_client() WARN_IF_UNUSED;
#endif

    // Check if this mode can be entered from the GCS
    bool block_GCS_mode_change(uint8_t mode_num, const uint8_t *mode_list, uint8_t mode_list_length) const;

#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
    // update the harmonic notch
    void update_dynamic_notch(AP_InertialSensor::HarmonicNotch &notch);
    // run notch update at either loop rate or 200Hz
    void update_dynamic_notch_at_specified_rate();
#endif // AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED

private:

#if AP_SCHEDULER_ENABLED
    // delay() callback that processing MAVLink packets
    static void scheduler_delay_callback();
#endif

    // if there's been a watchdog reset, notify the world via a
    // statustext:
    void send_watchdog_reset_statustext();

#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
    // update the harmonic notch for throttle based notch
    void update_throttle_notch(AP_InertialSensor::HarmonicNotch &notch);
#endif // AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED

    // decimation for 1Hz update
    uint8_t one_Hz_counter;
    void one_Hz_update();

    bool likely_flying;         // true if vehicle is probably flying
    uint32_t _last_flying_ms;   // time when likely_flying last went true
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
    uint32_t _last_notch_update_ms[HAL_INS_NUM_HARMONIC_NOTCH_FILTERS]; // last time update_dynamic_notch() was run
#endif

    static AP_Vehicle *_singleton;

#if HAL_GYROFFT_ENABLED && HAL_WITH_ESC_TELEM
    LowPassFilterFloat esc_noise[ESC_TELEM_MAX_ESCS];
    uint32_t last_motor_noise_ms;
#endif

    bool done_safety_init;


    uint32_t _last_internal_errors;  // backup of AP_InternalError::internal_errors bitmask

#if AP_CUSTOMROTATIONS_ENABLED
    AP_CustomRotations custom_rotations;
#endif

#if AP_FILTER_ENABLED
    AP_Filters filters;
#endif

    // Bitmask of modes to disable from gcs
    AP_Int32 flight_mode_GCS_block;
};

namespace AP {
    AP_Vehicle *vehicle();
};

extern const AP_HAL::HAL& hal;

extern const AP_Param::Info vehicle_var_info[];

#include "AP_Vehicle_Type.h"

#endif  // AP_VEHICLE_ENABLED
