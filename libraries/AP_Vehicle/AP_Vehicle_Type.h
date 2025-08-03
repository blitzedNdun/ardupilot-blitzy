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

/**
 * @file AP_Vehicle_Type.h
 * @brief Vehicle build type definitions and conditional compilation macros
 * 
 * @details This header provides compile-time vehicle type identification constants
 *          and macros for conditional compilation based on vehicle-specific code paths.
 *          The build system sets APM_BUILD_DIRECTORY to enable vehicle-specific
 *          compilation, allowing shared libraries to adapt behavior for different
 *          autopilot platforms (Copter, Plane, Rover, Sub, etc.).
 * 
 * @note This file is essential for the ArduPilot build system's vehicle-specific
 *       code generation and must be included before any conditional compilation
 *       based on vehicle type.
 * 
 * @see wscript build configuration files in each vehicle directory
 * @see Tools/autotest/ for vehicle-specific testing frameworks
 * @see libraries/AP_Logger/ for logging enumeration code generation
 */
#pragma once
/**
 * @name Vehicle Build Type Constants
 * @brief Compile-time constants identifying different ArduPilot vehicle types
 * 
 * @details These constants are used by the build system and logging framework
 *          to differentiate between vehicle-specific implementations. Each constant
 *          corresponds to a specific autopilot variant with unique flight characteristics,
 *          control algorithms, and operational requirements.
 * 
 * @note The @LoggerEnum markers enable automatic code generation for the
 *       AP_Logger system, creating enumeration mappings for log analysis tools.
 * 
 * @warning These values must remain stable across firmware versions to maintain
 *          log file compatibility and parameter migration consistency.
 * 
 * @see libraries/AP_Logger/LogStructure.h for logging integration
 * @see Tools/autotest/ for vehicle-specific test implementations
 * @{
 */

// @LoggerEnum: APM_BUILD

/** @brief Ground vehicle autopilot for rovers, boats, and wheeled platforms
 *  
 *  Implements differential steering, Ackermann steering, and omnidirectional
 *  control for ground-based autonomous vehicles. Supports waypoint navigation,
 *  obstacle avoidance, and various mission types including surveying and
 *  payload delivery.
 *  
 *  @see Rover/ directory for implementation details
 *  @see libraries/APM_Control/AR_AttitudeControl.h for steering algorithms
 */
#define APM_BUILD_Rover      1

/** @brief Multi-rotor helicopter autopilot for quadcopters, hexacopters, and octocopters
 *  
 *  Provides attitude stabilization, position control, and autonomous flight modes
 *  for multi-rotor aircraft. Supports advanced features including precision landing,
 *  optical flow navigation, and collision avoidance. Optimized for hover performance
 *  and vertical takeoff/landing operations.
 *  
 *  @see ArduCopter/ directory for implementation details
 *  @see libraries/AC_AttitudeControl/ for multi-rotor control algorithms
 */
#define APM_BUILD_ArduCopter     2

/** @brief Fixed-wing aircraft autopilot including conventional planes and VTOLs
 *  
 *  Implements flight control for traditional fixed-wing aircraft with support
 *  for VTOL (Vertical Takeoff and Landing) configurations. Features include
 *  terrain following, energy management (TECS), and long-range mission execution.
 *  Supports both conventional and tailsitter VTOL configurations.
 *  
 *  @see ArduPlane/ directory for implementation details
 *  @see libraries/AP_TECS/ for energy management algorithms
 */
#define APM_BUILD_ArduPlane      3

/** @brief Antenna tracking system for ground-based directional antennas
 *  
 *  Controls ground-based antenna systems that track moving vehicles for
 *  telemetry, video transmission, or other communication purposes. Implements
 *  predictive tracking algorithms and supports multiple target types.
 *  
 *  @see AntennaTracker/ directory for implementation details
 *  @see libraries/AP_Mount/ for gimbal and tracking control
 */
#define APM_BUILD_AntennaTracker 4

/** @brief Fallback identifier for unrecognized or development builds
 *  
 *  Used as a default value when the build system cannot determine the specific
 *  vehicle type or for experimental builds that don't fit standard categories.
 *  
 *  @warning Should not be used in production firmware builds
 */
#define APM_BUILD_UNKNOWN        5

/** @brief Log replay utility for post-flight analysis and algorithm development
 *  
 *  Specialized build target for replaying recorded flight logs through
 *  ArduPilot algorithms for analysis, debugging, and algorithm development.
 *  Enables offline testing of control algorithms and sensor fusion improvements.
 *  
 *  @see Tools/Replay/ for implementation details
 *  @see libraries/AP_Logger/ for log file format specifications
 */
#define APM_BUILD_Replay         6

/** @brief Underwater vehicle autopilot for submarines and ROVs
 *  
 *  Implements depth control, buoyancy management, and underwater navigation
 *  for autonomous underwater vehicles (AUVs) and remotely operated vehicles (ROVs).
 *  Features specialized algorithms for operating in three-dimensional underwater
 *  environments with limited GPS availability.
 *  
 *  @see ArduSub/ directory for implementation details
 *  @see libraries/AP_Baro/ for depth sensor integration
 */
#define APM_BUILD_ArduSub        7

/** @brief I/O processor firmware for external sensor and actuator management
 *  
 *  Specialized firmware for dedicated I/O microcontrollers that handle
 *  sensor data acquisition and actuator control, offloading these tasks
 *  from the main flight control processor for improved real-time performance.
 *  
 *  @see Tools/AP_Periph/ for peripheral device firmware
 *  @see libraries/AP_HAL_ChibiOS/ for hardware abstraction
 */
#define APM_BUILD_iofirmware     8

/** @brief Peripheral device firmware for CAN-based sensor nodes
 *  
 *  Implements firmware for distributed sensor nodes communicating via
 *  CAN bus (DroneCAN/UAVCAN). Enables modular system architectures with
 *  distributed processing and reduces wiring complexity in large systems.
 *  
 *  @see AP_Periph/ directory for implementation details
 *  @see libraries/AP_DroneCAN/ for CAN protocol implementation
 */
#define APM_BUILD_AP_Periph      9

/** @brief Data Abstraction Layer standalone utility for algorithm testing
 *  
 *  Specialized build for testing and validation of the Data Abstraction Layer
 *  (DAL) used in safety-critical applications. Enables isolated testing of
 *  sensor fusion algorithms and safety-critical code paths.
 *  
 *  @see libraries/AP_DAL/ for data abstraction implementation
 *  @see Tools/AP_DAL_Standalone/ for testing framework
 */
#define APM_BUILD_AP_DAL_Standalone 10

/** @brief Bootloader firmware for secure firmware updates
 *  
 *  Implements secure bootloader functionality for ArduPilot flight controllers,
 *  providing firmware validation, secure updates, and hardware initialization.
 *  Essential for production systems requiring tamper-resistant firmware management.
 *  
 *  @see AP_Bootloader/ directory for implementation details
 *  @see Tools/scripts/signing/ for firmware signing utilities
 */
#define APM_BUILD_AP_Bootloader  11

/** @brief Lighter-than-air vehicle autopilot for blimps and airships
 *  
 *  Specialized control algorithms for lighter-than-air vehicles including
 *  blimps, airships, and balloons. Implements buoyancy-aware flight control
 *  and wind-resistant navigation algorithms optimized for low-speed,
 *  high-endurance flight profiles.
 *  
 *  @see Blimp/ directory for implementation details
 *  @see libraries/AC_AttitudeControl/ for attitude control adaptations
 */
#define APM_BUILD_Blimp      12

/** @brief Traditional helicopter autopilot for single-rotor aircraft
 *  
 *  Implements flight control for traditional helicopters with cyclic, collective,
 *  and tail rotor control. Features specialized algorithms for autorotation,
 *  governor control, and helicopter-specific flight modes. Shares significant
 *  code with multi-rotor implementation while handling single-rotor dynamics.
 *  
 *  @see ArduCopter/heli_* files for helicopter-specific implementations
 *  @see libraries/AC_AttitudeControl/AC_AttitudeControl_Heli.h for control algorithms
 */
#define APM_BUILD_Heli       13

// @LoggerEnumEnd

/** @} */ // End of Vehicle Build Type Constants group

/**
 * @name Conditional Compilation Macros
 * @brief Build system integration macros for vehicle-specific code compilation
 * 
 * @details The ArduPilot build system defines APM_BUILD_DIRECTORY during compilation
 *          to enable vehicle-specific conditional compilation. These macros provide
 *          safe, compile-time checking of vehicle types while preventing usage in
 *          environments where build type detection is not available.
 * 
 * @note The build system (waf) sets APM_BUILD_DIRECTORY based on the vehicle
 *       directory being compiled (e.g., ArduCopter, ArduPlane, Rover).
 * 
 * @warning Attempting to use these macros without proper build system configuration
 *          will result in deliberate compile-time errors to prevent runtime issues.
 * 
 * @see wscript files in vehicle directories for build configuration
 * @see Tools/environment_install/ for development environment setup
 * @{
 */

#ifdef APM_BUILD_DIRECTORY

/**
 * @brief Check if current build matches specified vehicle type
 * 
 * @details This macro performs compile-time comparison between the requested
 *          vehicle type and the actual build directory being compiled. It enables
 *          conditional compilation of vehicle-specific code paths while maintaining
 *          a single shared codebase across all ArduPilot variants.
 * 
 * @param type One of the APM_BUILD_* constants (e.g., APM_BUILD_ArduCopter)
 * 
 * @return true if the current build matches the specified type, false otherwise
 * 
 * @note This macro only works when APM_BUILD_DIRECTORY is defined by the build system.
 *       Using it in unsupported environments will cause compile-time errors.
 * 
 * @warning The comparison is performed at compile-time, so the result is constant
 *          for each build target. Runtime vehicle type changes are not possible.
 * 
 * Usage Examples:
 * @code
 * // Vehicle-specific parameter initialization
 * #if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
 *     // Copter-specific parameters and defaults
 *     set_copter_defaults();
 * #elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
 *     // Plane-specific parameters and defaults  
 *     set_plane_defaults();
 * #endif
 * 
 * // Conditional feature compilation
 * void update_control_system() {
 *     if (APM_BUILD_TYPE(APM_BUILD_ArduSub)) {
 *         // Underwater-specific control logic
 *         update_depth_control();
 *     } else {
 *         // Standard aircraft control logic
 *         update_altitude_control();
 *     }
 * }
 * @endcode
 * 
 * @see APM_BUILD_COPTER_OR_HELI for shared helicopter/multirotor checking
 * @see libraries/AP_Param/AP_Param.cpp for parameter system integration example
 */
#define APM_BUILD_TYPE(type) ((type) == APM_BUILD_DIRECTORY)

/**
 * @brief Convenience macro for checking both multirotor and helicopter builds
 * 
 * @details Traditional helicopters and multi-rotor copters share significant
 *          control algorithms, sensor processing, and flight mode implementations.
 *          This macro simplifies conditional compilation for code paths that
 *          apply to both vehicle types while excluding fixed-wing, ground, and
 *          underwater vehicles.
 * 
 * @return true if building for ArduCopter or Heli, false for all other vehicle types
 * 
 * @note Both helicopter and multirotor builds use similar attitude control systems,
 *       motor mixing algorithms, and flight modes despite different physical dynamics.
 * 
 * Usage Examples:
 * @code
 * // Rotorcraft-specific flight modes
 * #if APM_BUILD_COPTER_OR_HELI
 *     void setup_altitude_hold_mode() {
 *         // Altitude hold implementation for rotorcraft
 *         enable_thrust_vector_control();
 *         configure_vertical_position_controller();
 *     }
 * #endif
 * 
 * // Hover capability detection
 * bool vehicle_can_hover() {
 *     return APM_BUILD_COPTER_OR_HELI;
 * }
 * 
 * // Motor/rotor safety checks
 * void perform_rotor_checks() {
 *     if (APM_BUILD_COPTER_OR_HELI) {
 *         check_motor_esc_calibration();
 *         verify_propeller_installation();
 *     }
 * }
 * @endcode
 * 
 * @see ArduCopter/mode_* files for shared flight mode implementations
 * @see libraries/AC_AttitudeControl/ for shared control algorithms
 * @see ArduCopter/heli.cpp for helicopter-specific extensions
 */
#define APM_BUILD_COPTER_OR_HELI (APM_BUILD_TYPE(APM_BUILD_ArduCopter) || APM_BUILD_TYPE(APM_BUILD_Heli))

#else 

/**
 * @brief Deliberate compile-time error for unsupported APM_BUILD_TYPE usage
 * 
 * @details When APM_BUILD_DIRECTORY is not defined (indicating an unsupported
 *          build environment), this macro expands to an invalid identifier that
 *          causes immediate compilation failure. This prevents runtime errors
 *          from incorrect vehicle type detection.
 * 
 * @warning This will cause a compile-time error if APM_BUILD_TYPE is used
 *          without proper build system configuration.
 * 
 * Error message: "use of undeclared identifier '@Invalid_use_of_APM_BUILD_TYPE'"
 * 
 * @note The '@' character ensures the identifier is invalid in C/C++, making
 *       the error message clear and distinctive.
 * 
 * Resolution:
 * - Ensure you are using the ArduPilot build system (waf)
 * - Verify APM_BUILD_DIRECTORY is set in your build environment
 * - Check that you're building from a recognized vehicle directory
 * 
 * @see Tools/environment_install/ for proper development setup
 * @see BUILD.md for build system documentation
 */
#define APM_BUILD_TYPE(type) @Invalid_use_of_APM_BUILD_TYPE

/**
 * @brief Deliberate compile-time error for unsupported APM_BUILD_COPTER_OR_HELI usage
 * 
 * @details Similar to APM_BUILD_TYPE, this macro produces a compile-time error
 *          when used without proper build system configuration. Prevents runtime
 *          errors from incorrect helicopter/copter detection logic.
 * 
 * @warning This will cause a compile-time error if APM_BUILD_COPTER_OR_HELI is used
 *          without proper build system configuration.
 * 
 * Error message: "use of undeclared identifier '@Invalid_use_of_APM_BUILD_COPTER_OR_HELI'"
 * 
 * @see APM_BUILD_TYPE documentation for resolution steps
 */
#define APM_BUILD_COPTER_OR_HELI @Invalid_use_of_APM_BUILD_COPTER_OR_HELI

#endif

/** @} */ // End of Conditional Compilation Macros group

/**
 * @name Build System Integration
 * @brief Documentation for build system requirements and integration patterns
 * 
 * @details The ArduPilot build system automatically configures vehicle-specific
 *          compilation through the waf build tool and vehicle-specific wscript
 *          configuration files. Understanding this integration is essential for
 *          proper development and debugging.
 * 
 * @section build_requirements Build System Requirements
 * 
 * The build system must define the following compiler flags for proper operation:
 * - **APM_BUILD_DIRECTORY**: Set to the numeric vehicle type constant
 * - **APM_BUILD_DIR_NAME**: Set to the string name of the vehicle directory
 * - **CONFIG_HAL_BOARD**: Hardware abstraction layer board identifier
 * 
 * Example compiler flags for ArduCopter:
 * @code
 * -DAPM_BUILD_DIRECTORY=APM_BUILD_ArduCopter
 * -DAPM_BUILD_DIR_NAME="ArduCopter"
 * -DCONFIG_HAL_BOARD=HAL_BOARD_CHIBIOS
 * @endcode
 * 
 * @section logger_integration Logger Enumeration Integration
 * 
 * The @LoggerEnum and @LoggerEnumEnd markers enable automatic code generation
 * for the AP_Logger system. The python script Tools/scripts/extract_features.py
 * processes these markers to generate:
 * 
 * - Log message type enumerations in libraries/AP_Logger/LogStructure.h
 * - Ground control station compatibility mappings
 * - Log analysis tool integration data
 * 
 * @warning Modifying the @LoggerEnum markers or constant values may break
 *          log file compatibility with existing analysis tools and require
 *          coordinated updates across the entire toolchain.
 * 
 * @section cross_references Cross-References and Related Files
 * 
 * **Vehicle Implementation Directories:**
 * - ArduCopter/ - Multi-rotor helicopter implementation
 * - ArduPlane/ - Fixed-wing aircraft implementation  
 * - Rover/ - Ground vehicle implementation
 * - ArduSub/ - Underwater vehicle implementation
 * - AntennaTracker/ - Antenna tracking system
 * - Blimp/ - Lighter-than-air vehicle implementation
 * 
 * **Build Configuration Files:**
 * - wscript - Main build system configuration
 * - <Vehicle>/wscript - Vehicle-specific build settings
 * - Tools/autotest/<Vehicle>*.py - Vehicle-specific testing frameworks
 * 
 * **Core Library Integration Points:**
 * - libraries/AP_Vehicle/AP_Vehicle.h - Base vehicle class definition
 * - libraries/AP_Param/AP_Param.cpp - Parameter system vehicle detection
 * - libraries/AP_Logger/LogStructure.h - Logging system integration
 * - libraries/AC_AttitudeControl/ - Vehicle-specific control algorithms
 * - libraries/AP_Motors/ - Motor mixing and output generation
 * 
 * **Development and Testing Tools:**
 * - Tools/environment_install/ - Development environment setup scripts
 * - Tools/autotest/ - Automated testing framework with vehicle-specific tests
 * - Tools/Replay/ - Log replay utility for algorithm development
 * - SITL/ - Software-in-the-loop simulation for all vehicle types
 * 
 * @section usage_patterns Common Usage Patterns
 * 
 * **1. Vehicle-Specific Parameter Defaults:**
 * @code
 * void AP_Param::setup_vehicle_defaults() {
 *     #if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
 *         set_default_by_name("ANGLE_MAX", 4500);
 *         set_default_by_name("PILOT_SPEED_UP", 250);
 *     #elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
 *         set_default_by_name("CRUISE_SPEED", 12);
 *         set_default_by_name("FBWB_CLIMB_RATE", 2);
 *     #endif
 * }
 * @endcode
 * 
 * **2. Shared Algorithm Selection:**
 * @code
 * void AP_Navigation::setup_controllers() {
 *     if (APM_BUILD_COPTER_OR_HELI) {
 *         enable_position_controller();
 *         setup_altitude_hold();
 *     } else if (APM_BUILD_TYPE(APM_BUILD_ArduPlane)) {
 *         enable_L1_controller();
 *         setup_TECS_controller();
 *     }
 * }
 * @endcode
 * 
 * **3. Feature Availability Checking:**
 * @code
 * bool has_hover_capability() {
 *     return APM_BUILD_COPTER_OR_HELI || 
 *            APM_BUILD_TYPE(APM_BUILD_ArduSub) ||
 *            APM_BUILD_TYPE(APM_BUILD_Blimp);
 * }
 * @endcode
 * 
 * @note All conditional compilation should prefer compile-time checks over
 *       runtime vehicle type detection for optimal performance and code size.
 * 
 * @see BUILD.md for comprehensive build system documentation
 * @see CONTRIBUTING.md for development guidelines and coding standards
 * @see Tools/README.md for development tool documentation
 */
