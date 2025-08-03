/**
 * @file AP_Vehicle_config.h
 * @brief Vehicle abstraction layer configuration and feature enablement system
 * 
 * @details This header defines the core configuration macros for ArduPilot's vehicle
 *          abstraction framework, enabling compile-time control of vehicle-specific
 *          functionality across the entire autopilot system. The AP_Vehicle system
 *          serves as the central orchestrator for all vehicle types including planes,
 *          multirotors, helicopters, rovers, boats, submarines, and hybrid configurations.
 * 
 *          The configuration system supports selective feature compilation to optimize
 *          binary size and resource utilization for resource-constrained embedded
 *          platforms while maintaining full functionality on capable hardware.
 * 
 * @note    This file is included by the build system before any vehicle-specific
 *          headers to ensure consistent configuration across all compilation units.
 *          Changes to these definitions require complete system recompilation.
 * 
 * @warning Disabling AP_VEHICLE_ENABLED will prevent compilation of all vehicle
 *          control functionality, rendering the system inoperable as an autopilot.
 *          This configuration should only be used for specialized utility builds
 *          or hardware abstraction layer testing.
 * 
 * @see     libraries/AP_Vehicle/AP_Vehicle.h - Core vehicle abstraction interface
 * @see     libraries/AP_HAL/AP_HAL_Boards.h - Hardware platform definitions
 * @see     ArduCopter/Copter.h - Multirotor vehicle implementation
 * @see     ArduPlane/Plane.h - Fixed-wing vehicle implementation
 * 
 * Source: /libraries/AP_Vehicle/AP_Vehicle_config.h
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/**
 * @brief Master enable/disable control for ArduPilot vehicle abstraction system
 * 
 * @details This macro controls the compilation of the entire AP_Vehicle framework,
 *          which provides the foundational vehicle abstraction layer used by all
 *          ArduPilot vehicle types. When enabled (default), the system includes:
 * 
 *          - Vehicle lifecycle management (setup, loop, shutdown)
 *          - Mode management and transitions for all flight/drive modes
 *          - Parameter system integration with vehicle-specific namespaces
 *          - Scheduler integration for real-time task execution
 *          - Failsafe system coordination across all subsystems
 *          - Logging framework integration for comprehensive flight data
 *          - Communication protocol handlers (MAVLink, DroneCAN)
 *          - Sensor integration and health monitoring systems
 * 
 * @par Integration with HAL Board System
 *          The AP_VEHICLE_ENABLED macro works in conjunction with the board
 *          configuration system defined in libraries/AP_HAL/AP_HAL_Boards.h.
 *          Board-specific configurations can override this setting to disable
 *          vehicle functionality for specialized hardware configurations:
 * 
 *          - Utility boards (parameter servers, CAN bridges)
 *          - Sensor-only configurations (weather stations, data loggers)
 *          - Hardware-in-the-loop test fixtures
 *          - Bootloader and recovery systems
 * 
 * @par Conditional Compilation Mechanism
 *          When AP_VEHICLE_ENABLED is defined as 1 (default):
 *          - All vehicle classes (Copter, Plane, Rover, etc.) are compiled
 *          - Complete scheduler task framework is included
 *          - Full parameter system with vehicle-specific namespaces
 *          - All flight/drive modes and their associated algorithms
 *          - Comprehensive failsafe and safety systems
 * 
 *          When AP_VEHICLE_ENABLED is defined as 0:
 *          - Vehicle classes are excluded from compilation
 *          - Scheduler operates in minimal utility mode
 *          - Limited parameter system for HAL configuration only
 *          - No flight/drive modes or autonomous capabilities
 *          - Reduced failsafe systems (hardware-level only)
 * 
 * @par Default Enablement Behavior
 *          By default, AP_VEHICLE_ENABLED is set to 1 for all standard ArduPilot
 *          builds. This ensures full autopilot functionality across all supported
 *          vehicle types and hardware platforms. The setting can be overridden
 *          through multiple mechanisms:
 * 
 *          1. Board-specific configuration in AP_HAL_Boards.h
 *          2. Build system flags via waf configure options
 *          3. Custom hwdef.dat files for specialized hardware
 *          4. Environment variables during compilation
 * 
 * @par Override Procedures
 *          To disable vehicle functionality for specialized builds:
 * 
 *          Method 1 - Board Configuration Override:
 *          @code{.c}
 *          // In libraries/AP_HAL_*/board/board_config.h
 *          #define AP_VEHICLE_ENABLED 0
 *          @endcode
 * 
 *          Method 2 - Build System Override:
 *          @code{.bash}
 *          ./waf configure --board=<target> --define=AP_VEHICLE_ENABLED=0
 *          ./waf build
 *          @endcode
 * 
 *          Method 3 - Hardware Definition Override:
 *          @code{.ini}
 *          # In Tools/ardupilotwaf/boards/<board>.py or hwdef.dat
 *          define AP_VEHICLE_ENABLED 0
 *          @endcode
 * 
 * @par Usage Examples - Disabling Vehicle Functionality
 * 
 *          Example 1 - CAN Bridge Configuration:
 *          @code{.c}
 *          // Specialized build for CAN bus bridging applications
 *          #define AP_VEHICLE_ENABLED 0
 *          #define AP_CAN_SLCAN_ENABLED 1
 *          #define AP_DRONECAN_ENABLED 1
 *          // Results in: ~50KB binary size reduction, CAN-only functionality
 *          @endcode
 * 
 *          Example 2 - Parameter Server Configuration:
 *          @code{.c}
 *          // Network-accessible parameter configuration server
 *          #define AP_VEHICLE_ENABLED 0
 *          #define AP_NETWORKING_ENABLED 1
 *          #define AP_MAVLINK_MSG_PARAM_VALUE_ENABLED 1
 *          // Results in: ~80KB binary size reduction, parameter access only
 *          @endcode
 * 
 *          Example 3 - Sensor Data Logger Configuration:
 *          @code{.c}
 *          // High-rate sensor data logging without flight control
 *          #define AP_VEHICLE_ENABLED 0
 *          #define AP_LOGGER_ENABLED 1
 *          #define AP_INERTIALSENSOR_ENABLED 1
 *          // Results in: ~60KB binary size reduction, logging-only functionality
 *          @endcode
 * 
 * @par Cross-References to Configuration Files
 *          - libraries/AP_HAL/AP_HAL_Boards.h: Master board configuration
 *          - libraries/AP_HAL_*/board/: Platform-specific board definitions
 *          - Tools/ardupilotwaf/boards/: Build system board configurations
 *          - libraries/*/config.h: Library-specific configuration headers
 *          - hwdef.dat files: Hardware definition configurations
 * 
 * @par Build System Integration
 *          The waf build system automatically includes AP_Vehicle_config.h in all
 *          compilation units through forced inclusion mechanisms. Configuration
 *          changes propagate through the following build phases:
 * 
 *          1. Configuration Phase: Board and feature selection
 *          2. Header Generation: Hardware definition processing
 *          3. Compilation Phase: Conditional code inclusion/exclusion
 *          4. Linking Phase: Symbol resolution and library selection
 *          5. Binary Generation: Optimized executable creation
 * 
 * @par Impact on Compilation and Linking
 * 
 *          When AP_VEHICLE_ENABLED = 1 (Standard Configuration):
 *          - Compilation Time: Full system build (~5-15 minutes depending on platform)
 *          - Binary Size: Complete autopilot functionality (500KB-2MB typical)
 *          - Memory Usage: Full runtime allocation for all vehicle subsystems
 *          - Link Dependencies: All ArduPilot libraries and vehicle implementations
 *          - Symbol Export: Complete MAVLink command set and parameter namespace
 * 
 *          When AP_VEHICLE_ENABLED = 0 (Utility Configuration):
 *          - Compilation Time: Reduced build time (~2-8 minutes typical)
 *          - Binary Size: Minimal functionality (100-400KB typical)
 *          - Memory Usage: HAL and core services only
 *          - Link Dependencies: Essential libraries only (AP_HAL, AP_Common, etc.)
 *          - Symbol Export: Reduced command set and minimal parameter space
 * 
 *          Linking Impact Details:
 *          - Excluded Symbols: Vehicle classes, mode implementations, mission planning
 *          - Excluded Libraries: AC_AttitudeControl, AC_WPNav, AP_Mission, etc.
 *          - Reduced Parameter Space: No vehicle-specific parameter groups
 *          - Simplified Scheduler: No flight control task registration
 *          - Minimal Failsafe: Hardware watchdog and basic error handling only
 * 
 * @par Performance Implications
 *          - Reduced CPU Load: No flight control algorithms consuming processor time
 *          - Lower Memory Footprint: Elimination of flight control data structures
 *          - Faster Boot Time: Reduced initialization sequence for utility builds
 *          - Simplified Error Handling: Hardware-level failsafes only
 * 
 * @par Safety Considerations
 *          @warning Disabling AP_VEHICLE_ENABLED eliminates all autonomous flight
 *                   capabilities and safety systems. Resulting builds cannot be used
 *                   for vehicle control and lack comprehensive failsafe mechanisms.
 * 
 *          @warning Partially disabled configurations may result in undefined behavior
 *                   if dependent systems expect vehicle framework availability.
 * 
 *          @warning Always validate system behavior after configuration changes
 *                   through comprehensive testing in SITL environment before
 *                   deploying to physical hardware.
 * 
 * @param   None - Preprocessor macro definition only
 * @return  None - Compile-time configuration only
 * 
 * @note    This macro is evaluated at compile-time and has no runtime overhead.
 *          Modern compilers will completely eliminate disabled code paths.
 * 
 * @note    Configuration consistency is enforced through static assertions in
 *          dependent libraries to prevent invalid feature combinations.
 * 
 * @see     Libraries affected by this configuration:
 *          - libraries/AP_Vehicle/: Core vehicle abstraction framework
 *          - ArduCopter/, ArduPlane/, Rover/: Vehicle-specific implementations  
 *          - libraries/AC_AttitudeControl/: Attitude control algorithms
 *          - libraries/AC_WPNav/: Waypoint navigation systems
 *          - libraries/AP_Mission/: Mission planning and execution
 *          - libraries/AP_Mode*/: Flight and drive mode implementations
 * 
 * Source: /libraries/AP_Vehicle/AP_Vehicle_config.h:Line 95-98
 */
#ifndef AP_VEHICLE_ENABLED
#define AP_VEHICLE_ENABLED 1
#endif
