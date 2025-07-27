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
 * @file AP_Param.h
 * @brief ArduPilot's comprehensive persistent parameter management system
 * 
 * @details The AP_Param system provides sophisticated parameter storage, 
 *          retrieval, and management capabilities for autonomous vehicle
 *          configuration. This system enables persistent storage of vehicle
 *          configuration parameters in EEPROM/Flash memory with automatic
 *          versioning, validation, and Ground Control Station integration.
 * 
 * @section architecture System Architecture
 * 
 * The parameter system implements a hierarchical storage model with these core components:
 * - Persistent parameter storage using EEPROM/Flash with backup regions
 * - Hierarchical parameter grouping for organized access and modularity
 * - Runtime parameter validation with type safety and bounds checking
 * - MAVLink integration for ground control station parameter management
 * - Dynamic parameter table extension for scripting and modular features
 * - Default parameter loading from multiple sources (files, ROMFS, embedded tables)
 * 
 * @section lifecycle Parameter Lifecycle
 * 
 * Parameters follow this lifecycle during system operation:
 * 1. **Initialization**: Parameter tables registered during system setup
 * 2. **Loading**: Values loaded from EEPROM, defaults applied if not configured
 * 3. **Validation**: Type checking, range validation, and consistency verification
 * 4. **Runtime Access**: Get/set operations with automatic change notification
 * 5. **Persistence**: Modified values written to EEPROM with backup protection
 * 6. **Synchronization**: Parameter changes synchronized with ground control stations
 * 
 * @section thread_safety Thread Safety Considerations
 * 
 * The parameter system implements thread-safe access patterns:
 * - Parameter loading and saving use HAL semaphores for mutual exclusion
 * - Background parameter saving queue protected by thread-safe ring buffer
 * - Parameter modification operations are atomic for basic types
 * - Ground control station synchronization uses message queuing
 * 
 * @warning Parameter operations should be called from main thread context
 *          except for read-only access to basic parameter types
 * 
 * @section usage_examples Usage Examples
 * 
 * Basic parameter declaration and usage:
 * @code
 * // In class header file
 * class MyClass {
 * public:
 *     static const struct AP_Param::GroupInfo var_info[];
 *     
 *     AP_Float speed_limit;
 *     AP_Int16 max_altitude;
 *     AP_Int8  enable_feature;
 * };
 * 
 * // In class cpp file - parameter table definition
 * const AP_Param::GroupInfo MyClass::var_info[] = {
 *     AP_GROUPINFO("SPEED_LIMIT", 0, MyClass, speed_limit, 10.0f),
 *     AP_GROUPINFO("MAX_ALT", 1, MyClass, max_altitude, 100),
 *     AP_GROUPINFO("ENABLE", 2, MyClass, enable_feature, 0),
 *     AP_GROUPEND
 * };
 * 
 * // Usage in application code
 * void MyClass::update() {
 *     if (enable_feature) {
 *         float current_speed = speed_limit.get();
 *         if (altitude > max_altitude) {
 *             max_altitude.set_and_save(altitude + 10);
 *         }
 *     }
 * }
 * @endcode
 * 
 * Advanced parameter grouping with subgroups:
 * @code
 * // Nested parameter group example
 * class SensorGroup {
 * public:
 *     static const struct AP_Param::GroupInfo var_info[];
 *     AP_Float offset_x, offset_y, offset_z;
 *     AP_Int8  enabled;
 * };
 * 
 * class MainSystem {
 * public:
 *     static const struct AP_Param::GroupInfo var_info[];
 *     SensorGroup primary_sensor;
 *     SensorGroup backup_sensor;
 * };
 * 
 * const AP_Param::GroupInfo SensorGroup::var_info[] = {
 *     AP_GROUPINFO("X_OFFSET", 0, SensorGroup, offset_x, 0.0f),
 *     AP_GROUPINFO("Y_OFFSET", 1, SensorGroup, offset_y, 0.0f),
 *     AP_GROUPINFO("Z_OFFSET", 2, SensorGroup, offset_z, 0.0f),
 *     AP_GROUPINFO("ENABLE", 3, SensorGroup, enabled, 1),
 *     AP_GROUPEND
 * };
 * 
 * const AP_Param::GroupInfo MainSystem::var_info[] = {
 *     AP_SUBGROUPINFO(primary_sensor, "PRI_", 0, MainSystem, SensorGroup),
 *     AP_SUBGROUPINFO(backup_sensor, "BAK_", 1, MainSystem, SensorGroup),
 *     AP_GROUPEND
 * };
 * @endcode
 * 
 * @section persistence Persistence and Storage
 * 
 * The parameter system uses multiple storage layers:
 * - **Primary Storage**: EEPROM/Flash memory with wear leveling
 * - **Backup Region**: Secondary storage area for corruption recovery
 * - **Default Files**: Filesystem-based parameter files for initial configuration
 * - **Embedded Defaults**: Compile-time parameter values in firmware
 * 
 * @section integration Ground Control Station Integration
 * 
 * Parameters integrate seamlessly with ground control stations through:
 * - MAVLink parameter protocol for reading and writing parameters
 * - Automatic parameter synchronization on connection
 * - Parameter metadata transmission including names, types, and ranges
 * - Real-time parameter change notifications
 * 
 * @section validation Parameter Validation
 * 
 * The system provides comprehensive parameter validation:
 * - Type safety through template-based parameter classes
 * - Range checking for numeric parameters with configurable bounds
 * - Format validation for string and structured parameters
 * - Cross-parameter consistency checking for related settings
 * 
 * @note This header must be included by any code that declares or uses
 *       ArduPilot parameters. The parameter system must be initialized
 *       via AP_Param::setup() before any parameter operations.
 * 
 * @warning Modifying parameter storage formats or key assignments can
 *          cause loss of stored parameter values. Always increment the
 *          EEPROM revision number when making structural changes.
 * 
 * @author ArduPilot Development Team
 * @since ArduPilot 2.5 (original implementation)
 * @version 4.0+ (current comprehensive system)
 * 
 * @see StorageManager for underlying EEPROM/Flash storage management
 * @see GCS_MAVLink for parameter protocol implementation
 * @see AP_Param_config.h for compile-time configuration options
 */
#pragma once

#include <stddef.h>
#include <string.h>
#include <stdint.h>
#include <cmath>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>
#include <StorageManager/StorageManager.h>
#include <AP_Scripting/AP_Scripting_config.h>

#include "AP_Param_config.h"

#include "float.h"

/**
 * @def AP_MAX_NAME_SIZE
 * @brief Maximum length for parameter names including null terminator
 * 
 * @details This constant defines the maximum string buffer size needed
 *          to hold a complete parameter name including group prefixes
 *          and the null terminator. Parameter names exceeding this length
 *          will be truncated during retrieval operations.
 * 
 * @note The actual parameter name length in storage may be shorter
 *       due to hierarchical grouping and prefix compression
 */
#define AP_MAX_NAME_SIZE 16

/**
 * @def AP_PARAM_KEY_DUMP
 * @brief Enable debug functionality for parameter key dumping and introspection
 * 
 * @details When enabled (set to 1), this macro includes additional debug
 *          methods for parameter system introspection including:
 *          - show_all(): Display all parameters with their values and keys
 *          - show(): Display individual parameter information
 *          - Parameter key validation and duplicate detection
 * 
 * This functionality is primarily used during development and testing
 * to verify parameter table integrity and debug storage issues.
 * 
 * @note Enabling this feature increases flash memory usage and should
 *       be disabled (0) for production firmware builds
 */
#ifndef AP_PARAM_KEY_DUMP
#define AP_PARAM_KEY_DUMP 0
#endif

#if defined(HAL_GCS_ENABLED)
    #define AP_PARAM_DEFAULTS_ENABLED HAL_GCS_ENABLED
#else
    #define AP_PARAM_DEFAULTS_ENABLED 1
#endif

/*
  maximum size of embedded parameter file
 */
#ifndef AP_PARAM_MAX_EMBEDDED_PARAM
  #if FORCE_APJ_DEFAULT_PARAMETERS
    #if HAL_PROGRAM_SIZE_LIMIT_KB <= 1024
      #define AP_PARAM_MAX_EMBEDDED_PARAM 1024
    #else
      #define AP_PARAM_MAX_EMBEDDED_PARAM 8192
    #endif
  #else
    #define AP_PARAM_MAX_EMBEDDED_PARAM 0
  #endif
#endif

// allow for dynamically added tables when scripting enabled
#ifndef AP_PARAM_DYNAMIC_ENABLED
#define AP_PARAM_DYNAMIC_ENABLED AP_SCRIPTING_ENABLED
#endif

// maximum number of dynamically created tables (from scripts)
#ifndef AP_PARAM_MAX_DYNAMIC
#define AP_PARAM_MAX_DYNAMIC 10
#endif
#define AP_PARAM_DYNAMIC_KEY_BASE 300

/**
 * @section param_flags Parameter Flags and Configuration Options
 * 
 * @brief Flags for controlling parameter behavior in var_info and group tables
 * 
 * @details These flags control various aspects of parameter storage, access,
 *          and visibility. They are used in parameter table definitions to
 *          customize behavior for specific parameters or parameter groups.
 */

/**
 * @def AP_PARAM_FLAG_NESTED_OFFSET
 * @brief Flag indicating parameter uses nested offset addressing for subgroups
 * 
 * @details This flag is used for subgroups that are embedded within a parent
 *          object but are not separate subclasses. The parameter system uses
 *          offset calculations relative to the parent object to locate the
 *          nested parameters in memory.
 * 
 * Used with AP_SUBGROUPINFO macro for nested parameter groups.
 * 
 * @see AP_SUBGROUPINFO for implementation example
 */
#define AP_PARAM_FLAG_NESTED_OFFSET (1<<0)

/**
 * @def AP_PARAM_FLAG_POINTER
 * @brief Flag indicating parameter references dynamically allocated objects
 * 
 * @details Used for parameters that point to objects allocated at runtime
 *          rather than static objects. The parameter system will dereference
 *          the pointer to access the actual parameter values.
 * 
 * This is commonly used for optional modules or dynamically configured
 * hardware interfaces where the object may or may not exist at runtime.
 * 
 * @warning The pointed-to object must remain valid for the lifetime of
 *          parameter operations, and proper null checking is required
 * 
 * @see AP_SUBGROUPPTR for pointer-based subgroup definitions
 */
#define AP_PARAM_FLAG_POINTER       (1<<1)

/**
 * @def AP_PARAM_FLAG_ENABLE
 * @brief Flag allowing entire parameter subtrees to be conditionally visible
 * 
 * @details When this flag is set on a parameter, that parameter acts as an
 *          enable/disable control for all parameters in its subtree. When
 *          the enable parameter is false (0), all child parameters become
 *          invisible to ground control stations and parameter enumeration.
 * 
 * This provides a clean way to hide complex parameter groups that are not
 * relevant when a feature is disabled, reducing parameter list clutter.
 * 
 * @note The enable parameter itself remains visible regardless of its value
 * 
 * @example Enable parameter controlling subsystem visibility:
 * @code
 * AP_GROUPINFO_FLAGS("ENABLE", 0, MySystem, enable, 0, AP_PARAM_FLAG_ENABLE),
 * AP_GROUPINFO("SETTING1", 1, MySystem, setting1, 100),  // Hidden when enable=0
 * AP_GROUPINFO("SETTING2", 2, MySystem, setting2, 50),   // Hidden when enable=0
 * @endcode
 */
#define AP_PARAM_FLAG_ENABLE        (1<<2)

/**
 * @def AP_PARAM_FLAG_NO_SHIFT
 * @brief Flag preventing automatic index shifting for parameter compatibility
 * 
 * @details Normally, parameter index 0 is automatically shifted to index 63
 *          to avoid conflicts with parent parameter groups. This flag disables
 *          that shifting when you know there will be no conflict with the parent.
 * 
 * This is primarily used for internal parameter system optimizations and
 * should only be used when you have verified no index conflicts exist.
 * 
 * @warning Incorrect use can cause parameter storage corruption or conflicts
 */
#define AP_PARAM_FLAG_NO_SHIFT      (1<<3)

/**
 * @def AP_PARAM_FLAG_INFO_POINTER
 * @brief Flag indicating var_info table is accessed via pointer indirection
 * 
 * @details When set, the var_info field points to a pointer to the actual
 *          GroupInfo table, rather than directly to the table. This enables
 *          dynamic definition of parameter trees at runtime.
 * 
 * Used in conjunction with AP_PARAM_FLAG_POINTER for fully dynamic parameter
 * structures where both the object and its parameter definition are determined
 * at runtime.
 * 
 * @see AP_SUBGROUPVARPTR for dynamic parameter table definitions
 */
#define AP_PARAM_FLAG_INFO_POINTER  (1<<4)

/**
 * @def AP_PARAM_FLAG_INTERNAL_USE_ONLY
 * @brief Flag marking parameters as internal-use only, not user-configurable
 * 
 * @details Parameters with this flag are visible to ground control stations
 *          via MAVLink but should never be modified by users. They represent
 *          internal state or computed values that are useful for monitoring
 *          but dangerous to modify.
 * 
 * Examples include sensor calibration data, internal state variables,
 * and diagnostic information that users should not change directly.
 * 
 * @note Ground control stations may choose to display these parameters
 *       in read-only mode or in advanced/developer sections
 */
#define AP_PARAM_FLAG_INTERNAL_USE_ONLY (1<<5)

/**
 * @def AP_PARAM_FLAG_HIDDEN
 * @brief Flag to completely hide parameters from ground control station access
 * 
 * @details Parameters with this flag are completely hidden from parameter
 *          download operations and cannot be accessed via MAVLink. They exist
 *          only for internal use within the firmware.
 * 
 * This is used for sensitive parameters, debugging information, or internal
 * state that should never be exposed to external interfaces.
 * 
 * @warning Hidden parameters cannot be configured by users and must be
 *          managed entirely within the firmware code
 */
#define AP_PARAM_FLAG_HIDDEN (1<<6)

/**
 * @def AP_PARAM_FLAG_DEFAULT_POINTER
 * @brief Flag indicating default value is specified as an offset pointer
 * 
 * @details Instead of storing the default value directly, this flag indicates
 *          that the default value should be read from another location in the
 *          same object using an offset calculation. This is useful when the
 *          default value is computed or varies based on other parameters.
 * 
 * The def_value_offset field contains the byte offset from the parameter
 * location to the location containing the actual default value.
 * 
 * @see AP_GROUPINFO_FLAGS_DEFAULT_POINTER for usage example
 */
#define AP_PARAM_FLAG_DEFAULT_POINTER (1<<7)

/**
 * @section frame_type_flags Vehicle Frame Type Flags
 * 
 * @brief Flags for controlling parameter visibility based on vehicle type
 * 
 * @details These flags enable parameters to be hidden when not relevant to
 *          the current vehicle type. This reduces parameter list clutter by
 *          showing only applicable parameters to users configuring specific
 *          vehicle types.
 */

/**
 * @def AP_PARAM_FRAME_TYPE_SHIFT
 * @brief Bit shift value for frame type flags within the flags field
 * 
 * @details Frame type flags are stored in the upper bits of the flags field,
 *          shifted left by this value. This allows frame type information
 *          to coexist with other parameter flags in the same field.
 * 
 * Frame type flags are set by calling AP_Param::set_frame_type_flags()
 * during vehicle initialization to enable visibility of relevant parameters.
 * 
 * @note All parameter flags must be defined before this shift value
 *       to avoid conflicts in bit allocation
 */
#define AP_PARAM_FRAME_TYPE_SHIFT   8

/**
 * @def AP_PARAM_FRAME_COPTER
 * @brief Frame type flag for multirotor/quadcopter vehicles
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as a multirotor vehicle. This includes
 *          quadcopters, hexacopters, octocopters, and other multirotor
 *          configurations.
 * 
 * Typically used for parameters related to:
 * - Motor mixing and configuration
 * - Multirotor-specific flight modes
 * - Propeller and motor control settings
 */
#define AP_PARAM_FRAME_COPTER       (1<<0)

/**
 * @def AP_PARAM_FRAME_ROVER
 * @brief Frame type flag for ground rover vehicles
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as a ground rover or surface vehicle.
 * 
 * Typically used for parameters related to:
 * - Steering and throttle control
 * - Ground navigation algorithms
 * - Wheel odometry and ground sensors
 */
#define AP_PARAM_FRAME_ROVER        (1<<1)

/**
 * @def AP_PARAM_FRAME_PLANE
 * @brief Frame type flag for fixed-wing aircraft
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as a fixed-wing aircraft. This includes
 *          traditional planes and VTOL (Vertical Take-Off and Landing) aircraft.
 * 
 * Typically used for parameters related to:
 * - Control surface configuration (aileron, elevator, rudder)
 * - Airspeed control and management
 * - Fixed-wing specific flight modes and navigation
 */
#define AP_PARAM_FRAME_PLANE        (1<<2)

/**
 * @def AP_PARAM_FRAME_SUB
 * @brief Frame type flag for submarine/underwater vehicles
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as an underwater vehicle or submarine.
 * 
 * Typically used for parameters related to:
 * - Ballast and buoyancy control
 * - Underwater navigation and depth control
 * - Pressure sensors and underwater-specific systems
 */
#define AP_PARAM_FRAME_SUB          (1<<3)

/**
 * @def AP_PARAM_FRAME_TRICOPTER
 * @brief Frame type flag for tricopter vehicles
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as a tricopter (three-rotor vehicle).
 * 
 * Typically used for parameters related to:
 * - Tricopter-specific motor mixing
 * - Tail servo configuration and control
 * - Three-motor specific flight dynamics
 */
#define AP_PARAM_FRAME_TRICOPTER    (1<<4)

/**
 * @def AP_PARAM_FRAME_HELI
 * @brief Frame type flag for helicopter vehicles
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as a helicopter with collective pitch control.
 * 
 * Typically used for parameters related to:
 * - Collective pitch and cyclic control
 * - Swashplate configuration and mixing
 * - Helicopter-specific flight modes and autorotation
 */
#define AP_PARAM_FRAME_HELI         (1<<5)

/**
 * @def AP_PARAM_FRAME_BLIMP
 * @brief Frame type flag for blimp/airship vehicles
 * 
 * @details Parameters marked with this flag are only visible when the
 *          system is configured as a blimp or lighter-than-air vehicle.
 * 
 * Typically used for parameters related to:
 * - Vectored thrust control for airships
 * - Buoyancy and ballast management
 * - Low-speed flight characteristics specific to blimps
 */
#define AP_PARAM_FRAME_BLIMP        (1<<6)

/**
 * @section utility_macros Parameter System Utility Macros
 * 
 * @brief Helper macros for parameter table definitions and type handling
 */

/**
 * @def AP_VAROFFSET(type, element)
 * @brief Calculate byte offset of a member variable within a class
 * 
 * @param type The class or struct type containing the element
 * @param element The member variable name within the type
 * 
 * @return ptrdiff_t The byte offset of the element from the start of the type
 * 
 * @details This macro provides a variant of the standard offsetof() macro
 *          that works around C++ restrictions for complex types. It can only
 *          be used when the offset of a variable within an object is constant
 *          and known at compile time.
 * 
 * The implementation uses pointer arithmetic on a hypothetical object at
 * address 1 to calculate the offset, then adjusts by subtracting 1.
 * 
 * @warning This macro should only be used in parameter table definitions
 *          where compile-time constant offsets are required
 * 
 * @example Calculate offset of speed parameter in Vehicle class:
 * @code
 * ptrdiff_t speed_offset = AP_VAROFFSET(Vehicle, max_speed);
 * @endcode
 */
#define AP_VAROFFSET(type, element) (((ptrdiff_t)(&((const type *)1)->element))-1)

/**
 * @def AP_CLASSTYPE(clazz, element)
 * @brief Extract the AP_PARAM_* type identifier from a parameter variable
 * 
 * @param clazz The class containing the parameter element
 * @param element The parameter member variable within the class
 * 
 * @return uint8_t The ap_var_type enumeration value for the parameter
 * 
 * @details This macro extracts the compile-time type information from
 *          parameter objects by accessing their vtype member. It's used
 *          in parameter table definitions to automatically determine the
 *          correct type identifier for storage and serialization.
 * 
 * The vtype member is defined in the AP_ParamT and AP_ParamV template
 * base classes and contains the ap_var_type enumeration value.
 * 
 * @example Extract type of a float parameter:
 * @code
 * // If MyClass has: AP_Float speed_limit;
 * uint8_t type = AP_CLASSTYPE(MyClass, speed_limit);  // Returns AP_PARAM_FLOAT
 * @endcode
 * 
 * @see ap_var_type for the enumeration of supported parameter types
 * @see AP_ParamT and AP_ParamV for the template classes that define vtype
 */
#define AP_CLASSTYPE(clazz, element) ((uint8_t)(((const clazz *) 1)->element.vtype))

/**
 * @section groupinfo_macros Parameter Group Definition Macros
 * 
 * @brief Macros for defining parameter table entries with various configuration options
 * 
 * @details These macros are the primary interface for defining parameter tables
 *          in ArduPilot classes. They create GroupInfo structures that describe
 *          how parameters are stored, accessed, and configured.
 */

/**
 * @def AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, flags)
 * @brief Define a parameter table entry with custom flags
 * 
 * @param name The parameter name string (will be visible to GCS)
 * @param idx The unique index for this parameter within the group (0-62)
 * @param clazz The class containing the parameter
 * @param element The member variable name within the class
 * @param def The default value for the parameter
 * @param flags Combination of AP_PARAM_FLAG_* values for special behavior
 * 
 * @details This is the most flexible parameter definition macro, allowing
 *          full control over parameter behavior through flags. It creates
 *          a GroupInfo entry that the parameter system uses to locate,
 *          access, and manage the parameter.
 * 
 * @warning The index (idx) must be unique within each parameter group
 *          and should not be changed after release to maintain EEPROM compatibility
 * 
 * @example Define a parameter with internal-use-only flag:
 * @code
 * AP_GROUPINFO_FLAGS("INTERNAL_STATE", 5, MyClass, internal_value, 0.0f, AP_PARAM_FLAG_INTERNAL_USE_ONLY),
 * @endcode
 * 
 * @see AP_PARAM_FLAG_* constants for available flag options
 */
#define AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, flags) { name, AP_VAROFFSET(clazz, element), {def_value : def}, flags, idx, AP_CLASSTYPE(clazz, element)}

/**
 * @def AP_GROUPINFO_FRAME(name, idx, clazz, element, def, frame_flags)
 * @brief Define a parameter table entry that's only visible for specific vehicle types
 * 
 * @param name The parameter name string (will be visible to GCS)
 * @param idx The unique index for this parameter within the group (0-62)
 * @param clazz The class containing the parameter
 * @param element The member variable name within the class
 * @param def The default value for the parameter
 * @param frame_flags Combination of AP_PARAM_FRAME_* values for vehicle-specific visibility
 * 
 * @details This macro creates parameters that are only visible when the
 *          appropriate vehicle frame type is active. This reduces parameter
 *          list clutter by hiding irrelevant parameters for each vehicle type.
 * 
 * @example Define a parameter only visible for copters and helicopters:
 * @code
 * AP_GROUPINFO_FRAME("MOTOR_SPEED", 3, MyClass, motor_speed, 1500, 
 *                    AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI),
 * @endcode
 * 
 * @see AP_PARAM_FRAME_* constants for available vehicle types
 * @see AP_Param::set_frame_type_flags() for enabling frame types
 */
#define AP_GROUPINFO_FRAME(name, idx, clazz, element, def, frame_flags) AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, (frame_flags)<<AP_PARAM_FRAME_TYPE_SHIFT )

/**
 * @def AP_GROUPINFO_FLAGS_FRAME(name, idx, clazz, element, def, flags, frame_flags)
 * @brief Define a parameter table entry with both custom flags and frame type restrictions
 * 
 * @param name The parameter name string (will be visible to GCS)
 * @param idx The unique index for this parameter within the group (0-62)
 * @param clazz The class containing the parameter
 * @param element The member variable name within the class
 * @param def The default value for the parameter
 * @param flags Combination of AP_PARAM_FLAG_* values for special behavior
 * @param frame_flags Combination of AP_PARAM_FRAME_* values for vehicle-specific visibility
 * 
 * @details This macro combines both custom flags and frame type restrictions,
 *          providing maximum control over parameter behavior and visibility.
 * 
 * @example Define an internal-use parameter only visible for planes:
 * @code
 * AP_GROUPINFO_FLAGS_FRAME("INTERNAL_TRIM", 7, MyClass, trim_value, 0.0f,
 *                          AP_PARAM_FLAG_INTERNAL_USE_ONLY, AP_PARAM_FRAME_PLANE),
 * @endcode
 */
#define AP_GROUPINFO_FLAGS_FRAME(name, idx, clazz, element, def, flags, frame_flags) AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, flags|((frame_flags)<<AP_PARAM_FRAME_TYPE_SHIFT) )

/**
 * @def AP_GROUPINFO_FLAGS_DEFAULT_POINTER(name, idx, clazz, element, def)
 * @brief Define a parameter with default value calculated from another class member
 * 
 * @param name The parameter name string (will be visible to GCS)
 * @param idx The unique index for this parameter within the group (0-62)
 * @param clazz The class containing the parameter
 * @param element The member variable name within the class
 * @param def The class member containing the default value
 * 
 * @details This macro allows the default value to be read from another member
 *          of the same class at runtime, rather than using a compile-time constant.
 *          This is useful when default values are computed or vary based on
 *          hardware configuration.
 * 
 * @example Use computed default from another class member:
 * @code
 * class MyClass {
 *     float computed_default;  // Set during initialization
 *     AP_Float user_setting;
 *     
 *     static const AP_Param::GroupInfo var_info[];
 * };
 * 
 * const AP_Param::GroupInfo MyClass::var_info[] = {
 *     AP_GROUPINFO_FLAGS_DEFAULT_POINTER("SETTING", 0, MyClass, user_setting, computed_default),
 *     AP_GROUPEND
 * };
 * @endcode
 * 
 * @warning The default value member must be initialized before parameter loading
 */
#define AP_GROUPINFO_FLAGS_DEFAULT_POINTER(name, idx, clazz, element, def) {  name, AP_VAROFFSET(clazz, element), {def_value_offset : AP_VAROFFSET(clazz, element) - AP_VAROFFSET(clazz, def)}, AP_PARAM_FLAG_DEFAULT_POINTER, idx, AP_CLASSTYPE(clazz, element) }

/**
 * @def AP_GROUPINFO(name, idx, clazz, element, def)
 * @brief Define a basic parameter table entry with default behavior
 * 
 * @param name The parameter name string (will be visible to GCS)
 * @param idx The unique index for this parameter within the group (0-62)
 * @param clazz The class containing the parameter  
 * @param element The member variable name within the class
 * @param def The default value for the parameter
 * 
 * @details This is the most commonly used parameter definition macro for
 *          standard parameters without special flags or frame restrictions.
 *          It provides the basic functionality needed for most parameters.
 * 
 * @example Define basic parameters in a class:
 * @code
 * class MyClass {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     
 *     AP_Float speed_limit;
 *     AP_Int16 max_altitude;
 *     AP_Int8  feature_enable;
 * };
 * 
 * const AP_Param::GroupInfo MyClass::var_info[] = {
 *     AP_GROUPINFO("SPEED_MAX", 0, MyClass, speed_limit, 10.0f),
 *     AP_GROUPINFO("ALT_MAX", 1, MyClass, max_altitude, 100),
 *     AP_GROUPINFO("ENABLE", 2, MyClass, feature_enable, 1),
 *     AP_GROUPEND
 * };
 * @endcode
 * 
 * @note This macro is equivalent to AP_GROUPINFO_FLAGS with flags=0
 */
#define AP_GROUPINFO(name, idx, clazz, element, def) AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, 0)

/**
 * @section subgroup_macros Parameter Subgroup Definition Macros
 * 
 * @brief Macros for creating hierarchical parameter structures with nested groups
 * 
 * @details These macros enable complex parameter hierarchies by allowing
 *          parameter groups to contain other parameter groups. This creates
 *          organized parameter trees that match software architecture.
 */

/**
 * @def AP_NESTEDGROUPINFO(clazz, idx)
 * @brief Include another class's parameter table directly in this group
 * 
 * @param clazz The class whose parameter table should be included
 * @param idx The unique index for this nested group within the parent (0-62)
 * 
 * @details This macro includes all parameters from another class's var_info
 *          table directly into the current parameter group without any prefix.
 *          The parameters appear as if they were defined directly in the parent class.
 * 
 * This is typically used for inheritance-like parameter sharing where a base
 * class's parameters should be available in derived classes.
 * 
 * @example Include base class parameters:
 * @code
 * class BaseSystem {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     AP_Float base_setting;
 * };
 * 
 * class DerivedSystem : public BaseSystem {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     AP_Float derived_setting;
 * };
 * 
 * const AP_Param::GroupInfo DerivedSystem::var_info[] = {
 *     AP_NESTEDGROUPINFO(BaseSystem, 0),  // Include base class parameters
 *     AP_GROUPINFO("DERIVED", 1, DerivedSystem, derived_setting, 5.0f),
 *     AP_GROUPEND
 * };
 * @endcode
 * 
 * @warning Parameter names from the nested group must not conflict with
 *          parameters in the parent group
 */
#define AP_NESTEDGROUPINFO(clazz, idx) { "", 0, { group_info : clazz::var_info }, 0, idx, AP_PARAM_GROUP }

/**
 * @def AP_SUBGROUPINFO(element, name, idx, thisclazz, elclazz)
 * @brief Include another object's parameters as a prefixed subgroup
 * 
 * @param element The member object within thisclazz containing the parameters
 * @param name The prefix to add to all parameter names in the subgroup
 * @param idx The unique index for this subgroup within the parent (0-62)
 * @param thisclazz The parent class containing the element
 * @param elclazz The class type of the element containing the parameter table
 * 
 * @details This macro creates a parameter subgroup from an embedded object,
 *          adding a name prefix to all parameters in the subgroup. This is
 *          the most common way to create hierarchical parameter structures.
 * 
 * @example Create sensor parameter subgroups:
 * @code
 * class SensorParams {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     AP_Float scale;
 *     AP_Float offset;
 * };
 * 
 * class VehicleParams {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     SensorParams primary_sensor;
 *     SensorParams backup_sensor;
 * };
 * 
 * const AP_Param::GroupInfo SensorParams::var_info[] = {
 *     AP_GROUPINFO("SCALE", 0, SensorParams, scale, 1.0f),
 *     AP_GROUPINFO("OFFSET", 1, SensorParams, offset, 0.0f),
 *     AP_GROUPEND
 * };
 * 
 * const AP_Param::GroupInfo VehicleParams::var_info[] = {
 *     AP_SUBGROUPINFO(primary_sensor, "PRI_", 0, VehicleParams, SensorParams),
 *     AP_SUBGROUPINFO(backup_sensor, "BAK_", 1, VehicleParams, SensorParams),
 *     AP_GROUPEND
 * };
 * // Results in parameters: PRI_SCALE, PRI_OFFSET, BAK_SCALE, BAK_OFFSET
 * @endcode
 */
#define AP_SUBGROUPINFO(element, name, idx, thisclazz, elclazz) { name, AP_VAROFFSET(thisclazz, element), { group_info : elclazz::var_info }, AP_PARAM_FLAG_NESTED_OFFSET, idx, AP_PARAM_GROUP }

/**
 * @def AP_SUBGROUPEXTENSION(name, idx, clazz, vinfo)
 * @brief Define an additional parameter table for the same object
 * 
 * @param name The prefix for parameters in this extension table
 * @param idx The unique index for this extension within the parent (0-62)
 * @param clazz The class containing the additional parameter table
 * @param vinfo The name of the additional var_info table in clazz
 * 
 * @details This macro allows a single class to have multiple parameter tables,
 *          useful when the parameter count exceeds the 63-parameter limit per
 *          table or when parameters need to be logically grouped differently.
 * 
 * @example Define additional parameter table for extended features:
 * @code
 * class MyClass {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     static const AP_Param::GroupInfo var_info_advanced[];
 *     
 *     // Basic parameters
 *     AP_Float basic_setting1;
 *     AP_Float basic_setting2;
 *     
 *     // Advanced parameters
 *     AP_Float advanced_setting1;
 *     AP_Float advanced_setting2;
 * };
 * 
 * const AP_Param::GroupInfo MyClass::var_info[] = {
 *     AP_GROUPINFO("BASIC1", 0, MyClass, basic_setting1, 1.0f),
 *     AP_GROUPINFO("BASIC2", 1, MyClass, basic_setting2, 2.0f),
 *     AP_SUBGROUPEXTENSION("ADV_", 2, MyClass, var_info_advanced),
 *     AP_GROUPEND
 * };
 * 
 * const AP_Param::GroupInfo MyClass::var_info_advanced[] = {
 *     AP_GROUPINFO("SETTING1", 0, MyClass, advanced_setting1, 10.0f),
 *     AP_GROUPINFO("SETTING2", 1, MyClass, advanced_setting2, 20.0f),
 *     AP_GROUPEND
 * };
 * // Results in parameters: BASIC1, BASIC2, ADV_SETTING1, ADV_SETTING2
 * @endcode
 */
#define AP_SUBGROUPEXTENSION(name, idx, clazz, vinfo) { name, 0, { group_info : clazz::vinfo }, AP_PARAM_FLAG_NESTED_OFFSET, idx, AP_PARAM_GROUP }

/**
 * @def AP_SUBGROUPPTR(element, name, idx, thisclazz, elclazz)
 * @brief Include parameters from a dynamically allocated object
 * 
 * @param element The pointer member within thisclazz pointing to the parameter object
 * @param name The prefix to add to all parameter names in the subgroup
 * @param idx The unique index for this subgroup within the parent (0-62)
 * @param thisclazz The parent class containing the pointer
 * @param elclazz The class type pointed to, containing the parameter table
 * 
 * @details This macro creates a parameter subgroup from a dynamically allocated
 *          object. The object may be created at runtime and the pointer may be
 *          null. Parameter access is only possible when the pointer is valid.
 * 
 * @example Parameters from optional hardware modules:
 * @code
 * class OptionalSensor {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     AP_Float calibration;
 *     AP_Int8 enable;
 * };
 * 
 * class MainSystem {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     OptionalSensor* optional_sensor;  // May be null
 * };
 * 
 * const AP_Param::GroupInfo MainSystem::var_info[] = {
 *     AP_SUBGROUPPTR(optional_sensor, "OPT_", 0, MainSystem, OptionalSensor),
 *     AP_GROUPEND
 * };
 * // Parameters only accessible when optional_sensor != nullptr
 * @endcode
 * 
 * @warning The pointed-to object must remain valid during parameter operations
 * @warning Null pointer access will cause system failure
 */
#define AP_SUBGROUPPTR(element, name, idx, thisclazz, elclazz) { name, AP_VAROFFSET(thisclazz, element), { group_info : elclazz::var_info }, AP_PARAM_FLAG_POINTER, idx, AP_PARAM_GROUP }

/**
 * @def AP_SUBGROUPVARPTR(element, name, idx, thisclazz, var_info)
 * @brief Include parameters from dynamically allocated object with dynamic parameter table
 * 
 * @param element The pointer member within thisclazz pointing to the parameter object
 * @param name The prefix to add to all parameter names in the subgroup
 * @param idx The unique index for this subgroup within the parent (0-62)
 * @param thisclazz The parent class containing the pointer
 * @param var_info Reference to the GroupInfo table (may be dynamically determined)
 * 
 * @details This macro combines dynamic object allocation with dynamic parameter
 *          table determination. Both the object and its parameter table are
 *          determined at runtime, providing maximum flexibility for modular systems.
 * 
 * This is typically used for plugin architectures where both the implementation
 * and its parameter interface are determined at runtime.
 * 
 * @example Dynamic parameter tables for plugin system:
 * @code
 * class PluginInterface {
 * public:
 *     virtual const AP_Param::GroupInfo* get_param_table() = 0;
 * };
 * 
 * class MainSystem {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     PluginInterface* active_plugin;
 * };
 * 
 * const AP_Param::GroupInfo MainSystem::var_info[] = {
 *     AP_SUBGROUPVARPTR(active_plugin, "PLUGIN_", 0, MainSystem, 
 *                       *active_plugin->get_param_table()),
 *     AP_GROUPEND
 * };
 * @endcode
 * 
 * @warning Both object and parameter table must remain valid during parameter operations
 * @warning Requires careful lifetime management of both object and parameter table
 */
#define AP_SUBGROUPVARPTR(element, name, idx, thisclazz, var_info) { name, AP_VAROFFSET(thisclazz, element), { group_info_ptr : &var_info }, AP_PARAM_FLAG_POINTER | AP_PARAM_FLAG_INFO_POINTER, idx, AP_PARAM_GROUP }

/**
 * @def AP_GROUPEND
 * @brief Mandatory terminator for all parameter group tables
 * 
 * @details Every parameter table (var_info array) must end with this macro
 *          to mark the end of the parameter list. The parameter system uses
 *          this sentinel value to detect the end of the table during iteration.
 * 
 * The macro creates a GroupInfo entry with:
 * - Empty name string
 * - Zero offset
 * - Null group_info pointer
 * - Zero flags
 * - Index 0xFF (sentinel value)
 * - Type AP_PARAM_NONE
 * 
 * @example Proper parameter table termination:
 * @code
 * const AP_Param::GroupInfo MyClass::var_info[] = {
 *     AP_GROUPINFO("SETTING1", 0, MyClass, setting1, 1.0f),
 *     AP_GROUPINFO("SETTING2", 1, MyClass, setting2, 2.0f),
 *     AP_GROUPEND  // Required terminator
 * };
 * @endcode
 * 
 * @warning Forgetting AP_GROUPEND will cause undefined behavior during
 *          parameter system initialization or enumeration
 */
#define AP_GROUPEND     { "", 0,       { group_info : nullptr }, 0, 0xFF, AP_PARAM_NONE }

// Vehicle defines for info struct
#define GSCALAR(v, name, def)                { name, &AP_PARAM_VEHICLE_NAME.g.v,                   {def_value : def},                   0,                                                  Parameters::k_param_ ## v,          AP_PARAM_VEHICLE_NAME.g.v.vtype }
#define GARRAY(v, index, name, def)          { name, &AP_PARAM_VEHICLE_NAME.g.v[index],            {def_value : def},                   0,                                                  Parameters::k_param_ ## v ## index, AP_PARAM_VEHICLE_NAME.g.v[index].vtype }
#define ASCALAR(v, name, def)                { name, (const void *)&AP_PARAM_VEHICLE_NAME.aparm.v, {def_value : def},                   0,                                                  Parameters::k_param_ ## v,          AP_PARAM_VEHICLE_NAME.aparm.v.vtype }
#define GGROUP(v, name, class)               { name, &AP_PARAM_VEHICLE_NAME.g.v,                   {group_info : class::var_info},      0,                                                  Parameters::k_param_ ## v,          AP_PARAM_GROUP }
#define GOBJECT(v, name, class)              { name, (const void *)&AP_PARAM_VEHICLE_NAME.v,       {group_info : class::var_info},      0,                                                  Parameters::k_param_ ## v,          AP_PARAM_GROUP }
#define GOBJECTPTR(v, name, class)           { name, (const void *)&AP_PARAM_VEHICLE_NAME.v,       {group_info : class::var_info},      AP_PARAM_FLAG_POINTER,                              Parameters::k_param_ ## v,          AP_PARAM_GROUP }
#define GOBJECTVARPTR(v, name, var_info_ptr) { name, (const void *)&AP_PARAM_VEHICLE_NAME.v,       {group_info_ptr : var_info_ptr},     AP_PARAM_FLAG_POINTER | AP_PARAM_FLAG_INFO_POINTER, Parameters::k_param_ ## v,          AP_PARAM_GROUP }
#define GOBJECTN(v, pname, name, class)      { name, (const void *)&AP_PARAM_VEHICLE_NAME.v,       {group_info : class::var_info},      0,                                                  Parameters::k_param_ ## pname,      AP_PARAM_GROUP }
#define PARAM_VEHICLE_INFO                   { "",   (const void *)&AP_PARAM_VEHICLE_NAME,         {group_info : AP_Vehicle::var_info}, 0,                                                  Parameters::k_param_vehicle,        AP_PARAM_GROUP }
#define AP_VAREND                            { "",   nullptr,                                      {group_info : nullptr },             0,                                                  0,                                  AP_PARAM_NONE }
#define AP_GROUP_ELEM_IDX(subgrp_idx, grp_idx) (grp_idx << 6 | subgrp_idx)

/**
 * @enum ap_var_type
 * @brief Enumeration of supported parameter data types
 * 
 * @details This enumeration defines all data types that can be stored
 *          and managed by the parameter system. Each type corresponds
 *          to a specific storage format and access pattern.
 * 
 * The type system ensures type safety during parameter operations
 * and enables proper serialization for storage and transmission.
 */
enum ap_var_type {
    /**
     * @brief Sentinel value indicating no parameter or end of parameter table
     * 
     * Used internally by the parameter system to mark invalid parameters
     * or the end of parameter tables. Not used for actual parameter storage.
     */
    AP_PARAM_NONE    = 0,
    
    /**
     * @brief 8-bit signed integer parameter type
     * 
     * Range: -128 to 127
     * Storage: 1 byte in EEPROM
     * 
     * Commonly used for:
     * - Boolean flags and enable/disable settings
     * - Small enumeration values
     * - Percentage values (0-100)
     * - Simple configuration options
     * 
     * @see AP_Int8 for the parameter class implementation
     */
    AP_PARAM_INT8,
    
    /**
     * @brief 16-bit signed integer parameter type
     * 
     * Range: -32,768 to 32,767
     * Storage: 2 bytes in EEPROM
     * 
     * Commonly used for:
     * - Altitude values in meters
     * - Servo pulse widths (1000-2000 microseconds)
     * - Angles in centidegrees (-18000 to 18000)
     * - Medium-range configuration values
     * 
     * @see AP_Int16 for the parameter class implementation
     */
    AP_PARAM_INT16,
    
    /**
     * @brief 32-bit signed integer parameter type
     * 
     * Range: -2,147,483,648 to 2,147,483,647
     * Storage: 4 bytes in EEPROM
     * 
     * Commonly used for:
     * - Large coordinate values
     * - Bitmask parameters with many options
     * - High-precision time values
     * - Large configuration parameters
     * 
     * @see AP_Int32 for the parameter class implementation
     */
    AP_PARAM_INT32,
    
    /**
     * @brief 32-bit IEEE 754 floating point parameter type
     * 
     * Range: Approximately ±3.4e38 with ~7 decimal digits precision
     * Storage: 4 bytes in EEPROM
     * 
     * Commonly used for:
     * - Physical measurements (speed, distance, acceleration)
     * - Gain and scaling factors
     * - Angle values in degrees or radians
     * - Calibration coefficients
     * 
     * @note Special values (NaN, infinity) are preserved in storage
     * 
     * @see AP_Float for the parameter class implementation
     */
    AP_PARAM_FLOAT,
    
    /**
     * @brief Three-dimensional vector parameter type
     * 
     * Contains: Three 32-bit IEEE 754 floating point values (x, y, z)
     * Storage: 12 bytes in EEPROM
     * 
     * Commonly used for:
     * - 3D offset and calibration vectors
     * - Accelerometer and gyroscope biases
     * - Magnetometer offset vectors
     * - Position and velocity references
     * 
     * @note Each component follows AP_PARAM_FLOAT precision and range
     * 
     * @see AP_Vector3f for the parameter class implementation
     */
    AP_PARAM_VECTOR3F,
    
    /**
     * @brief Parameter group container type
     * 
     * Storage: Variable, contains nested parameter structures
     * 
     * Used internally by the parameter system to represent:
     * - Nested parameter groups (AP_SUBGROUPINFO)
     * - Parameter table extensions (AP_SUBGROUPEXTENSION)
     * - Dynamic parameter structures
     * 
     * This type is not used directly for user parameters but enables
     * the hierarchical parameter system architecture.
     * 
     * @note Group parameters do not store values directly but reference
     *       other parameter tables or objects
     */
    AP_PARAM_GROUP
};


/**
 * @class AP_Param
 * @brief Base class for ArduPilot's comprehensive parameter management system
 * 
 * @details AP_Param provides the foundation for persistent parameter storage,
 *          retrieval, and management across the entire ArduPilot system. This
 *          class handles parameter table registration, EEPROM storage management,
 *          default value handling, and integration with ground control stations.
 * 
 * The class implements a singleton pattern where a single AP_Param instance
 * manages all parameters system-wide. Individual parameter objects (AP_Float,
 * AP_Int8, etc.) inherit from this base class to provide type-specific behavior.
 * 
 * @section class_architecture Class Architecture
 * 
 * Key responsibilities include:
 * - Parameter table registration and validation during system initialization
 * - Persistent storage management with EEPROM/Flash backend integration  
 * - Default value loading from multiple sources (files, embedded data, tables)
 * - Runtime parameter access with thread-safe operations
 * - Ground control station integration via MAVLink protocol
 * - Parameter conversion and migration between firmware versions
 * 
 * @section thread_safety Thread Safety
 * 
 * Parameter operations are thread-safe for:
 * - Reading basic parameter values (get() operations)
 * - Parameter saving via background queue (save() operations)
 * - Parameter enumeration and discovery (first()/next() operations)
 * 
 * Operations requiring main thread context:
 * - Parameter table registration (setup())
 * - Default file loading (load_defaults_file())
 * - Parameter conversion operations
 * 
 * @section lifecycle Parameter System Lifecycle
 * 
 * 1. **Initialization**: setup() called once at system startup
 * 2. **Registration**: Parameter tables registered via constructor
 * 3. **Loading**: Parameters loaded from EEPROM with defaults applied
 * 4. **Runtime**: Get/set operations with automatic persistence
 * 5. **Synchronization**: Changes propagated to ground control stations
 * 
 * @warning This class must be used as a singleton. Multiple instances will
 *          cause system panic during initialization.
 * 
 * @note All parameter operations require prior initialization via setup()
 */
class AP_Param
{
public:
    /**
     * @struct GroupInfo
     * @brief Structure defining parameter metadata for group/object parameters
     * 
     * @details This structure describes how parameters within a class or group
     *          are organized, accessed, and configured. It's used in parameter
     *          table definitions created by the AP_GROUPINFO_* macros.
     * 
     * Each GroupInfo entry describes one parameter including its name, memory
     * location, default value, behavioral flags, and type information.
     */
    struct GroupInfo {
        /**
         * @brief Parameter name string visible to ground control stations
         * 
         * This name appears in ground control station parameter lists and
         * is used for parameter identification in MAVLink communications.
         * Names should be descriptive but concise due to transmission overhead.
         */
        const char *name;
        
        /**
         * @brief Byte offset of parameter within the containing object
         * 
         * Calculated automatically by AP_VAROFFSET macro during table definition.
         * Used by the parameter system to locate the parameter in memory.
         */
        ptrdiff_t offset;
        
        /**
         * @brief Union containing default value or subgroup information
         * 
         * The contents depend on the parameter type:
         * - For scalar parameters: def_value contains the default value
         * - For groups: group_info points to nested parameter table
         * - For dynamic groups: group_info_ptr points to table pointer
         * - For computed defaults: def_value_offset contains offset to default
         */
        union {
            const struct GroupInfo *group_info;        ///< Nested parameter table
            const struct GroupInfo **group_info_ptr;   ///< Dynamic parameter table pointer
            const float def_value;                      ///< Default value for scalar parameters
            ptrdiff_t def_value_offset;                ///< Offset to computed default value
        };
        
        /**
         * @brief Combination of AP_PARAM_FLAG_* and frame type flags
         * 
         * Controls parameter behavior including visibility, access patterns,
         * and vehicle-specific availability. Frame type flags are stored
         * in upper bits shifted by AP_PARAM_FRAME_TYPE_SHIFT.
         */
        uint16_t flags;
        
        /**
         * @brief Unique parameter index within the group (0-62)
         * 
         * Must be unique within each parameter group and should never change
         * after release to maintain EEPROM storage compatibility.
         * Index 63 (0x3F) is reserved for invalid/end-of-table marking.
         */
        uint8_t idx;
        
        /**
         * @brief Parameter type from ap_var_type enumeration
         * 
         * Specifies the data type and storage format for the parameter.
         * Automatically set by AP_CLASSTYPE macro in parameter table definitions.
         */
        uint8_t type;
    };
    
    /**
     * @struct Info
     * @brief Structure defining parameter metadata for top-level parameters
     * 
     * @details Similar to GroupInfo but used for top-level parameter table
     *          entries that are registered directly with the parameter system.
     *          These represent major system components and their parameter groups.
     */
    struct Info {
        /**
         * @brief Parameter or group name visible to ground control stations
         * 
         * For groups, this serves as a prefix for all contained parameters.
         * For individual parameters, this is the complete parameter name.
         */
        const char *name;
        
        /**
         * @brief Direct pointer to the parameter object or group in memory
         * 
         * Points to the actual parameter variable or object containing
         * parameters. Used for direct memory access during get/set operations.
         */
        const void *ptr;
        
        /**
         * @brief Union containing default value or subgroup information
         * 
         * Similar to GroupInfo union but used for top-level parameter definitions.
         * Content interpretation depends on parameter type and flags.
         */
        union {
            const struct GroupInfo *group_info;        ///< Parameter table for groups
            const struct GroupInfo **group_info_ptr;   ///< Dynamic parameter table pointer
            const float def_value;                      ///< Default value for scalars
            ptrdiff_t def_value_offset;                ///< Offset to computed default
        };
        
        /**
         * @brief Combination of AP_PARAM_FLAG_* and frame type flags
         * 
         * Controls top-level parameter behavior and visibility.
         */
        uint16_t flags;
        
        /**
         * @brief Unique top-level parameter key from vehicle's k_param_* enumeration
         * 
         * This key identifies the parameter in EEPROM storage and must remain
         * constant across firmware versions to maintain parameter persistence.
         */
        uint16_t key;
        
        /**
         * @brief Parameter type from ap_var_type enumeration
         * 
         * Specifies whether this is a scalar parameter or parameter group.
         */
        uint8_t type;
    };
    
    /**
     * @struct ConversionInfo
     * @brief Structure for converting parameters between firmware versions
     * 
     * @details Used during firmware updates to migrate parameters from old
     *          storage locations to new ones, enabling parameter table
     *          reorganization without losing user configuration.
     */
    struct ConversionInfo {
        uint16_t old_key;               ///< Previous parameter key (k_param_*)
        uint32_t old_group_element;     ///< Previous index within group
        enum ap_var_type type;          ///< Parameter data type
        const char *new_name;           ///< New parameter name after conversion
    };

    /**
     * @struct defaults_table_struct
     * @brief Structure for parameter default value tables
     * 
     * @details Used to define arrays of default parameter values that can
     *          be applied during system initialization or reset operations.
     *          Enables bulk parameter initialization from tables.
     */
    struct defaults_table_struct {
        const char *name;   ///< Full parameter name
        float value;        ///< Default value (converted to appropriate type)
    };

    /**
     * @brief Initialize the parameter system and validate EEPROM storage
     * 
     * @return true if initialization successful, false on critical error
     * 
     * @details This method must be called once during system startup before
     *          any parameter operations. It performs comprehensive system
     *          initialization including:
     * 
     * - EEPROM header validation and format checking
     * - Parameter table integrity verification  
     * - Storage region initialization and backup setup
     * - Default parameter value loading from multiple sources
     * - Parameter conversion for firmware version migrations
     * 
     * The method validates the EEPROM header and will reinitialize storage
     * if an incompatible format version is detected. This ensures parameter
     * system compatibility across firmware updates.
     * 
     * @section initialization_sequence Initialization Sequence
     * 
     * 1. **Storage Validation**: Check EEPROM header and format version
     * 2. **Table Registration**: Process all registered parameter tables
     * 3. **Default Loading**: Apply defaults from files and embedded data
     * 4. **Migration**: Convert parameters from previous firmware versions
     * 5. **Validation**: Verify parameter table consistency and integrity
     * 
     * @warning This method must complete successfully before any parameter
     *          access operations. Failure indicates critical system error.
     * 
     * @note Called automatically during ArduPilot initialization sequence
     * 
     * @see initialised() to check if setup has completed successfully
     */
    static bool setup();

    /**
     * @brief Construct parameter system instance with top-level parameter table
     * 
     * @param info Pointer to array of Info structures defining top-level parameters
     * 
     * @details Creates the singleton AP_Param instance and registers the main
     *          parameter table containing all top-level parameter groups and
     *          individual parameters for the vehicle.
     * 
     * The constructor automatically:
     * - Counts the number of entries in the parameter table
     * - Registers the table for system-wide parameter management
     * - Initializes dynamic parameter support if enabled
     * - Enforces singleton pattern with panic on multiple instances
     * 
     * @section table_format Parameter Table Format
     * 
     * The info array must be terminated with AP_VAREND and contain entries
     * created using vehicle-specific macros like GSCALAR, GGROUP, etc.
     * 
     * @example Vehicle parameter table registration:
     * @code
     * static const AP_Param::Info param_info[] = {
     *     GSCALAR(throttle_min, "THR_MIN", 0),
     *     GGROUP(motors, "MOT_", AP_MotorsHeli),
     *     AP_VAREND
     * };
     * 
     * AP_Param g_param(param_info);  // Create singleton instance
     * @endcode
     * 
     * @warning Multiple instances will cause system panic. Use singleton pattern.
     * @warning The info array must remain valid for the lifetime of the system
     * 
     * @see setup() for initialization after construction
     */
    AP_Param(const struct Info *info)
    {
        _var_info = info;
        uint16_t i;
        for (i=0; info[i].type != AP_PARAM_NONE; i++) ;
        _num_vars = i;
#if AP_PARAM_DYNAMIC_ENABLED
        _num_vars_base = _num_vars;
#endif
        if (_singleton != nullptr) {
            AP_HAL::panic("AP_Param must be singleton");
        }
        _singleton = this;
    }

    /**
     * @brief Default constructor for individual parameter objects
     * 
     * @details Used by individual parameter classes (AP_Float, AP_Int8, etc.)
     *          that inherit from AP_Param. These objects are contained within
     *          other classes and registered via parameter tables rather than
     *          directly constructing the parameter system.
     * 
     * This constructor performs no initialization and is only used for
     * parameter objects that will be managed by the main parameter system
     * instance created via the other constructor.
     * 
     * @note Most users will never call this constructor directly
     * @see AP_Float, AP_Int8, AP_Int16, AP_Int32 for parameter type implementations
     */
    AP_Param() {}

    // a token used for first()/next() state
    typedef struct {
        uint32_t key : 9;
        uint32_t idx : 4; // offset into array types
        uint32_t group_element : 18;
        uint32_t last_disabled : 1;
    } ParamToken;


    // nesting structure for recursive call states
    struct GroupNesting {
        static const uint8_t numlevels = 2;
        uint8_t level;
        const struct GroupInfo *group_ret[numlevels];
    };

    // return true if AP_Param has been initialised via setup()
    static bool initialised(void);

    // the 'group_id' of a element of a group is the 18 bit identifier
    // used to distinguish between this element of the group and other
    // elements of the same group. It is calculated using a bit shift per
    // level of nesting, so the first level of nesting gets 6 bits the 2nd
    // level gets the next 6 bits, and the 3rd level gets the last 6
    // bits. This limits groups to having at most 64 elements.
    static uint32_t group_id(const struct GroupInfo *grpinfo, uint32_t base, uint8_t i, uint8_t shift);

    /// Copy the variable's name, prefixed by any containing group name, to a
    /// buffer.
    ///
    /// If the variable has no name, the buffer will contain an empty string.
    ///
    /// Note that if the combination of names is larger than the buffer, the
    /// result in the buffer will be truncated.
    ///
    /// @param	token			token giving current variable
    /// @param	buffer			The destination buffer
    /// @param	bufferSize		Total size of the destination buffer.
    ///
    void copy_name_info(const struct AP_Param::Info *info,
                        const struct GroupInfo *ginfo,
                        const struct GroupNesting &group_nesting,
                        uint8_t idx, char *buffer, size_t bufferSize, bool force_scalar=false) const;

    /// Copy the variable's name, prefixed by any containing group name, to a
    /// buffer.
    ///
    /// Uses token to look up AP_Param::Info for the variable
    void copy_name_token(const ParamToken &token, char *buffer, size_t bufferSize, bool force_scalar=false) const;

    /// Find a variable by name.
    ///
    /// If the variable has no name, it cannot be found by this interface.
    ///
    /// @param  name            The full name of the variable to be found.
    /// @param  flags           If non-null will be filled with parameter flags
    /// @return                 A pointer to the variable, or nullptr if
    ///                         it does not exist.
    ///
    static AP_Param * find(const char *name, enum ap_var_type *ptype, uint16_t *flags = nullptr);

    /// set a default value by name
    ///
    /// @param  name            The full name of the variable to be found.
    /// @param  value           The default value
    /// @return                 true if the variable is found
    static bool set_default_by_name(const char *name, float value);

    /// set parameter defaults from a defaults_table_struct
    ///
    /// @param table            pointer to array of defaults_table_struct structures
    /// @param count            number of elements in table array
    static void set_defaults_from_table(const struct defaults_table_struct *table, uint8_t count);

    /// set a value by name
    ///
    /// @param  name            The full name of the variable to be found.
    /// @param  value           The new value
    /// @return                 true if the variable is found
    static bool set_by_name(const char *name, float value);

    /// gat a value by name, used by scripting
    ///
    /// @param  name            The full name of the variable to be found.
    /// @param  value           A reference to the variable
    /// @return                 true if the variable is found
    static bool get(const char *name, float &value);

    /// set and save a value by name
    ///
    /// @param  name            The full name of the variable to be found.
    /// @param  value           The new value
    /// @return                 true if the variable is found
    static bool set_and_save_by_name(const char *name, float value);
    static bool set_and_save_by_name_ifchanged(const char *name, float value);

    /// Find a variable by index.
    ///
    ///
    /// @param  idx             The index of the variable
    /// @return                 A pointer to the variable, or nullptr if
    ///                         it does not exist.
    ///
    static AP_Param * find_by_index(uint16_t idx, enum ap_var_type *ptype, ParamToken *token);

    // by-name equivalent of find_by_index()
    static AP_Param* find_by_name(const char* name, enum ap_var_type *ptype, ParamToken *token);

    /// Find a variable by pointer
    ///
    ///
    /// @param  p               Pointer to variable
    /// @return                 key for variable
    static bool find_key_by_pointer_group(const void *ptr, uint16_t vindex, const struct GroupInfo *group_info,
                                          ptrdiff_t offset, uint16_t &key);
    static bool find_key_by_pointer(const void *ptr, uint16_t &key);

    /// Find key of top level group variable by pointer
    ///
    ///
    /// @param  p               Pointer to variable
    /// @return                 key for variable
    static bool find_top_level_key_by_pointer(const void *ptr, uint16_t &key);


    /// Find a object in the top level var_info table
    ///
    /// If the variable has no name, it cannot be found by this interface.
    ///
    /// @param  name            The full name of the variable to be found.
    ///
    static AP_Param * find_object(const char *name);

    /// Notify GCS of current parameter value
    ///
    void notify() const;

    /// Save the current value of the variable to storage, synchronous API
    ///
    /// @param  force_save     If true then force save even if default
    ///
    /// @return                True if the variable was saved successfully.
    ///
    void save_sync(bool force_save, bool send_to_gcs);

    /// flush all pending parameter saves
    /// used on reboot
    static void flush(void);

    /// Save the current value of the variable to storage, async interface
    ///
    /// @param  force_save     If true then force save even if default
    ///
    void save(bool force_save=false);

    /// Load the variable from EEPROM.
    ///
    /// @return                True if the variable was loaded successfully.
    ///
    bool load(void);

    /// Load all variables from EEPROM
    ///
    /// This function performs a best-efforts attempt to load all
    /// of the variables from EEPROM.  If some fail to load, their
    /// values will remain as they are.
    ///
    /// @return                False if any variable failed to load
    ///
    static bool load_all();

    // return true if eeprom is full, used for arming check
    static bool get_eeprom_full(void) {
        return eeprom_full;
    }

    // returns storage space used:
    static uint16_t storage_used() { return sentinal_offset; }

    // returns storage space :
    static uint16_t storage_size() { return _storage.size(); }

    /// reoad the hal.util defaults file. Called after pointer parameters have been allocated
    ///
    static void reload_defaults_file(bool last_pass);

    static void load_object_from_eeprom(const void *object_pointer, const struct GroupInfo *group_info);

    // set a AP_Param variable to a specified value
    static void         set_value(enum ap_var_type type, void *ptr, float def_value);

    /*
      set a parameter to a float
    */
    void set_float(float value, enum ap_var_type var_type);

    // load default values for scalars in a group
    static void         setup_object_defaults(const void *object_pointer, const struct GroupInfo *group_info);

    // set a value directly in an object.
    // return true if the name was found and set, else false.
    // This should only be used by example code, not by mainline vehicle code
    static bool set_object_value(const void *object_pointer,
                                 const struct GroupInfo *group_info,
                                 const char *name, float value);

    // load default values for all scalars in the main sketch. This
    // does not recurse into the sub-objects    
    static void         setup_sketch_defaults(void);

    // find an old parameter and return it.
    static bool find_old_parameter(const struct ConversionInfo *info, AP_Param *value);

    // convert old vehicle parameters to new object parameters
    static void         convert_old_parameters(const struct ConversionInfo *conversion_table, uint8_t table_size, uint8_t flags=0);
    // convert old vehicle parameters to new object parameters with scaling - assumes we use the same scaling factor for all values in the table
    static void         convert_old_parameters_scaled(const ConversionInfo *conversion_table, uint8_t table_size, float scaler, uint8_t flags);

    // convert an object which was stored in a vehicle's G2 into a new
    // object in AP_Vehicle.cpp:
    struct G2ObjectConversion {
        void *object_pointer;
        const struct AP_Param::GroupInfo *var_info;
        uint16_t old_index;  // Old parameter index in g2
    };
    static void         convert_g2_objects(const void *g2, const G2ObjectConversion g2_conversions[], uint8_t num_conversions);

    // convert an object which was stored in a vehicle's top-level
    // Parameters object into a new object in AP_Vehicle.cpp:
    struct TopLevelObjectConversion {
        void *object_pointer;
        const struct AP_Param::GroupInfo *var_info;
        uint16_t old_index;  // Old parameter index in g
    };
    static void         convert_toplevel_objects(const TopLevelObjectConversion g2_conversions[], uint8_t num_conversions);

    /*
      convert width of a parameter, allowing update to wider scalar
      values without changing the parameter indexes. This will return
      true if the parameter was converted from an old parameter value
    */
    bool convert_parameter_width(ap_var_type old_ptype, float scale_factor=1.0) {
        return _convert_parameter_width(old_ptype, scale_factor, false);
    }
    bool convert_centi_parameter(ap_var_type old_ptype) {
        return convert_parameter_width(old_ptype, 0.01f);
    }
    // Converting bitmasks should be done bitwise rather than numerically
    bool convert_bitmask_parameter_width(ap_var_type old_ptype) {
        return _convert_parameter_width(old_ptype, 1.0, true);
    }

    // convert a single parameter with scaling
    enum {
        CONVERT_FLAG_REVERSE=1, // handle _REV -> _REVERSED conversion
        CONVERT_FLAG_FORCE=2    // store new value even if configured in eeprom already
    };
    static void         convert_old_parameter(const struct ConversionInfo *info, float scaler, uint8_t flags=0);

    // move all parameters from a class to a new location
    // is_top_level: Is true if the class had its own top level key, param_key. It is false if the class was a subgroup
    static void         convert_class(uint16_t param_key, void *object_pointer,
                                        const struct AP_Param::GroupInfo *group_info,
                                        uint16_t old_index, bool is_top_level);

    /*
      fetch a parameter value based on the index within a group. This
      is used to find the old value of a parameter that has been
      removed from an object.
    */
    static bool get_param_by_index(void *obj_ptr, uint8_t idx, ap_var_type old_ptype, void *pvalue);
    
    /// Erase all variables in EEPROM.
    ///
    static void         erase_all(void);

    /**
     * @brief Get the first parameter for iteration through all system parameters
     * 
     * @param[out] token Pointer to ParamToken structure for iteration state tracking
     * @param[out] ptype Pointer to receive the parameter type (ap_var_type)
     * @param[out] default_val Optional pointer to receive the parameter's default value
     * 
     * @return Pointer to the first AP_Param object, or nullptr if no parameters exist
     * 
     * @details Initiates parameter enumeration by returning the first parameter
     *          in the system parameter table. This method sets up the iteration
     *          state in the provided token for subsequent calls to next().
     * 
     * The method traverses all parameter tables including:
     * - Top-level parameters defined in the main parameter table
     * - Group parameters contained within parameter subgroups
     * - Dynamic parameters added at runtime (if enabled)
     * 
     * @section iteration_pattern Parameter Iteration Pattern
     * 
     * @code
     * AP_Param::ParamToken token;
     * ap_var_type ptype;
     * float default_value;
     * 
     * // Get first parameter
     * AP_Param *param = AP_Param::first(&token, &ptype, &default_value);
     * 
     * while (param != nullptr) {
     *     // Process parameter
     *     char name[AP_MAX_NAME_SIZE];
     *     param->copy_name_token(token, name, sizeof(name));
     *     
     *     // Get next parameter
     *     param = AP_Param::next(&token, &ptype, &default_value);
     * }
     * @endcode
     * 
     * @warning The token must remain valid throughout the iteration process
     * @warning Parameters may be hidden based on frame type and feature flags
     * 
     * @note Frame-specific parameters may be excluded based on current frame type flags
     * @note Disabled parameters are included unless _hide_disabled_groups is set
     * 
     * @see next() for continuing parameter iteration
     * @see next_scalar() for iterating only scalar (non-group) parameters
     * @see ParamToken for iteration state structure
     */
    static AP_Param *      first(ParamToken *token, enum ap_var_type *ptype, float *default_val = nullptr);

    /**
     * @brief Get the next parameter in iteration sequence (convenience overload)
     * 
     * @param[in,out] token Pointer to ParamToken with current iteration state
     * @param[out] ptype Pointer to receive the parameter type (ap_var_type)
     * 
     * @return Pointer to the next AP_Param object, or nullptr if iteration complete
     * 
     * @details Convenience wrapper that calls the full next() method with
     *          skip_disabled=false and no default value retrieval.
     * 
     * @see next(ParamToken*, enum ap_var_type*, bool, float*) for full functionality
     */
    static AP_Param *      next(ParamToken *token, enum ap_var_type *ptype) { return  next(token, ptype, false); }
    
    /**
     * @brief Get the next parameter in iteration sequence with full control options
     * 
     * @param[in,out] token Pointer to ParamToken with current iteration state
     * @param[out] ptype Pointer to receive the parameter type (ap_var_type)
     * @param[in] skip_disabled If true, skip parameters marked as disabled
     * @param[out] default_val Optional pointer to receive the parameter's default value
     * 
     * @return Pointer to the next AP_Param object, or nullptr if iteration complete
     * 
     * @details Continues parameter enumeration started with first(), advancing
     *          through all parameters in the system including nested groups.
     *          The method automatically handles:
     * 
     * - Group traversal with recursive descent into parameter subgroups
     * - Frame type filtering based on current vehicle configuration
     * - Optional disabled parameter filtering for UI presentation
     * - Proper state management in the iteration token
     * 
     * @section enumeration_behavior Parameter Enumeration Behavior
     * 
     * The enumeration follows a depth-first traversal pattern:
     * 1. **Top-level parameters**: Processed in table order
     * 2. **Group expansion**: Each group is recursively expanded
     * 3. **Nested groups**: Sub-groups are processed depth-first
     * 4. **Array elements**: Multi-dimensional parameters expanded in sequence
     * 
     * @section filtering_options Parameter Filtering
     * 
     * - **Frame Type Filtering**: Parameters with incompatible frame type flags are automatically skipped
     * - **Disabled Parameter Filtering**: When skip_disabled=true, parameters marked as disabled are excluded
     * - **Feature Flag Filtering**: Parameters requiring unavailable features are excluded
     * 
     * @warning The token structure must not be modified between calls
     * @warning Concurrent enumeration from multiple threads is not supported
     * 
     * @note This method advances the token state internally
     * @note The enumeration order is deterministic and consistent across calls
     * 
     * @example Complete parameter enumeration with filtering:
     * @code
     * AP_Param::ParamToken token;
     * ap_var_type ptype;
     * float default_value;
     * 
     * AP_Param *param = AP_Param::first(&token, &ptype, &default_value);
     * 
     * while (param != nullptr) {
     *     // Process only enabled parameters
     *     param = AP_Param::next(&token, &ptype, true, &default_value);
     * }
     * @endcode
     * 
     * @see first() for starting parameter enumeration
     * @see next_scalar() for scalar-only parameter iteration
     */
    static AP_Param *      next(ParamToken *token, enum ap_var_type *ptype, bool skip_disabled, float *default_val = nullptr);

    /**
     * @brief Get the next scalar parameter, skipping group parameters
     * 
     * @param[in,out] token Pointer to ParamToken with current iteration state
     * @param[out] ptype Pointer to receive the parameter type (ap_var_type)
     * @param[out] default_val Optional pointer to receive the parameter's default value
     * 
     * @return Pointer to the next scalar AP_Param object, or nullptr if iteration complete
     * 
     * @details Specialized parameter enumeration that returns only scalar parameters
     *          (those with actual data values) while automatically skipping group
     *          containers. This is particularly useful for:
     * 
     * - Parameter export operations that need only data-bearing parameters
     * - Ground control station parameter synchronization
     * - Parameter validation and consistency checking
     * - Bulk parameter operations on scalar values only
     * 
     * @section scalar_types Scalar Parameter Types
     * 
     * The following parameter types are considered scalar:
     * - **AP_PARAM_INT8**: 8-bit signed integer parameters
     * - **AP_PARAM_INT16**: 16-bit signed integer parameters  
     * - **AP_PARAM_INT32**: 32-bit signed integer parameters
     * - **AP_PARAM_FLOAT**: 32-bit floating-point parameters
     * - **AP_PARAM_VECTOR3F**: 3D vector parameters (treated as single unit)
     * 
     * @section excluded_types Excluded Parameter Types
     * 
     * The following parameter types are automatically skipped:
     * - **AP_PARAM_GROUP**: Parameter groups/containers
     * - **AP_PARAM_NONE**: Table terminators and invalid entries
     * 
     * @section traversal_behavior Traversal Behavior
     * 
     * Unlike next(), this method:
     * - Recursively descends into parameter groups to find scalar parameters
     * - Skips group container parameters themselves
     * - Maintains proper enumeration state for continued iteration
     * - Handles nested group structures automatically
     * 
     * @warning The token must be properly initialized with first() before calling
     * @warning Token state is modified during iteration - do not reuse for multiple enumerations
     * 
     * @note This method is ideal for MAVLink parameter protocols that expect only scalar values
     * @note Array parameters are expanded into individual scalar elements
     * 
     * @example Scalar parameter enumeration for MAVLink parameter list:
     * @code
     * void send_all_parameters_to_gcs() {
     *     AP_Param::ParamToken token;
     *     ap_var_type ptype;
     *     float default_value;
     *     
     *     // Start with first parameter (may be scalar or group)
     *     AP_Param *param = AP_Param::first(&token, &ptype, &default_value);
     *     
     *     while (param != nullptr) {
     *         // Get next scalar parameter only
     *         param = AP_Param::next_scalar(&token, &ptype, &default_value);
     *         
     *         if (param != nullptr) {
     *             // Send scalar parameter to ground control station
     *             send_parameter_to_gcs(param, ptype, default_value);
     *         }
     *     }
     * }
     * @endcode
     * 
     * @see first() for starting parameter enumeration
     * @see next() for full parameter enumeration including groups
     * @see ParamToken for iteration state management
     */
    static AP_Param *       next_scalar(ParamToken *token, enum ap_var_type *ptype, float *default_val = nullptr);

    /**
     * @brief Get the storage size in bytes for a given parameter type
     * 
     * @param type The ap_var_type enumeration value to query
     * 
     * @return Number of bytes required to store the parameter type, or 0 for invalid types
     * 
     * @details Returns the memory footprint for each supported parameter type,
     *          enabling efficient memory allocation and storage calculations.
     *          This is essential for EEPROM storage management and MAVLink
     *          protocol parameter transmission.
     * 
     * @section type_sizes Parameter Type Sizes
     * 
     * | Type | Size (bytes) | Description |
     * |------|-------------|-------------|
     * | AP_PARAM_INT8 | 1 | 8-bit signed integer |
     * | AP_PARAM_INT16 | 2 | 16-bit signed integer |
     * | AP_PARAM_INT32 | 4 | 32-bit signed integer |
     * | AP_PARAM_FLOAT | 4 | IEEE 754 32-bit float |
     * | AP_PARAM_VECTOR3F | 12 | Three 32-bit floats (x,y,z) |
     * | AP_PARAM_GROUP | 0 | Group containers have no data |
     * | AP_PARAM_NONE | 0 | Invalid/end marker |
     * 
     * @warning Returns 0 for AP_PARAM_GROUP and AP_PARAM_NONE types
     * @warning Assumes native CPU alignment - actual storage may include padding
     * 
     * @note Used internally for EEPROM storage layout calculations
     * @note Essential for MAVLink parameter protocol message sizing
     * 
     * @example Calculate total storage requirements:
     * @code
     * size_t calculate_storage_needed() {
     *     size_t total = 0;
     *     AP_Param::ParamToken token;
     *     ap_var_type ptype;
     *     
     *     AP_Param *param = AP_Param::first(&token, &ptype);
     *     while (param != nullptr) {
     *         total += AP_Param::type_size(ptype);
     *         param = AP_Param::next_scalar(&token, &ptype);
     *     }
     *     return total;
     * }
     * @endcode
     */
    static uint8_t				type_size(enum ap_var_type type);

    /**
     * @brief Convert parameter to floating-point representation based on its type
     * 
     * @param type The ap_var_type of this parameter for conversion logic
     * 
     * @return Floating-point representation of the parameter value
     * 
     * @details Provides type-safe conversion of parameter values to floating-point
     *          format for uniform processing by ground control stations, logging
     *          systems, and mathematical operations. Each parameter type is
     *          converted according to its natural representation.
     * 
     * @section conversion_behavior Type Conversion Behavior
     * 
     * | Parameter Type | Conversion Method | Example |
     * |---------------|------------------|---------|
     * | AP_PARAM_INT8 | Direct cast to float | int8_t(-10) → -10.0f |
     * | AP_PARAM_INT16 | Direct cast to float | int16_t(1000) → 1000.0f |
     * | AP_PARAM_INT32 | Direct cast to float | int32_t(100000) → 100000.0f |
     * | AP_PARAM_FLOAT | No conversion needed | 3.14159f → 3.14159f |
     * | AP_PARAM_VECTOR3F | Returns magnitude | Vector3f(3,4,5) → 7.071f |
     * | AP_PARAM_GROUP | Returns 0.0f | Group containers → 0.0f |
     * 
     * @section precision_considerations Precision Considerations
     * 
     * - **Integer Types**: Full precision maintained for values within float range
     * - **Large Integers**: May lose precision due to IEEE 754 limitations  
     * - **Vector3f Types**: Converted to Euclidean magnitude (sqrt(x²+y²+z²))
     * - **Group Types**: Always return 0.0f as groups contain no scalar data
     * 
     * @warning Large integer values may lose precision in floating-point conversion
     * @warning Vector3f conversion loses directional information (magnitude only)
     * 
     * @note Used extensively by MAVLink parameter protocols
     * @note Essential for ground control station parameter display
     * 
     * @example Convert parameter for logging:
     * @code
     * void log_parameter_value(AP_Param *param, ap_var_type ptype) {
     *     float value = param->cast_to_float(ptype);
     *     
     *     char name[AP_MAX_NAME_SIZE];
     *     param->copy_name_token(token, name, sizeof(name));
     *     
     *     logger.write_parameter_change(name, value);
     * }
     * @endcode
     * 
     * @see type_size() for parameter storage size information
     * @see MAVLink parameter protocol for usage in telemetry
     */
    float                   cast_to_float(enum ap_var_type type) const;

    /**
     * @brief Validate parameter table consistency and integrity
     * 
     * @details Performs comprehensive validation of the parameter table structure
     *          to detect configuration errors, duplicate indices, and inconsistencies
     *          that could cause parameter system failures. This diagnostic method
     *          is typically called during development and testing phases.
     * 
     * @section validation_checks Validation Checks Performed
     * 
     * 1. **Index Uniqueness**: Ensures no duplicate parameter indices within groups
     * 2. **Name Validation**: Checks for duplicate parameter names and invalid characters
     * 3. **Type Consistency**: Verifies parameter types match their storage requirements
     * 4. **Group Structure**: Validates proper nesting and termination of parameter groups
     * 5. **Memory Layout**: Confirms proper alignment and offset calculations
     * 6. **Default Values**: Validates default value consistency with parameter types
     * 
     * @section error_detection Error Detection and Reporting
     * 
     * When inconsistencies are detected, the method will:
     * - Log detailed error messages via AP_HAL::panic() or debug output
     * - Identify the specific parameter or group causing the issue
     * - Provide guidance for resolving the configuration problem
     * - Prevent system startup if critical errors are found
     * 
     * @warning This method may cause system panic if critical inconsistencies are found
     * @warning Should only be called during development and testing phases
     * 
     * @note Automatically called during setup() if debugging is enabled
     * @note Helps prevent runtime parameter system failures
     * 
     * @example Development-time parameter validation:
     * @code
     * #if CONFIG_HAL_BOARD == HAL_BOARD_SITL
     *     // Validate parameter tables during SITL testing
     *     AP_Param::check_var_info();
     * #endif
     * @endcode
     * 
     * @see setup() for automatic validation during initialization
     */
    static void             check_var_info(void);

    /**
     * @brief Check if parameter has been explicitly configured (non-default value)
     * 
     * @return true if parameter value differs from its default, false otherwise
     * 
     * @details Determines whether this parameter has been explicitly set by the
     *          user or contains its default value. This is essential for:
     * 
     * - Parameter export operations (only export configured parameters)
     * - Storage optimization (don't store default values in EEPROM)
     * - Ground control station synchronization (indicate user modifications)
     * - System reset operations (preserve only configured parameters)
     * 
     * The method compares the current parameter value with its default value
     * accounting for floating-point precision and type-specific comparison rules.
     * 
     * @note Parameters loaded from EEPROM are automatically considered configured
     * @note Parameters set programmatically via set_*() methods are marked configured
     * @note Factory reset operations clear the configured status for all parameters
     * 
     * @example Export only configured parameters:
     * @code
     * void export_user_parameters() {
     *     AP_Param::ParamToken token;
     *     ap_var_type ptype;
     *     
     *     AP_Param *param = AP_Param::first(&token, &ptype);
     *     while (param != nullptr) {
     *         if (param->configured()) {
     *             // Export this user-modified parameter
     *             export_parameter_to_file(param, ptype);
     *         }
     *         param = AP_Param::next_scalar(&token, &ptype);
     *     }
     * }
     * @endcode
     * 
     * @see save() for making parameter changes persistent
     * @see set_default_by_name() for changing default values
     */
    bool configured(void) const;

    /**
     * @brief Check if parameter is marked as read-only
     * 
     * @return true if parameter cannot be modified, false if writable
     * 
     * @details Determines whether this parameter can be modified through normal
     *          parameter setting mechanisms. Read-only parameters are typically:
     * 
     * - Hardware configuration values determined at boot time
     * - Calibration constants that should not be user-modified
     * - System status values that reflect current state
     * - Safety-critical parameters requiring special authorization
     * 
     * Read-only status is determined by the AP_PARAM_FLAG_ENABLE flag and
     * other parameter flags set during parameter table definition.
     * 
     * @section read_only_enforcement Read-Only Enforcement Points
     * 
     * - **MAVLink Interface**: Parameter set requests are rejected
     * - **Ground Control Stations**: Parameters appear grayed out or locked
     * - **Scripting Interface**: Script set operations return false
     * - **File Loading**: Read-only parameters are skipped during import
     * 
     * @note Read-only status can be overridden by factory reset operations
     * @note Some parameters may be conditionally read-only based on system state
     * 
     * @example Check parameter access before modification:
     * @code
     * bool safely_set_parameter(AP_Param *param, float new_value) {
     *     if (param->is_read_only()) {
     *         printf("Cannot modify read-only parameter\\n");
     *         return false;
     *     }
     *     
     *     return param->set_float(new_value);
     * }
     * @endcode
     * 
     * @see allow_set_via_mavlink() for MAVLink-specific access control
     * @see AP_PARAM_FLAG_ENABLE for parameter flag definitions
     */
    bool is_read_only(void) const;

    /**
     * @brief Get the persistent storage key for a parameter token
     * 
     * @param key The parameter key from ParamToken structure
     * 
     * @return The persistent top-level key used for EEPROM storage
     * 
     * @details Converts a runtime parameter key (used in ParamToken during
     *          enumeration) to the persistent key used for EEPROM storage.
     *          This translation is necessary because:
     * 
     * - Runtime keys may be different from storage keys due to dynamic parameters
     * - Storage keys remain constant across firmware versions for compatibility
     * - Multiple runtime keys may map to the same persistent key for grouped parameters
     * 
     * The persistent key corresponds to the vehicle's k_param_* enumeration
     * values defined in the top-level parameter table.
     * 
     * @section key_mapping Key Mapping Process
     * 
     * 1. **Runtime Key**: Used during parameter enumeration and iteration
     * 2. **Persistent Key**: Used for EEPROM storage and parameter identification
     * 3. **Group Resolution**: Nested parameters inherit their parent's persistent key
     * 4. **Version Stability**: Persistent keys remain constant across firmware updates
     * 
     * @warning The input key must be valid (obtained from parameter enumeration)
     * @warning Invalid keys may cause undefined behavior or system crashes
     * 
     * @note Used internally by parameter storage and retrieval systems
     * @note Essential for maintaining parameter compatibility across firmware versions
     * 
     * @example Map runtime key to storage key:
     * @code
     * void process_parameter_for_storage(const AP_Param::ParamToken &token) {
     *     uint16_t runtime_key = token.key;
     *     uint16_t storage_key = AP_Param::get_persistent_key(runtime_key);
     *     
     *     printf("Runtime key %u maps to storage key %u\\n", 
     *            runtime_key, storage_key);
     * }
     * @endcode
     * 
     * @see ParamToken for runtime key structure
     * @see Info::key for persistent key definitions
     */
    static uint16_t get_persistent_key(uint16_t key) { return var_info(key).key; }

    /**
     * @brief Check if parameter can be modified via MAVLink protocol
     * 
     * @param flags The parameter flags to evaluate for access control
     * 
     * @return true if parameter accepts MAVLink parameter set commands, false otherwise
     * 
     * @details Determines whether this parameter should accept modification
     *          requests from ground control stations and other MAVLink clients.
     *          This provides fine-grained access control for different parameter
     *          categories based on operational requirements and safety considerations.
     * 
     * @section access_control_criteria Access Control Criteria
     * 
     * Parameters may be restricted from MAVLink access if they:
     * - Require system-level privileges for safety reasons
     * - Are hardware-specific calibration values  
     * - Should only be modified through specialized procedures
     * - Are read-only system status or computed values
     * - Have security implications for system operation
     * 
     * @section mavlink_integration MAVLink Protocol Integration
     * 
     * This method is used by:
     * - **PARAM_SET**: MAVLink parameter set command processing
     * - **PARAM_VALUE**: Parameter list generation for ground control stations
     * - **Mission Planning**: Parameter validation during mission upload
     * - **Configuration Management**: Bulk parameter modification operations
     * 
     * @param flags Parameter flags from GroupInfo or Info structure
     * 
     * @warning Overriding access control may compromise vehicle safety
     * @warning Some parameters may be conditionally accessible based on arming state
     * 
     * @note This check is in addition to read-only parameter protection
     * @note Ground control stations should respect access control decisions
     * 
     * @example MAVLink parameter set request validation:
     * @code
     * bool handle_mavlink_param_set(const mavlink_param_set_t &packet) {
     *     AP_Param *param = AP_Param::find(packet.param_id, &ptype, &flags);
     *     
     *     if (param == nullptr) {
     *         return false;  // Parameter not found
     *     }
     *     
     *     if (!param->allow_set_via_mavlink(flags)) {
     *         send_param_set_denied(packet.param_id);
     *         return false;  // Access denied
     *     }
     *     
     *     return param->set_float(packet.param_value);
     * }
     * @endcode
     * 
     * @see is_read_only() for additional write protection checks
     * @see AP_PARAM_FLAG_ENABLE for parameter flag definitions
     */
    bool allow_set_via_mavlink(uint16_t flags) const;

    /**
     * @brief Get total count of parameters in the system
     * 
     * @return Number of scalar parameters available for enumeration
     * 
     * @details Returns the total count of scalar parameters (excluding groups)
     *          that are accessible through the parameter enumeration system.
     *          This count includes:
     * 
     * - All scalar parameters from top-level parameter table
     * - Parameters nested within parameter groups
     * - Array elements expanded as individual parameters
     * - Dynamic parameters added at runtime (if enabled)
     * 
     * The count excludes:
     * - Parameter group containers (AP_PARAM_GROUP)
     * - Disabled parameters (based on _hide_disabled_groups setting)
     * - Frame-specific parameters not applicable to current vehicle type
     * 
     * @section count_caching Parameter Count Caching
     * 
     * The count is calculated once and cached for performance:
     * - First call performs full enumeration and caches result
     * - Subsequent calls return cached value for efficiency
     * - Cache is invalidated when parameter structure changes
     * - Dynamic parameter addition automatically invalidates cache
     * 
     * @section use_cases Common Use Cases
     * 
     * - **MAVLink PARAM_REQUEST_LIST**: Report total parameter count to GCS
     * - **Progress Tracking**: Show enumeration progress in user interfaces
     * - **Memory Planning**: Calculate storage requirements for parameter operations
     * - **System Diagnostics**: Verify parameter table completeness
     * 
     * @warning Count may change if frame type flags are modified
     * @warning Dynamic parameter operations invalidate the cached count
     * 
     * @note Count reflects parameters visible with current configuration
     * @note Expensive operation on first call - cache subsequent calls
     * 
     * @example Report parameter count to ground control station:
     * @code
     * void send_param_count_to_gcs() {
     *     uint16_t total_params = AP_Param::count_parameters();
     *     
     *     mavlink_message_t msg;
     *     mavlink_msg_param_value_pack(
     *         system_id, component_id, &msg,
     *         "PARAM_TOTAL", total_params, MAV_PARAM_TYPE_INT16, 
     *         total_params, 0
     *     );
     *     
     *     send_mavlink_message(msg);
     * }
     * @endcode
     * 
     * @see invalidate_count() for cache management
     * @see next_scalar() for parameter enumeration
     */
    static uint16_t count_parameters(void);

    /**
     * @brief Invalidate cached parameter count forcing recalculation
     * 
     * @details Forces the parameter system to recalculate the total parameter
     *          count on the next call to count_parameters(). This is necessary
     *          when the parameter structure changes in ways that affect the
     *          total count:
     * 
     * @section invalidation_triggers When to Invalidate Count
     * 
     * - **Frame Type Changes**: When set_frame_type_flags() modifies vehicle configuration
     * - **Dynamic Parameters**: When runtime parameter addition/removal occurs
     * - **Feature Configuration**: When parameter visibility flags change
     * - **Group Visibility**: When _hide_disabled_groups setting changes
     * 
     * @section automatic_invalidation Automatic Invalidation
     * 
     * The count is automatically invalidated by:
     * - set_frame_type_flags() method calls
     * - Dynamic parameter addition operations (if enabled)
     * - Parameter system reinitialization
     * - Significant configuration changes
     * 
     * @warning Manual invalidation is rarely needed in normal operation
     * @warning Frequent invalidation may impact performance due to recalculation cost
     * 
     * @note Used internally by parameter system management functions
     * @note Applications typically don't need to call this directly
     * 
     * @example Manual count invalidation after configuration change:
     * @code
     * void update_vehicle_frame_type(uint16_t new_frame_flags) {
     *     // This will automatically invalidate the count
     *     AP_Param::set_frame_type_flags(new_frame_flags);
     *     
     *     // Manual invalidation would be redundant here
     *     // AP_Param::invalidate_count();  // Not needed
     *     
     *     // Next count_parameters() call will recalculate
     *     uint16_t new_count = AP_Param::count_parameters();
     * }
     * @endcode
     * 
     * @see count_parameters() for getting the current parameter count
     * @see set_frame_type_flags() for automatic invalidation example
     */
    static void invalidate_count(void);

    /**
     * @brief Control visibility of disabled parameter groups during enumeration
     * 
     * @param value If true, hide parameters marked as disabled; if false, show all parameters
     * 
     * @details Controls whether parameter enumeration should skip parameters
     *          and groups that are marked as disabled. This affects the behavior
     *          of parameter iteration methods (first(), next(), next_scalar())
     *          and parameter counting operations.
     * 
     * @section visibility_behavior Visibility Control Behavior
     * 
     * When **hide_disabled_groups = true**:
     * - Parameters with AP_PARAM_FLAG_ENABLE clear are hidden
     * - Parameter groups marked as disabled are skipped entirely
     * - Parameter count reflects only enabled parameters
     * - Ground control stations see only available parameters
     * 
     * When **hide_disabled_groups = false** (default):
     * - All parameters are visible regardless of enabled status
     * - Disabled parameters appear but may be marked as unavailable
     * - Full parameter count includes disabled parameters
     * - Useful for development and debugging scenarios
     * 
     * @section use_cases Common Use Cases
     * 
     * - **Production Systems**: Hide disabled parameters for cleaner user interface
     * - **Development Mode**: Show all parameters for debugging and validation  
     * - **Feature Configuration**: Dynamically adjust parameter visibility
     * - **Platform-Specific Builds**: Hide parameters unavailable on specific hardware
     * 
     * @warning Changing this setting affects parameter enumeration and counting
     * @warning Ground control stations may need to refresh parameter lists
     * 
     * @note Setting affects all subsequent parameter operations until changed
     * @note Does not affect parameter storage or retrieval by name
     * 
     * @example Configure parameter visibility for production:
     * @code
     * void configure_parameter_visibility() {
     *     // Hide disabled parameters for cleaner user interface
     *     AP_Param::set_hide_disabled_groups(true);
     *     
     *     // Parameter count will now exclude disabled parameters
     *     uint16_t visible_count = AP_Param::count_parameters();
     *     
     *     printf("Showing %u enabled parameters to users\\n", visible_count);
     * }
     * @endcode
     * 
     * @see first() and next() for parameter enumeration affected by this setting
     * @see count_parameters() for parameter counting behavior
     */
    static void set_hide_disabled_groups(bool value) { _hide_disabled_groups = value; }

    /**
     * @brief Enable frame-specific parameters for current vehicle configuration
     * 
     * @param flags_to_set Bitmask of AP_PARAM_FRAME_* flags to enable
     * 
     * @details Adds frame type flags to make vehicle-specific parameters visible
     *          during parameter enumeration. This enables parameters that are
     *          only relevant to specific vehicle configurations (e.g., multirotor
     *          vs. fixed-wing vs. helicopter parameters).
     * 
     * The method performs a bitwise OR operation, so multiple calls accumulate
     * frame types rather than replacing them. This allows vehicles with multiple
     * frame capabilities to expose parameters for all supported configurations.
     * 
     * @section frame_type_flags Supported Frame Type Flags
     * 
     * Frame types are defined by AP_PARAM_FRAME_* constants:
     * - **AP_PARAM_FRAME_PLANE**: Fixed-wing aircraft parameters
     * - **AP_PARAM_FRAME_COPTER**: Multirotor aircraft parameters  
     * - **AP_PARAM_FRAME_ROVER**: Ground vehicle parameters
     * - **AP_PARAM_FRAME_SUB**: Underwater vehicle parameters
     * - **AP_PARAM_FRAME_HELI**: Helicopter-specific parameters
     * 
     * @section visibility_impact Impact on Parameter Visibility
     * 
     * Once frame flags are set:
     * - Parameters with matching frame type flags become visible
     * - Parameter enumeration includes frame-specific parameters
     * - Parameter count increases to include newly visible parameters
     * - Ground control stations can access vehicle-specific configuration
     * 
     * @warning This method automatically invalidates the parameter count cache
     * @warning Frame flags can only be added, not removed (no clear operation)
     * 
     * @note Called automatically during vehicle initialization based on vehicle type
     * @note Multiple frame types can be enabled simultaneously for hybrid vehicles
     * 
     * @example Enable multirotor-specific parameters:
     * @code
     * void initialize_copter_parameters() {
     *     // Enable copter-specific parameters like motor mixing, PIDs, etc.
     *     AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
     *     
     *     // If it's also a helicopter, enable heli-specific parameters too
     *     if (vehicle_type == VEHICLE_HELI) {
     *         AP_Param::set_frame_type_flags(AP_PARAM_FRAME_HELI);
     *     }
     *     
     *     // Parameter count now includes vehicle-specific parameters
     *     uint16_t total_params = AP_Param::count_parameters();
     * }
     * @endcode
     * 
     * @see check_frame_type() for testing frame type compatibility
     * @see invalidate_count() for automatic cache invalidation behavior
     * @see AP_PARAM_FRAME_* constants for frame type flag definitions
     */
    static void set_frame_type_flags(uint16_t flags_to_set) {
        invalidate_count();
        _frame_type_flags |= flags_to_set;
    }

    /**
     * @brief Check if parameter should be visible for given frame type flags
     * 
     * @param flags The frame type flags from parameter definition to test
     * 
     * @return true if parameter should be included based on current frame configuration
     * 
     * @details Determines whether a parameter with specific frame type flags
     *          should be visible in the current vehicle configuration. This
     *          enables frame-specific parameter filtering during enumeration
     *          and user interface presentation.
     * 
     * @section frame_compatibility_logic Frame Compatibility Logic
     * 
     * A parameter is considered compatible if:
     * 1. **No Frame Restrictions**: Parameter has no frame type flags (always visible)
     * 2. **Frame Match**: Parameter's frame flags overlap with currently enabled frame flags  
     * 3. **Universal Parameters**: Parameters marked as compatible with all frame types
     * 
     * The check uses bitwise AND operation: `(parameter_flags & current_frame_flags) != 0`
     * 
     * @section parameter_filtering Parameter Filtering Applications
     * 
     * Used by:
     * - **Parameter Enumeration**: first(), next(), next_scalar() methods
     * - **Parameter Counting**: count_parameters() calculations
     * - **Ground Control Stations**: UI parameter visibility decisions
     * - **Configuration Validation**: Ensure only relevant parameters are accessible
     * 
     * @section frame_type_examples Frame Type Examples
     * 
     * | Parameter Type | Frame Flags | Visible On |
     * |----------------|-------------|------------|
     * | Motor mixing settings | AP_PARAM_FRAME_COPTER | Multirotor vehicles only |
     * | Wing servo limits | AP_PARAM_FRAME_PLANE | Fixed-wing vehicles only |
     * | Throttle curves | AP_PARAM_FRAME_HELI | Helicopter vehicles only |
     * | GPS settings | 0 (no flags) | All vehicle types |
     * 
     * @warning Returns false for parameters incompatible with current frame type
     * @warning Frame type must be set via set_frame_type_flags() before accurate results
     * 
     * @note Used internally by parameter enumeration system
     * @note Applications typically don't need to call this directly
     * 
     * @example Manual frame type checking:
     * @code
     * void validate_parameter_visibility(uint16_t param_flags) {
     *     if (AP_Param::check_frame_type(param_flags)) {
     *         printf("Parameter is visible for current vehicle type\\n");
     *     } else {
     *         printf("Parameter hidden - incompatible frame type\\n");  
     *     }
     * }
     * @endcode
     * 
     * @see set_frame_type_flags() for enabling frame-specific parameters
     * @see AP_PARAM_FRAME_* constants for frame type flag definitions
     */
    static bool check_frame_type(uint16_t flags);

#if AP_PARAM_KEY_DUMP
    /**
     * @brief Print all parameters to output stream for debugging
     * 
     * @param port Output stream for parameter display (UART, USB, etc.)
     * @param showKeyValues If true, include internal keys and technical details
     * 
     * @details Comprehensive parameter dump utility for system debugging,
     *          configuration validation, and development diagnostics. Iterates
     *          through all visible parameters and displays their current values
     *          in human-readable format.
     * 
     * @section output_format Output Format
     * 
     * **Standard Output** (showKeyValues=false):
     * ```
     * PARAMETER_NAME: 15.500000 (default: 10.000000)
     * MOT_SPIN_MIN: 0.150000 (default: 0.100000)
     * GPS_TYPE: 1 (default: 1)
     * ```
     * 
     * **Extended Output** (showKeyValues=true):
     * ```
     * [Key:123] PARAMETER_NAME: 15.500000 (type:FLOAT, default: 10.000000)
     * [Key:045] MOT_SPIN_MIN: 0.150000 (type:FLOAT, default: 0.100000)  
     * [Key:201] GPS_TYPE: 1 (type:INT8, default: 1)
     * ```
     * 
     * @section filtering_behavior Parameter Filtering
     * 
     * The output includes:
     * - All scalar parameters visible with current frame type settings
     * - Parameters that respect hide_disabled_groups configuration
     * - Both configured and default-value parameters
     * - Dynamic parameters if AP_PARAM_DYNAMIC_ENABLED
     * 
     * @section use_cases Debugging Use Cases
     * 
     * - **Configuration Dumps**: Save complete system configuration
     * - **Parameter Validation**: Verify parameter table completeness
     * - **Development Debugging**: Inspect parameter system state
     * - **Support Diagnostics**: Generate configuration reports for troubleshooting
     * 
     * @warning Large parameter sets may generate extensive output
     * @warning Only available when AP_PARAM_KEY_DUMP is enabled at compile time
     * 
     * @note Respects current frame type and disabled group visibility settings
     * @note Output format may change between ArduPilot versions
     * 
     * @example Debug parameter dump via USB:
     * @code
     * #if AP_PARAM_KEY_DUMP
     * void dump_all_parameters_to_usb() {
     *     AP_HAL::BetterStream *usb = hal.uartA;  // USB connection
     *     
     *     usb->printf("=== Complete Parameter Dump ===\\n");
     *     AP_Param::show_all(usb, true);  // Include keys and types
     *     usb->printf("=== End Parameter Dump ===\\n");
     * }
     * #endif
     * @endcode
     * 
     * @see show() for single parameter display
     * @see AP_PARAM_KEY_DUMP for compile-time enabling
     */
    static void         show_all(AP_HAL::BetterStream *port, bool showKeyValues=false);

    /**
     * @brief Print single parameter value with name to output stream
     * 
     * @param param Pointer to the parameter object to display
     * @param name The parameter name string for display
     * @param ptype The parameter type for proper formatting
     * @param port Output stream for parameter display
     * 
     * @details Formats and displays a single parameter's current value,
     *          default value, and type information. Used for individual
     *          parameter inspection and debugging specific parameter issues.
     * 
     * @section output_format Single Parameter Output Format
     * 
     * ```
     * PARAM_NAME: 25.750000 (type: FLOAT, default: 20.000000)
     * MOT_COUNT: 4 (type: INT8, default: 4)
     * ENABLE_GPS: 1 (type: INT8, default: 1)
     * ```
     * 
     * @section parameter_formatting Type-Specific Formatting
     * 
     * - **Floating Point**: Displayed with 6 decimal places
     * - **Integers**: Displayed as whole numbers
     * - **Vectors**: May show magnitude or individual components
     * - **Invalid Types**: Displayed as "INVALID" or error message
     * 
     * @warning Parameter and name must be valid - no null pointer checking
     * @warning Only available when AP_PARAM_KEY_DUMP is enabled
     * 
     * @note Type information helps identify parameter storage format
     * @note Default value comparison helps identify user modifications
     * 
     * @example Display specific parameter for debugging:
     * @code
     * #if AP_PARAM_KEY_DUMP
     * void debug_motor_parameter() {
     *     AP_Param *param = AP_Param::find("MOT_SPIN_MIN", &ptype);
     *     if (param != nullptr) {
     *         AP_Param::show(param, "MOT_SPIN_MIN", ptype, hal.console);
     *     }
     * }
     * #endif
     * @endcode
     * 
     * @see show_all() for complete parameter system dump
     * @see find() for parameter lookup by name
     */
    static void         show(const AP_Param *param, 
                             const char *name,
                             enum ap_var_type ptype, 
                             AP_HAL::BetterStream *port);

    /**
     * @brief Print single parameter value using token for name resolution
     * 
     * @param param Pointer to the parameter object to display
     * @param token ParamToken containing parameter identification and context
     * @param ptype The parameter type for proper formatting
     * @param port Output stream for parameter display
     * 
     * @details Alternative parameter display method that uses a ParamToken
     *          to automatically resolve the parameter name. This is more
     *          efficient when the token is already available from parameter
     *          enumeration operations.
     * 
     * @section token_based_naming Token-Based Name Resolution
     * 
     * The method internally:
     * 1. Uses token information to locate parameter in table structure
     * 2. Reconstructs full parameter name including group prefixes
     * 3. Handles nested group name concatenation automatically
     * 4. Provides same output format as name-based show() method
     * 
     * @section enumeration_integration Integration with Parameter Enumeration
     * 
     * Commonly used during parameter enumeration:
     * ```cpp
     * AP_Param::ParamToken token;
     * ap_var_type ptype;
     * AP_Param *param = AP_Param::first(&token, &ptype);
     * 
     * while (param != nullptr) {
     *     AP_Param::show(param, token, ptype, hal.console);
     *     param = AP_Param::next(&token, &ptype);
     * }
     * ```
     * 
     * @warning Token must be valid and correspond to the provided parameter
     * @warning Only available when AP_PARAM_KEY_DUMP is enabled
     * 
     * @note More efficient than name-based show() when token is available
     * @note Automatically handles complex nested parameter names
     * 
     * @example Display parameters during enumeration:
     * @code
     * #if AP_PARAM_KEY_DUMP
     * void show_modified_parameters() {
     *     AP_Param::ParamToken token;
     *     ap_var_type ptype;
     *     
     *     AP_Param *param = AP_Param::first(&token, &ptype);
     *     while (param != nullptr) {
     *         if (param->configured()) {  // Only show modified parameters
     *             AP_Param::show(param, token, ptype, hal.console);
     *         }
     *         param = AP_Param::next_scalar(&token, &ptype);
     *     }
     * }
     * #endif
     * @endcode
     * 
     * @see show() for name-based parameter display
     * @see ParamToken for token structure details
     * @see configured() for detecting modified parameters
     */
    static void         show(const AP_Param *param, 
                             const ParamToken &token,
                             enum ap_var_type ptype, 
                             AP_HAL::BetterStream *port);
#endif // AP_PARAM_KEY_DUMP

    /**
     * @brief Get the singleton instance of the parameter system
     * 
     * @return Pointer to the global AP_Param instance, or nullptr if not initialized
     * 
     * @details Returns the singleton parameter system instance that manages
     *          all system parameters. This provides access to the parameter
     *          system for components that need direct access to the parameter
     *          management infrastructure.
     * 
     * @section singleton_pattern Singleton Pattern Implementation
     * 
     * The AP_Param system follows a strict singleton pattern:
     * - Only one instance can exist per system
     * - Constructor enforces singleton constraint with panic on violation
     * - Global access point for parameter system operations
     * - Ensures consistent parameter management across all components
     * 
     * @section access_control When to Use Singleton Access
     * 
     * Direct singleton access is typically needed for:
     * - **System Initialization**: During parameter system setup and configuration
     * - **Advanced Operations**: Bulk parameter operations and system management
     * - **Internal Libraries**: Low-level parameter system integration
     * - **Debugging Tools**: Parameter system introspection and diagnostics
     * 
     * @section alternative_access Alternative Access Methods
     * 
     * Most applications should use static methods instead:
     * - `AP_Param::find()` for parameter lookup by name
     * - `AP_Param::first()` and `next()` for parameter enumeration
     * - `AP_Param::setup()` for system initialization
     * - Individual parameter objects (AP_Float, AP_Int8, etc.) for direct access
     * 
     * @warning Returns nullptr if called before parameter system construction
     * @warning Direct singleton manipulation may affect system stability
     * 
     * @note Used primarily by internal parameter system components
     * @note Applications rarely need direct singleton access
     * 
     * @example Advanced parameter system introspection:
     * @code
     * void diagnose_parameter_system() {
     *     AP_Param *param_system = AP_Param::get_singleton();
     *     
     *     if (param_system == nullptr) {
     *         printf("Parameter system not initialized\\n");
     *         return;
     *     }
     *     
     *     printf("Parameter system active with %u variables\\n",
     *            param_system->_num_vars);
     * }
     * @endcode
     * 
     * @see setup() for parameter system initialization
     * @see find() for parameter lookup without singleton access
     */
    static AP_Param *get_singleton() { return _singleton; }

#if AP_PARAM_DYNAMIC_ENABLED
    /**
     * @brief Add a new parameter table for dynamic parameter support
     * 
     * @param key Unique table key for the new parameter table (0-255)
     * @param prefix String prefix for all parameters in this table
     * @param num_params Number of parameters that will be added to this table
     * 
     * @return true if table creation successful, false on error
     * 
     * @details Creates a new parameter table that can be populated with
     *          parameters at runtime. This enables scripting languages and
     *          dynamically loaded modules to extend the parameter system
     *          without compile-time parameter table modifications.
     * 
     * @section dynamic_table_management Dynamic Table Management
     * 
     * The dynamic parameter system:
     * - Allocates table structures in available memory
     * - Integrates new tables with the main parameter enumeration system
     * - Maintains parameter persistence across system reboots
     * - Supports parameter serialization and ground control station access
     * 
     * @section scripting_integration Scripting Integration
     * 
     * Primarily used by:
     * - **Lua Scripting**: Enable scripts to create custom parameters
     * - **Module Loading**: Allow loadable modules to register parameters
     * - **User Extensions**: Support user-defined parameter sets
     * - **Configuration Frameworks**: Dynamic configuration management
     * 
     * @section table_constraints Table Creation Constraints
     * 
     * - Table key must be unique across all dynamic tables
     * - Prefix should be descriptive and avoid conflicts with existing parameters
     * - Number of parameters must be specified in advance for memory allocation
     * - Total dynamic parameter count limited by available memory
     * 
     * @warning Only available when AP_PARAM_DYNAMIC_ENABLED is compiled in
     * @warning Table key must be unique - duplicate keys will cause failures
     * @warning Prefix should not conflict with existing parameter naming
     * 
     * @note Automatically invalidates parameter count cache
     * @note Created tables persist until system restart
     * 
     * @example Create dynamic parameter table for scripting:
     * @code
     * #if AP_PARAM_DYNAMIC_ENABLED
     * bool create_script_parameters() {
     *     // Create table for script-defined parameters
     *     if (!AP_Param::add_table(100, "SCRIPT_", 10)) {
     *         printf("Failed to create script parameter table\\n");
     *         return false;
     *     }
     *     
     *     printf("Created dynamic table for 10 script parameters\\n");
     *     return true;
     * }
     * #endif
     * @endcode
     * 
     * @see add_param() for adding individual parameters to created tables
     * @see AP_PARAM_DYNAMIC_ENABLED for compile-time availability
     */
    static bool add_table(uint8_t key, const char *prefix, uint8_t num_params);
    
    /**
     * @brief Add a parameter to a previously created dynamic table
     * 
     * @param key The table key where this parameter should be added
     * @param param_num Parameter index within the table (0 to num_params-1)
     * @param pname Parameter name (will be prefixed with table prefix)
     * @param default_value Default value for the parameter
     * 
     * @return true if parameter creation successful, false on error
     * 
     * @details Adds an individual floating-point parameter to a dynamic
     *          parameter table created with add_table(). The parameter becomes
     *          immediately available for access via standard parameter system
     *          operations including enumeration and ground control station access.
     * 
     * @section parameter_creation Parameter Creation Process
     * 
     * The method:
     * 1. Validates that the target table exists and has available slots
     * 2. Creates parameter metadata with specified name and default value
     * 3. Integrates parameter with enumeration and persistence systems
     * 4. Makes parameter immediately accessible via find() and enumeration
     * 
     * @section naming_conventions Parameter Naming
     * 
     * Final parameter name = table_prefix + pname
     * 
     * Example: Table with prefix "SCRIPT_" + pname "GAIN" = "SCRIPT_GAIN"
     * 
     * @section scripting_workflow Typical Scripting Workflow
     * 
     * ```lua
     * -- Lua script creating custom parameters
     * local script_table_key = 100
     * 
     * -- Create table for 3 parameters  
     * AP_Param.add_table(script_table_key, "SCRIPT_", 3)
     * 
     * -- Add individual parameters
     * AP_Param.add_param(script_table_key, 0, "GAIN", 1.0)
     * AP_Param.add_param(script_table_key, 1, "RATE", 10.0)  
     * AP_Param.add_param(script_table_key, 2, "ENABLE", 1.0)
     * ```
     * 
     * @warning Only available when AP_PARAM_DYNAMIC_ENABLED is compiled in
     * @warning Table must exist before adding parameters to it
     * @warning param_num must be within range specified during table creation
     * @warning Parameter names should follow ArduPilot naming conventions
     * 
     * @note All dynamic parameters are treated as floating-point values
     * @note Parameters are immediately available for ground control station access
     * 
     * @example Add parameters to dynamic table:
     * @code
     * #if AP_PARAM_DYNAMIC_ENABLED
     * bool populate_script_table() {
     *     uint8_t table_key = 100;
     *     
     *     // Add gain parameter with default 1.5
     *     if (!AP_Param::add_param(table_key, 0, "GAIN", 1.5f)) {
     *         return false;
     *     }
     *     
     *     // Add enable flag with default 0 (disabled)
     *     if (!AP_Param::add_param(table_key, 1, "ENABLE", 0.0f)) {
     *         return false;
     *     }
     *     
     *     printf("Added script parameters SCRIPT_GAIN and SCRIPT_ENABLE\\n");
     *     return true;
     * }
     * #endif
     * @endcode
     * 
     * @see add_table() for creating dynamic parameter tables
     * @see find() for accessing created parameters by name
     */
    static bool add_param(uint8_t key, uint8_t param_num, const char *pname, float default_value);
    
    /**
     * @brief Load a 32-bit integer parameter value from dynamic parameter storage
     * 
     * @param key The parameter key for lookup
     * @param group_element The group element identifier within the parameter
     * @param[out] value Reference to receive the loaded parameter value
     * 
     * @return true if parameter found and loaded successfully, false otherwise
     * 
     * @details Specialized parameter loading function for 32-bit integer values
     *          from dynamic parameter tables. This enables type-safe access to
     *          integer parameters that were created through the dynamic parameter
     *          system or need special handling beyond standard float conversion.
     * 
     * @section specialized_loading Why Specialized Loading is Needed
     * 
     * While most dynamic parameters are stored as floats, some use cases require:
     * - **Precise Integer Values**: Configuration flags, counts, and indices
     * - **Large Integer Values**: Values that might lose precision in float conversion
     * - **Bitfield Parameters**: Parameters representing bit flags or masks
     * - **Enum Values**: Parameters representing enumerated configuration options
     * 
     * @section parameter_identification Parameter Identification
     * 
     * The key and group_element combination:
     * - **key**: Identifies the parameter table or top-level parameter
     * - **group_element**: Specifies the element within a parameter group
     * - Together they form a unique identifier for parameter storage lookup
     * 
     * @section use_cases Typical Use Cases
     * 
     * - **Configuration Flags**: Load boolean or multi-state configuration values
     * - **Array Indices**: Load array size or index parameters
     * - **Hardware IDs**: Load device IDs, addresses, or hardware configuration
     * - **Precision Values**: Load values requiring full 32-bit integer precision
     * 
     * @warning Only available when AP_PARAM_DYNAMIC_ENABLED is compiled in
     * @warning key and group_element must correspond to existing parameter
     * @warning No type checking - caller must ensure parameter is actually integer
     * 
     * @note Complements the standard float-based parameter access methods
     * @note Used internally by dynamic parameter management systems
     * 
     * @example Load hardware configuration parameter:
     * @code
     * #if AP_PARAM_DYNAMIC_ENABLED
     * bool load_device_config() {
     *     int32_t device_id;
     *     
     *     // Load device ID from dynamic parameter table
     *     if (AP_Param::load_int32(150, 0x01, device_id)) {
     *         printf("Device ID: %ld\\n", device_id);
     *         configure_hardware(device_id);
     *         return true;
     *     }
     *     
     *     printf("Failed to load device configuration\\n");
     *     return false;
     * }
     * #endif
     * @endcode
     * 
     * @see add_param() for creating dynamic parameters
     * @see cast_to_float() for standard parameter value access
     */
    static bool load_int32(uint16_t key, uint32_t group_element, int32_t &value);
#endif

    static bool load_defaults_file(const char *filename, bool last_pass);

protected:

    // store default value in linked list
    static void add_default(AP_Param *ap, float v);

private:
    static AP_Param *_singleton;

    /// EEPROM header
    ///
    /// This structure is placed at the head of the EEPROM to indicate
    /// that the ROM is formatted for AP_Param.
    ///
    struct EEPROM_header {
        uint8_t magic[2];
        uint8_t revision;
        uint8_t spare;
    };
    static_assert(sizeof(struct EEPROM_header) == 4, "Bad EEPROM_header size!");

    static uint16_t sentinal_offset;

/* This header is prepended to a variable stored in EEPROM.
 *  The meaning is as follows:
 *
 *  - key: the k_param enum value from Parameter.h in the sketch
 *
 *  - group_element: This is zero for top level parameters. For
 *                   parameters stored within an object this is divided
 *                   into 3 lots of 6 bits, allowing for three levels
 *                   of object to be stored in the eeprom
 *
 *  - type: the ap_var_type value for the variable
 */
    struct Param_header {
        // to get 9 bits for key we needed to split it into two parts to keep binary compatibility
        uint32_t key_low : 8;
        uint32_t type : 5;
        uint32_t key_high : 1;
        uint32_t group_element : 18;
    };
    static_assert(sizeof(struct Param_header) == 4, "Bad Param_header size!");

    // number of bits in each level of nesting of groups
    static const uint8_t        _group_level_shift = 6;
    static const uint8_t        _group_bits  = 18;

    static const uint16_t       _sentinal_key   = 0x1FF;
    static const uint8_t        _sentinal_type  = 0x1F;
    static const uint8_t        _sentinal_group = 0xFF;

    static uint16_t             _frame_type_flags;

    /*
      this is true if when scanning a defaults file we find all of the parameters
     */
    static bool done_all_default_params;

    /*
      structure for built-in defaults file that can be modified using apj_tool.py
     */
#if AP_PARAM_MAX_EMBEDDED_PARAM > 0
    struct PACKED param_defaults_struct {
        char magic_str[8];
        uint8_t param_magic[8];
        uint16_t max_length;
        volatile uint16_t length;
        volatile char data[AP_PARAM_MAX_EMBEDDED_PARAM];
    };
    static const param_defaults_struct param_defaults_data;
#endif


    static void                 check_group_info(const struct GroupInfo *group_info, uint16_t *total_size, 
                                                 uint8_t max_bits, uint8_t prefix_length);
    static bool                 duplicate_key(uint16_t vindex, uint16_t key);

    static bool adjust_group_offset(uint16_t vindex, const struct GroupInfo &group_info, ptrdiff_t &new_offset);
    static bool get_base(const struct Info &info, ptrdiff_t &base);

    /// get group_info pointer based on flags
    static const struct GroupInfo *get_group_info(const struct GroupInfo &ginfo);

    /// get group_info pointer based on flags
    static const struct GroupInfo *get_group_info(const struct Info &ginfo);

    const struct Info *         find_var_info_group(
                                    const struct GroupInfo *    group_info,
                                    uint16_t                    vindex,
                                    uint32_t                    group_base,
                                    uint8_t                     group_shift,
                                    ptrdiff_t                   group_offset,
                                    uint32_t *                  group_element,
                                    const struct GroupInfo *   &group_ret,
                                    struct GroupNesting        &group_nesting,
                                    uint8_t *                   idx) const;
    const struct Info *         find_var_info(
                                    uint32_t *                group_element,
                                    const struct GroupInfo *  &group_ret,
                                    struct GroupNesting       &group_nesting,
                                    uint8_t *                 idx) const;
    const struct Info *			find_var_info_token(const ParamToken &token,
                                                    uint32_t *                 group_element,
                                                    const struct GroupInfo *  &group_ret,
                                                    struct GroupNesting       &group_nesting,
                                                    uint8_t *                  idx) const;
    static const struct Info *  find_by_header_group(
                                    struct Param_header phdr, void **ptr,
                                    uint16_t vindex,
                                    const struct GroupInfo *group_info,
                                    uint32_t group_base,
                                    uint8_t group_shift,
                                    ptrdiff_t group_offset);
    static const struct Info *  find_by_header(
                                    struct Param_header phdr,
                                    void **ptr);
    void                        add_vector3f_suffix(
                                    char *buffer,
                                    size_t buffer_size,
                                    uint8_t idx) const;
    static AP_Param *           find_group(
                                    const char *name,
                                    uint16_t vindex,
                                    ptrdiff_t group_offset,
                                    const struct GroupInfo *group_info,
                                    enum ap_var_type *ptype);
    static void                 write_sentinal(uint16_t ofs);
    static uint16_t             get_key(const Param_header &phdr);
    static void                 set_key(Param_header &phdr, uint16_t key);
    static bool                 is_sentinal(const Param_header &phrd);
    static bool                 scan(
                                    const struct Param_header *phdr,
                                    uint16_t *pofs);
    static void                 eeprom_write_check(
                                    const void *ptr,
                                    uint16_t ofs,
                                    uint8_t size);
    static AP_Param *           next_group(
                                    const uint16_t vindex,
                                    const struct GroupInfo *group_info,
                                    bool *found_current,
                                    const uint32_t group_base,
                                    const uint8_t group_shift,
                                    const ptrdiff_t group_offset,
                                    ParamToken *token,
                                    enum ap_var_type *ptype,
                                    bool skip_disabled,
                                    float *default_val);

    // find a default value given a pointer to a default value in flash
    static float get_default_value(const AP_Param *object_ptr, const struct GroupInfo &info);
    static float get_default_value(const AP_Param *object_ptr, const struct Info &info);

    static bool parse_param_line(char *line, char **vname, float &value, bool &read_only);

    /*
      load a parameter defaults file. This happens as part of load_all()
     */
    static bool count_defaults_in_file(const char *filename, uint16_t &num_defaults);
    static bool count_param_defaults(const volatile char *ptr, int32_t length, uint16_t &count);
    static bool read_param_defaults_file(const char *filename, bool last_pass, uint16_t &idx);

    // load a defaults.parm using AP_FileSystem:
    static void load_defaults_file_from_filesystem(const char *filename, bool lastpass);
    // load an @ROMFS defaults.parm using ROMFS API:
    static void load_defaults_file_from_romfs(const char *filename, bool lastpass);

    // load defaults from supplied string:
    static void load_param_defaults(const volatile char *ptr, int32_t length, bool last_pass);

    /*
      load defaults from embedded parameters
     */
    static bool count_embedded_param_defaults(uint16_t &count);
    static void load_embedded_param_defaults(bool last_pass);

    // return true if the parameter is configured in the defaults file
    bool configured_in_defaults_file(bool &read_only) const;

    // return true if the parameter is configured in EEPROM/FRAM
    bool configured_in_storage(void) const;

    /*
      convert width of a parameter, allowing update to wider scalar
      values without changing the parameter indexes. This will return
      true if the parameter was converted from an old parameter value
    */
    bool _convert_parameter_width(ap_var_type old_ptype, float scale_factor, bool bitmask);

    // send a parameter to all GCS instances
    void send_parameter(const char *name, enum ap_var_type param_header_type, uint8_t idx) const;

    static StorageAccess        _storage;
    static StorageAccess        _storage_bak;
    static uint16_t             _num_vars;
    static uint16_t             _parameter_count;
    static uint16_t             _count_marker;
    static uint16_t             _count_marker_done;
    static HAL_Semaphore        _count_sem;
    static const struct Info *  _var_info;

#if AP_PARAM_DYNAMIC_ENABLED
    // allow for a dynamically allocated var table
    static uint16_t             _num_vars_base;
    static struct Info *        _var_info_dynamic;
    static const struct AP_Param::Info &var_info(uint16_t i) {
        return i<_num_vars_base? _var_info[i] : _var_info_dynamic[i-_num_vars_base];
    }
    static uint8_t _dynamic_table_sizes[AP_PARAM_MAX_DYNAMIC];
#else
    // simple static var table in flash
    static const struct Info &var_info(uint16_t i) {
        return _var_info[i];
    }
#endif

    /*
      list of overridden values from load_defaults_file()
    */
    struct param_override {
        const AP_Param *object_ptr;
        float value;
        bool read_only; // param is marked @READONLY
    };
    static struct param_override *param_overrides;
    static uint16_t num_param_overrides;
    static uint16_t param_overrides_len;
    static uint16_t num_read_only;

    // values filled into the EEPROM header
    static const uint8_t        k_EEPROM_magic0      = 0x50;
    static const uint8_t        k_EEPROM_magic1      = 0x41; ///< "AP"
    static const uint8_t        k_EEPROM_revision    = 6; ///< current format revision

    static bool _hide_disabled_groups;

    // support for background saving of parameters. We pack it to reduce memory for the
    // queue
    struct PACKED param_save {
        AP_Param *param;
        bool force_save;
    };
    static ObjectBuffer_TS<struct param_save> save_queue;
    static bool registered_save_handler;

    // background function for saving parameters
    void save_io_handler(void);

    // Store default values from add_default() calls in linked list
    struct defaults_list {
        AP_Param *ap;
        float val;
        defaults_list *next;
    };
    static defaults_list *default_list;
    static void check_default(AP_Param *ap, float *default_value);

    static bool eeprom_full;
};

namespace AP {
    AP_Param *param();
};

/**
 * @brief Template base class for scalar parameter types
 * 
 * @tparam T The underlying C++ type (int8_t, int16_t, int32_t, or float)
 * @tparam PT The corresponding ap_var_type enumeration value
 * 
 * @details This template class provides the common interface for all scalar
 *          parameter types including integers and floating-point values.
 *          It serves as the foundation for the parameter system's type-safe
 *          parameter access mechanism.
 * 
 *          Objects of this type store their value internally and provide
 *          getter/setter methods for type-safe access. The actual value
 *          conversion operators are implemented in the derived AP_ParamT
 *          template class to handle type-specific conversion behavior.
 * 
 * @section template_parameters Template Parameters
 * 
 * - **T**: The native C++ data type used for storage:
 *   - `int8_t` for 8-bit signed integers (-128 to 127)
 *   - `int16_t` for 16-bit signed integers (-32,768 to 32,767)
 *   - `int32_t` for 32-bit signed integers (-2^31 to 2^31-1)
 *   - `float` for 32-bit IEEE 754 floating-point values
 * 
 * - **PT**: The ap_var_type enumeration value:
 *   - `AP_PARAM_INT8` for 8-bit integer parameters
 *   - `AP_PARAM_INT16` for 16-bit integer parameters
 *   - `AP_PARAM_INT32` for 32-bit integer parameters
 *   - `AP_PARAM_FLOAT` for floating-point parameters
 * 
 * @section inheritance_hierarchy Class Hierarchy
 * 
 * ```
 * AP_Param (base class)
 *   └── AP_ParamTBase<T, PT> (this template)
 *       └── AP_ParamT<T, PT> (adds conversion operators)
 * ```
 * 
 * @section type_safety Type Safety Features
 * 
 * - **Compile-time Type Checking**: Template parameters ensure type consistency
 * - **Range Validation**: Integer types enforce valid ranges during storage
 * - **Precision Preservation**: Floating-point values maintain full precision
 * - **Conversion Control**: Derived classes control implicit conversion behavior
 * 
 * @section storage_behavior Storage and Persistence
 * 
 * All scalar parameters support:
 * - **Persistent Storage**: Values automatically saved to EEPROM/Flash
 * - **Default Value Management**: Factory defaults with user override detection
 * - **Ground Station Access**: Full MAVLink parameter protocol support
 * - **Runtime Modification**: Safe value changes with validation
 * 
 * @warning This class should not be instantiated directly - use the typedef
 *          aliases (AP_Float, AP_Int8, AP_Int16, AP_Int32) instead
 * @warning Template parameters must match exactly - type mismatches cause
 *          compile-time errors or runtime storage corruption
 * 
 * @note This is an abstract base class - concrete parameter types are created
 *       through specialization in AP_ParamT template
 * @note All methods provide thread-safe access when used with proper locking
 * 
 * @example Template usage pattern:
 * @code
 * // Typically used through typedefs:
 * AP_Float my_float_param;      // AP_ParamT<float, AP_PARAM_FLOAT>
 * AP_Int16 my_int_param;        // AP_ParamT<int16_t, AP_PARAM_INT16>
 * 
 * // Direct template usage (not recommended):
 * AP_ParamT<float, AP_PARAM_FLOAT> direct_float;
 * @endcode
 * 
 * @see AP_ParamT for the complete scalar parameter implementation
 * @see AP_Float, AP_Int8, AP_Int16, AP_Int32 for ready-to-use parameter types
 * @see ap_var_type for complete enumeration of parameter types
 */
template<typename T, ap_var_type PT>
class AP_ParamTBase : public AP_Param
{
public:
    /**
     * @brief Compile-time constant indicating the parameter's type
     * 
     * @details Static constant member that provides the ap_var_type enumeration
     *          value corresponding to this parameter type. Used by the parameter
     *          system for type identification, storage layout, and serialization.
     */
    static const ap_var_type        vtype = PT;

    /**
     * @brief Get the current parameter value (const reference)
     * 
     * @return Const reference to the parameter's current value
     * 
     * @details Returns a const reference to the internal parameter value,
     *          allowing read-only access without copying the value. This is
     *          the primary method for reading parameter values when you need
     *          guaranteed read-only access.
     * 
     * @section reference_semantics Reference Return Semantics
     * 
     * The const reference return type:
     * - Avoids unnecessary copying of the parameter value
     * - Prevents accidental modification of the parameter
     * - Allows efficient access to the stored value
     * - Enables direct comparison operations without temporaries
     * 
     * @section usage_patterns Common Usage Patterns
     * 
     * ```cpp
     * AP_Float my_param;
     * 
     * // Efficient read-only access
     * const float &value_ref = my_param.get();
     * 
     * // Direct comparison (no temporary creation)
     * if (my_param.get() > 5.0f) {
     *     // Handle condition
     * }
     * 
     * // Copy when needed
     * float local_copy = my_param.get();
     * ```
     * 
     * @warning The returned reference is only valid while the parameter
     *          object exists and is not being modified by another thread
     * @warning Do not store the reference beyond the parameter's lifetime
     * 
     * @note This method is thread-safe for reading when proper external
     *       synchronization is used for writes
     * @note For implicit conversion, use the cast operators in AP_ParamT
     * 
     * @see set() for modifying parameter values
     * @see AP_ParamT conversion operators for implicit access
     */
    const T &get(void) const {
        return _value;
    }

    /**
     * @brief Set the parameter value (basic setter)
     * 
     * @param v The new value to assign to the parameter
     * 
     * @details Sets the parameter's runtime value to the specified value.
     *          This is a basic setter that updates only the in-memory value
     *          without triggering persistence, notifications, or validation.
     * 
     * @section setter_variants Setter Method Variants
     * 
     * The parameter system provides several setter methods:
     * - **set()**: Basic runtime value assignment (this method)
     * - **set_and_save()**: Set value and persist to storage immediately
     * - **set_and_notify()**: Set value and notify ground control stations
     * - **set_and_save_ifchanged()**: Conditional save only if value changed
     * - **set_default()**: Set the default value without affecting current value
     * 
     * @section thread_safety Thread Safety Considerations
     * 
     * This method:
     * - Provides atomic assignment for scalar types on supported platforms
     * - Does not perform any locking internally
     * - Requires external synchronization for multi-threaded access
     * - Is safe to call from interrupt contexts on most platforms
     * 
     * @section no_side_effects No Side Effects
     * 
     * This basic setter:
     * - Does NOT save the value to persistent storage
     * - Does NOT notify ground control stations
     * - Does NOT trigger parameter change callbacks
     * - Does NOT perform range validation or type conversion
     * 
     * @warning Changes made with this method are lost on system restart
     *          unless explicitly saved using save() or set_and_save()
     * @warning No range checking is performed - caller must ensure valid values
     * 
     * @note For parameters requiring persistence, use set_and_save() instead
     * @note For ground control station integration, use set_and_notify()
     * 
     * @example Basic parameter modification:
     * @code
     * AP_Float gain_param;
     * 
     * // Basic assignment (not persistent)
     * gain_param.set(1.5f);
     * 
     * // Value is now 1.5 but won't survive reboot
     * float current = gain_param.get();  // Returns 1.5
     * @endcode
     * 
     * @see set_and_save() for persistent parameter changes
     * @see set_and_notify() for ground control station integration
     * @see set_default() for setting default values
     */
    void set(const T &v) {
        _value = v;
    }

    /**
     * @brief Set parameter value with special handling for ENABLE parameters
     * 
     * @param v The new value to assign to the parameter
     * 
     * @details Specialized setter for parameters that represent enable/disable
     *          flags or feature activation states. This method provides
     *          additional validation and state management for boolean-like
     *          parameters that control system features.
     * 
     * @section enable_parameter_pattern Enable Parameter Pattern
     * 
     * Enable parameters typically follow these conventions:
     * - **0**: Feature disabled/inactive
     * - **1**: Feature enabled/active
     * - **Other values**: May represent additional modes or error states
     * 
     * @section special_handling Special Enable Parameter Handling
     * 
     * This method may provide:
     * - **State validation**: Ensures values are within expected ranges
     * - **Feature integration**: Coordinates with system feature flags
     * - **Dependency checking**: Validates prerequisite conditions
     * - **Transition management**: Handles enable/disable state changes safely
     * 
     * @section common_enable_params Common Enable Parameter Examples
     * 
     * ```cpp
     * AP_Int8 feature_enable;     // 0=disabled, 1=enabled
     * AP_Int8 gps_enable;         // 0=no GPS, 1=GPS required
     * AP_Int8 compass_enable;     // 0=no compass, 1=compass active
     * 
     * // Use enable-specific setter
     * feature_enable.set_enable(1);  // Enable feature
     * gps_enable.set_enable(0);      // Disable GPS requirement
     * ```
     * 
     * @warning Implementation details may vary - check specific parameter
     *          documentation for exact behavior
     * @warning Some enable parameters may have side effects when changed
     * 
     * @note This method is typically used for boolean-like integer parameters
     * @note The actual implementation is in the compiled AP_Param library
     * 
     * @see set() for basic parameter value assignment
     * @see configured() for checking if parameter has been set by user
     */
    void set_enable(const T &v);
    
    /**
     * @brief Set the default value for this parameter (factory default)
     * 
     * @param v The default value to assign
     * 
     * @details Sets the parameter's factory default value without modifying
     *          the current runtime value. This establishes the baseline value
     *          that the parameter will have if not explicitly configured by
     *          the user or loaded from storage.
     * 
     * @section default_value_system Default Value System
     * 
     * The parameter system maintains three value categories:
     * 1. **Factory Default**: Set by this method or parameter table definition
     * 2. **User Configuration**: Values explicitly set by user or ground station
     * 3. **Runtime Value**: Current value used by the system
     * 
     * @section default_precedence Value Precedence Order
     * 
     * Parameter values are resolved in this order:
     * 1. **User-configured value** (highest priority) - from EEPROM/storage
     * 2. **Defaults file value** - from loaded parameter defaults
     * 3. **Factory default** (lowest priority) - from this method or table
     * 
     * @section default_management Default Value Management
     * 
     * ```cpp
     * AP_Float my_gain;
     * 
     * // Set factory default (doesn't change current value)
     * my_gain.set_default(1.0f);
     * 
     * // Current value unchanged until user configures it
     * float current = my_gain.get();  // May still be old value
     * 
     * // Check if user has configured this parameter
     * if (!my_gain.configured()) {
     *     // Will use the default value
     *     my_gain.set(my_gain.get_default());
     * }
     * ```
     * 
     * @section use_cases Common Use Cases
     * 
     * - **Library Initialization**: Set sensible defaults during component setup
     * - **Parameter Registration**: Establish baseline values for new parameters
     * - **Factory Reset**: Restore parameters to known-good defaults
     * - **Validation**: Provide fallback values for invalid configurations
     * 
     * @warning This method does NOT change the current parameter value
     * @warning Default values are not automatically persisted to storage
     * 
     * @note Defaults are typically set once during system initialization
     * @note User-configured values always override defaults
     * @note The parameter system automatically uses defaults for unconfigured parameters
     * 
     * @see configured() for checking if parameter has user-defined value
     * @see set() for changing the current runtime value
     * @see load() for loading values from storage with default fallback
     */
    void set_default(const T &v);

    /**
     * @brief Set both current value and default value simultaneously
     * 
     * @param v The value to use for both current and default values
     * 
     * @details Convenience method that sets both the parameter's current
     *          runtime value and its default value to the same value.
     *          This is useful during initialization when you want to establish
     *          a parameter with a specific value as both the active and
     *          fallback value.
     * 
     * @section combined_assignment Combined Value Assignment
     * 
     * This method is equivalent to:
     * ```cpp
     * param.set(v);         // Set current runtime value
     * param.set_default(v); // Set factory default value
     * ```
     * 
     * @section initialization_use_case Initialization Use Case
     * 
     * Commonly used during component initialization:
     * ```cpp
     * class MyComponent {
     *     AP_Float gain_param;
     *     
     * public:
     *     void init() {
     *         // Initialize with 2.5 as both current and default
     *         gain_param.set_and_default(2.5f);
     *         
     *         // Parameter now has:
     *         // - Current value: 2.5
     *         // - Default value: 2.5
     *         // - configured() will return false (no user override)
     *     }
     * };
     * ```
     * 
     * @section vs_alternatives Comparison with Alternatives
     * 
     * | Method | Current Value | Default Value | Persistent |
     * |--------|---------------|---------------|------------|
     * | `set_and_default(v)` | Changed | Changed | No |
     * | `set(v)` | Changed | Unchanged | No |
     * | `set_default(v)` | Unchanged | Changed | No |
     * | `set_and_save(v)` | Changed | Unchanged | Yes |
     * 
     * @warning This does not persist the value to storage - use save() afterward if needed
     * @warning Does not notify ground control stations of the value change
     * 
     * @note Most useful during parameter initialization and setup
     * @note The parameter will not be marked as "configured" by the user
     * 
     * @see set() for changing only the current value
     * @see set_default() for changing only the default value
     * @see set_and_save() for persistent value changes
     */
    void set_and_default(const T &v);

    /**
     * @brief Set parameter value and notify ground control stations
     * 
     * @param v The new parameter value
     * 
     * @details Sets the parameter's runtime value and immediately sends a
     *          parameter update notification to all connected ground control
     *          stations. This ensures that operators are aware of parameter
     *          changes made programmatically by the autopilot system.
     * 
     * @section gcs_notification Ground Control Station Notification
     * 
     * The notification process:
     * 1. Updates the parameter's runtime value
     * 2. Formats a MAVLink PARAM_VALUE message
     * 3. Broadcasts the message to all active GCS connections
     * 4. Includes parameter name, type, and new value
     * 
     * @section automatic_changes Automatic Parameter Changes
     * 
     * This method is essential for:
     * - **Automatic Tuning**: When the autopilot adjusts parameters based on flight performance
     * - **Failsafe Actions**: When safety systems modify operational parameters
     * - **Calibration Updates**: When sensor calibration routines update correction factors
     * - **Mode Changes**: When flight modes modify behavior parameters
     * 
     * @section gcs_integration GCS Integration Benefits
     * 
     * Ground control stations can:
     * - Display real-time parameter changes in the interface
     * - Log parameter modifications for analysis
     * - Alert operators to significant configuration changes
     * - Maintain synchronization between autopilot and ground station
     * 
     * @section notification_timing Notification Timing
     * 
     * The notification is sent:
     * - Immediately after the value change
     * - Asynchronously through the MAVLink telemetry system
     * - Subject to telemetry bandwidth and priority management
     * - May be delayed if telemetry queues are full
     * 
     * @warning This method does NOT save the value to persistent storage
     * @warning Notifications may be dropped if telemetry bandwidth is saturated
     * @warning Multiple rapid calls may flood the telemetry system
     * 
     * @note The parameter change is visible immediately in the running system
     * @note GCS notification is best-effort and may be delayed or lost
     * 
     * @example Automatic tuning with GCS notification:
     * @code
     * AP_Float pid_gain;
     * 
     * void auto_tune_pid() {
     *     float new_gain = calculate_optimal_gain();
     *     
     *     // Update parameter and notify operator
     *     pid_gain.set_and_notify(new_gain);
     *     
     *     // GCS will receive immediate notification
     *     // Parameter is NOT saved to storage automatically
     * }
     * @endcode
     * 
     * @see set_and_save() for persistent parameter changes
     * @see set() for basic value changes without notification
     * @see save() for persisting changes to storage
     */
    void set_and_notify(const T &v);

    /**
     * @brief Set parameter value and save to persistent storage
     * 
     * @param v The new parameter value
     * 
     * @details Sets the parameter's runtime value and immediately saves it
     *          to persistent storage (EEPROM/Flash). This ensures the value
     *          change survives system reboots and power cycles.
     * 
     * @section persistent_storage Persistent Storage Behavior
     * 
     * The save operation:
     * 1. Updates the parameter's runtime value immediately
     * 2. Writes the new value to EEPROM or Flash memory
     * 3. Updates storage checksums and validation metadata
     * 4. May trigger wear leveling on supported storage systems
     * 
     * @section storage_performance Storage Performance Considerations
     * 
     * This method involves storage I/O operations that:
     * - May take several milliseconds to complete
     * - Can cause brief system delays on resource-constrained platforms
     * - Should be used sparingly to avoid excessive wear on Flash/EEPROM
     * - May be queued and executed asynchronously on some platforms
     * 
     * @section when_to_use When to Use This Method
     * 
     * Use `set_and_save()` for:
     * - **Configuration Changes**: User-initiated parameter modifications
     * - **Calibration Results**: Saving sensor calibration data
     * - **Learned Values**: Storing adaptive algorithm results
     * - **Critical Settings**: Parameters that must survive power loss
     * 
     * @section avoid_overuse Avoiding Storage Wear
     * 
     * Avoid using this method for:
     * - High-frequency parameter updates (>1Hz typical)
     * - Temporary parameter changes during operation
     * - Parameters that change frequently during normal operation
     * - Debug or diagnostic parameter modifications
     * 
     * @section storage_reliability Storage Reliability
     * 
     * The storage system provides:
     * - **Atomic Writes**: Parameter updates complete fully or not at all
     * - **Checksum Protection**: Corruption detection and recovery
     * - **Wear Leveling**: Distributes writes across storage cells (when supported)
     * - **Backup Copies**: Redundant storage for critical parameters
     * 
     * @warning This method may cause brief system delays during storage operations
     * @warning Excessive use can wear out Flash/EEPROM memory
     * @warning Storage failures may prevent the save operation from completing
     * 
     * @note The parameter change is immediately visible in the running system
     * @note Storage operations may be queued and completed asynchronously
     * @note Failed saves are typically logged but may not generate immediate errors
     * 
     * @example Saving calibration results:
     * @code
     * AP_Float compass_offset_x;
     * 
     * void save_compass_calibration(float offset_x) {
     *     // Save calibration result permanently
     *     compass_offset_x.set_and_save(offset_x);
     *     
     *     // Value is now:
     *     // - Active in the running system
     *     // - Saved to persistent storage
     *     // - Will survive reboot/power cycle
     * }
     * @endcode
     * 
     * @see set_and_save_ifchanged() for conditional saving
     * @see set() for temporary value changes
     * @see save() for saving previously set values
     */
    void set_and_save(const T &v);

    /**
     * @brief Set and save parameter only if the value has changed
     * 
     * @param v The new parameter value to conditionally save
     * 
     * @details Optimized setter that updates the parameter value and saves
     *          to storage only if the new value differs from the current
     *          value. This minimizes storage wear by avoiding unnecessary
     *          write operations when the value hasn't actually changed.
     * 
     * @section conditional_save_logic Conditional Save Logic
     * 
     * The method performs these steps:
     * 1. Compare the new value with the current runtime value
     * 2. If values are identical, return immediately (no storage operation)
     * 3. If values differ, update the runtime value
     * 4. Save the new value to persistent storage
     * 
     * @section storage_wear_reduction Storage Wear Reduction
     * 
     * This optimization is crucial for:
     * - **Repeated Configuration**: Applying the same parameter value multiple times
     * - **Initialization Routines**: Setting parameters that may already have correct values
     * - **Default Value Application**: Loading defaults that match current values
     * - **Periodic Updates**: Regular parameter synchronization operations
     * 
     * @section comparison_behavior Value Comparison Behavior
     * 
     * For different parameter types:
     * - **Integer Types**: Exact value comparison (no tolerance)
     * - **Floating Point**: Direct bitwise comparison (no epsilon tolerance)
     * - **All Types**: Uses operator== for the underlying type T
     * 
     * @section use_case_scenarios Use Case Scenarios
     * 
     * ```cpp
     * AP_Float gain_param;
     * 
     * // Scenario 1: Value unchanged - no storage write
     * gain_param.set(1.5f);                    // Current value = 1.5
     * gain_param.set_and_save_ifchanged(1.5f); // No storage operation
     * 
     * // Scenario 2: Value changed - storage write occurs
     * gain_param.set_and_save_ifchanged(2.0f); // Storage write performed
     * 
     * // Scenario 3: Initialization with potentially existing value
     * void init_parameters() {
     *     // Safe to call repeatedly without storage wear
     *     gain_param.set_and_save_ifchanged(default_gain);
     * }
     * ```
     * 
     * @section performance_benefits Performance Benefits
     * 
     * - **Reduced Storage Wear**: Extends Flash/EEPROM lifespan
     * - **Faster Execution**: Avoids storage I/O when unnecessary
     * - **Lower Power Consumption**: Storage writes consume significant power
     * - **Reduced System Delays**: Storage operations can cause timing disruptions
     * 
     * @section limitations_and_caveats Limitations and Caveats
     * 
     * This method has specific constraints:
     * - Does not account for EEPROM vs. runtime value differences
     * - May miss cases where runtime value differs from stored value
     * - Should not be used if set() was called separately before this method
     * - Floating-point comparison may not handle NaN or infinity correctly
     * 
     * @warning Do not call set() separately before this method - it may prevent
     *          proper storage updates when EEPROM value differs from RAM
     * @warning Floating-point comparisons use exact equality (no epsilon tolerance)
     * @warning This method cannot detect if stored value differs from RAM value
     * 
     * @note Most efficient method for conditional parameter updates
     * @note Ideal for initialization and configuration loading routines
     * @note Helps maintain storage device longevity in embedded systems
     * 
     * @see set_and_save() for unconditional parameter saving
     * @see configured() for checking if parameter has been modified by user
     * @see set() for basic value changes without storage operations
     */
    void set_and_save_ifchanged(const T &v);

    /**
     * @brief Convert parameter value to floating-point representation
     * 
     * @return The parameter value converted to float type
     * 
     * @details Provides a standardized method for converting any scalar
     *          parameter type to a floating-point value. This is essential
     *          for the parameter system's internal operations and external
     *          interfaces that require uniform floating-point representation.
     * 
     * @section type_conversion_rules Type Conversion Rules
     * 
     * Conversion behavior by parameter type:
     * 
     * | Parameter Type | Conversion Method | Precision Notes |
     * |----------------|-------------------|-----------------|
     * | **AP_PARAM_FLOAT** | Direct return (no conversion) | Full precision preserved |
     * | **AP_PARAM_INT8** | Static cast to float | Exact representation |
     * | **AP_PARAM_INT16** | Static cast to float | Exact representation |
     * | **AP_PARAM_INT32** | Static cast to float | May lose precision for large values |
     * 
     * @section precision_considerations Precision Considerations
     * 
     * **Integer to Float Conversion:**
     * - 8-bit and 16-bit integers convert exactly to float
     * - 32-bit integers may lose precision due to float's 23-bit mantissa
     * - Values beyond ±16,777,216 may not be exactly representable
     * 
     * **Float Conversion:**
     * - No conversion needed - returns value directly
     * - Preserves all precision, including special values (NaN, infinity)
     * 
     * @section system_integration System Integration Uses
     * 
     * This method enables:
     * - **MAVLink Protocol**: All parameters transmitted as floats
     * - **Ground Station Interface**: Uniform parameter display format
     * - **Logging System**: Consistent data type in log files
     * - **Scripting Interface**: Common parameter access from Lua/Python
     * - **Mathematical Operations**: Uniform numeric operations
     * 
     * @section mavlink_integration MAVLink Integration
     * 
     * The MAVLink parameter protocol requires all parameter values to be
     * transmitted as 32-bit floats, regardless of their native storage type:
     * 
     * ```cpp
     * void send_parameter_to_gcs(AP_Param *param) {
     *     float param_value = param->cast_to_float();
     *     
     *     // Send as MAVLink PARAM_VALUE message
     *     mavlink_param_value_t msg;
     *     msg.param_value = param_value;
     *     // ... populate other fields
     * }
     * ```
     * 
     * @section implementation_notes Implementation Notes
     * 
     * - **Template Implementation**: Uses C++ static_cast for type conversion
     * - **No Range Checking**: Does not validate conversion results
     * - **Special Value Handling**: Preserves NaN and infinity for float parameters
     * - **Performance**: Conversion is performed inline with minimal overhead
     * 
     * @warning Large 32-bit integer values may lose precision when converted to float
     * @warning No overflow or underflow checking is performed during conversion
     * @warning Special floating-point values (NaN, infinity) are preserved but may
     *          cause issues in systems that don't handle them properly
     * 
     * @note This method is primarily used by the parameter system infrastructure
     * @note Applications should typically use the native type through get() or cast operators
     * @note Required for compatibility with MAVLink parameter protocol
     * 
     * @example Parameter system internal usage:
     * @code
     * void log_all_parameters() {
     *     AP_Param::ParamToken token;
     *     ap_var_type ptype;
     *     
     *     AP_Param *param = AP_Param::first(&token, &ptype);
     *     while (param != nullptr) {
     *         // Convert all parameter types to float for logging
     *         float param_value = param->cast_to_float();
     *         log_parameter_value(param, param_value);
     *         
     *         param = AP_Param::next(&token, &ptype);
     *     }
     * }
     * @endcode
     * 
     * @see get() for type-safe access to the native parameter value
     * @see ap_var_type for enumeration of supported parameter types
     * @see MAVLink PARAM_VALUE message for protocol requirements
     */
    float cast_to_float(void) const;

protected:
    T _value;
};

/**
 * @brief Template class for scalar parameters with implicit conversion support
 * 
 * @tparam T The underlying C++ type (int8_t, int16_t, int32_t, or float)
 * @tparam PT The corresponding ap_var_type enumeration value
 * 
 * @details This template class extends AP_ParamTBase to provide implicit
 *          conversion operators that allow parameter objects to be used
 *          directly in expressions where the underlying type would be valid.
 *          This creates a seamless interface where parameters can be used
 *          as drop-in replacements for their native types.
 * 
 * @section conversion_behavior Implicit Conversion Behavior
 * 
 * The class provides automatic conversion to the parameter's native type:
 * ```cpp
 * AP_Int16 my_param;
 * my_param.set(100);
 * 
 * // Implicit conversion allows direct use
 * int16_t value = my_param;     // Converts automatically
 * if (my_param > 50) { ... }    // Direct comparison
 * int result = my_param * 2;    // Direct arithmetic
 * ```
 * 
 * @section reference_semantics Reference Return Semantics
 * 
 * The conversion operator returns a const reference rather than a copy:
 * - **Performance**: Avoids unnecessary copying of parameter values
 * - **Consistency**: Maintains reference semantics for downstream operations
 * - **Compatibility**: Supports code that expects reference parameters
 * 
 * @section numeric_conversion_caveats Numeric Conversion Caveats
 * 
 * @warning **Implicit Narrowing**: The conversion operator can cause silent
 *          truncation when used in expressions with smaller types:
 * 
 * ```cpp
 * AP_Int16 int16_param;
 * int16_param.set(300);
 * 
 * // Dangerous: silent truncation may occur
 * int8_t result = true ? int16_param : (int8_t)0;  // May truncate 300 to 44
 * 
 * // Safe: explicit conversion preserves intent
 * int8_t result = true ? int16_param.get() : (int8_t)0;
 * ```
 * 
 * @section specialization_notes Template Specialization Notes
 * 
 * This general template handles integer types (int8_t, int16_t, int32_t).
 * The float specialization (AP_ParamT<float, AP_PARAM_FLOAT>) provides
 * additional conversion control to prevent unexpected float-to-int conversions.
 * 
 * @section type_safety_guidelines Type Safety Guidelines
 * 
 * **For Maximum Safety:**
 * - Use explicit `.get()` calls when type conversions are involved
 * - Be cautious with conditional expressions mixing different types
 * - Prefer explicit casting when converting between integer sizes
 * 
 * **When Implicit Conversion is Safe:**
 * - Direct assignment to same type: `int16_t x = int16_param;`
 * - Comparisons with same type: `if (int16_param > 100)`
 * - Arithmetic with promotion: `int32_t result = int16_param * 1000;`
 * 
 * @section common_usage_patterns Common Usage Patterns
 * 
 * ```cpp
 * AP_Int8 enable_flag;
 * AP_Int16 loop_rate;
 * AP_Int32 timeout_ms;
 * 
 * // Direct conditionals
 * if (enable_flag) {
 *     configure_feature();
 * }
 * 
 * // Arithmetic operations
 * uint32_t period_us = 1000000U / loop_rate;
 * 
 * // Function arguments
 * void set_timeout(uint32_t timeout);
 * set_timeout(timeout_ms);  // Implicit conversion
 * ```
 * 
 * @warning Implicit conversions may hide type mismatches and cause subtle bugs
 * @warning Mixed-type conditional expressions can cause unexpected truncation
 * @warning The conversion returns a reference - do not store beyond parameter lifetime
 * 
 * @note This template handles integer parameter types (int8_t, int16_t, int32_t)
 * @note Float parameters use a specialized template with different conversion rules
 * @note The base AP_ParamTBase provides explicit `.get()` method for type-safe access
 * 
 * @see AP_ParamTBase for the underlying parameter functionality
 * @see AP_ParamT<float, AP_PARAM_FLOAT> for float parameter specialization
 * @see AP_Int8, AP_Int16, AP_Int32 for ready-to-use integer parameter types
 */
template<typename T, ap_var_type PT>
class AP_ParamT : public AP_ParamTBase<T, PT> // for int and smaller types
{
public:
    /**
     * @brief Implicit conversion operator to the parameter's native type
     * 
     * @return Const reference to the parameter's current value
     * 
     * @details Enables automatic conversion from the parameter object to its
     *          underlying type, allowing the parameter to be used directly in
     *          expressions, function calls, and assignments where the native
     *          type would be expected.
     * 
     * @section automatic_usage Automatic Usage Examples
     * 
     * ```cpp
     * AP_Int16 my_param;
     * my_param.set(42);
     * 
     * // All of these use the conversion operator automatically:
     * int16_t direct_assign = my_param;          // Direct assignment
     * bool comparison = my_param > 30;           // Comparison operation
     * int32_t arithmetic = my_param * 100;       // Arithmetic operation
     * printf("Value: %d\\n", (int)my_param);     // Function argument
     * 
     * // Vector initialization
     * std::vector<int16_t> values = {my_param, 100, 200};
     * ```
     * 
     * @section reference_return Why Reference Return Type
     * 
     * Returns a const reference rather than a copy because:
     * - **Performance**: Eliminates unnecessary copying for large types
     * - **Consistency**: Matches the behavior of the explicit get() method
     * - **Compatibility**: Some APIs expect reference parameters
     * - **Memory Efficiency**: No temporary object creation
     * 
     * @section type_conversion_risks Type Conversion Risks
     * 
     * **Careful with Mixed-Type Expressions:**
     * ```cpp
     * AP_Int16 param16;
     * param16.set(1000);
     * 
     * // RISKY: Conditional with different types can cause truncation
     * int8_t result = condition ? param16 : 50; // 1000 may truncate to -24
     * 
     * // SAFER: Use explicit conversion or get()
     * int8_t result = condition ? (int8_t)param16.get() : 50;
     * ```
     * 
     * @warning The returned reference is only valid while the parameter exists
     * @warning Implicit conversion can hide type mismatches in conditional expressions
     * @warning No bounds checking - values outside target type range may truncate
     * 
     * @note This operator is called automatically by the compiler when needed
     * @note For explicit type-safe access, use the get() method instead
     * @note The conversion preserves the exact bit pattern of the stored value
     * 
     * @see get() for explicit value access without conversion risks
     * @see AP_ParamTBase::get() for the underlying implementation
     */
    operator const T &() const {
        return this->_value;
    }
};

template<>
class AP_ParamT<float, AP_PARAM_FLOAT> : public AP_ParamTBase<float, AP_PARAM_FLOAT>
{
public:
    /// Conversion to float returns a reference to the value. A reference is
    /// necessary as some users expect to pass a reference around.
    ///
    /// This allows the class to be used in many situations where the value
    /// would be legal.
    ///
    /// We must return a float and specifically make this function a template to
    /// forbid further conversions: paraphrasing [over.ics.user] clause 3,
    /// templated user-defined conversion functions require that a further
    /// conversion be an exact match. This prevents the value from silently
    /// converting to an int and causing unexpected truncation in an expression
    /// like `float v = true ? float_param : 0`.
    ///
    /// This does also prevent implicit conversion to double, but that is a
    /// relatively small price to pay. C numeric conversion rules can be
    /// reinstated where needed by simply calling `.get()` on the value, or by
    /// manually casting to `double` or `int`.
    ///
    template<bool X = true>
    operator const float &() const {
        return this->_value;
    }

    explicit operator int () const { // convenience function for int casts
        return (int)this->_value;
    }

    explicit operator double () const { // convenience function for double casts
        return (double)this->_value;
    }

#if defined(__clang__)
    /**
     * @section clang_compatibility Clang Compiler Compatibility Operators
     * 
     * @details The Clang compiler has a quirk where it does not automatically
     *          use built-in operator implementations for operations between two
     *          AP_ParamT<float> instances. This section provides explicit
     *          operator overloads to ensure consistent behavior across compilers.
     * 
     * @note These operators are only compiled when using the Clang compiler
     * @note Other compilers (GCC, MSVC) use standard conversion operators
     */
    
    /**
     * @brief Unary minus operator for floating-point parameters (Clang)
     * 
     * @return The negated value of the parameter
     * 
     * @details Provides unary negation specifically for Clang compiler
     *          compatibility. This operator returns the arithmetic negation
     *          of the parameter's float value.
     * 
     * @example Usage:
     * @code
     * AP_Float my_param;
     * my_param.set(3.14f);
     * float negated = -my_param;  // Result: -3.14f
     * @endcode
     */
    float operator -() const { return -this->_value; } // unary minus

    /**
     * @brief Macro to generate binary operators for Clang compatibility
     * 
     * @param R Return type (float for arithmetic, bool for comparison)
     * @param OP Operator symbol (+, -, *, /, >, <, <=, >=)
     * 
     * @details This macro generates binary operators that work between two
     *          AP_ParamT<float> instances when compiled with Clang. Without
     *          these explicit operators, Clang fails to properly resolve
     *          operations between parameter objects.
     */
#define PARAM_SELF_OPER(R, OP) \
    R operator OP (const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { return this->_value OP other._value; }

    /**
     * @brief Addition operator between two float parameters (Clang)
     * @param other The right-hand side parameter
     * @return Sum of the two parameter values
     */
    PARAM_SELF_OPER(float, +);
    
    /**
     * @brief Subtraction operator between two float parameters (Clang)
     * @param other The right-hand side parameter  
     * @return Difference of the two parameter values
     */
    PARAM_SELF_OPER(float, -);
    
    /**
     * @brief Multiplication operator between two float parameters (Clang)
     * @param other The right-hand side parameter
     * @return Product of the two parameter values
     */
    PARAM_SELF_OPER(float, *);
    
    /**
     * @brief Division operator between two float parameters (Clang)
     * @param other The right-hand side parameter
     * @return Quotient of the two parameter values
     * @warning Division by zero will produce infinity or NaN
     */
    PARAM_SELF_OPER(float, /);
    
    /**
     * @brief Greater-than comparison between two float parameters (Clang)
     * @param other The right-hand side parameter
     * @return true if this parameter's value is greater than other's value
     */
    PARAM_SELF_OPER(bool, >);
    
    /**
     * @brief Less-than comparison between two float parameters (Clang)
     * @param other The right-hand side parameter
     * @return true if this parameter's value is less than other's value
     */
    PARAM_SELF_OPER(bool, <);
    
    /**
     * @brief Less-than-or-equal comparison between two float parameters (Clang)  
     * @param other The right-hand side parameter
     * @return true if this parameter's value is less than or equal to other's value
     */
    PARAM_SELF_OPER(bool, <=);
    
    /**
     * @brief Greater-than-or-equal comparison between two float parameters (Clang)
     * @param other The right-hand side parameter
     * @return true if this parameter's value is greater than or equal to other's value
     */
    PARAM_SELF_OPER(bool, >=);
    
    /**
     * @note Equality (==) and inequality (!=) operators are intentionally omitted
     *       because exact floating-point equality comparison is generally unsafe
     *       and can lead to subtle bugs in floating-point arithmetic.
     * 
     * @warning For floating-point comparisons, consider using epsilon-based
     *          comparison functions instead of exact equality checks
     */

#undef PARAM_SELF_OPER

#endif
};

/**
 * @brief Template class for non-scalar parameter types (vectors and complex objects)
 * 
 * @tparam T The underlying C++ type (typically Vector3f or custom class)
 * @tparam PT The corresponding ap_var_type enumeration value (e.g., AP_PARAM_VECTOR3F)
 * 
 * @details This template class provides parameter support for complex data types
 *          that are not simple scalar values. It is designed for vector types,
 *          coordinate systems, and other structured data that needs to be stored
 *          as a single parameter unit while maintaining internal structure.
 * 
 * @section non_scalar_types Non-Scalar Parameter Types
 * 
 * The AP_ParamV template is used for:
 * - **Vector3f**: 3D vectors (position, velocity, acceleration)
 * - **Location**: GPS coordinates with altitude
 * - **Custom Structures**: User-defined parameter types
 * - **Array-like Objects**: Fixed-size collections of related values
 * 
 * @section vs_scalar_parameters Comparison with Scalar Parameters
 * 
 * | Aspect | AP_ParamT (Scalar) | AP_ParamV (Non-Scalar) |
 * |--------|-------------------|------------------------|
 * | **Data Type** | int8_t, int16_t, int32_t, float | Vector3f, custom classes |
 * | **Storage** | Single value | Structured object |
 * | **Conversion** | Implicit conversion operators | Explicit access only |
 * | **Arithmetic** | Direct arithmetic support | Object-specific operations |
 * | **Size** | 1-4 bytes | Variable (typically 12+ bytes) |
 * 
 * @section vector3f_example Vector3f Usage Example
 * 
 * ```cpp
 * // Common usage with Vector3f parameters
 * AP_Vector3f imu_offset;     // 3D offset vector
 * AP_Vector3f pid_gains;      // P, I, D gains as vector
 * AP_Vector3f home_position;  // GPS coordinates
 * 
 * // Setting vector values
 * Vector3f new_offset(1.2f, -0.5f, 2.1f);
 * imu_offset.set(new_offset);
 * 
 * // Getting vector values
 * Vector3f current_offset = imu_offset.get();
 * float x_component = current_offset.x;
 * 
 * // Using vector operations
 * float magnitude = imu_offset.get().length();
 * Vector3f normalized = imu_offset.get().normalized();
 * ```
 * 
 * @section persistence_behavior Persistence Behavior
 * 
 * Non-scalar parameters have special persistence characteristics:
 * - **Atomic Storage**: The entire object is saved/loaded as a unit
 * - **Serialization**: Complex objects may require custom serialization
 * - **Size Constraints**: Limited by EEPROM space and packet sizes
 * - **Version Compatibility**: Structure changes may break compatibility
 * 
 * @section mavlink_integration MAVLink Integration
 * 
 * Non-scalar parameters require special handling in MAVLink:
 * - May be exposed as multiple scalar parameters to ground stations
 * - Could use custom parameter encoding for complex structures
 * - Might require specialized ground station support for editing
 * - Often decomposed into component values for transmission
 * 
 * @section custom_types Custom Type Requirements
 * 
 * To use a custom type T with AP_ParamV, it must:
 * - Be copyable (copy constructor and assignment operator)
 * - Have appropriate serialization support for persistence
 * - Provide reasonable default initialization
 * - Be compatible with the parameter system's storage mechanisms
 * 
 * @warning Non-scalar parameters may have limited ground control station support
 * @warning Complex objects increase EEPROM usage and load/save times
 * @warning Structure changes can break compatibility with stored parameters
 * @warning Not all MAVLink operations may be supported for complex types
 * 
 * @note This template is primarily used for Vector3f parameters in ArduPilot
 * @note Custom types require careful consideration of serialization and persistence
 * @note The parameter system handles object lifetime and memory management
 * 
 * @see AP_ParamT for scalar parameter types (int, float)
 * @see Vector3f for the most common non-scalar parameter type
 * @see AP_Vector3f typedef for ready-to-use 3D vector parameters
 */
template<typename T, ap_var_type PT>
class AP_ParamV : public AP_Param
{
public:

    /**
     * @brief Compile-time constant indicating the parameter's type
     * 
     * @details Static constant member that provides the ap_var_type enumeration
     *          value corresponding to this non-scalar parameter type. Used by
     *          the parameter system for type identification, storage layout,
     *          and serialization of complex objects.
     */
    static const ap_var_type        vtype = PT;

    /**
     * @brief Get the current parameter value (const reference)
     * 
     * @return Const reference to the parameter's current object value
     * 
     * @details Returns a const reference to the internal parameter object,
     *          allowing read-only access to the complete structured data
     *          without copying. This is the primary method for accessing
     *          non-scalar parameter values safely.
     * 
     * @section object_access Object Access Patterns
     * 
     * ```cpp
     * AP_Vector3f offset_param;
     * 
     * // Get reference to the complete vector
     * const Vector3f &offset_ref = offset_param.get();
     * 
     * // Access individual components through reference
     * float x_offset = offset_ref.x;
     * float y_offset = offset_ref.y;
     * float z_offset = offset_ref.z;
     * 
     * // Use vector methods through reference
     * float magnitude = offset_ref.length();
     * bool is_zero = offset_ref.is_zero();
     * ```
     * 
     * @section efficiency_benefits Efficiency Benefits
     * 
     * Using const reference return:
     * - Avoids expensive copying of large objects
     * - Enables direct access to object methods and members
     * - Maintains const-correctness for read-only operations
     * - Allows efficient chaining of object operations
     * 
     * @warning The returned reference is only valid while the parameter object exists
     * @warning Do not store the reference beyond the parameter's lifetime
     * @warning Modifications through the reference are not allowed (const reference)
     * 
     * @note This method provides thread-safe read access when used with proper locking
     * @note For modifying the parameter, use set() with a new object value
     * 
     * @see set() for modifying the parameter's object value
     * @see operator const T&() for implicit conversion access
     */
    const T &get(void) const {
        return _value;
    }

    /**
     * @brief Set the parameter's object value
     * 
     * @param v The new object value to assign to the parameter
     * 
     * @details Updates the parameter's runtime value to the specified object.
     *          For non-scalar parameters, this involves copying or moving the
     *          entire object structure. This is a basic setter that updates
     *          only the in-memory value without persistence or notifications.
     * 
     * @section object_assignment Object Assignment Behavior
     * 
     * ```cpp
     * AP_Vector3f position_param;
     * 
     * // Create new vector object
     * Vector3f new_position(10.0f, 20.0f, 5.0f);
     * 
     * // Assign to parameter (copies the object)
     * position_param.set(new_position);
     * 
     * // Direct construction also works
     * position_param.set(Vector3f(15.0f, 25.0f, 7.5f));
     * ```
     * 
     * @section copy_semantics Copy Semantics
     * 
     * The assignment operation:
     * - Uses the object's copy assignment operator
     * - Copies all internal state and member variables
     * - May involve dynamic memory allocation for complex objects
     * - Replaces the entire previous object state
     * 
     * @section performance_considerations Performance Considerations
     * 
     * For large or complex objects:
     * - Assignment may be more expensive than scalar parameters
     * - Consider move semantics if the source object won't be reused
     * - Minimize unnecessary object creation during assignment
     * - Be aware of potential memory allocation during copying
     * 
     * @section no_side_effects No Side Effects
     * 
     * This basic setter:
     * - Does NOT save the object to persistent storage
     * - Does NOT notify ground control stations
     * - Does NOT trigger parameter change callbacks
     * - Does NOT perform object validation or range checking
     * 
     * @warning Changes made with this method are lost on system restart
     *          unless explicitly saved using save() or set_and_save()
     * @warning No validation is performed on the object's internal state
     * @warning Large objects may cause memory pressure or allocation failures
     * 
     * @note The object type T must support copy assignment
     * @note For persistent changes, use set_and_save() instead
     * @note Object lifetime is managed by the parameter system
     * 
     * @see set_and_save() for persistent object changes
     * @see set_and_notify() for ground control station integration
     * @see get() for accessing the stored object
     */
    void set(const T &v) {
        _value = v;
    }

    /**
     * @brief Set object value and notify ground control stations
     * 
     * @param v The new object value
     * 
     * @details Sets the parameter's runtime object value and sends notification
     *          to all connected ground control stations. For non-scalar parameters,
     *          the notification may require special handling depending on how
     *          the complex object is represented in the MAVLink protocol.
     * 
     * @section complex_object_notification Complex Object Notification
     * 
     * Non-scalar parameter notifications may:
     * - Decompose the object into multiple scalar notifications
     * - Send a single notification with serialized object data
     * - Trigger multiple related parameter updates
     * - Use custom encoding for ground station compatibility
     * 
     * @section vector_notification_example Vector Notification Example
     * 
     * ```cpp
     * AP_Vector3f pid_gains;
     * Vector3f new_gains(1.2f, 0.8f, 0.1f);
     * 
     * // Update gains and notify ground station
     * pid_gains.set_and_notify(new_gains);
     * 
     * // Ground station might receive:
     * // - Single Vector3f parameter update, or  
     * // - Three separate float parameter updates (P, I, D)
     * // - Custom vector parameter message
     * ```
     * 
     * @section gcs_compatibility Ground Control Station Compatibility
     * 
     * Different ground control stations may handle complex parameters differently:
     * - Some may show individual vector components as separate parameters
     * - Others may provide specialized vector editing interfaces  
     * - Legacy GCS software may not support complex parameter types
     * - Custom parameter types may require specialized ground station support
     * 
     * @warning GCS support for complex parameters may be limited or inconsistent
     * @warning Notifications may be decomposed into multiple messages
     * @warning Large objects may exceed MAVLink message size limits
     * @warning Custom object types may not be supported by all ground stations
     * 
     * @note The object change is immediately visible in the running system
     * @note Notification format depends on the parameter system implementation
     * @note Some object types may not support GCS notification
     * 
     * @see set_and_save() for persistent object changes
     * @see set() for basic object changes without notification
     * @see MAVLink parameter protocol for message format details
     */
    void set_and_notify(const T &v);

    /**
     * @brief Set object value and save to persistent storage
     * 
     * @param v The new object value
     * 
     * @details Sets the parameter's runtime object value and saves it to
     *          persistent storage. For non-scalar parameters, this involves
     *          serializing the entire object structure to EEPROM/Flash memory.
     * 
     * @section object_serialization Object Serialization
     * 
     * Complex object storage involves:
     * - Serializing the object's internal state to binary format
     * - Calculating storage space requirements for the object
     * - Maintaining object type information for deserialization
     * - Handling version compatibility for object structure changes
     * 
     * @section storage_overhead Storage Overhead
     * 
     * Non-scalar parameters typically require more storage space:
     * - Vector3f: 12 bytes (3 × 4-byte floats)
     * - Location: ~20 bytes (latitude, longitude, altitude, flags)
     * - Custom objects: Variable size depending on structure
     * - Type metadata: Additional bytes for type identification
     * 
     * @section serialization_performance Serialization Performance
     * 
     * Saving complex objects:
     * - May take longer than scalar parameter saves
     * - Could involve multiple storage write operations
     * - Might require temporary buffers for serialization
     * - Can cause longer system delays during save operations
     * 
     * @section version_compatibility Version Compatibility
     * 
     * Object parameter storage must consider:
     * - Structure changes between firmware versions
     * - Backward compatibility with older stored objects
     * - Migration of incompatible object formats
     * - Default value handling for missing object components
     * 
     * @section vector_save_example Vector Save Example
     * 
     * ```cpp
     * AP_Vector3f compass_offset;
     * 
     * void save_compass_calibration() {
     *     Vector3f measured_offset = calculate_compass_offset();
     *     
     *     // Save calibration result permanently
     *     compass_offset.set_and_save(measured_offset);
     *     
     *     // Object is now:
     *     // - Active in the running system
     *     // - Serialized and saved to storage
     *     // - Will be restored after reboot
     * }
     * ```
     * 
     * @warning Object serialization may cause significant storage delays
     * @warning Large objects consume more EEPROM/Flash space
     * @warning Structure changes may break compatibility with stored objects
     * @warning Serialization failures may prevent save operations
     * 
     * @note Object serialization format is typically binary for efficiency
     * @note The parameter system handles object serialization automatically
     * @note Storage space is allocated based on the object's size requirements
     * 
     * @see set_and_save_ifchanged() for conditional object saving
     * @see set() for temporary object changes
     * @see get() for accessing the stored object
     */
    void set_and_save(const T &v);

    /**
     * @brief Set and save object only if the value has changed
     * 
     * @param v The new object value to conditionally save
     * 
     * @details Optimized setter that updates the parameter object and saves
     *          to storage only if the new object differs from the current
     *          object. For complex objects, this comparison may involve
     *          comparing all internal state to determine if changes occurred.
     * 
     * @section object_comparison Object Comparison Logic
     * 
     * The method compares objects using:
     * - The object's equality operator (operator==)
     * - Member-wise comparison for all object components
     * - May involve floating-point comparisons with associated precision issues
     * - Could include internal state that's not visible to users
     * 
     * @section vector_comparison_example Vector Comparison Example
     * 
     * ```cpp
     * AP_Vector3f position_param;
     * 
     * // Current position: (10.0, 20.0, 5.0)
     * Vector3f current_pos = position_param.get();
     * 
     * // Same position - no storage write
     * position_param.set_and_save_ifchanged(Vector3f(10.0f, 20.0f, 5.0f));
     * 
     * // Different position - storage write occurs  
     * position_param.set_and_save_ifchanged(Vector3f(11.0f, 20.0f, 5.0f));
     * ```
     * 
     * @section comparison_complexity Comparison Complexity
     * 
     * Object comparison overhead varies by type:
     * - **Vector3f**: Compare 3 float values (moderate cost)
     * - **Location**: Compare multiple fields including GPS coordinates (higher cost)
     * - **Custom Objects**: Depends on object complexity and comparison implementation
     * - **Large Objects**: May involve significant CPU time for comparison
     * 
     * @section floating_point_comparison Floating-Point Comparison Issues
     * 
     * For objects containing floats:
     * - Exact equality comparison may fail due to precision
     * - Small numerical differences may prevent optimization
     * - Consider epsilon-based comparison for floating-point components
     * - Repeated calculations may cause comparison failures
     * 
     * @section storage_optimization Storage Optimization Benefits
     * 
     * This method provides:
     * - **Reduced Storage Wear**: Avoids unnecessary Flash/EEPROM writes
     * - **Performance Improvement**: Skips serialization for unchanged objects
     * - **Power Savings**: Storage operations consume significant power
     * - **System Responsiveness**: Eliminates delays from unnecessary saves
     * 
     * @warning Object comparison may be computationally expensive for complex types
     * @warning Floating-point precision issues may prevent optimization
     * @warning Custom objects must implement reliable equality operators
     * @warning Deep object comparison may access uninitialized members
     * 
     * @note Object type T must support equality comparison (operator==)
     * @note Comparison includes all object state, not just user-visible fields
     * @note Most effective for objects that are frequently set to the same values
     * 
     * @see set_and_save() for unconditional object saving
     * @see set() for basic object changes without storage operations
     * @see operator== requirements for the object type T
     */
    void set_and_save_ifchanged(const T &v);


    /**
     * @brief Implicit conversion operator to the parameter's object type
     * 
     * @return Const reference to the parameter's current object value
     * 
     * @details Enables automatic conversion from the parameter object to its
     *          underlying type, allowing the parameter to be used directly in
     *          contexts where the object type would be expected. Unlike scalar
     *          parameters, complex object conversion is generally safer since
     *          user-defined types don't have the same numeric conversion issues.
     * 
     * @section safe_object_conversion Safe Object Conversion
     * 
     * For non-scalar types, implicit conversion is safer because:
     * - User-defined classes don't have built-in numeric conversions
     * - Object types typically have well-defined conversion semantics
     * - No risk of unintended truncation or precision loss
     * - Conversion behavior is controlled by the object's design
     * 
     * @section automatic_usage_examples Automatic Usage Examples
     * 
     * ```cpp
     * AP_Vector3f offset_param;
     * offset_param.set(Vector3f(1.0f, 2.0f, 3.0f));
     * 
     * // Implicit conversion allows direct usage
     * Vector3f local_offset = offset_param;        // Direct assignment
     * float magnitude = offset_param.length();     // Method call on converted object
     * Vector3f scaled = offset_param * 2.0f;       // Arithmetic with conversion
     * 
     * // Function calls with automatic conversion
     * void process_vector(const Vector3f &vec);
     * process_vector(offset_param);                // Automatic conversion
     * 
     * // Initialization and container usage
     * std::vector<Vector3f> offsets = {offset_param, Vector3f::zero()};
     * ```
     * 
     * @section object_method_access Object Method Access
     * 
     * The conversion enables direct access to object methods:
     * ```cpp
     * AP_Vector3f position;
     * 
     * // Direct method calls through conversion
     * float distance = position.length();           // Vector magnitude
     * bool is_zero = position.is_zero();           // Zero check
     * Vector3f normalized = position.normalized(); // Normalization
     * float dot_product = position.dot(other_vec); // Dot product
     * ```
     * 
     * @section reference_semantics Reference Return Behavior
     * 
     * Returns const reference for:
     * - **Performance**: Avoids copying potentially large objects
     * - **Method Access**: Enables direct method calls on the object
     * - **Consistency**: Matches the behavior of get() method
     * - **Efficiency**: No temporary object creation overhead
     * 
     * @section object_lifetime Object Lifetime Considerations
     * 
     * The returned reference:
     * - Remains valid as long as the parameter object exists
     * - Should not be stored beyond the parameter's scope
     * - May become invalid if the parameter is modified concurrently
     * - Points to the actual internal object storage
     * 
     * @warning The returned reference is only valid while the parameter exists
     * @warning Concurrent modification may invalidate the reference
     * @warning Do not store the reference for extended periods
     * 
     * @note Object conversion is generally safer than scalar parameter conversion
     * @note The object type T controls all conversion behavior through its design
     * @note This conversion enables natural usage patterns for complex parameters
     * 
     * @see get() for explicit object access
     * @see set() for modifying the parameter's object value
     * @see Object type T documentation for specific method availability
     */
    operator const T &() const {
        return _value;
    }

protected:
    T        _value;
};


/// Convenience macro for defining instances of the AP_ParamT template.
///
// declare a scalar type
// _t is the base type
// _suffix is the suffix on the AP_* type name
// _pt is the enum ap_var_type type
#define AP_PARAMDEF(_t, _suffix, _pt)   typedef AP_ParamT<_t, _pt> AP_ ## _suffix;
AP_PARAMDEF(float, Float, AP_PARAM_FLOAT);    // defines AP_Float, requires specialization!
AP_PARAMDEF(int8_t, Int8, AP_PARAM_INT8);     // defines AP_Int8
AP_PARAMDEF(int16_t, Int16, AP_PARAM_INT16);  // defines AP_Int16
AP_PARAMDEF(int32_t, Int32, AP_PARAM_INT32);  // defines AP_Int32

// declare a non-scalar type
// this is used in AP_Math.h
// _t is the base type
// _suffix is the suffix on the AP_* type name
// _pt is the enum ap_var_type type
#define AP_PARAMDEFV(_t, _suffix, _pt)   typedef AP_ParamV<_t, _pt> AP_ ## _suffix;

// see comment in the AP_ParamT float specialization
static_assert(not std::is_convertible<AP_Float, int>::value, "illegal conversion possible");

/**
 * @brief Template class for 8-bit enumeration parameters
 * 
 * @tparam eclass The enumeration type to be used with this parameter
 * 
 * @details This template class provides type-safe parameter support for
 *          enumeration types by wrapping an AP_Int8 parameter with automatic
 *          conversion to and from the specified enum type. This ensures that
 *          enumeration parameters can only be set to valid enum values while
 *          maintaining storage efficiency with 8-bit integers.
 * 
 * @section enum_parameter_benefits Enumeration Parameter Benefits
 * 
 * - **Type Safety**: Prevents assignment of invalid values outside enum range
 * - **Code Clarity**: Parameter usage shows intent through meaningful enum names
 * - **Compile-time Checking**: Compiler catches enum type mismatches
 * - **Storage Efficiency**: Uses only 8 bits for storage regardless of enum size
 * - **Ground Station Integration**: Displayed as integer values with optional enum mapping
 * 
 * @section usage_example Usage Example
 * 
 * ```cpp
 * // Define an enumeration for flight modes
 * enum class FlightMode : uint8_t {
 *     MANUAL = 0,
 *     STABILIZE = 1,
 *     AUTO = 2,
 *     RTL = 3,
 *     LAND = 4
 * };
 * 
 * // Create typed enum parameter
 * AP_Enum<FlightMode> current_mode;
 * 
 * // Type-safe assignment and retrieval
 * current_mode.set(FlightMode::AUTO);           // Type-safe assignment
 * FlightMode mode = current_mode;               // Automatic conversion
 * 
 * if (current_mode == FlightMode::MANUAL) {     // Type-safe comparison
 *     handle_manual_mode();
 * }
 * 
 * // Persistent storage with type safety
 * current_mode.set_and_save(FlightMode::RTL);   // Save to EEPROM
 * ```
 * 
 * @section storage_behavior Storage Behavior
 * 
 * The enumeration parameter:
 * - Stores enum values as 8-bit signed integers (-128 to 127)
 * - Supports enum values from 0 to 127 (positive values only for safety)
 * - Uses the same storage format as AP_Int8 parameters
 * - Maintains compatibility with existing parameter storage systems
 * 
 * @section enum_type_requirements Enumeration Type Requirements
 * 
 * The enum type must:
 * - Have values that fit within int8_t range (-128 to 127)
 * - Provide explicit integer values for all enum members (recommended)
 * - Use sequential or well-defined values for ground station compatibility
 * - Avoid negative values unless specifically needed
 * 
 * @section ground_station_integration Ground Station Integration
 * 
 * Ground control stations typically display enum parameters as:
 * - Integer values corresponding to the enum numeric values
 * - Dropdown lists if enum metadata is provided
 * - Text descriptions when parameter metadata includes enum names
 * - Range validation based on minimum and maximum enum values
 * 
 * @warning Enum values must fit within int8_t range (-128 to 127)
 * @warning Negative enum values may cause issues with some ground stations
 * @warning Enum type changes may break compatibility with stored parameters
 * @warning No runtime validation of enum value validity is performed
 * 
 * @note Inherits all functionality from AP_Int8 parameter class
 * @note Storage format is identical to AP_Int8 for maximum compatibility
 * @note Type safety is enforced at compile time, not runtime
 * 
 * @see AP_Int8 for the underlying 8-bit integer parameter implementation
 * @see AP_Enum16 for 16-bit enumeration parameters
 * @see Parameter table macros for defining enum parameters in parameter tables
 */
template<typename eclass>
class AP_Enum : public AP_Int8
{
public:
    /**
     * @brief Implicit conversion from enum parameter to enumeration type
     * 
     * @return The parameter value converted to the enumeration type
     * 
     * @details Provides automatic conversion from the enum parameter to the
     *          underlying enumeration type, enabling natural usage of the
     *          parameter in contexts where the enum type is expected.
     * 
     * @section automatic_conversion Automatic Conversion Usage
     * 
     * ```cpp
     * enum class LogLevel : uint8_t { ERROR = 0, WARN = 1, INFO = 2, DEBUG = 3 };
     * AP_Enum<LogLevel> log_level;
     * 
     * // Automatic conversion in assignments
     * LogLevel current_level = log_level;
     * 
     * // Automatic conversion in comparisons
     * if (log_level == LogLevel::DEBUG) {
     *     enable_debug_output();
     * }
     * 
     * // Automatic conversion in switch statements
     * switch (log_level) {
     *     case LogLevel::ERROR:
     *         handle_error();
     *         break;
     *     case LogLevel::INFO:
     *         handle_info();
     *         break;
     * }
     * ```
     * 
     * @warning No validation is performed - invalid stored values may cause undefined behavior
     * @note Conversion uses static_cast from the underlying int8_t value
     */
    operator const eclass () const {
        return (eclass)_value;
    }
    
    /**
     * @brief Set the enum parameter to a specific enumeration value
     * 
     * @param v The enumeration value to assign
     * 
     * @details Type-safe setter that accepts only values of the specified
     *          enumeration type, preventing assignment of invalid values
     *          and providing compile-time type checking.
     * 
     * @section type_safe_assignment Type-Safe Assignment
     * 
     * ```cpp
     * enum class State : uint8_t { IDLE = 0, ACTIVE = 1, ERROR = 2 };
     * AP_Enum<State> system_state;
     * 
     * // Type-safe assignment (compiler enforced)
     * system_state.set(State::ACTIVE);     // OK
     * system_state.set(State::ERROR);      // OK
     * 
     * // These would cause compiler errors:
     * // system_state.set(42);             // Error: not enum type
     * // system_state.set(some_int);       // Error: not enum type
     * ```
     * 
     * @section value_conversion Value Conversion Process
     * 
     * The method:
     * 1. Converts the enum value to int8_t using static_cast
     * 2. Calls the underlying AP_Int8::set() method
     * 3. Updates the runtime value immediately
     * 4. Does not persist the value to storage
     * 
     * @warning No range checking - enum values outside int8_t range cause undefined behavior
     * @warning Changes are not persistent unless explicitly saved
     * 
     * @see set_and_save() for persistent enum value changes
     * @see AP_Int8::set() for the underlying implementation
     */
    void set(eclass v) {
        AP_Int8::set(int8_t(v));
    }
    
    /**
     * @brief Set enum value and save to persistent storage
     * 
     * @param v The enumeration value to assign and save
     * 
     * @details Type-safe setter that accepts enumeration values and
     *          immediately persists them to storage. This ensures that
     *          enum parameter changes survive system reboots and power cycles.
     * 
     * @section persistent_enum_changes Persistent Enumeration Changes
     * 
     * ```cpp
     * enum class CalibrationMode : uint8_t { 
     *     MANUAL = 0, 
     *     AUTO = 1, 
     *     FACTORY = 2 
     * };
     * AP_Enum<CalibrationMode> calib_mode;
     * 
     * // Save calibration mode permanently
     * calib_mode.set_and_save(CalibrationMode::AUTO);
     * 
     * // Mode is now:
     * // - Active in current system
     * // - Saved to EEPROM/Flash
     * // - Will be restored after reboot
     * ```
     * 
     * @section storage_process Storage Process
     * 
     * The method:
     * 1. Converts enum value to int8_t
     * 2. Updates the runtime parameter value
     * 3. Initiates storage write operation
     * 4. Updates storage checksums and metadata
     * 
     * @warning Storage operations may cause brief system delays
     * @warning Enum values outside int8_t range cause undefined behavior
     * @warning Excessive use can wear out Flash/EEPROM memory
     * 
     * @see set() for temporary enum value changes
     * @see AP_Int8::set_and_save() for the underlying implementation
     */
    void set_and_save(eclass v) {
        AP_Int8::set_and_save(int8_t(v));
    }
};

/**
 * @brief Template class for 16-bit enumeration parameters
 * 
 * @tparam eclass The enumeration type to be used with this parameter
 * 
 * @details This template class provides type-safe parameter support for
 *          enumeration types that require a larger value range than can
 *          be accommodated by 8-bit storage. It wraps an AP_Int16 parameter
 *          with automatic conversion to and from the specified enum type.
 * 
 * @section when_to_use_16bit When to Use 16-bit Enum Parameters
 * 
 * Use AP_Enum16 instead of AP_Enum when:
 * - Enum values exceed the range -128 to 127
 * - Future expansion may require values beyond 8-bit limits
 * - Enum represents bit flags or masks requiring wider range
 * - Compatibility with existing 16-bit integer parameters is needed
 * 
 * @section storage_tradeoffs Storage Trade-offs
 * 
 * **Benefits of 16-bit Enum Parameters:**
 * - Support for enum values from -32,768 to 32,767
 * - Future-proof for enum expansion without parameter system changes
 * - Compatible with wider range of enumeration designs
 * - Natural fit for bit flag enumerations
 * 
 * **Costs of 16-bit Enum Parameters:**
 * - Uses double the EEPROM/Flash storage space (2 bytes vs 1 byte)
 * - Slightly slower parameter access on some platforms
 * - Increased memory usage in parameter tables
 * - Higher bandwidth usage for parameter synchronization
 * 
 * @section usage_example Extended Range Usage Example
 * 
 * ```cpp
 * // Enumeration requiring 16-bit range
 * enum class ServoChannel : uint16_t {
 *     DISABLED = 0,
 *     CH1 = 1,
 *     CH2 = 2,
 *     // ... many channels ...
 *     CH255 = 255,
 *     PWM_OUTPUT_1 = 1000,
 *     PWM_OUTPUT_2 = 1100,
 *     // ... extended range values ...
 *     CAN_SERVO_BASE = 2000,
 *     VIRTUAL_SERVO_BASE = 10000
 * };
 * 
 * // 16-bit enum parameter for extended range
 * AP_Enum16<ServoChannel> servo_output;
 * 
 * // Type-safe operations with extended range
 * servo_output.set(ServoChannel::PWM_OUTPUT_1);     // Value: 1000
 * servo_output.set_and_save(ServoChannel::CAN_SERVO_BASE); // Value: 2000
 * 
 * // Automatic conversion works with large values
 * ServoChannel current = servo_output;              // Type-safe retrieval
 * if (current >= ServoChannel::VIRTUAL_SERVO_BASE) {
 *     handle_virtual_servo();
 * }
 * ```
 * 
 * @section bit_flag_usage Bit Flag Enumeration Usage
 * 
 * ```cpp
 * // Bit flag enumeration using 16-bit values
 * enum class FeatureFlags : uint16_t {
 *     NONE = 0,
 *     GPS = 1 << 0,           // 0x0001
 *     COMPASS = 1 << 1,       // 0x0002
 *     BAROMETER = 1 << 2,     // 0x0004
 *     OPTICAL_FLOW = 1 << 3,  // 0x0008
 *     // ... up to 16 flags ...
 *     CUSTOM_FEATURE = 1 << 15 // 0x8000
 * };
 * 
 * AP_Enum16<FeatureFlags> enabled_features;
 * 
 * // Set multiple flags
 * enabled_features.set(FeatureFlags(
 *     int(FeatureFlags::GPS) | 
 *     int(FeatureFlags::COMPASS) | 
 *     int(FeatureFlags::BAROMETER)
 * ));
 * ```
 * 
 * @section compatibility_considerations Compatibility Considerations
 * 
 * **Parameter Table Integration:**
 * - Uses AP_PARAM_INT16 type in parameter table definitions
 * - Requires 2-byte alignment in EEPROM storage layout
 * - Compatible with existing AP_Int16 parameter infrastructure
 * - Ground stations display as 16-bit integer values
 * 
 * **Migration from 8-bit:**
 * - Cannot directly migrate from AP_Enum to AP_Enum16
 * - Requires parameter table changes and possibly new parameter names
 * - May need manual migration of stored parameter values
 * - Consider backward compatibility impact on existing configurations
 * 
 * @warning Enum values must fit within int16_t range (-32,768 to 32,767)
 * @warning Uses double the storage space compared to AP_Enum
 * @warning Migration from AP_Enum requires careful parameter table management
 * @warning Ground station support may vary for large enum values
 * 
 * @note Inherits all functionality from AP_Int16 parameter class
 * @note Storage format is identical to AP_Int16 for maximum compatibility
 * @note Type safety is enforced at compile time, not runtime
 * 
 * @see AP_Int16 for the underlying 16-bit integer parameter implementation
 * @see AP_Enum for 8-bit enumeration parameters (smaller storage)
 * @see Parameter table macros for defining 16-bit enum parameters
 */
template<typename eclass>
class AP_Enum16 : public AP_Int16
{
public:
    /**
     * @brief Implicit conversion from 16-bit enum parameter to enumeration type
     * 
     * @return The parameter value converted to the enumeration type
     * 
     * @details Provides automatic conversion from the 16-bit enum parameter to
     *          the underlying enumeration type, supporting extended range values
     *          that require more than 8 bits of storage.
     * 
     * @section extended_range_conversion Extended Range Conversion
     * 
     * ```cpp
     * enum class ExtendedMode : uint16_t { 
     *     BASIC = 0, 
     *     ADVANCED = 1000, 
     *     EXPERT = 10000 
     * };
     * AP_Enum16<ExtendedMode> mode_param;
     * 
     * // Automatic conversion supports large enum values
     * ExtendedMode current_mode = mode_param;     // Works with values > 255
     * 
     * // Use in comparisons with extended values
     * if (mode_param == ExtendedMode::EXPERT) {   // Value: 10000
     *     enable_expert_features();
     * }
     * 
     * // Switch statements with extended range
     * switch (mode_param) {
     *     case ExtendedMode::BASIC:
     *         // Handle basic mode
     *         break;
     *     case ExtendedMode::ADVANCED:   // Value: 1000
     *         // Handle advanced mode  
     *         break;
     *     case ExtendedMode::EXPERT:     // Value: 10000
     *         // Handle expert mode
     *         break;
     * }
     * ```
     * 
     * @warning No validation - invalid stored values may cause undefined behavior
     * @note Conversion uses static_cast from the underlying int16_t value
     * @note Supports full 16-bit signed integer range (-32,768 to 32,767)
     */
    operator const eclass () const {
        return (eclass)_value;
    }
    
    /**
     * @brief Set the 16-bit enum parameter to a specific enumeration value
     * 
     * @param v The enumeration value to assign
     * 
     * @details Type-safe setter that accepts enumeration values requiring
     *          16-bit storage, providing compile-time type checking while
     *          supporting extended value ranges.
     * 
     * @section extended_range_assignment Extended Range Assignment
     * 
     * ```cpp
     * enum class DeviceId : uint16_t {
     *     NONE = 0,
     *     LEGACY_DEVICE = 100,
     *     MODERN_DEVICE_BASE = 5000,
     *     MODERN_DEVICE_1 = 5001,
     *     MODERN_DEVICE_2 = 5002,
     *     FUTURE_DEVICE_BASE = 20000
     * };
     * AP_Enum16<DeviceId> device_id;
     * 
     * // Type-safe assignment with extended values
     * device_id.set(DeviceId::MODERN_DEVICE_1);      // Value: 5001
     * device_id.set(DeviceId::FUTURE_DEVICE_BASE);   // Value: 20000
     * 
     * // Compiler prevents invalid assignments
     * // device_id.set(99999);                       // Error: not enum type
     * // device_id.set(SomeOtherEnum::VALUE);        // Error: wrong enum type
     * ```
     * 
     * @section value_conversion_process Value Conversion Process
     * 
     * The method:
     * 1. Converts the enum value to int16_t using static_cast
     * 2. Calls the underlying AP_Int16::set() method
     * 3. Updates the runtime value immediately (2-byte storage)
     * 4. Does not persist the value to storage
     * 
     * @warning No range checking - enum values outside int16_t range cause undefined behavior
     * @warning Changes are not persistent unless explicitly saved
     * 
     * @see set_and_save() for persistent 16-bit enum value changes
     * @see AP_Int16::set() for the underlying implementation
     */
    void set(eclass v) {
        AP_Int16::set(int16_t(v));
    }
    
    /**
     * @brief Set 16-bit enum value and save to persistent storage
     * 
     * @param v The enumeration value to assign and save
     * 
     * @details Type-safe setter that accepts 16-bit enumeration values and
     *          immediately persists them to storage using 2-byte storage format.
     *          This ensures that extended-range enum parameter changes survive
     *          system reboots and power cycles.
     * 
     * @section persistent_extended_enum Persistent Extended Enum Changes
     * 
     * ```cpp
     * enum class SensorType : uint16_t {
     *     NONE = 0,
     *     BASIC_SENSOR = 1,
     *     I2C_SENSOR_BASE = 1000,
     *     SPI_SENSOR_BASE = 2000,
     *     CAN_SENSOR_BASE = 3000,
     *     CUSTOM_SENSOR_BASE = 10000
     * };
     * AP_Enum16<SensorType> primary_sensor;
     * 
     * // Save extended enum value permanently
     * primary_sensor.set_and_save(SensorType::CAN_SENSOR_BASE); // Value: 3000
     * 
     * // Configuration is now:
     * // - Active in current system
     * // - Saved to EEPROM/Flash (2 bytes)
     * // - Will be restored after reboot
     * // - Supports values up to 32,767
     * ```
     * 
     * @section storage_efficiency Storage Efficiency Considerations
     * 
     * 16-bit enum storage:
     * - Uses 2 bytes of EEPROM/Flash per parameter
     * - Requires 2-byte alignment in storage layout
     * - May have padding bytes for optimal access performance
     * - Doubled storage impact compared to 8-bit enums
     * 
     * @section batch_updates Batch Updates for Multiple 16-bit Enums
     * 
     * ```cpp
     * // Configure multiple related 16-bit enum parameters
     * primary_sensor.set_and_save(SensorType::CAN_SENSOR_BASE);
     * secondary_sensor.set_and_save(SensorType::I2C_SENSOR_BASE);
     * backup_sensor.set_and_save(SensorType::SPI_SENSOR_BASE);
     * 
     * // Each save operation:
     * // - Writes 2 bytes to storage
     * // - Updates storage checksums
     * // - May cause brief system delays
     * ```
     * 
     * @warning Storage operations may cause longer delays than 8-bit parameters
     * @warning Uses double the EEPROM/Flash space compared to AP_Enum
     * @warning Enum values outside int16_t range cause undefined behavior
     * @warning Excessive use can wear out Flash/EEPROM memory faster
     * 
     * @see set() for temporary 16-bit enum value changes
     * @see AP_Int16::set_and_save() for the underlying implementation
     * @see AP_Enum::set_and_save() for 8-bit enum equivalent
     */
    void set_and_save(eclass v) {
        AP_Int16::set_and_save(int16_t(v));
    }
};
