/**
 * @file parameter_declaration.cpp
 * @brief Comprehensive examples demonstrating ArduPilot parameter declaration patterns
 * 
 * @details This file provides detailed examples showing proper usage of the ArduPilot
 *          parameter system (AP_Param) with comprehensive documentation of all major
 *          declaration patterns, macros, and best practices.
 * 
 * The examples progress from basic parameter declarations to advanced patterns
 * including nested groups, dynamic parameters, and vehicle-specific configurations.
 * Each example includes detailed explanations of the underlying mechanisms and
 * integration with the persistent storage system.
 * 
 * @author ArduPilot Development Team
 * @copyright 2009-2024 ArduPilot Team
 * @license GPL version 3 or later
 * 
 * @see libraries/AP_Param/AP_Param.h for the complete parameter system API
 * @see ArduCopter/Parameters.h for real-world vehicle parameter implementations
 * @see libraries/AP_Vehicle/Parameters.h for vehicle base class parameter patterns
 */

#include <AP_Param/AP_Param.h>

/**
 * @section basic_param_examples Basic Parameter Declaration Patterns
 * 
 * @brief Fundamental examples showing how to declare and organize parameters
 *        in ArduPilot modules using the AP_Param framework.
 */

/**
 * @example Basic Module Parameter Declaration
 * 
 * @brief Simple sensor module demonstrating basic parameter types and declaration patterns
 * 
 * @details This example shows the foundational pattern for adding parameters to any
 *          ArduPilot module. All parameter-enabled classes must follow this structure:
 *          1. Include parameter member variables using AP_Float, AP_Int*, etc.
 *          2. Declare a static const AP_Param::GroupInfo var_info[] table
 *          3. Use AP_GROUPINFO macros to define each parameter's properties
 *          4. Terminate the table with AP_GROUPEND
 * 
 * The parameter system automatically handles persistent storage in EEPROM,
 * MAVLink integration for ground station configuration, and runtime access.
 */
class BasicSensorModule {
public:
    /**
     * @brief Parameter table declaration - required for all parameter-enabled classes
     * 
     * @details This static array defines the parameter metadata used by the AP_Param
     *          system for storage, access, and MAVLink integration. The table must be
     *          accessible to AP_Param::setup_object_defaults() during system initialization.
     */
    static const AP_Param::GroupInfo var_info[];
    
    /**
     * @name Basic Parameter Types
     * @brief Fundamental parameter variable declarations using AP_Param templates
     * @{
     */
    
    /** @brief Floating-point measurement scaling factor (0.1 to 10.0) */
    AP_Float scale_factor;
    
    /** @brief Sensor enable/disable flag (0=disabled, 1=enabled) */
    AP_Int8 enable;
    
    /** @brief Maximum sensor range in centimeters (10 to 5000) */
    AP_Int16 max_range_cm;
    
    /** @brief Sensor update rate in milliseconds (1 to 1000) */
    AP_Int32 update_rate_ms;
    
    /** @brief Three-dimensional calibration offset vector */
    AP_Vector3f offset_vector;
    
    /** @} */
    
    /**
     * @brief Example initialization showing parameter default setup
     * 
     * @details Constructor or init() method should call AP_Param::setup_object_defaults()
     *          to initialize parameter default values from the var_info table.
     */
    void init() {
        // Initialize parameter defaults from var_info table
        AP_Param::setup_object_defaults(this, var_info);
    }
};

/**
 * @brief Parameter table definition for BasicSensorModule
 * 
 * @details Each AP_GROUPINFO entry creates a parameter with the following properties:
 *          - Parameter name: Visible to ground control stations via MAVLink
 *          - Index: Unique identifier within this group (0-62)
 *          - Class: The containing class type  
 *          - Element: The member variable name within the class
 *          - Default: The initial value loaded from EEPROM or used if not stored
 * 
 * @warning Parameter indices must remain constant once released to maintain
 *          EEPROM compatibility across firmware updates.
 */
const AP_Param::GroupInfo BasicSensorModule::var_info[] = {
    // @DisplayName: Scale Factor
    // @Description: Measurement scaling factor applied to raw sensor readings
    // @Range: 0.1 10.0
    // @Units: none
    // @User: Advanced
    AP_GROUPINFO("SCALE", 0, BasicSensorModule, scale_factor, 1.0f),
    
    // @DisplayName: Sensor Enable
    // @Description: Enable or disable sensor operation
    // @Values: 0:Disabled,1:Enabled  
    // @User: Standard
    AP_GROUPINFO("ENABLE", 1, BasicSensorModule, enable, 1),
    
    // @DisplayName: Maximum Range
    // @Description: Maximum detection range in centimeters
    // @Range: 10 5000
    // @Units: cm
    // @User: Advanced
    AP_GROUPINFO("RANGE_MAX", 2, BasicSensorModule, max_range_cm, 400),
    
    // @DisplayName: Update Rate
    // @Description: Sensor reading update rate in milliseconds
    // @Range: 1 1000
    // @Units: ms
    // @User: Advanced
    AP_GROUPINFO("UPDATE_MS", 3, BasicSensorModule, update_rate_ms, 100),
    
    // @DisplayName: Offset Vector
    // @Description: Three-dimensional calibration offset applied to measurements
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("OFFSET", 4, BasicSensorModule, offset_vector, 0.0f),
    
    /**
     * @brief Parameter table terminator - required to end all parameter tables
     * 
     * @details AP_GROUPEND marks the end of the parameter table and must be the
     *          final entry. The parameter system uses this to detect table boundaries.
     */
    AP_GROUPEND
};

/**
 * @section advanced_param_examples Advanced Parameter Declaration Patterns
 * 
 * @brief Complex parameter patterns including flags, frame types, and special behaviors
 */

/**
 * @example Advanced Control System with Parameter Flags
 * 
 * @brief Demonstrates advanced parameter features including flags, frame restrictions,
 *        and special parameter behaviors for different vehicle types and use cases.
 */
class AdvancedControlSystem {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /**
     * @name Advanced Parameter Examples
     * @brief Parameters demonstrating advanced AP_Param features and configurations
     * @{
     */
    
    /** @brief Standard control gain parameter */
    AP_Float control_gain;
    
    /** @brief Internal state parameter not visible to end users */
    AP_Float internal_state;
    
    /** @brief Parameter only visible for multicopter vehicles */
    AP_Float hover_throttle;
    
    /** @brief Parameter only visible for fixed-wing vehicles */
    AP_Float cruise_airspeed;
    
    /** @brief Hidden parameter for factory calibration data */
    AP_Vector3f factory_calibration;
    
    /** @brief Read-only parameter showing current system status */
    AP_Int8 system_status;
    
    /** @brief Parameter with dynamic default value */
    AP_Float adaptive_threshold;
    
    /** @brief Reference value for dynamic default calculation */
    float computed_default;
    
    /** @} */
};

/**
 * @brief Advanced parameter table demonstrating flag usage and frame restrictions
 * 
 * @details This table shows how to use parameter flags to control visibility,
 *          access, and behavior. Different macros provide varying levels of control
 *          over parameter characteristics.
 */
const AP_Param::GroupInfo AdvancedControlSystem::var_info[] = {
    // Standard parameter - visible to all users and vehicle types
    AP_GROUPINFO("GAIN", 0, AdvancedControlSystem, control_gain, 0.5f),
    
    /**
     * @brief Internal-use parameter with access restrictions
     * 
     * @details The AP_PARAM_FLAG_INTERNAL_USE_ONLY flag prevents end-users from
     *          modifying this parameter through ground control stations. It remains
     *          accessible to ArduPilot code for state management and diagnostics.
     */
    AP_GROUPINFO_FLAGS("INTERNAL", 1, AdvancedControlSystem, internal_state, 0.0f, 
                       AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    /**
     * @brief Vehicle-specific parameter visible only for multicopters
     * 
     * @details The AP_PARAM_FRAME_COPTER flag restricts this parameter's visibility
     *          to copter and multirotor vehicle types. This reduces parameter list
     *          clutter by hiding irrelevant settings.
     */
    AP_GROUPINFO_FRAME("HOVER_THR", 2, AdvancedControlSystem, hover_throttle, 0.5f,
                       AP_PARAM_FRAME_COPTER),
    
    /**
     * @brief Vehicle-specific parameter for fixed-wing aircraft only
     * 
     * @details Demonstrates frame type restrictions for parameters that only apply
     *          to specific vehicle configurations. Multiple frame types can be combined
     *          using bitwise OR operations.
     */
    AP_GROUPINFO_FRAME("CRUISE_SPD", 3, AdvancedControlSystem, cruise_airspeed, 15.0f,
                       AP_PARAM_FRAME_PLANE),
    
    /**
     * @brief Hidden parameter for factory data
     * 
     * @details The AP_PARAM_FLAG_HIDDEN flag completely hides this parameter from
     *          MAVLink parameter downloads, making it invisible to ground control stations
     *          while still allowing code access for calibration data storage.
     */
    AP_GROUPINFO_FLAGS("FACTORY_CAL", 4, AdvancedControlSystem, factory_calibration, 0.0f,
                       AP_PARAM_FLAG_HIDDEN),
    
    /**
     * @brief Combined flags example - internal use and frame-specific
     * 
     * @details Shows how to combine multiple flags using bitwise OR operations.
     *          This parameter is both internal-use-only AND restricted to copter frames.
     */
    AP_GROUPINFO_FLAGS_FRAME("STATUS", 5, AdvancedControlSystem, system_status, 0,
                             AP_PARAM_FLAG_INTERNAL_USE_ONLY, AP_PARAM_FRAME_COPTER),
    
    /**
     * @brief Parameter with dynamic default value
     * 
     * @details The AP_GROUPINFO_FLAGS_DEFAULT_POINTER macro allows the default value
     *          to be calculated at runtime from another class member. This is useful
     *          when defaults depend on hardware configuration or computed values.
     */
    AP_GROUPINFO_FLAGS_DEFAULT_POINTER("THRESHOLD", 6, AdvancedControlSystem, 
                                       adaptive_threshold, computed_default),
    
    AP_GROUPEND
};

/**
 * @section nested_param_examples Nested Parameter Group Examples
 * 
 * @brief Hierarchical parameter organization using subgroups and nested structures
 */

/**
 * @example Sensor Configuration Submodule  
 * 
 * @brief Reusable sensor parameter group for embedding in larger systems
 * 
 * @details This example shows how to create reusable parameter groups that can be
 *          embedded in multiple parent systems with different prefixes. This pattern
 *          promotes code reuse and consistent parameter organization.
 */
class SensorConfig {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /** @brief Sensor calibration scale factor */
    AP_Float scale;
    
    /** @brief Sensor measurement offset correction */
    AP_Float offset;
    
    /** @brief Sensor enable/disable control */
    AP_Int8 enable;
    
    /** @brief Sensor orientation rotation index */
    AP_Int8 orientation;
};

/**
 * @brief Reusable sensor parameter table
 * 
 * @details This parameter table can be included in multiple parent systems
 *          using AP_SUBGROUPINFO with different prefixes to create organized
 *          parameter hierarchies.
 */
const AP_Param::GroupInfo SensorConfig::var_info[] = {
    AP_GROUPINFO("SCALE", 0, SensorConfig, scale, 1.0f),
    AP_GROUPINFO("OFFSET", 1, SensorConfig, offset, 0.0f), 
    AP_GROUPINFO("ENABLE", 2, SensorConfig, enable, 1),
    AP_GROUPINFO("ORIENT", 3, SensorConfig, orientation, 0),
    AP_GROUPEND
};

/**
 * @example Multi-Sensor System with Subgroups
 * 
 * @brief Complex system demonstrating nested parameter groups and hierarchical organization
 * 
 * @details This example shows how to create organized parameter hierarchies by embedding
 *          multiple sensor configurations with descriptive prefixes. The resulting parameter
 *          names clearly indicate their purpose and grouping.
 */
class MultiSensorSystem {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /**
     * @name System-Level Parameters
     * @brief Top-level configuration parameters for the overall system
     * @{
     */
    
    /** @brief Overall system enable/disable control */
    AP_Int8 system_enable;
    
    /** @brief System update rate in Hz */
    AP_Float update_rate;
    
    /** @} */
    
    /**
     * @name Embedded Sensor Configurations
     * @brief Individual sensor parameter groups with organized naming
     * @{
     */
    
    /** @brief Primary sensor configuration parameters */
    SensorConfig primary_sensor;
    
    /** @brief Backup sensor configuration parameters */  
    SensorConfig backup_sensor;
    
    /** @brief External sensor configuration parameters */
    SensorConfig external_sensor;
    
    /** @} */
};

/**
 * @brief Hierarchical parameter table using subgroups
 * 
 * @details This table demonstrates how AP_SUBGROUPINFO creates parameter hierarchies
 *          by embedding other parameter tables with descriptive prefixes. The resulting
 *          parameter names clearly show the organizational structure:
 *          - Primary sensor: PRI_SCALE, PRI_OFFSET, PRI_ENABLE, PRI_ORIENT
 *          - Backup sensor: BAK_SCALE, BAK_OFFSET, BAK_ENABLE, BAK_ORIENT  
 *          - External sensor: EXT_SCALE, EXT_OFFSET, EXT_ENABLE, EXT_ORIENT
 */
const AP_Param::GroupInfo MultiSensorSystem::var_info[] = {
    // System-level parameters
    AP_GROUPINFO("SYS_ENABLE", 0, MultiSensorSystem, system_enable, 1),
    AP_GROUPINFO("SYS_RATE", 1, MultiSensorSystem, update_rate, 50.0f),
    
    /**
     * @brief Primary sensor parameter subgroup
     * 
     * @details Creates parameters with "PRI_" prefix: PRI_SCALE, PRI_OFFSET, etc.
     *          The AP_SUBGROUPINFO macro takes:
     *          - element: The member variable containing the subgroup
     *          - name: The prefix added to all subgroup parameter names
     *          - idx: The unique index for this subgroup (must be unique within parent)
     *          - thisclazz: The parent class containing the element
     *          - elclazz: The subgroup class type with its own var_info table
     */
    AP_SUBGROUPINFO(primary_sensor, "PRI_", 2, MultiSensorSystem, SensorConfig),
    
    /** @brief Backup sensor parameter subgroup with "BAK_" prefix */
    AP_SUBGROUPINFO(backup_sensor, "BAK_", 3, MultiSensorSystem, SensorConfig),
    
    /** @brief External sensor parameter subgroup with "EXT_" prefix */
    AP_SUBGROUPINFO(external_sensor, "EXT_", 4, MultiSensorSystem, SensorConfig),
    
    AP_GROUPEND
};

/**
 * @section pointer_param_examples Dynamic and Pointer Parameter Examples
 * 
 * @brief Advanced patterns for dynamically allocated objects and optional components
 */

/**
 * @example Optional Hardware Module
 * 
 * @brief Demonstrates parameters for dynamically allocated or optional hardware components
 * 
 * @details This pattern is used when hardware modules may or may not be present,
 *          or when objects are created dynamically at runtime. The parameter system
 *          safely handles null pointers and only provides parameter access when
 *          the pointed object is valid.
 */
class OptionalHardware {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /** @brief Hardware-specific calibration value */
    AP_Float calibration;
    
    /** @brief Hardware enable control */
    AP_Int8 enable;
    
    /** @brief Hardware operational mode */
    AP_Int8 mode;
};

const AP_Param::GroupInfo OptionalHardware::var_info[] = {
    AP_GROUPINFO("CALIBRATION", 0, OptionalHardware, calibration, 1.0f),
    AP_GROUPINFO("ENABLE", 1, OptionalHardware, enable, 0),
    AP_GROUPINFO("MODE", 2, OptionalHardware, mode, 1),
    AP_GROUPEND
};

/**
 * @example System with Optional Components
 * 
 * @brief Main system incorporating optional hardware via pointer parameters
 */
class SystemWithOptionalHardware {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /** @brief Main system enable control */
    AP_Int8 main_enable;
    
    /**
     * @brief Pointer to optional hardware configuration
     * 
     * @details This pointer may be null if the hardware is not detected or
     *          not configured. The parameter system safely handles null pointers
     *          and only provides parameter access when the object exists.
     */
    OptionalHardware* optional_hw;
    
    /**
     * @brief Constructor initializes pointer to null
     * 
     * @details Optional hardware is detected and allocated during system
     *          initialization if present. Parameters are only accessible
     *          after successful hardware detection and object creation.
     */
    SystemWithOptionalHardware() : optional_hw(nullptr) {}
    
    /**
     * @brief Initialize optional hardware if detected
     * 
     * @details Example hardware detection and dynamic object creation.
     *          Parameters become accessible only after this point.
     */
    void detect_hardware() {
        if (hardware_detected()) {
            optional_hw = new OptionalHardware();
            // Parameters now accessible via OPT_CALIBRATION, OPT_ENABLE, OPT_MODE
        }
    }
    
private:
    bool hardware_detected() { 
        // Hardware detection logic
        return false; // Placeholder
    }
};

/**
 * @brief Parameter table with pointer subgroup
 * 
 * @details The AP_SUBGROUPPTR macro creates a parameter subgroup from a dynamically
 *          allocated object. Parameter access is only possible when the pointer is valid.
 *          If the pointer is null, the parameters are not accessible.
 */
const AP_Param::GroupInfo SystemWithOptionalHardware::var_info[] = {
    AP_GROUPINFO("MAIN_EN", 0, SystemWithOptionalHardware, main_enable, 1),
    
    /**
     * @brief Pointer-based parameter subgroup for optional hardware
     * 
     * @details Creates parameters with "OPT_" prefix that are only accessible
     *          when optional_hw pointer is valid. The parameter system automatically
     *          handles null pointer cases safely.
     */
    AP_SUBGROUPPTR(optional_hw, "OPT_", 1, SystemWithOptionalHardware, OptionalHardware),
    
    AP_GROUPEND
};

/**
 * @section inheritance_param_examples Parameter Inheritance and Extension Examples
 * 
 * @brief Advanced patterns for parameter inheritance and table extensions
 */

/**
 * @example Base System Class
 * 
 * @brief Base class defining common parameters shared across derived systems
 */
class BaseSystem {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /** @brief Common system identification number */
    AP_Int8 system_id;
    
    /** @brief Common enable/disable control */
    AP_Int8 enable;
    
    /** @brief Common update rate setting */
    AP_Float update_rate;
};

const AP_Param::GroupInfo BaseSystem::var_info[] = {
    AP_GROUPINFO("ID", 0, BaseSystem, system_id, 1),
    AP_GROUPINFO("ENABLE", 1, BaseSystem, enable, 1),
    AP_GROUPINFO("RATE", 2, BaseSystem, update_rate, 10.0f),
    AP_GROUPEND
};

/**
 * @example Extended System with Additional Parameters
 * 
 * @brief Derived system that extends base parameters with additional functionality
 * 
 * @details This example shows how to use AP_SUBGROUPEXTENSION to add additional
 *          parameter tables to the same class, useful when parameter count exceeds
 *          the 63-parameter limit or when logical grouping is desired.
 */
class ExtendedSystem : public BaseSystem {
public:
    static const AP_Param::GroupInfo var_info[];
    static const AP_Param::GroupInfo var_info_advanced[];
    
    /**
     * @name Extended Basic Parameters
     * @brief Additional parameters in the main parameter table
     * @{
     */
    
    /** @brief Extended system specific setting */
    AP_Float extended_setting;
    
    /** @brief Extended operational mode */
    AP_Int8 extended_mode;
    
    /** @} */
    
    /**
     * @name Advanced Parameters
     * @brief Parameters in the secondary advanced table
     * @{
     */
    
    /** @brief Advanced configuration option */
    AP_Float advanced_config;
    
    /** @brief Advanced calibration value */
    AP_Vector3f advanced_calibration;
    
    /** @} */
};

/**
 * @brief Main parameter table with inheritance and extension
 * 
 * @details This table demonstrates two advanced parameter patterns:
 *          1. AP_NESTEDGROUPINFO includes base class parameters directly
 *          2. AP_SUBGROUPEXTENSION adds an additional parameter table
 */
const AP_Param::GroupInfo ExtendedSystem::var_info[] = {
    /**
     * @brief Include base class parameters directly
     * 
     * @details AP_NESTEDGROUPINFO includes all parameters from BaseSystem::var_info
     *          directly in this table without any prefix. The parameters appear as
     *          if they were defined directly in ExtendedSystem.
     */
    AP_NESTEDGROUPINFO(BaseSystem, 0),
    
    // Extended system specific parameters
    AP_GROUPINFO("EXT_SETTING", 1, ExtendedSystem, extended_setting, 5.0f),
    AP_GROUPINFO("EXT_MODE", 2, ExtendedSystem, extended_mode, 2),
    
    /**
     * @brief Reference to additional parameter table
     * 
     * @details AP_SUBGROUPEXTENSION adds a second parameter table for the same
     *          class with a prefix. This allows breaking large parameter sets
     *          into logical groups or exceeding the 63-parameter table limit.
     */
    AP_SUBGROUPEXTENSION("ADV_", 3, ExtendedSystem, var_info_advanced),
    
    AP_GROUPEND
};

/**
 * @brief Additional parameter table for advanced settings
 * 
 * @details This secondary table contains advanced parameters with the "ADV_" prefix.
 *          Parameters in this table are still part of the same ExtendedSystem object
 *          but are organized separately for clarity and to avoid table size limits.
 */
const AP_Param::GroupInfo ExtendedSystem::var_info_advanced[] = {
    AP_GROUPINFO("CONFIG", 0, ExtendedSystem, advanced_config, 100.0f),
    AP_GROUPINFO("CALIBRATION", 1, ExtendedSystem, advanced_calibration, 0.0f),
    AP_GROUPEND
};

/**
 * @section vehicle_param_examples Vehicle-Specific Parameter Patterns
 * 
 * @brief Examples showing vehicle-level parameter declaration patterns used in ArduPilot
 */

/**
 * @example Vehicle Parameter Structure
 * 
 * @brief Demonstrates the vehicle-level parameter patterns used in ArduCopter, ArduPlane, etc.
 * 
 * @details This example shows the high-level parameter organization used in actual
 *          ArduPilot vehicle implementations. Vehicle classes use special macros
 *          (GSCALAR, GGROUP, GOBJECT) that integrate with the global parameter system.
 */

// Forward declarations for vehicle parameter example
class MockInertialSensor { public: static const AP_Param::GroupInfo var_info[]; };
class MockGPS { public: static const AP_Param::GroupInfo var_info[]; };
class MockMotors { public: static const AP_Param::GroupInfo var_info[]; };

// Mock var_info tables for the example
const AP_Param::GroupInfo MockInertialSensor::var_info[] = { AP_GROUPEND };
const AP_Param::GroupInfo MockGPS::var_info[] = { AP_GROUPEND };
const AP_Param::GroupInfo MockMotors::var_info[] = { AP_GROUPEND };

/**
 * @brief Mock vehicle parameter enumeration
 * 
 * @details Vehicle parameter systems use enumerated keys (k_param_*) to identify
 *          parameters in EEPROM storage. These keys must remain constant across
 *          firmware versions to maintain parameter persistence.
 */
namespace MockVehicleParams {
    enum {
        k_param_format_version = 0,
        k_param_software_type = 1,
        k_param_ins = 2,
        k_param_gps = 3,
        k_param_motors = 4,
        k_param_pilot_speed_up = 5,
        k_param_angle_max = 6,
        k_param_vehicle = 100
    };
}

/**
 * @brief Mock vehicle parameters structure
 * 
 * @details This structure represents the organization used in actual ArduPilot
 *          vehicles, with separate sections for basic parameters (g) and 
 *          auxiliary parameters (aparm), plus direct object references.
 */
struct MockVehicleParameters {
    /**
     * @name Basic Vehicle Parameters (g group)
     * @brief Fundamental vehicle configuration parameters stored as a group
     * @{
     */
    struct {
        AP_Float pilot_speed_up;
        AP_Int16 angle_max;
    } g;
    
    /**
     * @name Auxiliary Parameters (aparm group)  
     * @brief Additional vehicle parameters in separate group for organization
     * @{
     */
    struct {
        AP_Int8 software_type;
    } aparm;
    
    /** @} */
    
    /**
     * @name Subsystem Objects
     * @brief Major subsystem objects with their own parameter tables
     * @{
     */
    
    MockInertialSensor ins;
    MockGPS gps;
    MockMotors* motors;  // Pointer to dynamically allocated motors object
    
    /** @} */
};

// Mock vehicle instance for parameter table definition
static MockVehicleParameters mock_vehicle;

// Define the vehicle name macro used by vehicle parameter macros
#define AP_PARAM_VEHICLE_NAME mock_vehicle

/**
 * @brief Vehicle-level parameter table using vehicle-specific macros
 * 
 * @details This example shows the parameter table structure used in actual
 *          ArduPilot vehicles. The vehicle-specific macros (GSCALAR, GGROUP, GOBJECT)
 *          provide additional functionality for top-level parameter management.
 * 
 * These macros automatically handle:
 * - Integration with the global parameter enumeration system
 * - Proper addressing for vehicle-level parameter storage
 * - MAVLink parameter protocol integration
 * - Parameter migration and versioning support
 */
const AP_Param::Info mock_vehicle_parameters[] = {
    /**
     * @brief Basic scalar parameter using GSCALAR
     * 
     * @details GSCALAR creates a parameter entry for basic types in the g structure.
     *          The macro automatically handles the vehicle parameter addressing
     *          and integrates with the enumerated parameter key system.
     */
    GSCALAR(pilot_speed_up, "PILOT_SPEED_UP", 250.0f),
    GSCALAR(angle_max, "ANGLE_MAX", 4500),
    
    /**
     * @brief Auxiliary parameter using ASCALAR  
     * 
     * @details ASCALAR creates parameters for the aparm (auxiliary parameters) group,
     *          providing separate organization for different parameter categories.
     */
    ASCALAR(software_type, "SYSID_SW_TYPE", 1),
    
    /**
     * @brief Subsystem object parameter group using GOBJECT
     * 
     * @details GOBJECT includes an entire subsystem's parameter table as a group
     *          in the vehicle parameter system. The subsystem's parameters become
     *          accessible through the vehicle's global parameter interface.
     */
    GOBJECT(ins, "INS", MockInertialSensor),
    GOBJECT(gps, "GPS", MockGPS),
    
    /**
     * @brief Dynamic object parameter group using GOBJECTPTR
     * 
     * @details GOBJECTPTR handles dynamically allocated subsystem objects.
     *          Parameters are only accessible when the pointer is valid.
     */
    GOBJECTPTR(motors, "MOT", MockMotors),
    
    /**
     * @brief Vehicle base class parameter inclusion
     * 
     * @details PARAM_VEHICLE_INFO includes the base AP_Vehicle parameter table,
     *          providing common vehicle parameters shared across all vehicle types.
     */
    PARAM_VEHICLE_INFO,
    
    /**
     * @brief Parameter table terminator for vehicle tables
     * 
     * @details AP_VAREND terminates vehicle-level parameter tables and must be
     *          the final entry in any vehicle parameter table definition.
     */
    AP_VAREND
};

/**
 * @section dynamic_param_examples Dynamic Parameter Examples for Scripting
 * 
 * @brief Advanced patterns for runtime parameter creation and scripting integration
 */

#if AP_SCRIPTING_ENABLED

/**
 * @example Dynamic Parameter Creation for Scripting
 * 
 * @brief Demonstrates dynamic parameter creation for Lua scripting integration
 * 
 * @details ArduPilot supports dynamic parameter creation at runtime to enable
 *          Lua scripts to create custom parameters. This advanced feature allows
 *          scripts to define their own persistent configuration parameters.
 */
class ScriptingParameterExample {
public:
    /**
     * @brief Example of dynamic parameter table creation
     * 
     * @details This function demonstrates how to create parameter tables dynamically
     *          for scripting integration. The created tables are managed by the
     *          AP_Param system and persist across power cycles.
     */
    static bool create_dynamic_parameters() {
        // Dynamic parameter table for script-created parameters
        static AP_Param::GroupInfo script_var_info[] = {
            AP_GROUPINFO("SCRIPT_PARAM1", 0, ScriptingParameterExample, script_param1, 10.0f),
            AP_GROUPINFO("SCRIPT_PARAM2", 1, ScriptingParameterExample, script_param2, 20),
            AP_GROUPEND
        };
        
        // Register dynamic parameter table with base key
        uint16_t dynamic_key = AP_PARAM_DYNAMIC_KEY_BASE + 1;
        return AP_Param::add_dynamic_table(script_var_info, dynamic_key, "SCRIPT_");
    }
    
private:
    /** @brief Script-created floating point parameter */
    static AP_Float script_param1;
    
    /** @brief Script-created integer parameter */  
    static AP_Int16 script_param2;
};

// Static member definitions for dynamic parameters
AP_Float ScriptingParameterExample::script_param1;
AP_Int16 ScriptingParameterExample::script_param2;

#endif // AP_SCRIPTING_ENABLED

/**
 * @section best_practices Parameter Declaration Best Practices
 * 
 * @brief Guidelines and recommendations for effective parameter system usage
 */

/**
 * @class ParameterBestPractices
 * @brief Comprehensive guide to parameter system best practices and common patterns
 * 
 * @details This class demonstrates best practices for parameter declaration,
 *          organization, and usage in ArduPilot modules. Following these patterns
 *          ensures consistent behavior, maintainability, and integration.
 */
class ParameterBestPractices {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /**
     * @section naming_conventions Parameter Naming Conventions
     * 
     * @brief Recommended naming patterns for consistent parameter organization
     * 
     * @details ArduPilot uses consistent naming conventions for parameters:
     * - Use ALL_CAPS with underscores for separation
     * - Keep names concise but descriptive (8-16 characters ideal)
     * - Use common abbreviations: EN/ENABLE, MAX/MIN, THR/THROTTLE
     * - Group related parameters with common prefixes
     * - Avoid special characters except underscore
     */
    
    /** @brief System enable with standard naming pattern */
    AP_Int8 system_enable;
    
    /** @brief Maximum value parameter with standard abbreviation */
    AP_Float speed_max;
    
    /** @brief Minimum value parameter following max/min pattern */
    AP_Float speed_min;
    
    /** @brief Throttle parameter with standard abbreviation */
    AP_Float thr_hover;
    
    /**
     * @section parameter_ranges Parameter Range and Validation
     * 
     * @brief Proper parameter range definition and validation practices
     * 
     * @details Always define appropriate ranges and defaults for parameters:
     * - Use physically meaningful ranges (e.g., angles 0-360 degrees)
     * - Provide safe default values that work in most conditions  
     * - Document units clearly in parameter metadata
     * - Consider failure modes when setting ranges
     */
    
    /** @brief Angle parameter with appropriate range (0-360 degrees) */
    AP_Float heading_angle;
    
    /** @brief Rate parameter with physical limits (0-100 Hz) */
    AP_Float update_rate_hz;
    
    /** @brief Normalized parameter with 0-1 range */
    AP_Float gain_normalized;
    
    /**
     * @section parameter_organization Parameter Organization Guidelines
     * 
     * @brief Recommended approaches for organizing parameter tables
     * 
     * @details Organize parameters logically:
     * - Group related parameters together in the table
     * - Use consistent index spacing (gaps of 1 or 5)
     * - Reserve index ranges for future expansion
     * - Keep critical parameters at low indices
     * - Document parameter relationships in comments
     */
    
    /** @brief Core system parameters (indices 0-9) */
    AP_Int8 core_enable;
    AP_Float core_rate;
    
    /** @brief Sensor parameters (indices 10-19) */
    AP_Float sensor_scale;
    AP_Float sensor_offset;
    
    /** @brief Control parameters (indices 20-29) */
    AP_Float control_p_gain;
    AP_Float control_i_gain;
    AP_Float control_d_gain;
    
    /**
     * @section error_handling Parameter Error Handling
     * 
     * @brief Robust parameter validation and error handling practices
     * 
     * @details Implement parameter validation in your code:
     * - Check parameter ranges at runtime
     * - Provide fallback behavior for invalid values
     * - Log parameter validation errors
     * - Use constrain_float() and similar functions
     * - Validate parameter combinations for consistency
     */
    
    /** @brief Parameter requiring runtime validation */
    AP_Float validated_parameter;
    
    /**
     * @brief Example parameter validation function
     * 
     * @details Demonstrates proper parameter validation with range checking,
     *          constraining, and error reporting for robust operation.
     */
    void validate_parameters() {
        // Constrain parameter to valid range
        validated_parameter.set(constrain_float(validated_parameter, 0.0f, 100.0f));
        
        // Check for invalid combinations
        if (system_enable && speed_max <= speed_min) {
            // Log error and provide fallback behavior
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid speed range, using defaults");
            speed_max.set(20.0f);
            speed_min.set(5.0f);
        }
        
        // Validate physical constraints
        if (update_rate_hz > 100.0f || update_rate_hz < 1.0f) {
            update_rate_hz.set(constrain_float(update_rate_hz, 1.0f, 100.0f));
        }
    }
};

/**
 * @brief Best practices parameter table with comprehensive documentation
 * 
 * @details This table demonstrates all recommended practices for parameter
 *          declaration including proper indexing, documentation, defaults,
 *          and organization. Use this as a template for new parameter tables.
 */
const AP_Param::GroupInfo ParameterBestPractices::var_info[] = {
    // Core system parameters (0-9) - most critical, never change indices
    // @DisplayName: System Enable
    // @Description: Enable or disable the entire system
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("SYS_ENABLE", 0, ParameterBestPractices, system_enable, 1),
    
    // @DisplayName: Maximum Speed  
    // @Description: Maximum operational speed limit
    // @Range: 1.0 50.0
    // @Units: m/s
    // @User: Standard
    AP_GROUPINFO("SPEED_MAX", 1, ParameterBestPractices, speed_max, 15.0f),
    
    // @DisplayName: Minimum Speed
    // @Description: Minimum operational speed threshold  
    // @Range: 0.1 10.0
    // @Units: m/s
    // @User: Standard
    AP_GROUPINFO("SPEED_MIN", 2, ParameterBestPractices, speed_min, 2.0f),
    
    // @DisplayName: Hover Throttle
    // @Description: Throttle required for hover in multicopters
    // @Range: 0.0 1.0
    // @Units: %/100
    // @User: Standard
    AP_GROUPINFO("THR_HOVER", 3, ParameterBestPractices, thr_hover, 0.5f),
    
    // Leave indices 4-9 reserved for future core parameters
    
    // Sensor parameters (10-19) - sensor-related settings
    // @DisplayName: Sensor Scale
    // @Description: Scaling factor applied to sensor readings
    // @Range: 0.1 10.0
    // @User: Advanced
    AP_GROUPINFO("SENS_SCALE", 10, ParameterBestPractices, sensor_scale, 1.0f),
    
    // @DisplayName: Sensor Offset
    // @Description: Offset correction for sensor readings
    // @Range: -100.0 100.0
    // @User: Advanced  
    AP_GROUPINFO("SENS_OFFSET", 11, ParameterBestPractices, sensor_offset, 0.0f),
    
    // Control parameters (20-29) - control system settings
    // @DisplayName: Proportional Gain
    // @Description: Proportional gain for control loop
    // @Range: 0.0 10.0
    // @User: Advanced
    AP_GROUPINFO("CTRL_P", 20, ParameterBestPractices, control_p_gain, 1.0f),
    
    // @DisplayName: Integral Gain
    // @Description: Integral gain for control loop
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("CTRL_I", 21, ParameterBestPractices, control_i_gain, 0.1f),
    
    // @DisplayName: Derivative Gain
    // @Description: Derivative gain for control loop
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("CTRL_D", 22, ParameterBestPractices, control_d_gain, 0.01f),
    
    // Additional parameters with proper spacing and organization
    AP_GROUPINFO("HEADING", 30, ParameterBestPractices, heading_angle, 0.0f),
    AP_GROUPINFO("RATE_HZ", 31, ParameterBestPractices, update_rate_hz, 50.0f),
    AP_GROUPINFO("GAIN_NORM", 32, ParameterBestPractices, gain_normalized, 0.5f),
    AP_GROUPINFO("VALIDATED", 40, ParameterBestPractices, validated_parameter, 10.0f),
    
    /**
     * @brief Always end parameter tables with AP_GROUPEND
     * 
     * @details The AP_GROUPEND macro is required to terminate every parameter table.
     *          The parameter system uses this sentinel value to detect table boundaries
     *          during initialization and parameter enumeration.
     */
    AP_GROUPEND
};

/**
 * @section integration_examples Integration Examples
 * 
 * @brief Complete examples showing parameter system integration in ArduPilot modules
 */

/**
 * @example Complete Module Integration
 * 
 * @brief End-to-end example showing complete parameter system integration
 * 
 * @details This example demonstrates the complete lifecycle of parameter
 *          integration in an ArduPilot module, from declaration through
 *          initialization, runtime usage, and persistence.
 */
class CompleteModuleExample {
public:
    static const AP_Param::GroupInfo var_info[];
    
    /** @brief Module configuration parameters */
    AP_Int8 enable;
    AP_Float update_rate;
    AP_Float threshold;
    AP_Vector3f calibration;
    
    /**
     * @brief Constructor - minimal initialization
     * 
     * @details The constructor should perform minimal initialization.
     *          Parameter setup occurs later during system initialization.
     */
    CompleteModuleExample() : initialized(false) {}
    
    /**
     * @brief Initialize module with parameter defaults
     * 
     * @details This function should be called during system initialization
     *          to set up parameter defaults and perform initial configuration.
     *          Call this after AP_Param::setup() completes.
     */
    void init() {
        if (initialized) return;
        
        // Set up parameter defaults from var_info table
        AP_Param::setup_object_defaults(this, var_info);
        
        // Validate parameter values after loading
        validate_parameters();
        
        // Perform initialization based on parameter values
        if (enable) {
            configure_module();
        }
        
        initialized = true;
    }
    
    /**
     * @brief Main module update function
     * 
     * @details Called periodically by the scheduler. Demonstrates runtime
     *          parameter usage and dynamic parameter checking.
     */
    void update() {
        if (!initialized || !enable) {
            return;
        }
        
        // Use parameters in runtime calculations
        float dt = 1.0f / update_rate;
        
        // Check for parameter changes (parameters can be modified via GCS)
        if (check_parameter_changes()) {
            reconfigure_module();
        }
        
        // Perform module-specific processing using parameter values
        process_data(dt);
    }
    
    /**
     * @brief Get module status for telemetry
     * 
     * @details Example of exposing module state that may be useful for
     *          ground control station display or logging.
     */
    bool get_status(float& current_threshold, bool& is_enabled) const {
        if (!initialized) return false;
        
        current_threshold = threshold;
        is_enabled = enable;
        return true;
    }
    
private:
    bool initialized;
    uint32_t last_param_check_ms;
    
    /**
     * @brief Validate parameter values and apply constraints
     * 
     * @details Called during initialization and whenever parameters change.
     *          Ensures parameter values are within valid ranges and consistent.
     */
    void validate_parameters() {
        // Constrain parameters to valid ranges
        update_rate.set(constrain_float(update_rate, 1.0f, 100.0f));
        threshold.set(constrain_float(threshold, 0.1f, 1000.0f));
        
        // Validate parameter combinations
        if (enable && threshold < 1.0f) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Module threshold too low, adjusting");
            threshold.set(1.0f);
        }
    }
    
    /**
     * @brief Check for parameter changes from ground control station
     * 
     * @details Periodically check if parameters have been modified via
     *          MAVLink from a ground control station and respond appropriately.
     */
    bool check_parameter_changes() {
        uint32_t now_ms = AP_HAL::millis();
        if (now_ms - last_param_check_ms < 1000) {
            return false; // Check only once per second
        }
        last_param_check_ms = now_ms;
        
        // In a real implementation, you might track parameter change flags
        // or compare current values to cached previous values
        return false; // Placeholder
    }
    
    /** @brief Configure module based on current parameter values */
    void configure_module() {
        // Module-specific configuration using parameter values
    }
    
    /** @brief Reconfigure module when parameters change */
    void reconfigure_module() {
        validate_parameters();
        configure_module();
    }
    
    /** @brief Process data using current parameter values */
    void process_data(float dt) {
        // Module-specific processing using parameters
        (void)dt; // Suppress unused parameter warning
    }
};

/**
 * @brief Complete module parameter table
 * 
 * @details Production-quality parameter table with comprehensive metadata
 *          following all ArduPilot conventions for parameter documentation.
 */
const AP_Param::GroupInfo CompleteModuleExample::var_info[] = {
    // @DisplayName: Module Enable
    // @Description: Enable or disable module operation
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    // @RebootRequired: False
    AP_GROUPINFO("ENABLE", 0, CompleteModuleExample, enable, 0),
    
    // @DisplayName: Update Rate
    // @Description: Module update rate in Hz
    // @Range: 1 100
    // @Units: Hz
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("RATE", 1, CompleteModuleExample, update_rate, 10.0f),
    
    // @DisplayName: Detection Threshold
    // @Description: Threshold value for module detection algorithms
    // @Range: 0.1 1000.0
    // @Units: m
    // @User: Advanced  
    // @RebootRequired: False
    AP_GROUPINFO("THRESH", 2, CompleteModuleExample, threshold, 5.0f),
    
    // @DisplayName: Calibration Vector
    // @Description: Three-axis calibration offset vector
    // @Units: m
    // @User: Advanced
    // @RebootRequired: False
    AP_GROUPINFO("CAL", 3, CompleteModuleExample, calibration, 0.0f),
    
    AP_GROUPEND
};

/**
 * @section summary Parameter Declaration Summary
 * 
 * @brief Quick reference guide for parameter declaration patterns
 * 
 * @details This summary provides a quick reference for the most common
 *          parameter declaration patterns used in ArduPilot:
 * 
 * **Basic Parameter Declaration:**
 * ```cpp
 * class MyClass {
 * public:
 *     static const AP_Param::GroupInfo var_info[];
 *     AP_Float my_param;
 * };
 * 
 * const AP_Param::GroupInfo MyClass::var_info[] = {
 *     AP_GROUPINFO("MY_PARAM", 0, MyClass, my_param, 1.0f),
 *     AP_GROUPEND
 * };
 * ```
 * 
 * **Parameter with Flags:**
 * ```cpp
 * AP_GROUPINFO_FLAGS("INTERNAL", 1, MyClass, internal_param, 0.0f, 
 *                    AP_PARAM_FLAG_INTERNAL_USE_ONLY),
 * ```
 * 
 * **Vehicle-Specific Parameter:**
 * ```cpp
 * AP_GROUPINFO_FRAME("COPTER_PARAM", 2, MyClass, copter_param, 5.0f,
 *                    AP_PARAM_FRAME_COPTER),
 * ```
 * 
 * **Parameter Subgroup:**
 * ```cpp
 * AP_SUBGROUPINFO(sensor_config, "SENS_", 3, MyClass, SensorConfig),
 * ```
 * 
 * **Nested Group:**
 * ```cpp
 * AP_NESTEDGROUPINFO(BaseClass, 4),
 * ```
 * 
 * **Pointer Subgroup:**
 * ```cpp
 * AP_SUBGROUPPTR(optional_hw, "OPT_", 5, MyClass, OptionalHardware),
 * ```
 * 
 * **Always Remember:**
 * - Include AP_GROUPEND at the end of every parameter table
 * - Keep parameter indices constant after release for EEPROM compatibility
 * - Call AP_Param::setup_object_defaults(this, var_info) during initialization
 * - Use descriptive parameter names following ArduPilot conventions
 * - Document parameters with @DisplayName, @Description, @Range, @Units, @User
 * - Validate parameter values at runtime using constrain_float() and similar functions
 */

// End of parameter_declaration.cpp