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
 * @file dynamic_parameters.cpp
 * @brief Examples demonstrating dynamic parameter table creation and management
 *        for ArduPilot scripting integration and runtime parameter systems
 * 
 * @details This file provides comprehensive examples of ArduPilot's dynamic parameter
 *          system, which allows runtime creation and management of parameter tables
 *          primarily used for scripting integration. The dynamic parameter system
 *          extends the static parameter framework to support user-defined parameters
 *          without requiring firmware recompilation.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * @note This example requires AP_PARAM_DYNAMIC_ENABLED to be defined (enabled by default
 *       when AP_SCRIPTING_ENABLED is active)
 */

#include <AP_Param/AP_Param.h>

#if AP_PARAM_DYNAMIC_ENABLED
#include <AP_Scripting/AP_Scripting.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

/**
 * @brief Dynamic Parameter System Overview
 * 
 * ArduPilot's dynamic parameter system provides runtime parameter table creation
 * and management capabilities. This system is primarily designed for scripting
 * integration but can be used by any subsystem requiring runtime parameter definition.
 * 
 * Key Features:
 * - Runtime parameter table creation and modification
 * - Integration with existing parameter infrastructure
 * - MAVLink/GCS compatibility for parameter access
 * - Persistent storage in EEPROM alongside static parameters
 * - Type-safe parameter operations through AP_Param interface
 * 
 * Limitations:
 * - Maximum of 10 dynamic tables (AP_PARAM_MAX_DYNAMIC)
 * - Dynamic table keys range from 300-309 (AP_PARAM_DYNAMIC_KEY_BASE + table_id)
 * - Parameters are stored as float values in EEPROM
 * - No runtime table removal (tables persist until firmware reload)
 */

namespace DynamicParameterExamples {

/**
 * @brief Example 1: Basic Dynamic Parameter Table Creation
 * 
 * This example demonstrates the fundamental process of creating a dynamic
 * parameter table with multiple parameters. Dynamic tables are identified
 * by unique keys and contain a specified number of parameters.
 * 
 * @details Dynamic parameter tables are created using AP_Param::add_table()
 *          followed by individual parameter definitions using AP_Param::add_param().
 *          Each table requires a unique key (0-9), a prefix string for parameter
 *          naming, and the number of parameters it will contain.
 */
class BasicDynamicTableExample {
public:
    /**
     * @brief Creates a basic dynamic parameter table for a custom module
     * 
     * This function demonstrates creating a dynamic parameter table for a
     * hypothetical "CUSTOM" module with common configuration parameters.
     * 
     * @return true if table creation was successful, false otherwise
     */
    static bool create_custom_module_table() {
        // Define table characteristics
        const uint8_t table_key = 0;           // Table identifier (0-9)
        const char* table_prefix = "CUSTOM";   // Parameter name prefix
        const uint8_t num_params = 5;          // Number of parameters in table
        
        // Step 1: Create the dynamic parameter table
        // This reserves space for the specified number of parameters
        if (!AP_Param::add_table(table_key, table_prefix, num_params)) {
            hal.console->printf("ERROR: Failed to create CUSTOM parameter table\n");
            return false;
        }
        
        hal.console->printf("SUCCESS: Created CUSTOM parameter table (key=%u, params=%u)\n", 
                           table_key, num_params);
        
        // Step 2: Add individual parameters to the table
        // Parameters are indexed from 0 to (num_params-1)
        
        // CUSTOM_ENABLE: Module enable/disable flag
        if (!AP_Param::add_param(table_key, 0, "ENABLE", 0.0f)) {
            hal.console->printf("ERROR: Failed to add CUSTOM_ENABLE parameter\n");
            return false;
        }
        
        // CUSTOM_RATE: Update rate in Hz
        if (!AP_Param::add_param(table_key, 1, "RATE", 10.0f)) {
            hal.console->printf("ERROR: Failed to add CUSTOM_RATE parameter\n");
            return false;
        }
        
        // CUSTOM_GAIN: Control gain factor
        if (!AP_Param::add_param(table_key, 2, "GAIN", 1.0f)) {
            hal.console->printf("ERROR: Failed to add CUSTOM_GAIN parameter\n");
            return false;
        }
        
        // CUSTOM_MIN: Minimum operating value
        if (!AP_Param::add_param(table_key, 3, "MIN", -100.0f)) {
            hal.console->printf("ERROR: Failed to add CUSTOM_MIN parameter\n");
            return false;
        }
        
        // CUSTOM_MAX: Maximum operating value
        if (!AP_Param::add_param(table_key, 4, "MAX", 100.0f)) {
            hal.console->printf("ERROR: Failed to add CUSTOM_MAX parameter\n");
            return false;
        }
        
        hal.console->printf("SUCCESS: Created complete CUSTOM parameter table\n");
        hal.console->printf("Parameters available:\n");
        hal.console->printf("  CUSTOM_ENABLE = 0.0 (module enable flag)\n");
        hal.console->printf("  CUSTOM_RATE   = 10.0 (update rate Hz)\n");
        hal.console->printf("  CUSTOM_GAIN   = 1.0 (control gain)\n");
        hal.console->printf("  CUSTOM_MIN    = -100.0 (minimum value)\n");
        hal.console->printf("  CUSTOM_MAX    = 100.0 (maximum value)\n");
        
        return true;
    }
    
    /**
     * @brief Demonstrates parameter access and modification
     * 
     * Shows how to read and write dynamic parameters using the standard
     * AP_Param interface after table creation.
     */
    static void access_dynamic_parameters() {
        float value;
        
        // Reading dynamic parameters using parameter names
        if (AP_Param::get("CUSTOM_ENABLE", value)) {
            hal.console->printf("CUSTOM_ENABLE current value: %.2f\n", value);
        } else {
            hal.console->printf("ERROR: Could not read CUSTOM_ENABLE parameter\n");
        }
        
        if (AP_Param::get("CUSTOM_RATE", value)) {
            hal.console->printf("CUSTOM_RATE current value: %.2f\n", value);
        }
        
        // Modifying dynamic parameters
        if (AP_Param::set_and_save_by_name("CUSTOM_ENABLE", 1.0f)) {
            hal.console->printf("SUCCESS: Enabled CUSTOM module\n");
        } else {
            hal.console->printf("ERROR: Failed to enable CUSTOM module\n");
        }
        
        // Update rate to 50Hz
        if (AP_Param::set_and_save_by_name("CUSTOM_RATE", 50.0f)) {
            hal.console->printf("SUCCESS: Updated CUSTOM_RATE to 50Hz\n");
        }
    }
};

/**
 * @brief Example 2: Scripting Integration Pattern
 * 
 * This example demonstrates the typical pattern used for integrating dynamic
 * parameters with ArduPilot's Lua scripting system. Scripts can create and
 * manage their own parameter tables for configuration and state management.
 */
class ScriptingIntegrationExample {
public:
    /**
     * @brief Script parameter table structure for a navigation script
     * 
     * This structure defines the parameter layout for a hypothetical
     * navigation script that performs custom waypoint following.
     */
    struct ScriptNavParams {
        static const uint8_t TABLE_KEY = 1;
        static const char* TABLE_PREFIX;
        static const uint8_t NUM_PARAMS = 8;
        
        // Parameter indices
        enum ParamIndex {
            SCRIPT_ENABLE = 0,      // Script enable/disable
            LOOKAHEAD_DIST = 1,     // Lookahead distance (m)
            MAX_SPEED = 2,          // Maximum speed (m/s)
            MIN_SPEED = 3,          // Minimum speed (m/s)
            TURN_RADIUS = 4,        // Turn radius (m)
            ARRIVAL_DIST = 5,       // Waypoint arrival distance (m)
            OVERSHOOT_LIMIT = 6,    // Maximum overshoot distance (m)
            DEBUG_LEVEL = 7         // Debug output level
        };
    };
    
    /**
     * @brief Creates a parameter table for navigation scripting
     * 
     * This function creates a comprehensive parameter table for a navigation
     * script, demonstrating the typical parameters a script might need.
     * 
     * @return true if successful, false otherwise
     */
    static bool create_script_nav_table() {
        const uint8_t table_key = ScriptNavParams::TABLE_KEY;
        const char* prefix = "SCR_NAV";
        const uint8_t num_params = ScriptNavParams::NUM_PARAMS;
        
        // Create the table
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            hal.console->printf("ERROR: Failed to create script navigation table\n");
            return false;
        }
        
        // Add parameters with appropriate default values
        struct ParamDef {
            uint8_t index;
            const char* name;
            float default_value;
            const char* description;
        };
        
        const ParamDef params[] = {
            {ScriptNavParams::SCRIPT_ENABLE,   "ENABLE",    0.0f,   "Script enable (0=disabled, 1=enabled)"},
            {ScriptNavParams::LOOKAHEAD_DIST,  "LOOK_DIST", 5.0f,   "Lookahead distance in meters"},
            {ScriptNavParams::MAX_SPEED,       "MAX_SPD",   10.0f,  "Maximum speed in m/s"},
            {ScriptNavParams::MIN_SPEED,       "MIN_SPD",   1.0f,   "Minimum speed in m/s"},
            {ScriptNavParams::TURN_RADIUS,     "TURN_RAD",  3.0f,   "Turn radius in meters"},
            {ScriptNavParams::ARRIVAL_DIST,    "ARV_DIST",  2.0f,   "Waypoint arrival distance in meters"},
            {ScriptNavParams::OVERSHOOT_LIMIT, "OVERSHOOT", 10.0f,  "Maximum overshoot distance in meters"},
            {ScriptNavParams::DEBUG_LEVEL,     "DEBUG",     0.0f,   "Debug level (0=none, 1=basic, 2=verbose)"}
        };
        
        // Add each parameter to the table
        for (uint8_t i = 0; i < num_params; i++) {
            if (!AP_Param::add_param(table_key, params[i].index, params[i].name, params[i].default_value)) {
                hal.console->printf("ERROR: Failed to add %s_%s parameter\n", prefix, params[i].name);
                return false;
            }
            hal.console->printf("Added parameter: %s_%s = %.2f (%s)\n", 
                               prefix, params[i].name, params[i].default_value, params[i].description);
        }
        
        hal.console->printf("SUCCESS: Created script navigation parameter table\n");
        return true;
    }
    
    /**
     * @brief Demonstrates script parameter validation and constraint checking
     * 
     * This function shows how a script might validate parameter values and
     * apply constraints to ensure safe operation.
     */
    static bool validate_script_parameters() {
        hal.console->printf("Validating script navigation parameters...\n");
        
        float enable_val, max_speed, min_speed, turn_radius, arrival_dist;
        bool validation_passed = true;
        
        // Read current parameter values
        if (!AP_Param::get("SCR_NAV_ENABLE", enable_val) ||
            !AP_Param::get("SCR_NAV_MAX_SPD", max_speed) ||
            !AP_Param::get("SCR_NAV_MIN_SPD", min_speed) ||
            !AP_Param::get("SCR_NAV_TURN_RAD", turn_radius) ||
            !AP_Param::get("SCR_NAV_ARV_DIST", arrival_dist)) {
            
            hal.console->printf("ERROR: Could not read script parameters for validation\n");
            return false;
        }
        
        // Validate enable parameter (must be 0 or 1)
        if (enable_val != 0.0f && enable_val != 1.0f) {
            hal.console->printf("WARNING: SCR_NAV_ENABLE should be 0 or 1, got %.2f\n", enable_val);
            // Clamp to valid range
            float corrected_enable = (enable_val > 0.5f) ? 1.0f : 0.0f;
            AP_Param::set_and_save_by_name("SCR_NAV_ENABLE", corrected_enable);
            hal.console->printf("Corrected SCR_NAV_ENABLE to %.0f\n", corrected_enable);
        }
        
        // Validate speed parameters
        if (min_speed <= 0.0f || min_speed > 50.0f) {
            hal.console->printf("ERROR: SCR_NAV_MIN_SPD out of range (0-50 m/s): %.2f\n", min_speed);
            validation_passed = false;
        }
        
        if (max_speed <= min_speed || max_speed > 50.0f) {
            hal.console->printf("ERROR: SCR_NAV_MAX_SPD invalid (must be > MIN_SPD and <= 50): %.2f\n", max_speed);
            validation_passed = false;
        }
        
        // Validate geometric parameters
        if (turn_radius <= 0.0f || turn_radius > 100.0f) {
            hal.console->printf("ERROR: SCR_NAV_TURN_RAD out of range (0-100 m): %.2f\n", turn_radius);
            validation_passed = false;
        }
        
        if (arrival_dist <= 0.0f || arrival_dist > 20.0f) {
            hal.console->printf("ERROR: SCR_NAV_ARV_DIST out of range (0-20 m): %.2f\n", arrival_dist);
            validation_passed = false;
        }
        
        if (validation_passed) {
            hal.console->printf("SUCCESS: All script parameters validated\n");
        } else {
            hal.console->printf("FAILED: Parameter validation failed - check values\n");
        }
        
        return validation_passed;
    }
    
    /**
     * @brief Example of runtime parameter monitoring for scripts
     * 
     * Demonstrates how scripts can monitor parameter changes and respond
     * accordingly, useful for hot-reloading configuration changes.
     */
    static void monitor_parameter_changes() {
        static float last_max_speed = 0.0f;
        static float last_turn_radius = 0.0f;
        static uint32_t last_check_ms = 0;
        
        uint32_t now_ms = AP_HAL::millis();
        
        // Check for parameter changes every 1000ms
        if (now_ms - last_check_ms < 1000) {
            return;
        }
        last_check_ms = now_ms;
        
        float current_max_speed, current_turn_radius;
        
        if (AP_Param::get("SCR_NAV_MAX_SPD", current_max_speed) &&
            AP_Param::get("SCR_NAV_TURN_RAD", current_turn_radius)) {
            
            // Check for speed parameter changes
            if (fabsf(current_max_speed - last_max_speed) > 0.1f) {
                hal.console->printf("Script parameter change detected: MAX_SPD %.2f -> %.2f\n",
                                   last_max_speed, current_max_speed);
                last_max_speed = current_max_speed;
                
                // Script would respond to parameter change here
                // e.g., update internal speed controllers, recalculate trajectories
            }
            
            // Check for turn radius changes
            if (fabsf(current_turn_radius - last_turn_radius) > 0.1f) {
                hal.console->printf("Script parameter change detected: TURN_RAD %.2f -> %.2f\n",
                                   last_turn_radius, current_turn_radius);
                last_turn_radius = current_turn_radius;
                
                // Script would respond to parameter change here
                // e.g., update path planning algorithms
            }
        }
    }
};

const char* ScriptingIntegrationExample::ScriptNavParams::TABLE_PREFIX = "SCR_NAV";

/**
 * @brief Example 3: Advanced Dynamic Parameter Management
 * 
 * This example demonstrates advanced dynamic parameter features including
 * parameter enumeration, discovery, and management of multiple dynamic tables.
 */
class AdvancedDynamicParameterExample {
public:
    /**
     * @brief Creates multiple dynamic parameter tables for complex applications
     * 
     * Demonstrates managing multiple dynamic parameter tables, which might be
     * useful for complex scripting applications or modular systems.
     */
    static bool create_multiple_tables() {
        hal.console->printf("Creating multiple dynamic parameter tables...\n");
        
        // Table 1: Sensor configuration
        if (!create_sensor_config_table()) {
            return false;
        }
        
        // Table 2: Control algorithm parameters  
        if (!create_control_algorithm_table()) {
            return false;
        }
        
        // Table 3: Data logging parameters
        if (!create_logging_config_table()) {
            return false;
        }
        
        hal.console->printf("SUCCESS: Created all dynamic parameter tables\n");
        return true;
    }
    
private:
    /**
     * @brief Creates sensor configuration parameter table
     */
    static bool create_sensor_config_table() {
        const uint8_t table_key = 2;
        const char* prefix = "SNS_CFG";
        const uint8_t num_params = 6;
        
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            hal.console->printf("ERROR: Failed to create sensor config table\n");
            return false;
        }
        
        // Sensor configuration parameters
        const struct {
            uint8_t idx; const char* name; float default_val;
        } sensor_params[] = {
            {0, "ENABLE",     1.0f},    // Enable sensor processing
            {1, "RATE",       50.0f},   // Sensor sampling rate (Hz)
            {2, "FILTER_FC",  10.0f},   // Filter cutoff frequency (Hz)
            {3, "OFFSET_X",   0.0f},    // X-axis offset
            {4, "OFFSET_Y",   0.0f},    // Y-axis offset
            {5, "SCALE",      1.0f}     // Scale factor
        };
        
        for (uint8_t i = 0; i < num_params; i++) {
            if (!AP_Param::add_param(table_key, sensor_params[i].idx, 
                                   sensor_params[i].name, sensor_params[i].default_val)) {
                hal.console->printf("ERROR: Failed to add %s_%s\n", prefix, sensor_params[i].name);
                return false;
            }
        }
        
        hal.console->printf("Created sensor config table (%s)\n", prefix);
        return true;
    }
    
    /**
     * @brief Creates control algorithm parameter table
     */
    static bool create_control_algorithm_table() {
        const uint8_t table_key = 3;
        const char* prefix = "CTRL_ALG";
        const uint8_t num_params = 7;
        
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            hal.console->printf("ERROR: Failed to create control algorithm table\n");
            return false;
        }
        
        // Control algorithm parameters
        const struct {
            uint8_t idx; const char* name; float default_val;
        } control_params[] = {
            {0, "KP",         1.0f},    // Proportional gain
            {1, "KI",         0.1f},    // Integral gain
            {2, "KD",         0.01f},   // Derivative gain
            {3, "I_MAX",      10.0f},   // Integral windup limit
            {4, "D_FILT",     20.0f},   // Derivative filter frequency
            {5, "FF",         0.0f},    // Feedforward gain
            {6, "OUT_MAX",    100.0f}   // Output limit
        };
        
        for (uint8_t i = 0; i < num_params; i++) {
            if (!AP_Param::add_param(table_key, control_params[i].idx,
                                   control_params[i].name, control_params[i].default_val)) {
                hal.console->printf("ERROR: Failed to add %s_%s\n", prefix, control_params[i].name);
                return false;
            }
        }
        
        hal.console->printf("Created control algorithm table (%s)\n", prefix);
        return true;
    }
    
    /**
     * @brief Creates data logging configuration table
     */
    static bool create_logging_config_table() {
        const uint8_t table_key = 4;
        const char* prefix = "LOG_CFG";
        const uint8_t num_params = 4;
        
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            hal.console->printf("ERROR: Failed to create logging config table\n");
            return false;
        }
        
        // Logging configuration parameters
        const struct {
            uint8_t idx; const char* name; float default_val;
        } log_params[] = {
            {0, "ENABLE",     1.0f},    // Enable logging
            {1, "RATE",       10.0f},   // Logging rate (Hz)
            {2, "LEVEL",      1.0f},    // Logging detail level
            {3, "BUFFER",     100.0f}   // Buffer size (entries)
        };
        
        for (uint8_t i = 0; i < num_params; i++) {
            if (!AP_Param::add_param(table_key, log_params[i].idx,
                                   log_params[i].name, log_params[i].default_val)) {
                hal.console->printf("ERROR: Failed to add %s_%s\n", prefix, log_params[i].name);
                return false;
            }
        }
        
        hal.console->printf("Created logging config table (%s)\n", prefix);
        return true;
    }

public:
    /**
     * @brief Demonstrates dynamic parameter enumeration and discovery
     * 
     * Shows how to programmatically discover and enumerate dynamic parameters,
     * which is useful for generic parameter management tools or debugging.
     */
    static void enumerate_dynamic_parameters() {
        hal.console->printf("\n=== Dynamic Parameter Enumeration ===\n");
        
        // Enumerate all parameters starting with known dynamic prefixes
        const char* dynamic_prefixes[] = {
            "CUSTOM",
            "SCR_NAV", 
            "SNS_CFG",
            "CTRL_ALG",
            "LOG_CFG"
        };
        
        for (uint8_t prefix_idx = 0; prefix_idx < ARRAY_SIZE(dynamic_prefixes); prefix_idx++) {
            const char* prefix = dynamic_prefixes[prefix_idx];
            hal.console->printf("\nParameters with prefix '%s':\n", prefix);
            
            // Search for parameters with this prefix
            // Note: This is a simplified enumeration example
            // In practice, you would use AP_Param::first() and AP_Param::next()
            // for complete parameter enumeration
            
            char param_name[AP_MAX_NAME_SIZE];
            float param_value;
            
            // Common parameter suffixes to check
            const char* common_suffixes[] = {
                "_ENABLE", "_RATE", "_GAIN", "_MIN", "_MAX",
                "_KP", "_KI", "_KD", "_SCALE", "_OFFSET_X", "_OFFSET_Y"
            };
            
            for (uint8_t suffix_idx = 0; suffix_idx < ARRAY_SIZE(common_suffixes); suffix_idx++) {
                snprintf(param_name, sizeof(param_name), "%s%s", prefix, common_suffixes[suffix_idx]);
                
                if (AP_Param::get(param_name, param_value)) {
                    hal.console->printf("  %-16s = %8.3f\n", param_name, param_value);
                }
            }
        }
        
        hal.console->printf("\n=== End Parameter Enumeration ===\n");
    }
    
    /**
     * @brief Demonstrates parameter table versioning and compatibility handling
     * 
     * Shows how to handle parameter table versioning for backwards compatibility
     * when parameter definitions change over time.
     */
    static bool handle_parameter_versioning() {
        hal.console->printf("Handling parameter table versioning...\n");
        
        // In a real application, you might store version information as a parameter
        const uint8_t version_table_key = 5;
        const char* version_prefix = "VER_INFO";
        const uint8_t version_params = 3;
        
        // Create version information table
        if (!AP_Param::add_table(version_table_key, version_prefix, version_params)) {
            hal.console->printf("Could not create version table - may already exist\n");
        } else {
            // Add version parameters
            AP_Param::add_param(version_table_key, 0, "MAJOR", 1.0f);    // Major version
            AP_Param::add_param(version_table_key, 1, "MINOR", 0.0f);    // Minor version
            AP_Param::add_param(version_table_key, 2, "PATCH", 0.0f);    // Patch version
            hal.console->printf("Created version information table\n");
        }
        
        // Read current version information
        float major_version, minor_version, patch_version;
        bool version_readable = 
            AP_Param::get("VER_INFO_MAJOR", major_version) &&
            AP_Param::get("VER_INFO_MINOR", minor_version) &&
            AP_Param::get("VER_INFO_PATCH", patch_version);
        
        if (version_readable) {
            hal.console->printf("Current parameter schema version: %.0f.%.0f.%.0f\n",
                               major_version, minor_version, patch_version);
            
            // Example version compatibility check
            if (major_version < 1.0f) {
                hal.console->printf("WARNING: Parameter schema needs upgrade from v%.0f\n", major_version);
                // Perform parameter migration here
                return perform_parameter_migration(major_version);
            } else {
                hal.console->printf("Parameter schema version is current\n");
                return true;
            }
        } else {
            hal.console->printf("Could not read version information\n");
            return false;
        }
    }
    
private:
    /**
     * @brief Performs parameter migration for older schema versions
     * 
     * @param old_version The old schema version to migrate from
     * @return true if migration was successful
     */
    static bool perform_parameter_migration(float old_version) {
        hal.console->printf("Performing parameter migration from version %.0f...\n", old_version);
        
        // Example migration: rename old parameters to new names
        if (old_version < 1.0f) {
            // Migrate version 0.x parameters to version 1.0
            float old_value;
            
            // Example: OLD_PARAM -> NEW_PARAM migration
            if (AP_Param::get("OLD_PARAM_NAME", old_value)) {
                if (AP_Param::set_and_save_by_name("NEW_PARAM_NAME", old_value)) {
                    hal.console->printf("Migrated OLD_PARAM_NAME (%.2f) -> NEW_PARAM_NAME\n", old_value);
                }
            }
            
            // Update version after successful migration
            AP_Param::set_and_save_by_name("VER_INFO_MAJOR", 1.0f);
            AP_Param::set_and_save_by_name("VER_INFO_MINOR", 0.0f);
            AP_Param::set_and_save_by_name("VER_INFO_PATCH", 0.0f);
            
            hal.console->printf("Parameter migration completed to version 1.0.0\n");
            return true;
        }
        
        return true;
    }
};

/**
 * @brief Example 4: Memory Management and Error Handling
 * 
 * This example demonstrates proper memory management patterns and robust
 * error handling when working with dynamic parameters.
 */
class MemoryManagementExample {
public:
    /**
     * @brief Demonstrates robust dynamic parameter creation with error handling
     * 
     * Shows best practices for error handling and resource management when
     * creating dynamic parameter tables.
     */
    static bool create_table_with_error_handling() {
        hal.console->printf("Creating parameter table with comprehensive error handling...\n");
        
        const uint8_t table_key = 6;
        const char* prefix = "ROBUST";
        const uint8_t num_params = 4;
        
        // Check if table key is within valid range
        if (table_key >= AP_PARAM_MAX_DYNAMIC) {
            hal.console->printf("ERROR: Table key %u exceeds maximum allowed (%u)\n", 
                               table_key, AP_PARAM_MAX_DYNAMIC - 1);
            return false;
        }
        
        // Validate table prefix
        if (prefix == nullptr || strlen(prefix) == 0) {
            hal.console->printf("ERROR: Invalid table prefix\n");
            return false;
        }
        
        if (strlen(prefix) > 10) {  // Reasonable limit for parameter prefixes
            hal.console->printf("ERROR: Table prefix too long (%u chars): %s\n", 
                               (unsigned)strlen(prefix), prefix);
            return false;
        }
        
        // Check for valid number of parameters
        if (num_params == 0 || num_params > 64) {  // Reasonable upper limit
            hal.console->printf("ERROR: Invalid number of parameters: %u\n", num_params);
            return false;
        }
        
        // Attempt to create the table
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            hal.console->printf("ERROR: Failed to create parameter table (key=%u, prefix=%s)\n",
                               table_key, prefix);
            hal.console->printf("Possible causes:\n");
            hal.console->printf("  - Table key already in use\n");
            hal.console->printf("  - Maximum dynamic tables exceeded\n");
            hal.console->printf("  - Insufficient memory\n");
            hal.console->printf("  - AP_PARAM_DYNAMIC_ENABLED not defined\n");
            return false;
        }
        
        hal.console->printf("Successfully created table %s (key=%u)\n", prefix, table_key);
        
        // Add parameters with individual error checking
        struct ParamInfo {
            uint8_t index;
            const char* name;
            float default_value;
            float min_value;
            float max_value;
        };
        
        const ParamInfo params[] = {
            {0, "PARAM1", 5.0f,   0.0f,  10.0f},
            {1, "PARAM2", 50.0f,  0.0f,  100.0f},
            {2, "PARAM3", -5.0f,  -10.0f, 10.0f},
            {3, "PARAM4", 1.0f,   0.1f,  5.0f}
        };
        
        uint8_t successful_params = 0;
        
        for (uint8_t i = 0; i < num_params; i++) {
            const ParamInfo& param = params[i];
            
            // Validate parameter definition
            if (param.name == nullptr || strlen(param.name) == 0) {
                hal.console->printf("ERROR: Invalid parameter name at index %u\n", i);
                continue;
            }
            
            if (param.default_value < param.min_value || param.default_value > param.max_value) {
                hal.console->printf("ERROR: Default value %.2f out of range [%.2f, %.2f] for %s_%s\n",
                                   param.default_value, param.min_value, param.max_value,
                                   prefix, param.name);
                continue;
            }
            
            // Attempt to add the parameter
            if (!AP_Param::add_param(table_key, param.index, param.name, param.default_value)) {
                hal.console->printf("ERROR: Failed to add parameter %s_%s\n", prefix, param.name);
                continue;
            }
            
            successful_params++;
            hal.console->printf("Added %s_%s = %.2f (range: %.2f to %.2f)\n",
                               prefix, param.name, param.default_value,
                               param.min_value, param.max_value);
        }
        
        // Verify all parameters were created successfully
        if (successful_params != num_params) {
            hal.console->printf("WARNING: Only %u of %u parameters created successfully\n", 
                               successful_params, num_params);
            return false;
        }
        
        hal.console->printf("SUCCESS: All parameters created successfully\n");
        return true;
    }
    
    /**
     * @brief Demonstrates memory usage monitoring for dynamic parameters
     * 
     * Shows how to monitor memory usage and detect potential issues with
     * dynamic parameter creation.
     */
    static void monitor_memory_usage() {
        hal.console->printf("\n=== Dynamic Parameter Memory Usage ===\n");
        
        // Get current storage usage information
        uint16_t storage_used = AP_Param::storage_used();
        uint16_t storage_size = AP_Param::storage_size();
        uint16_t storage_free = storage_size - storage_used;
        
        hal.console->printf("Parameter storage usage:\n");
        hal.console->printf("  Used:  %u bytes\n", storage_used);
        hal.console->printf("  Total: %u bytes\n", storage_size);
        hal.console->printf("  Free:  %u bytes (%.1f%%)\n", 
                           storage_free, (100.0f * storage_free) / storage_size);
        
        // Check for low storage conditions
        float usage_percent = (100.0f * storage_used) / storage_size;
        if (usage_percent > 90.0f) {
            hal.console->printf("WARNING: Parameter storage is %.1f%% full!\n", usage_percent);
            hal.console->printf("Consider reducing number of parameters or clearing old values\n");
        } else if (usage_percent > 75.0f) {
            hal.console->printf("NOTICE: Parameter storage is %.1f%% full\n", usage_percent);
        }
        
        // Check if EEPROM is full (prevents new parameter saves)
        if (AP_Param::get_eeprom_full()) {
            hal.console->printf("CRITICAL: EEPROM is full - cannot save new parameters!\n");
            hal.console->printf("This will prevent arming and normal operation\n");
        }
        
        hal.console->printf("=== End Memory Usage Report ===\n\n");
    }
    
    /**
     * @brief Demonstrates cleanup and resource management best practices
     * 
     * Shows proper cleanup procedures and resource management for dynamic
     * parameter systems.
     */
    static void demonstrate_cleanup_procedures() {
        hal.console->printf("Dynamic parameter cleanup procedures:\n");
        
        // Note: Dynamic parameter tables cannot be removed at runtime
        // They persist until firmware reload. This is by design for stability.
        
        hal.console->printf("Important notes about dynamic parameter lifecycle:\n");
        hal.console->printf("  - Dynamic tables cannot be removed at runtime\n");
        hal.console->printf("  - Tables persist until firmware restart\n");
        hal.console->printf("  - Maximum of %u dynamic tables allowed\n", AP_PARAM_MAX_DYNAMIC);
        hal.console->printf("  - Table keys range from %u to %u\n", 
                           AP_PARAM_DYNAMIC_KEY_BASE, 
                           AP_PARAM_DYNAMIC_KEY_BASE + AP_PARAM_MAX_DYNAMIC - 1);
        
        // Best practices for parameter management
        hal.console->printf("\nBest practices:\n");
        hal.console->printf("  - Plan parameter tables carefully before creation\n");
        hal.console->printf("  - Use meaningful parameter names and prefixes\n");
        hal.console->printf("  - Validate parameter values before use\n");
        hal.console->printf("  - Monitor storage usage regularly\n");
        hal.console->printf("  - Document parameter purposes and ranges\n");
        hal.console->printf("  - Test parameter tables thoroughly before deployment\n");
        
        // Storage maintenance recommendations
        hal.console->printf("\nStorage maintenance:\n");
        hal.console->printf("  - Periodically check storage_used() and storage_size()\n");
        hal.console->printf("  - Monitor for get_eeprom_full() condition\n");
        hal.console->printf("  - Use parameter reset procedures if storage becomes corrupted\n");
        hal.console->printf("  - Keep parameter counts reasonable to preserve EEPROM space\n");
    }
};

/**
 * @brief Example 5: Integration with AP_SCRIPTING_ENABLED Features
 * 
 * This example demonstrates advanced integration patterns with ArduPilot's
 * scripting system, showing how dynamic parameters enhance script functionality.
 */
class ScriptingAdvancedIntegration {
public:
    /**
     * @brief Creates a comprehensive script parameter framework
     * 
     * Demonstrates creating a full parameter framework for complex scripting
     * applications that need multiple parameter categories.
     */
    static bool create_comprehensive_script_framework() {
#if AP_SCRIPTING_ENABLED
        hal.console->printf("Creating comprehensive scripting parameter framework...\n");
        
        // Create multiple related parameter tables for a complex script
        if (!create_mission_script_table() ||
            !create_sensor_script_table() ||
            !create_control_script_table()) {
            hal.console->printf("ERROR: Failed to create complete scripting framework\n");
            return false;
        }
        
        hal.console->printf("SUCCESS: Comprehensive scripting framework created\n");
        return true;
#else
        hal.console->printf("ERROR: AP_SCRIPTING_ENABLED not defined\n");
        return false;
#endif
    }
    
private:
#if AP_SCRIPTING_ENABLED
    /**
     * @brief Creates mission-related script parameters
     */
    static bool create_mission_script_table() {
        const uint8_t table_key = 7;
        const char* prefix = "MSN_SCR";
        const uint8_t num_params = 6;
        
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            return false;
        }
        
        // Mission script parameters
        AP_Param::add_param(table_key, 0, "ENABLE",     0.0f);   // Mission script enable
        AP_Param::add_param(table_key, 1, "WP_RADIUS",  5.0f);   // Waypoint acceptance radius
        AP_Param::add_param(table_key, 2, "ALT_HOLD",   50.0f);  // Default altitude hold
        AP_Param::add_param(table_key, 3, "SPEED",      5.0f);   // Mission speed
        AP_Param::add_param(table_key, 4, "TIMEOUT",    300.0f); // Mission timeout (seconds)
        AP_Param::add_param(table_key, 5, "RTL_ALT",    100.0f); // RTL altitude
        
        hal.console->printf("Created mission script parameter table\n");
        return true;
    }
    
    /**
     * @brief Creates sensor-related script parameters
     */
    static bool create_sensor_script_table() {
        const uint8_t table_key = 8;
        const char* prefix = "SNS_SCR";
        const uint8_t num_params = 5;
        
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            return false;
        }
        
        // Sensor script parameters
        AP_Param::add_param(table_key, 0, "ENABLE",    1.0f);    // Sensor processing enable
        AP_Param::add_param(table_key, 1, "RATE_HZ",   10.0f);   // Processing rate
        AP_Param::add_param(table_key, 2, "THRESH",    50.0f);   // Detection threshold
        AP_Param::add_param(table_key, 3, "FILT_FC",   5.0f);    // Filter cutoff frequency
        AP_Param::add_param(table_key, 4, "CAL_TIME",  10.0f);   // Calibration time
        
        hal.console->printf("Created sensor script parameter table\n");
        return true;
    }
    
    /**
     * @brief Creates control-related script parameters
     */
    static bool create_control_script_table() {
        const uint8_t table_key = 9;
        const char* prefix = "CTL_SCR";
        const uint8_t num_params = 8;
        
        if (!AP_Param::add_table(table_key, prefix, num_params)) {
            return false;
        }
        
        // Control script parameters
        AP_Param::add_param(table_key, 0, "ENABLE",    0.0f);    // Control script enable
        AP_Param::add_param(table_key, 1, "P_GAIN",    1.0f);    // Proportional gain
        AP_Param::add_param(table_key, 2, "I_GAIN",    0.1f);    // Integral gain
        AP_Param::add_param(table_key, 3, "D_GAIN",    0.01f);   // Derivative gain
        AP_Param::add_param(table_key, 4, "I_MAX",     10.0f);   // Integral limit
        AP_Param::add_param(table_key, 5, "OUT_MIN",   -100.0f); // Output minimum
        AP_Param::add_param(table_key, 6, "OUT_MAX",   100.0f);  // Output maximum
        AP_Param::add_param(table_key, 7, "FILT_HZ",   20.0f);   // Filter frequency
        
        hal.console->printf("Created control script parameter table\n");
        return true;
    }
#endif
    
public:
    /**
     * @brief Demonstrates script-parameter interaction patterns
     * 
     * Shows how scripts typically interact with their dynamic parameters
     * for configuration and runtime adjustment.
     */
    static void demonstrate_script_parameter_interaction() {
#if AP_SCRIPTING_ENABLED
        hal.console->printf("\n=== Script Parameter Interaction Demo ===\n");
        
        // Simulate script startup parameter reading
        hal.console->printf("Script startup - reading configuration parameters...\n");
        
        struct ScriptConfig {
            bool mission_enabled;
            float waypoint_radius;
            float mission_speed;
            bool sensor_enabled;
            float sensor_rate;
            float detection_threshold;
            bool control_enabled;
            float p_gain, i_gain, d_gain;
        } config;
        
        // Read mission parameters
        float temp_val;
        config.mission_enabled = AP_Param::get("MSN_SCR_ENABLE", temp_val) && (temp_val > 0.5f);
        config.waypoint_radius = AP_Param::get("MSN_SCR_WP_RADIUS", temp_val) ? temp_val : 5.0f;
        config.mission_speed = AP_Param::get("MSN_SCR_SPEED", temp_val) ? temp_val : 5.0f;
        
        // Read sensor parameters
        config.sensor_enabled = AP_Param::get("SNS_SCR_ENABLE", temp_val) && (temp_val > 0.5f);
        config.sensor_rate = AP_Param::get("SNS_SCR_RATE_HZ", temp_val) ? temp_val : 10.0f;
        config.detection_threshold = AP_Param::get("SNS_SCR_THRESH", temp_val) ? temp_val : 50.0f;
        
        // Read control parameters
        config.control_enabled = AP_Param::get("CTL_SCR_ENABLE", temp_val) && (temp_val > 0.5f);
        config.p_gain = AP_Param::get("CTL_SCR_P_GAIN", temp_val) ? temp_val : 1.0f;
        config.i_gain = AP_Param::get("CTL_SCR_I_GAIN", temp_val) ? temp_val : 0.1f;
        config.d_gain = AP_Param::get("CTL_SCR_D_GAIN", temp_val) ? temp_val : 0.01f;
        
        // Display loaded configuration
        hal.console->printf("Loaded script configuration:\n");
        hal.console->printf("  Mission: %s (radius=%.1fm, speed=%.1fm/s)\n",
                           config.mission_enabled ? "ENABLED" : "DISABLED",
                           config.waypoint_radius, config.mission_speed);
        hal.console->printf("  Sensors: %s (rate=%.1fHz, threshold=%.1f)\n",
                           config.sensor_enabled ? "ENABLED" : "DISABLED",
                           config.sensor_rate, config.detection_threshold);
        hal.console->printf("  Control: %s (P=%.3f, I=%.3f, D=%.3f)\n",
                           config.control_enabled ? "ENABLED" : "DISABLED",
                           config.p_gain, config.i_gain, config.d_gain);
        
        // Simulate runtime parameter monitoring
        hal.console->printf("\nSimulating runtime parameter monitoring...\n");
        monitor_script_parameters();
        
        hal.console->printf("=== End Script Interaction Demo ===\n\n");
#else
        hal.console->printf("Script parameter interaction requires AP_SCRIPTING_ENABLED\n");
#endif
    }
    
private:
    /**
     * @brief Monitors script parameters for runtime changes
     */
    static void monitor_script_parameters() {
        // In a real script, this would be called periodically
        static float last_p_gain = 0.0f;
        static float last_sensor_rate = 0.0f;
        static uint32_t last_check_time = 0;
        
        uint32_t now_ms = AP_HAL::millis();
        if (now_ms - last_check_time < 1000) {
            return;  // Check once per second
        }
        last_check_time = now_ms;
        
        float current_p_gain, current_sensor_rate;
        
        // Check for control parameter changes
        if (AP_Param::get("CTL_SCR_P_GAIN", current_p_gain)) {
            if (fabsf(current_p_gain - last_p_gain) > 0.001f) {
                hal.console->printf("Control P gain changed: %.3f -> %.3f\n",
                                   last_p_gain, current_p_gain);
                last_p_gain = current_p_gain;
                // Script would update its control algorithms here
            }
        }
        
        // Check for sensor parameter changes
        if (AP_Param::get("SNS_SCR_RATE_HZ", current_sensor_rate)) {
            if (fabsf(current_sensor_rate - last_sensor_rate) > 0.1f) {
                hal.console->printf("Sensor rate changed: %.1f -> %.1f Hz\n",
                                   last_sensor_rate, current_sensor_rate);
                last_sensor_rate = current_sensor_rate;
                // Script would update its sensor processing rate here
            }
        }
    }
};

/**
 * @brief Main demonstration function
 * 
 * Runs all dynamic parameter examples in sequence to demonstrate the
 * complete range of dynamic parameter capabilities.
 */
void run_all_examples() {
    hal.console->printf("\n");
    hal.console->printf("=========================================\n");
    hal.console->printf("Dynamic Parameter System Examples\n");
    hal.console->printf("=========================================\n");
    
#if !AP_PARAM_DYNAMIC_ENABLED
    hal.console->printf("ERROR: AP_PARAM_DYNAMIC_ENABLED not defined!\n");
    hal.console->printf("Dynamic parameters require AP_PARAM_DYNAMIC_ENABLED to be set\n");
    hal.console->printf("This is typically enabled automatically when AP_SCRIPTING_ENABLED is set\n");
    return;
#endif
    
    // Example 1: Basic dynamic table creation
    hal.console->printf("\n--- Example 1: Basic Dynamic Table Creation ---\n");
    if (BasicDynamicTableExample::create_custom_module_table()) {
        hal.console->printf("Basic table creation: SUCCESS\n");
        BasicDynamicTableExample::access_dynamic_parameters();
    } else {
        hal.console->printf("Basic table creation: FAILED\n");
    }
    
    // Example 2: Scripting integration
    hal.console->printf("\n--- Example 2: Scripting Integration ---\n");
    if (ScriptingIntegrationExample::create_script_nav_table()) {
        hal.console->printf("Script navigation table: SUCCESS\n");
        if (ScriptingIntegrationExample::validate_script_parameters()) {
            hal.console->printf("Parameter validation: SUCCESS\n");
        }
        ScriptingIntegrationExample::monitor_parameter_changes();
    }
    
    // Example 3: Advanced parameter management
    hal.console->printf("\n--- Example 3: Advanced Parameter Management ---\n");
    if (AdvancedDynamicParameterExample::create_multiple_tables()) {
        hal.console->printf("Multiple tables creation: SUCCESS\n");
        AdvancedDynamicParameterExample::enumerate_dynamic_parameters();
        AdvancedDynamicParameterExample::handle_parameter_versioning();
    }
    
    // Example 4: Memory management and error handling
    hal.console->printf("\n--- Example 4: Memory Management ---\n");
    MemoryManagementExample::create_table_with_error_handling();
    MemoryManagementExample::monitor_memory_usage();
    MemoryManagementExample::demonstrate_cleanup_procedures();
    
    // Example 5: Advanced scripting integration
    hal.console->printf("\n--- Example 5: Advanced Scripting Integration ---\n");
    ScriptingAdvancedIntegration::create_comprehensive_script_framework();
    ScriptingAdvancedIntegration::demonstrate_script_parameter_interaction();
    
    hal.console->printf("\n");
    hal.console->printf("=========================================\n");
    hal.console->printf("All Dynamic Parameter Examples Complete\n");
    hal.console->printf("=========================================\n");
    hal.console->printf("\n");
}

} // namespace DynamicParameterExamples

/**
 * @brief Integration point for calling dynamic parameter examples
 * 
 * This function can be called from ArduPilot startup code or from
 * scripting systems to demonstrate dynamic parameter capabilities.
 */
void demonstrate_dynamic_parameters() {
    DynamicParameterExamples::run_all_examples();
}

#else // AP_PARAM_DYNAMIC_ENABLED

/**
 * @brief Fallback function when dynamic parameters are not enabled
 */
void demonstrate_dynamic_parameters() {
    hal.console->printf("Dynamic parameters are not enabled in this build\n");
    hal.console->printf("Enable AP_PARAM_DYNAMIC_ENABLED to use dynamic parameter features\n");
    hal.console->printf("This is typically enabled automatically with AP_SCRIPTING_ENABLED\n");
}

#endif // AP_PARAM_DYNAMIC_ENABLED

/**
 * @brief Usage Notes and Best Practices
 * 
 * Dynamic Parameter System Usage Guidelines:
 * 
 * 1. **Compilation Requirements**
 *    - Requires AP_PARAM_DYNAMIC_ENABLED to be defined
 *    - Automatically enabled when AP_SCRIPTING_ENABLED is active
 *    - Uses additional RAM for dynamic parameter table storage
 * 
 * 2. **Resource Limitations**
 *    - Maximum 10 dynamic tables (AP_PARAM_MAX_DYNAMIC)
 *    - Table keys must be 0-9 (mapped to keys 300-309 internally)
 *    - Each table can contain up to 255 parameters
 *    - Parameters consume EEPROM space for persistent storage
 * 
 * 3. **Memory Management**
 *    - Dynamic tables cannot be removed at runtime
 *    - Tables persist until firmware restart
 *    - Monitor storage usage to prevent EEPROM exhaustion
 *    - Plan parameter tables carefully before creation
 * 
 * 4. **Integration Patterns**
 *    - Use meaningful prefixes for parameter names
 *    - Validate parameter values before use
 *    - Implement parameter change monitoring for runtime updates
 *    - Document parameter purposes and valid ranges
 * 
 * 5. **Error Handling**
 *    - Always check return values from add_table() and add_param()
 *    - Validate parameter names and values before creation
 *    - Monitor for EEPROM full conditions
 *    - Implement graceful fallbacks for missing parameters
 * 
 * 6. **Testing and Debugging**
 *    - Test parameter creation during system initialization
 *    - Verify parameter persistence across reboots
 *    - Use parameter enumeration for debugging
 *    - Monitor memory usage during development
 * 
 * Example Integration in ArduPilot Module:
 * 
 * ```cpp
 * #if AP_PARAM_DYNAMIC_ENABLED
 * class MyCustomModule {
 * private:
 *     static bool parameters_initialized;
 *     
 * public:
 *     static bool init_parameters() {
 *         if (parameters_initialized) return true;
 *         
 *         if (!AP_Param::add_table(0, "MYCUSTOM", 3)) {
 *             return false;
 *         }
 *         
 *         AP_Param::add_param(0, 0, "ENABLE", 0.0f);
 *         AP_Param::add_param(0, 1, "RATE", 10.0f);
 *         AP_Param::add_param(0, 2, "GAIN", 1.0f);
 *         
 *         parameters_initialized = true;
 *         return true;
 *     }
 *     
 *     void update() {
 *         float enable_val;
 *         if (AP_Param::get("MYCUSTOM_ENABLE", enable_val) && enable_val > 0.5f) {
 *             // Module is enabled, perform operations
 *             float rate, gain;
 *             AP_Param::get("MYCUSTOM_RATE", rate);
 *             AP_Param::get("MYCUSTOM_GAIN", gain);
 *             // Use parameters in module logic
 *         }
 *     }
 * };
 * ```
 */