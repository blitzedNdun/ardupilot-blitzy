/**
 * @file advanced_usage.cpp
 * @brief Advanced AP_Param usage patterns for ArduPilot autonomous vehicle control systems
 * 
 * @details This file demonstrates comprehensive parameter management techniques including
 *          conversion/migration patterns, asynchronous operations, EEPROM management,
 *          backup procedures, enumeration patterns, and safety-critical integrations.
 *          
 *          These examples are essential for maintaining parameter integrity across
 *          firmware updates while ensuring safe operation of autonomous vehicles.
 * 
 * @warning This is demonstration code for educational purposes. Production systems
 *          must implement additional safety checks and error handling mechanisms.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * Source: libraries/AP_Param/AP_Param.h
 * Source: libraries/AP_Param/AP_Param.cpp  
 * Source: libraries/StorageManager/StorageManager.h
 */

#include <AP_Param/AP_Param.h>
#include <StorageManager/StorageManager.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

/**
 * @brief Example class demonstrating advanced parameter management patterns
 * 
 * @details This class illustrates parameter lifecycle management, conversion patterns,
 *          and safety-critical parameter validation for autonomous vehicle systems.
 *          
 *          Parameter management is crucial for maintaining system configuration across
 *          firmware updates and ensuring safe operation under all conditions.
 */
class AdvancedParameterManager {
public:
    
    /**
     * @brief Parameter conversion and migration patterns for firmware updates
     * 
     * @details When firmware updates change parameter schemas, migration ensures
     *          existing configurations remain valid. Critical for maintaining
     *          vehicle behavior across updates.
     * 
     * @warning Incorrect parameter migration can cause vehicle instability or crashes.
     *          Always validate migration results against expected ranges.
     * 
     * @note This function should be called during system initialization before
     *       any flight-critical systems access their parameters.
     */
    static void demonstrate_parameter_conversion_migration() {
        // Example 1: Converting old single parameter to new grouped parameters
        // Common when refactoring control algorithms or sensor configurations
        
        /**
         * @brief Conversion table for migrating old parameter structure to new format
         * 
         * @details This table maps old parameter keys to new parameter names,
         *          enabling automatic migration during firmware updates.
         *          Essential for preserving user configurations.
         */
        static const AP_Param::ConversionInfo conversion_table[] = {
            // Old key, old group element, type, new name
            { 100, 0, AP_PARAM_FLOAT, "ATTITUDE_P" },           // Old single P gain
            { 101, 0, AP_PARAM_FLOAT, "ATTITUDE_I" },           // Old single I gain  
            { 102, 0, AP_PARAM_FLOAT, "ATTITUDE_D" },           // Old single D gain
            { 200, 1, AP_PARAM_INT16, "SENSOR_TYPE" },          // Sensor configuration
            { 201, 2, AP_PARAM_FLOAT, "SENSOR_SCALE" },         // Sensor scaling factor
        };
        
        // Execute parameter conversion with validation
        AP_Param::convert_old_parameters(conversion_table, 
                                       ARRAY_SIZE(conversion_table));
        
        // Example 2: Converting parameters with scaling for unit changes
        // Critical when changing from degrees to radians, or centimeters to meters
        
        /**
         * @brief Scaled conversion for unit standardization
         * 
         * @details When parameter units change (e.g., degrees to radians),
         *          scaled conversion preserves the actual control behavior
         *          while updating the storage format.
         */
        static const AP_Param::ConversionInfo scaling_table[] = {
            { 300, 0, AP_PARAM_FLOAT, "ROLL_LIMIT_DEG" },       // Convert centi-degrees to degrees
            { 301, 0, AP_PARAM_FLOAT, "PITCH_LIMIT_DEG" },      // Convert centi-degrees to degrees
            { 302, 0, AP_PARAM_FLOAT, "YAW_RATE_MAX" },         // Convert to new units
        };
        
        // Convert with 0.01 scaling factor (centi-degrees to degrees)
        AP_Param::convert_old_parameters_scaled(scaling_table, 
                                               ARRAY_SIZE(scaling_table), 
                                               0.01f);
        
        // Example 3: Width conversion for parameter precision upgrades
        // Allows upgrading INT16 to FLOAT without losing existing values
        
        AP_Float upgraded_param;
        if (upgraded_param.convert_parameter_width(AP_PARAM_INT16)) {
            // Successfully converted from INT16 to FLOAT
            // Previous integer value now available as float
            hal.console->printf("Parameter converted from INT16: %.2f\n", 
                              upgraded_param.get());
        }
        
        // Example 4: Bitmask parameter conversion
        // Special handling for bitmask parameters to preserve bit patterns
        
        AP_Int32 bitmask_param;
        if (bitmask_param.convert_bitmask_parameter_width(AP_PARAM_INT16)) {
            // Bitwise conversion preserves individual flag states
            hal.console->printf("Bitmask parameter converted: 0x%08X\n", 
                              (unsigned)bitmask_param.get());
        }
        
        hal.console->printf("Parameter conversion and migration complete\n");
    }
    
    /**
     * @brief Asynchronous parameter save operations and queue management
     * 
     * @details Demonstrates non-blocking parameter saves crucial for real-time
     *          control systems. Prevents control loop delays while ensuring
     *          parameter persistence.
     * 
     * @warning Asynchronous saves may not complete immediately. Critical parameters
     *          requiring immediate persistence should use synchronous saves.
     * 
     * @note This pattern is essential for high-frequency parameter updates
     *       without compromising flight control performance.
     */
    static void demonstrate_asynchronous_save_operations() {
        // Example 1: Asynchronous save for non-critical parameter updates
        // Ideal for user interface changes, logging preferences, display settings
        
        AP_Float display_brightness;
        display_brightness.set_and_save(0.8f);  // Queues for background save
        
        // Example 2: Batch parameter updates with asynchronous saves
        // Efficient for multiple related parameter changes
        
        AP_Float roll_p, roll_i, roll_d;
        
        // Update multiple parameters atomically
        roll_p.set(0.15f);
        roll_i.set(0.08f);  
        roll_d.set(0.004f);
        
        // Queue all saves asynchronously
        roll_p.save();      // Non-blocking save
        roll_i.save();      // Non-blocking save
        roll_d.save();      // Non-blocking save
        
        // Example 3: Force save with immediate persistence requirement
        // Used for safety-critical parameters that must be preserved
        
        AP_Float battery_failsafe_voltage;
        battery_failsafe_voltage.set(10.5f);    // Critical safety threshold
        battery_failsafe_voltage.save(true);    // Force save even if default value
        
        // Example 4: Synchronous save for critical parameters
        // Blocks until write completes - use sparingly in flight control
        
        AP_Int8 flight_mode;
        flight_mode.set(4);  // Set to AUTO mode
        flight_mode.save_sync(true, true);  // Synchronous save + GCS notification
        
        // Example 5: Managing save queue status and performance
        // Monitor queue depth to prevent overwhelming storage system
        
        // Check EEPROM space before critical saves
        if (AP_Param::get_eeprom_full()) {
            hal.console->printf("WARNING: EEPROM storage full - saves may fail\n");
            // Implement parameter cleanup or user notification
        }
        
        // Monitor storage utilization
        uint16_t used = AP_Param::storage_used();
        uint16_t total = AP_Param::storage_size();
        float utilization = (float)used / total * 100.0f;
        
        hal.console->printf("Storage utilization: %.1f%% (%u/%u bytes)\n", 
                          utilization, used, total);
        
        // Flush all pending saves before system shutdown/reboot
        // Critical for ensuring all parameters are persisted
        AP_Param::flush();
        
        hal.console->printf("Asynchronous parameter operations demonstrated\n");
    }
    
    /**
     * @brief EEPROM space management and storage monitoring examples
     * 
     * @details Demonstrates storage health monitoring, space management,
     *          and error recovery procedures essential for autonomous
     *          vehicle reliability.
     * 
     * @warning EEPROM wear-out can cause parameter loss and system failures.
     *          Implement proactive monitoring and maintenance procedures.
     * 
     * @note Storage management is critical for long-term system reliability
     *       in autonomous vehicles operating in remote locations.
     */
    static void demonstrate_eeprom_management_monitoring() {
        // Example 1: Storage capacity analysis and threshold monitoring
        // Essential for preventing storage exhaustion in long-running systems
        
        uint16_t storage_used = AP_Param::storage_used();
        uint16_t storage_total = AP_Param::storage_size();
        float usage_percent = (float)storage_used / storage_total * 100.0f;
        
        hal.console->printf("EEPROM Storage Analysis:\n");
        hal.console->printf("  Used: %u bytes\n", storage_used);
        hal.console->printf("  Total: %u bytes\n", storage_total);  
        hal.console->printf("  Usage: %.1f%%\n", usage_percent);
        
        // Implement tiered storage alerts for proactive maintenance
        if (usage_percent > 95.0f) {
            hal.console->printf("CRITICAL: Storage >95%% full - immediate action required\n");
            // Trigger parameter cleanup, notify ground control station
        } else if (usage_percent > 85.0f) {
            hal.console->printf("WARNING: Storage >85%% full - consider cleanup\n");
            // Schedule maintenance, log warning for analysis
        } else if (usage_percent > 75.0f) {
            hal.console->printf("INFO: Storage >75%% full - monitor usage\n");
            // Begin monitoring storage growth rate
        }
        
        // Example 2: Storage health monitoring and failure detection
        // Critical for detecting EEPROM wear-out before catastrophic failure
        
        if (StorageManager::storage_failed()) {
            hal.console->printf("CRITICAL: Storage system failure detected!\n");
            
            /**
             * @brief Emergency storage failure recovery procedure
             * 
             * @details When storage fails, implement graceful degradation:
             *          1. Switch to default parameters
             *          2. Notify ground control station
             *          3. Initiate safe landing if in flight
             *          4. Log failure details for analysis
             * 
             * @warning Storage failure during flight is a critical safety event
             *          requiring immediate pilot notification and safe landing.
             */
            
            // Load factory defaults for continued operation
            AP_Param::setup_sketch_defaults();
            
            // Notify all MAVLink connections of storage failure
            // Critical for ground control station awareness
            
            // Log storage failure event with timestamp
            hal.console->printf("Storage failure logged at %lu ms\n", 
                              AP_HAL::millis());
        }
        
        // Example 3: Parameter storage optimization and cleanup
        // Reduces storage usage by removing unused or duplicate parameters
        
        hal.console->printf("Initiating parameter storage optimization...\n");
        
        // Erase all parameters (use with extreme caution)
        // Only for factory reset or severe corruption recovery
        if (false) {  // Safety guard - never enable in production
            AP_Param::erase_all();
            hal.console->printf("All parameters erased - factory reset complete\n");
        }
        
        // Example 4: Storage area mapping and layout analysis
        // Understanding storage allocation helps optimize parameter usage
        
        /**
         * @brief Storage area utilization analysis
         * 
         * @details Different parameter types use different storage areas:
         *          - StorageParam: Core vehicle parameters
         *          - StorageMission: Waypoints and mission data
         *          - StorageRally: Rally points for failsafe
         *          - StorageFence: Geofence boundaries
         */
        
        StorageAccess param_storage(StorageManager::StorageParam);
        StorageAccess mission_storage(StorageManager::StorageMission);
        StorageAccess rally_storage(StorageManager::StorageRally);
        StorageAccess fence_storage(StorageManager::StorageFence);
        
        hal.console->printf("Storage Area Allocation:\n");
        hal.console->printf("  Parameters: %u bytes\n", param_storage.size());
        hal.console->printf("  Mission: %u bytes\n", mission_storage.size());
        hal.console->printf("  Rally: %u bytes\n", rally_storage.size());
        hal.console->printf("  Fence: %u bytes\n", fence_storage.size());
        
        hal.console->printf("EEPROM management and monitoring complete\n");
    }
    
    /**
     * @brief Parameter backup and recovery procedures
     * 
     * @details Demonstrates comprehensive backup creation, validation,
     *          and recovery procedures essential for autonomous vehicle
     *          maintenance and emergency restoration.
     * 
     * @warning Parameter corruption can cause vehicle instability or crashes.
     *          Regular backups and validation are essential for safety.
     * 
     * @note Backup procedures should be integrated into routine maintenance
     *       schedules and pre-flight checks.
     */
    static void demonstrate_parameter_backup_recovery() {
        // Example 1: Complete parameter backup creation
        // Creates comprehensive backup of all system parameters
        
        hal.console->printf("Creating comprehensive parameter backup...\n");
        
        /**
         * @brief Parameter backup structure for complete system state
         * 
         * @details Stores parameter name, type, value, and metadata
         *          enabling complete system restoration after failures.
         */
        struct ParamBackupEntry {
            char name[AP_MAX_NAME_SIZE];
            ap_var_type type;
            float value;
            uint16_t flags;
            bool configured;
        };
        
        // Backup storage (in production, use external storage or ground station)
        const uint16_t MAX_BACKUP_PARAMS = 1000;
        static ParamBackupEntry backup_list[MAX_BACKUP_PARAMS];
        uint16_t backup_count = 0;
        
        // Enumerate all parameters for backup
        AP_Param *param;
        AP_Param::ParamToken token;
        ap_var_type ptype;
        
        // Start parameter enumeration
        param = AP_Param::first(&token, &ptype);
        
        while (param != nullptr && backup_count < MAX_BACKUP_PARAMS) {
            // Extract parameter information
            char param_name[AP_MAX_NAME_SIZE];
            param->copy_name_token(token, param_name, sizeof(param_name));
            
            // Store backup entry
            ParamBackupEntry &entry = backup_list[backup_count];
            strncpy(entry.name, param_name, sizeof(entry.name));
            entry.type = ptype;
            entry.value = param->cast_to_float(ptype);
            entry.configured = param->configured();
            
            backup_count++;
            
            // Continue enumeration
            param = AP_Param::next(&token, &ptype);
        }
        
        hal.console->printf("Backup created: %u parameters stored\n", backup_count);
        
        // Example 2: Parameter validation during backup
        // Ensures backed up parameters are within safe operating ranges
        
        hal.console->printf("Validating backed up parameters...\n");
        uint16_t validation_errors = 0;
        
        for (uint16_t i = 0; i < backup_count; i++) {
            const ParamBackupEntry &entry = backup_list[i];
            bool valid = true;
            
            // Validate critical safety parameters
            if (strncmp(entry.name, "BATT_LOW_VOLT", 13) == 0) {
                if (entry.value < 9.0f || entry.value > 15.0f) {
                    hal.console->printf("ERROR: Invalid battery voltage: %.2f\n", entry.value);
                    valid = false;
                }
            } else if (strncmp(entry.name, "FS_THR_VALUE", 12) == 0) {
                if (entry.value < 900 || entry.value > 2100) {
                    hal.console->printf("ERROR: Invalid failsafe throttle: %.0f\n", entry.value);
                    valid = false;
                }
            }
            
            if (!valid) {
                validation_errors++;
            }
        }
        
        hal.console->printf("Validation complete: %u errors found\n", validation_errors);
        
        // Example 3: Parameter recovery from backup
        // Restores system configuration from previously created backup
        
        hal.console->printf("Demonstrating parameter recovery...\n");
        
        // Recovery would typically be triggered by:
        // - Parameter corruption detection
        // - Factory reset recovery
        // - User-requested configuration restore
        
        uint16_t recovery_count = 0;
        uint16_t recovery_errors = 0;
        
        for (uint16_t i = 0; i < backup_count && i < 10; i++) {  // Limit demo to 10 params
            const ParamBackupEntry &entry = backup_list[i];
            
            // Restore parameter value
            if (AP_Param::set_and_save_by_name(entry.name, entry.value)) {
                recovery_count++;
                hal.console->printf("Restored %s = %.3f\n", entry.name, entry.value);
            } else {
                recovery_errors++;
                hal.console->printf("ERROR: Failed to restore %s\n", entry.name);
            }
        }
        
        hal.console->printf("Recovery complete: %u restored, %u errors\n", 
                          recovery_count, recovery_errors);
        
        // Example 4: Differential backup (changed parameters only)
        // Efficient backup method for frequent parameter monitoring
        
        /**
         * @brief Differential backup tracking structure
         * 
         * @details Tracks parameter changes since last backup,
         *          enabling efficient incremental backups and
         *          change detection for system monitoring.
         */
        struct ParamChangeTracker {
            char name[AP_MAX_NAME_SIZE];
            float last_value;
            uint32_t last_change_time;
        };
        
        static ParamChangeTracker change_tracker[100];
        static uint16_t tracked_count = 0;
        static uint32_t last_backup_time = 0;
        
        // Find parameters that changed since last backup
        uint16_t changed_count = 0;
        uint32_t current_time = AP_HAL::millis();
        
        param = AP_Param::first(&token, &ptype);
        while (param != nullptr && changed_count < 10) {  // Demo limit
            char param_name[AP_MAX_NAME_SIZE];
            param->copy_name_token(token, param_name, sizeof(param_name));
            float current_value = param->cast_to_float(ptype);
            
            // Check if parameter changed
            bool found = false;
            for (uint16_t j = 0; j < tracked_count; j++) {
                if (strncmp(change_tracker[j].name, param_name, sizeof(param_name)) == 0) {
                    if (fabsf(change_tracker[j].last_value - current_value) > 0.001f) {
                        hal.console->printf("Changed: %s %.3f -> %.3f\n", 
                                          param_name, 
                                          change_tracker[j].last_value, 
                                          current_value);
                        change_tracker[j].last_value = current_value;
                        change_tracker[j].last_change_time = current_time;
                        changed_count++;
                    }
                    found = true;
                    break;
                }
            }
            
            // Add new parameter to tracking
            if (!found && tracked_count < ARRAY_SIZE(change_tracker)) {
                strncpy(change_tracker[tracked_count].name, param_name, sizeof(param_name));
                change_tracker[tracked_count].last_value = current_value;
                change_tracker[tracked_count].last_change_time = current_time;
                tracked_count++;
            }
            
            param = AP_Param::next(&token, &ptype);
        }
        
        last_backup_time = current_time;
        hal.console->printf("Differential backup: %u parameters changed\n", changed_count);
        
        hal.console->printf("Parameter backup and recovery procedures complete\n");
    }
    
    /**
     * @brief Parameter enumeration with first()/next() iteration patterns
     * 
     * @details Demonstrates comprehensive parameter traversal techniques
     *          essential for system analysis, debugging, and configuration
     *          management in autonomous vehicle systems.
     * 
     * @warning Parameter enumeration can be CPU intensive. Avoid in
     *          time-critical flight control loops.
     * 
     * @note These patterns are essential for ground control station
     *       integration and system diagnostics.
     */
    static void demonstrate_parameter_enumeration_patterns() {
        hal.console->printf("Demonstrating parameter enumeration patterns...\n");
        
        // Example 1: Basic parameter enumeration with metadata extraction
        // Foundation pattern for all parameter discovery operations
        
        AP_Param *param;
        AP_Param::ParamToken token;
        ap_var_type ptype;
        float default_value;
        
        hal.console->printf("=== Basic Parameter Enumeration ===\n");
        
        // Initialize enumeration
        param = AP_Param::first(&token, &ptype, &default_value);
        uint16_t param_count = 0;
        
        while (param != nullptr && param_count < 20) {  // Limit demo output
            // Extract parameter name
            char param_name[AP_MAX_NAME_SIZE];
            param->copy_name_token(token, param_name, sizeof(param_name));
            
            // Get current value
            float current_value = param->cast_to_float(ptype);
            
            // Check configuration status
            bool is_configured = param->configured();
            
            // Display parameter information
            hal.console->printf("  %-20s: %8.3f (default: %8.3f) %s type=%d\n", 
                              param_name, 
                              current_value, 
                              default_value,
                              is_configured ? "[SET]" : "[DEF]",
                              ptype);
            
            param_count++;
            
            // Continue enumeration
            param = AP_Param::next(&token, &ptype, false, &default_value);
        }
        
        hal.console->printf("Enumerated %u parameters (limited for demo)\n", param_count);
        
        // Example 2: Filtered enumeration - safety-critical parameters only
        // Identifies parameters requiring special handling or validation
        
        hal.console->printf("=== Safety-Critical Parameter Analysis ===\n");
        
        // Reset enumeration
        param = AP_Param::first(&token, &ptype);
        uint16_t safety_param_count = 0;
        
        while (param != nullptr) {
            char param_name[AP_MAX_NAME_SIZE];
            param->copy_name_token(token, param_name, sizeof(param_name));
            
            // Identify safety-critical parameters by name patterns
            bool is_safety_critical = false;
            const char* safety_keywords[] = {
                "FS_",      // Failsafe parameters
                "BATT_",    // Battery monitoring
                "ARMING_",  // Arming checks
                "FENCE_",   // Geofence boundaries
                "RTL_",     // Return-to-launch
                "_MIN",     // Minimum limits
                "_MAX",     // Maximum limits
                "_LAND_"    // Landing parameters
            };
            
            for (uint8_t i = 0; i < ARRAY_SIZE(safety_keywords); i++) {
                if (strstr(param_name, safety_keywords[i]) != nullptr) {
                    is_safety_critical = true;
                    break;
                }
            }
            
            if (is_safety_critical) {
                float value = param->cast_to_float(ptype);
                hal.console->printf("  SAFETY: %-20s = %8.3f\n", param_name, value);
                safety_param_count++;
            }
            
            param = AP_Param::next(&token, &ptype);
        }
        
        hal.console->printf("Identified %u safety-critical parameters\n", safety_param_count);
        
        // Example 3: Scalar-only enumeration for value analysis
        // Focuses on numeric parameters excluding groups and vectors
        
        hal.console->printf("=== Scalar Parameter Statistics ===\n");
        
        // Reset enumeration for scalars only
        param = AP_Param::first(&token, &ptype);
        float min_value = FLT_MAX;
        float max_value = -FLT_MAX;
        float sum_values = 0.0f;
        uint16_t scalar_count = 0;
        uint16_t configured_count = 0;
        
        while (param != nullptr) {
            // Use next_scalar for scalar-only enumeration
            param = AP_Param::next_scalar(&token, &ptype);
            if (param == nullptr) break;
            
            float value = param->cast_to_float(ptype);
            
            // Update statistics
            if (value < min_value) min_value = value;
            if (value > max_value) max_value = value;
            sum_values += value;
            scalar_count++;
            
            if (param->configured()) {
                configured_count++;
            }
        }
        
        if (scalar_count > 0) {
            float average = sum_values / scalar_count;
            hal.console->printf("  Scalar parameters: %u total, %u configured\n", 
                              scalar_count, configured_count);
            hal.console->printf("  Value range: %.3f to %.3f (avg: %.3f)\n", 
                              min_value, max_value, average);
        }
        
        // Example 4: Parameter tree traversal with group analysis
        // Understanding parameter hierarchy for system architecture analysis
        
        hal.console->printf("=== Parameter Tree Structure ===\n");
        
        /**
         * @brief Parameter group analysis structure
         * 
         * @details Tracks parameter organization by group prefixes,
         *          helping understand system architecture and
         *          component relationships.
         */
        struct GroupStats {
            char prefix[16];
            uint16_t count;
            uint16_t configured;
        };
        
        GroupStats group_stats[50];  // Support up to 50 groups
        uint16_t group_count = 0;
        
        // Reset enumeration
        param = AP_Param::first(&token, &ptype);
        
        while (param != nullptr) {
            char param_name[AP_MAX_NAME_SIZE];
            param->copy_name_token(token, param_name, sizeof(param_name));
            
            // Extract group prefix (everything before first underscore)
            char group_prefix[16] = {0};
            char *underscore = strchr(param_name, '_');
            if (underscore != nullptr) {
                size_t prefix_len = MIN(underscore - param_name, sizeof(group_prefix) - 1);
                strncpy(group_prefix, param_name, prefix_len);
            } else {
                strncpy(group_prefix, "ROOT", sizeof(group_prefix) - 1);
            }
            
            // Find or create group entry
            bool found = false;
            for (uint16_t i = 0; i < group_count; i++) {
                if (strncmp(group_stats[i].prefix, group_prefix, sizeof(group_prefix)) == 0) {
                    group_stats[i].count++;
                    if (param->configured()) {
                        group_stats[i].configured++;
                    }
                    found = true;
                    break;
                }
            }
            
            if (!found && group_count < ARRAY_SIZE(group_stats)) {
                strncpy(group_stats[group_count].prefix, group_prefix, sizeof(group_prefix));
                group_stats[group_count].count = 1;
                group_stats[group_count].configured = param->configured() ? 1 : 0;
                group_count++;
            }
            
            param = AP_Param::next(&token, &ptype);
        }
        
        // Display group statistics
        for (uint16_t i = 0; i < group_count && i < 15; i++) {  // Limit demo output
            hal.console->printf("  Group %-8s: %3u params (%3u configured)\n", 
                              group_stats[i].prefix, 
                              group_stats[i].count,
                              group_stats[i].configured);
        }
        
        hal.console->printf("Parameter enumeration patterns complete\n");
    }
    
    /**
     * @brief Integration with MAVLink parameter protocol
     * 
     * @details Demonstrates parameter protocol integration essential for
     *          ground control station communication and remote configuration
     *          management in autonomous vehicle systems.
     * 
     * @warning MAVLink parameter operations must respect safety interlocks
     *          and flight state restrictions to prevent dangerous configurations.
     * 
     * @note This integration is critical for operational autonomous vehicles
     *       requiring remote configuration and monitoring capabilities.
     */
    static void demonstrate_mavlink_parameter_integration() {
        hal.console->printf("Demonstrating MAVLink parameter integration...\n");
        
        // Example 1: Parameter discovery for ground control station
        // Provides complete parameter list for GCS parameter editors
        
        hal.console->printf("=== Parameter Discovery for GCS ===\n");
        
        uint16_t total_params = AP_Param::count_parameters();
        hal.console->printf("Total parameters available to GCS: %u\n", total_params);
        
        // Example 2: Parameter validation for MAVLink SET operations
        // Ensures remote parameter changes are safe and valid
        
        /**
         * @brief MAVLink parameter set validation
         * 
         * @details Before accepting parameter changes via MAVLink,
         *          validate against safety constraints, operational
         *          limits, and current flight state.
         * 
         * @warning Invalid parameter changes can cause vehicle instability
         *          or crashes. Always validate before applying changes.
         */
        
        // Simulate MAVLink parameter set request
        const char* test_param_name = "TEST_PARAM";
        float requested_value = 1.5f;
        
        // Find parameter by name
        ap_var_type param_type;
        uint16_t param_flags;
        AP_Param *target_param = AP_Param::find(test_param_name, &param_type, &param_flags);
        
        bool set_allowed = false;
        if (target_param != nullptr) {
            // Check if parameter allows MAVLink modification
            if (target_param->allow_set_via_mavlink(param_flags)) {
                // Additional safety checks for critical parameters
                if (strstr(test_param_name, "BATT_LOW_VOLT") != nullptr) {
                    // Battery voltage must be within safe range
                    if (requested_value >= 9.0f && requested_value <= 15.0f) {
                        set_allowed = true;
                    } else {
                        hal.console->printf("ERROR: Battery voltage %.2f outside safe range\n", 
                                          requested_value);
                    }
                } else {
                    set_allowed = true;  // Non-critical parameter
                }
            } else {
                hal.console->printf("ERROR: Parameter %s is read-only or internal use only\n", 
                                  test_param_name);
            }
        } else {
            hal.console->printf("ERROR: Parameter %s not found\n", test_param_name);
        }
        
        if (set_allowed) {
            hal.console->printf("Parameter %s = %.3f (validated for MAVLink set)\n", 
                              test_param_name, requested_value);
        }
        
        // Example 3: Parameter get operations for telemetry
        // Efficient parameter value retrieval for status reporting
        
        hal.console->printf("=== Parameter Telemetry Integration ===\n");
        
        // Common parameters requested by ground control stations
        const char* telemetry_params[] = {
            "SYSID_THISMAV",     // System ID
            "BATT_MONITOR",      // Battery monitoring type
            "GPS_TYPE",          // GPS receiver type
            "COMPASS_USE",       // Compass usage setting
            "ARMING_CHECK"       // Pre-arm check configuration
        };
        
        for (uint8_t i = 0; i < ARRAY_SIZE(telemetry_params); i++) {
            float param_value;
            if (AP_Param::get(telemetry_params[i], param_value)) {
                hal.console->printf("  %-15s: %.3f\n", telemetry_params[i], param_value);
            } else {
                hal.console->printf("  %-15s: NOT FOUND\n", telemetry_params[i]);
            }
        }
        
        // Example 4: Parameter notification system for GCS updates
        // Ensures ground control stations receive parameter change notifications
        
        /**
         * @brief Parameter change notification workflow
         * 
         * @details When parameters change (locally or via MAVLink),
         *          notify all connected ground control stations to
         *          maintain synchronization and situational awareness.
         */
        
        // Simulate parameter change with notification
        AP_Float notification_test;
        float old_value = notification_test.get();
        notification_test.set_and_save(old_value + 0.1f);
        
        // Trigger GCS notification (normally automatic)
        notification_test.notify();
        hal.console->printf("Parameter change notification sent to GCS\n");
        
        // Example 5: Parameter streaming for continuous monitoring
        // Supports real-time parameter monitoring in ground stations
        
        hal.console->printf("=== Parameter Streaming Configuration ===\n");
        
        // Parameter streaming typically configured by GCS request
        // Stream critical parameters at different rates based on importance
        
        struct ParamStreamConfig {
            const char* name;
            uint8_t stream_rate_hz;  // 0 = no streaming, 1-10 Hz typical
            bool critical;
        };
        
        ParamStreamConfig stream_config[] = {
            {"BATT_VOLT", 1, true},          // Battery voltage - 1 Hz
            {"GPS_NSAT", 1, true},           // GPS satellite count - 1 Hz  
            {"ARMING_CHECK", 0, false},      // Arming checks - on change only
            {"SYSID_THISMAV", 0, false},     // System ID - on change only
        };
        
        for (uint8_t i = 0; i < ARRAY_SIZE(stream_config); i++) {
            const ParamStreamConfig &config = stream_config[i];
            hal.console->printf("  %-15s: %s @ %u Hz%s\n", 
                              config.name,
                              config.stream_rate_hz > 0 ? "STREAM" : "ON_CHANGE",
                              config.stream_rate_hz,
                              config.critical ? " [CRITICAL]" : "");
        }
        
        hal.console->printf("MAVLink parameter integration demonstration complete\n");
    }
    
    /**
     * @brief Parameter validation and safety checking in critical systems
     * 
     * @details Demonstrates comprehensive parameter validation essential for
     *          safety-critical autonomous vehicle systems. Prevents dangerous
     *          configurations that could lead to vehicle loss or injury.
     * 
     * @warning Insufficient parameter validation is a leading cause of
     *          autonomous vehicle accidents. Implement comprehensive checks.
     * 
     * @note Safety validation must be performed at multiple stages:
     *       parameter load, runtime changes, and pre-flight checks.
     */
    static void demonstrate_safety_critical_validation() {
        hal.console->printf("Demonstrating safety-critical parameter validation...\n");
        
        // Example 1: Battery failsafe parameter validation
        // Critical for preventing battery exhaustion and vehicle loss
        
        hal.console->printf("=== Battery Safety Parameter Validation ===\n");
        
        /**
         * @brief Battery parameter safety validation framework
         * 
         * @details Battery failsafe parameters directly impact vehicle safety.
         *          Invalid settings can cause premature shutdowns or allow
         *          dangerous battery depletion.
         * 
         * @warning Battery parameter errors can cause:
         *          - Premature emergency landings
         *          - Vehicle loss due to battery exhaustion
         *          - Fire risk from over-discharged batteries
         */
        
        struct BatteryParamValidator {
            const char* param_name;
            float min_safe_value;
            float max_safe_value;
            float recommended_value;
            bool critical_safety;
        };
        
        BatteryParamValidator battery_validators[] = {
            {"BATT_LOW_VOLT",  9.0f,  15.0f, 10.5f, true},   // Low voltage threshold
            {"BATT_CRT_VOLT",  8.0f,  14.0f,  9.5f, true},   // Critical voltage threshold
            {"BATT_LOW_MAH",   0.0f, 50000.0f, 1000.0f, false}, // Low capacity threshold
            {"BATT_CRT_MAH",   0.0f, 50000.0f,  500.0f, false}, // Critical capacity threshold
        };
        
        uint16_t battery_validation_errors = 0;
        
        for (uint8_t i = 0; i < ARRAY_SIZE(battery_validators); i++) {
            const BatteryParamValidator &validator = battery_validators[i];
            
            float param_value;
            if (AP_Param::get(validator.param_name, param_value)) {
                bool valid = (param_value >= validator.min_safe_value && 
                             param_value <= validator.max_safe_value);
                
                if (!valid) {
                    battery_validation_errors++;
                    hal.console->printf("  ERROR: %s = %.2f (range: %.2f-%.2f)%s\n",
                                      validator.param_name,
                                      param_value,
                                      validator.min_safe_value,
                                      validator.max_safe_value,
                                      validator.critical_safety ? " [CRITICAL]" : "");
                    
                    // Auto-correct critical safety parameters
                    if (validator.critical_safety) {
                        AP_Param::set_and_save_by_name(validator.param_name, 
                                                     validator.recommended_value);
                        hal.console->printf("    AUTO-CORRECTED to %.2f\n", 
                                          validator.recommended_value);
                    }
                } else {
                    hal.console->printf("  OK: %s = %.2f\n", 
                                      validator.param_name, param_value);
                }
            } else {
                hal.console->printf("  WARNING: %s not found\n", validator.param_name);
            }
        }
        
        // Cross-parameter validation for battery thresholds
        float low_volt, crit_volt;
        if (AP_Param::get("BATT_LOW_VOLT", low_volt) && 
            AP_Param::get("BATT_CRT_VOLT", crit_volt)) {
            
            if (crit_volt >= low_volt) {
                battery_validation_errors++;
                hal.console->printf("  ERROR: Critical voltage (%.2f) >= Low voltage (%.2f)\n",
                                  crit_volt, low_volt);
                
                // Auto-correct dangerous configuration
                float safe_crit_volt = low_volt - 0.5f;
                AP_Param::set_and_save_by_name("BATT_CRT_VOLT", safe_crit_volt);
                hal.console->printf("    AUTO-CORRECTED BATT_CRT_VOLT to %.2f\n", safe_crit_volt);
            }
        }
        
        hal.console->printf("Battery validation: %u errors found and corrected\n", 
                          battery_validation_errors);
        
        // Example 2: Flight control parameter validation  
        // Ensures stable flight control configuration
        
        hal.console->printf("=== Flight Control Safety Validation ===\n");
        
        /**
         * @brief Flight control parameter safety limits
         * 
         * @details Control gains outside safe ranges can cause:
         *          - Vehicle oscillation and instability
         *          - Control surface saturation
         *          - Pilot control authority loss
         *          - Structural damage from excessive control responses
         */
        
        struct ControlParamValidator {
            const char* param_name;
            float min_value;
            float max_value;
            const char* safety_note;
        };
        
        ControlParamValidator control_validators[] = {
            {"PSC_POSZ_P", 0.1f, 2.0f, "Position Z P gain"},
            {"PSC_VELZ_P", 1.0f, 8.0f, "Velocity Z P gain"}, 
            {"ATC_RAT_RLL_P", 0.01f, 0.5f, "Roll rate P gain"},
            {"ATC_RAT_PIT_P", 0.01f, 0.5f, "Pitch rate P gain"},
            {"ATC_RAT_YAW_P", 0.01f, 1.0f, "Yaw rate P gain"},
        };
        
        uint16_t control_validation_errors = 0;
        
        for (uint8_t i = 0; i < ARRAY_SIZE(control_validators); i++) {
            const ControlParamValidator &validator = control_validators[i];
            
            float param_value;
            if (AP_Param::get(validator.param_name, param_value)) {
                bool valid = (param_value >= validator.min_value && 
                             param_value <= validator.max_value);
                
                if (!valid) {
                    control_validation_errors++;
                    hal.console->printf("  ERROR: %s = %.4f (safe range: %.4f-%.4f) - %s\n",
                                      validator.param_name,
                                      param_value,
                                      validator.min_value,
                                      validator.max_value,
                                      validator.safety_note);
                } else {
                    hal.console->printf("  OK: %s = %.4f - %s\n", 
                                      validator.param_name, param_value, validator.safety_note);
                }
            }
        }
        
        hal.console->printf("Control validation: %u errors found\n", control_validation_errors);
        
        // Example 3: Geofence and failsafe parameter validation
        // Ensures proper emergency response configuration
        
        hal.console->printf("=== Geofence and Failsafe Validation ===\n");
        
        /**
         * @brief Failsafe parameter consistency validation
         * 
         * @details Failsafe parameters must be configured consistently
         *          to ensure proper emergency response. Inconsistent
         *          settings can prevent failsafe activation or cause
         *          inappropriate responses.
         */
        
        // Validate RC failsafe configuration
        float fs_thr_enable, fs_thr_value;
        if (AP_Param::get("FS_THR_ENABLE", fs_thr_enable) && 
            AP_Param::get("FS_THR_VALUE", fs_thr_value)) {
            
            if (fs_thr_enable > 0 && (fs_thr_value < 800 || fs_thr_value > 2200)) {
                hal.console->printf("  ERROR: Invalid failsafe throttle value: %.0f\n", fs_thr_value);
                // Auto-correct to safe default
                AP_Param::set_and_save_by_name("FS_THR_VALUE", 975.0f);
                hal.console->printf("    AUTO-CORRECTED to 975\n");
            } else {
                hal.console->printf("  OK: RC failsafe configuration valid\n");
            }
        }
        
        // Validate geofence boundaries
        float fence_enable, fence_radius, fence_alt_max;
        if (AP_Param::get("FENCE_ENABLE", fence_enable) &&
            AP_Param::get("FENCE_RADIUS", fence_radius) &&
            AP_Param::get("FENCE_ALT_MAX", fence_alt_max)) {
            
            if (fence_enable > 0) {
                if (fence_radius > 0 && fence_radius < 10.0f) {
                    hal.console->printf("  WARNING: Fence radius %.1fm very small\n", fence_radius);
                }
                if (fence_alt_max > 0 && fence_alt_max < 10.0f) {
                    hal.console->printf("  WARNING: Fence altitude %.1fm very low\n", fence_alt_max);
                }
                hal.console->printf("  OK: Geofence enabled with radius=%.1fm, alt=%.1fm\n",
                                  fence_radius, fence_alt_max);
            }
        }
        
        // Example 4: Runtime parameter change validation
        // Prevents dangerous parameter changes during flight
        
        hal.console->printf("=== Runtime Change Validation ===\n");
        
        /**
         * @brief Flight state aware parameter validation
         * 
         * @details Some parameters must not be changed during flight
         *          as they could cause immediate instability or loss
         *          of control. Implement flight state checking.
         * 
         * @warning Changing control gains during flight can cause:
         *          - Immediate vehicle instability
         *          - Control authority loss
         *          - Structural damage from oscillations
         */
        
        // Simulate flight state check (normally from vehicle object)
        bool vehicle_armed = false;  // Would get from actual system state
        bool in_flight = false;      // Would get from actual system state
        
        const char* flight_sensitive_params[] = {
            "ATC_RAT_RLL_P",    // Roll rate P gain
            "ATC_RAT_PIT_P",    // Pitch rate P gain  
            "ATC_RAT_YAW_P",    // Yaw rate P gain
            "PSC_POSZ_P",       // Position Z P gain
            "MOT_SPIN_MIN",     // Motor spin minimum
            "MOT_SPIN_MAX",     // Motor spin maximum
        };
        
        for (uint8_t i = 0; i < ARRAY_SIZE(flight_sensitive_params); i++) {
            const char* param_name = flight_sensitive_params[i];
            
            // Check if parameter change would be safe
            bool change_allowed = true;
            const char* restriction = "OK";
            
            if (in_flight) {
                change_allowed = false;
                restriction = "BLOCKED - IN FLIGHT";
            } else if (vehicle_armed) {
                change_allowed = false;
                restriction = "BLOCKED - ARMED";
            }
            
            hal.console->printf("  %-15s: %s\n", param_name, restriction);
        }
        
        hal.console->printf("Safety-critical parameter validation complete\n");
    }
};

/**
 * @brief Main demonstration function for advanced AP_Param usage
 * 
 * @details Orchestrates all advanced parameter management demonstrations
 *          in a logical sequence that mirrors real-world usage patterns
 *          in autonomous vehicle systems.
 * 
 * @note This function would typically be called during system initialization
 *       or as part of a comprehensive system health check procedure.
 */
void demonstrate_advanced_param_usage() {
    hal.console->printf("\n=== ArduPilot Advanced Parameter Management Demonstration ===\n");
    hal.console->printf("This demonstrates comprehensive parameter management for autonomous vehicles\n\n");
    
    // 1. Parameter conversion and migration - essential for firmware updates
    AdvancedParameterManager::demonstrate_parameter_conversion_migration();
    hal.console->printf("\n");
    
    // 2. Asynchronous operations - critical for real-time performance
    AdvancedParameterManager::demonstrate_asynchronous_save_operations();
    hal.console->printf("\n");
    
    // 3. EEPROM management - essential for long-term reliability
    AdvancedParameterManager::demonstrate_eeprom_management_monitoring();
    hal.console->printf("\n");
    
    // 4. Backup and recovery - critical for operational continuity
    AdvancedParameterManager::demonstrate_parameter_backup_recovery();
    hal.console->printf("\n");
    
    // 5. Parameter enumeration - foundation for system analysis
    AdvancedParameterManager::demonstrate_parameter_enumeration_patterns();
    hal.console->printf("\n");
    
    // 6. MAVLink integration - essential for ground control station support
    AdvancedParameterManager::demonstrate_mavlink_parameter_integration();
    hal.console->printf("\n");
    
    // 7. Safety validation - critical for autonomous vehicle safety
    AdvancedParameterManager::demonstrate_safety_critical_validation();
    hal.console->printf("\n");
    
    hal.console->printf("=== Advanced Parameter Management Demonstration Complete ===\n");
    hal.console->printf("All parameter management patterns demonstrated successfully.\n");
    hal.console->printf("These techniques are essential for safe autonomous vehicle operation.\n\n");
}

/**
 * @brief Example integration with autonomous vehicle main loop
 * 
 * @details Shows how advanced parameter management integrates with
 *          the main vehicle control loop and safety monitoring systems.
 * 
 * @note This would typically be integrated into the vehicle's main
 *       loop or initialization sequence.
 */
void example_main_loop_integration() {
    static uint32_t last_param_check = 0;
    static uint32_t last_storage_check = 0;
    static uint32_t last_backup_check = 0;
    
    uint32_t now = AP_HAL::millis();
    
    // Periodic parameter validation (every 10 seconds)
    if (now - last_param_check > 10000) {
        // Quick safety-critical parameter validation
        // Only check parameters that could affect immediate safety
        
        float battery_voltage;
        if (AP_Param::get("BATT_LOW_VOLT", battery_voltage)) {
            if (battery_voltage < 9.0f || battery_voltage > 15.0f) {
                hal.console->printf("WARNING: Invalid battery voltage threshold: %.2f\n", 
                                  battery_voltage);
                // Trigger corrective action or user notification
            }
        }
        
        last_param_check = now;
    }
    
    // Periodic storage health monitoring (every 60 seconds)
    if (now - last_storage_check > 60000) {
        // Monitor EEPROM health and usage
        uint16_t storage_used = AP_Param::storage_used();
        uint16_t storage_total = AP_Param::storage_size();
        float usage_percent = (float)storage_used / storage_total * 100.0f;
        
        if (usage_percent > 90.0f) {
            hal.console->printf("WARNING: Parameter storage %.1f%% full\n", usage_percent);
            // Trigger maintenance notification
        }
        
        if (StorageManager::storage_failed()) {
            hal.console->printf("CRITICAL: Parameter storage failure detected!\n");
            // Trigger emergency procedures
        }
        
        last_storage_check = now;
    }
    
    // Periodic parameter backup (every 5 minutes)
    if (now - last_backup_check > 300000) {
        // Create incremental backup of changed parameters
        // This would normally be more sophisticated
        hal.console->printf("INFO: Periodic parameter backup initiated\n");
        
        last_backup_check = now;
    }
}

/**
 * @brief Safety-critical parameter change notification system
 * 
 * @details Demonstrates how to implement parameter change monitoring
 *          for safety-critical systems requiring immediate notification
 *          of configuration changes.
 * 
 * @param param_name Name of the parameter that changed
 * @param old_value Previous parameter value
 * @param new_value New parameter value
 * 
 * @warning Parameter changes during flight can cause vehicle instability.
 *          Always validate flight state before allowing changes.
 */
void safety_critical_param_change_handler(const char* param_name, 
                                        float old_value, 
                                        float new_value) {
    
    // Log all parameter changes for audit trail
    hal.console->printf("PARAM_CHANGE: %s %.3f -> %.3f at %lu ms\n", 
                      param_name, old_value, new_value, AP_HAL::millis());
    
    // Special handling for safety-critical parameters
    bool is_safety_critical = false;
    
    if (strstr(param_name, "BATT_") != nullptr ||
        strstr(param_name, "FS_") != nullptr ||
        strstr(param_name, "ARMING_") != nullptr) {
        is_safety_critical = true;
    }
    
    if (is_safety_critical) {
        hal.console->printf("SAFETY_ALERT: Critical parameter %s changed\n", param_name);
        
        // Immediate validation of new value
        bool value_safe = true;
        
        if (strstr(param_name, "BATT_LOW_VOLT") != nullptr) {
            if (new_value < 9.0f || new_value > 15.0f) {
                value_safe = false;
            }
        }
        
        if (!value_safe) {
            hal.console->printf("ERROR: Unsafe parameter value detected - reverting\n");
            // Revert to old value immediately
            AP_Param::set_and_save_by_name(param_name, old_value);
        } else {
            // Notify ground control station of critical parameter change
            hal.console->printf("INFO: Critical parameter change validated and accepted\n");
        }
    }
}

/* End of advanced_usage.cpp */