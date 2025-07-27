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
 * @file AP_ParamT.cpp
 * @brief Template parameter implementation for ArduPilot's persistent parameter system
 * 
 * @details This file implements template-based parameter classes that provide type-safe
 *          persistent parameter storage with specialized handling for scalar (AP_ParamTBase)
 *          and vector (AP_ParamV) parameter types. The template system supports real-time
 *          parameter modification, Ground Control Station (GCS) integration, and optimized
 *          EEPROM storage operations.
 * 
 * @section template_architecture Template Parameter Architecture
 * 
 * The parameter system uses two primary template classes:
 * - AP_ParamTBase<T, PT>: Base template for scalar types (float, int8_t, int16_t, int32_t)
 * - AP_ParamV<T, PT>: Template for vector/complex types (Vector3f)
 * 
 * Both templates provide consistent interfaces for:
 * - Value setting with change detection
 * - Ground Control Station notification
 * - Persistent EEPROM storage
 * - Default value management
 * - Configuration-dependent behavior
 * 
 * @section floating_point_handling Floating-Point Tolerance and Comparison
 * 
 * Special attention is given to floating-point parameter handling:
 * - Direct comparison using == operator is suppressed via GCC pragmas
 * - FLT_EPSILON tolerance used for save decision logic
 * - Explicit comparison pragmas prevent compiler warnings
 * - Template specialization ensures type-safe operations
 * 
 * @section gcs_integration Ground Control Station Integration
 * 
 * Parameter changes trigger MAVLink notifications to connected ground stations:
 * - set_and_notify() methods send PARAM_VALUE messages
 * - notify() function integrated with GCS_MAVLink subsystem  
 * - Real-time parameter synchronization with Mission Planner, QGroundControl
 * - Parameter metadata and validation shared with ground stations
 * 
 * @section storage_optimization EEPROM Storage Optimization
 * 
 * Template methods implement intelligent storage decisions:
 * - set_and_save() with forced save logic based on epsilon comparison
 * - set_and_save_ifchanged() minimizes EEPROM wear through change detection
 * - Tolerance-based save forcing prevents unnecessary write operations
 * - Background save queue integration for non-blocking operation
 * 
 * @warning These template implementations are instantiated for specific types
 *          at the end of this file and should not be modified without careful
 *          consideration of type safety and memory usage implications
 * 
 * @note Template specializations provide optimized behavior for common parameter
 *       types while maintaining consistent API across all parameter categories
 * 
 * @author ArduPilot Development Team
 * @since ArduPilot 3.0
 */

#include "AP_Param.h"
#include <AP_Math/AP_Math.h>

/*
 * @section template_implementation Template Parameter Type Implementation
 * 
 * This section provides concrete implementations of template parameter methods
 * for both scalar (AP_ParamTBase) and vector (AP_ParamV) parameter types.
 * Each implementation includes specialized logic for type safety, floating-point
 * precision handling, and integration with ArduPilot's parameter management
 * subsystems including Ground Control Station communication and persistent storage.
 */

/**
 * @brief Set parameter value for ENABLE-type parameters with change invalidation
 * 
 * @details This method is specifically designed for enable/disable parameters
 *          (typically using AP_PARAM_FLAG_ENABLE) that control feature activation.
 *          When the parameter value changes, it invalidates any cached counts or
 *          state that depend on the enable status, ensuring dependent systems
 *          recalculate their behavior based on the new setting.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @param[in] v New parameter value to set
 * 
 * @section pragma_usage GCC Pragma Usage for Float Comparison
 * 
 * The implementation uses GCC diagnostic pragmas to suppress "-Wfloat-equal"
 * warnings when directly comparing floating-point values:
 * 
 * Rationale for direct comparison:
 * - Enable parameters often use exact values (0.0 for disabled, 1.0 for enabled)
 * - Direct comparison is appropriate for discrete enable/disable logic
 * - Previous parameter assignment ensures known precision characteristics
 * - Performance critical path requires minimal computational overhead
 * 
 * @section change_detection Change Detection Logic
 * 
 * Change detection serves multiple purposes:
 * - Prevents unnecessary invalidation when value hasn't changed
 * - Triggers dependent system updates only when required
 * - Optimizes performance by avoiding redundant recalculations
 * - Maintains system state consistency across parameter updates
 * 
 * @section enable_semantics Enable Parameter Semantics
 * 
 * Enable parameters typically follow these conventions:
 * - 0 or 0.0: Feature disabled
 * - Non-zero: Feature enabled (often 1 or 1.0)
 * - Some features use positive values for different enable modes
 * 
 * @note This method does not trigger GCS notification or EEPROM storage.
 *       Use set_and_notify() or set_and_save() for those requirements.
 * 
 * @warning The value assignment occurs regardless of change status to ensure
 *          parameter consistency, but invalidation only occurs on actual changes
 * 
 * @see invalidate_count() for dependent system cache invalidation
 * @see set_and_notify() for GCS-synchronized parameter updates
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_enable(const T &v) {
    /*
     * Suppress GCC warning about direct floating-point comparison.
     * For enable parameters, direct comparison is intentional and appropriate
     * since we're checking for exact value matches in discrete enable/disable logic.
     */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (v != _value) {
#pragma GCC diagnostic pop
        /*
         * Invalidate any cached counts or state that depend on this enable parameter.
         * This ensures that subsystems recalculate their behavior when the enable
         * status changes, maintaining consistency across the parameter system.
         */
        invalidate_count();
    }
    // Always update the parameter value to ensure consistency
    _value = v;
}

/**
 * @brief Set default value for unconfigured parameters with conditional application
 * 
 * @details This method establishes default parameter values while preserving any
 *          existing user-configured values. It's designed for initialization scenarios
 *          where parameters should only be set if they haven't been explicitly
 *          configured by the user, ensuring that custom parameter settings are
 *          never overwritten by default value assignments.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @param[in] v Default value to apply if parameter is unconfigured
 * 
 * @section default_handling Default Value Handling System
 * 
 * The method operates in two phases:
 * 1. Default Registration (if AP_PARAM_DEFAULTS_ENABLED):
 *    - Registers the default value in the system's default value database
 *    - Enables ground stations to display default values to users
 *    - Supports parameter reset and factory default functionality
 *    - Maintains default value history for parameter validation
 * 
 * 2. Conditional Application:
 *    - Checks parameter configuration status via configured()
 *    - Only applies default if parameter has never been user-configured
 *    - Preserves existing values that were explicitly set by users
 *    - Ensures deterministic initialization behavior
 * 
 * @section configuration_dependent Configuration-Dependent Behavior
 * 
 * Behavior varies based on compile-time configuration:
 * 
 * AP_PARAM_DEFAULTS_ENABLED = 1 (typical production build):
 * - Default values registered for GCS display and reset functionality
 * - add_default() called to maintain system default value database
 * - Full default value management including reset-to-defaults capability
 * - Ground stations can show parameter defaults and deviation indicators
 * 
 * AP_PARAM_DEFAULTS_ENABLED = 0 (minimal embedded build):
 * - Default registration skipped to conserve memory and processing
 * - Only conditional application logic executes
 * - Reduced functionality but lower resource usage
 * - Suitable for resource-constrained flight controllers
 * 
 * @section configuration_detection Configuration Status Detection
 * 
 * The configured() method determines if a parameter has been set:
 * - Returns true if parameter exists in EEPROM with valid data
 * - Returns false for factory-fresh parameters or after EEPROM clear
 * - Considers parameter flags and metadata for configuration status
 * - Integrates with parameter loading and validation systems
 * 
 * @section usage_patterns Common Usage Patterns
 * 
 * Library Initialization:
 * @code
 * // Set conservative defaults during library initialization
 * param_timeout.set_default(5.0f);
 * param_max_rate.set_default(10);
 * @endcode
 * 
 * Vehicle-Specific Configuration:
 * @code
 * // Apply vehicle-type-specific defaults
 * if (vehicle_type == MULTICOPTER) {
 *     motor_pwm_min.set_default(1000);
 * }
 * @endcode
 * 
 * @note This method does not trigger GCS notification or force EEPROM storage.
 *       Default values are applied silently to avoid parameter change notifications
 *       during system initialization.
 * 
 * @warning Always call this method before set_and_notify() or set_and_save()
 *          to ensure proper default value registration in builds with defaults enabled
 * 
 * @see configured() for parameter configuration status detection
 * @see add_default() for default value database management
 * @see set_and_default() for combined default setting and value assignment
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_default(const T &v) {
#if AP_PARAM_DEFAULTS_ENABLED
    /*
     * Register this default value in the system's default value database.
     * This enables ground control stations to display default values and
     * provides support for parameter reset functionality. The cast to float
     * provides a common storage type for all parameter defaults.
     */
    add_default(this, (float)v);
#endif
    /*
     * Only apply the default value if the parameter hasn't been configured.
     * This preserves any existing user-configured values while ensuring that
     * unconfigured parameters receive appropriate default values during
     * system initialization.
     */
    if (!configured()) {
        set(v);
    }
}

/**
 * @brief Set parameter value and register as default unconditionally
 * 
 * @details This method performs both default value registration and immediate
 *          parameter value assignment in a single operation. Unlike set_default(),
 *          this method always applies the provided value regardless of the
 *          parameter's configuration status, making it suitable for forced
 *          initialization scenarios and factory reset operations.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @param[in] v Value to set as both current parameter value and default
 * 
 * @section combined_operation Combined Default and Value Setting
 * 
 * This method combines two distinct operations:
 * 1. Default Registration: Registers the value in the system default database
 * 2. Value Assignment: Immediately sets the parameter to the specified value
 * 
 * Key differences from set_default():
 * - Always applies the value (no configuration status check)
 * - Suitable for factory reset and forced initialization scenarios
 * - Overwrites any existing parameter values
 * - Ensures parameter value matches registered default
 * 
 * @section use_cases Typical Use Cases
 * 
 * Factory Reset Operations:
 * @code
 * // Restore all parameters to factory defaults
 * for (auto& param : critical_params) {
 *     param.set_and_default(factory_value);
 * }
 * @endcode
 * 
 * Firmware Upgrade Initialization:
 * @code
 * // Ensure new parameters have proper defaults
 * new_feature_param.set_and_default(1.0f);
 * @endcode
 * 
 * Board-Specific Initialization:
 * @code
 * // Set board-specific calibration values
 * compass_offset_x.set_and_default(board_cal_x);
 * @endcode
 * 
 * @section configuration_behavior Configuration-Dependent Default Registration
 * 
 * Default registration behavior depends on AP_PARAM_DEFAULTS_ENABLED:
 * 
 * When enabled (typical builds):
 * - add_default() registers value for GCS default display
 * - Ground stations can show parameter defaults and reset functionality
 * - Supports parameter validation and range checking
 * - Enables comparison between current and default values
 * 
 * When disabled (minimal builds):
 * - Default registration skipped to save memory
 * - Value assignment still occurs normally
 * - Reduced functionality but lower resource usage
 * 
 * @section memory_considerations Memory and Performance Impact
 * 
 * This method has minimal performance impact:
 * - Single function call overhead for value assignment
 * - Optional default registration (compile-time dependent)
 * - No EEPROM access or GCS notification overhead
 * - Suitable for initialization-time bulk parameter setting
 * 
 * @note This method does not trigger GCS notification or EEPROM storage.
 *       Use set_and_notify() or set_and_save() if those behaviors are required
 *       in addition to default registration.
 * 
 * @warning This method overwrites existing parameter values without checking
 *          configuration status. Use set_default() to preserve user-configured values.
 * 
 * @see set_default() for conditional default application
 * @see set() for basic value assignment without default registration
 * @see add_default() for default value database management
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_default(const T &v) {
#if AP_PARAM_DEFAULTS_ENABLED
    /*
     * Register this value as the system default. This enables ground control
     * stations to display default values and provides support for parameter
     * reset functionality. The cast to float provides a common storage type
     * for all parameter defaults in the system database.
     */
    add_default(this, (float)v);
#endif
    /*
     * Set the parameter value immediately without checking configuration status.
     * This ensures the parameter value matches the registered default and is
     * appropriate for factory reset and forced initialization scenarios.
     */
    set(v);
}

/**
 * @brief Set parameter value with Ground Control Station notification
 * 
 * @details This method provides parameter update functionality with integrated
 *          Ground Control Station (GCS) notification through the MAVLink protocol.
 *          It implements change detection to minimize network traffic by only
 *          sending notifications when parameter values actually change, ensuring
 *          efficient real-time parameter synchronization with ground stations.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @param[in] v New parameter value to set and notify
 * 
 * @section gcs_notification_system Ground Control Station Notification System
 * 
 * The notification system integrates with ArduPilot's MAVLink implementation:
 * - Sends PARAM_VALUE messages to all connected ground stations
 * - Includes parameter name, value, type, and index information
 * - Supports multiple simultaneous GCS connections via message routing
 * - Maintains parameter synchronization across Mission Planner, QGroundControl, etc.
 * 
 * Notification workflow:
 * 1. Parameter value change detected
 * 2. set() updates internal parameter value
 * 3. notify() generates MAVLink PARAM_VALUE message
 * 4. GCS_MAVLink routes message to all connected ground stations
 * 5. Ground stations update their parameter displays in real-time
 * 
 * @section change_detection_optimization Change Detection for Network Efficiency
 * 
 * The method implements intelligent change detection to optimize network usage:
 * - Direct value comparison prevents redundant notifications
 * - Reduces MAVLink message traffic on high-frequency parameter updates
 * - Preserves network bandwidth for critical flight data
 * - Minimizes ground station processing overhead
 * 
 * @section float_comparison_pragmas Floating-Point Comparison Pragmas
 * 
 * The implementation uses GCC diagnostic pragmas for controlled float comparison:
 * 
 * Justification for direct comparison:
 * - Parameter values result from previous set() operations with known precision
 * - Direct comparison appropriate for detecting actual parameter changes
 * - Avoids false notifications from floating-point epsilon differences
 * - Ensures notification only occurs for meaningful parameter modifications
 * 
 * The pragma scope is minimized to affect only the specific comparison:
 * @code
 * #pragma GCC diagnostic push              // Save current diagnostic state
 * #pragma GCC diagnostic ignored "-Wfloat-equal"  // Suppress warning
 * if (v != _value) {                       // Direct comparison
 * #pragma GCC diagnostic pop               // Restore diagnostic state
 * @endcode
 * 
 * @section mavlink_integration MAVLink Protocol Integration
 * 
 * Parameter notifications use the MAVLink PARAM_VALUE message format:
 * - param_id: Parameter name (null-terminated string)
 * - param_value: Current parameter value (IEEE 754 float)
 * - param_type: Parameter type enumeration (MAV_PARAM_TYPE_*)
 * - param_count: Total parameter count in system
 * - param_index: Zero-based parameter index
 * 
 * @section real_time_synchronization Real-Time Parameter Synchronization
 * 
 * This method enables real-time parameter tuning workflows:
 * - Ground station parameter sliders update vehicle parameters immediately  
 * - Parameter changes visible across all connected ground stations
 * - Supports live tuning during flight operations (where safe)
 * - Enables collaborative parameter adjustment scenarios
 * 
 * @section usage_patterns Usage Patterns
 * 
 * Interactive Parameter Tuning:
 * @code
 * // User adjusts parameter via ground station
 * pid_gain_p.set_and_notify(new_gain_value);
 * // All connected GCS instances see updated value
 * @endcode
 * 
 * Automated Parameter Updates:
 * @code
 * // Auto-tuning algorithm updates parameters
 * if (tuning_complete) {
 *     for (auto& gain : pid_gains) {
 *         gain.set_and_notify(tuned_value);
 *     }
 * }
 * @endcode
 * 
 * @note This method does not trigger EEPROM storage. Use set_and_save()
 *       if parameter persistence is required in addition to GCS notification.
 * 
 * @warning Excessive use of this method can saturate MAVLink bandwidth.
 *          Consider batching parameter updates or using set() for bulk operations
 *          followed by selective notify() calls.
 * 
 * @see notify() for manual GCS notification without value change
 * @see set_and_save() for combined setting, notification, and persistence
 * @see GCS_MAVLink for underlying MAVLink parameter message implementation
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_notify(const T &v) {
    /*
     * Change detection optimization: Only proceed with value update and GCS
     * notification if the parameter value is actually changing. This prevents
     * unnecessary MAVLink traffic and ground station processing overhead.
     * 
     * Direct floating-point comparison is intentional here - we want to detect
     * when values are exactly the same as previously set, which indicates no
     * meaningful parameter change has occurred.
     */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (v != _value) {
#pragma GCC diagnostic pop
        /*
         * Update parameter value first to ensure consistency before notification.
         * This guarantees that any GCS queries during the notification process
         * will see the updated value.
         */
        set(v);
        
        /*
         * Send MAVLink PARAM_VALUE message to all connected ground control stations.
         * This enables real-time parameter synchronization and supports interactive
         * parameter tuning workflows through ground station interfaces.
         */
        notify();
    }
}

/**
 * @brief Set parameter value with intelligent EEPROM persistence
 * 
 * @details This method combines parameter value assignment with optimized EEPROM
 *          storage using floating-point tolerance analysis to determine save behavior.
 *          It implements sophisticated save decision logic that considers floating-point
 *          precision characteristics to minimize unnecessary EEPROM writes while
 *          ensuring parameter persistence when meaningful changes occur.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @param[in] v New parameter value to set and save to EEPROM
 * 
 * @section save_decision_logic Floating-Point Tolerance Save Decision Logic
 * 
 * The method implements intelligent save forcing based on floating-point analysis:
 * 
 * Force Save Decision Algorithm:
 * @code
 * float difference = fabsf((float)(_value - v));
 * bool force = difference < FLT_EPSILON;
 * @endcode
 * 
 * Decision matrix:
 * - difference < FLT_EPSILON: force = true (forced save)
 * - difference >= FLT_EPSILON: force = false (conditional save)
 * 
 * Rationale for force logic:
 * - Very small changes (< FLT_EPSILON) may not represent meaningful parameter updates
 * - Force saving ensures persistence even for sub-epsilon modifications
 * - Prevents loss of intentional parameter adjustments due to precision limitations
 * - Accounts for potential floating-point representation inconsistencies
 * 
 * @section epsilon_tolerance FLT_EPSILON Tolerance Handling
 * 
 * FLT_EPSILON represents the smallest representable floating-point difference:
 * - IEEE 754 single precision: approximately 1.19e-07
 * - Represents machine epsilon for float type operations
 * - Threshold below which floating-point differences are considered insignificant
 * - Used to distinguish between meaningful changes and precision artifacts
 * 
 * Epsilon-based processing implications:
 * - Changes smaller than epsilon trigger forced saves to prevent data loss
 * - Changes larger than epsilon use normal save logic with change detection
 * - Accommodates floating-point precision limitations in parameter systems
 * - Ensures consistency across different hardware floating-point implementations
 * 
 * @section eeprom_optimization EEPROM Write Optimization
 * 
 * The save() method implements multiple optimization strategies:
 * 
 * Forced Save (force = true):
 * - Bypasses change detection in save() method
 * - Writes to EEPROM regardless of existing stored value
 * - Ensures parameter persistence for sub-epsilon changes
 * - Used when floating-point precision might mask meaningful updates
 * 
 * Conditional Save (force = false):
 * - save() method performs its own change detection
 * - Compares new value against EEPROM-stored value
 * - Skips write operation if values are identical
 * - Reduces EEPROM wear and write operation overhead
 * 
 * @section type_casting Type Casting and Precision
 * 
 * The implementation includes careful type casting:
 * @code
 * fabsf((float)(_value - v))
 * @endcode
 * 
 * Casting considerations:
 * - Both _value (T) and v (T) cast to float for consistent arithmetic
 * - fabsf() ensures absolute difference calculation for comparison
 * - Maintains precision characteristics across different parameter types
 * - Provides consistent epsilon comparison regardless of underlying type
 * 
 * @section background_saving Background Save Queue Integration
 * 
 * The save() operation integrates with ArduPilot's background save system:
 * - Parameter saves queued for background processing
 * - Non-blocking operation maintains real-time performance
 * - Save queue prevents EEPROM write conflicts
 * - Ensures parameter persistence without affecting flight control timing
 * 
 * @section usage_scenarios Usage Scenarios
 * 
 * Configuration Parameter Updates:
 * @code
 * // Save critical configuration changes
 * flight_mode_param.set_and_save(new_mode);
 * @endcode
 * 
 * Calibration Value Storage:
 * @code
 * // Persist calibration results
 * compass_offset_x.set_and_save(calibrated_offset);
 * @endcode
 * 
 * User Preference Storage:
 * @code
 * // Save user-configured preferences
 * display_brightness.set_and_save(user_brightness);
 * @endcode
 * 
 * @note This method provides immediate parameter update with deferred EEPROM
 *       storage through the background save queue. For immediate synchronous
 *       storage, use save_sync() after set().
 * 
 * @warning Frequent use of this method can overwhelm the background save queue.
 *          Consider batching parameter updates or using set() followed by
 *          selective save() operations for bulk parameter modifications.
 * 
 * @see save() for background EEPROM storage with change detection
 * @see save_sync() for immediate synchronous EEPROM storage
 * @see set_and_save_ifchanged() for additional change detection optimization
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_save(const T &v) {
    /*
     * Calculate absolute difference between current and new values to determine
     * save behavior. Cast both values to float to ensure consistent arithmetic
     * and epsilon comparison regardless of the underlying parameter type.
     */
    bool force = fabsf((float)(_value - v)) < FLT_EPSILON;
    
    /*
     * Update parameter value first to ensure consistency. This guarantees that
     * the parameter reflects the new value before any EEPROM operations begin.
     */
    set(v);
    
    /*
     * Queue parameter for background EEPROM storage. The force flag determines
     * whether save() performs its own change detection (false) or bypasses
     * change detection for guaranteed persistence (true).
     */
    save(force);
}

/**
 * @brief Set and save parameter only if value differs from current RAM value
 * 
 * @details This method provides optimized parameter storage by performing upfront
 *          change detection to eliminate unnecessary EEPROM scan operations. It's
 *          specifically designed for scenarios where parameter values are being
 *          set directly from external sources (e.g., MAVLink commands, configuration
 *          files) without prior set() calls, ensuring optimal EEPROM efficiency.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @param[in] v New parameter value to conditionally set and save
 * 
 * @section optimization_strategy EEPROM Scan Optimization Strategy
 * 
 * Traditional save flow:
 * 1. set() updates RAM value
 * 2. save() scans EEPROM to find parameter storage location
 * 3. save() compares RAM value with EEPROM value
 * 4. save() writes to EEPROM if values differ
 * 
 * Optimized flow (this method):
 * 1. Compare new value with current RAM value
 * 2. If identical: return immediately (no EEPROM operations)
 * 3. If different: set() + save(true) with forced save
 * 
 * Performance benefits:
 * - Eliminates EEPROM scan for unchanged parameters
 * - Reduces flash memory access overhead
 * - Minimizes wear on EEPROM storage
 * - Improves real-time performance during bulk parameter operations
 * 
 * @section change_detection_logic Enhanced Change Detection Logic  
 * 
 * The method implements direct value comparison for maximum efficiency:
 * 
 * Comparison implementation:
 * @code
 * #pragma GCC diagnostic push
 * #pragma GCC diagnostic ignored "-Wfloat-equal"
 * if (v == _value) {
 * #pragma GCC diagnostic pop
 *     return;  // No change, avoid all EEPROM operations
 * }
 * @endcode
 * 
 * Direct comparison rationale:
 * - Compares against current RAM value (known precision characteristics)
 * - Detects exact matches to avoid unnecessary operations entirely
 * - More aggressive optimization than epsilon-based comparisons
 * - Suitable for parameter loading from external sources with consistent formatting
 * 
 * @section forced_save_behavior Forced Save Logic
 * 
 * When a change is detected, save(true) is called with force flag:
 * - Bypasses save()'s internal change detection
 * - Guarantees EEPROM write operation occurs
 * - Prevents double-scanning of EEPROM (once here, once in save())
 * - Ensures parameter persistence regardless of current EEPROM state
 * 
 * @section usage_constraints Critical Usage Constraints
 * 
 * ⚠️ IMPORTANT CONSTRAINT:
 * This method should ONLY be used when the parameter has NOT been set()
 * separately beforehand. Violating this constraint can lead to EEPROM
 * inconsistencies where the stored value doesn't match the RAM value.
 * 
 * Safe usage pattern:
 * @code
 * // Direct parameter assignment from external source
 * param.set_and_save_ifchanged(config_file_value);
 * @endcode
 * 
 * Unsafe usage pattern:
 * @code
 * param.set(new_value);  // DON'T DO THIS
 * param.set_and_save_ifchanged(new_value);  // May skip save incorrectly
 * @endcode
 * 
 * @section use_cases Optimal Use Cases
 * 
 * Parameter Loading from Configuration Files:
 * @code
 * for (auto& param_entry : config_file) {
 *     param_ptr->set_and_save_ifchanged(param_entry.value);
 * }
 * @endcode
 * 
 * MAVLink Parameter Set Commands:
 * @code
 * // Ground station sends parameter update
 * if (param_found) {
 *     param->set_and_save_ifchanged(mavlink_param_value);
 * }
 * @endcode
 * 
 * Factory Reset with Selective Updates:
 * @code
 * for (auto& default_param : factory_defaults) {
 *     param->set_and_save_ifchanged(default_param.value);
 * }
 * @endcode
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * Best case (no change):
 * - Single RAM comparison operation
 * - No EEPROM access
 * - Minimal CPU overhead
 * - O(1) time complexity
 * 
 * Change detected case:
 * - Single RAM comparison + set() + forced save()
 * - Single EEPROM write operation
 * - No EEPROM scan overhead
 * - Optimal for bulk parameter loading scenarios
 * 
 * @note This method does not trigger GCS notification. Use set_and_notify()
 *       if ground station synchronization is required in addition to persistence.
 * 
 * @warning The forced save behavior means this method will write to EEPROM
 *          even if the EEPROM already contains the same value. Use only when
 *          the optimization benefits outweigh potential unnecessary writes.
 * 
 * @see set_and_save() for standard parameter setting with epsilon tolerance
 * @see save() for background EEPROM storage with change detection
 * @see set() for basic parameter value assignment without persistence
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_save_ifchanged(const T &v) {
    /*
     * Perform upfront change detection to optimize EEPROM operations.
     * Direct comparison is intentional here - we want to detect exact matches
     * between the new value and current RAM value to avoid any EEPROM access.
     * This is more aggressive optimization than epsilon-based comparisons.
     */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (v == _value) {
#pragma GCC diagnostic pop
        /*
         * Values are identical - no parameter update needed.
         * Return immediately to avoid all EEPROM operations,
         * maximizing performance for bulk parameter loading scenarios.
         */
        return;
    }
    
    /*
     * Value has changed - update RAM and force EEPROM save.
     * The forced save (true) bypasses save()'s internal change detection
     * to prevent double-scanning of EEPROM storage.
     */
    set(v);
    save(true);
}

/**
 * @brief Cast parameter value to float for uniform parameter system operations
 * 
 * @details This method provides a standardized interface for converting parameter
 *          values of any supported type to floating-point representation. It enables
 *          uniform parameter processing across the ArduPilot parameter system,
 *          supporting operations like default value storage, MAVLink transmission,
 *          and mathematical operations that require floating-point precision.
 * 
 * @tparam T Parameter data type (float, int8_t, int16_t, int32_t)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_*)
 * @return float Floating-point representation of the parameter value
 * 
 * @section uniform_interface Uniform Parameter System Interface
 * 
 * The parameter system requires consistent float representation for:
 * - MAVLink PARAM_VALUE messages (IEEE 754 float format)
 * - Default value storage in the system database
 * - Parameter comparison and mathematical operations
 * - Ground control station display and interaction
 * - Logging system unified value representation
 * 
 * @section type_conversion Type Conversion Characteristics
 * 
 * Conversion behavior by parameter type:
 * 
 * float → float:
 * - Direct return, no conversion required
 * - Preserves full IEEE 754 single precision
 * - No precision loss or range modification
 * 
 * int8_t → float:
 * - Range: -128 to 127 maps to -128.0f to 127.0f
 * - Perfect precision (all int8 values exactly representable)
 * - No rounding or truncation issues
 * 
 * int16_t → float:
 * - Range: -32768 to 32767 maps to -32768.0f to 32767.0f
 * - Perfect precision (all int16 values exactly representable)
 * - IEEE 754 float mantissa sufficient for exact representation
 * 
 * int32_t → float:
 * - Range: -2³¹ to 2³¹-1 maps to float approximation
 * - Potential precision loss for large int32 values
 * - IEEE 754 float mantissa (~24 bits) may round large int32 values
 * - Acceptable for parameter system usage patterns
 * 
 * @section precision_considerations Precision and Range Considerations
 * 
 * IEEE 754 single precision float characteristics:
 * - 24-bit mantissa provides exact representation up to ±16,777,216
 * - Sufficient precision for typical ArduPilot parameter ranges
 * - Exponential notation handles extreme values gracefully
 * - Compatible with MAVLink protocol float requirements
 * 
 * Parameter system design implications:
 * - Critical parameters typically use ranges well within float precision
 * - Large integer parameters (int32) chosen for specific requirements
 * - Float conversion enables mathematical operations across parameter types
 * - Consistent precision behavior across ground control stations
 * 
 * @section mavlink_integration MAVLink Protocol Integration
 * 
 * This method enables seamless MAVLink parameter protocol support:
 * - PARAM_VALUE messages require IEEE 754 float values
 * - Ground stations expect consistent float representation
 * - Parameter upload/download operations use float protocol
 * - Type information preserved separately in MAVLink messages
 * 
 * @section mathematical_operations Mathematical Operations Support
 * 
 * Float conversion enables parameter system mathematical operations:
 * @code
 * // Parameter range validation
 * float val = param.cast_to_float();
 * if (val < min_range || val > max_range) {
 *     // Handle range violation
 * }
 * 
 * // Parameter interpolation
 * float interpolated = param1.cast_to_float() * (1.0f - factor) + 
 *                      param2.cast_to_float() * factor;
 * @endcode
 * 
 * @section default_system_integration Default Value System Integration
 * 
 * The add_default() system uses float storage for all parameter defaults:
 * @code
 * add_default(this, (float)v);  // Uses cast_to_float() internally
 * @endcode
 * 
 * Benefits of unified float default storage:
 * - Consistent default value representation across parameter types
 * - Simplified default value comparison and validation logic
 * - Reduced memory overhead in default value database
 * - Compatible with ground station default value display
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * Cast operation performance:
 * - Compile-time optimized for most conversions
 * - int8/int16 → float: Single instruction on most architectures
 * - int32 → float: May require rounding on some architectures
 * - float → float: No operation required (direct return)
 * - Suitable for real-time parameter system operations
 * 
 * @note This method is const-qualified and does not modify parameter state.
 *       It provides a read-only view of the parameter value in float format.
 * 
 * @warning For int32_t parameters with values approaching ±2³¹, some precision
 *          loss may occur during float conversion. This is generally acceptable
 *          for parameter system usage but should be considered for critical applications.
 * 
 * @see add_default() for default value storage using float representation
 * @see GCS_MAVLink parameter handling for MAVLink protocol integration
 * @see AP_Param::cast_to_float() base class virtual method definition
 */
template<typename T, ap_var_type PT>
float AP_ParamTBase<T, PT>::cast_to_float(void) const {
    /*
     * Perform direct cast from parameter type T to float.
     * This conversion is designed to be safe and appropriate for all
     * supported parameter types in the ArduPilot parameter system.
     */
    return (float)_value;
}

/*
 * @section template_instantiation Explicit Template Instantiation
 * 
 * The following explicit template instantiations generate concrete implementations
 * of the AP_ParamTBase template class for all supported scalar parameter types
 * in the ArduPilot parameter system. This approach ensures optimal code generation
 * while maintaining type safety and preventing template code bloat.
 * 
 * Each instantiation creates a complete implementation of all AP_ParamTBase methods
 * for the specified type combination, including specialized floating-point handling,
 * EEPROM storage optimization, and Ground Control Station integration.
 */

/**
 * @brief IEEE 754 single precision floating-point parameter template instantiation
 * 
 * Provides full-precision floating-point parameter support with specialized
 * handling for epsilon-based change detection and direct floating-point comparison
 * optimization in compiler pragma sections.
 */
template class AP_ParamTBase<float, AP_PARAM_FLOAT>;

/**
 * @brief 8-bit signed integer parameter template instantiation
 * 
 * Optimized for small integer parameters such as enable/disable flags,
 * enumeration values, and count parameters with limited range requirements.
 * Range: -128 to 127 with perfect float conversion precision.
 */
template class AP_ParamTBase<int8_t, AP_PARAM_INT8>;

/**
 * @brief 16-bit signed integer parameter template instantiation
 * 
 * Suitable for medium-range integer parameters including PWM values,
 * sensor scaling factors, and configuration indices. Range: -32768 to 32767
 * with perfect float conversion precision.
 */
template class AP_ParamTBase<int16_t, AP_PARAM_INT16>;

/**
 * @brief 32-bit signed integer parameter template instantiation
 * 
 * Provides maximum integer range for parameters requiring high precision
 * or large values such as timestamps, large counts, or high-resolution
 * measurements. Range: -2³¹ to 2³¹-1 with potential float conversion
 * precision loss for extreme values.
 */
template class AP_ParamTBase<int32_t, AP_PARAM_INT32>;

/*
 * @section vector_parameter_implementation Vector Parameter Template Implementation
 * 
 * The following methods implement specialized parameter handling for vector and
 * complex parameter types using the AP_ParamV template class. These implementations
 * provide optimized operations for multi-component parameters such as Vector3f,
 * with specialized comparison logic that leverages the underlying type's equality
 * operators rather than primitive floating-point comparison rules.
 */

/**
 * @brief Set vector parameter value with Ground Control Station notification
 * 
 * @details This method provides specialized parameter update functionality for
 *          vector and complex parameter types with integrated Ground Control Station
 *          notification. Unlike scalar parameters, vector parameters rely on the
 *          underlying type's equality operator for change detection, enabling
 *          appropriate comparison semantics for multi-component values.
 * 
 * @tparam T Vector parameter data type (typically Vector3f)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_VECTOR3F)
 * @param[in] v New vector parameter value to set and notify
 * 
 * @section vector_change_detection Vector Parameter Change Detection
 * 
 * Vector parameters use the underlying type's operator!= for change detection:
 * - Vector3f implements component-wise floating-point comparison
 * - Comparison handles multi-component change detection automatically
 * - No manual epsilon tolerance required (handled by vector type)
 * - Maintains consistency with vector mathematics throughout ArduPilot
 * 
 * Vector comparison characteristics:
 * @code
 * Vector3f old_vector(1.0f, 2.0f, 3.0f);
 * Vector3f new_vector(1.0f, 2.0f, 3.1f);
 * bool changed = (new_vector != old_vector);  // true (z component differs)
 * @endcode
 * 
 * @section vector_gcs_notification Vector Parameter GCS Integration
 * 
 * Vector parameter notifications require specialized MAVLink handling:
 * - Multi-component values serialized for transmission
 * - Ground stations receive component-wise parameter updates
 * - Parameter names include component suffixes (_X, _Y, _Z)
 * - Maintains synchronization across all vector components
 * 
 * @section vector_specialized_operations Specialized Vector Operations
 * 
 * Vector parameters support operations not available to scalar parameters:
 * - Component-wise modification and validation
 * - Geometric operations (magnitude, normalization, dot products)
 * - 3D coordinate system transformations
 * - Integration with navigation and control algorithms
 * 
 * Usage with Vector3f parameters:
 * @code
 * // Update 3D offset parameter with GCS notification
 * Vector3f new_offset(1.5f, -0.8f, 2.1f);
 * position_offset.set_and_notify(new_offset);
 * // Ground station sees X, Y, Z components updated
 * @endcode
 * 
 * @section no_pragma_required No Compiler Pragma Requirements
 * 
 * Vector parameter implementations do not require GCC diagnostic pragmas:
 * - Vector types implement appropriate equality semantics internally
 * - No direct floating-point comparison warnings generated
 * - Compiler recognizes user-defined comparison operators
 * - Maintains code clarity without pragma complexity
 * 
 * @note Vector parameter notifications may generate multiple MAVLink messages
 *       for multi-component parameters, potentially impacting bandwidth usage
 *       more than scalar parameter updates.
 * 
 * @warning Vector parameter change detection depends on the underlying type's
 *          equality operator implementation. Ensure vector types provide
 *          appropriate comparison semantics for parameter system usage.
 * 
 * @see Vector3f::operator!= for Vector3f comparison implementation
 * @see GCS_MAVLink vector parameter handling for multi-component notifications
 * @see AP_ParamTBase::set_and_notify() for scalar parameter comparison
 */
template<typename T, ap_var_type PT>
void AP_ParamV<T, PT>::set_and_notify(const T &v) {
    /*
     * Vector parameter change detection using the underlying type's
     * equality operator. This leverages the vector type's built-in
     * comparison logic without requiring manual floating-point
     * tolerance handling or compiler pragmas.
     */
    if (v != _value) {
        /*
         * Update vector parameter value to maintain consistency
         * before Ground Control Station notification.
         */
        set(v);
        
        /*
         * Notify all connected ground control stations of the vector
         * parameter change. This may result in multiple component-wise
         * parameter messages for complex vector types.
         */
        notify();
    }
}

/**
 * @brief Set vector parameter value with optimized EEPROM persistence
 * 
 * @details This method combines parameter value assignment with intelligent EEPROM
 *          storage for vector and complex parameter types. It implements specialized
 *          save decision logic that leverages the underlying type's inequality operator
 *          to determine whether forced saving is required, providing optimal storage
 *          behavior for multi-component parameter values.
 * 
 * @tparam T Vector parameter data type (typically Vector3f)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_VECTOR3F)
 * @param[in] v New vector parameter value to set and save to EEPROM
 * 
 * @section vector_save_logic Vector Parameter Save Decision Logic
 * 
 * Vector parameters use simplified save decision logic compared to scalar parameters:
 * @code
 * bool force = (_value != v);
 * @endcode
 * 
 * Decision matrix:
 * - _value != v (vectors differ): force = true (forced save)
 * - _value == v (vectors identical): force = false (conditional save)
 * 
 * Advantages of vector-based comparison:
 * - Leverages vector type's built-in comparison semantics
 * - No manual epsilon tolerance calculations required
 * - Appropriate handling for multi-component change detection
 * - Consistent with vector mathematics throughout ArduPilot
 * 
 * @section vector_epsilon_handling Vector Epsilon and Tolerance Considerations
 * 
 * Vector types (e.g., Vector3f) implement their own tolerance handling:
 * - Component-wise comparison with appropriate precision
 * - Built-in handling of floating-point precision issues
 * - No need for FLT_EPSILON calculations at parameter level
 * - Maintains consistency with vector operations in flight control
 * 
 * Vector3f comparison example:
 * @code
 * Vector3f old_vec(1.0f, 2.0f, 3.0f);
 * Vector3f new_vec(1.0f, 2.0f, 3.0f + 1e-8f);
 * bool different = (old_vec != new_vec);  // Vector3f handles precision
 * @endcode
 * 
 * @section multi_component_storage Multi-Component EEPROM Storage
 * 
 * Vector parameters require specialized EEPROM storage handling:
 * - Multi-component values stored as single parameter entity
 * - Component-wise serialization for persistent storage
 * - Atomic update semantics across all vector components
 * - Consistent storage/retrieval of complex parameter types
 * 
 * Storage characteristics:
 * - Vector3f: 12 bytes (3 × 4-byte IEEE 754 floats)
 * - Stored contiguously in EEPROM parameter space
 * - Component ordering preserved across save/load operations
 * - Checksum validation covers entire vector parameter
 * 
 * @section vector_performance Vector Parameter Performance Optimization
 * 
 * Vector save operations optimize performance through:
 * - Single comparison operation for all components
 * - Leveraged built-in vector comparison optimizations
 * - Reduced computational overhead compared to component-wise checks
 * - Consistent with vector processing throughout ArduPilot
 * 
 * Performance characteristics:
 * - Vector comparison: O(n) where n is component count
 * - For Vector3f: 3 floating-point comparisons + logical operations
 * - Compiler optimization for vectorized comparison operations
 * - No additional epsilon calculations or type casting required
 * 
 * @section vector_usage_patterns Vector Parameter Usage Patterns
 * 
 * Calibration Offset Storage:
 * @code
 * Vector3f compass_offset(cal_x, cal_y, cal_z);
 * compass_offset_param.set_and_save(compass_offset);
 * @endcode
 * 
 * Position Configuration:
 * @code
 * Vector3f antenna_position(x_offset, y_offset, z_offset);
 * gps_antenna_offset.set_and_save(antenna_position);
 * @endcode
 * 
 * Control Tuning Parameters:
 * @code
 * Vector3f pid_gains(p_gain, i_gain, d_gain);
 * attitude_pid_gains.set_and_save(pid_gains);
 * @endcode
 * 
 * @section consistency_advantages Consistency Advantages
 * 
 * Vector parameter handling provides system-wide consistency:
 * - Same comparison semantics as flight control vector operations
 * - No parameter-system-specific epsilon handling required
 * - Maintains precision characteristics of underlying vector types
 * - Simplified maintenance and debugging of vector parameter code
 * 
 * @note Vector parameter saves are queued through the same background save
 *       system as scalar parameters, ensuring consistent EEPROM write behavior
 *       and preventing conflicts with real-time flight control operations.
 * 
 * @warning The force save decision is based entirely on vector inequality.
 *          Ensure the underlying vector type implements appropriate comparison
 *          semantics for the intended parameter precision requirements.
 * 
 * @see Vector3f::operator!= for Vector3f comparison implementation
 * @see save() for background EEPROM storage queue integration
 * @see AP_ParamTBase::set_and_save() for scalar parameter epsilon handling
 */
template<typename T, ap_var_type PT>
void AP_ParamV<T, PT>::set_and_save(const T &v) {
    /*
     * Determine save behavior using vector inequality comparison.
     * The underlying vector type handles appropriate precision and
     * tolerance considerations for multi-component change detection.
     */
    bool force = (_value != v);
    
    /*
     * Update vector parameter value to ensure consistency before
     * any EEPROM storage operations begin.
     */
    set(v);
    
    /*
     * Queue vector parameter for background EEPROM storage.
     * The force flag indicates whether save() should perform
     * additional change detection (false) or guarantee storage (true).
     */
    save(force);
}

/**
 * @brief Set and save vector parameter only if value differs from current RAM value
 * 
 * @details This method provides optimized vector parameter storage by performing
 *          upfront multi-component change detection to eliminate unnecessary EEPROM
 *          scan operations. It's specifically designed for bulk vector parameter
 *          loading scenarios where parameters are being set directly from external
 *          sources without prior set() calls, ensuring optimal EEPROM efficiency
 *          for complex multi-component parameter types.
 * 
 * @tparam T Vector parameter data type (typically Vector3f)
 * @tparam PT ArduPilot parameter type enumeration (AP_PARAM_VECTOR3F)
 * @param[in] v New vector parameter value to conditionally set and save
 * 
 * @section vector_optimization Vector Parameter EEPROM Optimization
 * 
 * Vector parameter optimization extends scalar optimization principles:
 * 
 * Traditional vector save flow:
 * 1. set() updates RAM vector value (all components)
 * 2. save() scans EEPROM to locate vector parameter storage
 * 3. save() performs component-wise comparison with EEPROM value
 * 4. save() writes entire vector to EEPROM if any component differs
 * 
 * Optimized vector flow (this method):
 * 1. Compare new vector with current RAM vector (all components)
 * 2. If identical: return immediately (no EEPROM operations)
 * 3. If different: set() + save(true) with forced save
 * 
 * Vector-specific optimization benefits:
 * - Single vector comparison operation covers all components
 * - Eliminates EEPROM scan for unchanged multi-component parameters
 * - Reduces flash memory access for complex parameter types
 * - Leverages vector type's optimized comparison implementation
 * 
 * @section vector_change_detection Vector Multi-Component Change Detection
 * 
 * The method implements vector equality comparison without compiler pragmas:
 * @code
 * if (_value == v) {
 *     return;  // No component changes, avoid all EEPROM operations
 * }
 * @endcode
 * 
 * Vector comparison advantages:
 * - Leverages vector type's built-in equality operator
 * - Component-wise comparison handled by vector implementation
 * - No manual floating-point pragma management required
 * - Consistent with vector mathematics throughout ArduPilot
 * 
 * Vector3f equality semantics:
 * - Compares x, y, and z components independently
 * - Uses appropriate floating-point tolerance for each component
 * - Returns true only if all components are equal
 * - Handles floating-point precision issues internally
 * 
 * @section vector_forced_save Vector Parameter Forced Save Logic
 * 
 * When vector change is detected, save(true) ensures guaranteed persistence:
 * - Bypasses save()'s internal multi-component change detection
 * - Prevents EEPROM scanning for vector parameter location
 * - Guarantees atomic write of all vector components
 * - Ensures vector parameter consistency in EEPROM storage
 * 
 * @section vector_usage_constraints Vector Parameter Usage Constraints
 * 
 * ⚠️ CRITICAL CONSTRAINT FOR VECTOR PARAMETERS:
 * This method should ONLY be used when the vector parameter has NOT been
 * set() separately beforehand. The constraint is more critical for vector
 * parameters due to multi-component consistency requirements.
 * 
 * Safe vector parameter usage:
 * @code
 * // Direct vector parameter assignment from configuration
 * Vector3f loaded_offset(config_x, config_y, config_z);
 * offset_param.set_and_save_ifchanged(loaded_offset);
 * @endcode
 * 
 * Unsafe vector parameter usage:
 * @code
 * Vector3f new_offset(x, y, z);
 * offset_param.set(new_offset);  // DON'T DO THIS
 * offset_param.set_and_save_ifchanged(new_offset);  // May skip save incorrectly
 * @endcode
 * 
 * @section vector_bulk_operations Vector Parameter Bulk Loading Scenarios
 * 
 * Configuration File Loading:
 * @code
 * for (auto& vector_param : config_vectors) {
 *     Vector3f loaded_vector(param.x, param.y, param.z);
 *     vector_param_ptr->set_and_save_ifchanged(loaded_vector);
 * }
 * @endcode
 * 
 * Calibration Data Import:
 * @code
 * // Load calibration offsets from external source
 * Vector3f compass_cal(cal_data.x_offset, cal_data.y_offset, cal_data.z_offset);
 * compass_offset.set_and_save_ifchanged(compass_cal);
 * @endcode
 * 
 * Factory Default Vector Application:
 * @code
 * for (auto& default_vector : factory_vector_defaults) {
 *     Vector3f default_val(default_vector.x, default_vector.y, default_vector.z);
 *     param->set_and_save_ifchanged(default_val);
 * }
 * @endcode
 * 
 * @section vector_performance_characteristics Vector Parameter Performance
 * 
 * Best case performance (no change):
 * - Single vector equality operation (3 float comparisons for Vector3f)
 * - No EEPROM access for any vector components
 * - O(n) time complexity where n is vector component count
 * - Optimal for bulk vector parameter loading
 * 
 * Change detected performance:
 * - Vector comparison + set() + forced save()
 * - Single EEPROM write covering all vector components
 * - No component-wise EEPROM scanning overhead
 * - Atomic multi-component parameter persistence
 * 
 * @section vector_no_gcs_notification No Ground Control Station Notification
 * 
 * This method focuses purely on parameter persistence optimization:
 * - No MAVLink PARAM_VALUE messages generated
 * - Suitable for bulk loading scenarios where notifications would overwhelm bandwidth
 * - Ground stations will see updated values on next parameter refresh
 * - Use set_and_notify() if real-time GCS synchronization required
 * 
 * @note Vector parameters require more EEPROM storage space than scalar parameters.
 *       The optimization provided by this method is particularly valuable for
 *       reducing unnecessary writes of large multi-component parameter values.
 * 
 * @warning The forced save behavior means this method will write the entire vector
 *          to EEPROM even if EEPROM already contains identical component values.
 *          Use only when optimization benefits outweigh potential unnecessary writes.
 * 
 * @see Vector3f::operator== for vector equality comparison implementation
 * @see AP_ParamTBase::set_and_save_ifchanged() for scalar parameter optimization
 * @see set_and_save() for standard vector parameter storage with change detection
 */
template<typename T, ap_var_type PT>
void AP_ParamV<T, PT>::set_and_save_ifchanged(const T &v) {
    /*
     * Perform upfront vector change detection to optimize EEPROM operations.
     * Vector equality comparison handles all components simultaneously and
     * leverages the vector type's built-in comparison implementation without
     * requiring manual floating-point pragma management.
     */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    if (_value == v) {
#pragma GCC diagnostic pop
        /*
         * Vector values are identical across all components - no parameter
         * update needed. Return immediately to avoid all EEPROM operations,
         * maximizing performance for bulk vector parameter loading scenarios.
         */
        return;
    }
    
    /*
     * Vector has changed in one or more components - update RAM and force
     * EEPROM save. The forced save (true) bypasses save()'s internal change
     * detection to prevent double-scanning of EEPROM for vector parameters.
     */
    set(v);
    save(true);
}

/*
 * @section vector_template_instantiation Vector Parameter Template Instantiation
 * 
 * The following explicit template instantiation generates a concrete implementation
 * of the AP_ParamV template class for Vector3f parameters, providing specialized
 * handling for 3D vector parameters commonly used throughout ArduPilot for
 * position offsets, calibration values, and multi-axis control parameters.
 */

/**
 * @brief Vector3f (3D floating-point vector) parameter template instantiation
 * 
 * @details This instantiation creates a complete implementation of vector parameter
 *          operations for 3-component floating-point vectors, providing optimized
 *          storage, comparison, and Ground Control Station integration for 3D
 *          mathematical entities used throughout ArduPilot's navigation, control,
 *          and calibration systems.
 * 
 * @section vector3f_characteristics Vector3f Parameter Characteristics
 * 
 * Storage requirements:
 * - 12 bytes total storage (3 × 4-byte IEEE 754 floats)
 * - Component layout: x, y, z in memory order
 * - Atomic storage/retrieval operations for all components
 * - IEEE 754 single precision for each component
 * 
 * Mathematical operations support:
 * - Vector addition, subtraction, scaling operations
 * - Dot product, cross product, magnitude calculations
 * - Component-wise comparison with appropriate floating-point tolerance
 * - Integration with ArduPilot's Vector3f mathematical library
 * 
 * @section common_usage_patterns Common Vector3f Parameter Usage
 * 
 * Position and Offset Parameters:
 * - GPS antenna offsets from vehicle center of gravity
 * - Camera gimbal mounting offsets for precision positioning
 * - Sensor mounting positions for accurate measurements
 * - Waypoint position offsets for mission planning
 * 
 * Calibration Parameters:
 * - Magnetometer hard iron offset corrections
 * - Accelerometer bias compensation values
 * - Gyroscope offset calibration parameters
 * - Sensor scaling factor corrections
 * 
 * Control System Parameters:
 * - PID gain tuning for 3-axis attitude control
 * - Rate limit parameters for multi-axis control
 * - Filtering parameters for 3D sensor data processing
 * - Deadband and sensitivity settings for joystick inputs
 * 
 * @section integration_advantages System Integration Advantages
 * 
 * The Vector3f parameter integration provides:
 * - Seamless interoperability with ArduPilot's Vector3f mathematical operations
 * - Consistent precision and representation across navigation algorithms
 * - Unified parameter interface for 3D coordinate system transformations
 * - Direct compatibility with autopilot control loop vector mathematics
 * 
 * @section ground_station_support Ground Control Station Support
 * 
 * Vector3f parameters appear in ground control stations as:
 * - Component-wise parameter entries (PARAM_NAME_X, PARAM_NAME_Y, PARAM_NAME_Z)
 * - Real-time updates across all connected ground stations
 * - 3D visualization support in compatible ground control software
 * - Bulk parameter loading and saving for vector parameter sets
 * 
 * @note Vector3f parameters benefit from the vector type's built-in mathematical
 *       operations and comparison semantics, eliminating the need for manual
 *       component-wise parameter management in most ArduPilot applications.
 * 
 * @see Vector3f class definition for underlying mathematical operations
 * @see AP_Math library for Vector3f integration with ArduPilot mathematics
 * @see AP_PARAM_VECTOR3F enumeration for parameter type identification
 */
template class AP_ParamV<Vector3f, AP_PARAM_VECTOR3F>;
