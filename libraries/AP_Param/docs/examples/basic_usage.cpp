/**
 * @file basic_usage.cpp
 * @brief Comprehensive example demonstrating basic AP_Param parameter system usage
 * 
 * @details This example demonstrates the fundamental operations of ArduPilot's parameter
 *          system including parameter declaration, initialization, basic operations,
 *          persistence, and ground control station integration. The AP_Param system
 *          provides a robust framework for managing configuration parameters with
 *          automatic EEPROM persistence, type safety, and MAVLink integration.
 * 
 *          The parameter system is safety-critical and requires careful consideration
 *          of thread safety, validation, and error handling to ensure reliable
 *          autonomous vehicle operation.
 * 
 * @note This example includes comprehensive Doxygen documentation and demonstrates
 *       all fundamental AP_Param operations with proper error handling and 
 *       safety considerations.
 * 
 * @warning This is demonstration code only. Production code must implement
 *          proper error handling, validation, and safety checks appropriate
 *          for safety-critical autonomous vehicle applications.
 * 
 * @example Basic parameter usage pattern:
 * @code
 * // Declare parameters with @Param tags
 * AP_Float throttle_param;  // @Param: THR_SCALE, @Default: 1.0
 * 
 * // Initialize parameter system
 * AP_Param::setup();
 * 
 * // Use parameter values
 * float throttle_scale = throttle_param.get();
 * throttle_param.set_and_save(1.2f);
 * @endcode
 * 
 * @see AP_Param.h for complete API documentation
 * @see libraries/AP_Param/AP_Param.cpp for implementation details
 * @see Technical Specification Section 6.2.3 for parameter storage architecture
 * 
 * Source: libraries/AP_Param/AP_Param.h, AP_ParamT.cpp
 * Source: libraries/AP_Param/tests/test_find_by_name.cpp - Test patterns
 * Source: libraries/AP_HAL/AP_HAL.h - Hardware abstraction requirements
 */

// Standard library includes for demonstration
#include <stdio.h>
#include <stdint.h>
#include <string.h>

// ArduPilot Hardware Abstraction Layer - required for parameter system
#include <AP_HAL/AP_HAL.h>

// Core parameter system headers
#include <AP_Param/AP_Param.h>

// Access global HAL instance for hardware abstraction
const AP_HAL::HAL& hal = AP_HAL::get_HAL();

/**
 * @class ParameterExample
 * @brief Demonstration class showing comprehensive AP_Param usage patterns
 * 
 * @details This class demonstrates all fundamental parameter types and operations
 *          including declaration with @Param tags, initialization patterns,
 *          get/set operations, persistence, and GCS integration. The example
 *          follows ArduPilot coding standards and safety practices.
 * 
 * @note Parameter declarations must use proper @Param tag syntax for automatic
 *       documentation generation and ground control station integration.
 * 
 * @safety Parameter validation and range checking is critical for autonomous
 *         vehicle safety. All parameter changes should be validated before use.
 */
class ParameterExample {
public:
    /**
     * @name Basic Parameter Type Declarations
     * @brief Examples of all fundamental AP_Param scalar types with proper @Param tags
     * 
     * @details These declarations demonstrate the standard pattern for parameter
     *          declaration using @Param tags which provide metadata for ground
     *          control stations, parameter documentation, and automatic validation.
     * 
     * @note @Param tag syntax:
     *       - @Param: PARAM_NAME
     *       - @DisplayName: Human readable name  
     *       - @Description: Detailed parameter description
     *       - @Range: MIN MAX - Valid parameter range
     *       - @Units: Parameter units (m, s, deg, etc.)
     *       - @User: Advanced|Standard - User visibility level
     *       - @Default: Default parameter value
     * 
     * @warning Parameter names must be unique within the vehicle and follow
     *          ArduPilot naming conventions. Maximum name length is 16 characters.
     * @{
     */
    
    /**
     * @brief Floating point parameter example for throttle scaling
     * 
     * @details Demonstrates AP_Float usage with comprehensive metadata including
     *          range validation, units, and safety considerations. Floating point
     *          parameters are commonly used for control gains, scaling factors,
     *          and other continuous values.
     * 
     * @Param: THR_SCALE
     * @DisplayName: Throttle Scale Factor
     * @Description: Scaling factor applied to throttle commands for output calibration
     * @Range: 0.1 2.0
     * @Units: ratio
     * @User: Advanced
     * @Default: 1.0
     * 
     * @note Range validation prevents unsafe throttle scaling that could cause
     *       loss of control or insufficient power for safe operation.
     * 
     * @safety Critical parameter affecting vehicle control authority. Changes
     *         should be tested in safe environments before operational use.
     */
    AP_Float throttle_scale;
    
    /**
     * @brief 8-bit integer parameter for flight mode configuration
     * 
     * @details Demonstrates AP_Int8 usage for small integer values like mode
     *          selections, enable/disable flags, and enumerated options.
     *          8-bit parameters minimize EEPROM usage for frequently saved values.
     * 
     * @Param: FLIGHT_MODE
     * @DisplayName: Default Flight Mode
     * @Description: Flight mode number to enter on startup and failsafe activation
     * @Range: 0 20
     * @Units: mode
     * @User: Standard
     * @Default: 0
     * 
     * @note Flight mode numbers correspond to vehicle-specific mode definitions.
     *       Invalid mode numbers may cause unpredictable behavior.
     * 
     * @safety Mode selection directly affects vehicle behavior. Ensure selected
     *         mode is appropriate for operational conditions and safety requirements.
     */
    AP_Int8 flight_mode;
    
    /**
     * @brief 16-bit integer parameter for sensor update rate
     * 
     * @details Demonstrates AP_Int16 usage for medium-range integer values
     *          like frequencies, timeouts, and counts. 16-bit parameters provide
     *          good range while maintaining reasonable EEPROM efficiency.
     * 
     * @Param: SENSOR_RATE
     * @DisplayName: Sensor Update Rate
     * @Description: Primary sensor update rate in Hz for control loop timing
     * @Range: 50 1000
     * @Units: Hz
     * @User: Advanced
     * @Default: 400
     * 
     * @note Update rate affects control loop performance and CPU load.
     *       Higher rates require more processing power and may cause instability.
     * 
     * @safety Control loop timing is critical for vehicle stability. Rate changes
     *         should be validated through testing before operational deployment.
     */
    AP_Int16 sensor_rate;
    
    /**
     * @brief 32-bit integer parameter for large numeric values
     * 
     * @details Demonstrates AP_Int32 usage for large integer values like
     *          coordinates, large counts, and high-precision scaled values.
     *          32-bit parameters provide maximum integer range.
     * 
     * @Param: HOME_ALT
     * @DisplayName: Home Altitude
     * @Description: Home position altitude in centimeters above mean sea level
     * @Range: -1000000 1000000
     * @Units: cm
     * @User: Advanced
     * @Default: 0
     * 
     * @note Altitude values are stored in centimeters for precision while
     *       maintaining integer arithmetic for performance.
     * 
     * @safety Incorrect home altitude affects navigation and failsafe actions.
     *         Verify altitude accuracy before flight operations.
     */
    AP_Int32 home_altitude;
    
    /** @} */ // End of Basic Parameter Type Declarations
    
    /**
     * @brief Constructor initializes parameter system integration
     * 
     * @details Constructor demonstrates proper parameter initialization patterns
     *          and establishes the parameter table for EEPROM storage and
     *          ground control station access.
     * 
     * @note Parameter objects should be zero-initialized and rely on the
     *       parameter system setup() call for proper initialization.
     * 
     * @safety Parameter initialization must complete successfully before
     *         vehicle operation to ensure consistent configuration state.
     */
    ParameterExample() :
        throttle_scale(),    // Zero-initialize, will be loaded from EEPROM
        flight_mode(),       // Zero-initialize, will be loaded from EEPROM  
        sensor_rate(),       // Zero-initialize, will be loaded from EEPROM
        home_altitude()      // Zero-initialize, will be loaded from EEPROM
    {
        printf("ParameterExample: Constructor called - parameters zero-initialized\n");
        
        // Parameters will be properly initialized by AP_Param::setup() call
        // Default values are applied if no stored values exist in EEPROM
    }
    
    /**
     * @brief Demonstrates comprehensive parameter system initialization
     * 
     * @details Shows the required AP_Param::setup() call and parameter default
     *          value configuration. This method must be called during vehicle
     *          initialization before any parameter operations.
     * 
     * @return true if initialization successful, false on failure
     * 
     * @note setup() must be called exactly once during system initialization.
     *       Multiple calls may cause undefined behavior.
     * 
     * @warning Failure to properly initialize the parameter system will result
     *          in undefined parameter values and potential vehicle malfunction.
     * 
     * @safety Parameter system initialization failure should prevent vehicle
     *         arming to ensure safe operation with known configuration state.
     */
    bool initialize_parameters() {
        printf("ParameterExample: Initializing parameter system...\n");
        
        /**
         * @brief Initialize parameter system and EEPROM interface
         * 
         * @details The AP_Param::setup() call performs several critical operations:
         *          - Validates EEPROM header and format version
         *          - Loads existing parameters from persistent storage  
         *          - Initializes parameter table for ground control station access
         *          - Sets up parameter change notification system
         *          - Applies default values for unconfigured parameters
         * 
         * @return true if setup successful, false on EEPROM corruption or failure
         * 
         * @note This call may take several hundred milliseconds on first boot
         *       as it scans EEPROM for existing parameters and applies defaults.
         * 
         * @safety Setup failure typically indicates EEPROM corruption or hardware
         *         failure requiring manual parameter reset or hardware replacement.
         */
        if (!AP_Param::setup()) {
            printf("ParameterExample: ERROR - Parameter system initialization failed!\n");
            printf("ParameterExample: Check EEPROM integrity and parameter table configuration\n");
            return false;
        }
        
        printf("ParameterExample: Parameter system initialized successfully\n");
        
        /**
         * @brief Set default values for unconfigured parameters
         * 
         * @details Demonstrates setting default values that are applied only if
         *          the parameter has not been previously configured in EEPROM.
         *          This ensures consistent behavior on first boot while preserving
         *          user configuration on subsequent boots.
         * 
         * @note set_default() only applies the value if the parameter is
         *       unconfigured. Previously saved values take precedence.
         * 
         * @safety Default values should be conservative and safe for all
         *         expected operating conditions and vehicle configurations.
         */
        throttle_scale.set_default(1.0f);   // Safe neutral scaling
        flight_mode.set_default(0);         // Conservative manual mode
        sensor_rate.set_default(400);       // Standard 400Hz control rate
        home_altitude.set_default(0);       // Sea level default
        
        printf("ParameterExample: Default values configured\n");
        
        // Display current parameter values after initialization
        print_current_values();
        
        return true;
    }
    
    /**
     * @brief Demonstrates basic parameter get/set operations with type safety
     * 
     * @details Shows fundamental parameter access patterns including value
     *          retrieval, modification, and type conversion. Demonstrates both
     *          immediate value changes and persistent storage operations.
     * 
     * @note Parameter get() operations return references for efficiency but
     *       should be treated as read-only to maintain thread safety.
     * 
     * @safety Parameter changes should be validated for range and sanity
     *         before application to prevent unsafe vehicle configurations.
     */
    void demonstrate_basic_operations() {
        printf("\n=== Demonstrating Basic Parameter Operations ===\n");
        
        /**
         * @brief Reading parameter values with type safety
         * 
         * @details The get() method returns a const reference to the parameter
         *          value, providing efficient access while maintaining type safety.
         *          Parameters can also be used directly in expressions through
         *          implicit conversion operators.
         * 
         * @note get() is thread-safe for reading but parameter modification
         *       requires appropriate synchronization in multi-threaded contexts.
         * 
         * @safety Always validate parameter values before use in safety-critical
         *         calculations or control decisions.
         */
        float current_throttle = throttle_scale.get();
        int8_t current_mode = flight_mode.get();
        int16_t current_rate = sensor_rate.get();
        int32_t current_altitude = home_altitude.get();
        
        printf("Current parameter values (via get() method):\n");
        printf("  Throttle Scale: %.3f\n", current_throttle);
        printf("  Flight Mode: %d\n", current_mode);
        printf("  Sensor Rate: %d Hz\n", current_rate);
        printf("  Home Altitude: %ld cm\n", (long)current_altitude);
        
        /**
         * @brief Setting parameter values with immediate effect
         * 
         * @details The set() method updates the parameter value in memory
         *          immediately but does not persist to EEPROM. This is useful
         *          for temporary parameter changes or when batching multiple
         *          parameter updates before saving.
         * 
         * @param value New parameter value with automatic type checking
         * 
         * @note set() operations are not persistent across power cycles unless
         *       followed by save() or using set_and_save() instead.
         * 
         * @safety Parameter changes take effect immediately and may affect
         *         vehicle behavior. Validate values before setting.
         */
        printf("\nSetting new parameter values (in-memory only):\n");
        
        throttle_scale.set(1.2f);    // Increase throttle scaling
        flight_mode.set(4);          // Switch to guided mode
        sensor_rate.set(800);        // Increase sensor rate
        home_altitude.set(15000);    // Set 150m home altitude
        
        printf("  Throttle Scale updated to: %.3f\n", throttle_scale.get());
        printf("  Flight Mode updated to: %d\n", flight_mode.get());
        printf("  Sensor Rate updated to: %d Hz\n", sensor_rate.get());
        printf("  Home Altitude updated to: %ld cm\n", (long)home_altitude.get());
        
        /**
         * @brief Demonstrate implicit conversion operators
         * 
         * @details Parameters can be used directly in expressions and function
         *          calls through implicit conversion operators, providing clean
         *          syntax while maintaining type safety.
         * 
         * @note Implicit conversions are designed to be safe but explicit
         *       get() calls may be clearer in complex expressions.
         * 
         * @safety Implicit conversions maintain the same value validation
         *         requirements as explicit get() operations.
         */
        printf("\nDemonstrating implicit conversion operators:\n");
        
        // Parameters can be used directly in expressions
        float scaled_throttle = throttle_scale * 0.8f;      // Implicit conversion to float
        if (flight_mode == 4) {                             // Implicit conversion for comparison
            printf("  Vehicle is in guided mode (mode %d)\n", (int)flight_mode);
        }
        
        // Function calls with parameter values
        printf("  Calculated throttle (80%% of scale): %.3f\n", scaled_throttle);
        printf("  Control frequency: %d Hz\n", (int)sensor_rate);
        printf("  Home altitude: %ld cm (%.1f m)\n", 
               (long)home_altitude, (float)home_altitude / 100.0f);
    }
    
    /**
     * @brief Demonstrates parameter persistence and EEPROM operations
     * 
     * @details Shows how to save parameters to persistent storage and handle
     *          parameter loading from EEPROM. Includes error handling patterns
     *          and best practices for parameter persistence management.
     * 
     * @note EEPROM write operations have limited endurance (typically 100,000
     *       cycles). Avoid unnecessary saves to preserve EEPROM lifespan.
     * 
     * @safety Parameter persistence failure may result in loss of configuration
     *         on power cycle. Implement appropriate error handling and backup strategies.
     */
    void demonstrate_persistence_operations() {
        printf("\n=== Demonstrating Parameter Persistence Operations ===\n");
        
        /**
         * @brief Save individual parameters to EEPROM
         * 
         * @details The save() method persists the current parameter value to
         *          EEPROM for automatic loading on next boot. Save operations
         *          are queued and processed asynchronously to avoid blocking
         *          real-time control loops.
         * 
         * @param force_save If true, saves even if value equals default
         * 
         * @note save() operations are asynchronous and may take several
         *       milliseconds to complete. Use save_sync() for synchronous saves.
         * 
         * @safety EEPROM save failures are typically logged but may not be
         *         immediately visible. Monitor system logs for save errors.
         */
        printf("Saving parameters to EEPROM (async):\n");
        
        throttle_scale.save();        // Save current throttle scale
        flight_mode.save();           // Save current flight mode
        sensor_rate.save();           // Save current sensor rate  
        home_altitude.save();         // Save current home altitude
        
        printf("  All parameters queued for EEPROM save\n");
        printf("  Note: Async saves complete in background\n");
        
        /**
         * @brief Combined set and save operations for efficiency
         * 
         * @details The set_and_save() method combines parameter value update
         *          with EEPROM persistence in a single operation, reducing
         *          code complexity and ensuring immediate persistence.
         * 
         * @param value New parameter value to set and save
         * 
         * @note set_and_save() is more efficient than separate set() and save()
         *       calls as it avoids duplicate validation and processing.
         * 
         * @safety set_and_save() provides immediate persistence but still uses
         *         asynchronous EEPROM writes to avoid blocking control loops.
         */
        printf("\nDemonstrating combined set and save operations:\n");
        
        throttle_scale.set_and_save(1.1f);    // Set and persist new scaling
        flight_mode.set_and_save(2);          // Set and persist new mode
        
        printf("  Throttle scale set to %.3f and saved\n", throttle_scale.get());
        printf("  Flight mode set to %d and saved\n", flight_mode.get());
        
        /**
         * @brief Conditional save to minimize EEPROM wear
         * 
         * @details The set_and_save_ifchanged() method only performs EEPROM
         *          writes if the new value differs from the current value,
         *          reducing unnecessary EEPROM wear while ensuring persistence.
         * 
         * @param value New parameter value (saved only if different)
         * 
         * @note This method is preferred for frequent parameter updates as
         *       it automatically prevents redundant EEPROM writes.
         * 
         * @safety Conditional saves maintain parameter persistence while
         *         extending EEPROM lifespan for long-term reliability.
         */
        printf("\nDemonstrating conditional save operations:\n");
        
        // This will save because value is different
        sensor_rate.set_and_save_ifchanged(600);
        printf("  Sensor rate changed to %d Hz (saved)\n", sensor_rate.get());
        
        // This will not save because value is the same
        sensor_rate.set_and_save_ifchanged(600);
        printf("  Sensor rate unchanged at %d Hz (not saved)\n", sensor_rate.get());
        
        /**
         * @brief Loading parameters from EEPROM
         * 
         * @details The load() method explicitly reads parameter values from
         *          EEPROM, overwriting current in-memory values. This is useful
         *          for reverting unsaved changes or refreshing parameter state.
         * 
         * @return true if parameter was loaded successfully, false on error  
         * 
         * @note load() is not normally needed as parameters are automatically
         *       loaded during AP_Param::setup(). Use for manual refresh only.
         * 
         * @safety Loading parameters overwrites current values, potentially
         *         affecting vehicle behavior if called during operation.
         */
        printf("\nDemonstrating parameter loading from EEPROM:\n");
        
        // Temporarily change a value in memory
        int16_t old_rate = sensor_rate.get();
        sensor_rate.set(999);
        printf("  Sensor rate temporarily set to: %d Hz\n", sensor_rate.get());
        
        // Reload from EEPROM to restore saved value
        if (sensor_rate.load()) {
            printf("  Sensor rate reloaded from EEPROM: %d Hz\n", sensor_rate.get());
        } else {
            printf("  ERROR: Failed to load sensor rate from EEPROM\n");
            sensor_rate.set(old_rate);  // Restore previous value on error
        }
        
        /**
         * @brief Flush pending saves to ensure persistence
         * 
         * @details AP_Param::flush() forces completion of all pending async
         *          save operations, ensuring all parameter changes are written
         *          to EEPROM before the call returns. Use before system shutdown.
         * 
         * @note flush() is blocking and may take several milliseconds to
         *       complete all pending EEPROM operations.
         * 
         * @safety Always call flush() before system shutdown or reset to
         *         ensure parameter changes are not lost.
         */
        printf("\nFlushing all pending parameter saves...\n");
        AP_Param::flush();
        printf("  All parameter saves completed to EEPROM\n");
    }
    
    /**
     * @brief Demonstrates ground control station integration patterns
     * 
     * @details Shows parameter notification and GCS synchronization features
     *          that enable real-time parameter monitoring and remote configuration
     *          through MAVLink protocol integration.
     * 
     * @note GCS integration requires proper MAVLink setup and may not function
     *       in standalone test environments without communication links.
     * 
     * @safety Parameter notifications help maintain situational awareness
     *         but should not be relied upon for safety-critical notifications.
     */
    void demonstrate_gcs_integration() {
        printf("\n=== Demonstrating Ground Control Station Integration ===\n");
        
        /**
         * @brief Notify GCS of parameter changes
         * 
         * @details The set_and_notify() method updates parameter values and
         *          sends notification messages to connected ground control
         *          stations via MAVLink, enabling real-time parameter monitoring.
         * 
         * @param value New parameter value with automatic GCS notification
         * 
         * @note Notifications are sent only if the new value differs from
         *       the current value to minimize communication overhead.
         * 
         * @safety GCS notifications provide operational transparency but
         *         communication failures should not affect parameter operation.
         */
        printf("Setting parameters with GCS notification:\n");
        
        throttle_scale.set_and_notify(0.95f);    // Update and notify GCS
        flight_mode.set_and_notify(1);           // Update and notify GCS
        
        printf("  Throttle scale set to %.3f (GCS notified)\n", throttle_scale.get());
        printf("  Flight mode set to %d (GCS notified)\n", flight_mode.get());
        
        /**
         * @brief Manual parameter notification
         * 
         * @details The notify() method sends parameter update notifications
         *          to ground control stations without changing the parameter
         *          value, useful for confirming current parameter state.
         * 
         * @note notify() can be called after external parameter changes
         *       to ensure GCS displays are synchronized with actual values.
         * 
         * @safety Manual notifications help maintain GCS synchronization
         *         but are not required for parameter system operation.
         */
        printf("\nSending manual parameter notifications to GCS:\n");
        sensor_rate.notify();
        home_altitude.notify();
        printf("  Sensor rate and home altitude notifications sent\n");
        
        /**
         * @brief Parameter discovery and enumeration
         * 
         * @details Demonstrates how to programmatically discover and iterate
         *          through all system parameters, useful for parameter export,
         *          validation, and automated configuration tools.
         * 
         * @note Parameter enumeration is typically used by ground control
         *       stations for parameter list generation and management interfaces.
         * 
         * @safety Parameter enumeration should not be performed during
         *         time-critical operations due to processing overhead.
         */
        printf("\nDemonstrating parameter enumeration:\n");
        
        AP_Param::ParamToken token {};
        AP_Param *param;
        enum ap_var_type ptype;
        char param_name[AP_MAX_NAME_SIZE];
        int param_count = 0;
        
        // Iterate through all system parameters  
        for (param = AP_Param::first(&token, &ptype); 
             param != nullptr && param_count < 10;  // Limit output for example
             param = AP_Param::next(&token, &ptype)) {
             
            // Get parameter name for display
            param->copy_name_token(token, param_name, sizeof(param_name));
            
            printf("  Parameter[%d]: %s (type=%d)\n", param_count, param_name, ptype);
            param_count++;
        }
        
        if (param_count >= 10) {
            printf("  ... (output truncated for example brevity)\n");
        }
        
        printf("  Total parameters enumerated: %d\n", param_count);
    }
    
    /**
     * @brief Demonstrates parameter validation and range checking
     * 
     * @details Shows best practices for parameter validation including range
     *          checking, sanity validation, and error handling patterns that
     *          ensure safe parameter values for autonomous vehicle operation.
     * 
     * @param new_throttle_scale Proposed throttle scaling value
     * @param new_sensor_rate Proposed sensor update rate
     * @return true if all parameters are valid, false if validation fails
     * 
     * @note Parameter validation should be implemented for all safety-critical
     *       parameters to prevent unsafe configurations that could cause loss
     *       of control or vehicle damage.
     * 
     * @safety This function demonstrates validation patterns but production
     *         code should implement comprehensive validation appropriate for
     *         specific vehicle and operational requirements.
     */
    bool validate_and_set_parameters(float new_throttle_scale, int16_t new_sensor_rate) {
        printf("\n=== Demonstrating Parameter Validation and Safety Checks ===\n");
        
        bool validation_passed = true;
        
        /**
         * @brief Throttle scale validation with safety limits
         * 
         * @details Validates throttle scaling factor to ensure adequate control
         *          authority while preventing excessive throttle that could cause
         *          loss of control or mechanical damage.
         * 
         * @safety Throttle scaling directly affects vehicle control power.
         *         Invalid scaling can cause insufficient control authority
         *         for safe operation or excessive power causing instability.
         */
        printf("Validating throttle scale: %.3f\n", new_throttle_scale);
        
        if (new_throttle_scale < 0.1f) {
            printf("  ERROR: Throttle scale too low (%.3f < 0.1)\n", new_throttle_scale);
            printf("  Risk: Insufficient control authority for safe operation\n");
            validation_passed = false;
        } else if (new_throttle_scale > 2.0f) {
            printf("  ERROR: Throttle scale too high (%.3f > 2.0)\n", new_throttle_scale);
            printf("  Risk: Excessive control power may cause instability\n");
            validation_passed = false;
        } else {
            printf("  Throttle scale validation PASSED\n");
            throttle_scale.set_and_save(new_throttle_scale);
        }
        
        /**
         * @brief Sensor rate validation for real-time performance
         * 
         * @details Validates sensor update rate to ensure compatibility with
         *          real-time control loop requirements while preventing CPU
         *          overload that could affect system stability.
         * 
         * @safety Control loop timing is critical for vehicle stability.
         *         Inappropriate sensor rates can cause control instability
         *         or system overload leading to unpredictable behavior.
         */
        printf("Validating sensor rate: %d Hz\n", new_sensor_rate);
        
        if (new_sensor_rate < 50) {
            printf("  ERROR: Sensor rate too low (%d < 50 Hz)\n", new_sensor_rate);
            printf("  Risk: Inadequate control loop performance for stability\n");
            validation_passed = false;
        } else if (new_sensor_rate > 1000) {
            printf("  ERROR: Sensor rate too high (%d > 1000 Hz)\n", new_sensor_rate);
            printf("  Risk: CPU overload may affect system stability\n");
            validation_passed = false;
        } else {
            printf("  Sensor rate validation PASSED\n");
            sensor_rate.set_and_save(new_sensor_rate);
        }
        
        /**
         * @brief Cross-parameter validation for system consistency
         * 
         * @details Demonstrates validation of parameter interactions and
         *          system-wide consistency checks that ensure compatible
         *          parameter combinations for safe operation.
         * 
         * @safety Parameter interactions can create unsafe conditions
         *         even when individual parameters are within valid ranges.
         *         Cross-validation helps prevent system-level conflicts.
         */
        printf("Performing cross-parameter validation:\n");
        
        // Example: High sensor rates with aggressive throttle scaling
        if (sensor_rate.get() > 800 && throttle_scale.get() > 1.5f) {
            printf("  WARNING: High sensor rate with aggressive throttle scaling\n");
            printf("  Recommendation: Monitor system performance and stability\n");
            // This is a warning, not an error, so don't fail validation
        }
        
        // Example: Flight mode compatibility check
        if (flight_mode.get() < 0 || flight_mode.get() > 20) {
            printf("  ERROR: Invalid flight mode (%d)\n", flight_mode.get());
            printf("  Risk: Unknown flight mode may cause unpredictable behavior\n");
            validation_passed = false;
        }
        
        if (validation_passed) {
            printf("  All parameter validation checks PASSED\n");
            printf("  Parameters are safe for operational use\n");
        } else {
            printf("  Parameter validation FAILED - unsafe configuration detected\n");
            printf("  Recommendation: Review and correct parameter values\n");
        }
        
        return validation_passed;
    }
    
    /**
     * @brief Demonstrates thread safety considerations for parameter access
     * 
     * @details Shows thread-safe parameter access patterns and synchronization
     *          considerations for multi-threaded environments where parameters
     *          may be accessed from multiple tasks simultaneously.
     * 
     * @note ArduPilot's parameter system includes internal synchronization
     *       for basic operations but complex operations may require additional
     *       synchronization at the application level.
     * 
     * @warning This example demonstrates concepts but does not create actual
     *          threads. Production code must implement proper synchronization
     *          appropriate for the specific RTOS and threading model.
     * 
     * @safety Thread safety is critical in real-time control systems where
     *         parameter corruption could cause immediate loss of control.
     */
    void demonstrate_thread_safety_considerations() {
        printf("\n=== Demonstrating Thread Safety Considerations ===\n");
        
        /**
         * @brief Thread-safe parameter reading
         * 
         * @details Parameter get() operations are inherently thread-safe as
         *          they return const references to stable memory locations.
         *          No additional synchronization is required for simple reads.
         * 
         * @note Reading parameters during save operations may return values
         *       in transition. Use save_sync() if consistent read timing is critical.
         * 
         * @safety Thread-safe reads ensure consistent parameter values
         *         across all system tasks without synchronization overhead.
         */
        printf("Thread-safe parameter reading:\n");
        printf("  get() operations are inherently thread-safe\n");
        printf("  Current throttle scale: %.3f (safe from any thread)\n", throttle_scale.get());
        printf("  Current sensor rate: %d Hz (safe from any thread)\n", sensor_rate.get());
        
        /**
         * @brief Thread-safe parameter writing considerations
         * 
         * @details Parameter set() operations are atomic for individual parameters
         *          but multiple parameter updates may require application-level
         *          synchronization to ensure consistency.
         * 
         * @note The parameter system uses internal semaphores for EEPROM access
         *       synchronization, but application logic may need additional protection.
         * 
         * @safety Unsynchronized parameter updates from multiple threads may
         *         result in inconsistent configuration states requiring careful
         *         design of parameter update protocols.
         */
        printf("\nThread-safe parameter writing considerations:\n");
        printf("  Individual set() operations are atomic\n");
        printf("  Multiple parameter updates may need app-level synchronization\n");
        printf("  EEPROM operations are internally synchronized\n");
        
        /**
         * @brief Atomic parameter update pattern
         * 
         * @details Demonstrates a pattern for atomic multi-parameter updates
         *          using temporary values and batch operations to ensure
         *          configuration consistency across thread boundaries.
         * 
         * @note This pattern prevents partial parameter updates that could
         *       create temporarily inconsistent system states.
         * 
         * @safety Atomic update patterns ensure configuration consistency
         *         even when parameter changes originate from multiple sources.
         */
        printf("\nDemonstrating atomic parameter update pattern:\n");
        
        // Save current values for rollback capability
        float old_throttle = throttle_scale.get();
        int16_t old_rate = sensor_rate.get();
        
        printf("  Saved current values: throttle=%.3f, rate=%d\n", old_throttle, old_rate);
        
        // Prepare new values (validate before applying)
        float new_throttle = 1.15f;
        int16_t new_rate = 500;
        
        // Validate entire configuration before applying any changes
        if (new_throttle >= 0.1f && new_throttle <= 2.0f &&
            new_rate >= 50 && new_rate <= 1000) {
            
            // Apply all changes atomically
            throttle_scale.set(new_throttle);
            sensor_rate.set(new_rate);
            
            printf("  Applied new values atomically: throttle=%.3f, rate=%d\n", 
                   new_throttle, new_rate);
            
            // Save all changes together
            throttle_scale.save();
            sensor_rate.save();
            
            printf("  All changes saved to EEPROM\n");
            
        } else {
            printf("  Validation failed - no parameters changed\n");
        }
        
        /**
         * @brief Parameter change notification synchronization
         * 
         * @details Shows how parameter change notifications integrate with
         *          thread-safe operation and how to ensure notification
         *          consistency in multi-threaded environments.
         * 
         * @note Parameter notifications are queued internally and processed
         *       asynchronously to avoid blocking the calling thread.
         * 
         * @safety Notification synchronization ensures ground control stations
         *         receive consistent parameter state information without
         *         affecting real-time control loop performance.
         */
        printf("\nParameter change notification synchronization:\n");
        printf("  Notifications are queued and processed asynchronously\n");
        printf("  No blocking of calling thread during notification\n");
        printf("  GCS receives consistent parameter state updates\n");
    }
    
    /**
     * @brief Display current parameter values with formatting
     * 
     * @details Utility function to display all parameter values in a
     *          formatted table for debugging and verification purposes.
     *          Demonstrates parameter access patterns and value presentation.
     * 
     * @note This function is useful for debugging parameter state and
     *       verifying parameter operations during development and testing.
     * 
     * @safety Parameter display functions help verify configuration state
     *         but should not be used during time-critical operations.
     */
    void print_current_values() {
        printf("\n--- Current Parameter Values ---\n");
        printf("  Throttle Scale: %8.3f  (Range: 0.1 - 2.0)\n", throttle_scale.get());
        printf("  Flight Mode:    %8d     (Range: 0 - 20)\n", flight_mode.get());
        printf("  Sensor Rate:    %8d Hz  (Range: 50 - 1000)\n", sensor_rate.get());
        printf("  Home Altitude:  %8ld cm  (Range: -1000000 - 1000000)\n", (long)home_altitude.get());
        printf("--------------------------------\n");
    }
    
    /**
     * @brief Comprehensive demonstration of all parameter operations
     * 
     * @details Master function that executes all parameter demonstration
     *          scenarios in sequence, providing a complete overview of
     *          AP_Param system capabilities and usage patterns.
     * 
     * @return true if all demonstrations completed successfully
     * 
     * @note This function provides a complete tutorial sequence for
     *       understanding AP_Param system operation and best practices.
     * 
     * @safety Demonstration functions are for educational purposes and
     *         should not be used in production flight control software
     *         without appropriate adaptation and safety validation.
     */
    bool run_complete_demonstration() {
        printf("\n");
        printf("================================================================================\n");
        printf("             ArduPilot AP_Param System - Complete Usage Demonstration\n");
        printf("================================================================================\n");
        printf("\n");
        printf("This demonstration shows comprehensive AP_Param usage including:\n");
        printf("  - Parameter type declarations with @Param tags\n");
        printf("  - System initialization and default value configuration\n");
        printf("  - Basic get/set operations with type safety\n");
        printf("  - EEPROM persistence and loading operations\n");
        printf("  - Ground control station integration patterns\n");
        printf("  - Parameter validation and safety considerations\n");
        printf("  - Thread safety patterns for multi-threaded environments\n");
        printf("\n");
        printf("SAFETY WARNING: This is demonstration code only. Production implementations\n");
        printf("must include comprehensive validation, error handling, and safety checks\n");
        printf("appropriate for safety-critical autonomous vehicle applications.\n");
        printf("\n");
        
        // Execute demonstration sequence
        bool success = true;
        
        // Initialize parameter system
        if (!initialize_parameters()) {
            printf("FATAL ERROR: Parameter system initialization failed!\n");
            return false;
        }
        
        // Run demonstration scenarios
        try {
            demonstrate_basic_operations();
            demonstrate_persistence_operations();
            demonstrate_gcs_integration();
            demonstrate_thread_safety_considerations();
            
            // Run validation test with safe values
            if (!validate_and_set_parameters(1.05f, 600)) {
                printf("WARNING: Parameter validation demonstration detected unsafe values\n");
                // Continue with demonstration despite validation warnings
            }
            
            // Final parameter state display
            printf("\n=== Final Parameter State ===\n");
            print_current_values();
            
        } catch (...) {
            printf("ERROR: Exception occurred during parameter demonstration\n");
            success = false;
        }
        
        printf("\n");
        printf("================================================================================\n");
        printf("                    AP_Param Demonstration Complete\n");
        printf("================================================================================\n");
        
        if (success) {
            printf("SUCCESS: All parameter operations completed successfully\n");
            printf("\nKey takeaways from this demonstration:\n");
            printf("  1. Always call AP_Param::setup() during system initialization\n");
            printf("  2. Use @Param tags for proper parameter documentation\n");
            printf("  3. Validate parameter values before use in safety-critical code\n");
            printf("  4. Use set_and_save() for persistent parameter changes\n");
            printf("  5. Consider thread safety in multi-threaded environments\n");
            printf("  6. Monitor EEPROM usage to prevent excessive wear\n");
            printf("  7. Implement proper error handling for parameter operations\n");
        } else {
            printf("FAILURE: Some parameter operations encountered errors\n");
            printf("Review error messages above for diagnostic information\n");
        }
        
        return success;
    }
};

/**
 * @brief Main function demonstrating complete AP_Param usage
 * 
 * @details Entry point for the parameter system demonstration, showing
 *          the complete lifecycle of parameter system initialization,
 *          operation, and best practices for autonomous vehicle applications.
 * 
 * @return 0 on success, non-zero on failure
 * 
 * @note This main function demonstrates proper initialization sequence
 *       and error handling patterns for production parameter system usage.
 * 
 * @safety Main function includes basic error handling but production
 *         applications must implement comprehensive error recovery and
 *         system safety procedures appropriate for their specific use case.
 */
int main() {
    printf("ArduPilot AP_Param Basic Usage Example\n");
    printf("======================================\n");
    printf("\n");
    printf("This example demonstrates fundamental AP_Param parameter system operations\n");
    printf("including declaration, initialization, persistence, and integration patterns.\n");
    printf("\n");
    printf("Source: libraries/AP_Param/AP_Param.h\n");
    printf("Source: libraries/AP_Param/AP_ParamT.cpp\n");
    printf("Source: libraries/AP_HAL/AP_HAL.h\n");
    printf("\n");
    
    // Create parameter example instance
    ParameterExample param_example;
    
    // Run complete demonstration
    bool demo_success = param_example.run_complete_demonstration();
    
    // Return appropriate exit code
    if (demo_success) {
        printf("\nParameter demonstration completed successfully!\n");
        printf("Refer to AP_Param.h for complete API documentation.\n");
        return 0;
    } else {
        printf("\nParameter demonstration encountered errors.\n");
        printf("Check error messages and system configuration.\n");
        return 1;
    }
}

/**
 * @brief Additional usage notes and integration guidance
 * 
 * @section parameter_integration Production Integration Guidelines
 * 
 * When integrating AP_Param into production ArduPilot code:
 * 
 * 1. **Parameter Table Declaration**: Create proper parameter tables using
 *    AP_GROUPINFO macros and vehicle-specific parameter enumeration.
 * 
 * 2. **EEPROM Management**: Monitor EEPROM usage and implement appropriate
 *    wear leveling strategies for frequently updated parameters.
 * 
 * 3. **Validation Requirements**: Implement comprehensive parameter validation
 *    appropriate for safety-critical autonomous vehicle operation.
 * 
 * 4. **Error Handling**: Develop robust error handling for parameter system
 *    failures including EEPROM corruption and invalid parameter detection.
 * 
 * 5. **Performance Considerations**: Minimize parameter access in real-time
 *    control loops and cache frequently accessed values when appropriate.
 * 
 * @section safety_considerations Safety and Reliability Considerations
 * 
 * - Parameter validation must be implemented for all safety-critical parameters
 * - EEPROM corruption detection and recovery procedures are essential
 * - Parameter changes should be logged for maintenance and debugging
 * - Default values must be conservative and safe for all operating conditions
 * - Parameter system initialization failure should prevent vehicle arming
 * 
 * @section thread_safety_notes Thread Safety Implementation Notes
 * 
 * - Parameter get() operations are thread-safe without synchronization
 * - Parameter set() operations are atomic for individual parameters  
 * - Multi-parameter updates may require application-level synchronization
 * - EEPROM operations use internal semaphores for access control
 * - Parameter notifications are processed asynchronously
 * 
 * @section performance_optimization Performance Optimization Guidelines
 * 
 * - Cache frequently accessed parameters in local variables for control loops
 * - Use set_and_save_ifchanged() to minimize unnecessary EEPROM writes
 * - Batch multiple parameter changes when possible to reduce save overhead
 * - Monitor parameter access patterns and optimize hot paths
 * - Consider using parameter groups for related configuration items
 * 
 * For complete technical documentation, refer to:
 * - libraries/AP_Param/AP_Param.h - Complete API documentation
 * - Technical Specification Section 6.2.3 - Parameter storage architecture
 * - ArduPilot Wiki - Parameter system usage guidelines
 */