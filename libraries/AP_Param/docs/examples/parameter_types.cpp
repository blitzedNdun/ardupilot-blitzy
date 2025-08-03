/**
 * @file parameter_types.cpp
 * @brief Comprehensive examples demonstrating all supported AP_Param data types
 * 
 * @details This file provides complete examples for all parameter types supported
 *          by ArduPilot's parameter system, including scalar types (INT8, INT16, 
 *          INT32, FLOAT), vector types (Vector3f), and parameter groups with 
 *          proper @Param documentation following ArduPilot standards.
 * 
 * @section examples_overview Examples Overview
 * 
 * The examples demonstrate:
 * - All scalar parameter types with range specifications
 * - Vector3f parameter usage with individual element access
 * - Comprehensive @Param tag examples with metadata
 * - Parameter flags usage for special behaviors
 * - Frame-type filtering for vehicle-specific parameters
 * - Parameter validation patterns and type operations
 * - Parameter casting and conversion methods
 * - Parameter persistence and default value handling
 * 
 * @section param_documentation Parameter Documentation Standards
 * 
 * All parameters include complete @Param documentation with:
 * - @DisplayName: Human-readable parameter name for ground stations
 * - @Description: Detailed explanation of parameter function and usage
 * - @Range: Valid parameter value ranges with units
 * - @Units: Physical units (m, deg, m/s, etc.) following standard conventions
 * - @Increment: Recommended increment for ground station adjustment
 * - @User: User access level (Standard, Advanced, Developer)
 * - @Values: Enumerated values with descriptions for discrete parameters
 * - @Bitmask: Bit field descriptions for bitmask parameters
 * - @RebootRequired: Indicates if parameter change requires system restart
 * - @Volatile: Parameters that change frequently during operation
 * 
 * @author ArduPilot Development Team
 * @since ArduPilot 4.0+
 * 
 * @see AP_Param.h for complete parameter system documentation
 * @see AP_Math.h for Vector3f implementation details
 */

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_HAL/AP_HAL.h>

/**
 * @class ParameterTypesExample
 * @brief Comprehensive demonstration of all ArduPilot parameter types
 * 
 * @details This class showcases every supported parameter type with proper
 *          documentation, validation, and usage patterns. It serves as both
 *          a reference implementation and a testing framework for parameter
 *          system functionality across different data types.
 * 
 * @section parameter_organization Parameter Organization
 * 
 * Parameters are organized into logical groups:
 * - **Basic Scalar Types**: INT8, INT16, INT32, FLOAT demonstrations
 * - **Vector Parameters**: Vector3f with 3D coordinate examples
 * - **Enumeration Examples**: Typed enum parameters with validation
 * - **Advanced Features**: Flags, frame filtering, and special behaviors
 * - **Validation Patterns**: Range checking and type conversion examples
 * 
 * @section usage_patterns Usage Patterns
 * 
 * Each parameter type includes examples of:
 * - Declaration with proper @Param documentation
 * - Reading values using get() and cast operators
 * - Setting values using set(), set_and_save(), set_and_save_ifchanged()
 * - Type conversion and validation operations
 * - Integration with ArduPilot's parameter management system
 */
class ParameterTypesExample {
public:
    /**
     * @brief Static parameter table defining all example parameters
     * 
     * @details This table demonstrates proper parameter definition using
     *          ArduPilot's parameter table macros. Each entry shows different
     *          parameter types, flags, and configuration options.
     */
    static const struct AP_Param::GroupInfo var_info[];

    // ========================================================================
    // SCALAR PARAMETER TYPES - Basic Data Types
    // ========================================================================

    /**
     * @brief 8-bit signed integer parameter example
     * 
     * @details Demonstrates AP_Int8 usage for small integer values, boolean
     *          flags, and enumeration parameters. Range: -128 to 127.
     * 
     * @Param{ExampleTypes:ENABLE}
     * @DisplayName Example Enable Flag
     * @Description Controls whether the example system is active and processing data
     * @Range 0 1
     * @Values 0:Disabled,1:Enabled
     * @User Standard
     * @RebootRequired False
     */
    AP_Int8 enable_flag;

    /**
     * @brief 8-bit integer with percentage values
     * 
     * @details Common pattern for percentage-based parameters using AP_Int8
     *          for memory efficiency while providing 0-100% range coverage.
     * 
     * @Param{ExampleTypes:BATTERY_PCT}
     * @DisplayName Battery Level Percentage
     * @Description Current battery charge level as percentage of full capacity
     * @Range 0 100
     * @Units %
     * @Increment 1
     * @User Standard
     * @Volatile True
     */
    AP_Int8 battery_percentage;

    /**
     * @brief 16-bit signed integer parameter example
     * 
     * @details Demonstrates AP_Int16 usage for medium-range values like
     *          altitudes, servo pulse widths, and angle measurements.
     *          Range: -32,768 to 32,767.
     * 
     * @Param{ExampleTypes:MAX_ALT}
     * @DisplayName Maximum Operating Altitude
     * @Description Maximum altitude above home position for autonomous operations
     * @Range 10 1000
     * @Units m
     * @Increment 10
     * @User Standard
     * @RebootRequired False
     */
    AP_Int16 max_altitude;

    /**
     * @brief 16-bit integer for servo control
     * 
     * @details Typical servo pulse width parameter showing standard PWM
     *          ranges used for servo and ESC control in ArduPilot systems.
     * 
     * @Param{ExampleTypes:SERVO_MIN}
     * @DisplayName Servo Minimum Pulse Width
     * @Description Minimum pulse width sent to servo for full deflection
     * @Range 800 1300
     * @Units PWM
     * @Increment 10
     * @User Advanced
     * @RebootRequired False
     */
    AP_Int16 servo_min_pwm;

    /**
     * @brief 32-bit signed integer parameter example
     * 
     * @details Demonstrates AP_Int32 usage for large values, bitmasks,
     *          and high-precision measurements. Range: ±2,147,483,647.
     * 
     * @Param{ExampleTypes:SERIAL_NUM}
     * @DisplayName Vehicle Serial Number
     * @Description Unique serial number for vehicle identification and tracking
     * @Range 1000000 2147483647
     * @User Advanced
     * @RebootRequired True
     */
    AP_Int32 serial_number;

    /**
     * @brief 32-bit integer bitmask parameter
     * 
     * @details Demonstrates bitmask usage for multiple boolean options
     *          packed into a single 32-bit parameter with detailed bit
     *          descriptions for ground control station integration.
     * 
     * @Param{ExampleTypes:OPTIONS}
     * @DisplayName System Option Flags
     * @Description Bitmask of various system options and feature enables
     * @Bitmask 0:GPS Required,1:Compass Required,2:Barometer Required,3:RC Override,4:Motor Test Enable,5:Log All Data,6:Advanced Failsafes,7:Precision Landing
     * @User Advanced
     * @RebootRequired True
     */
    AP_Int32 option_flags;

    /**
     * @brief IEEE 754 32-bit floating point parameter example
     * 
     * @details Demonstrates AP_Float usage for physical measurements,
     *          calibration values, and precise numeric parameters.
     *          Provides ~7 decimal digits of precision.
     * 
     * @Param{ExampleTypes:MAX_SPEED}
     * @DisplayName Maximum Operational Speed
     * @Description Maximum allowed speed for autonomous navigation and safety
     * @Range 0.1 50.0
     * @Units m/s
     * @Increment 0.5
     * @User Standard
     * @RebootRequired False
     */
    AP_Float max_speed;

    /**
     * @brief Floating point calibration parameter
     * 
     * @details Shows typical calibration coefficient usage with AP_Float
     *          for sensor scaling, offset correction, and system tuning.
     * 
     * @Param{ExampleTypes:ACCEL_CAL}
     * @DisplayName Accelerometer Calibration Scale
     * @Description Scaling factor for accelerometer calibration correction
     * @Range 0.8 1.2
     * @Increment 0.001
     * @User Developer
     * @RebootRequired False
     * @Volatile False
     */
    AP_Float accel_scale_factor;

    /**
     * @brief Floating point angle parameter in degrees
     * 
     * @details Demonstrates angle parameter handling with proper units
     *          and range specifications for angular measurements.
     * 
     * @Param{ExampleTypes:TRIM_ANGLE}
     * @DisplayName Control Surface Trim Angle
     * @Description Neutral position trim angle for control surface alignment
     * @Range -15.0 15.0
     * @Units deg
     * @Increment 0.1
     * @User Advanced
     * @RebootRequired False
     */
    AP_Float trim_angle_deg;

    // ========================================================================
    // VECTOR PARAMETER TYPES - Multi-dimensional Data
    // ========================================================================

    /**
     * @brief Three-dimensional vector parameter example
     * 
     * @details Demonstrates AP_Vector3f usage for 3D coordinates, offsets,
     *          and calibration vectors. Contains three IEEE 754 32-bit
     *          floating point values (x, y, z) stored as 12 bytes total.
     * 
     * @Param{ExampleTypes:OFFSET}
     * @DisplayName 3D Position Offset Vector
     * @Description Three-dimensional offset vector for sensor positioning relative to vehicle center
     * @Range -10.0 10.0
     * @Units m
     * @Increment 0.01
     * @User Advanced
     * @RebootRequired False
     */
    AP_Vector3f position_offset;

    /**
     * @brief Calibration vector for sensor correction
     * 
     * @details Shows typical usage of Vector3f for sensor bias correction,
     *          demonstrating individual component access and vector operations.
     * 
     * @Param{ExampleTypes:GYRO_BIAS}
     * @DisplayName Gyroscope Bias Vector
     * @Description Three-axis gyroscope bias correction vector from calibration
     * @Range -0.5 0.5
     * @Units rad/s
     * @Increment 0.001
     * @User Developer
     * @RebootRequired False
     * @Volatile False
     */
    AP_Vector3f gyro_bias_vector;

    /**
     * @brief PID gain vector example
     * 
     * @details Demonstrates using Vector3f to store related gain parameters
     *          (P, I, D) as a single parameter for simplified tuning.
     * 
     * @Param{ExampleTypes:PID_GAINS}
     * @DisplayName PID Controller Gains
     * @Description Proportional, Integral, and Derivative gains as vector (P, I, D)
     * @Range 0.0 10.0
     * @Increment 0.01
     * @User Advanced
     * @RebootRequired False
     */
    AP_Vector3f pid_gains;

    // ========================================================================
    // FRAME-TYPE FILTERED PARAMETERS - Vehicle-Specific Parameters
    // ========================================================================

    /**
     * @brief Multirotor-specific parameter example
     * 
     * @details Demonstrates frame-type filtering to show parameters only
     *          when appropriate vehicle types are active. This parameter
     *          is only visible for multirotor vehicles.
     * 
     * @Param{ExampleTypes:MOTOR_SPIN}
     * @DisplayName Motor Spin When Armed
     * @Description Minimum motor speed when vehicle is armed for multirotor safety
     * @Range 0.0 0.3
     * @Increment 0.01
     * @User Standard
     * @RebootRequired False
     */
    AP_Float motor_spin_armed;

    /**
     * @brief Fixed-wing specific parameter example
     * 
     * @details Shows parameter visible only for fixed-wing aircraft,
     *          demonstrating vehicle-specific parameter organization.
     * 
     * @Param{ExampleTypes:AIRSPEED_MIN}
     * @DisplayName Minimum Airspeed
     * @Description Minimum airspeed for stable flight in autonomous modes
     * @Range 5.0 30.0
     * @Units m/s
     * @Increment 0.5
     * @User Standard
     * @RebootRequired False
     */
    AP_Float min_airspeed;

    /**
     * @brief Rover-specific parameter example
     * 
     * @details Parameter visible only for ground rovers, showing
     *          vehicle-specific configuration options.
     * 
     * @Param{ExampleTypes:WHEEL_BASE}
     * @DisplayName Vehicle Wheelbase Length
     * @Description Distance between front and rear axles for steering calculations
     * @Range 0.1 5.0
     * @Units m
     * @Increment 0.01
     * @User Advanced
     * @RebootRequired True
     */
    AP_Float wheelbase_length;

    // ========================================================================
    // SPECIAL FLAG PARAMETERS - Advanced Parameter Features
    // ========================================================================

    /**
     * @brief Internal-use parameter example
     * 
     * @details Demonstrates AP_PARAM_FLAG_INTERNAL_USE_ONLY for parameters
     *          that should not be modified by users but are visible for
     *          monitoring and diagnostics.
     * 
     * @Param{ExampleTypes:RUNTIME_HRS}
     * @DisplayName Total Runtime Hours
     * @Description Cumulative system runtime in hours for maintenance tracking
     * @Range 0 100000
     * @Units h
     * @User Developer
     * @Volatile True
     */
    AP_Float total_runtime_hours;

    /**
     * @brief Hidden parameter example
     * 
     * @details Shows usage of AP_PARAM_FLAG_HIDDEN for completely internal
     *          parameters that should never be exposed to ground stations.
     * 
     * @Param{ExampleTypes:DEBUG_KEY}
     * @DisplayName Debug Authentication Key
     * @Description Internal authentication key for debug access (hidden from GCS)
     * @Range 0 2147483647
     * @User Developer
     */
    AP_Int32 debug_auth_key;

    /**
     * @brief Enable parameter controlling subtree visibility
     * 
     * @details Demonstrates AP_PARAM_FLAG_ENABLE usage where this parameter
     *          controls visibility of related parameters in its subtree.
     * 
     * @Param{ExampleTypes:ADVANCED_EN}
     * @DisplayName Advanced Features Enable
     * @Description Enable advanced features and show related parameters
     * @Range 0 1
     * @Values 0:Disabled,1:Enabled
     * @User Advanced
     * @RebootRequired True
     */
    AP_Int8 advanced_enable;

    /**
     * @brief Parameter visible only when advanced features enabled
     * 
     * @details This parameter becomes visible only when advanced_enable
     *          is set to 1, demonstrating hierarchical parameter visibility.
     * 
     * @Param{ExampleTypes:ADV_TIMEOUT}
     * @DisplayName Advanced Feature Timeout
     * @Description Timeout for advanced feature operations in milliseconds
     * @Range 100 30000
     * @Units ms
     * @Increment 100
     * @User Developer
     * @RebootRequired False
     */
    AP_Int16 advanced_timeout;

    // ========================================================================
    // ENUMERATION PARAMETER EXAMPLE
    // ========================================================================

    /**
     * @brief Enumeration for system operating modes
     * 
     * @details Defines operating modes for type-safe enumeration parameter
     *          usage, ensuring only valid mode values can be assigned.
     */
    enum class SystemMode : uint8_t {
        MANUAL = 0,      ///< Manual operation mode
        STABILIZE = 1,   ///< Stabilized assistance mode  
        AUTO = 2,        ///< Fully autonomous mode
        RTL = 3,         ///< Return to launch mode
        LAND = 4,        ///< Automatic landing mode
        HOLD = 5         ///< Position hold mode
    };

    /**
     * @brief Type-safe enumeration parameter
     * 
     * @details Demonstrates AP_Enum usage for type-safe enumeration
     *          parameters that prevent invalid value assignment.
     * 
     * @Param{ExampleTypes:SYS_MODE}
     * @DisplayName System Operating Mode
     * @Description Current system operating mode with automatic mode transitions
     * @Values 0:Manual,1:Stabilize,2:Auto,3:RTL,4:Land,5:Hold
     * @User Standard
     * @RebootRequired False
     */
    AP_Enum<SystemMode> system_mode;

    // ========================================================================
    // CONSTRUCTOR AND PARAMETER OPERATIONS
    // ========================================================================

    /**
     * @brief Default constructor with parameter initialization
     * 
     * @details Initializes all parameters to safe default values and
     *          demonstrates proper parameter initialization patterns.
     */
    ParameterTypesExample() :
        // Initialize scalar parameters with safe defaults
        enable_flag(0),                      // Disabled by default
        battery_percentage(100),             // Full battery assumption
        max_altitude(100),                   // 100m default altitude limit
        servo_min_pwm(1000),                // Standard servo minimum
        serial_number(1000000),              // Default serial number
        option_flags(0),                     // No options enabled by default
        max_speed(10.0f),                    // Conservative 10 m/s speed limit
        accel_scale_factor(1.0f),            // Unity scale factor
        trim_angle_deg(0.0f),                // No trim angle
        
        // Initialize vector parameters with zero vectors
        position_offset(0.0f, 0.0f, 0.0f),  // No position offset
        gyro_bias_vector(0.0f, 0.0f, 0.0f), // No gyro bias
        pid_gains(1.0f, 0.1f, 0.05f),       // Basic PID gains (P, I, D)
        
        // Initialize frame-specific parameters
        motor_spin_armed(0.1f),              // 10% motor spin when armed
        min_airspeed(12.0f),                 // 12 m/s minimum airspeed
        wheelbase_length(1.0f),              // 1 meter wheelbase
        
        // Initialize special flag parameters
        total_runtime_hours(0.0f),           // Zero runtime initially
        debug_auth_key(0),                   // No debug key by default
        advanced_enable(0),                  // Advanced features disabled
        advanced_timeout(5000),              // 5 second timeout
        
        // Initialize enumeration parameter
        system_mode(SystemMode::MANUAL)      // Start in manual mode
    {
        // Constructor body for additional initialization if needed
    }

    // ========================================================================
    // PARAMETER ACCESS AND MANIPULATION EXAMPLES
    // ========================================================================

    /**
     * @brief Demonstrate scalar parameter reading operations
     * 
     * @details Shows various methods for reading parameter values including
     *          direct access, casting, and type conversion operations.
     */
    void demonstrate_scalar_reading() {
        // Method 1: Using get() method for explicit access
        int8_t enable_state = enable_flag.get();
        int16_t altitude_limit = max_altitude.get();
        float speed_limit = max_speed.get();
        
        // Method 2: Using implicit cast operators
        if (enable_flag) {  // Implicit conversion to bool-like
            float current_speed = max_speed;  // Implicit cast to float
            int32_t options = option_flags;   // Implicit cast to int32_t
        }
        
        // Method 3: Using cast_to_float() for uniform float access
        float enable_as_float = enable_flag.cast_to_float(AP_PARAM_INT8);
        float altitude_as_float = max_altitude.cast_to_float(AP_PARAM_INT16);
        float speed_as_float = max_speed.cast_to_float(AP_PARAM_FLOAT);
        
        // Demonstrate const reference access for efficiency
        const float &speed_ref = max_speed.get();
        // Use speed_ref without copying the value
        
        (void)enable_state;
        (void)altitude_limit;
        (void)speed_limit;
        (void)current_speed;
        (void)options;
        (void)enable_as_float;
        (void)altitude_as_float;
        (void)speed_as_float;
        (void)speed_ref;
    }

    /**
     * @brief Demonstrate scalar parameter writing operations
     * 
     * @details Shows various methods for setting parameter values with
     *          different persistence and notification behaviors.
     */
    void demonstrate_scalar_writing() {
        // Method 1: Basic runtime setting (not persistent)
        enable_flag.set(1);                    // Enable the system
        max_altitude.set(200);                 // Set altitude to 200m
        max_speed.set(15.0f);                  // Set speed to 15 m/s
        
        // Method 2: Set and save immediately (persistent)
        servo_min_pwm.set_and_save(1100);     // Save servo setting
        accel_scale_factor.set_and_save(1.05f); // Save calibration
        
        // Method 3: Conditional save (only if value changed)
        battery_percentage.set_and_save_ifchanged(85); // Save if different
        trim_angle_deg.set_and_save_ifchanged(2.5f);   // Save if changed
        
        // Method 4: Set with ground station notification
        system_mode.set_and_notify(SystemMode::AUTO);  // Notify GCS of mode change
    }

    /**
     * @brief Demonstrate Vector3f parameter operations
     * 
     * @details Shows comprehensive Vector3f parameter usage including
     *          individual component access, vector operations, and
     *          coordinate system transformations.
     */
    void demonstrate_vector_operations() {
        // Method 1: Setting vector values with Vector3f constructor
        position_offset.set(Vector3f(1.2f, -0.5f, 2.1f));
        
        // Method 2: Creating vector from individual components
        Vector3f new_bias(0.01f, -0.02f, 0.005f);
        gyro_bias_vector.set_and_save(new_bias);
        
        // Method 3: Reading vector values
        Vector3f current_offset = position_offset.get();
        const Vector3f &bias_ref = gyro_bias_vector.get();
        
        // Method 4: Individual component access
        float x_offset = current_offset.x;
        float y_offset = current_offset.y;
        float z_offset = current_offset.z;
        
        // Method 5: Vector operations on parameters
        float offset_magnitude = position_offset.get().length();
        Vector3f normalized_offset = position_offset.get().normalized();
        bool is_zero_offset = position_offset.get().is_zero();
        
        // Method 6: Vector arithmetic with parameters
        Vector3f combined_offset = position_offset.get() + bias_ref;
        Vector3f scaled_gains = pid_gains.get() * 1.5f;
        float dot_product = position_offset.get().dot(gyro_bias_vector.get());
        
        // Method 7: Component-wise parameter updates
        Vector3f modified_gains = pid_gains.get();
        modified_gains.x *= 1.1f;  // Adjust proportional gain
        modified_gains.y *= 0.9f;  // Adjust integral gain
        pid_gains.set_and_save_ifchanged(modified_gains);
        
        (void)x_offset;
        (void)y_offset;
        (void)z_offset;
        (void)offset_magnitude;
        (void)normalized_offset;
        (void)is_zero_offset;
        (void)combined_offset;
        (void)scaled_gains;
        (void)dot_product;
    }

    /**
     * @brief Demonstrate enumeration parameter operations
     * 
     * @details Shows type-safe enumeration parameter usage with automatic
     *          validation and conversion between enum values and integers.
     */
    void demonstrate_enum_operations() {
        // Method 1: Type-safe enum assignment
        system_mode.set(SystemMode::AUTO);
        
        // Method 2: Reading enum values
        SystemMode current_mode = system_mode;
        SystemMode mode_copy = static_cast<SystemMode>(system_mode.get());
        
        // Method 3: Enum comparison operations
        if (system_mode == SystemMode::MANUAL) {
            // Handle manual mode
        } else if (current_mode == SystemMode::AUTO) {
            // Handle autonomous mode
        }
        
        // Method 4: Mode transition with validation
        switch (system_mode.get()) {
            case SystemMode::MANUAL:
                // Can transition to any mode from manual
                system_mode.set_and_save(SystemMode::STABILIZE);
                break;
                
            case SystemMode::AUTO:
                // From auto, only allow RTL or LAND
                system_mode.set_and_save(SystemMode::RTL);
                break;
                
            case SystemMode::RTL:
                // RTL can transition to LAND
                system_mode.set_and_save(SystemMode::LAND);
                break;
                
            default:
                // Reset to manual for unknown states
                system_mode.set_and_save(SystemMode::MANUAL);
                break;
        }
        
        (void)mode_copy;
    }

    /**
     * @brief Demonstrate parameter validation patterns
     * 
     * @details Shows common validation patterns for ensuring parameter
     *          values remain within safe and operational ranges.
     */
    void demonstrate_parameter_validation() {
        // Range validation for scalar parameters
        float requested_speed = 25.0f;
        if (requested_speed > 0.1f && requested_speed <= 50.0f) {
            max_speed.set_and_save(requested_speed);
        } else {
            // Reset to safe default if out of range
            max_speed.set_and_save(10.0f);
        }
        
        // Integer range validation with clamping
        int16_t requested_altitude = 1500;  // Above maximum
        if (requested_altitude > 1000) {
            requested_altitude = 1000;  // Clamp to maximum
        }
        if (requested_altitude < 10) {
            requested_altitude = 10;    // Clamp to minimum
        }
        max_altitude.set_and_save(requested_altitude);
        
        // Vector magnitude validation
        Vector3f requested_offset(15.0f, 8.0f, 12.0f);  // Large offset
        if (requested_offset.length() > 10.0f) {
            // Scale down to maximum allowed magnitude
            requested_offset = requested_offset.normalized() * 10.0f;
        }
        position_offset.set_and_save_ifchanged(requested_offset);
        
        // Bitmask validation to ensure only valid bits are set
        int32_t requested_options = 0xFF;  // All bits set
        int32_t valid_mask = 0x7F;         // Only first 8 bits valid
        requested_options &= valid_mask;   // Mask off invalid bits
        option_flags.set_and_save_ifchanged(requested_options);
        
        // Cross-parameter validation
        if (enable_flag.get() && max_speed.get() < 1.0f) {
            // If system enabled, ensure minimum speed is reasonable
            max_speed.set_and_save(5.0f);
        }
    }

    /**
     * @brief Demonstrate parameter persistence patterns
     * 
     * @details Shows different approaches to parameter persistence including
     *          immediate saving, batched updates, and conditional persistence.
     */
    void demonstrate_persistence_patterns() {
        // Pattern 1: Immediate persistence for critical parameters
        enable_flag.set_and_save(1);  // Save immediately for safety
        
        // Pattern 2: Conditional persistence to reduce EEPROM wear
        float new_speed = 12.0f;
        max_speed.set_and_save_ifchanged(new_speed);  // Only save if different
        
        // Pattern 3: Batch configuration updates
        // Set multiple related parameters, then save all at once
        Vector3f new_offset(1.0f, 2.0f, 3.0f);
        Vector3f new_bias(0.01f, 0.02f, 0.03f);
        
        // Set runtime values first (fast)
        position_offset.set(new_offset);
        gyro_bias_vector.set(new_bias);
        max_altitude.set(150);
        
        // Then save all related parameters
        position_offset.save();
        gyro_bias_vector.save();
        max_altitude.save();
        
        // Pattern 4: Conditional save with validation
        Vector3f current_gains = pid_gains.get();
        current_gains.x = 1.2f;  // Modify P gain
        
        // Only save if gains are within reasonable range
        if (current_gains.x > 0.1f && current_gains.x < 5.0f) {
            pid_gains.set_and_save_ifchanged(current_gains);
        }
    }

    /**
     * @brief Demonstrate type conversion and casting operations
     * 
     * @details Shows various methods for converting between parameter types
     *          and extracting numeric values for calculations and display.
     */
    void demonstrate_type_conversions() {
        // Convert all parameter types to float for uniform processing
        float enable_float = enable_flag.cast_to_float(AP_PARAM_INT8);
        float altitude_float = max_altitude.cast_to_float(AP_PARAM_INT16);
        float serial_float = serial_number.cast_to_float(AP_PARAM_INT32);
        float speed_float = max_speed.cast_to_float(AP_PARAM_FLOAT);
        
        // Vector parameter conversion (returns magnitude)
        float offset_magnitude = position_offset.cast_to_float(AP_PARAM_VECTOR3F);
        
        // Demonstrate safe numeric conversions
        int32_t altitude_as_int = static_cast<int32_t>(max_altitude.get());
        uint8_t enable_as_byte = static_cast<uint8_t>(enable_flag.get());
        
        // Boolean conversion patterns
        bool system_enabled = (enable_flag.get() != 0);
        bool has_advanced_features = (option_flags.get() & 0x40) != 0;  // Bit 6
        
        // Range conversion for display (e.g., percentage to 0-1 range)
        float battery_fraction = battery_percentage.get() / 100.0f;
        
        // Angle conversion examples
        float trim_radians = radians(trim_angle_deg.get());
        float trim_centidegrees = trim_angle_deg.get() * 100.0f;
        
        (void)enable_float;
        (void)altitude_float;
        (void)serial_float;
        (void)speed_float;
        (void)offset_magnitude;
        (void)altitude_as_int;
        (void)enable_as_byte;
        (void)system_enabled;
        (void)has_advanced_features;
        (void)battery_fraction;
        (void)trim_radians;
        (void)trim_centidegrees;
    }

    /**
     * @brief Demonstrate parameter default value handling
     * 
     * @details Shows how to work with parameter defaults, reset operations,
     *          and factory configuration restoration.
     */
    void demonstrate_default_handling() {
        // Check if parameter has been configured by user
        bool speed_configured = max_speed.configured();
        bool altitude_configured = max_altitude.configured();
        
        // Reset individual parameters to defaults when needed
        if (!speed_configured) {
            max_speed.set_and_save(10.0f);  // Apply factory default
        }
        
        // Conditional default application
        if (battery_percentage.get() < 0 || battery_percentage.get() > 100) {
            battery_percentage.set_and_save(100);  // Reset to full charge
        }
        
        // Vector parameter default handling
        Vector3f current_offset = position_offset.get();
        if (current_offset.is_nan() || current_offset.length() > 50.0f) {
            // Reset to zero offset if invalid
            position_offset.set_and_save(Vector3f(0.0f, 0.0f, 0.0f));
        }
        
        // System-wide parameter validation and reset
        bool system_config_valid = true;
        
        // Check critical parameters for validity
        if (max_speed.get() <= 0.0f) {
            max_speed.set_and_save(10.0f);
            system_config_valid = false;
        }
        
        if (max_altitude.get() < 10) {
            max_altitude.set_and_save(100);
            system_config_valid = false;
        }
        
        // If any critical parameter was invalid, log the reset
        if (!system_config_valid) {
            // Log parameter reset event
            // (In real code, this would use AP_Logger or similar)
        }
        
        (void)altitude_configured;
    }
};

// ============================================================================
// PARAMETER TABLE DEFINITION - Complete Example with All Features
// ============================================================================

/**
 * @brief Complete parameter table demonstrating all parameter types and flags
 * 
 * @details This parameter table shows every supported parameter definition
 *          macro, flag combination, and configuration option available in
 *          the ArduPilot parameter system.
 */
const struct AP_Param::GroupInfo ParameterTypesExample::var_info[] = {
    
    // Basic scalar parameters with standard definitions
    AP_GROUPINFO("ENABLE", 0, ParameterTypesExample, enable_flag, 0),
    AP_GROUPINFO("BATTERY_PCT", 1, ParameterTypesExample, battery_percentage, 100),
    AP_GROUPINFO("MAX_ALT", 2, ParameterTypesExample, max_altitude, 100),
    AP_GROUPINFO("SERVO_MIN", 3, ParameterTypesExample, servo_min_pwm, 1000),
    AP_GROUPINFO("SERIAL_NUM", 4, ParameterTypesExample, serial_number, 1000000),
    AP_GROUPINFO("OPTIONS", 5, ParameterTypesExample, option_flags, 0),
    AP_GROUPINFO("MAX_SPEED", 6, ParameterTypesExample, max_speed, 10.0f),
    AP_GROUPINFO("ACCEL_CAL", 7, ParameterTypesExample, accel_scale_factor, 1.0f),
    AP_GROUPINFO("TRIM_ANGLE", 8, ParameterTypesExample, trim_angle_deg, 0.0f),
    
    // Vector parameters
    AP_GROUPINFO("OFFSET", 9, ParameterTypesExample, position_offset, 0.0f),
    AP_GROUPINFO("GYRO_BIAS", 10, ParameterTypesExample, gyro_bias_vector, 0.0f),
    AP_GROUPINFO("PID_GAINS", 11, ParameterTypesExample, pid_gains, 0.0f),
    
    // Frame-type filtered parameters (visible only for specific vehicle types)
    AP_GROUPINFO_FRAME("MOTOR_SPIN", 12, ParameterTypesExample, motor_spin_armed, 0.1f, 
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI),
    
    AP_GROUPINFO_FRAME("AIRSPEED_MIN", 13, ParameterTypesExample, min_airspeed, 12.0f, 
                       AP_PARAM_FRAME_PLANE),
    
    AP_GROUPINFO_FRAME("WHEEL_BASE", 14, ParameterTypesExample, wheelbase_length, 1.0f, 
                       AP_PARAM_FRAME_ROVER),
    
    // Parameters with special flags
    AP_GROUPINFO_FLAGS("RUNTIME_HRS", 15, ParameterTypesExample, total_runtime_hours, 0.0f,
                       AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    AP_GROUPINFO_FLAGS("DEBUG_KEY", 16, ParameterTypesExample, debug_auth_key, 0,
                       AP_PARAM_FLAG_HIDDEN),
    
    // Enable parameter that controls visibility of related parameters
    AP_GROUPINFO_FLAGS("ADVANCED_EN", 17, ParameterTypesExample, advanced_enable, 0,
                       AP_PARAM_FLAG_ENABLE),
    
    // Parameter visible only when advanced_enable is set to 1
    AP_GROUPINFO("ADV_TIMEOUT", 18, ParameterTypesExample, advanced_timeout, 5000),
    
    // Enumeration parameter
    AP_GROUPINFO("SYS_MODE", 19, ParameterTypesExample, system_mode, static_cast<int8_t>(ParameterTypesExample::SystemMode::MANUAL)),
    
    // Combined flags and frame filtering example
    AP_GROUPINFO_FLAGS_FRAME("COMBO_PARAM", 20, ParameterTypesExample, servo_min_pwm, 1000,
                             AP_PARAM_FLAG_INTERNAL_USE_ONLY, AP_PARAM_FRAME_PLANE),
    
    // Parameter table terminator (required)
    AP_GROUPEND
};

// ============================================================================
// USAGE EXAMPLE FUNCTIONS - Practical Implementation Patterns
// ============================================================================

/**
 * @brief Example initialization function showing proper parameter setup
 * 
 * @details Demonstrates how to initialize the parameter system and validate
 *          parameter values during system startup.
 */
void example_parameter_initialization()
{
    // Create parameter example instance
    static ParameterTypesExample param_example;
    
    // Validate critical parameters and apply safe defaults if needed
    if (param_example.max_speed.get() <= 0.0f || param_example.max_speed.get() > 50.0f) {
        param_example.max_speed.set_and_save(10.0f);  // Safe default speed
    }
    
    if (param_example.max_altitude.get() < 10 || param_example.max_altitude.get() > 1000) {
        param_example.max_altitude.set_and_save(100);  // Safe default altitude
    }
    
    // Initialize vector parameters if not configured
    if (!param_example.position_offset.configured()) {
        param_example.position_offset.set_and_save(Vector3f(0.0f, 0.0f, 0.0f));
    }
    
    // Set vehicle-specific defaults based on frame type
    // (In real code, this would check AP_Param::get_frame_type_flags())
    bool is_copter = true;  // Example frame type detection
    if (is_copter && !param_example.motor_spin_armed.configured()) {
        param_example.motor_spin_armed.set_and_save(0.1f);  // 10% spin for copters
    }
}

/**
 * @brief Example parameter monitoring and validation function
 * 
 * @details Shows how to continuously monitor parameter values and
 *          apply validation rules during system operation.
 */
void example_parameter_monitoring()
{
    static ParameterTypesExample param_example;
    
    // Monitor critical parameters for out-of-range values
    if (param_example.battery_percentage.get() < 0) {
        param_example.battery_percentage.set(0);  // Clamp to minimum
    } else if (param_example.battery_percentage.get() > 100) {
        param_example.battery_percentage.set(100);  // Clamp to maximum
    }
    
    // Validate vector parameter magnitude
    Vector3f current_offset = param_example.position_offset.get();
    if (current_offset.length() > 10.0f) {
        // Scale down excessive offset to maximum allowed
        Vector3f scaled_offset = current_offset.normalized() * 10.0f;
        param_example.position_offset.set_and_save_ifchanged(scaled_offset);
    }
    
    // Cross-parameter validation
    if (param_example.enable_flag.get() && param_example.max_speed.get() < 1.0f) {
        // If system is enabled, ensure reasonable speed limit
        param_example.max_speed.set_and_save(5.0f);
    }
}

/**
 * @brief Example parameter persistence optimization function
 * 
 * @details Demonstrates efficient parameter saving patterns that minimize
 *          EEPROM wear while ensuring critical parameters are preserved.
 */
void example_parameter_persistence()
{
    static ParameterTypesExample param_example;
    static uint32_t last_save_time = 0;
    uint32_t current_time = AP_HAL::millis();
    
    // Batch save related parameters periodically to reduce EEPROM wear
    if (current_time - last_save_time > 60000) {  // Every 60 seconds
        
        // Save calibration parameters if they have changed
        param_example.accel_scale_factor.save();
        param_example.gyro_bias_vector.save();
        param_example.position_offset.save();
        
        // Update runtime counters
        float current_hours = param_example.total_runtime_hours.get();
        current_hours += 1.0f / 60.0f;  // Add 1 minute
        param_example.total_runtime_hours.set_and_save_ifchanged(current_hours);
        
        last_save_time = current_time;
    }
    
    // Immediately save critical safety parameters when changed
    static int8_t last_enable_state = -1;
    int8_t current_enable = param_example.enable_flag.get();
    if (current_enable != last_enable_state) {
        param_example.enable_flag.save();  // Critical safety parameter
        last_enable_state = current_enable;
    }
}

/**
 * @brief Example ground control station integration function
 * 
 * @details Shows how parameters integrate with ground control stations
 *          for monitoring, configuration, and real-time updates.
 */
void example_gcs_integration()
{
    static ParameterTypesExample param_example;
    
    // Demonstrate parameter change notification to GCS
    static ParameterTypesExample::SystemMode last_mode = ParameterTypesExample::SystemMode::MANUAL;
    ParameterTypesExample::SystemMode current_mode = param_example.system_mode.get();
    
    if (current_mode != last_mode) {
        // Notify GCS of mode change
        param_example.system_mode.set_and_notify(current_mode);
        last_mode = current_mode;
    }
    
    // Update volatile parameters that change frequently
    static uint32_t last_battery_update = 0;
    uint32_t current_time = AP_HAL::millis();
    
    if (current_time - last_battery_update > 1000) {  // Every second
        // Simulate battery level decrease (in real code, read from hardware)
        int8_t current_level = param_example.battery_percentage.get();
        if (current_level > 0) {
            param_example.battery_percentage.set(current_level - 1);
            // Note: Don't save volatile parameters to EEPROM frequently
        }
        last_battery_update = current_time;
    }
}

// End of parameter_types.cpp example file