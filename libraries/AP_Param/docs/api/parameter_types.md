# AP_Param Parameter Types Reference

**AP_Param Template Parameter Types API Documentation**

This document provides comprehensive documentation of ArduPilot's template parameter type system, including AP_ParamT, AP_ParamV, AP_Enum classes, and their type-specific operations and conversion methods.

Source: libraries/AP_Param/AP_Param.h, libraries/AP_Param/AP_ParamT.cpp

---

## Table of Contents

1. [Parameter Type System Overview](#parameter-type-system-overview)
2. [Base Parameter Template Classes](#base-parameter-template-classes)
3. [Scalar Parameter Types (AP_ParamT)](#scalar-parameter-types-ap_paramt)
4. [Vector Parameter Types (AP_ParamV)](#vector-parameter-types-ap_paramv)
5. [Enumeration Parameter Types](#enumeration-parameter-types)
6. [Type-Specific Operations](#type-specific-operations)
7. [Operator Overloading and Conversions](#operator-overloading-and-conversions)
8. [Floating-Point Handling](#floating-point-handling)
9. [Usage Examples](#usage-examples)
10. [Best Practices](#best-practices)

---

## Parameter Type System Overview

ArduPilot's parameter system provides a type-safe, template-based approach to parameter management that supports automatic serialization, validation, and conversion operations. The template system ensures compile-time type safety while providing runtime flexibility for parameter operations.

**Core Design Principles:**
- **Type Safety**: Compile-time type checking prevents parameter type mismatches
- **Automatic Conversion**: Implicit conversions enable natural usage patterns
- **Persistent Storage**: Seamless integration with EEPROM/Flash storage systems
- **GCS Integration**: Automatic MAVLink protocol support for ground control stations
- **Memory Efficiency**: Zero-overhead abstractions with optimal memory usage

**Parameter Type Hierarchy:**
```
AP_Param (Base Class)
├── AP_ParamTBase<T, PT> (Template Base)
│   └── AP_ParamT<T, PT> (Scalar Types)
├── AP_ParamV<T, PT> (Vector/Object Types)
├── AP_Enum<E> (8-bit Enumerations)
└── AP_Enum16<E> (16-bit Enumerations)
```

---

## Base Parameter Template Classes

### AP_ParamTBase<T, PT>

The foundational template class for all scalar parameter types, providing common functionality for value storage, persistence, and notification.

#### Class Declaration

```cpp
/**
 * @brief Base template class for scalar parameter types
 * @tparam T The underlying data type (float, int8_t, int16_t, int32_t)
 * @tparam PT The AP_PARAM_* enumeration value for serialization
 */
template<typename T, ap_var_type PT>
class AP_ParamTBase : public AP_Param
{
public:
    static const ap_var_type vtype = PT;
    
protected:
    T _value;  ///< The actual parameter value storage
};
```

#### Core Methods

```cpp
/**
 * @brief Get the current parameter value
 * @return Const reference to the stored value
 * @note Returns a reference to allow efficient access without copying
 */
const T &get(void) const {
    return _value;
}

/**
 * @brief Set the parameter value in memory
 * @param v New value to store
 * @note Does not persist to storage - use save() for persistence
 */
void set(const T &v) {
    _value = v;
}

/**
 * @brief Set parameter value with automatic enable flag handling
 * @param v New value to store
 * @details Special handling for parameters marked with AP_PARAM_FLAG_ENABLE
 *          Invalidates parameter count if value changes to trigger UI refresh
 */
void set_enable(const T &v);

/**
 * @brief Set default value if parameter is unconfigured
 * @param v Default value to apply
 * @details Only sets the value if the parameter has never been configured
 *          Adds to default value registry for GCS display
 */
void set_default(const T &v);

/**
 * @brief Set both current value and default value
 * @param v Value to set as both current and default
 * @details Useful for initialization with known-good defaults
 */
void set_and_default(const T &v);

/**
 * @brief Set value and notify ground control station
 * @param v New value to store
 * @details Only sends notification if value actually changes
 *          Prevents unnecessary GCS traffic for duplicate values
 */
void set_and_notify(const T &v);

/**
 * @brief Set value and save to persistent storage
 * @param v New value to store and persist
 * @details Combines set() and save() operations with floating-point tolerance
 */
void set_and_save(const T &v);

/**
 * @brief Conditional set and save operation
 * @param v New value to store
 * @details Only saves if value differs from current RAM value
 *          Optimizes EEPROM/Flash wear by avoiding unnecessary writes
 */
void set_and_save_ifchanged(const T &v);

/**
 * @brief Convert parameter value to float for generic operations
 * @return Float representation of the parameter value
 * @details Used by MAVLink protocol and generic parameter operations
 */
float cast_to_float(void) const;
```

---

## Scalar Parameter Types (AP_ParamT)

### AP_ParamT<T, PT> Template Class

The primary template class for scalar parameter types, providing implicit conversion operators and type-safe access patterns.

#### Template Specializations

```cpp
// Generic template for integer types (int8_t, int16_t, int32_t)
template<typename T, ap_var_type PT>
class AP_ParamT : public AP_ParamTBase<T, PT>
{
public:
    /**
     * @brief Implicit conversion operator to underlying type
     * @return Const reference to the stored value
     * @warning May cause silent truncation in mixed-type expressions
     * @note Use .get() explicitly to avoid unintended conversions
     */
    operator const T &() const {
        return this->_value;
    }
};

// Specialized template for floating-point parameters
template<>
class AP_ParamT<float, AP_PARAM_FLOAT> : public AP_ParamTBase<float, AP_PARAM_FLOAT>
{
public:
    /**
     * @brief Template conversion operator for floats
     * @return Const reference to float value
     * @details Template prevents implicit conversion to int, avoiding truncation
     */
    template<bool X = true>
    operator const float &() const {
        return this->_value;
    }
    
    /**
     * @brief Explicit conversion to integer
     * @return Integer representation of float value
     * @details Provides safe, explicit conversion when needed
     */
    explicit operator int () const { 
        return (int)this->_value; 
    }
    
    /**
     * @brief Explicit conversion to double precision
     * @return Double representation of float value
     * @details Provides precision upgrade when explicitly requested
     */
    explicit operator double () const { 
        return (double)this->_value; 
    }
};
```

### Predefined Parameter Type Aliases

ArduPilot provides convenient type aliases for common parameter types:

```cpp
/**
 * @brief Parameter type definitions using AP_PARAMDEF macro
 * @details Creates standard parameter types with appropriate enum values
 */

/// Single-precision floating-point parameter
typedef AP_ParamT<float, AP_PARAM_FLOAT> AP_Float;

/// 8-bit signed integer parameter (-128 to 127)
typedef AP_ParamT<int8_t, AP_PARAM_INT8> AP_Int8;

/// 16-bit signed integer parameter (-32768 to 32767) 
typedef AP_ParamT<int16_t, AP_PARAM_INT16> AP_Int16;

/// 32-bit signed integer parameter (-2147483648 to 2147483647)
typedef AP_ParamT<int32_t, AP_PARAM_INT32> AP_Int32;
```

#### Usage Examples

```cpp
class MotorController {
    // Floating-point parameter with default value
    AP_Float spin_min;
    
    // Integer parameter for discrete values
    AP_Int8 motor_count;
    
    // 16-bit parameter for larger ranges
    AP_Int16 pwm_frequency;
    
    // 32-bit parameter for very large values
    AP_Int32 total_flight_time;
    
public:
    void configure_motors() {
        // Natural usage with implicit conversion
        float min_throttle = spin_min;  // Converts to float automatically
        
        // Explicit conversion for type safety
        int motors = (int)motor_count;  // Explicit cast
        
        // Direct arithmetic operations
        if (spin_min > 0.1f) {
            // Safe comparison with automatic conversion
        }
        
        // Assignment with type checking
        spin_min = 0.15f;  // Type-safe assignment
    }
};
```

---

## Vector Parameter Types (AP_ParamV)

### AP_ParamV<T, PT> Template Class

Template class for complex, non-scalar parameter types such as vectors, matrices, and custom objects that require specialized serialization.

#### Class Declaration

```cpp
/**
 * @brief Template class for vector/object parameter types
 * @tparam T The complex type (Vector3f, Matrix3f, custom structs)
 * @tparam PT The AP_PARAM_* enumeration value for serialization
 * @details Used for parameters that cannot be represented as simple scalars
 */
template<typename T, ap_var_type PT>
class AP_ParamV : public AP_Param
{
public:
    static const ap_var_type vtype = PT;
    
protected:
    T _value;  ///< Storage for the complex type
};
```

#### Core Methods

```cpp
/**
 * @brief Get the current parameter value
 * @return Const reference to the stored object
 * @details Zero-copy access to complex parameter types
 */
const T &get(void) const {
    return _value;
}

/**
 * @brief Set the parameter value
 * @param v New object value to store
 * @details Performs deep copy of the object
 */
void set(const T &v) {
    _value = v;
}

/**
 * @brief Set value and notify ground control station
 * @param v New object value to store
 * @details Notifies GCS of parameter change for complex types
 */
void set_and_notify(const T &v);

/**
 * @brief Set value and save to persistent storage
 * @param v New object value to store and persist
 * @details Handles serialization of complex types to storage
 */
void set_and_save(const T &v);

/**
 * @brief Conditional set and save operation
 * @param v New object value to store
 * @details Compares complex objects for equality before saving
 */
void set_and_save_ifchanged(const T &v);

/**
 * @brief Implicit conversion operator to underlying type
 * @return Const reference to the stored object
 * @details Enables natural usage of complex parameter types
 */
operator const T &() const {
    return _value;
}
```

#### Usage Examples

```cpp
// Define parameter type for 3D vectors
typedef AP_ParamV<Vector3f, AP_PARAM_VECTOR3F> AP_Vector3f;

class NavigationController {
    // 3D position parameter
    AP_Vector3f home_position;
    
    // Custom struct parameter
    AP_ParamV<PID_Config, AP_PARAM_PID> pid_gains;
    
public:
    void set_home_location(const Vector3f& location) {
        // Direct assignment to complex type
        home_position = location;
        
        // Automatic conversion in function calls
        calculate_distance_to_home(home_position);
        
        // Component access through conversion
        float altitude = home_position.get().z;
    }
    
    void update_pid_gains(float p, float i, float d) {
        PID_Config config = pid_gains;  // Implicit conversion
        config.proportional = p;
        config.integral = i;
        config.derivative = d;
        pid_gains.set_and_save(config);  // Persist changes
    }
};
```

---

## Enumeration Parameter Types

### AP_Enum<E> Template Class

Template class for 8-bit enumeration parameters, providing type-safe enum value storage with automatic integer conversion.

#### Class Declaration

```cpp
/**
 * @brief Template class for 8-bit enumeration parameters
 * @tparam eclass The enumeration type to encapsulate
 * @details Inherits from AP_Int8 for storage and adds type-safe enum operations
 */
template<typename eclass>
class AP_Enum : public AP_Int8
{
public:
    /**
     * @brief Implicit conversion to enumeration type
     * @return Enumeration value cast from stored integer
     * @details Provides natural enum usage while maintaining integer storage
     */
    operator const eclass () const {
        return (eclass)_value;
    }
    
    /**
     * @brief Set enumeration value
     * @param v Enumeration value to store
     * @details Converts enum to integer for storage compatibility
     */
    void set(eclass v) {
        AP_Int8::set(int8_t(v));
    }
    
    /**
     * @brief Set enumeration value and save to storage
     * @param v Enumeration value to store and persist
     * @details Combines enum conversion with persistent storage
     */
    void set_and_save(eclass v) {
        AP_Int8::set_and_save(int8_t(v));
    }
};
```

### AP_Enum16<E> Template Class

Template class for 16-bit enumeration parameters, supporting larger enumeration value ranges.

#### Class Declaration

```cpp
/**
 * @brief Template class for 16-bit enumeration parameters
 * @tparam eclass The enumeration type to encapsulate
 * @details Inherits from AP_Int16 for extended range enumeration storage
 */
template<typename eclass>
class AP_Enum16 : public AP_Int16
{
public:
    /**
     * @brief Implicit conversion to enumeration type
     * @return Enumeration value cast from stored 16-bit integer
     */
    operator const eclass () const {
        return (eclass)_value;
    }
    
    /**
     * @brief Set enumeration value
     * @param v Enumeration value to store
     * @details Converts enum to 16-bit integer for storage
     */
    void set(eclass v) {
        AP_Int16::set(int16_t(v));
    }
    
    /**
     * @brief Set enumeration value and save to storage
     * @param v Enumeration value to store and persist
     */
    void set_and_save(eclass v) {
        AP_Int16::set_and_save(int16_t(v));
    }
};
```

#### Enumeration Usage Examples

```cpp
// Define flight mode enumeration
enum class FlightMode : uint8_t {
    STABILIZE = 0,
    ACRO = 1,
    ALT_HOLD = 2,
    AUTO = 3,
    GUIDED = 4,
    LOITER = 5,
    RTL = 6,
    CIRCLE = 7,
    LAND = 8
};

// Define sensor type enumeration with larger range
enum class SensorType : uint16_t {
    NONE = 0,
    ANALOG = 100,
    I2C_DEVICE_1 = 200,
    I2C_DEVICE_2 = 201,
    SPI_DEVICE_1 = 300,
    CAN_DEVICE_1 = 400,
    // ... many more values
};

class FlightController {
    // 8-bit enumeration parameter
    AP_Enum<FlightMode> current_mode;
    
    // 16-bit enumeration parameter
    AP_Enum16<SensorType> primary_sensor;
    
public:
    void set_flight_mode(FlightMode mode) {
        // Type-safe enum assignment
        current_mode = mode;
        
        // Automatic conversion in comparisons
        if (current_mode == FlightMode::AUTO) {
            engage_autonomous_navigation();
        }
        
        // Enum parameter in switch statements
        switch (current_mode) {
            case FlightMode::STABILIZE:
                configure_stabilize_mode();
                break;
            case FlightMode::ACRO:
                configure_acro_mode();
                break;
            // ... other cases
        }
    }
    
    void configure_sensor(SensorType sensor) {
        // 16-bit enum with extended range
        primary_sensor.set_and_save(sensor);
        
        // Type checking at compile time
        if (primary_sensor == SensorType::CAN_DEVICE_1) {
            initialize_can_sensor();
        }
    }
};
```

---

## Type-Specific Operations

### Floating-Point Parameter Operations

Floating-point parameters include specialized operations for precision handling and mathematical operations.

#### Tolerance-Based Operations

```cpp
class AP_Float_Extensions {
public:
    /**
     * @brief Check if floating-point parameter is effectively zero
     * @param tolerance Comparison tolerance (default: FLT_EPSILON)
     * @return True if absolute value is within tolerance of zero
     */
    bool is_zero(float tolerance = FLT_EPSILON) const {
        return fabsf(_value) <= tolerance;
    }
    
    /**
     * @brief Compare floating-point parameters with tolerance
     * @param other Parameter to compare against
     * @param tolerance Comparison tolerance (default: FLT_EPSILON)
     * @return True if values are within tolerance
     */
    bool is_equal(const AP_Float& other, float tolerance = FLT_EPSILON) const {
        return fabsf(_value - other._value) <= tolerance;
    }
    
    /**
     * @brief Clamp floating-point parameter to range
     * @param min_val Minimum allowed value
     * @param max_val Maximum allowed value
     * @details Modifies parameter value to stay within bounds
     */
    void constrain(float min_val, float max_val) {
        _value = constrain_float(_value, min_val, max_val);
    }
};
```

#### Mathematical Operations (Clang-Specific)

```cpp
#if defined(__clang__)
// Clang-specific operator overloads for AP_Float
class AP_ParamT<float, AP_PARAM_FLOAT> {
public:
    /**
     * @brief Unary minus operator
     * @return Negated float value
     */
    float operator -() const { 
        return -this->_value; 
    }
    
    /**
     * @brief Addition operator between float parameters
     * @param other Right-hand operand
     * @return Sum of parameter values
     */
    float operator +(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value + other._value; 
    }
    
    /**
     * @brief Subtraction operator between float parameters
     * @param other Right-hand operand  
     * @return Difference of parameter values
     */
    float operator -(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value - other._value; 
    }
    
    /**
     * @brief Multiplication operator between float parameters
     * @param other Right-hand operand
     * @return Product of parameter values
     */
    float operator *(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value * other._value; 
    }
    
    /**
     * @brief Division operator between float parameters
     * @param other Right-hand operand
     * @return Quotient of parameter values
     */
    float operator /(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value / other._value; 
    }
    
    // Comparison operators
    bool operator >(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value > other._value; 
    }
    
    bool operator <(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value < other._value; 
    }
    
    bool operator <=(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value <= other._value; 
    }
    
    bool operator >=(const AP_ParamT<float, AP_PARAM_FLOAT>& other) const { 
        return this->_value >= other._value; 
    }
    
    // Note: == and != operators are unsafe for floating-point comparison
};
#endif
```

### Integer Parameter Operations

Integer parameters support standard arithmetic and bitwise operations through implicit conversion.

```cpp
class IntegerParameterOperations {
public:
    void demonstrate_integer_operations() {
        AP_Int32 counter;
        AP_Int16 limit;
        AP_Int8 flags;
        
        // Arithmetic operations
        counter = counter + 1;        // Addition
        counter = counter * 2;        // Multiplication
        int result = counter / limit; // Division with conversion
        
        // Bitwise operations
        flags = flags | 0x01;         // Bitwise OR
        flags = flags & 0xFE;         // Bitwise AND
        flags = flags ^ 0xFF;         // Bitwise XOR
        
        // Comparison operations
        if (counter > limit) {
            // Automatic conversion for comparison
        }
        
        // Range checking
        if (counter >= 0 && counter <= 1000) {
            // Valid range
        }
    }
};
```

---

## Operator Overloading and Conversions

### Implicit Conversion Behavior

Parameter types provide implicit conversion operators that enable natural usage patterns while maintaining type safety.

#### Conversion Safety Measures

```cpp
/**
 * @brief Float parameter conversion safety
 * @details Template-based conversion prevents silent truncation to int
 */
template<>
class AP_ParamT<float, AP_PARAM_FLOAT> {
    // Template conversion prevents implicit int conversion
    template<bool X = true>
    operator const float &() const {
        return this->_value;
    }
    
    // Explicit conversions when needed
    explicit operator int() const { return (int)this->_value; }
    explicit operator double() const { return (double)this->_value; }
};

// Compile-time assertion prevents dangerous conversions
static_assert(not std::is_convertible<AP_Float, int>::value, 
              "illegal conversion possible");
```

#### Safe Usage Patterns

```cpp
class ConversionSafetyExamples {
public:
    void demonstrate_safe_conversions() {
        AP_Float throttle_pct;
        AP_Int16 pwm_value;
        
        // Safe: float parameter to float variable
        float throttle = throttle_pct;  // Implicit conversion OK
        
        // Safe: explicit conversion when needed
        int throttle_int = (int)throttle_pct;  // Explicit cast required
        
        // Safe: comparison with literals
        if (throttle_pct > 0.5f) {
            // Natural comparison
        }
        
        // Safe: arithmetic with automatic promotion
        float result = throttle_pct * 100.0f;
        
        // Dangerous: avoid mixed-type expressions
        // float bad = true ? throttle_pct : 0;  // May truncate!
        
        // Safe: use explicit conversion
        float good = true ? (float)throttle_pct : 0.0f;
    }
};
```

### Assignment and Arithmetic Operations

Parameter types support natural assignment and arithmetic operations through operator overloading.

```cpp
class ParameterArithmetic {
public:
    void demonstrate_arithmetic() {
        AP_Float pid_p, pid_i, pid_d;
        AP_Int16 servo_min, servo_max, servo_trim;
        
        // Direct assignment
        pid_p = 0.5f;
        pid_i = 0.1f;
        pid_d = 0.05f;
        
        // Arithmetic operations
        float total_gain = pid_p + pid_i + pid_d;
        
        // Integer arithmetic
        servo_trim = (servo_min + servo_max) / 2;
        
        // Mixed arithmetic with conversion
        float servo_range = servo_max - servo_min;
        
        // Conditional operations
        if (pid_p > pid_i * 5.0f) {
            // Automatic type promotion
        }
        
        // Update operations
        pid_p = pid_p * 1.1f;  // Increase by 10%
        servo_min = servo_min - 10;  // Decrease by 10
    }
};
```

---

## Floating-Point Handling

### Precision and Tolerance Management

ArduPilot parameter system includes specialized handling for floating-point precision issues and tolerance-based operations.

#### Floating-Point Comparison

```cpp
/**
 * @brief Safe floating-point comparison utilities
 * @details Handles floating-point precision issues in parameter operations
 */
class FloatingPointUtils {
public:
    /**
     * @brief Compare float parameters with tolerance
     * @param a First parameter value
     * @param b Second parameter value  
     * @param tolerance Comparison tolerance (default: FLT_EPSILON)
     * @return True if values are effectively equal
     */
    static bool is_equal(const AP_Float& a, const AP_Float& b, 
                        float tolerance = FLT_EPSILON) {
        return fabsf(a.get() - b.get()) <= tolerance;
    }
    
    /**
     * @brief Check if float parameter is effectively zero
     * @param param Parameter to check
     * @param tolerance Zero tolerance (default: FLT_EPSILON)
     * @return True if parameter is within tolerance of zero
     */
    static bool is_zero(const AP_Float& param, float tolerance = FLT_EPSILON) {
        return fabsf(param.get()) <= tolerance;
    }
    
    /**
     * @brief Safe float parameter division
     * @param numerator Dividend parameter
     * @param denominator Divisor parameter
     * @param default_value Value to return if division by zero
     * @return Division result or default value
     */
    static float safe_divide(const AP_Float& numerator, 
                           const AP_Float& denominator,
                           float default_value = 0.0f) {
        if (fabsf(denominator.get()) > FLT_EPSILON) {
            return numerator.get() / denominator.get();
        }
        return default_value;
    }
};
```

#### Storage Optimization for Floats

```cpp
/**
 * @brief Float parameter storage optimization
 * @details Special handling for floating-point parameter persistence
 */
template<>
void AP_ParamTBase<float, AP_PARAM_FLOAT>::set_and_save(const float &v) {
    // Use floating-point epsilon for change detection
    bool force = fabsf((_value - v)) < FLT_EPSILON;
    set(v);
    save(force);
}

template<>
void AP_ParamTBase<float, AP_PARAM_FLOAT>::set_and_save_ifchanged(const float &v) {
    // Floating-point comparison with epsilon tolerance
    if (fabsf(_value - v) <= FLT_EPSILON) {
        return;  // No significant change
    }
    set(v);
    save(true);
}
```

#### NaN and Infinity Handling

```cpp
/**
 * @brief Floating-point validation utilities
 * @details Handle special floating-point values in parameters
 */
class FloatValidation {
public:
    /**
     * @brief Validate floating-point parameter value
     * @param param Parameter to validate
     * @return True if value is finite and valid
     */
    static bool is_valid(const AP_Float& param) {
        float value = param.get();
        return isfinite(value) && !isnan(value);
    }
    
    /**
     * @brief Sanitize floating-point parameter
     * @param param Parameter to sanitize
     * @param default_value Value to use if parameter is invalid
     * @details Replaces NaN or infinite values with default
     */
    static void sanitize(AP_Float& param, float default_value = 0.0f) {
        if (!is_valid(param)) {
            param.set(default_value);
        }
    }
    
    /**
     * @brief Clamp floating-point parameter to valid range
     * @param param Parameter to clamp
     * @param min_val Minimum valid value
     * @param max_val Maximum valid value
     */
    static void clamp_range(AP_Float& param, float min_val, float max_val) {
        float value = param.get();
        if (!isfinite(value) || isnan(value)) {
            param.set((min_val + max_val) / 2.0f);  // Use midpoint as default
        } else {
            param.set(constrain_float(value, min_val, max_val));
        }
    }
};
```

---

## Usage Examples

### Basic Parameter Declaration and Usage

```cpp
/**
 * @brief Complete example of parameter type usage in a class
 */
class FlightController {
    // Parameter table declaration
    static const struct AP_Param::GroupInfo var_info[];
    
    // Floating-point parameters
    AP_Float throttle_min;
    AP_Float throttle_max;
    AP_Float climb_rate_max;
    
    // Integer parameters
    AP_Int8 motor_count;
    AP_Int16 pwm_frequency;
    AP_Int32 flight_time_total;
    
    // Enumeration parameters
    AP_Enum<FlightMode> current_mode;
    AP_Enum16<SensorType> gps_type;
    
    // Vector parameter (if available)
    AP_Vector3f home_position;
    
public:
    /**
     * @brief Initialize parameters with defaults
     */
    void init_parameters() {
        // Set default values
        throttle_min.set_default(0.0f);
        throttle_max.set_default(1.0f);
        climb_rate_max.set_default(5.0f);
        
        motor_count.set_default(4);
        pwm_frequency.set_default(400);
        flight_time_total.set_default(0);
        
        current_mode.set_default(FlightMode::STABILIZE);
        gcs_type.set_default(SensorType::NONE);
    }
    
    /**
     * @brief Update throttle settings with validation
     */
    void update_throttle_settings() {
        // Natural parameter usage with implicit conversion
        float min_thr = throttle_min;
        float max_thr = throttle_max;
        
        // Validation with parameter comparison
        if (throttle_min >= throttle_max) {
            // Fix invalid configuration
            throttle_min.set_and_save(0.0f);
            throttle_max.set_and_save(1.0f);
        }
        
        // Parameter arithmetic
        float throttle_range = throttle_max - throttle_min;
        float mid_throttle = (throttle_min + throttle_max) / 2.0f;
    }
    
    /**
     * @brief Handle mode changes with enum parameters
     */
    void change_flight_mode(FlightMode new_mode) {
        // Type-safe enum assignment
        FlightMode old_mode = current_mode;
        current_mode.set_and_save(new_mode);
        
        // Enum comparison and switching
        switch (current_mode) {
            case FlightMode::STABILIZE:
                configure_stabilize_mode();
                break;
            case FlightMode::AUTO:
                if (old_mode != FlightMode::AUTO) {
                    initialize_auto_mode();
                }
                break;
            default:
                configure_manual_mode();
                break;
        }
    }
    
    /**
     * @brief Advanced parameter operations
     */
    void advanced_operations() {
        // Conditional parameter updates
        if (flight_time_total > 100000) {  // Over 100k seconds
            // Reduce climb rate for older vehicle
            if (climb_rate_max > 3.0f) {
                climb_rate_max.set_and_save(3.0f);
            }
        }
        
        // Parameter-based feature enabling
        if (motor_count >= 6) {
            // Enable hexacopter-specific features
            enable_hex_features();
        }
        
        // Float parameter tolerance checking
        if (fabsf(throttle_min.get() - 0.0f) < 0.001f) {
            // Very close to zero
            handle_zero_throttle();
        }
    }
};

// Parameter table definition
const AP_Param::GroupInfo FlightController::var_info[] = {
    // @Param: THR_MIN
    // @DisplayName: Minimum Throttle
    // @Description: Minimum throttle percentage for flight
    // @Range: 0.0 0.2
    // @Units: %
    // @User: Standard
    AP_GROUPINFO("THR_MIN", 1, FlightController, throttle_min, 0.0f),
    
    // @Param: THR_MAX  
    // @DisplayName: Maximum Throttle
    // @Description: Maximum throttle percentage for flight
    // @Range: 0.8 1.0
    // @Units: %
    // @User: Standard
    AP_GROUPINFO("THR_MAX", 2, FlightController, throttle_max, 1.0f),
    
    // @Param: CLIMB_MAX
    // @DisplayName: Maximum Climb Rate
    // @Description: Maximum vertical climb rate in meters per second
    // @Range: 1.0 10.0
    // @Units: m/s
    // @User: Standard
    AP_GROUPINFO("CLIMB_MAX", 3, FlightController, climb_rate_max, 5.0f),
    
    // @Param: MOTOR_CNT
    // @DisplayName: Motor Count
    // @Description: Number of motors on the vehicle
    // @Values: 3:Tricopter,4:Quadcopter,6:Hexacopter,8:Octocopter
    // @User: Standard
    AP_GROUPINFO("MOTOR_CNT", 4, FlightController, motor_count, 4),
    
    // @Param: PWM_FREQ
    // @DisplayName: PWM Frequency
    // @Description: PWM output frequency for motor control
    // @Range: 50 2000
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("PWM_FREQ", 5, FlightController, pwm_frequency, 400),
    
    // @Param: FLIGHT_TIME
    // @DisplayName: Total Flight Time
    // @Description: Cumulative flight time in seconds
    // @Units: s
    // @User: Standard
    // @ReadOnly: true
    AP_GROUPINFO("FLIGHT_TIME", 6, FlightController, flight_time_total, 0),
    
    // @Param: MODE
    // @DisplayName: Flight Mode
    // @Description: Current flight mode
    // @Values: 0:Stabilize,1:Acro,2:AltHold,3:Auto,4:Guided,5:Loiter,6:RTL,7:Circle,8:Land
    // @User: Standard
    AP_GROUPINFO("MODE", 7, FlightController, current_mode, FlightMode::STABILIZE),
    
    // @Param: GPS_TYPE
    // @DisplayName: GPS Type
    // @Description: Type of GPS receiver
    // @Values: 0:None,100:Analog,200:I2C,300:SPI,400:CAN
    // @User: Standard
    AP_GROUPINFO("GPS_TYPE", 8, FlightController, gps_type, SensorType::NONE),
    
    AP_GROUPEND
};
```

### Parameter Validation and Error Handling

```cpp
/**
 * @brief Parameter validation and error handling example
 */
class ParameterValidator {
public:
    /**
     * @brief Validate all flight controller parameters
     * @param controller FlightController instance to validate
     * @return True if all parameters are valid
     */
    static bool validate_parameters(FlightController& controller) {
        bool all_valid = true;
        
        // Validate float parameters
        if (!validate_throttle_range(controller)) {
            all_valid = false;
        }
        
        if (!validate_climb_rate(controller)) {
            all_valid = false;
        }
        
        // Validate integer parameters
        if (!validate_motor_count(controller)) {
            all_valid = false;
        }
        
        // Validate enum parameters
        if (!validate_flight_mode(controller)) {
            all_valid = false;
        }
        
        return all_valid;
    }
    
private:
    static bool validate_throttle_range(FlightController& controller) {
        float min_thr = controller.throttle_min;
        float max_thr = controller.throttle_max;
        
        // Check range validity
        if (min_thr < 0.0f || min_thr > 0.5f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                          "Invalid THR_MIN: %f, resetting to 0.0", min_thr);
            controller.throttle_min.set_and_save(0.0f);
            return false;
        }
        
        if (max_thr < 0.5f || max_thr > 1.0f) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                          "Invalid THR_MAX: %f, resetting to 1.0", max_thr);
            controller.throttle_max.set_and_save(1.0f);
            return false;
        }
        
        // Check logical consistency
        if (min_thr >= max_thr) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                          "THR_MIN >= THR_MAX, fixing configuration");
            controller.throttle_min.set_and_save(0.0f);
            controller.throttle_max.set_and_save(1.0f);
            return false;
        }
        
        return true;
    }
    
    static bool validate_motor_count(FlightController& controller) {
        int motor_count = controller.motor_count;
        
        // Check valid motor counts
        if (motor_count != 3 && motor_count != 4 && 
            motor_count != 6 && motor_count != 8) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                          "Invalid MOTOR_CNT: %d, setting to 4", motor_count);
            controller.motor_count.set_and_save(4);
            return false;
        }
        
        return true;
    }
    
    static bool validate_flight_mode(FlightController& controller) {
        FlightMode mode = controller.current_mode;
        
        // Check if mode is within valid range
        if (static_cast<int>(mode) < 0 || 
            static_cast<int>(mode) > static_cast<int>(FlightMode::LAND)) {
            gcs().send_text(MAV_SEVERITY_ERROR, 
                          "Invalid flight mode: %d, setting to STABILIZE", 
                          static_cast<int>(mode));
            controller.current_mode.set_and_save(FlightMode::STABILIZE);
            return false;
        }
        
        return true;
    }
};
```

---

## Best Practices

### Type Selection Guidelines

#### 1. Choose Appropriate Parameter Types

```cpp
// Good: Use appropriate types for data ranges
class GoodParameterTypes {
    AP_Float   precision_value;    // For values requiring decimal precision
    AP_Int8    small_count;        // For values 0-255 (motor count, channel number)
    AP_Int16   medium_range;       // For values -32768 to 32767 (PWM values)
    AP_Int32   large_values;       // For large counts, timestamps, distances in mm
    
    AP_Enum<FlightMode> mode;      // For enumerations with < 256 values
    AP_Enum16<SensorType> sensor;  // For enumerations with > 256 values
    
    AP_Vector3f position;          // For 3D vectors, complex objects
};

// Avoid: Inappropriate type choices
class BadParameterTypes {
    AP_Float   motor_count;        // Should be AP_Int8
    AP_Int8    large_distance;     // Should be AP_Float or AP_Int32
    AP_Int32   simple_flag;        // Should be AP_Int8
};
```

#### 2. Enum Parameter Design

```cpp
// Good: Well-designed enumeration
enum class FailsafeAction : uint8_t {
    NONE = 0,           // Always provide explicit values
    RTL = 1,            // Return to launch
    LAND = 2,           // Emergency land
    CONTINUE = 3,       // Continue mission
    TERMINATE = 4       // Motor stop
};

// Use descriptive enum values
AP_Enum<FailsafeAction> battery_failsafe;

// Avoid: Poor enumeration design
enum BadEnum {
    A, B, C, D          // Cryptic names, implicit values
};
```

### Parameter Initialization Patterns

#### 1. Proper Default Value Setting

```cpp
class ParameterInitialization {
public:
    void init_parameters() {
        // Good: Set defaults before configuration
        throttle_min.set_default(0.0f);
        throttle_max.set_default(1.0f);
        
        // Good: Set defaults with validation
        if (motor_count.get() == 0) {  // Check if never configured
            motor_count.set_default(4);
        }
        
        // Good: Conditional defaults based on hardware
        if (has_barometer()) {
            alt_source.set_default(AltitudeSource::BAROMETER);
        } else {
            alt_source.set_default(AltitudeSource::GPS);
        }
    }
    
    // Avoid: Setting values without defaults
    void bad_init() {
        throttle_min = 0.0f;  // Overwrites any saved value
    }
};
```

#### 2. Parameter Validation Strategies

```cpp
class ParameterValidation {
public:
    /**
     * @brief Validate parameters after loading
     * @return True if all parameters are valid
     */
    bool validate_all_parameters() {
        bool valid = true;
        
        // Range validation with correction
        valid &= validate_and_constrain(throttle_min, 0.0f, 0.5f, "THR_MIN");
        valid &= validate_and_constrain(throttle_max, 0.5f, 1.0f, "THR_MAX");
        
        // Cross-parameter validation
        if (throttle_min >= throttle_max) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "THR_MIN >= THR_MAX, auto-correcting");
            throttle_min.set_and_save(0.0f);
            throttle_max.set_and_save(1.0f);
            valid = false;
        }
        
        // Enum validation
        if (!validate_enum_range(current_mode, FlightMode::STABILIZE, FlightMode::LAND)) {
            current_mode.set_and_save(FlightMode::STABILIZE);
            valid = false;
        }
        
        return valid;
    }
    
private:
    template<typename T>
    bool validate_and_constrain(AP_ParamT<T, AP_PARAM_FLOAT>& param, 
                               T min_val, T max_val, const char* name) {
        T value = param.get();
        if (value < min_val || value > max_val) {
            T constrained = constrain_value(value, min_val, max_val);
            param.set_and_save(constrained);
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "%s out of range (%f), set to %f", 
                          name, value, constrained);
            return false;
        }
        return true;
    }
    
    template<typename E>
    bool validate_enum_range(AP_Enum<E>& param, E min_val, E max_val) {
        E value = param;
        return value >= min_val && value <= max_val;
    }
};
```

### Performance Optimization

#### 1. Efficient Parameter Access

```cpp
class EfficientParameterUsage {
public:
    void control_loop() {
        // Good: Cache frequently accessed parameters
        static uint32_t last_param_update = 0;
        static float cached_gain = 0.0f;
        
        uint32_t now = AP_HAL::millis();
        if (now - last_param_update > 100) {  // Update cache every 100ms
            cached_gain = pid_gain.get();
            last_param_update = now;
        }
        
        // Use cached value in high-frequency loop
        float output = input * cached_gain;
        
        // Avoid: Accessing parameter every loop iteration
        // float output = input * pid_gain.get();  // Inefficient
    }
    
    void parameter_update_handling() {
        // Good: Batch parameter updates
        update_critical_parameters();
        update_secondary_parameters();
        
        // Good: Use appropriate save methods
        critical_param.save();          // Async save for performance
        user_param.set_and_notify(val); // Notify GCS of user changes
        shutdown_param.save_sync(true, false); // Sync save for critical data
    }
    
private:
    void update_critical_parameters() {
        // Update parameters that affect flight safety
        if (battery_voltage < battery_failsafe_voltage) {
            // Handle critical parameter state
        }
    }
};
```

#### 2. Memory-Efficient Parameter Organization

```cpp
class MemoryEfficientParameters {
    // Good: Group related parameters together
    struct MotorParams {
        AP_Float spin_min;
        AP_Float spin_max;
        AP_Int16 pwm_min;
        AP_Int16 pwm_max;
    } motor_params;
    
    // Good: Use appropriate types to minimize memory
    AP_Int8 motor_count;      // 1 byte instead of 4
    AP_Enum<FlightMode> mode; // 1 byte instead of 4
    
    // Avoid: Wasting memory with oversized types
    // AP_Int32 motor_count;  // Wastes 3 bytes
    // AP_Float mode;         // Wrong type entirely
    
public:
    /**
     * @brief Calculate memory usage of parameter structure
     * @return Total bytes used by parameters
     */
    size_t calculate_parameter_memory() const {
        return sizeof(motor_params) + sizeof(motor_count) + sizeof(mode);
    }
};
```

### Thread Safety and Concurrency

#### 1. Safe Parameter Access in Multi-threaded Context

```cpp
class ThreadSafeParameterAccess {
private:
    mutable hal.util->new_semaphore();  // Semaphore for thread safety
    
public:
    /**
     * @brief Thread-safe parameter update
     * @param new_value Value to set
     */
    void safe_parameter_update(float new_value) {
        // Use semaphore for thread safety
        WITH_SEMAPHORE(param_semaphore) {
            if (fabsf(critical_param.get() - new_value) > 0.001f) {
                critical_param.set_and_save(new_value);
            }
        }
    }
    
    /**
     * @brief Thread-safe parameter read
     * @return Current parameter value
     */
    float safe_parameter_read() const {
        WITH_SEMAPHORE(param_semaphore) {
            return critical_param.get();
        }
    }
    
    /**
     * @brief Atomic parameter operations
     */
    void atomic_parameter_operations() {
        // Parameters support atomic reads without additional synchronization
        float value = thread_safe_param;  // Atomic read
        
        // For writes, use proper synchronization
        WITH_SEMAPHORE(param_semaphore) {
            thread_safe_param.set(value + 1.0f);
        }
    }
};
```

### Error Handling and Debugging

#### 1. Comprehensive Error Handling

```cpp
class ParameterErrorHandling {
public:
    /**
     * @brief Robust parameter loading with error recovery
     */
    bool load_parameters_with_recovery() {
        bool success = true;
        
        try {
            // Attempt normal parameter loading
            if (!AP_Param::setup()) {
                gcs().send_text(MAV_SEVERITY_ERROR, 
                              "Parameter setup failed, attempting recovery");
                success = attempt_parameter_recovery();
            }
            
            // Validate loaded parameters
            if (!validate_critical_parameters()) {
                success = false;
                reset_to_safe_defaults();
            }
            
        } catch (const std::exception& e) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                          "Parameter loading exception: %s", e.what());
            success = false;
            emergency_parameter_reset();
        }
        
        return success;
    }
    
private:
    bool attempt_parameter_recovery() {
        // Try to recover from corrupted parameter storage
        gcs().send_text(MAV_SEVERITY_WARNING, "Attempting parameter recovery");
        
        // Reset storage and reload defaults
        AP_Param::erase_all();
        return load_default_parameters();
    }
    
    void reset_to_safe_defaults() {
        // Set known-safe parameter values
        const struct SafeDefaults {
            const char* name;
            float value;
        } safe_defaults[] = {
            {"RC_MAP_THROTTLE", 3},
            {"RC_MAP_YAW", 4},
            {"RC_MAP_PITCH", 2},
            {"RC_MAP_ROLL", 1},
        };
        
        for (const auto& def : safe_defaults) {
            AP_Param::set_by_name(def.name, def.value);
        }
        
        gcs().send_text(MAV_SEVERITY_WARNING, 
                      "Parameters reset to safe defaults");
    }
};
```

These best practices ensure reliable, efficient, and maintainable parameter systems that scale from simple applications to complex, safety-critical autonomous vehicle control systems. Following these guidelines helps prevent common pitfalls and ensures optimal performance of the ArduPilot parameter system.

---

## Summary

The AP_Param template parameter type system provides a comprehensive, type-safe framework for parameter management in ArduPilot applications. Key capabilities include:

- **Type Safety**: Compile-time type checking prevents parameter type mismatches and conversion errors
- **Automatic Conversion**: Natural usage patterns through implicit conversion operators with safety constraints
- **Specialized Types**: Dedicated classes for scalars (AP_ParamT), vectors (AP_ParamV), and enumerations (AP_Enum/AP_Enum16)
- **Floating-Point Precision**: Specialized handling for floating-point comparison and storage optimization
- **Memory Efficiency**: Template-based design with zero-overhead abstractions
- **Persistent Storage**: Seamless integration with EEPROM/Flash storage systems for parameter persistence

The template parameter types enable developers to create robust, maintainable parameter systems that provide type safety without sacrificing performance or usability. Proper understanding and application of these parameter types is essential for creating reliable ArduPilot applications.

For additional information, see the [AP_Param API Index](index.md) and related parameter system documentation.