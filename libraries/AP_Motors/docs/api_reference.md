# AP_Motors Library API Reference

## Overview

The AP_Motors library provides a comprehensive motor control abstraction layer for ArduPilot, supporting diverse vehicle types including multirotors, helicopters, and VTOL aircraft. This library implements motor mixing algorithms, control loops, and mathematical models required for precise vehicle control across multiple frame configurations.

**Key Features:**
- Unified motor control interface across vehicle types
- Real-time motor mixing at rates up to 8kHz
- Support for 32+ motor configurations
- Advanced thrust linearization and compensation
- Hardware abstraction for multiple ESC protocols
- Safety-critical failsafe mechanisms

## Architecture Overview

```mermaid
classDiagram
    AP_Motors <|-- AP_MotorsMulticopter
    AP_MotorsMulticopter <|-- AP_MotorsMatrix
    
    class AP_Motors {
        +init()
        +output()
        +set_throttle()
        +armed()
        +get_motor_mask()
    }
    
    class AP_MotorsMulticopter {
        +update_throttle_hover()
        +get_throttle_hover()
        +output_to_motors()
        +thrust_compensation()
    }
    
    class AP_MotorsMatrix {
        +add_motor_raw()
        +setup_motors()
        +get_roll_factor()
        +get_pitch_factor()
    }
```

---

## Class: AP_Motors

**Source**: `libraries/AP_Motors/AP_Motors_Class.h`

Base class providing core motor control functionality and hardware abstraction for all vehicle types.

### Constructor

```cpp
/**
 * @brief Constructs AP_Motors instance with specified update rate
 * 
 * @param speed_hz Motor update frequency in Hz (default: 490Hz)
 * 
 * @note Update rates typically range from 50Hz to 8000Hz depending on
 *       ESC protocol and vehicle requirements
 */
AP_Motors(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Core Control Interface

#### Motor State Management

```cpp
/**
 * @brief Check if motors are currently armed
 * 
 * @return true if armed, false if disarmed
 * 
 * @note Armed state enables motor output; disarmed state forces motors to stop
 */
bool armed() const;

/**
 * @brief Set motor armed state
 * 
 * @param arm true to arm motors, false to disarm
 * 
 * @warning Arming requires all pre-flight checks to pass
 * @see arming_checks()
 */
void armed(bool arm);

/**
 * @brief Set motor interlock status
 * 
 * @param set true enables motor operation, false prevents motor spin
 * 
 * @note Interlock provides additional safety layer beyond arming
 * @warning Motor interlock must be enabled for motors to produce thrust
 */
void set_interlock(bool set);

/**
 * @brief Get current motor interlock status
 * 
 * @return true if motors can run, false if interlocked
 */
bool get_interlock() const;
```

#### Control Input Interface

```cpp
/**
 * @brief Set roll control input
 * 
 * @param roll_in Roll control demand in range [-1.0, +1.0]
 * 
 * @note Positive values command right roll
 * @warning Values outside [-1.0, +1.0] will be constrained
 */
void set_roll(float roll_in);

/**
 * @brief Set roll feedforward control input
 * 
 * @param roll_in Roll feedforward in range [-1.0, +1.0]
 * 
 * @details Feedforward control improves transient response by
 *          bypassing feedback delay in attitude control
 */
void set_roll_ff(float roll_in);

/**
 * @brief Set pitch control input
 * 
 * @param pitch_in Pitch control demand in range [-1.0, +1.0]
 * 
 * @note Positive values command nose up
 */
void set_pitch(float pitch_in);

/**
 * @brief Set pitch feedforward control input
 * 
 * @param pitch_in Pitch feedforward in range [-1.0, +1.0]
 */
void set_pitch_ff(float pitch_in);

/**
 * @brief Set yaw control input
 * 
 * @param yaw_in Yaw control demand in range [-1.0, +1.0]
 * 
 * @note Positive values command nose right (clockwise)
 */
void set_yaw(float yaw_in);

/**
 * @brief Set yaw feedforward control input
 * 
 * @param yaw_in Yaw feedforward in range [-1.0, +1.0]
 */
void set_yaw_ff(float yaw_in);

/**
 * @brief Set throttle control input
 * 
 * @param throttle_in Throttle demand in range [0.0, 1.0]
 * 
 * @note 0.0 = minimum thrust, 1.0 = maximum thrust
 * @warning Values below 0.0 are constrained to 0.0
 */
void set_throttle(float throttle_in);

/**
 * @brief Set throttle average maximum limit
 * 
 * @param throttle_avg_max Average throttle ceiling in range [0.0, 1.0]
 * 
 * @details Limits average throttle to prevent battery drain while
 *          allowing temporary peaks for attitude control
 */
void set_throttle_avg_max(float throttle_avg_max);
```

#### Control Output Access

```cpp
/**
 * @brief Get current roll control input
 * 
 * @return Roll demand in range [-1.0, +1.0]
 */
float get_roll() const;

/**
 * @brief Get current pitch control input
 * 
 * @return Pitch demand in range [-1.0, +1.0]
 */
float get_pitch() const;

/**
 * @brief Get current yaw control input
 * 
 * @return Yaw demand in range [-1.0, +1.0]
 */
float get_yaw() const;

/**
 * @brief Get processed throttle output
 * 
 * @return Throttle output after mixing in range [0.0, 1.0]
 */
float get_throttle_out() const;

/**
 * @brief Get estimated hover throttle requirement
 * 
 * @return Estimated hover throttle in range [0.0, 1.0]
 * 
 * @note Pure virtual function - implementation varies by vehicle type
 */
virtual float get_throttle_hover() const = 0;
```

### Motor Configuration

#### Frame Configuration

```cpp
/**
 * @brief Initialize motor configuration for specific frame
 * 
 * @param frame_class Motor frame category (QUAD, HEXA, OCTA, etc.)
 * @param frame_type Frame layout (X, PLUS, V, etc.)
 * 
 * @note Pure virtual function - implemented by derived classes
 * @see motor_frame_class, motor_frame_type enumerations
 */
virtual void init(motor_frame_class frame_class, motor_frame_type frame_type) = 0;

/**
 * @brief Update frame configuration after initialization
 * 
 * @param frame_class New frame category
 * @param frame_type New frame layout
 * 
 * @warning Changing frame configuration requires reinitialization
 */
virtual void set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type) = 0;

/**
 * @brief Get human-readable frame description
 * 
 * @param buffer Output buffer for frame string
 * @param buflen Buffer length in bytes
 * 
 * @note Format: "FRAME_CLASS/FRAME_TYPE" (e.g., "QUAD/X")
 */
void get_frame_and_type_string(char *buffer, uint8_t buflen) const;
```

#### Motor Update Rate Configuration

```cpp
/**
 * @brief Set motor output update frequency
 * 
 * @param speed_hz Update rate in Hz
 * 
 * @note Typical ranges:
 *       - PWM: 50-490Hz
 *       - OneShot: 1-4kHz  
 *       - DShot: 2-8kHz
 * 
 * @warning Higher rates increase CPU load but improve control precision
 */
virtual void set_update_rate(uint16_t speed_hz);
```

### Motor Testing and Diagnostics

```cpp
/**
 * @brief Test individual motor by sequence number
 * 
 * @param motor_seq Motor sequence number (1-based)
 * @param pwm PWM output value (typically 1000-2000µs)
 * 
 * @return true if test output successful, false otherwise
 * 
 * @warning Only use during ground testing - not safe during flight
 * @note Sequence numbers follow standardized motor test order
 */
bool output_test_seq(uint8_t motor_seq, int16_t pwm);

/**
 * @brief Get bitmask of active motor outputs
 * 
 * @return 32-bit mask where bit N represents motor output N
 * 
 * @note Used to prevent conflicts with servo outputs
 * @details Each bit corresponds to a physical output channel
 */
virtual uint32_t get_motor_mask() = 0;
```

### Safety and Validation

```cpp
/**
 * @brief Perform comprehensive arming safety checks
 * 
 * @param buflen Size of error message buffer
 * @param buffer Output buffer for error descriptions
 * 
 * @return true if all checks pass, false if errors detected
 * 
 * @note Checks include motor configuration, ESC responses, and parameter validation
 */
virtual bool arming_checks(size_t buflen, char *buffer) const;

/**
 * @brief Validate system readiness for motor testing
 * 
 * @param buflen Size of error message buffer  
 * @param buffer Output buffer for error descriptions
 * 
 * @return true if testing is safe, false otherwise
 */
virtual bool motor_test_checks(size_t buflen, char *buffer) const;

/**
 * @brief Check if initialization completed successfully
 * 
 * @return true if properly initialized, false otherwise
 */
bool initialised_ok() const;
```

### Advanced Control Features

#### Spool State Management

```cpp
/**
 * @brief Desired motor spool states for startup/shutdown sequencing
 */
enum class DesiredSpoolState : uint8_t {
    SHUT_DOWN = 0,              ///< All motors should stop completely
    GROUND_IDLE = 1,            ///< Motors at minimum safe RPM
    THROTTLE_UNLIMITED = 2,     ///< Motors ready for full throttle range
};

/**
 * @brief Set desired motor spool state
 * 
 * @param spool Target spool state for motor startup/shutdown
 * 
 * @note Spool state controls motor startup sequencing for safety
 */
void set_desired_spool_state(enum DesiredSpoolState spool);

/**
 * @brief Current motor spool states during operation
 */
enum class SpoolState : uint8_t {
    SHUT_DOWN = 0,              ///< All motors stopped
    GROUND_IDLE = 1,            ///< Motors at idle RPM
    SPOOLING_UP = 2,            ///< Transitioning to full throttle range
    THROTTLE_UNLIMITED = 3,     ///< Full throttle range available
    SPOOLING_DOWN = 4,          ///< Transitioning to ground idle
};

/**
 * @brief Get current motor spool state
 * 
 * @return Current spool state during operation
 */
enum SpoolState get_spool_state(void) const;
```

#### Motor Limit Tracking

```cpp
/**
 * @brief Structure containing motor output limit flags
 * 
 * @details Tracks when motor mixing reaches physical or configured limits,
 *          enabling attitude controller to adapt control strategy
 */
struct AP_Motors_limit {
    bool roll;              ///< Roll axis has reached output limit
    bool pitch;             ///< Pitch axis has reached output limit  
    bool yaw;               ///< Yaw axis has reached output limit
    bool throttle_lower;    ///< Throttle at minimum limit
    bool throttle_upper;    ///< Throttle at maximum limit
} limit;
```

### Motor Frame Configurations

#### Frame Class Enumeration

```cpp
/**
 * @brief Supported motor frame categories
 */
enum motor_frame_class {
    MOTOR_FRAME_UNDEFINED = 0,          ///< Unknown or uninitialized
    MOTOR_FRAME_QUAD = 1,               ///< Quadcopter (4 motors)
    MOTOR_FRAME_HEXA = 2,               ///< Hexacopter (6 motors)
    MOTOR_FRAME_OCTA = 3,               ///< Octacopter (8 motors)
    MOTOR_FRAME_OCTAQUAD = 4,           ///< Octa-quad (8 motors, 4 pairs)
    MOTOR_FRAME_Y6 = 5,                 ///< Y6 configuration (6 motors)
    MOTOR_FRAME_HELI = 6,               ///< Traditional helicopter
    MOTOR_FRAME_TRI = 7,                ///< Tricopter (3 motors + servo)
    MOTOR_FRAME_SINGLE = 8,             ///< Single rotor + tail
    MOTOR_FRAME_COAX = 9,               ///< Coaxial twin rotor
    MOTOR_FRAME_TAILSITTER = 10,        ///< Tailsitter VTOL
    MOTOR_FRAME_HELI_DUAL = 11,         ///< Dual helicopter
    MOTOR_FRAME_DODECAHEXA = 12,        ///< 12 motor hexagonal layout
    MOTOR_FRAME_HELI_QUAD = 13,         ///< Quad helicopter
    MOTOR_FRAME_DECA = 14,              ///< Decacopter (10 motors)
    MOTOR_FRAME_SCRIPTING_MATRIX = 15,  ///< Scripting-defined matrix
    MOTOR_FRAME_6DOF_SCRIPTING = 16,    ///< 6-DOF scripting control
    MOTOR_FRAME_DYNAMIC_SCRIPTING_MATRIX = 17, ///< Dynamic scripting matrix
};
```

#### Frame Type Enumeration

```cpp
/**
 * @brief Motor frame layout types within each frame class
 */
enum motor_frame_type {
    MOTOR_FRAME_TYPE_PLUS = 0,          ///< Plus configuration (+)
    MOTOR_FRAME_TYPE_X = 1,             ///< X configuration
    MOTOR_FRAME_TYPE_V = 2,             ///< V-tail configuration  
    MOTOR_FRAME_TYPE_H = 3,             ///< H configuration
    MOTOR_FRAME_TYPE_VTAIL = 4,         ///< V-tail layout
    MOTOR_FRAME_TYPE_ATAIL = 5,         ///< A-tail layout
    MOTOR_FRAME_TYPE_PLUSREV = 6,       ///< Plus with reversed rotation
    MOTOR_FRAME_TYPE_Y6B = 10,          ///< Y6 bottom motors
    MOTOR_FRAME_TYPE_Y6F = 11,          ///< Y6 front motors (FireFly)
    MOTOR_FRAME_TYPE_BF_X = 12,         ///< X frame, Betaflight ordering
    MOTOR_FRAME_TYPE_DJI_X = 13,        ///< X frame, DJI ordering
    MOTOR_FRAME_TYPE_CW_X = 14,         ///< X frame, clockwise ordering
    MOTOR_FRAME_TYPE_I = 15,            ///< I frame (sideways H, octo only)
    MOTOR_FRAME_TYPE_NYT_PLUS = 16,     ///< Plus, no yaw torque
    MOTOR_FRAME_TYPE_NYT_X = 17,        ///< X frame, no yaw torque
    MOTOR_FRAME_TYPE_BF_X_REV = 18,     ///< X frame, Betaflight reversed
    MOTOR_FRAME_TYPE_Y4 = 19,           ///< Y4 quadrotor frame
};
```

---

## Class: AP_MotorsMulticopter

**Source**: `libraries/AP_Motors/AP_MotorsMulticopter.h`

Extends AP_Motors with multicopter-specific functionality including hover throttle estimation, battery compensation, and advanced motor control features.

### Constructor

```cpp
/**
 * @brief Constructs multicopter motor controller
 * 
 * @param speed_hz Motor update frequency in Hz (default: 490Hz)
 */
AP_MotorsMulticopter(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Throttle Management

#### Hover Throttle Estimation

```cpp
/**
 * @brief Update estimated hover throttle based on flight data
 * 
 * @param dt Time delta since last update in seconds
 * 
 * @details Continuously learns hover throttle requirement based on
 *          actual flight performance, improving altitude hold accuracy
 * 
 * @note Uses time constant of 10 seconds for smooth convergence
 * @see get_throttle_hover()
 */
void update_throttle_hover(float dt);

/**
 * @brief Get current hover throttle estimate
 * 
 * @return Estimated hover throttle in range [0.125, 0.6875]
 * 
 * @note Range is constrained for safety:
 *       - Minimum: 0.125 (12.5%) prevents insufficient hover power
 *       - Maximum: 0.6875 (68.75%) prevents excessive hover estimates
 */
virtual float get_throttle_hover() const override;

/**
 * @brief Get maximum available thrust after compensation
 * 
 * @return Maximum thrust ratio in range [0.0, 1.0]
 * 
 * @details Accounts for battery voltage, current limiting, and
 *          altitude compensation effects on maximum thrust
 */
float get_throttle_thrust_max() const;
```

#### Throttle Range Management

```cpp
/**
 * @brief Update throttle output range based on current conditions
 * 
 * @details Automatically adjusts throttle range for:
 *          - Battery voltage compensation
 *          - Current limiting protection  
 *          - Altitude/temperature effects
 * 
 * @note Called automatically during output() cycle
 */
void update_throttle_range();

/**
 * @brief Direct throttle pass-through for ESC calibration
 * 
 * @param throttle_input Raw throttle input in range [0.0, 1.0]
 * 
 * @warning Only use for ESC calibration - bypasses all safety systems
 * @note 0.0 sends minimum PWM, 1.0 sends maximum PWM
 */
void set_throttle_passthrough_for_esc_calibration(float throttle_input);
```

### Motor Output Control

#### PWM Output Configuration

```cpp
/**
 * @brief Get minimum PWM output value
 * 
 * @return Minimum PWM in microseconds (typically 1000-1100µs)
 * 
 * @note If parameter is 0, uses RC input channel minimum
 */
int16_t get_pwm_output_min() const;

/**
 * @brief Get maximum PWM output value
 * 
 * @return Maximum PWM in microseconds (typically 1900-2000µs) 
 * 
 * @note If parameter is 0, uses RC input channel maximum
 */
int16_t get_pwm_output_max() const;

/**
 * @brief Validate PWM parameter configuration
 * 
 * @return true if MOT_PWM_MIN/MAX parameters are valid
 * 
 * @details Checks that:
 *          - PWM_MIN < PWM_MAX
 *          - Values are in reasonable range (800-2200µs)
 *          - No conflicts with RC input configuration
 */
bool check_mot_pwm_params() const;
```

#### Motor Output Access

```cpp
/**
 * @brief Get thrust output for specific motor
 * 
 * @param motor_num Motor index (0-based)
 * @param thr_out Output variable for thrust value [0.0, 1.0]
 * 
 * @return true if motor exists and value valid, false otherwise
 * 
 * @note Thrust values are after mixing and compensation
 */
bool get_thrust(uint8_t motor_num, float& thr_out) const override;

/**
 * @brief Get raw motor throttle before thrust linearization
 * 
 * @param motor_num Motor index (0-based)  
 * @param thr_out Output variable for raw throttle [0.0, 1.0]
 * 
 * @return true if motor exists and value valid, false otherwise
 * 
 * @note Raw throttle is before thrust curve compensation
 */
bool get_raw_motor_throttle(uint8_t motor_num, float& thr_out) const override;
```

### Battery Compensation

#### Voltage and Current Limiting

```cpp
/**
 * @brief Get current-limited maximum throttle
 * 
 * @return Maximum throttle ratio considering current limits
 * 
 * @details Implements battery current protection by reducing maximum
 *          available throttle when approaching current limit
 * 
 * @note Uses time constant for smooth current limiting response
 */
virtual float get_current_limit_max_throttle();
```

### Motor Testing and Validation

```cpp
/**
 * @brief Check motor system readiness for arming
 * 
 * @param buflen Size of error message buffer
 * @param buffer Output buffer for error descriptions  
 * 
 * @return true if arming checks pass, false if issues found
 * 
 * @details Validates:
 *          - Motor configuration integrity
 *          - ESC response verification
 *          - PWM output range validation
 *          - Battery voltage sufficiency
 */
bool arming_checks(size_t buflen, char *buffer) const override;

/**
 * @brief Check if spool-up process is complete
 * 
 * @return true when motors ready for full throttle range
 * 
 * @note Returns true only when spool state reaches THROTTLE_UNLIMITED
 */
bool spool_up_complete() const;
```

### Advanced Features

#### Thrust Compensation Callback

```cpp
/**
 * @brief Function pointer type for vehicle-specific thrust compensation
 * 
 * @param thrust_rpyt Array of motor thrust values to modify
 * @param num_motors Number of motors in array
 */
FUNCTOR_TYPEDEF(thrust_compensation_fn_t, void, float *, uint8_t);

/**
 * @brief Register thrust compensation callback function
 * 
 * @param callback Function to call for thrust compensation
 * 
 * @details Enables vehicle-specific thrust modifications for:
 *          - Tiltrotor transition compensation
 *          - Aerodynamic interference effects
 *          - Custom vehicle dynamics
 */
void set_thrust_compensation_callback(thrust_compensation_fn_t callback);
```

#### Motor Masking for Tiltrotors

```cpp
/**
 * @brief Output thrust to specific motor subset
 * 
 * @param thrust Thrust level in range [0.0, 1.0]
 * @param mask Bitmask of motors to control
 * @param rudder_dt Rudder input for yaw control
 * 
 * @note Used for tiltrotor forward flight where subset of motors
 *       provides propulsion while others provide lift
 */
virtual void output_motor_mask(float thrust, uint32_t mask, float rudder_dt);
```

### Configuration Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **MOT_PWM_MIN** | AP_Int16 | 0 | 800-2200 | Minimum PWM output to motors (µs) |
| **MOT_PWM_MAX** | AP_Int16 | 0 | 800-2200 | Maximum PWM output to motors (µs) |
| **MOT_SPIN_ARM** | AP_Float | 0.10 | 0.0-0.2 | Motor spin rate when armed but not flying |
| **MOT_YAW_HEADROOM** | AP_Int16 | 200 | 0-500 | PWM headroom reserved for yaw control |
| **MOT_THST_HOVER** | AP_Float | 0.35 | 0.125-0.6875 | Estimated hover throttle |
| **MOT_THST_EXPO** | AP_Float | 0.65 | 0.0-1.0 | Thrust curve expo (0=linear, 1=quadratic) |
| **MOT_BAT_VOLT_MAX** | AP_Float | 0.0 | 6.0-35.0 | Battery voltage for maximum thrust |
| **MOT_BAT_VOLT_MIN** | AP_Float | 0.0 | 6.0-35.0 | Minimum battery voltage |
| **MOT_BAT_CURR_MAX** | AP_Float | 0.0 | 0-200 | Maximum battery current (A) |
| **MOT_SPOOL_TIME** | AP_Float | 0.5 | 0.1-2.0 | Time for motor spool up/down (s) |
| **MOT_SLEW_UP_TIME** | AP_Float | 0.0 | 0.0-0.5 | Throttle slew rate limit up (s) |
| **MOT_SLEW_DN_TIME** | AP_Float | 0.0 | 0.0-0.5 | Throttle slew rate limit down (s) |

**Parameter Safety Notes:**
- **MOT_PWM_MIN/MAX**: Values of 0 use RC input channel limits
- **MOT_SPIN_ARM**: Too high values waste battery; too low may not start motors
- **MOT_THST_HOVER**: Automatically learned when MOT_HOVER_LEARN enabled
- **MOT_BAT_CURR_MAX**: Set to battery/ESC continuous current rating

---

## Class: AP_MotorsMatrix

**Source**: `libraries/AP_Motors/AP_MotorsMatrix.h`

Implements matrix-based motor mixing for multicopter configurations, providing flexible motor arrangement support and precise control allocation.

### Constructor

```cpp
/**
 * @brief Constructs matrix-based motor controller
 * 
 * @param speed_hz Motor update frequency in Hz (default: 490Hz)
 */
AP_MotorsMatrix(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Motor Configuration

#### Manual Motor Addition

```cpp
/**
 * @brief Add motor with explicit roll, pitch, yaw, and throttle factors
 * 
 * @param motor_num Motor index (0-31)
 * @param roll_fac Roll contribution factor [-1.0, +1.0]
 * @param pitch_fac Pitch contribution factor [-1.0, +1.0] 
 * @param yaw_fac Yaw contribution factor [-1.0, +1.0]
 * @param testing_order Motor test sequence number (1-based)
 * @param throttle_factor Throttle scaling factor [0.0, 1.0]
 * 
 * @details Motor mixing equation:
 *          motor_output = throttle * throttle_factor + 
 *                        roll * roll_fac + 
 *                        pitch * pitch_fac + 
 *                        yaw * yaw_fac
 * 
 * @note Positive roll_fac produces right roll for positive roll input
 * @note Positive pitch_fac produces nose-up for positive pitch input
 * @note Positive yaw_fac produces nose-right for positive yaw input
 */
void add_motor_raw(int8_t motor_num, float roll_fac, float pitch_fac, 
                   float yaw_fac, uint8_t testing_order, float throttle_factor = 1.0f);
```

#### Geometric Motor Addition

```cpp
/**
 * @brief Add motor using geometric angle and rotation direction
 * 
 * @param motor_num Motor index (0-31)
 * @param angle_degrees Motor angle from front in degrees
 * @param yaw_factor Motor rotation direction (+1 CCW, -1 CW)
 * @param testing_order Motor test sequence number (1-based)
 * 
 * @details Automatically calculates roll and pitch factors based on angle:
 *          - 0° = front of vehicle
 *          - 90° = right side  
 *          - 180° = rear
 *          - 270° = left side
 * 
 * @note Standard convention: CCW rotation produces positive yaw torque
 */
void add_motor(int8_t motor_num, float angle_degrees, float yaw_factor, uint8_t testing_order);

/**
 * @brief Add motor with separate roll and pitch angle factors
 * 
 * @param motor_num Motor index (0-31)
 * @param roll_factor_in_degrees Roll contribution angle in degrees
 * @param pitch_factor_in_degrees Pitch contribution angle in degrees  
 * @param yaw_factor Motor rotation direction (+1 CCW, -1 CW)
 * @param testing_order Motor test sequence number (1-based)
 * 
 * @note Used for asymmetrical frames where motor positions don't
 *       follow simple geometric patterns
 */
void add_motor(int8_t motor_num, float roll_factor_in_degrees, 
               float pitch_factor_in_degrees, float yaw_factor, uint8_t testing_order);
```

#### Motor Configuration Structures

```cpp
/**
 * @brief Motor definition structure for geometric configuration
 */
struct MotorDef {
    float angle_degrees;    ///< Motor angle from front (0-360°)
    float yaw_factor;       ///< Rotation direction (+1 CCW, -1 CW)  
    uint8_t testing_order;  ///< Test sequence number (1-based)
};

/**
 * @brief Add multiple motors from definition array
 * 
 * @param motors Array of motor definitions
 * @param num_motors Number of motors in array
 * 
 * @example
 * const MotorDef quad_x_motors[] = {
 *     {45.0f, 1, 1},   // Front right, CCW
 *     {135.0f, -1, 2}, // Rear right, CW  
 *     {225.0f, 1, 3},  // Rear left, CCW
 *     {315.0f, -1, 4}  // Front left, CW
 * };
 * add_motors(quad_x_motors, 4);
 */
void add_motors(const struct MotorDef *motors, uint8_t num_motors);

/**
 * @brief Motor definition structure for raw factor configuration
 */
struct MotorDefRaw {
    float roll_fac;         ///< Roll contribution factor [-1.0, +1.0]
    float pitch_fac;        ///< Pitch contribution factor [-1.0, +1.0]
    float yaw_fac;          ///< Yaw contribution factor [-1.0, +1.0]
    uint8_t testing_order;  ///< Test sequence number (1-based)
};

/**
 * @brief Add multiple motors from raw factor array
 * 
 * @param motors Array of raw motor definitions
 * @param num_motors Number of motors in array
 */
void add_motors_raw(const struct MotorDefRaw *motors, uint8_t num_motors);
```

### Motor Factor Access

```cpp
/**
 * @brief Get roll contribution factor for specific motor
 * 
 * @param i Motor index (0-based)
 * 
 * @return Roll factor in range [-1.0, +1.0]
 * 
 * @note Used by tiltrotor and tailsitter aircraft for transition control
 */
float get_roll_factor(uint8_t i) override;

/**
 * @brief Get pitch contribution factor for specific motor
 * 
 * @param i Motor index (0-based)
 * 
 * @return Pitch factor in range [-1.0, +1.0]
 */
float get_pitch_factor(uint8_t i) override;

/**
 * @brief Get all mixing factors for specific motor
 * 
 * @param i Motor index (0-based)
 * @param roll Output variable for roll factor
 * @param pitch Output variable for pitch factor  
 * @param yaw Output variable for yaw factor
 * @param throttle Output variable for throttle factor
 * @param testing_order Output variable for test sequence
 * 
 * @return true if motor exists, false otherwise
 */
bool get_factors(uint8_t i, float &roll, float &pitch, float &yaw, 
                 float &throttle, uint8_t &testing_order) const;
```

### Motor Output Access

```cpp
/**
 * @brief Get combined motor output after mixing
 * 
 * @param i Motor index (0-based)
 * 
 * @return Combined RPYT output in range [0.0, 1.0]
 * 
 * @details Returns final motor output after:
 *          - Roll/pitch/yaw/throttle mixing
 *          - Saturation limiting
 *          - Thrust linearization
 */
float get_thrust_rpyt_out(uint8_t i) const;
```

### Motor Failure Handling

```cpp
/**
 * @brief Get index of failed motor
 * 
 * @return Motor index of detected failure, or 0 if no failure
 * 
 * @note Only valid when get_thrust_boost() returns true
 * @see check_for_failed_motor()
 */
uint8_t get_lost_motor() const override;
```

### Frame-Specific Setup

```cpp
/**
 * @brief Configure motors for standard frame types
 * 
 * @param frame_class Frame category (QUAD, HEXA, OCTA, etc.)
 * @param frame_type Frame layout (X, PLUS, V, etc.)
 * 
 * @details Automatically configures motor positions and mixing factors
 *          for common frame configurations:
 *          - Quadcopter: X, +, H configurations
 *          - Hexacopter: Standard and Y6 layouts
 *          - Octacopter: X8, +8, and OctaQuad configurations
 * 
 * @note Custom frames can be configured using add_motor_raw()
 */
virtual void setup_motors(motor_frame_class frame_class, motor_frame_type frame_type);
```

### Advanced Features

#### Yaw Torque Control

```cpp
/**
 * @brief Disable yaw control via motor torque differential
 * 
 * @details Used when external yaw control mechanisms are available:
 *          - Vectored thrust systems
 *          - Aerodynamic control surfaces  
 *          - Differential tilt mechanisms
 * 
 * @note Sets all motor yaw factors to zero, eliminating torque-based yaw
 */
void disable_yaw_torque(void) override;
```

#### Motor Matrix Normalization

```cpp
/**
 * @brief Normalize roll, pitch, and yaw factors
 * 
 * @details Scales mixing factors so maximum magnitude is 0.5,
 *          ensuring sufficient control authority while preventing
 *          motor saturation during combined maneuvers
 * 
 * @note Called automatically during motor setup
 */
void normalise_rpy_factors();
```

---

## Motor Constants and Definitions

### Motor Index Constants

```cpp
// Motor index definitions for standardized motor numbering
#define AP_MOTORS_MOT_1     0U    ///< Motor 1 (Front Right on quad-X)
#define AP_MOTORS_MOT_2     1U    ///< Motor 2 (Rear Left on quad-X)  
#define AP_MOTORS_MOT_3     2U    ///< Motor 3 (Front Left on quad-X)
#define AP_MOTORS_MOT_4     3U    ///< Motor 4 (Rear Right on quad-X)
// ... continues through MOT_32
```

### Performance Constants

```cpp
#define AP_MOTORS_SPEED_DEFAULT     490   ///< Default motor update rate (Hz)
#define AP_MOTORS_YAW_HEADROOM_DEFAULT  200   ///< Default yaw headroom (PWM)
```

### Default Values

```cpp
#define AP_MOTORS_THST_EXPO_DEFAULT     0.65f   ///< Default thrust expo (0=linear, 1=quadratic)
#define AP_MOTORS_THST_HOVER_DEFAULT    0.35f   ///< Default hover throttle estimate  
#define AP_MOTORS_SPIN_MIN_DEFAULT      0.15f   ///< Default minimum motor spin
#define AP_MOTORS_SPIN_MAX_DEFAULT      0.95f   ///< Default maximum motor spin
#define AP_MOTORS_SPIN_ARM_DEFAULT      0.10f   ///< Default armed motor spin
#define AP_MOTORS_SPOOL_UP_TIME_DEFAULT 0.5f    ///< Default spool up time (s)
```

---

## Usage Examples

### Basic Motor Initialization

```cpp
#include "AP_Motors.h"

// Initialize quadcopter with X configuration at 490Hz
AP_MotorsMatrix motors(490);

void setup() {
    // Initialize for quad-X frame
    motors.init(AP_Motors::MOTOR_FRAME_QUAD, AP_Motors::MOTOR_FRAME_TYPE_X);
    
    // Verify initialization succeeded
    if (!motors.initialised_ok()) {
        // Handle initialization failure
        return;
    }
    
    // Configure for higher update rate if using DShot
    motors.set_update_rate(4000);  // 4kHz for DShot600
}
```

### Flight Control Integration

```cpp
void attitude_control_loop() {
    // Get control inputs from attitude controller
    float roll_out = attitude_controller.get_roll_out();      // [-1.0, +1.0]
    float pitch_out = attitude_controller.get_pitch_out();    // [-1.0, +1.0] 
    float yaw_out = attitude_controller.get_yaw_out();        // [-1.0, +1.0]
    float throttle = altitude_controller.get_throttle_out();  // [0.0, 1.0]
    
    // Feed control demands to motor mixing
    motors.set_roll(roll_out);
    motors.set_pitch(pitch_out);
    motors.set_yaw(yaw_out);
    motors.set_throttle(throttle);
    
    // Enable motors if armed and safe
    if (vehicle_armed && pre_flight_checks_passed) {
        motors.set_interlock(true);
    }
    
    // Output motor commands (called at 400Hz typically)
    motors.output();
    
    // Check for control saturation
    if (motors.limit.throttle_upper) {
        // Reduce aggressive attitude commands
        attitude_controller.set_throttle_saturated(true);
    }
}
```

### Custom Frame Configuration

```cpp
void setup_custom_hexacopter() {
    AP_MotorsMatrix motors;
    
    // Initialize for custom frame (matrix type)
    motors.init(AP_Motors::MOTOR_FRAME_SCRIPTING_MATRIX, 
                AP_Motors::MOTOR_FRAME_TYPE_X);
    
    // Define custom hexacopter layout (60° spacing)
    const AP_MotorsMatrix::MotorDef custom_hexa[] = {
        {0.0f,   1,  1},    // Front, CCW
        {60.0f, -1,  2},    // Front right, CW
        {120.0f, 1,  3},    // Rear right, CCW  
        {180.0f, -1, 4},    // Rear, CW
        {240.0f, 1,  5},    // Rear left, CCW
        {300.0f, -1, 6}     // Front left, CW
    };
    
    motors.add_motors(custom_hexa, 6);
}
```

### Motor Testing Sequence

```cpp
void motor_test_sequence() {
    if (!motors.motor_test_checks(sizeof(buffer), buffer)) {
        // Safety checks failed - display error
        Serial.printf("Motor test failed: %s\n", buffer);
        return;
    }
    
    // Test each motor in sequence
    for (uint8_t i = 1; i <= 6; i++) {  // 1-based motor numbering
        Serial.printf("Testing motor %d\n", i);
        
        // Spin motor at low throttle for 2 seconds
        motors.output_test_seq(i, 1200);  // 1200µs PWM
        delay(2000);
        
        // Stop motor
        motors.output_test_seq(i, 1000);  // 1000µs PWM (stopped)
        delay(500);
    }
}
```

### Hover Throttle Learning

```cpp
void update_hover_learning(float dt) {
    // Only learn hover when in stable hover conditions
    if (in_stable_hover_flight()) {
        motors.update_throttle_hover(dt);
        
        // Get current estimate
        float hover_estimate = motors.get_throttle_hover();
        
        // Log hover throttle changes
        if (fabsf(hover_estimate - previous_hover) > 0.01f) {
            Serial.printf("Hover throttle updated: %.3f\n", hover_estimate);
            previous_hover = hover_estimate;
        }
    }
}

bool in_stable_hover_flight() {
    // Check for stable hover conditions:
    // - Throttle near hover point
    // - Low attitude control activity  
    // - Stable altitude
    // - No aggressive pilot inputs
    
    float current_throttle = motors.get_throttle();
    float hover_throttle = motors.get_throttle_hover();
    
    return (fabsf(current_throttle - hover_throttle) < 0.1f) &&
           (attitude_control_effort < 0.2f) &&
           (altitude_change_rate < 0.5f) &&
           (!pilot_input_active);
}
```

### Battery Compensation Configuration

```cpp
void configure_battery_compensation() {
    // Set battery parameters for thrust compensation
    // MOT_BAT_VOLT_MAX: Battery voltage at full charge
    // MOT_BAT_VOLT_MIN: Minimum usable battery voltage
    // MOT_BAT_CURR_MAX: Maximum continuous current draw
    
    // Example for 4S LiPo battery with 50A ESCs
    motors.set_parameter("MOT_BAT_VOLT_MAX", 16.8f);  // 4.2V × 4 cells
    motors.set_parameter("MOT_BAT_VOLT_MIN", 12.8f);  // 3.2V × 4 cells  
    motors.set_parameter("MOT_BAT_CURR_MAX", 40.0f);  // 80% of ESC rating
    
    // Monitor compensation effects
    float max_throttle_available = motors.get_throttle_thrust_max();
    if (max_throttle_available < 0.8f) {
        // Battery compensation significantly limiting thrust
        Serial.printf("Warning: max thrust limited to %.1f%%\n", 
                     max_throttle_available * 100.0f);
    }
}
```

---

## Safety Considerations

### Pre-flight Validation

**Critical Safety Checks:**
- Verify motor configuration matches physical vehicle
- Confirm motor rotation directions match frame requirements  
- Test all motors respond correctly to throttle commands
- Validate ESC calibration across full throttle range
- Ensure battery voltage sufficient for reliable motor control

### Motor Mixing Limits

**Saturation Handling:**
- Monitor `motors.limit` flags for saturation conditions
- Reduce attitude controller gains when limits reached frequently
- Ensure sufficient yaw headroom for directional control
- Validate motor factors produce balanced control authority

### Emergency Procedures

**Motor Failure Response:**
- Enable thrust boost mode for automatic compensation: `motors.set_thrust_boost(true)`
- Monitor failed motor detection: `motors.get_lost_motor()`
- Implement graceful degradation for reduced control authority
- Plan emergency landing procedures for motor failures

### Parameter Safety

**Safe Parameter Ranges:**
- **MOT_SPIN_ARM**: 0.05-0.15 (5-15% throttle range)
- **MOT_SPIN_MIN**: 0.10-0.20 (10-20% throttle range)  
- **MOT_SPIN_MAX**: 0.90-0.98 (90-98% throttle range)
- **MOT_THST_HOVER**: Let system learn automatically
- **MOT_PWM_MIN/MAX**: Match ESC specifications exactly

**Parameter Validation:**
```cpp
bool validate_motor_parameters() {
    // Check critical parameter relationships
    if (motors.get_pwm_output_min() >= motors.get_pwm_output_max()) {
        return false;  // Invalid PWM range
    }
    
    float spin_arm = motors.get_parameter("MOT_SPIN_ARM");
    float spin_min = motors.get_parameter("MOT_SPIN_MIN");
    
    if (spin_arm >= spin_min) {
        return false;  // Armed spin must be less than minimum
    }
    
    return motors.check_mot_pwm_params();
}
```

---

## Performance Optimization

### Update Rate Selection

| ESC Protocol | Recommended Rate | Benefits | Limitations |
|--------------|------------------|----------|-------------|
| **Standard PWM** | 50-490Hz | Compatible with all ESCs | Limited bandwidth |
| **OneShot125** | 1-4kHz | Faster response | Requires compatible ESCs |
| **DShot150/300** | 2-4kHz | Digital protocol, telemetry | Higher CPU load |
| **DShot600/1200** | 4-8kHz | Fastest response | Significant CPU impact |

### CPU Load Management

**Optimization Strategies:**
- Use lower update rates on resource-constrained hardware
- Disable unused features to reduce processing overhead
- Monitor loop timing to ensure real-time constraints met
- Balance motor update rate with control loop frequency

### Memory Usage

**Memory Optimization:**
- Motor arrays sized for maximum 32 motors (`AP_MOTORS_MAX_NUM_MOTORS`)
- Static allocation prevents dynamic memory fragmentation
- Factor arrays consume ~384 bytes per instance
- Consider memory constraints when adding multiple motor instances

---

## Troubleshooting Guide

### Common Issues

#### Motor Not Responding
```cpp
void diagnose_motor_issue(uint8_t motor_num) {
    // Check if motor is enabled in configuration
    if (!motors.is_motor_enabled(motor_num)) {
        Serial.printf("Motor %d not enabled in frame configuration\n", motor_num);
        return;
    }
    
    // Verify motor is included in active motor mask
    uint32_t motor_mask = motors.get_motor_mask();
    if (!(motor_mask & (1U << motor_num))) {
        Serial.printf("Motor %d not in active motor mask: 0x%08x\n", 
                     motor_num, motor_mask);
        return;
    }
    
    // Check for servo output conflicts
    // Verify ESC is properly calibrated and connected
    // Test with direct PWM output to isolate issue
}
```

#### Unexpected Motor Behavior
```cpp
void check_motor_mixing() {
    // Verify motor factors are reasonable
    for (uint8_t i = 0; i < 8; i++) {
        if (motors.is_motor_enabled(i)) {
            float roll, pitch, yaw, throttle;
            uint8_t test_order;
            
            if (motors.get_factors(i, roll, pitch, yaw, throttle, test_order)) {
                Serial.printf("Motor %d: R:%.2f P:%.2f Y:%.2f T:%.2f Order:%d\n",
                             i, roll, pitch, yaw, throttle, test_order);
                
                // Check for unusual factor values
                if (fabsf(roll) > 1.0f || fabsf(pitch) > 1.0f || fabsf(yaw) > 1.0f) {
                    Serial.printf("Warning: Motor %d has excessive factors\n", i);
                }
            }
        }
    }
}
```

#### Control Saturation Issues
```cpp
void monitor_control_limits() {
    // Check for frequent limit conditions
    if (motors.limit.roll || motors.limit.pitch) {
        Serial.println("Warning: Roll/Pitch control saturated");
        // Consider reducing attitude controller gains
    }
    
    if (motors.limit.yaw) {
        Serial.println("Warning: Yaw control saturated");
        // Check yaw headroom parameter
        // Verify motor yaw factors are balanced
    }
    
    if (motors.limit.throttle_upper) {
        Serial.println("Warning: Maximum throttle reached");
        // Check battery voltage compensation
        // Verify motor efficiency and frame weight
    }
    
    if (motors.limit.throttle_lower) {
        Serial.println("Warning: Minimum throttle reached");
        // Check for excessive control demands
        // Verify hover throttle learning is functioning
    }
}
```

### Debug Output Functions

```cpp
void print_motor_status() {
    Serial.printf("Motor Status:\n");
    Serial.printf("  Armed: %s\n", motors.armed() ? "YES" : "NO");
    Serial.printf("  Interlock: %s\n", motors.get_interlock() ? "ENABLED" : "DISABLED");
    Serial.printf("  Spool State: %d\n", (int)motors.get_spool_state());
    Serial.printf("  Hover Throttle: %.3f\n", motors.get_throttle_hover());
    Serial.printf("  Max Thrust: %.3f\n", motors.get_throttle_thrust_max());
    Serial.printf("  Motor Mask: 0x%08x\n", motors.get_motor_mask());
    
    // Print individual motor outputs
    for (uint8_t i = 0; i < 8; i++) {
        float thrust;
        if (motors.get_thrust(i, thrust)) {
            Serial.printf("  Motor %d Thrust: %.3f\n", i, thrust);
        }
    }
}
```

---

## API Reference Summary

### Essential Methods by Function

#### Initialization and Configuration
- `AP_Motors()` - Constructor with update rate
- `init()` - Initialize frame configuration  
- `set_frame_class_and_type()` - Change frame configuration
- `arming_checks()` - Validate system readiness

#### Control Input Interface  
- `set_roll()`, `set_pitch()`, `set_yaw()`, `set_throttle()` - Control inputs
- `set_roll_ff()`, `set_pitch_ff()`, `set_yaw_ff()` - Feedforward inputs
- `armed()` - Get/set armed state
- `set_interlock()` - Enable/disable motor operation

#### Motor Output and Status
- `output()` - Generate motor commands
- `get_throttle_hover()` - Get hover throttle estimate
- `get_motor_mask()` - Get active motor bitmask
- `get_thrust()` - Get individual motor thrust

#### Advanced Features
- `update_throttle_hover()` - Hover throttle learning
- `set_thrust_compensation_callback()` - Custom thrust compensation
- `disable_yaw_torque()` - Disable yaw via motor torque
- `output_test_seq()` - Motor testing interface

The AP_Motors library provides a comprehensive foundation for multicopter motor control, enabling precise vehicle control across diverse configurations while maintaining safety and performance requirements essential for autonomous flight operations.
