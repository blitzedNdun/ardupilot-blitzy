# AP_Motors Base Classes API Reference

## Overview

The AP_Motors library provides a unified interface for motor control across different vehicle types in ArduPilot. This document details the core base classes that form the foundation of all motor implementations:

- **AP_Motors_Class**: The singleton base class providing common motor control interface
- **AP_MotorsMulticopter**: The foundation class for all multicopter motor implementations

These classes implement essential motor control functionality including thrust linearization, safety checks, parameter management, and communication with Electronic Speed Controllers (ESCs).

## Table of Contents

1. [AP_Motors_Class](#ap_motors_class)
2. [AP_MotorsMulticopter](#ap_motorsmulticopter)
3. [Enumerations](#enumerations)
4. [Parameter Management](#parameter-management)
5. [Safety and Arming](#safety-and-arming)
6. [Usage Examples](#usage-examples)

---

## AP_Motors_Class

**Source**: `libraries/AP_Motors/AP_Motors_Class.h`, `libraries/AP_Motors/AP_Motors_Class.cpp`

The `AP_Motors` class serves as the abstract base class for all motor implementations in ArduPilot. It implements the singleton pattern to provide system-wide access to motor control functionality.

### Class Declaration

```cpp
class AP_Motors {
public:
    // Singleton access
    static AP_Motors *get_singleton(void);
    
    // Core interface methods
    virtual void init(motor_frame_class frame_class, motor_frame_type frame_type) = 0;
    virtual void output() = 0;
    virtual void output_min() = 0;
    virtual uint32_t get_motor_mask() = 0;
    
    // ... additional methods
};
```

### Key Features

#### Singleton Pattern Implementation

The AP_Motors class implements a singleton pattern to ensure system-wide access to motor control:

```cpp
/**
 * @brief Get singleton instance of motor controller
 * @return Pointer to active motor controller instance
 * @note Returns nullptr if no motor controller has been instantiated
 */
static AP_Motors *get_singleton(void) { return _singleton; }
```

**Thread Safety**: The singleton is established during system initialization and remains constant throughout operation, making it safe for multi-threaded access without additional synchronization.

#### Motor Control Input Interface

```cpp
/**
 * @brief Set roll control input
 * @param[in] roll_in Roll control input in range -1.0 to +1.0
 * @details Positive values command right roll, negative values command left roll
 */
void set_roll(float roll_in) { _roll_in = roll_in; }

/**
 * @brief Set pitch control input  
 * @param[in] pitch_in Pitch control input in range -1.0 to +1.0
 * @details Positive values command nose-up pitch, negative values command nose-down pitch
 */
void set_pitch(float pitch_in) { _pitch_in = pitch_in; }

/**
 * @brief Set yaw control input
 * @param[in] yaw_in Yaw control input in range -1.0 to +1.0  
 * @details Positive values command clockwise yaw, negative values command counter-clockwise yaw
 */
void set_yaw(float yaw_in) { _yaw_in = yaw_in; }

/**
 * @brief Set throttle control input
 * @param[in] throttle_in Throttle input in range 0.0 to 1.0
 * @details 0.0 = minimum thrust, 1.0 = maximum thrust
 * @warning This value is subject to safety limits and spool state restrictions
 */
void set_throttle(float throttle_in) { _throttle_in = throttle_in; }
```

#### Feedforward Control Interface

```cpp
/**
 * @brief Set roll feedforward control input
 * @param[in] roll_in Roll feedforward in range -1.0 to +1.0
 * @details Feedforward values improve control response by anticipating required control effort
 */
void set_roll_ff(float roll_in) { _roll_in_ff = roll_in; }

/**
 * @brief Set pitch feedforward control input
 * @param[in] pitch_in Pitch feedforward in range -1.0 to +1.0
 */
void set_pitch_ff(float pitch_in) { _pitch_in_ff = pitch_in; }

/**
 * @brief Set yaw feedforward control input
 * @param[in] yaw_in Yaw feedforward in range -1.0 to +1.0
 */
void set_yaw_ff(float yaw_in) { _yaw_in_ff = yaw_in; }
```

#### Throttle Filtering and Slew Rate Control

```cpp
/**
 * @brief Set throttle input filter cutoff frequency
 * @param[in] filt_hz Filter cutoff frequency in Hz
 * @details Low-pass filter reduces noise in throttle commands
 * @note Default cutoff is 0.0 Hz (no filtering). Typical values: 5-20 Hz
 */
void set_throttle_filter_cutoff(float filt_hz) { _throttle_filter.set_cutoff_frequency(filt_hz); }

/**
 * @brief Set throttle slew rate filter cutoff frequency  
 * @param[in] filt_hz Filter cutoff frequency in Hz (default: 50 Hz)
 * @details Controls rate of change limiting for throttle output
 * @warning Values too low may cause sluggish response, too high may cause oscillations
 */
void set_slew_filter_cutoff(float filt_hz) { _throttle_slew_filter.set_cutoff_frequency(filt_hz); }

/**
 * @brief Get filtered throttle output
 * @return Filtered throttle value constrained to 0.0-1.0 range
 * @details Returns the low-pass filtered throttle input, ready for mixing
 */
float get_throttle() const { return constrain_float(_throttle_filter.get(), 0.0f, 1.0f); }

/**
 * @brief Get bidirectional throttle output
 * @return Throttle value in range -1.0 to +1.0
 * @details Converts 0.0-1.0 throttle to -1.0 to +1.0 for bidirectional thrust applications
 */
float get_throttle_bidirectional() const { return constrain_float(2 * (_throttle_filter.get() - 0.5f), -1.0f, 1.0f); }
```

#### Motor Limit Tracking

```cpp
/**
 * @brief Structure for tracking motor output limits
 * @details Indicates when control outputs have reached physical or safety limits
 */
struct AP_Motors_limit {
    bool roll;           /**< Roll control has reached limit */
    bool pitch;          /**< Pitch control has reached limit */ 
    bool yaw;            /**< Yaw control has reached limit */
    bool throttle_lower; /**< Throttle has reached lower limit */
    bool throttle_upper; /**< Throttle has reached upper limit */
} limit;

/**
 * @brief Set limit flags for roll, pitch, and yaw simultaneously
 * @param[in] flag Limit state to apply to all axes
 * @details Used when motor mixing reaches saturation limits
 */
void set_limit_flag_pitch_roll_yaw(bool flag);
```

#### Update Rate Control

```cpp
/**
 * @brief Set motor update rate
 * @param[in] speed_hz Update frequency in Hz (default: 490 Hz)
 * @details Higher rates improve control precision but increase CPU load
 * @note Supported rates depend on ESC type:
 *       - Standard PWM: 50-490 Hz
 *       - OneShot/OneShot125: 50-8000 Hz  
 *       - DShot: 150-8000 Hz
 * @warning Rates above hardware capabilities will be automatically limited
 */
virtual void set_update_rate(uint16_t speed_hz) { _speed_hz = speed_hz; }
```

#### Motor Testing Interface

```cpp
/**
 * @brief Test individual motor with specified PWM value
 * @param[in] motor_seq Motor sequence number (1-based indexing)
 * @param[in] pwm PWM value in microseconds (typically 1000-2000)
 * @return true if test command was successful, false otherwise
 * @details Directly drives specified motor for calibration and testing
 * @warning Only available when vehicle is disarmed and safe conditions are met
 * @note Motor sequence numbering follows vehicle-specific conventions
 */
bool output_test_seq(uint8_t motor_seq, int16_t pwm);

/**
 * @brief Check if motor testing is safe to perform
 * @param[in] buflen Size of error message buffer
 * @param[out] buffer Buffer to receive error message if checks fail
 * @return true if motor testing is safe, false with error message
 * @details Verifies vehicle is disarmed, safety switches engaged, etc.
 */
virtual bool motor_test_checks(size_t buflen, char *buffer) const;
```

### Protected Interface

#### Hardware Abstraction

```cpp
/**
 * @brief Write PWM value to motor channel
 * @param[in] chan Motor channel number (0-based)
 * @param[in] pwm PWM value in microseconds
 * @details Handles PWM output through hardware abstraction layer
 * @note Automatically accounts for PWM type scaling and servo function mapping
 */
virtual void rc_write(uint8_t chan, uint16_t pwm);

/**
 * @brief Set update frequency for motor channels
 * @param[in] mask Bitmask of channels to configure
 * @param[in] freq_hz Desired frequency in Hz
 * @details Configures hardware timers and sets appropriate PWM mode
 */
virtual void rc_set_freq(uint32_t mask, uint16_t freq_hz);
```

---

## AP_MotorsMulticopter

**Source**: `libraries/AP_Motors/AP_MotorsMulticopter.h`, `libraries/AP_Motors/AP_MotorsMulticopter.cpp`

The `AP_MotorsMulticopter` class extends `AP_Motors` to provide multicopter-specific functionality including motor mixing, spool state management, battery compensation, and thrust linearization.

### Class Declaration

```cpp
class AP_MotorsMulticopter : public AP_Motors {
public:
    // Constructor
    AP_MotorsMulticopter(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
    
    // Core output methods
    virtual void output() override;
    void output_min() override;
    
    // Multicopter-specific functionality
    void update_throttle_hover(float dt);
    virtual float get_throttle_hover() const override;
    void set_throttle_passthrough_for_esc_calibration(float throttle_input);
    
    // ... additional methods
};
```

### Spool State Management

#### Spool State Progression

The multicopter motor system implements a sophisticated spool state machine for safe motor startup and shutdown:

```cpp
/**
 * @brief Set desired spool state for motor system
 * @param[in] spool Desired spool state to transition to
 * @details Only allows transitions when armed, except for SHUT_DOWN state
 * @warning Improper spool state management can cause vehicle instability
 */
void set_desired_spool_state(enum DesiredSpoolState spool);

/**
 * @brief Get current desired spool state
 * @return Current desired spool state setting
 */
enum DesiredSpoolState get_desired_spool_state(void) const { return _spool_desired; }

/**
 * @brief Get actual current spool state  
 * @return Current spool state of motor system
 * @details May differ from desired state during transitions
 */
enum SpoolState get_spool_state(void) const { return _spool_state; }

/**
 * @brief Check if spool up sequence is complete
 * @return true when motors have reached THROTTLE_UNLIMITED state
 * @details Indicates motor system is ready for full throttle authority
 */
bool spool_up_complete() const { return _spool_state == SpoolState::THROTTLE_UNLIMITED; }
```

#### Spool State Timing Parameters

```cpp
/**
 * @brief Time for motors to spool from zero to minimum throttle (default: 0.5s)
 * @details Controlled by MOT_SPOOL_UP_TIME parameter
 */
AP_Float _spool_up_time;

/**
 * @brief Time for motors to spool down from minimum to zero throttle
 * @details Provides smooth shutdown transition
 */
AP_Float _spool_down_time;

/**
 * @brief Safety transition time when moving between zero and minimum PWM
 * @details Prevents ESC confusion during state transitions (default: 1.0s)
 */
AP_Float _safe_time;
```

### Throttle Management and Compensation

#### Hover Throttle Learning

```cpp
/**
 * @brief Update estimated hover throttle based on flight data
 * @param[in] dt Time step in seconds since last update
 * @details Automatically learns optimal hover throttle during flight
 * @note Learning rate controlled by internal time constant (10.0s default)
 * @warning Only updates during stable hover conditions
 */
void update_throttle_hover(float dt);

/**
 * @brief Get current hover throttle estimate
 * @return Estimated hover throttle (0.0-1.0), constrained to safe limits
 * @details Returns value between AP_MOTORS_THST_HOVER_MIN (0.125) and AP_MOTORS_THST_HOVER_MAX (0.6875)
 */
virtual float get_throttle_hover() const override { 
    return constrain_float(_throttle_hover, AP_MOTORS_THST_HOVER_MIN, AP_MOTORS_THST_HOVER_MAX); 
}
```

#### Battery Voltage and Current Compensation

```cpp
/**
 * @brief Update throttle scaling based on battery conditions
 * @details Compensates for voltage sag and current limiting
 * @note Automatic compensation based on MOT_BAT_VOLT_MAX, MOT_BAT_VOLT_MIN, MOT_BAT_CURR_MAX parameters
 */
void update_throttle_range();

/**
 * @brief Get maximum allowed throttle after compensation  
 * @return Maximum throttle value (0.0-1.0) considering current battery state
 * @details Accounts for voltage compensation and current limiting
 */
float get_throttle_thrust_max() const { return _throttle_thrust_max; }

/**
 * @brief Get current limit as throttle scaling factor
 * @return Current limit scaling (0.0-1.0) where 1.0 = no limiting
 * @details Used internally for current-based throttle limiting
 */
virtual float get_current_limit_max_throttle();
```

#### Thrust Linearization

```cpp
/**
 * @brief Thrust linearization handler
 * @details Converts throttle inputs to motor thrust using configured thrust curve
 * @note Handles thrust exponential curves, battery compensation, and spin range mapping
 */
Thrust_Linearization thr_lin {*this};
```

### Motor Output and Mixing

#### Motor Channel Management

```cpp
/**
 * @brief Get bitmask of motor output channels in use
 * @return Bitmask where bit N represents motor channel N
 * @details Used to prevent conflicts with servo channels
 */
virtual uint32_t get_motor_mask() override;

/**
 * @brief Check if specific motor is enabled
 * @param[in] i Motor index (0-based)
 * @return true if motor is enabled and functional
 */
bool is_motor_enabled(uint8_t i) override { return motor_enabled[i]; }

/**
 * @brief Get minimum PWM output value for motors
 * @return Minimum PWM value in microseconds (typically 1000-1100)
 */
int16_t get_pwm_output_min() const { return _pwm_min; }

/**
 * @brief Get maximum PWM output value for motors  
 * @return Maximum PWM value in microseconds (typically 1900-2000)
 */
int16_t get_pwm_output_max() const { return _pwm_max; }
```

#### ESC Calibration Support

```cpp
/**
 * @brief Pass throttle directly to all motors for ESC calibration
 * @param[in] throttle_input Calibration throttle (0.0-1.0)
 * @details Bypasses normal mixing and safety checks for ESC programming
 * @warning Only use during ESC calibration procedures with props removed
 * @note Maps input linearly from get_pwm_output_min() to get_pwm_output_max()
 */
void set_throttle_passthrough_for_esc_calibration(float throttle_input);
```

#### Motor Thrust Output

```cpp
/**
 * @brief Get individual motor thrust value
 * @param[in] motor_num Motor number (0-based)
 * @param[out] thr_out Thrust value (0.0-1.0)
 * @return true if motor number valid and value retrieved
 * @details Returns actual thrust output after mixing and limiting
 */
bool get_thrust(uint8_t motor_num, float& thr_out) const override;

/**
 * @brief Get raw motor throttle before thrust linearization
 * @param[in] motor_num Motor number (0-based)  
 * @param[out] thr_out Raw throttle value (0.0-1.0)
 * @return true if motor number valid and value retrieved
 */
bool get_raw_motor_throttle(uint8_t motor_num, float& thr_out) const override;
```

### Safety and Arming Checks

```cpp
/**
 * @brief Perform comprehensive arming safety checks
 * @param[in] buflen Size of error message buffer
 * @param[out] buffer Buffer to receive error message if checks fail
 * @return true if all safety checks pass, false with error message
 * @details Validates PWM ranges, motor configuration, and system readiness
 * @note Checks include:
 *       - PWM output range validation
 *       - Motor enable state verification  
 *       - ESC communication check
 *       - Battery voltage validation
 */
bool arming_checks(size_t buflen, char *buffer) const override;

/**
 * @brief Validate MOT_PWM_MIN and MOT_PWM_MAX parameters
 * @return true if PWM parameters are within valid ranges
 * @details Ensures PWM values are appropriate for connected ESCs
 * @warning Invalid PWM ranges can damage ESCs or cause erratic behavior
 */
bool check_mot_pwm_params() const;
```

---

## Enumerations

### SpoolState

**Source**: `libraries/AP_Motors/AP_Motors_Class.h:179-185`

Represents the current operational state of the motor system during startup and shutdown sequences.

```cpp
/**
 * @brief Current motor spool state enumeration
 * @details Tracks actual motor system state during startup/shutdown
 */
enum class SpoolState : uint8_t {
    SHUT_DOWN = 0,          /**< All motors completely stopped */
    GROUND_IDLE = 1,        /**< Motors spinning at minimum safe RPM */
    SPOOLING_UP = 2,        /**< Motors increasing from idle to operational speed */
    THROTTLE_UNLIMITED = 3, /**< Motors ready for full throttle authority */ 
    SPOOLING_DOWN = 4,      /**< Motors decreasing from operational to idle speed */
};
```

**State Transitions**:
- `SHUT_DOWN` → `GROUND_IDLE`: When arming with motors enabled
- `GROUND_IDLE` → `SPOOLING_UP`: When throttle advance begins
- `SPOOLING_UP` → `THROTTLE_UNLIMITED`: When spool up time expires  
- `THROTTLE_UNLIMITED` → `SPOOLING_DOWN`: When throttle reduced or disarming
- `SPOOLING_DOWN` → `GROUND_IDLE`: When spool down partially complete
- `GROUND_IDLE` → `SHUT_DOWN`: When disarmed or motors disabled

### DesiredSpoolState

**Source**: `libraries/AP_Motors/AP_Motors_Class.h:168-172`

Represents the target state for the motor spool system, set by the flight control system.

```cpp
/**
 * @brief Desired motor spool state enumeration
 * @details Commands motor system to transition to specified state
 */
enum class DesiredSpoolState : uint8_t {
    SHUT_DOWN = 0,          /**< Request motor shutdown */
    GROUND_IDLE = 1,        /**< Request motors at ground idle */
    THROTTLE_UNLIMITED = 2, /**< Request full throttle authority */
};
```

**Usage Guidelines**:
- `SHUT_DOWN`: Set when disarming or emergency stop required
- `GROUND_IDLE`: Set when armed but not ready for takeoff  
- `THROTTLE_UNLIMITED`: Set when ready for normal flight operations

### PWMType

**Source**: `libraries/AP_Motors/AP_Motors_Class.h:350-361`

Defines the PWM output protocol used for ESC communication.

```cpp
/**
 * @brief PWM output protocol enumeration
 * @details Specifies communication protocol between flight controller and ESCs
 */
enum class PWMType : uint8_t {
    NORMAL     = 0, /**< Standard PWM (1000-2000μs, 50-490Hz) */
    ONESHOT    = 1, /**< OneShot PWM (125-250μs, 1-8kHz) */
    ONESHOT125 = 2, /**< OneShot125 PWM (125-250μs, 1-8kHz) */
    BRUSHED    = 3, /**< Brushed motor PWM (variable duty cycle) */
    DSHOT150   = 4, /**< DShot digital protocol at 150kHz */
    DSHOT300   = 5, /**< DShot digital protocol at 300kHz */
    DSHOT600   = 6, /**< DShot digital protocol at 600kHz */  
    DSHOT1200  = 7, /**< DShot digital protocol at 1200kHz */
    PWM_RANGE  = 8, /**< PWM with per-channel range configuration */
    PWM_ANGLE  = 9, /**< PWM with angle-based output for special ESCs */
};
```

**Protocol Characteristics**:

| Protocol | Signal Type | Update Rate | Latency | Telemetry | Use Case |
|----------|-------------|-------------|---------|-----------|----------|
| NORMAL | Analog PWM | 50-490Hz | ~2ms | No | Standard ESCs |
| ONESHOT | Analog PWM | 1-8kHz | ~0.5ms | No | Racing/performance |
| ONESHOT125 | Analog PWM | 1-8kHz | ~0.25ms | No | High-rate control |
| BRUSHED | Analog PWM | Variable | ~1ms | No | DC motors |
| DSHOT150 | Digital | 150kHz | ~0.1ms | Yes | Modern ESCs |
| DSHOT300 | Digital | 300kHz | ~0.05ms | Yes | High performance |
| DSHOT600 | Digital | 600kHz | ~0.025ms | Yes | Racing applications |
| DSHOT1200 | Digital | 1200kHz | ~0.012ms | Yes | Ultra-low latency |

### motor_frame_class

**Source**: `libraries/AP_Motors/AP_Motors_Class.h:54-73`

Defines the physical configuration of the vehicle frame.

```cpp
/**
 * @brief Vehicle frame class enumeration
 * @details Specifies physical motor configuration and count
 */
enum motor_frame_class {
    MOTOR_FRAME_UNDEFINED = 0,           /**< Frame type not specified */
    MOTOR_FRAME_QUAD = 1,                /**< Quadcopter (4 motors) */
    MOTOR_FRAME_HEXA = 2,                /**< Hexacopter (6 motors) */
    MOTOR_FRAME_OCTA = 3,                /**< Octacopter (8 motors) */
    MOTOR_FRAME_OCTAQUAD = 4,            /**< Octa-quad (8 motors in quad configuration) */
    MOTOR_FRAME_Y6 = 5,                  /**< Y6 configuration (6 motors) */
    MOTOR_FRAME_HELI = 6,                /**< Traditional helicopter */
    MOTOR_FRAME_TRI = 7,                 /**< Tricopter (3 motors + servo) */
    MOTOR_FRAME_SINGLE = 8,              /**< Single motor + servos */
    MOTOR_FRAME_COAX = 9,                /**< Coaxial helicopter */
    MOTOR_FRAME_TAILSITTER = 10,         /**< Tailsitter VTOL */
    MOTOR_FRAME_HELI_DUAL = 11,          /**< Dual helicopter */
    MOTOR_FRAME_DODECAHEXA = 12,         /**< 12-motor configuration */
    MOTOR_FRAME_HELI_QUAD = 13,          /**< Quad helicopter */
    MOTOR_FRAME_DECA = 14,               /**< Decacopter (10 motors) */
    MOTOR_FRAME_SCRIPTING_MATRIX = 15,   /**< Scripting-defined matrix */
    MOTOR_FRAME_6DOF_SCRIPTING = 16,     /**< 6DOF scripting control */
    MOTOR_FRAME_DYNAMIC_SCRIPTING_MATRIX = 17, /**< Dynamic scripting matrix */
};
```

### motor_frame_type

**Source**: `libraries/AP_Motors/AP_Motors_Class.h:78-96`

Specifies the geometric arrangement of motors within a frame class.

```cpp
/**
 * @brief Motor frame type enumeration  
 * @details Defines motor layout geometry within frame class
 */
enum motor_frame_type {
    MOTOR_FRAME_TYPE_PLUS = 0,    /**< Plus configuration (+ shape) */
    MOTOR_FRAME_TYPE_X = 1,       /**< X configuration (× shape) */
    MOTOR_FRAME_TYPE_V = 2,       /**< V configuration */
    MOTOR_FRAME_TYPE_H = 3,       /**< H configuration */
    MOTOR_FRAME_TYPE_VTAIL = 4,   /**< V-tail configuration */
    MOTOR_FRAME_TYPE_ATAIL = 5,   /**< A-tail configuration */
    MOTOR_FRAME_TYPE_PLUSREV = 6, /**< Plus with reversed motor direction */
    MOTOR_FRAME_TYPE_Y6B = 10,    /**< Y6 bottom motors CW */
    MOTOR_FRAME_TYPE_Y6F = 11,    /**< Y6 front motors CW (FireFly) */
    MOTOR_FRAME_TYPE_BF_X = 12,   /**< X frame with Betaflight motor order */
    MOTOR_FRAME_TYPE_DJI_X = 13,  /**< X frame with DJI motor order */
    MOTOR_FRAME_TYPE_CW_X = 14,   /**< X frame with clockwise motor order */
    MOTOR_FRAME_TYPE_I = 15,      /**< I configuration (sideways H, octo only) */
    MOTOR_FRAME_TYPE_NYT_PLUS = 16, /**< Plus frame, no yaw torque */
    MOTOR_FRAME_TYPE_NYT_X = 17,  /**< X frame, no yaw torque */
    MOTOR_FRAME_TYPE_BF_X_REV = 18, /**< Betaflight X with reversed motors */
    MOTOR_FRAME_TYPE_Y4 = 19,     /**< Y4 quadrotor frame */
};
```

---

## Parameter Management

The AP_Motors library integrates with ArduPilot's parameter system through AP_Param, providing persistent storage and configuration management.

### Core Motor Parameters

#### PWM Output Configuration

```cpp
/**
 * @brief MOT_PWM_MIN - Minimum PWM output value
 * @details Sets minimum PWM value (in microseconds) sent to motors
 * @range 0-2000 microseconds  
 * @default Vehicle-specific (typically 1000μs)
 * @note Value of 0 uses vehicle's throttle channel minimum
 */
AP_Int16 _pwm_min;

/**
 * @brief MOT_PWM_MAX - Maximum PWM output value  
 * @details Sets maximum PWM value (in microseconds) sent to motors
 * @range 0-2000 microseconds
 * @default Vehicle-specific (typically 2000μs)  
 * @note Value of 0 uses vehicle's throttle channel maximum
 */
AP_Int16 _pwm_max;

/**
 * @brief MOT_PWM_TYPE - PWM output protocol
 * @details Selects communication protocol for ESCs
 * @values 0:Normal, 1:OneShot, 2:OneShot125, 3:Brushed, 4:DShot150, 5:DShot300, 6:DShot600, 7:DShot1200, 8:PWMRange, 9:PWMAngle
 * @default 0 (Normal PWM)
 * @reboot_required true
 */
AP_Enum<PWMType> _pwm_type;
```

#### Thrust and Throttle Configuration

```cpp
/**
 * @brief MOT_THST_HOVER - Estimated hover throttle
 * @details Learned hover throttle value for optimal flight performance
 * @range 0.125-0.6875 (12.5%-68.75%)
 * @default 0.35 (35%)
 * @note Automatically updated when MOT_THST_HOVER_LEARN enabled
 */
AP_Float _throttle_hover;

/**
 * @brief MOT_THST_EXPO - Thrust curve exponential  
 * @details Motor thrust curve exponent (0.0=linear, 1.0=second order)
 * @range -1.0 to 1.0
 * @default 0.65
 * @note Higher values give more aggressive low-throttle response
 */
// Accessed through: thr_lin.curve_expo

/**
 * @brief MOT_SPIN_MIN - Motor spin minimum
 * @details Throttle ratio producing minimum thrust (as fraction of full range)
 * @range 0.0-1.0  
 * @default 0.15 (15%)
 * @note Too low may cause motor startup issues, too high wastes battery
 */
// Accessed through: thr_lin.spin_min

/**
 * @brief MOT_SPIN_MAX - Motor spin maximum
 * @details Throttle ratio where thrust saturates (as fraction of full range)
 * @range 0.0-1.0
 * @default 0.95 (95%)
 * @note Reserve headroom for control authority at high throttle
 */
// Accessed through: thr_lin.spin_max

/**
 * @brief MOT_SPIN_ARM - Armed spin rate
 * @details Throttle ratio for armed motor idle speed
 * @range 0.0-1.0
 * @default 0.10 (10%)
 * @note Keeps motors spinning when armed for immediate response
 */
AP_Float _spin_arm;
```

#### Battery Compensation Parameters

```cpp
/**
 * @brief MOT_BAT_VOLT_MAX - Battery voltage compensation maximum
 * @details Voltage above which no additional thrust scaling applied
 * @range 6-53 volts
 * @default 0.0 (disabled)
 * @units Volts
 * @note Recommend 4.2V × cell count for LiPo batteries
 */
// Accessed through: thr_lin.batt_voltage_max

/**
 * @brief MOT_BAT_VOLT_MIN - Battery voltage compensation minimum  
 * @details Voltage below which no additional thrust scaling applied
 * @range 6-42 volts
 * @default 0.0 (disabled)
 * @units Volts
 * @note Recommend 3.3V × cell count for LiPo batteries
 */
// Accessed through: thr_lin.batt_voltage_min

/**
 * @brief MOT_BAT_CURR_MAX - Maximum motor current
 * @details Current above which maximum throttle is limited
 * @range 0-200 amperes
 * @default 0.0 (disabled)
 * @units Amperes
 * @note Set based on battery and ESC current ratings
 */
AP_Float _batt_current_max;

/**
 * @brief MOT_BAT_CURR_TC - Current limiting time constant
 * @details Time constant for current-based throttle limiting
 * @range 0.0-10.0 seconds
 * @default 5.0 seconds
 * @units Seconds
 */
AP_Float _batt_current_time_constant;
```

#### Spool Configuration

```cpp
/**
 * @brief MOT_SPOOL_TIME - Motor spool up/down time
 * @details Time for motors to transition between idle and full throttle
 * @range 0.0-2.0 seconds
 * @default 0.5 seconds
 * @units Seconds
 * @note Longer times provide smoother transitions but slower response
 */
AP_Float _spool_up_time;

/**
 * @brief MOT_SAFE_TIME - ESC safety transition time
 * @details Time for ESC safety when transitioning from zero to minimum PWM
 * @range 0.0-5.0 seconds  
 * @default 1.0 seconds
 * @units Seconds
 * @note Prevents ESC confusion during startup
 */
AP_Float _safe_time;
```

#### Control Authority Parameters

```cpp
/**
 * @brief MOT_YAW_HEADROOM - Yaw control headroom
 * @details Minimum PWM range reserved for yaw control
 * @range 0-500 microseconds
 * @default 200 microseconds
 * @units PWM (microseconds)
 * @note Ensures yaw authority is maintained at high throttle
 */
AP_Int16 _yaw_headroom;
```

### Parameter Access Interface

```cpp
/**
 * @brief Access parameter information structure
 * @details Provides metadata for parameter system integration
 * @return Reference to parameter group information
 */
static const struct AP_Param::GroupInfo var_info[];
```

The `var_info` structure contains parameter metadata including:
- Parameter names and group hierarchy
- Value ranges and units
- Default values and descriptions
- User access levels and reboot requirements

---

## Safety and Arming

### Arming Safety Checks

The motor system implements comprehensive safety validation before allowing motor operation:

#### Pre-Arm Check Categories

```cpp
/**
 * @brief Comprehensive arming safety validation
 * @param[in] buflen Size of error message buffer  
 * @param[out] buffer Buffer for error message if checks fail
 * @return true if all safety checks pass, false with descriptive error
 * 
 * @details Performs the following validations:
 * 
 * **PWM Range Validation**
 * - Verifies MOT_PWM_MIN and MOT_PWM_MAX are within valid ranges
 * - Ensures minimum PWM < maximum PWM with adequate range
 * - Validates PWM values are appropriate for selected PWM type
 * 
 * **Motor Configuration Checks**  
 * - Confirms all required motors are enabled and configured
 * - Validates motor-to-output channel mapping
 * - Checks for conflicting servo channel assignments
 * 
 * **ESC Communication Verification**
 * - Tests communication with all configured ESCs
 * - Validates ESC firmware compatibility with PWM type
 * - Confirms ESC telemetry functionality if enabled
 * 
 * **Battery System Validation**
 * - Verifies battery voltage is within safe operating range
 * - Confirms current monitoring is functional if configured
 * - Validates battery compensation parameter consistency
 * 
 * **System State Checks**
 * - Ensures throttle filter is properly initialized
 * - Validates spool timing parameters are reasonable
 * - Confirms motor test mode is not active
 * 
 * @warning Vehicle will not arm if any check fails
 * @note Error messages provide specific guidance for resolution
 */
bool arming_checks(size_t buflen, char *buffer) const override;
```

#### Motor Test Safety

```cpp
/**
 * @brief Validate safety conditions for motor testing
 * @param[in] buflen Size of error message buffer
 * @param[out] buffer Buffer for error message if checks fail  
 * @return true if motor testing is safe, false with error message
 * 
 * @details Safety checks include:
 * 
 * **Vehicle State Requirements**
 * - Vehicle must be disarmed
 * - All safety switches must be engaged
 * - Motor interlock must be disabled
 * - No active flight mode requiring motor output
 * 
 * **Physical Safety Checks**
 * - Propellers should be removed (advisory)
 * - Vehicle should be securely restrained
 * - Battery voltage must be adequate for testing
 * 
 * **System Readiness**  
 * - All ESCs must be properly initialized
 * - No active motor failures or errors
 * - PWM output system must be functional
 * 
 * @warning Motor testing can cause injury if safety procedures not followed
 * @note Always remove propellers before motor testing
 */
bool motor_test_checks(size_t buflen, char *buffer) const override;
```

#### PWM Parameter Validation

```cpp
/**
 * @brief Validate MOT_PWM_MIN and MOT_PWM_MAX parameters
 * @return true if PWM parameters are valid and safe
 * 
 * @details Validation criteria:
 * 
 * **Range Validation**
 * - PWM_MIN must be ≥ 500μs and ≤ 1500μs  
 * - PWM_MAX must be ≥ 1500μs and ≤ 2500μs
 * - PWM_MAX must be > PWM_MIN by at least 200μs
 * 
 * **PWM Type Compatibility**
 * - Standard PWM: 1000-2000μs typical
 * - OneShot: 125-250μs range  
 * - DShot: Values ignored (digital protocol)
 * - Brushed: 0-PWM_MAX range
 * 
 * **ESC Compatibility**
 * - Values must match ESC calibration
 * - Adequate range for full control authority
 * - Compatible with vehicle power system
 * 
 * @warning Invalid PWM ranges can damage ESCs or cause loss of control
 * @note Consult ESC documentation for proper PWM ranges
 */
bool check_mot_pwm_params() const;
```

### Motor Interlock System

The motor interlock provides an additional safety layer beyond normal arming:

#### Interlock Control

```cpp
/**
 * @brief Set motor interlock state
 * @param[in] set true to enable motors, false to disable
 * @details Independent safety control separate from arming state
 * @note Motors will not run if interlock is false, regardless of arm state
 * @warning Use for emergency motor shutdown while remaining armed
 */
void set_interlock(bool set) { _interlock = set; }

/**
 * @brief Get motor interlock state
 * @return true if motors are enabled to run, false if locked out
 * @details Used to determine if motor output is permitted
 */
bool get_interlock() const { return _interlock; }
```

#### Spoolup Block Control

```cpp
/**
 * @brief Set spoolup blocking state
 * @param[in] set true to block motor spoolup, false to allow
 * @details Prevents motor spoolup even when armed and interlock enabled
 * @note Used during critical system operations requiring motor shutdown
 */
void set_spoolup_block(bool set) { _spoolup_block = set; }

/**
 * @brief Get spoolup blocking state  
 * @return true if spoolup is blocked, false if allowed
 */
bool get_spoolup_block() const { return _spoolup_block; }
```

### Emergency Procedures

#### Motor Failure Handling

```cpp
/**
 * @brief Enable thrust boost for motor failure compensation
 * @param[in] enable true to enable boost, false to disable
 * @details Increases thrust on remaining motors to compensate for failure
 * @note Automatically detected motor failures trigger this mode
 */
void set_thrust_boost(bool enable) { _thrust_boost = enable; }

/**
 * @brief Get thrust boost status
 * @return true if thrust boost is active for motor failure compensation
 */
bool get_thrust_boost() const { return _thrust_boost; }

/**
 * @brief Get failed motor number
 * @return Motor number of detected failure, 0 if no failure
 * @details Used for telemetry and pilot notification
 */
virtual uint8_t get_lost_motor() const { return 0; }
```

---

## Usage Examples

### Basic Motor Initialization

```cpp
#include "AP_MotorsMulticopter.h"

// Initialize motor system for quadcopter
void setup_motors() {
    // Create multicopter motor instance (typically done globally)
    AP_MotorsMulticopter motors(490); // 490Hz update rate
    
    // Initialize for quad-X configuration
    motors.init(AP_Motors::MOTOR_FRAME_QUAD, AP_Motors::MOTOR_FRAME_TYPE_X);
    
    // Set frame class and type
    motors.set_frame_class_and_type(AP_Motors::MOTOR_FRAME_QUAD, AP_Motors::MOTOR_FRAME_TYPE_X);
    
    // Configure update rate for OneShot ESCs
    motors.set_update_rate(2000); // 2kHz for OneShot
    
    // Enable thrust linearization
    motors.thr_lin.curve_expo.set(0.65f); // Moderate thrust curve
}

// Main control loop
void control_loop() {
    AP_Motors *motors = AP_Motors::get_singleton();
    if (motors == nullptr) return;
    
    // Set control inputs from flight controller
    motors->set_roll(roll_command);     // -1.0 to +1.0
    motors->set_pitch(pitch_command);   // -1.0 to +1.0  
    motors->set_yaw(yaw_command);       // -1.0 to +1.0
    motors->set_throttle(throttle_cmd); // 0.0 to 1.0
    
    // Add feedforward for improved response
    motors->set_roll_ff(roll_feedforward);
    motors->set_pitch_ff(pitch_feedforward);
    motors->set_yaw_ff(yaw_feedforward);
    
    // Update motor outputs
    motors->output();
}
```

### Spool State Management

```cpp
// Arming sequence with proper spool state management
void arm_vehicle() {
    AP_Motors *motors = AP_Motors::get_singleton();
    if (motors == nullptr) return;
    
    // Perform arming checks
    char error_msg[50];
    if (!motors->arming_checks(sizeof(error_msg), error_msg)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Arming failed: %s", error_msg);
        return;
    }
    
    // Arm motors
    motors->armed(true);
    
    // Set ground idle for spoolup
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    
    // Wait for ground idle state
    while (motors->get_spool_state() != AP_Motors::SpoolState::GROUND_IDLE) {
        hal.scheduler->delay(10);
        motors->output(); // Continue motor updates
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Vehicle armed - motors at ground idle");
}

// Takeoff sequence  
void takeoff_sequence() {
    AP_Motors *motors = AP_Motors::get_singleton();
    if (motors == nullptr) return;
    
    // Request full throttle authority
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    
    // Wait for spool up completion
    while (!motors->spool_up_complete()) {
        hal.scheduler->delay(10);
        motors->output();
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Motors spooled up - ready for takeoff");
    
    // Begin takeoff with throttle input
    motors->set_throttle(0.6f); // 60% throttle for takeoff
}

// Landing and disarm sequence
void landing_sequence() {
    AP_Motors *motors = AP_Motors::get_singleton();
    if (motors == nullptr) return;
    
    // Reduce to ground idle during landing
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    motors->set_throttle(0.0f);
    
    // After touchdown, shut down motors
    if (landed_detected()) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
        
        // Wait for spool down
        while (motors->get_spool_state() != AP_Motors::SpoolState::SHUT_DOWN) {
            hal.scheduler->delay(10);
            motors->output();
        }
        
        // Disarm vehicle
        motors->armed(false);
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle disarmed");
    }
}
```

### Motor Testing and Calibration

```cpp
// ESC calibration procedure
void calibrate_escs() {
    AP_MotorsMulticopter *motors = static_cast<AP_MotorsMulticopter*>(AP_Motors::get_singleton());
    if (motors == nullptr) return;
    
    // Verify safety conditions
    char error_msg[100];
    if (!motors->motor_test_checks(sizeof(error_msg), error_msg)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Motor test failed: %s", error_msg);
        return;
    }
    
    gcs().send_text(MAV_SEVERITY_WARNING, "ESC calibration starting - ensure props removed!");
    hal.scheduler->delay(3000); // Give user time to prepare
    
    // ESC calibration sequence
    gcs().send_text(MAV_SEVERITY_INFO, "Setting maximum throttle...");
    motors->set_throttle_passthrough_for_esc_calibration(1.0f); // Max throttle
    motors->output();
    hal.scheduler->delay(3000);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Setting minimum throttle...");  
    motors->set_throttle_passthrough_for_esc_calibration(0.0f); // Min throttle
    motors->output();
    hal.scheduler->delay(3000);
    
    gcs().send_text(MAV_SEVERITY_INFO, "ESC calibration complete");
}

// Individual motor testing
void test_motors() {
    AP_Motors *motors = AP_Motors::get_singleton();
    if (motors == nullptr) return;
    
    // Safety check
    char error_msg[100];
    if (!motors->motor_test_checks(sizeof(error_msg), error_msg)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Motor test unsafe: %s", error_msg);
        return;
    }
    
    const int16_t test_pwm = 1200; // Safe test PWM value
    const uint8_t num_motors = 4;  // Quad configuration
    
    gcs().send_text(MAV_SEVERITY_INFO, "Testing motors individually...");
    
    // Test each motor in sequence
    for (uint8_t i = 1; i <= num_motors; i++) {
        gcs().send_text(MAV_SEVERITY_INFO, "Testing motor %d", i);
        
        // Spin motor for 2 seconds
        for (int j = 0; j < 200; j++) {
            motors->output_test_seq(i, test_pwm);
            hal.scheduler->delay(10);
        }
        
        // Stop motor and pause
        motors->output_test_seq(i, motors->get_pwm_output_min());
        hal.scheduler->delay(1000);
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Motor test complete");
}
```

### Thrust and Performance Monitoring

```cpp
// Monitor motor performance and limits
void monitor_motor_performance() {
    AP_MotorsMulticopter *motors = static_cast<AP_MotorsMulticopter*>(AP_Motors::get_singleton());
    if (motors == nullptr) return;
    
    // Check motor limits
    if (motors->limit.throttle_upper) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Upper throttle limit reached");
    }
    if (motors->limit.throttle_lower) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Lower throttle limit reached");  
    }
    if (motors->limit.roll || motors->limit.pitch) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Roll/pitch control limit reached");
    }
    if (motors->limit.yaw) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Yaw control limit reached");
    }
    
    // Monitor thrust values
    float max_thrust = motors->get_throttle_thrust_max();
    float hover_thrust = motors->get_throttle_hover();
    
    if (max_thrust < 0.8f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Limited thrust available: %.1f%%", max_thrust * 100);
    }
    
    // Check individual motor outputs
    for (uint8_t i = 0; i < 4; i++) {
        float motor_thrust;
        if (motors->get_thrust(i, motor_thrust)) {
            if (motor_thrust > 0.9f) {
                gcs().send_text(MAV_SEVERITY_WARNING, "Motor %d near saturation: %.1f%%", i+1, motor_thrust * 100);
            }
        }
    }
    
    // Monitor spool state
    switch (motors->get_spool_state()) {
        case AP_Motors::SpoolState::SHUT_DOWN:
            // Normal when disarmed
            break;
        case AP_Motors::SpoolState::GROUND_IDLE:
            if (motors->get_desired_spool_state() == AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED) {
                gcs().send_text(MAV_SEVERITY_INFO, "Motors spooling up...");
            }
            break;
        case AP_Motors::SpoolState::SPOOLING_UP:
            gcs().send_text(MAV_SEVERITY_INFO, "Spool up in progress...");
            break;
        case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
            // Normal flight state
            break;
        case AP_Motors::SpoolState::SPOOLING_DOWN:
            gcs().send_text(MAV_SEVERITY_INFO, "Motors spooling down...");
            break;
    }
}
```

### Parameter Configuration Example

```cpp
// Configure motor parameters for racing quad
void setup_racing_parameters() {
    AP_MotorsMulticopter *motors = static_cast<AP_MotorsMulticopter*>(AP_Motors::get_singleton());
    if (motors == nullptr) return;
    
    // Set high-performance PWM type
    motors->_pwm_type.set(static_cast<float>(AP_Motors::PWMType::DSHOT600));
    
    // Configure PWM range for DShot (values ignored but set for completeness)
    motors->_pwm_min.set(1000);
    motors->_pwm_max.set(2000);
    
    // Set aggressive thrust curve for racing response
    motors->thr_lin.curve_expo.set(0.8f); // More aggressive curve
    
    // Configure motor spin range for quick response
    motors->thr_lin.spin_min.set(0.12f); // Slightly higher minimum
    motors->thr_lin.spin_max.set(0.98f); // Use nearly full range
    motors->_spin_arm.set(0.08f);        // Lower armed spin for longer battery life
    
    // Set fast spool times for racing
    motors->_spool_up_time.set(0.25f);   // Fast spool up (0.25s)
    motors->_spool_down_time.set(0.25f); // Fast spool down
    motors->_safe_time.set(0.5f);        // Reduced safety time
    
    // Configure yaw authority for racing maneuvers
    motors->_yaw_headroom.set(150);      // Reduced headroom for more power
    
    // Set battery compensation for racing batteries
    motors->thr_lin.batt_voltage_max.set(16.8f); // 4S LiPo max voltage  
    motors->thr_lin.batt_voltage_min.set(13.2f); // 4S LiPo min voltage
    motors->_batt_current_max.set(80.0f);        // High current limit
    motors->_batt_current_time_constant.set(2.0f); // Fast current response
    
    // Disable hover learning for racing (use manual tuning)
    motors->_throttle_hover_learn.set(0); // Disabled
    motors->_throttle_hover.set(0.25f);   // Manual hover point
    
    gcs().send_text(MAV_SEVERITY_INFO, "Racing parameters configured");
}

// Save parameters to persistent storage
void save_motor_parameters() {
    AP_MotorsMulticopter *motors = static_cast<AP_MotorsMulticopter*>(AP_Motors::get_singleton());
    if (motors == nullptr) return;
    
    // Save all motor parameters
    motors->_pwm_type.save();
    motors->_pwm_min.save();
    motors->_pwm_max.save();
    motors->thr_lin.curve_expo.save();
    motors->thr_lin.spin_min.save();
    motors->thr_lin.spin_max.save();
    motors->_spin_arm.save();
    motors->_spool_up_time.save();
    motors->_safe_time.save();
    motors->_yaw_headroom.save();
    motors->_throttle_hover.save();
    motors->_throttle_hover_learn.save();
    motors->thr_lin.batt_voltage_max.save();
    motors->thr_lin.batt_voltage_min.save();
    motors->_batt_current_max.save();
    motors->_batt_current_time_constant.save();
    
    gcs().send_text(MAV_SEVERITY_INFO, "Motor parameters saved to EEPROM");
}
```

---

## Summary

The AP_Motors base classes provide a comprehensive foundation for motor control in ArduPilot, offering:

- **Unified Interface**: Consistent API across all vehicle types through inheritance and polymorphism
- **Safety First Design**: Comprehensive arming checks, spool state management, and emergency procedures  
- **Performance Optimization**: Thrust linearization, battery compensation, and high-rate PWM protocols
- **Flexibility**: Support for diverse motor configurations, ESC types, and vehicle frames
- **Reliability**: Robust parameter management, fault tolerance, and extensive validation

These base classes serve as the foundation for specialized implementations including:
- AP_MotorsMatrix (standard multicopters)
- AP_MotorsHeli (traditional helicopters)  
- AP_MotorsTri (tricopters)
- AP_MotorsSingle (single motor + control surfaces)
- AP_MotorsCoax (coaxial helicopters)

For implementation-specific details, refer to the individual motor class documentation.

---

**References**:
- Source: `libraries/AP_Motors/AP_Motors_Class.h` - Base class interface definitions
- Source: `libraries/AP_Motors/AP_Motors_Class.cpp` - Core functionality implementation
- Source: `libraries/AP_Motors/AP_MotorsMulticopter.h` - Multicopter class interface  
- Source: `libraries/AP_Motors/AP_MotorsMulticopter.cpp` - Multicopter implementation
- Related: `libraries/AP_Motors/AP_Motors_Thrust_Linearization.h` - Thrust curve handling
- Related: `libraries/SRV_Channel/SRV_Channel.h` - Servo output abstraction