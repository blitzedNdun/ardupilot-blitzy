# Specialized Motor API Reference

This document provides comprehensive API documentation for ArduPilot's specialized motor control implementations, designed for unique vehicle configurations requiring custom mixing algorithms and control methodologies.

## Overview

The specialized motor classes extend the base AP_MotorsMulticopter functionality to support advanced vehicle configurations including coaxial multicopters, single rotor vehicles, tricopters, VTOL tailsitters, and six degree of freedom underwater vehicles. Each implementation provides vehicle-specific mixing algorithms optimized for their unique thrust and control characteristics.

## Class Hierarchy

```
AP_MotorsMulticopter
├── AP_MotorsCoax       (Coaxial multicopters)
├── AP_MotorsSingle     (Single rotor coaxial)
├── AP_MotorsTri        (Tricopters)
├── AP_MotorsTailsitter (VTOL tailsitters)
└── AP_Motors6DOF       (Six degree of freedom)
```

---

## AP_MotorsCoax

### Overview
Motor and servo control class for coaxial helicopters with two counter-rotating main rotors and four control flaps for roll and pitch authority.

**Source:** `libraries/AP_Motors/AP_MotorsCoax.h`, `libraries/AP_Motors/AP_MotorsCoax.cpp`

### Description
Implements motor mixing for coaxial multicopter configurations featuring dual counter-rotating main rotors for lift and yaw control, combined with four control flaps positioned around the vehicle for roll and pitch control. This configuration provides excellent yaw authority through differential thrust between the upper and lower rotors.

### Constructor

```cpp
/**
 * @brief Constructor for coaxial motor controller
 * 
 * @param[in] speed_hz Update frequency for motor outputs in Hz
 *                     Default: AP_MOTORS_SPEED_DEFAULT (400Hz)
 * 
 * @note Initializes coaxial motor configuration with default parameters
 */
AP_MotorsCoax(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Public Methods

#### init()
```cpp
/**
 * @brief Initialize coaxial motor configuration
 * 
 * @details Sets up 6 output channels for 4 control flaps and 2 main rotors.
 *          Configures actuator scaling for flap servos and enables main ESCs
 *          for calibration. Sets MAVLink vehicle type to MAV_TYPE_COAXIAL.
 * 
 * @param[in] frame_class Motor frame classification (must be MOTOR_FRAME_COAX)
 * @param[in] frame_type  Motor frame type variant
 * 
 * @note Sets up channels CH_1-CH_6 for flaps and main rotors
 * @note Servo input range: ±4500 (AP_MOTORS_COAX_SERVO_INPUT_RANGE)
 */
void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### set_frame_class_and_type()
```cpp
/**
 * @brief Configure frame class and type for coaxial vehicle
 * 
 * @param[in] frame_class Motor frame classification
 * @param[in] frame_type  Motor frame type variant
 * 
 * @note Only accepts MOTOR_FRAME_COAX frame class
 */
void set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### set_update_rate()
```cpp
/**
 * @brief Set PWM update rate for main rotors
 * 
 * @details Configures update frequency for main rotor ESCs (MOT_5, MOT_6).
 *          Control flaps operate at servo update rates.
 * 
 * @param[in] speed_hz Update frequency in Hz
 * 
 * @note Only main rotors use the specified update rate
 * @note Flap servos use standard servo rates (125-250Hz)
 */
void set_update_rate(uint16_t speed_hz) override;
```

#### output_to_motors()
```cpp
/**
 * @brief Output motor commands based on current spool state
 * 
 * @details Manages output for different operational states:
 *          - SHUT_DOWN: Minimum values with radio passthrough for flaps
 *          - GROUND_IDLE: Spin-up sequence with proportional outputs
 *          - Active states: Full thrust and flap control authority
 * 
 * @note Flap outputs scaled by AP_MOTORS_COAX_SERVO_INPUT_RANGE
 * @note Main rotor thrust calculated from _thrust_yt_ccw and _thrust_yt_cw
 */
virtual void output_to_motors() override;
```

#### get_motor_mask()
```cpp
/**
 * @brief Get bitmask of active motor outputs
 * 
 * @return uint32_t Bitmask indicating which outputs are used for motors/servos
 * 
 * @note Returns mask for MOT_5 and MOT_6 (main rotors)
 * @note Includes parent class mask for additional channels
 */
uint32_t get_motor_mask() override;
```

### Protected Methods

#### output_armed_stabilizing()
```cpp
/**
 * @brief Calculate control outputs for armed stabilizing flight
 * 
 * @details Implements complex mixing algorithm for coaxial configuration:
 *          - Applies voltage and air pressure compensation
 *          - Calculates roll/pitch/yaw thrust demands
 *          - Manages control authority limits and throttle constraints
 *          - Distributes yaw control between counter-rotating rotors
 *          - Computes flap deflections based on thrust availability
 * 
 * @note Uses force-proportional flap control: torque ∝ angle × airflow²
 * @note Differential thrust for yaw: CCW = thrust + 0.5×yaw, CW = thrust - 0.5×yaw
 * @warning Modifying mixing parameters can affect vehicle stability
 */
void output_armed_stabilizing() override;
```

### Configuration Constants

| Constant | Value | Description |
|----------|-------|-------------|
| `AP_MOTORS_COAX_POSITIVE` | 1 | Positive feedback direction |
| `AP_MOTORS_COAX_NEGATIVE` | -1 | Negative feedback direction |
| `NUM_ACTUATORS` | 4 | Number of control surface actuators |
| `AP_MOTORS_COAX_SERVO_INPUT_RANGE` | 4500 | Maximum servo deflection range |

### Motor/Servo Assignment

| Channel | Function | Type | Description |
|---------|----------|------|-------------|
| MOT_1 | Right flap | Servo | Roll control (positive roll input) |
| MOT_2 | Front flap | Servo | Pitch control (positive pitch input) |
| MOT_3 | Left flap | Servo | Roll control (negative roll input) |
| MOT_4 | Rear flap | Servo | Pitch control (negative pitch input) |
| MOT_5 | Lower rotor | ESC | Counter-clockwise rotation |
| MOT_6 | Upper rotor | ESC | Clockwise rotation |

---

## AP_MotorsSingle

### Overview
Motor control class for single rotor coaxial vehicles with one main rotor and four control surfaces for attitude control.

**Source:** `libraries/AP_Motors/AP_MotorsSingle.h`, `libraries/AP_Motors/AP_MotorsSingle.cpp`

### Description
Implements control for singlecopter configurations featuring one main rotor for lift and four controllable flaps or control surfaces positioned around the vehicle for roll, pitch, and yaw control. This design provides efficient lift with mechanical complexity similar to traditional helicopters.

### Constructor

```cpp
/**
 * @brief Constructor for single rotor motor controller
 * 
 * @param[in] speed_hz Update frequency for motor outputs in Hz
 *                     Default: AP_MOTORS_SPEED_DEFAULT (400Hz)
 */
AP_MotorsSingle(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Public Methods

#### init()
```cpp
/**
 * @brief Initialize single rotor motor configuration
 * 
 * @details Sets up motor and servo channels for single rotor vehicle.
 *          Configures main rotor ESC and four control surface servos.
 * 
 * @param[in] frame_class Motor frame classification (must be MOTOR_FRAME_SINGLE)
 * @param[in] frame_type  Motor frame type variant
 * 
 * @note Servo input range: ±4500 (AP_MOTORS_SINGLE_SERVO_INPUT_RANGE)
 */
void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### set_update_rate()
```cpp
/**
 * @brief Set PWM update rate for main rotor
 * 
 * @details Configures update frequency for main rotor ESC while maintaining
 *          appropriate servo rates for control surfaces.
 * 
 * @param[in] speed_hz Update frequency in Hz
 * 
 * @note Control surfaces operate at servo-appropriate rates
 * @note Digital servos: 250Hz, Analog servos: 125Hz
 */
void set_update_rate(uint16_t speed_hz) override;
```

### Configuration Constants

| Constant | Value | Description |
|----------|-------|-------------|
| `AP_MOTORS_SINGLE_SPEED_DIGITAL_SERVOS` | 250 | Update rate for digital servos |
| `AP_MOTORS_SINGLE_SPEED_ANALOG_SERVOS` | 125 | Update rate for analog servos |
| `AP_MOTORS_SINGLE_SERVO_INPUT_RANGE` | 4500 | Maximum servo deflection range |

---

## AP_MotorsTri

### Overview
Motor control class for tricopter configurations with three fixed motors and one tail servo for yaw control.

**Source:** `libraries/AP_Motors/AP_MotorsTri.h`, `libraries/AP_Motors/AP_MotorsTri.cpp`

### Description
Implements motor mixing for tricopter configurations featuring three fixed motors in a triangular arrangement with a pivoting tail motor controlled by a servo for yaw authority. This configuration provides excellent efficiency and maneuverability with simplified mechanical design.

### Constructor

```cpp
/**
 * @brief Constructor for tricopter motor controller
 * 
 * @param[in] speed_hz Update frequency for motor outputs in Hz
 *                     Default: AP_MOTORS_SPEED_DEFAULT (400Hz)
 */
AP_MotorsTri(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Public Methods

#### init()
```cpp
/**
 * @brief Initialize tricopter motor configuration
 * 
 * @details Sets up three main motors (MOT_1, MOT_2, MOT_4) and tail servo
 *          on channel 7. Enables ESC calibration for all motors and configures
 *          tail servo angle limits. Checks for reverse tricopter configuration.
 * 
 * @param[in] frame_class Motor frame classification (must be MOTOR_FRAME_TRI)
 * @param[in] frame_type  Motor frame type (standard or pitch-reversed)
 * 
 * @note Tail servo uses channel 7 (AP_MOTORS_CH_TRI_YAW)
 * @note Supports MOTOR_FRAME_TYPE_PLUSREV for reverse pitch configuration
 */
void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### set_frame_class_and_type()
```cpp
/**
 * @brief Configure frame class and type for tricopter
 * 
 * @param[in] frame_class Motor frame classification
 * @param[in] frame_type  Motor frame type (affects pitch direction)
 * 
 * @note MOTOR_FRAME_TYPE_PLUSREV enables reverse pitch configuration
 * @note Requires tail servo to be assigned to function for successful init
 */
void set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### get_roll_factor()
```cpp
/**
 * @brief Get roll control factor for specified motor
 * 
 * @details Used by tilt rotors and tail sitters using copter motors
 *          for forward flight control authority calculation.
 * 
 * @param[in] i Motor index
 * @return float Roll control factor for the specified motor
 * 
 * @note Used for VTOL transition and forward flight control
 */
float get_roll_factor(uint8_t i) override;
```

#### output_motor_mask()
```cpp
/**
 * @brief Output thrust to motors matching specified mask
 * 
 * @details Used for tiltrotor motors in forward flight with differential
 *          thrust for yaw control. Enables mixed-mode flight operations.
 * 
 * @param[in] thrust    Thrust level in range 0 to 1
 * @param[in] mask      Bitmask of motors to control
 * @param[in] rudder_dt Differential thrust for yaw (0 to 1)
 * 
 * @note Primarily used for VTOL aircraft in forward flight mode
 */
void output_motor_mask(float thrust, uint32_t mask, float rudder_dt) override;
```

#### arming_checks()
```cpp
/**
 * @brief Perform pre-arm safety checks for tricopter
 * 
 * @details Validates tail servo assignment and motor configuration
 *          before allowing vehicle arming.
 * 
 * @param[in]  buflen Buffer length for error messages
 * @param[out] buffer Error message buffer
 * @return bool True if all checks pass, false otherwise
 * 
 * @note Checks for proper tail servo configuration on channel 7
 */
bool arming_checks(size_t buflen, char *buffer) const override;
```

### Protected Methods

#### output_armed_stabilizing()
```cpp
/**
 * @brief Calculate motor outputs for armed stabilizing flight
 * 
 * @details Implements tricopter-specific mixing algorithm:
 *          - Calculates thrust for three fixed motors
 *          - Determines tail servo angle for yaw control
 *          - Manages motor limits and thrust distribution
 *          - Handles pitch reversal for alternate configurations
 * 
 * @note Front motors (MOT_1, MOT_2) provide roll and pitch control
 * @note Rear motor (MOT_4) with servo provides yaw control
 * @warning Tail servo angle limits prevent mechanical binding
 */
void output_armed_stabilizing() override;
```

#### thrust_compensation()
```cpp
/**
 * @brief Apply vehicle-supplied thrust compensation
 * 
 * @details Calls vehicle-specific thrust compensation if configured,
 *          typically used for atmospheric pressure or temperature effects.
 * 
 * @note Override point for vehicle-specific compensation algorithms
 */
void thrust_compensation(void) override;
```

### Configuration Constants

| Constant | Value | Description |
|----------|-------|-------------|
| `AP_MOTORS_CH_TRI_YAW` | CH_7 | Tail servo channel assignment |
| `AP_MOTORS_TRI_SERVO_RANGE_DEG_MIN` | 5 | Minimum servo angle movement (degrees) |
| `AP_MOTORS_TRI_SERVO_RANGE_DEG_MAX` | 80 | Maximum servo angle movement (degrees) |

### Motor Assignment

| Motor | Position | Function |
|-------|----------|----------|
| MOT_1 | Front Right | Roll and pitch control |
| MOT_2 | Front Left | Roll and pitch control |
| MOT_4 | Rear | Primary lift with servo-controlled yaw |
| Servo 7 | Tail | Yaw control through motor pivoting |

---

## AP_MotorsTailsitter

### Overview
Motor control class for tailsitter VTOL aircraft and bicopter configurations with tilt capability.

**Source:** `libraries/AP_Motors/AP_MotorsTailsitter.h`, `libraries/AP_Motors/AP_MotorsTailsitter.cpp`

### Description
Implements motor control for tailsitter VTOL configurations that can operate in both vertical (hover) and horizontal (forward flight) orientations. Supports both fixed motor bicopters and tilting motor variants for efficient multi-mode operation.

### Constructor

```cpp
/**
 * @brief Constructor for tailsitter motor controller
 * 
 * @param[in] speed_hz Update frequency for motor outputs in Hz
 *                     Default: AP_MOTORS_SPEED_DEFAULT (400Hz)
 */
AP_MotorsTailsitter(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Public Methods

#### init()
```cpp
/**
 * @brief Initialize tailsitter motor configuration
 * 
 * @details Sets up motor configuration for tailsitter VTOL aircraft.
 *          Detects differential thrust capability and configures
 *          appropriate motor mixing algorithms.
 * 
 * @param[in] frame_class Motor frame classification
 * @param[in] frame_type  Motor frame type variant
 * 
 * @note Automatically detects available differential thrust
 * @note Configures for both hover and forward flight modes
 */
void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### set_min_throttle()
```cpp
/**
 * @brief Set minimum throttle for disk loading calculations
 * 
 * @details Used by tailsitters implementing disk loading theory for
 *          minimum outflow velocity limits during hover operations.
 * 
 * @param[in] val Minimum throttle value (0.0 to 1.0)
 * 
 * @note Prevents excessive disk loading during low-speed hover
 * @note Improves efficiency in hover mode operations
 */
void set_min_throttle(float val);
```

#### get_motor_mask()
```cpp
/**
 * @brief Get bitmask of active motor outputs
 * 
 * @details Returns bitmask indicating which outputs are being used
 *          for motors, servos, or tilt mechanisms.
 * 
 * @return uint32_t Bitmask of active motor/servo outputs
 * 
 * @note Includes both thrust and tilt control outputs
 */
uint32_t get_motor_mask() override;
```

### Protected Methods

#### output_armed_stabilizing()
```cpp
/**
 * @brief Calculate motor outputs for armed stabilizing flight
 * 
 * @details Implements tailsitter-specific control mixing:
 *          - Calculates individual motor thrust values
 *          - Determines tilt angles for vectored thrust
 *          - Manages transition between hover and forward flight
 *          - Applies differential thrust for yaw control
 * 
 * @note Supports both fixed and tilting motor configurations
 * @note Optimizes thrust distribution for current flight mode
 * @warning Tilt limits prevent mechanical damage during transitions
 */
void output_armed_stabilizing() override;
```

### Motor Configuration Variables

| Variable | Type | Description |
|----------|------|-------------|
| `_throttle` | float | Overall throttle command (0.0 to 1.0) |
| `_tilt_left` | float | Left motor tilt angle (-1.0 to 1.0) |
| `_tilt_right` | float | Right motor tilt angle (-1.0 to 1.0) |
| `_thrust_left` | float | Left motor thrust (0.0 to 1.0) |
| `_thrust_right` | float | Right motor thrust (0.0 to 1.0) |
| `_has_diff_thrust` | bool | Differential thrust capability flag |

---

## AP_Motors6DOF

### Overview
Motor control class for ROV and submarine applications with six degree of freedom thrust vectoring capability.

**Source:** `libraries/AP_Motors/AP_Motors6DOF.h`, `libraries/AP_Motors/AP_Motors6DOF.cpp`

### Description
Implements comprehensive six degree of freedom motor control for underwater vehicles and ROVs. Provides independent control over surge, sway, heave, roll, pitch, and yaw movements through configurable thruster arrangements and advanced mixing algorithms.

### Constructor

```cpp
/**
 * @brief Constructor for 6DOF motor controller
 * 
 * @param[in] speed_hz Update frequency for motor outputs in Hz
 *                     Default: AP_MOTORS_SPEED_DEFAULT (400Hz)
 * 
 * @note Initializes parameter system and 6DOF-specific configurations
 */
AP_Motors6DOF(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);
```

### Frame Types

```cpp
/**
 * @brief Supported frame configurations for 6DOF vehicles
 */
typedef enum {
    SUB_FRAME_BLUEROV1,           ///< BlueROV1 configuration
    SUB_FRAME_VECTORED,           ///< Vectored thrust configuration  
    SUB_FRAME_VECTORED_6DOF,      ///< Full 6DOF vectored thrust
    SUB_FRAME_VECTORED_6DOF_90DEG,///< 90-degree rotated 6DOF
    SUB_FRAME_SIMPLEROV_3,        ///< Simple 3-thruster ROV
    SUB_FRAME_SIMPLEROV_4,        ///< Simple 4-thruster ROV
    SUB_FRAME_SIMPLEROV_5,        ///< Simple 5-thruster ROV
    SUB_FRAME_CUSTOM              ///< Custom configuration
} sub_frame_t;
```

### Public Methods

#### setup_motors()
```cpp
/**
 * @brief Configure motor layout for specified frame type
 * 
 * @details Sets up thruster positions, orientations, and mixing factors
 *          for the specified ROV frame configuration. Calculates optimal
 *          thrust distribution matrices for 6DOF control.
 * 
 * @param[in] frame_class Motor frame classification
 * @param[in] frame_type  Specific ROV frame configuration
 * 
 * @note Automatically configures thruster mixing for selected frame
 * @note Supports both predefined and custom frame configurations
 */
void setup_motors(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

#### calc_thrust_to_pwm()
```cpp
/**
 * @brief Convert thrust demand to PWM output value
 * 
 * @details Maps thrust input range (-1.0 to 1.0) to PWM output range
 *          (1100µs to 1900µs) with appropriate deadband and scaling.
 * 
 * @param[in] thrust_in Thrust demand (-1.0 to 1.0, bidirectional)
 * @return int16_t PWM value in microseconds (1100-1900)
 * 
 * @note Handles bidirectional thrust for ROV applications
 * @note Includes deadband compensation for ESC characteristics
 */
int16_t calc_thrust_to_pwm(float thrust_in) const;
```

#### get_motor_angular_factors()
```cpp
/**
 * @brief Get angular control factors for specified motor
 * 
 * @details Returns roll, pitch, and yaw contribution factors for the
 *          specified motor, used in control allocation algorithms.
 * 
 * @param[in] motor_number Motor index (0-based)
 * @return Vector3f Angular control factors (roll, pitch, yaw)
 * 
 * @note Used for control allocation and authority analysis
 * @note Factors represent moment arm effectiveness
 */
Vector3f get_motor_angular_factors(int motor_number);
```

#### motor_is_enabled()
```cpp
/**
 * @brief Check if specified motor is enabled
 * 
 * @param[in] motor_number Motor index to check
 * @return bool True if motor is enabled and configured
 * 
 * @note Considers both configuration and fault states
 */
bool motor_is_enabled(int motor_number);
```

#### set_reversed()
```cpp
/**
 * @brief Set motor rotation direction
 * 
 * @details Configures motor rotation direction without changing wiring.
 *          Useful for correcting thruster orientation during setup.
 * 
 * @param[in] motor_number Motor index to configure
 * @param[in] reversed     True for reversed rotation
 * @return bool True if successfully configured
 * 
 * @note Updates persistent parameter storage
 * @note Takes effect immediately for testing
 */
bool set_reversed(int motor_number, bool reversed);
```

#### set_max_throttle()
```cpp
/**
 * @brief Set maximum throttle limit
 * 
 * @details Limits maximum thrust output for power management or
 *          safety considerations in underwater operations.
 * 
 * @param[in] max_throttle Maximum throttle (0.0 to 1.0)
 * 
 * @note Useful for battery life management in ROV operations
 */
void set_max_throttle(float max_throttle);
```

### Protected Methods

#### add_motor_raw_6dof()
```cpp
/**
 * @brief Add motor with 6DOF mixing factors
 * 
 * @details Configures individual motor with complete 6DOF control factors
 *          including linear and angular contributions.
 * 
 * @param[in] motor_num    Motor number (0-based index)
 * @param[in] roll_fac     Roll moment contribution factor
 * @param[in] pitch_fac    Pitch moment contribution factor  
 * @param[in] yaw_fac      Yaw moment contribution factor
 * @param[in] climb_fac    Vertical thrust contribution factor
 * @param[in] forward_fac  Forward thrust contribution factor
 * @param[in] lat_fac      Lateral thrust contribution factor
 * @param[in] testing_order Motor test sequence order
 * 
 * @note Override of MotorsMatrix method for 6DOF capability
 * @note Factors represent thrust vector components in body frame
 */
void add_motor_raw_6dof(int8_t motor_num, float roll_fac, float pitch_fac, 
                       float yaw_fac, float climb_fac, float forward_fac, 
                       float lat_fac, uint8_t testing_order);
```

#### output_armed_stabilizing()
```cpp
/**
 * @brief Calculate 6DOF motor outputs for stabilizing flight
 * 
 * @details Implements comprehensive 6DOF control allocation:
 *          - Processes surge, sway, heave commands
 *          - Calculates roll, pitch, yaw moments
 *          - Solves motor mixing matrix for optimal thrust distribution
 *          - Applies motor direction and current limiting
 * 
 * @note Uses matrix inversion for optimal control allocation
 * @note Handles over-actuated and under-actuated configurations
 * @warning Current limiting protects against motor overload
 */
void output_armed_stabilizing() override;
```

#### output_armed_stabilizing_vectored()
```cpp
/**
 * @brief Calculate outputs for vectored thrust configurations
 * 
 * @details Specialized mixing for vectored thrust ROVs with tilting
 *          thrusters or complex thruster arrangements.
 * 
 * @note Optimized for specific vectored thrust geometries
 */
void output_armed_stabilizing_vectored();
```

#### output_armed_stabilizing_vectored_6dof()
```cpp
/**
 * @brief Calculate outputs for full 6DOF vectored configurations
 * 
 * @details Advanced control allocation for complete 6DOF authority
 *          with vectored thrust capability in all axes.
 * 
 * @note Provides maximum maneuverability for complex operations
 */
void output_armed_stabilizing_vectored_6dof();
```

### Configuration Parameters

| Parameter | Type | Description | Range |
|-----------|------|-------------|-------|
| `MOT_n_DIRECTION` | AP_Int8 | Motor rotation direction | -1 (reverse), 1 (normal) |
| `MOT_FV_CPLNG_K` | AP_Float | Forward/vertical coupling factor | 0.0 to 1.5 |

### 6DOF Control Axes

| Axis | Movement | Control Method |
|------|----------|----------------|
| **Surge** | Forward/Backward | Longitudinal thrusters or vectoring |
| **Sway** | Left/Right | Lateral thrusters or vectoring |
| **Heave** | Up/Down | Vertical thrusters |
| **Roll** | Bank rotation | Differential vertical thrust |
| **Pitch** | Nose up/down | Differential longitudinal thrust |
| **Yaw** | Heading rotation | Differential lateral thrust |

---

## Integration Examples

### Typical Usage Patterns

#### Coaxial Helicopter Setup
```cpp
// Initialize coaxial motor configuration
AP_MotorsCoax motors;
motors.init(MOTOR_FRAME_COAX, MOTOR_FRAME_TYPE_PLUS);
motors.set_update_rate(490); // High-rate ESC update
motors.armed(true);

// Control outputs will be:
// MOT_1-4: Flap servos for roll/pitch control  
// MOT_5-6: Counter-rotating main rotors for lift/yaw
```

#### Tricopter Configuration
```cpp
// Setup tricopter with tail servo
AP_MotorsTri motors;
motors.init(MOTOR_FRAME_TRI, MOTOR_FRAME_TYPE_PLUS);

// Verify tail servo assignment
char buffer[100];
if (!motors.arming_checks(sizeof(buffer), buffer)) {
    // Handle configuration error
    gcs().send_text(MAV_SEVERITY_ERROR, "Tricopter: %s", buffer);
}
```

#### 6DOF ROV Setup
```cpp
// Configure BlueROV1 frame
AP_Motors6DOF motors;
motors.setup_motors(MOTOR_FRAME_6DOF, SUB_FRAME_BLUEROV1);
motors.set_max_throttle(0.8f); // Limit for battery life

// Enable motor direction configuration
for (int i = 0; i < 8; i++) {
    bool reversed = (motor_direction_config >> i) & 1;
    motors.set_reversed(i, reversed);
}
```

### Performance Considerations

#### Update Rates
- **Main rotors/props**: 50-490Hz for ESCs
- **Control surfaces**: 50-250Hz for servos  
- **6DOF thrusters**: 50-200Hz for bidirectional ESCs

#### Control Authority Limits
- Coaxial: ±4500 servo range for control surfaces
- Tricopter: 5-80° tail servo angle limits
- 6DOF: Thrust saturation handling in all axes

#### Safety Features
- Pre-arm checks for servo assignments
- Motor mask validation for output conflicts
- Current limiting for battery protection (6DOF)
- Thrust authority monitoring and limiting

## See Also

- [Base Classes API Reference](base_classes.md) - Core motor control classes
- [Motor API Index](index.md) - Complete AP_Motors documentation
- Vehicle-specific documentation for configuration examples
- Parameter documentation for tuning guidance

---

**Note:** This documentation covers the specialized motor control implementations for advanced vehicle configurations. All classes inherit safety features and basic functionality from the AP_MotorsMulticopter base class while providing vehicle-specific mixing algorithms and control methodologies optimized for their unique thrust and control characteristics.