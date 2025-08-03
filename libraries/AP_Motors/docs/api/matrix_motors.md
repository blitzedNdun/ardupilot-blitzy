# Matrix Motor Control API Reference

This document provides comprehensive API documentation for ArduPilot's matrix-based motor control implementations, including the core AP_MotorsMatrix mixing engine, scripting-enabled 6DOF control, and dynamic configuration support.

## Overview

The matrix motor control system provides advanced multirotor control through mathematical mixing algorithms that combine roll, pitch, yaw, and throttle commands into individual motor outputs. The system supports standard multirotor configurations as well as advanced 6DOF thrust vectoring and runtime reconfigurable geometries.

### Key Components

- **AP_MotorsMatrix**: Core matrix-based mixing engine for standard multirotor configurations
- **AP_MotorsMatrix_6DoF_Scripting**: Advanced 6DOF control with thrust vectoring capabilities
- **AP_MotorsMatrix_Scripting_Dynamic**: Runtime reconfigurable motor geometry system

## AP_MotorsMatrix Class

### Class Overview

```cpp
/**
 * @brief Matrix-based motor control class for multirotor vehicles
 * 
 * @details Implements sophisticated motor mixing algorithms using mathematical 
 *          matrices to combine roll, pitch, yaw, and throttle commands into 
 *          individual motor outputs. Supports standard multirotor configurations
 *          including quad, hexa, octa, deca, and dodecahexa layouts.
 * 
 * The class uses a singleton pattern to ensure single instance operation and
 * provides both static configuration for standard frames and dynamic scripting
 * support for custom geometries.
 * 
 * @note This class must be used as a singleton - only one instance allowed
 * @warning Motor factor calculations must be normalized to prevent saturation
 */
class AP_MotorsMatrix : public AP_MotorsMulticopter
```

### Constructor and Singleton Management

```cpp
/**
 * @brief Constructor for AP_MotorsMatrix
 * 
 * @details Creates a new matrix motor controller instance with specified update rate.
 *          Enforces singleton pattern by panicking if multiple instances are created.
 * 
 * @param[in] speed_hz Motor update rate in Hz (default: AP_MOTORS_SPEED_DEFAULT)
 * 
 * @note Only one instance of this class may exist at any time
 * @warning System will panic if multiple instances are created
 */
AP_MotorsMatrix(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT);

/**
 * @brief Get singleton instance of AP_MotorsMatrix
 * 
 * @details Returns pointer to the single instance of the motor matrix controller.
 *          Used throughout the system to access motor control functionality.
 * 
 * @return Pointer to singleton instance, or nullptr if not instantiated
 * 
 * @note Instance must be created before calling this method
 */
static AP_MotorsMatrix *get_singleton();
```

### Initialization Methods

```cpp
/**
 * @brief Initialize motor matrix for specified frame configuration
 * 
 * @details Sets up motor mixing matrix based on predefined frame class and type.
 *          Automatically configures motor positions, mixing factors, and test sequences
 *          for standard multirotor configurations.
 * 
 * @param[in] frame_class Vehicle frame class (QUAD, HEXA, OCTA, etc.)
 * @param[in] frame_type Frame geometry type (PLUS, X, V, etc.)
 * 
 * @note Must be called before motor operations can begin
 * @warning Will not initialize if frame_class is MOTOR_FRAME_SCRIPTING_MATRIX
 */
virtual void init(motor_frame_class frame_class, motor_frame_type frame_type) override;

#if AP_SCRIPTING_ENABLED
/**
 * @brief Initialize motor matrix from scripting environment
 * 
 * @details Specialized initialization for script-defined motor configurations.
 *          Validates that the expected number of motors have been properly
 *          configured through scripting calls before marking as initialized.
 * 
 * @param[in] expected_num_motors Expected number of motors to validate
 * 
 * @return true if initialization successful, false if motor count mismatch
 * 
 * @note Only works with MOTOR_FRAME_SCRIPTING_MATRIX frame class
 * @warning Automatically sets MAV_TYPE based on motor count
 */
virtual bool init(uint8_t expected_num_motors);

/**
 * @brief Set throttle factor for individual motor from scripting
 * 
 * @details Allows runtime modification of individual motor throttle scaling
 *          factors. Used for thrust vectoring and advanced motor control
 *          configurations that require per-motor throttle adjustments.
 * 
 * @param[in] motor_num Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] throttle_factor Throttle scaling factor (typically 0.0 to 1.0)
 * 
 * @return true if factor set successfully, false if invalid parameters
 * 
 * @note Only works with MOTOR_FRAME_SCRIPTING_MATRIX frame class
 * @warning Motor must be previously configured for this to work
 */
bool set_throttle_factor(int8_t motor_num, float throttle_factor);
#endif // AP_SCRIPTING_ENABLED
```

### Motor Configuration Methods

```cpp
/**
 * @brief Add motor with raw mixing factors
 * 
 * @details Configures a motor with explicit roll, pitch, yaw, and throttle 
 *          mixing factors. This is the fundamental method for defining how
 *          each motor contributes to vehicle control axes.
 * 
 * @param[in] motor_num Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] roll_fac Roll mixing factor (-1.0 to 1.0)
 * @param[in] pitch_fac Pitch mixing factor (-1.0 to 1.0)  
 * @param[in] yaw_fac Yaw mixing factor (typically ±1 for prop direction)
 * @param[in] testing_order Sequence number for motor testing (1-based)
 * @param[in] throttle_factor Throttle scaling factor (default: 1.0)
 * 
 * @details Motor factors determine how control inputs affect each motor:
 *          - Roll factor: Motor's contribution to roll control
 *          - Pitch factor: Motor's contribution to pitch control  
 *          - Yaw factor: Motor's contribution to yaw control (±1 for CW/CCW)
 *          - Throttle factor: Motor's contribution to vertical thrust
 * 
 * @note Cannot be called after successful initialization
 * @warning Factors should be normalized to prevent control saturation
 */
void add_motor_raw(int8_t motor_num, float roll_fac, float pitch_fac, 
                   float yaw_fac, uint8_t testing_order, float throttle_factor = 1.0f);

/**
 * @brief Add motor using angle and yaw direction
 * 
 * @details Simplified motor configuration using angular position and propeller
 *          direction. Automatically calculates roll and pitch factors from
 *          the specified angle, assuming symmetrical motor placement.
 * 
 * @param[in] motor_num Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] angle_degrees Motor angle from forward direction (0-360°)
 * @param[in] yaw_factor Yaw contribution (±1 for CW/CCW propeller direction)
 * @param[in] testing_order Sequence number for motor testing (1-based)
 * 
 * @note Roll and pitch factors calculated as cos(angle+90°) and cos(angle) respectively
 * @warning Assumes symmetric motor placement - use add_motor_raw for asymmetric frames
 */
void add_motor(int8_t motor_num, float angle_degrees, float yaw_factor, uint8_t testing_order);

/**
 * @brief Add motor with separate roll and pitch angles  
 * 
 * @details Advanced motor configuration for asymmetrical frames where roll
 *          and pitch contributions differ. Allows independent specification
 *          of roll and pitch angles for complex geometries.
 * 
 * @param[in] motor_num Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] roll_factor_in_degrees Angle for roll contribution calculation
 * @param[in] pitch_factor_in_degrees Angle for pitch contribution calculation  
 * @param[in] yaw_factor Yaw contribution (±1 for CW/CCW propeller direction)
 * @param[in] testing_order Sequence number for motor testing (1-based)
 * 
 * @note Factors calculated as cos(roll_angle+90°) and cos(pitch_angle) respectively
 * @warning Use for asymmetrical frames only - standard frames should use add_motor()
 */
void add_motor(int8_t motor_num, float roll_factor_in_degrees, 
               float pitch_factor_in_degrees, float yaw_factor, uint8_t testing_order);
```

### Motor Management Methods

```cpp
/**
 * @brief Remove motor from configuration
 * 
 * @details Disables specified motor and clears all mixing factors. Used
 *          for motor failure compensation or dynamic reconfiguration.
 * 
 * @param[in] motor_num Motor index to remove (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * 
 * @note Sets all factors to zero and disables motor output
 * @warning Removing motors may affect vehicle stability and control authority
 */
void remove_motor(int8_t motor_num);

/**
 * @brief Add multiple motors from definition array
 * 
 * @details Bulk motor configuration using predefined motor definition structures.
 *          Useful for standard frame configurations and scripting applications.
 * 
 * @param[in] motors Array of MotorDef structures defining motor parameters
 * @param[in] num_motors Number of motors in the array
 * 
 * @note Each MotorDef contains angle_degrees, yaw_factor, and testing_order
 * @warning Array must contain valid motor definitions for all specified motors
 */
void add_motors(const struct MotorDef *motors, uint8_t num_motors);

/**
 * @brief Add multiple motors with raw factors
 * 
 * @details Bulk motor configuration using raw mixing factors. Provides
 *          maximum flexibility for complex motor geometries.
 * 
 * @param[in] motors Array of MotorDefRaw structures with explicit factors
 * @param[in] num_motors Number of motors in the array  
 * 
 * @note Each MotorDefRaw contains roll_fac, pitch_fac, yaw_fac, testing_order
 * @warning Factors should be pre-normalized for optimal performance
 */
void add_motors_raw(const struct MotorDefRaw *motors, uint8_t num_motors);
```

### Control Output Methods

```cpp
/**
 * @brief Output motor commands to hardware
 * 
 * @details Sends computed motor commands to physical motor outputs based on
 *          current spool state and mixing calculations. Handles different
 *          operational modes from shutdown to full flight.
 * 
 * @note Called automatically by the main control loop
 * @warning Do not call directly unless you understand the control flow
 */
virtual void output_to_motors() override;

/**
 * @brief Test individual motor with specified PWM value
 * 
 * @details Outputs a specific PWM value to an individual motor for testing
 *          purposes. Includes motor remapping support and safety checks.
 * 
 * @param[in] motor Motor index to test (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] pwm PWM value to output (typically 1000-2000 microseconds)
 * 
 * @return true if motor output was set, false if failed or unsafe
 * 
 * @note Only works when vehicle is armed
 * @warning Use only during controlled testing - can cause unexpected motion
 */
bool output_test_num(uint8_t motor, int16_t pwm);
```

### Status and Diagnostic Methods

```cpp
/**
 * @brief Get bitmask of enabled motors
 * 
 * @details Returns a bitmask indicating which motor outputs are currently
 *          enabled and being used for motor control. Useful for avoiding
 *          conflicts with servo outputs.
 * 
 * @return Bitmask where bit N set means motor N is enabled
 * 
 * @note Combines with parent class motor mask for complete picture
 * @warning Check this mask before configuring servo outputs on same channels
 */
uint32_t get_motor_mask() override;

/**
 * @brief Get index of failed motor
 * 
 * @details Returns the motor index that has been detected as failed based
 *          on thrust output analysis and performance monitoring.
 * 
 * @return Motor index of failed motor, or undefined if no failure detected
 * 
 * @note Only valid when get_thrust_boost() returns true
 * @warning Motor failure detection requires sufficient flight time for analysis
 */
uint8_t get_lost_motor() const override;

/**
 * @brief Get roll mixing factor for specified motor
 * 
 * @details Returns the roll contribution factor for the specified motor.
 *          Used by tilt rotors and tail sitters for forward flight calculations.
 * 
 * @param[in] i Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * 
 * @return Roll mixing factor for specified motor (-1.0 to 1.0)
 * 
 * @note Useful for external control systems that need motor factor information
 */
float get_roll_factor(uint8_t i) override;

/**
 * @brief Get pitch mixing factor for specified motor
 * 
 * @details Returns the pitch contribution factor for the specified motor.
 *          Used by tilt rotors and tail sitters for forward flight calculations.
 * 
 * @param[in] i Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * 
 * @return Pitch mixing factor for specified motor (-1.0 to 1.0)
 * 
 * @note Useful for external control systems that need motor factor information  
 */
float get_pitch_factor(uint8_t i) override;

/**
 * @brief Get current thrust output for specified motor
 * 
 * @details Returns the combined roll, pitch, yaw, and throttle output value
 *          for the specified motor after mixing calculations.
 * 
 * @param[in] i Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * 
 * @return Combined thrust output value (0.0 to 1.0 range)
 * 
 * @note Used for debugging and external monitoring systems
 * @warning Values are after mixing but before actuator scaling
 */
float get_thrust_rpyt_out(uint8_t i) const;

/**
 * @brief Get all mixing factors for specified motor
 * 
 * @details Retrieves complete mixing factor information for the specified motor
 *          including roll, pitch, yaw, throttle factors and testing order.
 * 
 * @param[in] i Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[out] roll Roll mixing factor
 * @param[out] pitch Pitch mixing factor  
 * @param[out] yaw Yaw mixing factor
 * @param[out] throttle Throttle scaling factor
 * @param[out] testing_order Motor test sequence number
 * 
 * @return true if motor is enabled and factors retrieved, false otherwise
 * 
 * @note Provides complete motor configuration information for external use
 */
bool get_factors(uint8_t i, float &roll, float &pitch, float &yaw, 
                 float &throttle, uint8_t &testing_order) const;
```

### Advanced Control Features

```cpp
/**
 * @brief Disable yaw torque control
 * 
 * @details Disables the use of motor torque for yaw control when external
 *          mechanisms such as thrust vectoring or tail rotors are used.
 *          Sets all motor yaw factors to zero.
 * 
 * @note Used by vehicles with dedicated yaw control mechanisms
 * @warning Will affect yaw control authority - ensure alternative yaw control exists
 */
void disable_yaw_torque(void) override;

/**
 * @brief Set frame class and type configuration
 * 
 * @details Updates the active frame configuration and triggers motor matrix
 *          reconfiguration if the frame type has changed.
 * 
 * @param[in] frame_class Vehicle frame class (QUAD, HEXA, OCTA, etc.)
 * @param[in] frame_type Frame geometry type (PLUS, X, V, etc.)
 * 
 * @note Will call setup_motors() if frame type differs from current configuration
 * @warning Changing frame type during flight is not recommended
 */
void set_frame_class_and_type(motor_frame_class frame_class, motor_frame_type frame_type) override;

/**
 * @brief Set motor update rate
 * 
 * @details Configures the PWM update rate for all motor outputs. Higher rates
 *          provide better control response but require more CPU resources.
 * 
 * @param[in] speed_hz Update rate in Hz (50-8000 Hz depending on hardware)
 * 
 * @note Must call setup_motors() before setting update rate
 * @warning High update rates may exceed hardware capabilities on some platforms
 */
void set_update_rate(uint16_t speed_hz) override;
```

## Motor Factor Calculation Mathematics

### Mixing Algorithm Overview

The AP_MotorsMatrix system uses a linear mixing algorithm to combine control inputs into individual motor outputs:

```
motor_output[i] = throttle_thrust * throttle_factor[i] +
                  roll_thrust * roll_factor[i] +  
                  pitch_thrust * pitch_factor[i] +
                  yaw_thrust * yaw_factor[i]
```

### Factor Normalization

```cpp
/**
 * @brief Normalize roll, pitch, and yaw factors
 * 
 * @details Scales all mixing factors so the maximum magnitude across all
 *          motors is 0.5. This ensures sufficient control authority while
 *          preventing motor saturation during aggressive maneuvers.
 * 
 * @note Called automatically during initialization
 * @warning Manual factor modification requires re-normalization
 */
void normalise_rpy_factors();
```

The normalization process ensures that:
- Maximum control authority is preserved
- Motor outputs remain within valid range (0.0 to 1.0)
- All control axes have balanced authority

### Standard Frame Configurations

#### Quadcopter X Configuration
```
Motor Layout (X frame):
     1     0
      \   /
       \ /
        X
       / \
      /   \
     2     3

Roll factors:  [ 0.707, -0.707, -0.707,  0.707]
Pitch factors: [-0.707, -0.707,  0.707,  0.707] 
Yaw factors:   [    -1,      1,     -1,      1]
```

#### Hexacopter Plus Configuration  
```
Motor Layout (+ frame):
      0
      |
  1---+---5
      |
  2---+---4
      |
      3

Roll factors:  [0, -0.866,  0.866, 0, 0.866, -0.866]
Pitch factors: [1,   -0.5,   -0.5, -1,  -0.5,   -0.5]
Yaw factors:   [1,     -1,      1, -1,     1,     -1]
```

## AP_MotorsMatrix_6DoF_Scripting Class

### Overview

```cpp
/**
 * @brief Advanced 6DOF motor control with thrust vectoring
 * 
 * @details Extends AP_MotorsMatrix to support six degrees of freedom control
 *          including thrust vectoring capabilities. Enables independent control
 *          of roll, pitch, yaw, throttle, forward, and lateral thrust vectors.
 * 
 * @note Requires scripting support (AP_SCRIPTING_ENABLED)
 * @warning Only use with vehicles designed for 6DOF control
 */
class AP_MotorsMatrix_6DoF_Scripting : public AP_MotorsMatrix
```

### Advanced Motor Configuration

```cpp
/**
 * @brief Add motor with 6DOF control factors
 * 
 * @details Configures a motor with complete 6DOF mixing factors including
 *          forward and lateral thrust contributions. Supports reversible
 *          motors for bidirectional thrust capability.
 * 
 * @param[in] motor_num Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] roll_factor Roll mixing factor (-1.0 to 1.0)
 * @param[in] pitch_factor Pitch mixing factor (-1.0 to 1.0)
 * @param[in] yaw_factor Yaw mixing factor (typically ±1)
 * @param[in] throttle_factor Vertical thrust factor (0.0 to 1.0)
 * @param[in] forward_factor Forward thrust factor (-1.0 to 1.0)  
 * @param[in] right_factor Right thrust factor (-1.0 to 1.0)
 * @param[in] reversible true if motor can reverse direction
 * @param[in] testing_order Motor test sequence number
 * 
 * @note Forward and right factors enable translational control
 * @warning Reversible motors require ESCs capable of bidirectional operation
 */
void add_motor(int8_t motor_num, float roll_factor, float pitch_factor, 
               float yaw_factor, float throttle_factor, float forward_factor, 
               float right_factor, bool reversible, uint8_t testing_order);

/**
 * @brief Set thrust vector orientation offset
 * 
 * @details Rotates the thrust vector in body frame to account for vehicle
 *          orientation or gimbal positioning. Typically used to maintain
 *          earth-frame vertical thrust regardless of vehicle attitude.
 * 
 * @param[in] roll_deg Roll offset in degrees
 * @param[in] pitch_deg Pitch offset in degrees
 * 
 * @note Offsets are applied to throttle thrust vector calculation
 * @warning Large offsets may affect vehicle stability
 */
void set_roll_pitch(float roll_deg, float pitch_deg) override;
```

### Thrust Vectoring Control

The 6DOF system calculates motor outputs using an expanded mixing matrix:

```
motor_output[i] = thrust_vec.x * forward_factor[i] +
                  thrust_vec.y * right_factor[i] +  
                  thrust_vec.z * throttle_factor[i] +
                  roll_thrust * roll_factor[i] +
                  pitch_thrust * pitch_factor[i] +
                  yaw_thrust * yaw_factor[i]
```

Where `thrust_vec` is rotated by the offset angles to maintain desired orientation.

## AP_MotorsMatrix_Scripting_Dynamic Class

### Overview

```cpp
/**
 * @brief Runtime reconfigurable motor geometry system
 * 
 * @details Provides dynamic motor configuration capabilities through scripting
 *          interfaces. Supports runtime changes to motor mixing factors and
 *          geometry to accommodate morphing aircraft or adaptive control systems.
 * 
 * @note Requires scripting support (AP_SCRIPTING_ENABLED)
 * @warning Configuration changes during flight require careful validation
 */
class AP_MotorsMatrix_Scripting_Dynamic : public AP_MotorsMatrix
```

### Dynamic Configuration Methods

```cpp
/**
 * @brief Factor table structure for dynamic configuration
 * 
 * @details Complete set of mixing factors for all motors, allowing
 *          runtime reconfiguration of motor geometry and mixing.
 */
struct factor_table {
    float roll[AP_MOTORS_MAX_NUM_MOTORS];       ///< Roll mixing factors
    float pitch[AP_MOTORS_MAX_NUM_MOTORS];      ///< Pitch mixing factors  
    float yaw[AP_MOTORS_MAX_NUM_MOTORS];        ///< Yaw mixing factors
    float throttle[AP_MOTORS_MAX_NUM_MOTORS];   ///< Throttle scaling factors
};

/**
 * @brief Add motor with testing order
 * 
 * @details Registers a motor for dynamic control with specified testing sequence.
 *          Motor factors must be loaded separately using load_factors().
 * 
 * @param[in] motor_num Motor index (0 to AP_MOTORS_MAX_NUM_MOTORS-1)
 * @param[in] testing_order Motor test sequence number (1-based)
 * 
 * @return true if motor added successfully, false if invalid parameters
 * 
 * @note Motor factors are initialized to zero until load_factors() is called
 */
bool add_motor(uint8_t motor_num, uint8_t testing_order);

/**
 * @brief Load new mixing factor table
 * 
 * @details Atomically updates all motor mixing factors with new values.
 *          Uses semaphore protection to prevent conflicts during motor output.
 * 
 * @param[in] table Complete factor table with new mixing values
 * 
 * @note Updates are atomic to prevent inconsistent motor behavior
 * @warning New factors should be validated before loading
 */
void load_factors(const factor_table &table);
```

### Thread Safety and Synchronization

The dynamic configuration system uses semaphore protection to ensure thread-safe updates:

```cpp
/**
 * @brief Thread-safe motor output with dynamic factors
 * 
 * @details Outputs motor commands using current factor table with semaphore
 *          protection to prevent interference from concurrent factor updates.
 * 
 * @note Automatically handles semaphore acquisition and release
 * @warning Do not call from interrupt context
 */
void output_to_motors() override;
```

## Motor Testing and Diagnostics

### Test Sequence Implementation

All matrix motor classes support systematic motor testing through defined sequences:

```cpp
/**
 * @brief Motor definition structure for bulk configuration
 * 
 * @details Standard structure for defining multiple motors with angular
 *          positioning and propeller direction information.
 */
struct MotorDef {
    float angle_degrees;    ///< Motor angle from forward direction (0-360°)
    float yaw_factor;       ///< Yaw contribution (±1 for CW/CCW)
    uint8_t testing_order;  ///< Test sequence number (1-based)
};

/**
 * @brief Raw motor definition structure
 * 
 * @details Advanced structure for defining motors with explicit mixing
 *          factors for maximum configuration flexibility.
 */  
struct MotorDefRaw {
    float roll_fac;         ///< Roll mixing factor (-1.0 to 1.0)
    float pitch_fac;        ///< Pitch mixing factor (-1.0 to 1.0)
    float yaw_fac;          ///< Yaw mixing factor (typically ±1)
    uint8_t testing_order;  ///< Test sequence number (1-based)
};
```

### Motor Failure Detection

The system includes automated motor failure detection based on thrust output analysis:

```cpp
/**
 * @brief Check for failed motor based on thrust analysis
 * 
 * @details Analyzes motor thrust outputs to detect failed or underperforming
 *          motors. Uses filtered thrust outputs with 1-second time constant
 *          to reduce false positives from normal flight variations.
 * 
 * @param[in] throttle_thrust_best Expected optimal thrust level
 * 
 * @note Updates _motor_lost_index when failure is detected
 * @warning Requires sufficient flight time for accurate failure detection
 */
void check_for_failed_motor(float throttle_thrust_best);
```

The failure detection algorithm:
1. Filters motor thrust outputs with 1-second time constant
2. Compares actual vs expected thrust for each motor  
3. Identifies motors with significant thrust deficiency
4. Updates failure status and enables thrust boost compensation

## Thrust Compensation and External Integration

### Compensation Hooks

```cpp
/**
 * @brief Call vehicle-specific thrust compensation
 * 
 * @details Provides hook for external thrust compensation algorithms.
 *          Allows vehicle-specific code to modify motor outputs based on
 *          aerodynamic effects, battery compensation, or other factors.
 * 
 * @note Called during output_armed_stabilizing() if compensation is configured
 * @warning Compensation must maintain motor output bounds (0.0 to 1.0)
 */
void thrust_compensation(void) override;
```

### External Limit Integration

The matrix motor system integrates with external limit checking:

- **Throttle Limits**: Upper and lower throttle bounds from battery/performance limits
- **Attitude Limits**: Roll and pitch authority limits from aerodynamic constraints  
- **Yaw Limits**: Yaw rate limits from control authority or structural constraints
- **Motor Limits**: Individual motor saturation detection and compensation

## Configuration Examples

### Standard Quadcopter Setup

```cpp
// Initialize for X-frame quadcopter
AP_MotorsMatrix motors;
motors.init(MOTOR_FRAME_QUAD, MOTOR_FRAME_TYPE_X);

// Motors are automatically configured with standard X-frame geometry:
// Motor 0: Front-right (315°, CW)
// Motor 1: Front-left  (45°,  CCW) 
// Motor 2: Back-left   (135°, CW)
// Motor 3: Back-right  (225°, CCW)
```

### Custom Scripting Configuration

```cpp
// Initialize for scripting control
AP_MotorsMatrix motors;
motors.init(MOTOR_FRAME_SCRIPTING_MATRIX, MOTOR_FRAME_TYPE_X);

// Add motors with custom geometry
motors.add_motor_raw(0,  0.707, -0.707, -1, 1, 1.0);  // Front-right
motors.add_motor_raw(1, -0.707, -0.707,  1, 2, 1.0);  // Front-left
motors.add_motor_raw(2, -0.707,  0.707, -1, 3, 1.0);  // Back-left  
motors.add_motor_raw(3,  0.707,  0.707,  1, 4, 1.0);  // Back-right

// Complete scripting initialization
motors.init(4);  // Expect 4 motors
```

### 6DOF Thrust Vectoring Setup

```cpp
// Initialize 6DOF system
AP_MotorsMatrix_6DoF_Scripting motors;

// Add motors with thrust vectoring capability
motors.add_motor(0, 0.5, 0.5, -1, 0.8, 0.3, -0.3, true, 1);   // Vectoring motor
motors.add_motor(1, -0.5, 0.5, 1, 0.8, 0.3, 0.3, true, 2);    // Vectoring motor
motors.add_motor(2, -0.5, -0.5, -1, 0.8, -0.3, 0.3, false, 3); // Standard motor
motors.add_motor(3, 0.5, -0.5, 1, 0.8, -0.3, -0.3, false, 4);  // Standard motor

// Set thrust vector offset for level flight
motors.set_roll_pitch(0.0, 0.0);

motors.init(4);
```

## Performance Considerations

### Computational Efficiency

- **Matrix Operations**: Optimized for embedded systems with minimal floating-point overhead
- **Memory Usage**: Fixed allocation prevents heap fragmentation  
- **Update Rates**: Supports 400Hz to 8kHz motor update rates depending on hardware
- **CPU Load**: Typically <5% CPU utilization on modern flight controllers

### Timing Requirements

- **Control Loop**: Must complete within 2.5ms for 400Hz operation
- **Factor Updates**: Atomic operations prevent timing glitches
- **Test Sequences**: Non-blocking implementation for safety

### Safety Features

- **Bound Checking**: All motor outputs clamped to valid range (0.0 to 1.0)
- **Saturation Detection**: Automatic limit flag setting for upstream controllers  
- **Failure Recovery**: Motor failure detection and compensation algorithms
- **Emergency Stop**: Immediate shutdown capability through spool state management

## Integration Guidelines

### Vehicle Integration

1. **Inherit from appropriate matrix class** based on control requirements
2. **Configure frame type** during vehicle initialization  
3. **Set update rate** to match ESC capabilities and control requirements
4. **Implement thrust compensation** if needed for aerodynamic effects
5. **Monitor limit flags** to prevent control saturation

### Scripting Integration

1. **Use MOTOR_FRAME_SCRIPTING_MATRIX** frame class for script control
2. **Add motors** using add_motor_raw() or 6DOF variants
3. **Validate configuration** before calling init()
4. **Handle normalization** automatically or manually as needed
5. **Monitor performance** to ensure real-time requirements are met

## Error Handling and Troubleshooting

### Common Issues

| Issue | Symptoms | Solution |
|-------|----------|----------|
| **Motor Saturation** | Limit flags set, poor control | Reduce mixing factors or check frame geometry |
| **Oscillations** | High-frequency vibrations | Check motor factor normalization |  
| **Poor Yaw Authority** | Weak yaw response | Verify yaw factor signs and magnitudes |
| **Uneven Motor Loading** | Some motors work harder | Balance mixing factors across motors |

### Diagnostic Tools

- **get_thrust_rpyt_out()**: Monitor individual motor thrust outputs
- **get_factors()**: Verify motor configuration factors
- **get_motor_mask()**: Confirm enabled motor channels
- **Motor test sequences**: Validate physical motor connections

### Safety Considerations

- **Always arm before motor testing** to prevent accidental startup
- **Verify motor rotation direction** matches yaw factor signs  
- **Test incrementally** when modifying motor configurations
- **Monitor system performance** after configuration changes
- **Have emergency stop capability** readily available during testing

---

*This documentation covers the complete matrix motor control API for ArduPilot. For additional examples and advanced usage, refer to the vehicle-specific implementation files and scripting documentation.*