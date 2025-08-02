# Helicopter Motor Control API Reference

## Overview

The ArduPilot helicopter motor control subsystem provides comprehensive control for traditional swashplate helicopters, dual-rotor configurations, and collective pitch quadrotors. This API reference documents the complete helicopter motor control architecture including swashplate mixing (CCPM), rotor speed control (RSC), and specialized implementations for single, dual, and quad rotor aircraft.

**Source Files:**
- `libraries/AP_Motors/AP_MotorsHeli.h` - Base helicopter motor class
- `libraries/AP_Motors/AP_MotorsHeli_Swash.h` - Swashplate control and CCPM mixing
- `libraries/AP_Motors/AP_MotorsHeli_RSC.h` - Rotor speed controller
- `libraries/AP_Motors/AP_MotorsHeli_Single.h` - Single rotor helicopter implementation
- `libraries/AP_Motors/AP_MotorsHeli_Dual.h` - Dual rotor configurations
- `libraries/AP_Motors/AP_MotorsHeli_Quad.h` - Quad rotor collective pitch

## Architecture Diagram

```mermaid
classDiagram
    AP_Motors <|-- AP_MotorsHeli
    AP_MotorsHeli <|-- AP_MotorsHeli_Single
    AP_MotorsHeli <|-- AP_MotorsHeli_Dual
    AP_MotorsHeli <|-- AP_MotorsHeli_Quad
    
    AP_MotorsHeli *-- AP_MotorsHeli_RSC : main_rotor
    AP_MotorsHeli_Single *-- AP_MotorsHeli_RSC : tail_rotor
    AP_MotorsHeli_Single *-- AP_MotorsHeli_Swash : swashplate
    AP_MotorsHeli_Dual *-- AP_MotorsHeli_Swash : swashplate1
    AP_MotorsHeli_Dual *-- AP_MotorsHeli_Swash : swashplate2
    
    class AP_MotorsHeli {
        +set_desired_rotor_speed()
        +get_desired_rotor_speed()
        +rotor_runup_complete()
        +set_collective_for_landing()
        +in_autorotation()
        #update_motor_control()
        #move_actuators()
        #calculate_scalars()
    }
    
    class AP_MotorsHeli_RSC {
        +set_control_mode()
        +set_desired_speed()
        +rotor_speed_above_critical()
        +output()
        +governor_reset()
        +autothrottle_run()
    }
    
    class AP_MotorsHeli_Swash {
        +configure()
        +calculate()
        +output()
        +get_swash_type()
        +get_phase_angle()
    }
```

---

## AP_MotorsHeli Class

### Overview

**Purpose:** Base class for all helicopter motor control providing common rotor speed control, collective pitch management, and safety systems for traditional swashplate helicopters.

**Key Features:**
- Main rotor speed control and monitoring
- Collective pitch range management with safety limits
- Autorotation support for emergency scenarios
- Comprehensive failsafe systems
- Throttle hover learning for autonomous operations

### Public Methods

#### Core Motor Control

```cpp
/**
 * @brief Initialize helicopter motor system
 * 
 * @details Initializes the helicopter motor control system including rotor speed
 *          controller, parameter validation, and safety systems. Must be called
 *          before any motor operations.
 * 
 * @param[in] frame_class Motor frame classification (MOTOR_FRAME_HELI)
 * @param[in] frame_type Specific frame type (single, dual, quad)
 * 
 * @note This is called during vehicle initialization sequence
 * @warning Failure to initialize properly will prevent motor operation
 */
void init(motor_frame_class frame_class, motor_frame_type frame_type) override;
```

```cpp
/**
 * @brief Set desired main rotor speed
 * 
 * @details Sets the target rotor speed for the main rotor system. Speed is
 *          automatically ramped to prevent sudden changes that could damage
 *          mechanical components or cause control issues.
 * 
 * @param[in] desired_speed Target rotor speed (0.0 to 1.0 normalized)
 *                         0.0 = stopped, 1.0 = maximum operational speed
 * 
 * @note Speed changes are subject to ramp time limits (H_RSC_RAMP_TIME)
 * @warning Setting speed above critical speed threshold enables flight modes
 */
virtual void set_desired_rotor_speed(float desired_speed);
```

```cpp
/**
 * @brief Get current desired rotor speed
 * 
 * @details Returns the currently commanded rotor speed setpoint, which may
 *          differ from actual rotor speed during ramp-up or spin-down periods.
 * 
 * @return float Current desired rotor speed (0.0 to 1.0 normalized)
 * 
 * @note Use rotor_runup_complete() to determine if rotor has reached target speed
 */
float get_desired_rotor_speed() const { return _main_rotor.get_desired_speed(); }
```

#### Rotor State Management

```cpp
/**
 * @brief Check if main rotor has completed run-up sequence
 * 
 * @details Indicates whether the main rotor has reached operational speed and
 *          stabilized. Critical for determining when advanced flight modes
 *          can be safely engaged.
 * 
 * @return true if rotor is at operational speed and stable
 * @return false if rotor is still spinning up or speed is insufficient
 * 
 * @note Runup time is configured via H_RSC_RUNUP_TIME parameter
 * @warning Flight controller will restrict flight modes until runup complete
 */
bool rotor_runup_complete() const { return _heliflags.rotor_runup_complete; }
```

```cpp
/**
 * @brief Check if helicopter is in autorotation mode
 * 
 * @details Returns true if the rotor speed controller is actively managing
 *          an autorotation scenario or executing autorotation bailout sequence.
 * 
 * @return true if autorotating or bailing out of autorotation
 * @return false if normal powered flight
 * 
 * @note Autorotation is an emergency flight mode for engine failure recovery
 * @warning During autorotation, normal collective control is modified
 */
bool in_autorotation(void) const { return _main_rotor.in_autorotation(); }
```

#### Collective Pitch Management

```cpp
/**
 * @brief Set collective pitch for landing configuration
 * 
 * @details Limits collective pitch to prevent ground strikes during landing
 *          by enforcing minimum collective limits when landing is detected.
 * 
 * @param[in] landing true when aircraft is on ground or landing
 *                   false for normal flight operations
 * 
 * @note Landing collective limit is set by H_COL_LAND_MIN parameter
 * @warning Prevents collective from going too negative during touchdown
 */
void set_collective_for_landing(bool landing) { _heliflags.landing_collective = landing; }
```

```cpp
/**
 * @brief Set collective position from blade pitch angle
 * 
 * @details Calculates and sets the normalized collective position given a
 *          desired blade pitch angle in degrees. Automatically handles
 *          conversion between angle and servo position.
 * 
 * @param[in] col_ang_deg Desired collective blade pitch angle in degrees
 *                        Typically ranges from -10° to +15° depending on setup
 * 
 * @note Uses H_COL_MIN_DEG and H_COL_MAX_DEG for angle-to-position conversion
 * @warning Input angles outside configured range will be constrained
 */
void set_coll_from_ang(float col_ang_deg);
```

#### Safety and Monitoring

```cpp
/**
 * @brief Get motor output mask for conflict detection
 * 
 * @details Returns bitmask indicating which servo outputs are used by the
 *          helicopter motor system to prevent conflicts with other systems.
 * 
 * @return uint32_t Bitmask where bit N indicates servo output N is in use
 *                  (1 = in use, 0 = available)
 * 
 * @note Used by servo assignment system to avoid output conflicts
 * @warning Do not assign conflicting servo functions to masked outputs
 */
virtual uint32_t get_motor_mask() override;
```

```cpp
/**
 * @brief Perform comprehensive arming safety checks
 * 
 * @details Validates helicopter-specific safety conditions before allowing
 *          motor arming including rotor system health, parameter validation,
 *          and mechanical configuration checks.
 * 
 * @param[in] buflen Maximum length of error message buffer
 * @param[out] buffer Buffer to store error messages if checks fail
 * 
 * @return true if all helicopter safety checks pass
 * @return false if safety issues detected (message in buffer)
 * 
 * @note Called as part of vehicle arming sequence
 * @warning Vehicle will not arm if any helicopter checks fail
 */
bool arming_checks(size_t buflen, char *buffer) const override;
```

### Protected Methods

#### Virtual Interface for Subclasses

```cpp
/**
 * @brief Update motor control state (pure virtual)
 * 
 * @details Vehicle-specific implementation for updating motor controllers
 *          based on current rotor control state. Must be implemented by
 *          all helicopter subclasses.
 * 
 * @param[in] state Current rotor control state (STOP, IDLE, ACTIVE)
 * 
 * @note Called during main control loop to update motor outputs
 * @warning Implementation must handle all rotor control states safely
 */
virtual void update_motor_control(AP_MotorsHeli_RSC::RotorControlState state) = 0;
```

```cpp
/**
 * @brief Move flight control actuators (pure virtual)
 * 
 * @details Commands swashplate servos and tail rotor based on flight control
 *          inputs. Implementation varies by helicopter configuration.
 * 
 * @param[in] roll_out Roll control output (-1.0 to 1.0)
 * @param[in] pitch_out Pitch control output (-1.0 to 1.0) 
 * @param[in] coll_in Collective control input (0.0 to 1.0)
 * @param[in] yaw_out Yaw control output (-1.0 to 1.0)
 * 
 * @note Called at main loop rate (typically 400Hz)
 * @warning Outputs must be properly scaled for servo hardware limits
 */
virtual void move_actuators(float roll_out, float pitch_out, float coll_in, float yaw_out) = 0;
```

### Parameters

#### Core Helicopter Parameters

| Parameter | Type | Description | Range | Default | Safety Notes |
|-----------|------|-------------|-------|---------|--------------|
| **H_CYCLIC_MAX** | AP_Int16 | Maximum cyclic angle in centidegrees | 1000-4500 | 2500 | Limits swashplate travel to prevent damage |
| **H_COL_MIN** | AP_Int16 | Minimum collective servo position | 1000-2000 | 1250 | Sets bottom collective limit |
| **H_COL_MAX** | AP_Int16 | Maximum collective servo position | 1000-2000 | 1750 | Sets top collective limit |
| **H_COL_HOVER** | AP_Float | Estimated hover collective (0-1) | 0.1-0.9 | 0.5 | Learned value for autonomous hover |
| **H_COL_LAND_MIN** | AP_Float | Landing collective limit (degrees) | -10-5 | -2.0 | Prevents ground strikes during landing |

#### Advanced Configuration

| Parameter | Type | Description | Range | Default | Notes |
|-----------|------|-------------|-------|---------|-------|
| **H_COL_ZERO_THRST** | AP_Float | Zero thrust collective angle (deg) | -20-20 | 0.0 | Blade angle producing no thrust |
| **H_COL_MIN_DEG** | AP_Float | Minimum collective angle (degrees) | -20-20 | -10.0 | Physical minimum blade pitch |
| **H_COL_MAX_DEG** | AP_Float | Maximum collective angle (degrees) | -20-20 | 15.0 | Physical maximum blade pitch |
| **H_HELI_OPTIONS** | AP_Int8 | Helicopter option flags bitmask | 0-255 | 0 | Advanced feature enables |

### Safety Systems

#### Collective Range Protection

The helicopter motor system implements multiple layers of collective pitch protection:

1. **Hardware Limits**: H_COL_MIN/MAX parameters enforce servo travel limits
2. **Landing Protection**: H_COL_LAND_MIN prevents negative pitch during landing
3. **Zero Thrust Detection**: H_COL_ZERO_THRST defines aerodynamically neutral pitch
4. **Hover Learning**: Automatic collective adjustment for stable hover

#### Rotor Speed Monitoring

Critical rotor speed thresholds ensure safe operation:

- **Critical Speed**: Minimum RPM required for controlled flight
- **Runup Detection**: Monitors acceleration to operational speed
- **Overspeed Protection**: Prevents mechanical damage from excessive RPM
- **Autorotation Support**: Emergency descent without engine power

---

## AP_MotorsHeli_RSC Class

### Overview

**Purpose:** Rotor Speed Controller (RSC) providing comprehensive main and tail rotor speed management including throttle curves, governor control, and autorotation support.

**Key Features:**
- Multiple control modes (passthrough, setpoint, throttle curve, autothrottle)
- Governor control for constant RPM operation
- Autorotation support for emergency scenarios
- Turbine engine starting sequences
- Comprehensive rotor speed monitoring

### Public Methods

#### Control Mode Management

```cpp
/**
 * @brief Set rotor speed control mode
 * 
 * @details Configures the RSC operating mode determining how rotor speed
 *          is controlled. Mode changes take effect immediately but speed
 *          changes are subject to ramp rate limiting.
 * 
 * @param[in] mode Control mode from RotorControlMode enum:
 *                 - ROTOR_CONTROL_MODE_DISABLED: RSC disabled
 *                 - ROTOR_CONTROL_MODE_PASSTHROUGH: Direct throttle passthrough
 *                 - ROTOR_CONTROL_MODE_SETPOINT: Fixed speed setpoint
 *                 - ROTOR_CONTROL_MODE_THROTTLECURVE: Collective-based curve
 *                 - ROTOR_CONTROL_MODE_AUTOTHROTTLE: Automatic governor control
 * 
 * @note Mode is typically set during initialization or via GCS command
 * @warning Changing modes during flight requires careful consideration
 */
void set_control_mode(RotorControlMode mode) { _control_mode = mode; }
```

```cpp
/**
 * @brief Get current rotor control mode
 * 
 * @details Returns the currently active RSC control mode for monitoring
 *          and display purposes.
 * 
 * @return uint8_t Current control mode (see RotorControlMode enum)
 * 
 * @note Used by telemetry and ground control station displays
 */
uint8_t get_control_mode() const { return _control_mode; }
```

#### Speed Control

```cpp
/**
 * @brief Set desired rotor speed (0-1 normalized)
 * 
 * @details Sets target rotor speed for setpoint mode operation. Speed changes
 *          are applied gradually according to ramp time settings to prevent
 *          mechanical damage and control instability.
 * 
 * @param[in] desired_speed Target speed (0.0 to 1.0)
 *                         0.0 = stopped, 1.0 = maximum configured speed
 * 
 * @note Only active in SETPOINT mode; ignored in other control modes
 * @warning Rapid speed changes can cause mechanical stress
 */
void set_desired_speed(float desired_speed) { _desired_speed = desired_speed; }
```

```cpp
/**
 * @brief Get current desired rotor speed
 * 
 * @details Returns the target rotor speed setpoint which may differ from
 *          actual rotor speed during acceleration/deceleration phases.
 * 
 * @return float Current speed setpoint (0.0 to 1.0 normalized)
 * 
 * @note Compare with actual rotor speed to determine if at target
 */
float get_desired_speed() const { return _desired_speed; }
```

#### Status Monitoring

```cpp
/**
 * @brief Check if rotor speed is above critical threshold
 * 
 * @details Determines if rotor speed has reached the minimum level required
 *          for controlled flight. Below this threshold, advanced flight modes
 *          are disabled for safety.
 * 
 * @return true if rotor speed exceeds critical threshold
 * @return false if speed insufficient for controlled flight
 * 
 * @note Critical speed is set by H_RSC_CRITICAL parameter
 * @warning Flight controller restricts operations below critical speed
 */
bool rotor_speed_above_critical(void) const { return _rotor_runup_output >= get_critical_speed(); }
```

```cpp
/**
 * @brief Check if rotor runup sequence is complete
 * 
 * @details Indicates whether rotor has completed acceleration to operational
 *          speed and stabilized. Essential for determining flight readiness.
 * 
 * @return true if runup sequence completed successfully
 * @return false if still accelerating or speed insufficient
 * 
 * @note Runup time is configured via H_RSC_RUNUP_TIME parameter
 * @warning Advanced flight modes unavailable until runup complete
 */
bool is_runup_complete() const { return _runup_complete; }
```

```cpp
/**
 * @brief Check if rotor spooldown is complete
 * 
 * @details Determines if rotor has fully decelerated to stopped state after
 *          motor shutdown. Used for landing detection and safety interlocks.
 * 
 * @return true if rotor completely stopped
 * @return false if still spinning down
 * 
 * @note Important for ground operations and maintenance safety
 */
bool is_spooldown_complete() const { return _spooldown_complete; }
```

#### Governor Control

```cpp
/**
 * @brief Set governor output for manual control
 * 
 * @details Allows external systems to directly control governor output
 *          for testing or specialized control scenarios.
 * 
 * @param[in] governor_output Direct governor control value (0.0 to 1.0)
 * 
 * @note Primarily used during governor tuning and system testing
 * @warning Manual governor control bypasses automatic RPM regulation
 */
void set_governor_output(float governor_output) {_governor_output = governor_output; }
```

```cpp
/**
 * @brief Reset governor control system
 * 
 * @details Resets governor integrator and control states to initial values.
 *          Used when switching to governor mode or after significant
 *          disturbances.
 * 
 * @note Called automatically when enabling governor mode
 * @warning Governor may take time to stabilize after reset
 */
void governor_reset();
```

```cpp
/**
 * @brief Execute autothrottle control algorithm
 * 
 * @details Runs the governor control loop to maintain constant rotor RPM
 *          by adjusting throttle output based on load conditions and
 *          speed feedback.
 * 
 * @note Called at regular intervals during governor operation
 * @warning Requires valid RPM feedback for proper operation
 */
void autothrottle_run();
```

#### Output Control

```cpp
/**
 * @brief Update RSC output to motor/ESC
 * 
 * @details Calculates and outputs appropriate control signal to rotor speed
 *          controller based on current mode, setpoints, and control algorithms.
 * 
 * @param[in] state Current rotor control state:
 *                  - STOP: Motor stopped, zero output
 *                  - IDLE: Motor at idle speed, minimal output  
 *                  - ACTIVE: Normal operation, full control active
 * 
 * @note Called from main control loop at regular intervals
 * @warning Output must match ESC/motor controller expectations
 */
void output(RotorControlState state);
```

### Control Modes

#### Mode Descriptions

| Mode | Description | Use Case | Configuration |
|------|-------------|----------|---------------|
| **DISABLED** | RSC output disabled | Autogyro/unpowered operation | No output signal |
| **PASSTHROUGH** | Direct throttle passthrough | Manual speed control | Maps throttle stick directly |
| **SETPOINT** | Fixed speed operation | Simple constant speed | H_RSC_SETPOINT parameter |
| **THROTTLECURVE** | Collective-based curve | Traditional helicopter | H_RSC_THRCRV_* curve points |
| **AUTOTHROTTLE** | Governor control | Constant RPM operation | Requires RPM sensor feedback |

#### Throttle Curve Configuration

The throttle curve mode uses a 5-point spline curve relating collective pitch to throttle output:

```cpp
/**
 * @brief Configure throttle curve from collective input
 * 
 * @details Calculates throttle output using 5-point spline interpolation
 *          based on current collective position. Curve points are configured
 *          via H_RSC_THRCRV parameters for 0%, 25%, 50%, 75%, and 100% collective.
 * 
 * @note Curve should be tuned for specific aircraft and engine combination
 * @warning Improper curve can cause power settling or overspeed conditions
 */
void set_throttle_curve();
```

### Autorotation Support

#### Emergency Descent Control

```cpp
/**
 * @brief Check if autorotation is active
 * 
 * @details Determines if RSC is currently managing an autorotation scenario
 *          or executing autorotation bailout sequence for emergency landing.
 * 
 * @return true if autorotating or bailing out
 * @return false if normal powered operation
 * 
 * @note Autorotation modifies normal collective and throttle control
 * @warning Pilot control authority may be limited during autorotation
 */
bool in_autorotation(void) const;
```

The RSC autorotation system provides:

- **Entry Detection**: Automatic detection of engine failure conditions
- **Descent Management**: Optimal rotor speed maintenance during descent
- **Bailout Control**: Recovery sequence when power is restored
- **Safety Monitoring**: Continuous assessment of autorotation viability

### Parameters

#### Basic RSC Configuration

| Parameter | Type | Description | Range | Default | Notes |
|-----------|------|-------------|-------|---------|-------|
| **H_RSC_MODE** | AP_Int8 | RSC control mode | 0-4 | 1 | See RotorControlMode enum |
| **H_RSC_SETPOINT** | AP_Int16 | Speed setpoint (percentage) | 0-1000 | 700 | Used in SETPOINT mode |
| **H_RSC_RAMP_TIME** | AP_Int8 | Output ramp time (seconds) | 1-60 | 8 | Acceleration time limit |
| **H_RSC_RUNUP_TIME** | AP_Int8 | Runup time (seconds) | 1-60 | 10 | Time to reach operational speed |

#### Throttle Curve Points

| Parameter | Type | Description | Range | Default | Collective Position |
|-----------|------|-------------|-------|---------|-------------------|
| **H_RSC_THRCRV_0** | AP_Int16 | Throttle at 0% collective | 0-1000 | 250 | Full down collective |
| **H_RSC_THRCRV_25** | AP_Int16 | Throttle at 25% collective | 0-1000 | 320 | Low collective |
| **H_RSC_THRCRV_50** | AP_Int16 | Throttle at 50% collective | 0-1000 | 400 | Hover collective |
| **H_RSC_THRCRV_75** | AP_Int16 | Throttle at 75% collective | 0-1000 | 500 | High collective |
| **H_RSC_THRCRV_100** | AP_Int16 | Throttle at 100% collective | 0-1000 | 600 | Full up collective |

#### Governor Control

| Parameter | Type | Description | Range | Default | Purpose |
|-----------|------|-------------|-------|---------|---------|
| **H_RSC_GOV_RPM** | AP_Int16 | Target RPM for governor | 500-3000 | 1500 | Governor setpoint |
| **H_RSC_GOV_TORQUE** | AP_Float | Torque rise compensation | 0-100 | 25.0 | Load response tuning |
| **H_RSC_GOV_COMP** | AP_Float | Governor compensator gain | 0-10 | 0.5 | Speed error compensation |
| **H_RSC_GOV_DROOP** | AP_Float | Droop response setting | 0-100 | 20.0 | Load droop compensation |

---

## AP_MotorsHeli_Swash Class

### Overview

**Purpose:** Swashplate control and Cyclic-Collective Pitch Mixing (CCPM) providing precise servo control for helicopter swashplate systems with support for multiple swashplate configurations.

**Key Features:**
- Multiple swashplate types (H1, H3, H4 configurations)
- CCPM mixing algorithms for complex swashplate geometries
- Servo linearization for improved control precision
- Phase angle compensation for mechanical coupling effects
- Real-time swashplate position calculation and output

### Public Methods

#### Configuration Management

```cpp
/**
 * @brief Configure swashplate parameters
 * 
 * @details Applies updated swashplate configuration parameters including
 *          servo positions, mixing algorithms, and control directions.
 *          Must be called after parameter changes to take effect.
 * 
 * @note Called automatically during system initialization
 * @warning Parameter changes during flight require careful consideration
 */
void configure();
```

```cpp
/**
 * @brief Get configured swashplate type
 * 
 * @details Returns the currently configured swashplate type which determines
 *          the CCPM mixing algorithm and servo assignments.
 * 
 * @return SwashPlateType Current swashplate configuration:
 *         - SWASHPLATE_TYPE_H3: Standard 3-servo 120° configuration
 *         - SWASHPLATE_TYPE_H1: Single servo with mechanical mixing
 *         - SWASHPLATE_TYPE_H3_140: 3-servo with 140° servo spacing
 *         - SWASHPLATE_TYPE_H3_120: 3-servo with 120° servo spacing  
 *         - SWASHPLATE_TYPE_H4_90: 4-servo with 90° servo spacing
 *         - SWASHPLATE_TYPE_H4_45: 4-servo with 45° servo spacing
 * 
 * @note Swashplate type determines mixing algorithm and servo count
 */
SwashPlateType get_swash_type() const { return _swash_type; }
```

#### Control Input Processing

```cpp
/**
 * @brief Calculate swashplate servo positions
 * 
 * @details Computes individual servo positions from flight control inputs
 *          using CCPM mixing algorithms appropriate for the configured
 *          swashplate type. Handles servo linearization and phase correction.
 * 
 * @param[in] roll Roll control input (-1.0 to 1.0)
 *                Positive values cause right cyclic input
 * @param[in] pitch Pitch control input (-1.0 to 1.0)  
 *                 Positive values cause aft cyclic input
 * @param[in] collective Collective control input (0.0 to 1.0)
 *                      0.0 = minimum collective, 1.0 = maximum collective
 * 
 * @note Called at main loop rate to update servo positions
 * @warning Inputs must be properly scaled before calling this function
 */
void calculate(float roll, float pitch, float collective);
```

```cpp
/**
 * @brief Output calculated servo positions
 * 
 * @details Sends calculated servo positions to the appropriate servo outputs
 *          based on swashplate configuration. Applies final scaling and
 *          safety limits before output.
 * 
 * @note Must be called after calculate() to send outputs to servos
 * @warning Servo outputs are subject to configured travel limits
 */
void output();
```

#### Status and Monitoring

```cpp
/**
 * @brief Get rotor phase angle compensation
 * 
 * @details Returns the configured phase angle used to compensate for
 *          mechanical coupling between cyclic inputs and aircraft response.
 *          Corrects for rotor head design variations.
 * 
 * @return int16_t Phase angle in centidegrees (-18000 to 18000)
 *                Positive values advance control phase
 * 
 * @note Phase angle compensates for mechanical lag in control response
 * @warning Incorrect phase angle can cause control coupling issues
 */
int16_t get_phase_angle() const { return _phase_angle; }
```

```cpp
/**
 * @brief Get servo output channel mask
 * 
 * @details Returns bitmask indicating which servo outputs are used by this
 *          swashplate instance to prevent output conflicts with other systems.
 * 
 * @return uint32_t Bitmask of servo outputs in use
 *                  Bit position corresponds to servo channel number
 * 
 * @note Used by system to prevent servo assignment conflicts
 * @warning Do not assign other functions to masked servo outputs
 */
uint32_t get_output_mask() const;
```

### CCPM Mixing Algorithms

#### Swashplate Type Configurations

The swashplate system supports multiple standard CCPM configurations:

**H3 Standard (120° spacing):**
- 3 servos positioned at 120° intervals around swashplate
- Provides full 3-axis control (roll, pitch, collective)
- Most common configuration for sport and scale helicopters
- Servo positions: 0°, 120°, 240° from nose

**H3 140° Configuration:**
- Modified 3-servo layout with wider spacing
- Improved collective authority and reduced servo interaction
- Servo positions: front servo, two rear servos at 140° spacing

**H4 Configurations:**
- 4-servo systems for improved precision and redundancy
- H4_90: Servos at 90° intervals (0°, 90°, 180°, 270°)
- H4_45: Servos at 45° offset positions for optimal mixing

#### Mixing Mathematics

The CCPM mixing system calculates servo positions using:

```cpp
/**
 * @brief Calculate CCPM mixing factors by swashplate type
 * 
 * @details Computes roll, pitch, and collective mixing factors for each servo
 *          based on geometric positions and swashplate type. Factors determine
 *          how much each servo contributes to each control axis.
 * 
 * Mixing equations:
 * Servo_Output = (Roll_Input × Roll_Factor) + 
 *               (Pitch_Input × Pitch_Factor) + 
 *               (Collective_Input × Collective_Factor)
 * 
 * @note Mixing factors are calculated once during configuration
 * @warning Factors must sum correctly to prevent control issues
 */
void calculate_roll_pitch_collective_factors();
```

#### Servo Linearization

```cpp
/**
 * @brief Linearize servo mechanical output
 * 
 * @details Applies linearization curve to compensate for non-linear servo
 *          arm geometry and swashplate mechanics. Improves control precision
 *          across full servo travel range.
 * 
 * @param[in] input Raw servo input (0.0 to 1.0)
 * @return float Linearized servo output (0.0 to 1.0)
 * 
 * @note Linearization can be enabled/disabled via H_SW_LIN_SVO parameter
 * @warning Improper linearization can cause control non-linearities
 */
float get_linear_servo_output(float input) const;
```

### Parameters

#### Swashplate Configuration

| Parameter | Type | Description | Range | Default | Notes |
|-----------|------|-------------|-------|---------|-------|
| **H_SW_TYPE** | AP_Int8 | Swashplate type selection | 0-5 | 0 | See SwashPlateType enum |
| **H_SW_COL_DIR** | AP_Int8 | Collective direction | 0-1 | 0 | 0=Normal, 1=Reversed |
| **H_SW_LIN_SVO** | AP_Int8 | Enable servo linearization | 0-1 | 0 | 0=Disabled, 1=Enabled |

#### Servo Position Parameters

| Parameter | Type | Description | Range | Default | Purpose |
|-----------|------|-------------|-------|---------|---------|
| **H_SW_S1_POS** | AP_Int16 | Servo 1 azimuth position | 0-3600 | 0 | Position in decidegrees from nose |
| **H_SW_S2_POS** | AP_Int16 | Servo 2 azimuth position | 0-3600 | 1200 | 120° default for H3 config |
| **H_SW_S3_POS** | AP_Int16 | Servo 3 azimuth position | 0-3600 | 2400 | 240° default for H3 config |
| **H_SW_PHANG** | AP_Int16 | Phase angle compensation | -1800-1800 | 0 | Centidegrees phase correction |

### Safety Considerations

#### Swashplate Travel Limits

The swashplate system enforces multiple safety limits:

1. **Servo Travel Limits**: Individual servo positions constrained by H_SV*_POS parameters
2. **Collective Range**: Enforced by H_COL_MIN/MAX to prevent mechanical binding
3. **Cyclic Authority**: Limited by H_CYC_MAX to prevent excessive control travel
4. **Linearization Bounds**: Servo linearization prevented from exceeding safe travel

#### Control Coupling Prevention

Phase angle compensation prevents unwanted control coupling:

- **Roll-Pitch Coupling**: Corrects for mechanical interactions between control axes
- **Collective-Cyclic Coupling**: Compensates for swashplate tilt effects on collective
- **Dynamic Response**: Accounts for rotor system lag and mechanical flexibility

---

## AP_MotorsHeli_Single Class

### Overview

**Purpose:** Complete single-rotor helicopter implementation providing main rotor swashplate control and tail rotor anti-torque management with support for multiple tail rotor configurations.

**Key Features:**
- Traditional swashplate helicopter control
- Multiple tail rotor types (servo, direct-drive, variable pitch)
- External gyro integration for tail rotor stabilization
- Collective-to-yaw compensation (torque compensation)
- Comprehensive helicopter-specific safety checks

### Public Methods

#### Initialization and Configuration

```cpp
/**
 * @brief Set motor update rate for helicopter servos
 * 
 * @details Configures servo update rate for swashplate and tail rotor servos.
 *          Higher rates provide better control precision but increase CPU load.
 * 
 * @param[in] speed_hz Servo update frequency in hertz
 *                     Typical range: 50-250 Hz for helicopters
 *                     Default: 125 Hz (AP_MOTORS_HELI_SPEED_DEFAULT)
 * 
 * @note Rate affects both swashplate and tail rotor servo response
 * @warning Very high rates may cause servo heating or jitter
 */
void set_update_rate(uint16_t speed_hz) override;
```

#### Rotor Speed Control

```cpp
/**
 * @brief Set desired main and tail rotor speeds
 * 
 * @details Sets target speed for both main rotor and tail rotor systems.
 *          Tail rotor speed may be coupled to main rotor speed depending
 *          on tail type configuration.
 * 
 * @param[in] desired_speed Target rotor speed (0.0 to 1.0 normalized)
 *                         Applied to main rotor; tail rotor follows configuration
 * 
 * @note Tail rotor behavior depends on H_TAIL_TYPE parameter setting
 * @warning Ensure tail rotor speed is appropriate for main rotor speed
 */
void set_desired_rotor_speed(float desired_speed) override;
```

#### Tail Rotor Management

```cpp
/**
 * @brief Set external gyro gain for tail rotor stabilization
 * 
 * @details Configures external gyro gain when using servo tail with external
 *          gyro (TAIL_TYPE_SERVO_EXTGYRO). Gain affects yaw stability and
 *          response characteristics.
 * 
 * @param[in] gain External gyro gain (0 to 1000)
 *                0 = minimum gain, 1000 = maximum gain
 *                Typical range: 200-800 depending on gyro and tail setup
 * 
 * @note Only active when tail type is SERVO_EXTGYRO
 * @warning Incorrect gain can cause tail oscillation or poor yaw control
 */
void ext_gyro_gain(float gain) override { if (gain >= 0 && gain <= 1000) { _ext_gyro_gain_std.set(gain); }}
```

```cpp
/**
 * @brief Check if helicopter has mechanical flybar
 * 
 * @details Returns true if helicopter is configured with mechanical flybar
 *          system which affects attitude controller behavior and tuning.
 * 
 * @return true if flybar helicopter configuration
 * @return false if flybarless (modern) helicopter
 * 
 * @note Flybar mode affects attitude controller selection
 * @warning Incorrect flybar setting can cause control instability
 */
bool has_flybar() const override { return _flybar_mode; }
```

```cpp
/**
 * @brief Check if yaw passthrough is supported
 * 
 * @details Determines if direct yaw control passthrough is available based
 *          on tail rotor configuration. Only available with external gyro tails.
 * 
 * @return true if yaw passthrough supported (external gyro tail)
 * @return false if yaw passthrough not available
 * 
 * @note Passthrough allows direct pilot yaw control in some flight modes
 */
bool supports_yaw_passthrough() const override { return get_tail_type() == TAIL_TYPE::SERVO_EXTGYRO; }
```

### Tail Rotor Types

#### TAIL_TYPE Enumeration

The single rotor helicopter supports multiple tail rotor configurations:

| Type | Description | Control Method | Use Case |
|------|-------------|---------------|----------|
| **SERVO** | Basic servo tail rotor | Direct servo control | Simple mechanical tail rotor |
| **SERVO_EXTGYRO** | Servo with external gyro | Servo + gyro stabilization | Traditional gyro-stabilized tail |
| **DIRECTDRIVE_VARPITCH** | Variable pitch direct drive | ESC speed + collective pitch | Advanced electric tail systems |
| **DIRECTDRIVE_FIXEDPITCH_CW** | Fixed pitch CW rotation | ESC speed control only | Electric fixed-pitch tail (CW) |
| **DIRECTDRIVE_FIXEDPITCH_CCW** | Fixed pitch CCW rotation | ESC speed control only | Electric fixed-pitch tail (CCW) |
| **DIRECTDRIVE_VARPIT_EXT_GOV** | Variable pitch with governor | External governor control | High-performance competition setups |

#### Tail Control Implementation

```cpp
/**
 * @brief Move tail rotor based on yaw command and configuration
 * 
 * @details Applies yaw control input to tail rotor using method appropriate
 *          for configured tail type. Includes collective-to-yaw compensation
 *          and external gyro integration where applicable.
 * 
 * @param[in] yaw_out Yaw control command (-1.0 to 1.0)
 *                   Positive values request right yaw (CCW main rotor)
 * 
 * @note Implementation varies significantly by tail type
 * @warning Tail rotor failure can cause loss of yaw control
 */
void move_yaw(float yaw_out);
```

```cpp
/**
 * @brief Calculate yaw offset for main rotor torque compensation
 * 
 * @details Computes required tail rotor offset to cancel steady-state main
 *          rotor torque based on current collective setting. Reduces pilot
 *          workload and improves hover stability.
 * 
 * @param[in] collective Current collective position (0.0 to 1.0)
 * @return float Required yaw offset for torque compensation
 * 
 * @note Compensation is configured via H_COLYAW parameter
 * @warning Incorrect compensation can cause yaw drift in hover
 */
float get_yaw_offset(float collective);
```

### Control System Integration

#### Swashplate Control

The single rotor implementation integrates with the swashplate system:

```cpp
/**
 * @brief Move swashplate servos based on control inputs
 * 
 * @details Commands swashplate servos for roll, pitch, and collective control
 *          using CCPM mixing algorithms. Applies scaling, limits, and safety
 *          constraints before servo output.
 * 
 * @param[in] roll_out Roll control output (-1.0 to 1.0)
 * @param[in] pitch_out Pitch control output (-1.0 to 1.0)
 * @param[in] coll_in Collective control input (0.0 to 1.0)  
 * @param[in] yaw_out Yaw control output (-1.0 to 1.0)
 * 
 * @note Swashplate control is independent of tail rotor control
 * @warning Control limits are enforced to prevent mechanical damage
 */
void move_actuators(float roll_out, float pitch_out, float coll_in, float yaw_out) override;
```

#### Motor Mask Implementation

```cpp
/**
 * @brief Get complete motor output mask for single rotor helicopter
 * 
 * @details Returns bitmask indicating all servo and motor outputs used by
 *          the single rotor helicopter including swashplate servos, tail rotor,
 *          main rotor RSC, and external gyro outputs.
 * 
 * @return uint32_t Combined output mask for:
 *         - Swashplate servos (typically channels 1, 2, 3)
 *         - Tail rotor output (channel 4 or 7 depending on type)
 *         - Main rotor RSC (typically channel 8)
 *         - External gyro (channel 7 if applicable)
 * 
 * @note Mask varies based on tail type and configuration
 * @warning Prevents servo assignment conflicts with other systems
 */
uint32_t get_motor_mask() override;
```

### Safety Systems

#### Helicopter-Specific Arming Checks

```cpp
/**
 * @brief Perform comprehensive single rotor helicopter arming checks
 * 
 * @details Validates helicopter-specific safety conditions including:
 *          - Swashplate servo functionality and range
 *          - Tail rotor configuration and operation
 *          - Main rotor RSC functionality  
 *          - External gyro communication (if applicable)
 *          - Parameter validation for safe operation
 * 
 * @param[in] buflen Maximum length of error message buffer
 * @param[out] buffer Buffer to store detailed error messages
 * 
 * @return true if all helicopter safety checks pass
 * @return false if safety issues detected (details in buffer)
 * 
 * @note More comprehensive than base helicopter class checks
 * @warning Vehicle will not arm if any checks fail
 */
bool arming_checks(size_t buflen, char *buffer) const override;
```

### Parameters

#### Tail Rotor Configuration

| Parameter | Type | Description | Range | Default | Notes |
|-----------|------|-------------|-------|---------|-------|
| **H_TAIL_TYPE** | AP_Int16 | Tail rotor type selection | 0-5 | 0 | See TAIL_TYPE enum |
| **H_GYR_GAIN** | AP_Int16 | External gyro gain (normal) | 0-1000 | 350 | Standard flight mode gain |
| **H_GYR_GAIN_ACRO** | AP_Int16 | External gyro gain (acro) | 0-1000 | 350 | Acrobatic flight mode gain |

#### Torque Compensation

| Parameter | Type | Description | Range | Default | Purpose |
|-----------|------|-------------|-------|---------|---------|
| **H_COLYAW** | AP_Float | Collective-yaw coupling scale | -5.0-5.0 | 0.0 | Main rotor torque compensation |
| **H_YAW_TRIM** | AP_Float | Fixed yaw trim offset | -0.5-0.5 | 0.0 | Reduces steady-state yaw trim |

#### Direct Drive Tail Configuration

| Parameter | Type | Description | Range | Default | Use Case |
|-----------|------|-------------|-------|---------|---------|
| **H_TAIL_SPEED** | AP_Int16 | Direct drive tail ESC speed | 0-1000 | 50 | Variable pitch tail rotor speed |

#### Advanced Options

| Parameter | Type | Description | Range | Default | Notes |
|-----------|------|-------------|-------|---------|-------|
| **H_FLYBAR_MODE** | AP_Int8 | Flybar helicopter mode | 0-1 | 0 | 0=Flybarless, 1=Flybar |

---

## AP_MotorsHeli_Dual Class

### Overview

**Purpose:** Dual-rotor helicopter implementation supporting tandem, transverse, and intermeshing rotor configurations with independent swashplate control and differential collective pitch mixing.

**Key Features:**
- Independent control of two swashplate systems
- Multiple dual-rotor configurations (tandem, transverse, intermeshing)
- Differential collective pitch (DCP) for yaw control
- Synchronized rotor speed control
- Advanced CCPM mixing for complex rotor interactions

### Public Methods

#### Configuration and Setup

```cpp
/**
 * @brief Set servo update rate for dual rotor system
 * 
 * @details Configures servo update rate for both swashplate systems.
 *          Both front and rear swashplates operate at the same rate for
 *          synchronized control response.
 * 
 * @param[in] speed_hz Servo update frequency in hertz
 *                    Typical range: 50-250 Hz
 *                    Default: 125 Hz for helicopter servos
 * 
 * @note Rate applies to all 6 swashplate servos (3 per swashplate)
 * @warning High rates may cause excessive servo heating
 */
void set_update_rate(uint16_t speed_hz) override;
```

#### Output Control

```cpp
/**
 * @brief Send calculated values to all servo outputs
 * 
 * @details Outputs control signals to both swashplate systems and main rotor
 *          speed controllers. Applies final scaling and safety limits before
 *          sending to hardware.
 * 
 * @note Called from main control loop after move_actuators()
 * @warning Output limits are enforced to prevent mechanical damage
 */
void output_to_motors() override;
```

### Dual Rotor Configurations

#### Configuration Types

The dual rotor system supports three primary configurations:

**Tandem Configuration (Mode 0):**
- Rotors positioned fore and aft along fuselage centerline
- Counter-rotating rotors cancel torque effects
- Yaw control via differential collective pitch
- Examples: CH-47 Chinook, Boeing Vertol designs

**Transverse Configuration (Mode 1):**
- Rotors positioned side-by-side across fuselage width  
- Counter-rotating rotors for torque cancellation
- Roll control enhanced by differential collective
- Examples: Kaman K-MAX, some early helicopter designs

**Intermeshing Configuration (Mode 2):**
- Rotors positioned side-by-side with overlapping disc areas
- Rotors angled outward to prevent blade collision
- Complex rotor interaction requires careful timing
- Examples: Kaman HH-43 Huskie, Anton Flettner designs

#### Swashplate Control Implementation

```cpp
/**
 * @brief Calculate individual swashplate responses
 * 
 * @details Computes servo positions for specified swashplate based on
 *          control inputs and dual-rotor configuration. Handles differential
 *          collective and cross-coupling compensation.
 * 
 * @param[in] swash_num Swashplate identifier (1=front/left, 2=rear/right)
 * @param[in] swash_axis Control axis (roll, pitch, collective, yaw)
 * @param[in] pitch_input Pitch control input (-1.0 to 1.0)
 * @param[in] roll_input Roll control input (-1.0 to 1.0)
 * @param[in] yaw_input Yaw control input (-1.0 to 1.0)
 * @param[in] coll_input Collective control input (0.0 to 1.0)
 * 
 * @return float Swashplate contribution for specified axis
 * 
 * @note Implementation varies by dual-rotor configuration mode
 * @warning Swashplate interactions must be carefully balanced
 */
float get_swashplate(int8_t swash_num, int8_t swash_axis, float pitch_input, float roll_input, float yaw_input, float coll_input);
```

### Differential Collective Pitch (DCP)

#### DCP Control Theory

Differential collective pitch provides yaw control by varying collective between rotors:

- **Increased Front Collective**: Creates nose-down pitching moment and left yaw (tandem)
- **Increased Rear Collective**: Creates nose-up pitching moment and right yaw (tandem)  
- **Differential Authority**: Controlled by H_DUAL_DCP parameter
- **Coupling Compensation**: Pitch-yaw coupling minimized through mixing algorithms

```cpp
/**
 * @brief Move actuators with dual-rotor DCP mixing
 * 
 * @details Applies control inputs to both swashplate systems with appropriate
 *          differential collective mixing for yaw control. Handles configuration-
 *          specific control authority distribution.
 * 
 * @param[in] roll_out Roll control output (-1.0 to 1.0)
 * @param[in] pitch_out Pitch control output (-1.0 to 1.0)
 * @param[in] coll_in Collective control input (0.0 to 1.0)
 * @param[in] yaw_out Yaw control output (-1.0 to 1.0)
 *                   Applied as differential collective between rotors
 * 
 * @note DCP authority scaled by H_DUAL_DCP parameter
 * @warning Excessive DCP can cause pitch-yaw coupling
 */
void move_actuators(float roll_out, float pitch_out, float coll_in, float yaw_out) override;
```

### Rotor Synchronization

#### Phase and Timing Control

Dual rotor systems require careful coordination:

- **Rotor Speed Matching**: Both rotors maintain identical RPM
- **Phase Relationship**: Critical for intermeshing configurations
- **Blade Timing**: Prevents rotor disc interference
- **Load Balancing**: Equal power distribution between rotors

### Safety Systems

#### Dual-Rotor Specific Checks

```cpp
/**
 * @brief Perform dual-rotor helicopter arming safety checks
 * 
 * @details Validates safety conditions specific to dual-rotor configurations:
 *          - Both swashplate systems functional
 *          - Rotor speed controller synchronization
 *          - Differential collective limits appropriate
 *          - Configuration parameter validation
 *          - Servo range verification for both swashplates
 * 
 * @param[in] buflen Maximum length of error message buffer
 * @param[out] buffer Buffer to store detailed error messages
 * 
 * @return true if all dual-rotor safety checks pass
 * @return false if safety issues detected (details in buffer)
 * 
 * @note Includes checks for both swashplate systems
 * @warning More complex than single rotor safety validation
 */
bool arming_checks(size_t buflen, char *buffer) const override;
```

### Parameters

#### Dual Rotor Configuration

| Parameter | Type | Description | Range | Default | Purpose |
|-----------|------|-------------|-------|---------|---------|
| **H_DUAL_MODE** | AP_Int8 | Dual rotor configuration mode | 0-2 | 0 | 0=Tandem, 1=Transverse, 2=Intermeshing |
| **H_DCP_SCALER** | AP_Float | Differential collective authority | 0.0-1.0 | 0.25 | Yaw control via DCP |

#### Swashplate Configuration

Each swashplate has independent configuration parameters:

**Front/Primary Swashplate (SW1):**
- Uses standard swashplate parameters (H_SW_*)
- Controls front rotor in tandem, left rotor in transverse
- Primary swashplate for synchronized control

**Rear/Secondary Swashplate (SW2):**  
- Independent parameter set with "_2" suffix
- Controls rear rotor in tandem, right rotor in transverse
- Secondary swashplate with differential control

| Parameter | Type | Description | Range | Default | Notes |
|-----------|------|-------------|-------|---------|-------|
| **H_SW2_TYPE** | AP_Int8 | Rear swashplate type | 0-5 | 0 | Usually matches front swashplate |
| **H_SW2_COL_DIR** | AP_Int8 | Rear collective direction | 0-1 | 0 | May differ from front for DCP |
| **H_SW2_S1_POS** | AP_Int16 | Rear servo 1 position | 0-3600 | 0 | Azimuth in decidegrees |
| **H_SW2_S2_POS** | AP_Int16 | Rear servo 2 position | 0-3600 | 1200 | Default 120° spacing |
| **H_SW2_S3_POS** | AP_Int16 | Rear servo 3 position | 0-3600 | 2400 | Default 240° spacing |

---

## AP_MotorsHeli_Quad Class

### Overview

**Purpose:** Collective pitch quadrotor helicopter implementation providing four-rotor control with variable pitch propellers and synchronized rotor speed management for maximum efficiency and control authority.

**Key Features:**
- Four independent collective pitch rotors
- Variable pitch control for each rotor
- Collective pitch mixing for attitude control
- Advanced motor mixing algorithms
- High-performance control for competitive and specialized applications

### Public Methods

#### Motor Control

```cpp
/**
 * @brief Set servo update rate for quad rotor system
 * 
 * @details Configures servo update rate for all four collective pitch servos
 *          and rotor speed controllers. Higher rates provide improved control
 *          precision for high-performance applications.
 * 
 * @param[in] speed_hz Servo update frequency in hertz
 *                    Typical range: 125-400 Hz for collective pitch quads
 *                    Higher rates recommended for aerobatic performance
 * 
 * @note Rate applies to all collective servos and ESCs simultaneously
 * @warning Very high rates may cause servo heating or control instability
 */
void set_update_rate(uint16_t speed_hz) override;
```

```cpp
/**
 * @brief Output calculated values to all motors and servos
 * 
 * @details Sends control signals to all four rotor systems including both
 *          collective pitch servos and rotor speed controllers. Applies
 *          final mixing and safety limits.
 * 
 * @note Called from main control loop after calculate_scalars()
 * @warning All four rotors must operate in synchronized fashion
 */
void output_to_motors() override;
```

### Collective Pitch Quad Theory

#### Control Methodology

Collective pitch quadrotors differ fundamentally from fixed-pitch multirotors:

**Traditional Quadrotor:**
- Speed control only (fixed pitch)
- Attitude control via differential motor speeds
- Limited efficiency across speed range
- Thrust limited by motor/prop combination

**Collective Pitch Quadrotor:**
- Constant rotor speed with variable pitch
- Attitude control via differential collective pitch
- High efficiency across entire flight envelope
- Thrust limited only by rotor disc loading

#### Control Mixing Implementation

```cpp
/**
 * @brief Calculate roll, pitch, and collective mixing factors
 * 
 * @details Computes how each rotor's collective pitch contributes to
 *          aircraft roll, pitch, yaw, and vertical control. Factors are
 *          based on rotor positions and rotation directions.
 * 
 * Mixing Matrix (typical quad configuration):
 * Motor 1 (front-right): +Roll, +Pitch, +Yaw, +Collective
 * Motor 2 (rear-left):   -Roll, -Pitch, +Yaw, +Collective  
 * Motor 3 (front-left):  -Roll, +Pitch, -Yaw, +Collective
 * Motor 4 (rear-right):  +Roll, -Pitch, -Yaw, +Collective
 * 
 * @note Rotor positions and directions determine mixing factors
 * @warning Incorrect mixing can cause control reversal or instability
 */
void calculate_roll_pitch_collective_factors();
```

### Advanced Control Features

#### Performance Optimization

Collective pitch quadrotors offer several advantages:

1. **Constant Efficiency**: Rotors operate at optimal RPM regardless of thrust requirement
2. **Negative Thrust**: Capability for inverted flight and aggressive maneuvers  
3. **Rapid Response**: Immediate thrust changes via collective rather than motor acceleration
4. **Autorotation**: Emergency descent capability with engine failure
5. **Scale Performance**: Better scaling to larger aircraft sizes

#### Motor Mixing Calculations

The quad collective pitch system uses sophisticated mixing:

```cpp
/**
 * @brief Update motor control based on rotor state
 * 
 * @details Controls rotor speed and collective pitch for all four motors
 *          based on current flight demands and rotor control state.
 *          Manages transition between stopped, idle, and active states.
 * 
 * @param[in] state Current rotor control state:
 *                  STOP - All rotors stopped
 *                  IDLE - Rotors at idle speed, minimal collective
 *                  ACTIVE - Full control authority available
 * 
 * @note All four rotors maintain synchronized operation
 * @warning State transitions must be coordinated across all rotors
 */
void update_motor_control(AP_MotorsHeli_RSC::RotorControlState state) override;
```

### Safety Systems

#### Quad-Specific Safety

```cpp
/**
 * @brief Calculate control scaling factors
 * 
 * @details Computes scaling factors for collective pitch control based on
 *          current flight conditions and safety limits. Ensures collective
 *          authority remains within safe mechanical limits.
 * 
 * @note Called regularly to update control authority limits
 * @warning Prevents collective pitch from exceeding servo or mechanical limits
 */
void calculate_scalars() override;
```

```cpp
/**
 * @brief Calculate armed state scaling factors
 * 
 * @details Updates control scaling factors that can change during armed
 *          operation including collective hover point and control authority
 *          adjustments based on flight conditions.
 * 
 * @note Only updates parameters safe to change during flight
 * @warning Critical for maintaining control authority throughout flight envelope
 */
void calculate_armed_scalars() override;
```

### Parameters

#### Collective Pitch Quad Configuration

| Parameter | Type | Description | Range | Default | Purpose |
|-----------|------|-------------|-------|---------|---------|
| **H_QUAD_COL_MIN** | AP_Int16 | Minimum collective servo position | 1100-1500 | 1100 | Lower collective limit |
| **H_QUAD_COL_MAX** | AP_Int16 | Maximum collective servo position | 1500-1900 | 1900 | Upper collective limit |

#### Motor Positioning

The quad system assumes standard motor layout:
- **Motor 1**: Front Right (CW rotation)
- **Motor 2**: Rear Left (CW rotation)  
- **Motor 3**: Front Left (CCW rotation)
- **Motor 4**: Rear Right (CCW rotation)

#### Advanced Tuning

Collective pitch quadrotors require specialized tuning:

1. **Collective Curves**: Individual pitch curves for each rotor
2. **Rotor Speed Sync**: Synchronized RPM across all four rotors
3. **Mixing Optimization**: Balanced control authority distribution
4. **Autorotation Setup**: Emergency descent configuration
5. **Performance Limits**: Maximum collective pitch angles and rates

---

## Integration Examples

### Basic Single Rotor Setup

```cpp
// Initialize single rotor helicopter
AP_MotorsHeli_Single heli_motors;

// Configure basic parameters
heli_motors.init(MOTOR_FRAME_HELI, MOTOR_FRAME_TYPE_HELI_SINGLE);
heli_motors.set_update_rate(125); // 125 Hz servo update rate

// Set main rotor to idle speed
heli_motors.set_desired_rotor_speed(0.1f);

// Wait for rotor runup
while (!heli_motors.rotor_runup_complete()) {
    // Monitor runup progress
    hal.scheduler->delay(100);
}

// Enable flight operations
heli_motors.set_collective_for_landing(false);
```

### Swashplate Configuration

```cpp
// Access swashplate system
AP_MotorsHeli_Swash& swash = heli_motors.get_swashplate();

// Configure H3 120-degree swashplate
swash.configure(); // Apply parameter settings

// Send control inputs (called from flight controller)
float roll_input = 0.1f;    // 10% right cyclic
float pitch_input = -0.05f;  // 5% forward cyclic  
float collective = 0.6f;     // 60% collective

swash.calculate(roll_input, pitch_input, collective);
swash.output(); // Send to servos
```

### Rotor Speed Controller Setup

```cpp
// Access main rotor RSC
AP_MotorsHeli_RSC& main_rsc = heli_motors.get_main_rotor();

// Configure for throttle curve mode
main_rsc.set_control_mode(ROTOR_CONTROL_MODE_THROTTLECURVE);

// Set collective input for throttle curve calculation
main_rsc.set_collective(0.5f); // 50% collective position

// Update RSC output
main_rsc.output(AP_MotorsHeli_RSC::RotorControlState::ACTIVE);

// Monitor rotor status
if (main_rsc.rotor_speed_above_critical()) {
    // Rotor ready for flight operations
}
```

### Dual Rotor Configuration

```cpp
// Initialize dual rotor helicopter
AP_MotorsHeli_Dual dual_heli;

// Configure for tandem operation
dual_heli.init(MOTOR_FRAME_HELI, MOTOR_FRAME_TYPE_HELI_DUAL);

// Apply control inputs with differential collective
float yaw_input = 0.2f; // 20% yaw command via DCP

dual_heli.move_actuators(0.0f, 0.0f, 0.5f, yaw_input);
```

## Error Handling and Diagnostics

### Common Safety Checks

```cpp
// Pre-flight safety validation
char error_buffer[256];
if (!heli_motors.arming_checks(sizeof(error_buffer), error_buffer)) {
    // Handle safety check failure
    hal.console->printf("Helicopter arming failed: %s\n", error_buffer);
    return false;
}

// Monitor rotor system health
if (!heli_motors.rotor_runup_complete() && armed_time > 15000) {
    // Rotor failed to reach operational speed
    handle_rotor_failure();
}

// Check for autorotation conditions
if (heli_motors.in_autorotation()) {
    // Aircraft in emergency autorotation
    execute_autorotation_procedures();
}
```

### Performance Monitoring

```cpp
// Monitor control system performance
uint32_t motor_mask = heli_motors.get_motor_mask();
float hover_collective = heli_motors.get_throttle_hover();
bool takeoff_collective = heli_motors.get_takeoff_collective();

// Log helicopter-specific data
Log_Write_Helicopter_Status(motor_mask, hover_collective, takeoff_collective);
```

---

## Conclusion

The ArduPilot helicopter motor control system provides comprehensive support for traditional swashplate helicopters, dual-rotor configurations, and collective pitch quadrotors. The modular architecture enables precise control of complex mechanical systems while maintaining safety and reliability requirements for autonomous flight operations.

Key architectural benefits:
- **Modular Design**: Separate classes for different helicopter configurations
- **Safety First**: Comprehensive pre-flight checks and operational monitoring  
- **Performance**: High-rate control loops for precision flight control
- **Flexibility**: Support for diverse helicopter configurations and setups
- **Maintainability**: Clear API boundaries and well-documented interfaces

For additional implementation details and parameter references, consult the individual source files and the ArduPilot parameter documentation.