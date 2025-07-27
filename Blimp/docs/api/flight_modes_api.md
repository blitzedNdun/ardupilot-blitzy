# Blimp Flight Modes API Reference

## Overview

The Blimp flight mode system provides a comprehensive framework for controlling autonomous and manual blimp operations through five distinct flight modes. This system is built on an object-oriented architecture with an abstract `Mode` base class and concrete implementations for each flight mode, ensuring consistent interfaces while enabling mode-specific behaviors.

The flight mode system handles real-time control at the main loop frequency (typically 100Hz or higher), processing pilot inputs, managing navigation algorithms, and interfacing with the blimp's propulsion and control systems through the Fins motor controller.

## Architecture

### Class Hierarchy

```mermaid
classDiagram
    class Mode {
        <<abstract>>
        +Number mode_enum
        +init(bool ignore_checks) bool
        +run()* void
        +requires_GPS()* bool
        +has_manual_throttle()* bool
        +allows_arming(bool from_gcs)* bool
        +is_autopilot() bool
        +name()* string
        +name4()* string
        +number()* Number
        +update_navigation() void
        +get_pilot_input(Vector3f&, float&) void
        -run_autopilot() void
        -is_disarmed_or_landed() bool
    }
    
    class ModeManual {
        +run() void
        +requires_GPS() bool
        +has_manual_throttle() bool
        +allows_arming(bool) bool
        +name() string
        +name4() string
        +number() Number
    }
    
    class ModeVelocity {
        +run() void
        +requires_GPS() bool
        +has_manual_throttle() bool
        +allows_arming(bool) bool
        +name() string
        +name4() string
        +number() Number
    }
    
    class ModeLoiter {
        -Vector3f target_pos
        -float target_yaw
        +init(bool ignore_checks) bool
        +run() void
        +requires_GPS() bool
        +has_manual_throttle() bool
        +allows_arming(bool) bool
        +name() string
        +name4() string
        +number() Number
    }
    
    class ModeLand {
        +run() void
        +requires_GPS() bool
        +has_manual_throttle() bool
        +allows_arming(bool) bool
        +name() string
        +name4() string
        +number() Number
    }
    
    class ModeRTL {
        +init(bool ignore_checks) bool
        +run() void
        +requires_GPS() bool
        +has_manual_throttle() bool
        +allows_arming(bool) bool
        +name() string
        +name4() string
        +number() Number
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeVelocity
    Mode <|-- ModeLoiter
    Mode <|-- ModeLand
    Mode <|-- ModeRTL
```

### Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> LAND : System Boot
    
    LAND --> MANUAL : Manual Switch
    LAND --> VELOCITY : RC/GCS Command
    LAND --> LOITER : RC/GCS Command
    LAND --> RTL : Failsafe/GCS Command
    
    MANUAL --> LAND : Emergency/Low Battery
    MANUAL --> VELOCITY : RC/GCS Command
    MANUAL --> LOITER : RC/GCS Command  
    MANUAL --> RTL : RC/GCS Command
    
    VELOCITY --> MANUAL : RC Override
    VELOCITY --> LAND : Emergency/Low Battery
    VELOCITY --> LOITER : RC/GCS Command
    VELOCITY --> RTL : Failsafe/GCS Command
    
    LOITER --> MANUAL : RC Override
    LOITER --> VELOCITY : RC/GCS Command
    LOITER --> LAND : Emergency/Low Battery
    LOITER --> RTL : Failsafe/GCS Command
    
    RTL --> MANUAL : RC Override
    RTL --> LAND : Mission Complete/Emergency
    RTL --> LOITER : Mission Pause
    RTL --> VELOCITY : Manual Intervention
    
    note right of LAND
        Safety mode - always accessible
        Stops all movement
        Disables arming
    end note
    
    note right of RTL
        Returns to origin (0,0,0)
        Requires GPS lock
        Automatic navigation
    end note
```

## Mode Base Class API

### Class: Mode

The abstract `Mode` class provides the foundation for all flight modes, defining essential virtual methods and common functionality shared across all implementations.

```cpp
/**
 * @brief Abstract base class for all blimp flight modes
 * 
 * @details The Mode class defines the interface and common functionality for all
 *          blimp flight modes. Each mode must implement the pure virtual methods
 *          to define mode-specific behavior while inheriting shared navigation
 *          and pilot input processing capabilities.
 * 
 * @note This class cannot be instantiated directly - use concrete implementations
 * @warning Mode transitions must validate GPS requirements and arming constraints
 */
class Mode
```

#### Mode Enumeration

```cpp
/**
 * @brief Flight mode identifiers
 * 
 * @details Enumeration defining all available flight modes with unique numeric
 *          identifiers used for mode switching and telemetry reporting.
 */
enum class Number : uint8_t {
    LAND =          0,  ///< Emergency stop mode - stops all movement
    MANUAL =        1,  ///< Direct pilot control mode
    VELOCITY =      2,  ///< Velocity-controlled flight mode
    LOITER =        3,  ///< Position hold mode with pilot input
    RTL =           4,  ///< Return to launch mode (origin navigation)
};
```

#### Core Virtual Methods

##### init()

```cpp
/**
 * @brief Initialize flight mode when switching from another mode
 * 
 * @details Called during mode transitions to perform mode-specific initialization
 *          such as setting target positions, validating prerequisites, and
 *          configuring control parameters.
 * 
 * @param[in] ignore_checks Skip safety validation checks (typically when disarmed)
 * 
 * @return true if initialization successful, false if mode change should be rejected
 * 
 * @note Default implementation returns true (no initialization required)
 * @warning Failure to initialize properly may result in unexpected vehicle behavior
 */
virtual bool init(bool ignore_checks) { return true; }
```

##### run()

```cpp
/**
 * @brief Execute mode-specific control logic
 * 
 * @details Called at main loop frequency (typically 100Hz+) to implement the
 *          core control algorithms for each flight mode. This method processes
 *          pilot inputs, executes navigation algorithms, and outputs motor commands.
 * 
 * @note This is a pure virtual function - must be implemented by all concrete modes
 * @warning This method must execute within real-time constraints (<10ms typical)
 */
virtual void run() = 0;
```

##### requires_GPS()

```cpp
/**
 * @brief Check if mode requires GPS lock for safe operation
 * 
 * @details Returns whether the flight mode requires a valid GPS position fix
 *          to operate safely. Used by mode transition logic to prevent
 *          switching to GPS-dependent modes when position is unavailable.
 * 
 * @return true if GPS lock required, false if mode can operate without GPS
 * 
 * @note GPS requirement is enforced during mode transitions when armed
 * @warning GPS-dependent modes may become unstable if GPS is lost during flight
 */
virtual bool requires_GPS() const = 0;
```

##### has_manual_throttle()

```cpp
/**
 * @brief Check if mode uses direct manual throttle control
 * 
 * @details Indicates whether the pilot has direct control over vertical thrust
 *          (throttle) or if the mode uses automated altitude/vertical control.
 *          Used for mode transition safety checks and control authority determination.
 * 
 * @return true if pilot has direct throttle control, false for automated control
 * 
 * @note Manual throttle modes require pilot skill for altitude management
 * @warning Transition from automated to manual throttle requires altitude estimation
 */
virtual bool has_manual_throttle() const = 0;
```

##### allows_arming()

```cpp
/**
 * @brief Check if mode permits vehicle arming
 * 
 * @details Determines whether the vehicle can be armed in this flight mode.
 *          Some modes (like LAND) prevent arming for safety reasons.
 * 
 * @param[in] from_gcs true if arming request originates from ground control station
 * 
 * @return true if arming is permitted, false if arming should be blocked
 * 
 * @note GCS arming may have different restrictions than RC arming
 * @warning Modes that prevent arming are typically used for emergency situations
 */
virtual bool allows_arming(bool from_gcs) const = 0;
```

#### Navigation and Control Methods

##### update_navigation()

```cpp
/**
 * @brief Update navigation algorithms and autopilot logic
 * 
 * @details Executes high-level navigation decisions and autopilot algorithms.
 *          Called as part of the main control loop to update navigation state
 *          and make strategic flight path decisions.
 * 
 * Source: Blimp/mode.cpp:152-156
 */
void update_navigation();
```

##### get_pilot_input()

```cpp
/**
 * @brief Process RC transmitter input and convert to control commands
 * 
 * @details Reads RC channel inputs and converts them to normalized control
 *          values for use by flight mode control algorithms. Handles failsafe
 *          conditions by zeroing all inputs when radio is lost.
 * 
 * @param[out] pilot 3D vector of pilot input commands (normalized -1.0 to 1.0)
 *                   - pilot.x: Front/back control (pitch equivalent)
 *                   - pilot.y: Left/right control (roll equivalent)  
 *                   - pilot.z: Up/down control (throttle equivalent, inverted)
 * @param[out] yaw Yaw control input (normalized -1.0 to 1.0)
 * 
 * @note RC inputs are scaled by RC_SCALE constant for normalization
 * @warning Returns zero inputs during radio failsafe conditions
 * 
 * Source: Blimp/mode.cpp:159-175
 */
void get_pilot_input(Vector3f &pilot, float &yaw);
```

#### Utility Methods

##### is_disarmed_or_landed()

```cpp
/**
 * @brief Check if vehicle is in a safe disarmed or landed state
 * 
 * @details Determines if the vehicle is disarmed, not auto-armed, or has
 *          completed landing. Used for safety checks and mode transitions.
 * 
 * @return true if vehicle is safe (disarmed or landed), false if actively flying
 * 
 * Source: Blimp/mode.cpp:177-183
 */
bool is_disarmed_or_landed() const;
```

### Mode Transition System

#### set_mode()

```cpp
/**
 * @brief Change flight mode with comprehensive safety validation
 * 
 * @details Performs mode transition with extensive safety checks including GPS
 *          requirements, altitude estimation, and mode-specific initialization.
 *          Validates prerequisites before switching and handles transition failures.
 * 
 * @param[in] mode Target flight mode to switch to
 * @param[in] reason Reason for mode change (logged for analysis)
 * 
 * @return true if mode change successful, false if transition rejected
 * 
 * @note Mode changes are logged and trigger telemetry notifications
 * @warning Failed mode changes are logged as errors for analysis
 * 
 * Source: Blimp/mode.cpp:60-119
 */
bool set_mode(Mode::Number mode, ModeReason reason);
```

**Mode Transition Safety Checks:**

1. **Duplicate Mode Check**: Returns immediately if already in target mode
2. **Valid Mode Validation**: Ensures target mode exists and is implemented
3. **GPS Requirement Check**: Validates GPS lock for GPS-dependent modes when armed
4. **Altitude Estimation Check**: Ensures altitude data available when transitioning from manual to automated throttle
5. **Mode Initialization**: Calls target mode's `init()` method with safety validation
6. **Cleanup and Update**: Performs cleanup of previous mode and updates system state

**ModeReason Enumeration:**
- `UNKNOWN`: Unspecified reason
- `RC_COMMAND`: RC transmitter mode switch
- `GCS_COMMAND`: Ground control station command
- `RADIO_FAILSAFE`: RC signal loss
- `BATTERY_FAILSAFE`: Low battery condition
- `GCS_FAILSAFE`: GCS communication loss
- `EKF_FAILSAFE`: Navigation filter failure
- `GPS_GLITCH`: GPS accuracy degradation
- `MISSION_END`: Autonomous mission completion

## Concrete Mode Implementations

### ModeManual

Direct pilot control mode providing unprocessed pilot inputs to motor outputs.

```cpp
/**
 * @brief Manual flight mode with direct pilot control
 * 
 * @details Provides direct pilot control over all vehicle axes without any
 *          automated assistance. Pilot inputs are passed directly to motor
 *          outputs with minimal processing, requiring skilled piloting.
 * 
 * @note Does not require GPS and allows arming from any source
 * @warning Requires skilled pilot as no stabilization assistance is provided
 */
class ModeManual : public Mode
```

#### Characteristics

| Property | Value | Description |
|----------|-------|-------------|
| **GPS Required** | `false` | Can operate without position fix |
| **Manual Throttle** | `true` | Direct pilot throttle control |
| **Allows Arming** | `true` | Can arm from RC or GCS |
| **Update Rate** | Main loop frequency | Real-time pilot input processing |

#### Control Algorithm

```cpp
/**
 * @brief Execute manual control with direct input mapping
 * 
 * @details Processes pilot inputs and maps them directly to motor outputs
 *          without any automated assistance or limiting. Provides immediate
 *          response to pilot commands.
 * 
 * Control Mapping:
 * - motors->right_out = pilot.y (lateral movement)
 * - motors->front_out = pilot.x (longitudinal movement)  
 * - motors->yaw_out = pilot_yaw (rotational movement)
 * - motors->down_out = pilot.z (vertical movement)
 * 
 * @note Zero latency between pilot input and motor output
 * @warning No input limiting or safety bounds applied
 * 
 * Source: Blimp/mode_manual.cpp:7-16
 */
void run() override;
```

#### Usage Example

```cpp
// Switch to manual mode via RC command
if (blimp.set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND)) {
    // Manual mode active - pilot has direct control
    // No GPS required, immediate response to pilot inputs
    gcs().send_text(MAV_SEVERITY_INFO, "Manual mode active");
}
```

### ModeVelocity

Velocity-controlled flight mode with pilot input commanding desired velocities.

```cpp
/**
 * @brief Velocity control flight mode
 * 
 * @details Interprets pilot inputs as desired velocity commands rather than
 *          direct motor outputs. Provides assisted flight with velocity limiting
 *          and coordinate frame transformation support.
 * 
 * @note Requires GPS for velocity estimation and navigation frame reference
 * @warning GPS loss will cause mode transition failure if armed
 */
class ModeVelocity : public Mode
```

#### Characteristics

| Property | Value | Description |
|----------|-------|-------------|
| **GPS Required** | `true` | Needs position for velocity estimation |
| **Manual Throttle** | `false` | Automated velocity control |
| **Allows Arming** | `true` | Can arm with valid GPS |
| **Update Rate** | Main loop frequency | Real-time velocity control |

#### Control Algorithm

```cpp
/**
 * @brief Execute velocity control with pilot input scaling
 * 
 * @details Converts pilot inputs to desired velocity commands with configurable
 *          maximum velocities. Supports body-frame and earth-frame input modes
 *          through the simple_mode parameter.
 * 
 * Velocity Scaling:
 * - target_vel.x = pilot.x * g.max_vel_xy (forward/back velocity)
 * - target_vel.y = pilot.y * g.max_vel_xy (left/right velocity)
 * - target_vel.z = pilot.z * g.max_vel_z (up/down velocity)
 * - target_vel_yaw = pilot_yaw * g.max_vel_yaw (yaw rate)
 * 
 * Frame Transformation:
 * - simple_mode == 0: Body-frame input (rotated to earth frame)
 * - simple_mode != 0: Earth-frame input (no rotation)
 * 
 * @note Velocity limits prevent excessive speeds and provide safety bounds
 * @warning Body-frame mode requires proper heading reference for transformation
 * 
 * Source: Blimp/mode_velocity.cpp:9-24
 */
void run() override;
```

#### Configuration Parameters

| Parameter | Type | Range | Description |
|-----------|------|-------|-------------|
| `g.max_vel_xy` | float | 0.1-20.0 m/s | Maximum horizontal velocity |
| `g.max_vel_z` | float | 0.1-10.0 m/s | Maximum vertical velocity |  
| `g.max_vel_yaw` | float | 10-360 deg/s | Maximum yaw rate |
| `g.simple_mode` | uint8_t | 0-1 | Input frame (0=body, 1=earth) |

#### Usage Example

```cpp
// Switch to velocity mode with GPS validation
if (blimp.position_ok() && 
    blimp.set_mode(Mode::Number::VELOCITY, ModeReason::RC_COMMAND)) {
    // Configure velocity limits
    blimp.g.max_vel_xy = 5.0f;  // 5 m/s horizontal
    blimp.g.max_vel_z = 2.0f;   // 2 m/s vertical
    blimp.g.max_vel_yaw = 90.0f; // 90 deg/s yaw rate
    gcs().send_text(MAV_SEVERITY_INFO, "Velocity mode active");
}
```

### ModeLoiter

Position hold mode maintaining current position with pilot input adjustments.

```cpp
/**
 * @brief Position hold mode with pilot position adjustments
 * 
 * @details Maintains current position and heading while allowing pilot to make
 *          incremental position adjustments. Implements position lag limiting
 *          to prevent excessive target position deviation.
 * 
 * @note Requires GPS for position reference and control
 * @warning Large position errors may cause unpredictable behavior
 */
class ModeLoiter : public Mode
```

#### Characteristics

| Property | Value | Description |
|----------|-------|-------------|
| **GPS Required** | `true` | Essential for position control |
| **Manual Throttle** | `false` | Automated position control |
| **Allows Arming** | `true` | Can arm with valid GPS |
| **Update Rate** | Main loop frequency | Real-time position control |

#### State Variables

```cpp
/**
 * @brief Target position in NED (North-East-Down) frame
 * 
 * @details 3D position target maintained by loiter mode controller.
 *          Updated incrementally based on pilot inputs with lag limiting.
 */
Vector3f target_pos;

/**
 * @brief Target heading in radians
 * 
 * @details Desired heading angle updated incrementally by pilot yaw inputs
 *          with wraparound handling for continuous rotation.
 */  
float target_yaw;
```

#### Initialization

```cpp
/**
 * @brief Initialize loiter mode with current position and heading
 * 
 * @details Sets initial target position to current vehicle position and
 *          target heading to current vehicle heading, providing bumpless
 *          transfer from previous mode.
 * 
 * @param[in] ignore_checks Unused in this implementation
 * 
 * @return true Always successful
 * 
 * @note Captures current state as initial target to prevent sudden movement
 * 
 * Source: Blimp/mode_loiter.cpp:9-15
 */
bool init(bool ignore_checks) override;
```

#### Control Algorithm

```cpp
/**
 * @brief Execute position hold with incremental pilot adjustments
 * 
 * @details Maintains target position while allowing pilot to make small
 *          incremental adjustments. Implements position lag limiting to
 *          prevent target position from getting too far ahead of actual position.
 * 
 * Position Lag Limiting (POS_LAG = 1 second):
 * - Only update target if |target - current| < max_velocity * POS_LAG
 * - Prevents excessive position errors that could cause instability
 * 
 * Pilot Input Scaling:
 * - pilot.x *= g.max_pos_xy * dt (position adjustment rate)
 * - pilot.y *= g.max_pos_xy * dt
 * - pilot.z *= g.max_pos_z * dt  
 * - pilot_yaw *= g.max_pos_yaw * dt
 * 
 * @note dt is loop time for consistent adjustment rates regardless of frequency
 * @warning Position lag limits prevent large position jumps but may limit responsiveness
 * 
 * Source: Blimp/mode_loiter.cpp:18-49
 */
void run() override;
```

#### Configuration Parameters

| Parameter | Type | Range | Description |
|-----------|------|-------|-------------|
| `g.max_pos_xy` | float | 0.1-10.0 m/s | Maximum horizontal position adjustment rate |
| `g.max_pos_z` | float | 0.1-5.0 m/s | Maximum vertical position adjustment rate |
| `g.max_pos_yaw` | float | 10-180 deg/s | Maximum heading adjustment rate |
| `g.simple_mode` | uint8_t | 0-1 | Input frame (0=body, 1=earth) |
| `POS_LAG` | float | 1.0 s | Position lag limit (compile-time constant) |

#### Usage Example

```cpp
// Switch to loiter mode for position hold
if (blimp.position_ok() && 
    blimp.set_mode(Mode::Number::LOITER, ModeReason::GCS_COMMAND)) {
    // Configure position adjustment rates
    blimp.g.max_pos_xy = 2.0f;   // 2 m/s adjustment rate
    blimp.g.max_pos_z = 1.0f;    // 1 m/s vertical rate
    blimp.g.max_pos_yaw = 45.0f; // 45 deg/s heading rate
    gcs().send_text(MAV_SEVERITY_INFO, "Loiter mode - position hold active");
}
```

### ModeLand

Emergency landing mode that stops all movement and prevents arming.

```cpp
/**
 * @brief Emergency landing mode for safe vehicle shutdown
 * 
 * @details Safety mode that immediately stops all vehicle movement and prevents
 *          arming. Used for emergency situations, failsafe conditions, and
 *          normal landing procedures.
 * 
 * @note Does not require GPS - can be used in any condition
 * @warning Prevents arming to maintain safe state
 */
class ModeLand : public Mode
```

#### Characteristics

| Property | Value | Description |
|----------|-------|-------------|
| **GPS Required** | `false` | Works without position reference |
| **Manual Throttle** | `true` | Direct control (though zeroed) |
| **Allows Arming** | `false` | Prevents arming for safety |
| **Update Rate** | Main loop frequency | Immediate motor shutdown |

#### Control Algorithm

```cpp
/**
 * @brief Execute emergency stop by zeroing all motor outputs
 * 
 * @details Immediately stops all vehicle movement by setting all motor
 *          outputs to zero. Provides instant response for emergency situations.
 * 
 * Motor Output Zeroing:
 * - motors->right_out = 0 (no lateral movement)
 * - motors->front_out = 0 (no longitudinal movement)
 * - motors->yaw_out = 0 (no rotational movement)  
 * - motors->down_out = 0 (no vertical movement)
 * 
 * @note Provides immediate safety response with zero latency
 * @warning Complete loss of control authority - vehicle will drift with wind/current
 * 
 * Source: Blimp/mode_land.cpp:7-14
 */
void run() override;
```

#### Failsafe Integration

```cpp
/**
 * @brief Set land mode during failsafe conditions with pilot notification
 * 
 * @details Wrapper function for entering land mode during failsafe situations.
 *          Triggers notification events to alert pilot of emergency condition.
 * 
 * @param[in] reason Failsafe reason code for logging and analysis
 * 
 * @note Always triggers AP_Notify::events.failsafe_mode_change alert
 * @warning Used by failsafe system - should not be called directly
 * 
 * Source: Blimp/mode_land.cpp:18-24
 */
void set_mode_land_failsafe(ModeReason reason);
```

#### Usage Example

```cpp
// Emergency landing activation
if (blimp.battery.capacity_remaining_pct() < 10) {
    // Low battery - force landing mode
    blimp.set_mode_land_failsafe(ModeReason::BATTERY_FAILSAFE);
    gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY LANDING - Low Battery");
}

// Manual landing
if (blimp.set_mode(Mode::Number::LAND, ModeReason::GCS_COMMAND)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Landing mode - all movement stopped");
}
```

### ModeRTL

Return to launch mode providing autonomous navigation to origin position.

```cpp
/**
 * @brief Return to launch mode for autonomous return navigation
 * 
 * @details Automatically navigates the vehicle back to the origin position
 *          (0,0,0 in NED frame) using the position control system. Provides
 *          autonomous return capability for failsafe and normal operations.
 * 
 * @note Requires GPS for navigation to target position
 * @warning GPS loss during RTL may cause navigation failure
 */
class ModeRTL : public Mode
```

#### Characteristics

| Property | Value | Description |
|----------|-------|-------------|
| **GPS Required** | `true` | Essential for navigation |
| **Manual Throttle** | `false` | Automated navigation control |
| **Allows Arming** | `true` | Can arm for return flight |
| **Update Rate** | Main loop frequency | Real-time navigation control |

#### Initialization

```cpp
/**
 * @brief Initialize RTL mode for return navigation
 * 
 * @details Simple initialization that always succeeds. Navigation target
 *          is set in the run() method to origin coordinates.
 * 
 * @param[in] ignore_checks Unused in this implementation
 * 
 * @return true Always successful
 * 
 * @note No complex initialization required - target is fixed at origin
 * 
 * Source: Blimp/mode_rtl.cpp:9-12
 */
bool init(bool ignore_checks) override;
```

#### Control Algorithm

```cpp  
/**
 * @brief Execute return to launch navigation to origin
 * 
 * @details Commands the loiter controller to navigate to the origin position
 *          (0,0,0) in the NED coordinate frame with zero target heading.
 *          Uses the same position control system as loiter mode.
 * 
 * Navigation Target:
 * - target_pos = {0,0,0} (origin in NED frame)
 * - target_yaw = 0 (north-facing heading)
 * - No position holds or overrides enabled
 * 
 * @note Uses existing loiter position controller for consistent navigation behavior
 * @warning Navigation accuracy depends on GPS precision and EKF performance
 * 
 * Source: Blimp/mode_rtl.cpp:15-20
 */
void run() override;
```

#### Usage Example  

```cpp
// RTL activation during failsafe
if (blimp.failsafe.gcs && blimp.position_ok()) {
    if (blimp.set_mode(Mode::Number::RTL, ModeReason::GCS_FAILSAFE)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "RTL activated - returning to launch");
    } else {
        // RTL failed - fallback to land mode
        blimp.set_mode_land_failsafe(ModeReason::GCS_FAILSAFE);
    }
}

// Manual RTL command
if (blimp.set_mode(Mode::Number::RTL, ModeReason::RC_COMMAND)) {
    float distance_to_home = blimp.get_distance_NED_origin();
    gcs().send_text(MAV_SEVERITY_INFO, "RTL active - %.1fm to home", distance_to_home);
}
```

## Integration with Vehicle Systems

### Motor Control Interface

The flight mode system interfaces with the vehicle's propulsion system through the `Fins` motor controller class:

```cpp
/**
 * @brief Motor output interface for blimp control
 * 
 * @details Flight modes set desired outputs for each control axis through
 *          the motors object. Values are typically normalized to ±1.0 range.
 */
struct MotorInterface {
    float right_out;  ///< Lateral (roll) control output
    float front_out;  ///< Longitudinal (pitch) control output  
    float yaw_out;    ///< Rotational (yaw) control output
    float down_out;   ///< Vertical (throttle) control output
};
```

### Navigation System Integration

GPS-dependent modes integrate with the navigation subsystem:

```cpp
/**
 * @brief Position control integration for autonomous modes
 * 
 * @details GPS-dependent modes use the loiter position controller for
 *          accurate position and velocity control with configurable parameters.
 */
class LoiterInterface {
    /**
     * @brief Execute position control with target position and heading
     * 
     * @param[in] target_pos Target position in NED frame (meters)
     * @param[in] target_yaw Target heading in radians
     * @param[in] flags Control flags for axis enabling/disabling
     */
    void run(const Vector3f& target_pos, float target_yaw, const Vector4b& flags);
    
    /**
     * @brief Execute velocity control with target velocities
     * 
     * @param[in] target_vel Target velocity in NED frame (m/s)
     * @param[in] target_yaw_rate Target yaw rate (rad/s)
     * @param[in] flags Control flags for axis enabling/disabling  
     */
    void run_vel(const Vector3f& target_vel, float target_yaw_rate, const Vector4b& flags);
};
```

## Safety and Error Handling

### GPS Validation

```cpp
/**
 * @brief Validate GPS position quality for navigation modes
 * 
 * @details Checks GPS lock status, accuracy, and position validity before
 *          allowing transitions to GPS-dependent modes.
 * 
 * @return true if GPS position is suitable for navigation
 */
bool position_ok() const;
```

### Altitude Estimation

```cpp
/**
 * @brief Validate altitude estimation for control transitions
 * 
 * @details Ensures altitude data is available when transitioning from
 *          manual throttle to automated altitude control modes.
 * 
 * @return true if altitude estimation is reliable
 */
bool ekf_alt_ok() const;
```

### Mode Transition Validation Flow

```mermaid
flowchart TD
    A[Mode Change Request] --> B{Already in Target Mode?}
    B -->|Yes| C[Update Reason & Return Success]
    B -->|No| D{Valid Mode Number?}
    
    D -->|No| E[Log Error & Return Failure]
    D -->|Yes| F{Armed State Check}
    
    F -->|Disarmed| G[Skip Safety Checks]
    F -->|Armed| H{GPS Required?}
    
    H -->|Yes| I{GPS Position OK?}
    H -->|No| J{Altitude Check Needed?}
    
    I -->|No| K[Log GPS Error & Fail]
    I -->|Yes| J
    
    J -->|Yes| L{EKF Altitude OK?}
    J -->|No| M[Initialize New Mode]
    
    L -->|No| N[Log Altitude Error & Fail]
    L -->|Yes| M
    
    G --> M
    M --> O{Mode Init Success?}
    
    O -->|No| P[Log Init Error & Fail]
    O -->|Yes| Q[Exit Previous Mode]
    
    Q --> R[Update Mode State]
    R --> S[Log Mode Change]
    S --> T[Send Telemetry]
    T --> U[Notify Flight Mode]
    U --> V[Return Success]
    
    K --> W[Return Failure]
    N --> W
    P --> W
    E --> W
```

## Performance Characteristics

### Update Rates and Timing

| Component | Frequency | Typical Execution Time | Critical Path |
|-----------|-----------|----------------------|---------------|
| **Mode.run()** | 100Hz+ | <1ms | Yes - real-time control |
| **get_pilot_input()** | 100Hz+ | <0.1ms | Yes - input processing |
| **update_navigation()** | 50Hz | <0.5ms | Moderate - guidance |
| **Mode transitions** | On-demand | <5ms | No - non-real-time |

### Memory Usage

| Component | RAM Usage | Flash Usage | Notes |
|-----------|-----------|-------------|-------|
| **Mode base class** | ~200 bytes | ~2KB | Virtual function table |
| **Mode instances** | ~50 bytes each | ~1KB each | Lightweight objects |
| **Mode switching** | ~100 bytes | ~3KB | Transition logic |
| **Total system** | ~500 bytes | ~10KB | Complete mode system |

### CPU Performance Requirements

- **Critical Loop Performance**: <1ms execution time for run() methods
- **Mode Transition Overhead**: <5ms for complete mode change including validation
- **Memory Access Pattern**: Sequential access optimized for cache efficiency
- **Real-time Constraints**: All mode operations must complete within loop time budget

## Usage Examples and Best Practices

### RC Mode Switching

```cpp
// Configure RC channel for mode switching
void setup_mode_switching() {
    // Assign RC channel 5 for mode switching with discrete positions
    RC_Channel* mode_chan = rc().channel(4); // Channel 5 (0-indexed)
    
    // Configure mode switch positions (PWM values)
    // 1000-1200: LAND mode
    // 1200-1400: MANUAL mode  
    // 1400-1600: VELOCITY mode
    // 1600-1800: LOITER mode
    // 1800-2000: RTL mode
    
    if (mode_chan->get_radio_in() < 1200) {
        blimp.set_mode(Mode::Number::LAND, ModeReason::RC_COMMAND);
    } else if (mode_chan->get_radio_in() < 1400) {
        blimp.set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND);
    } else if (mode_chan->get_radio_in() < 1600) {
        blimp.set_mode(Mode::Number::VELOCITY, ModeReason::RC_COMMAND);
    } else if (mode_chan->get_radio_in() < 1800) {
        blimp.set_mode(Mode::Number::LOITER, ModeReason::RC_COMMAND);
    } else {
        blimp.set_mode(Mode::Number::RTL, ModeReason::RC_COMMAND);
    }
}
```

### GCS Mode Commands

```cpp
// Handle MAVLink mode change commands
void handle_command_set_mode(const mavlink_command_long_t& packet) {
    Mode::Number new_mode = static_cast<Mode::Number>(packet.param1);
    
    // Validate mode number
    if (blimp.mode_from_mode_num(new_mode) == nullptr) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Invalid mode: %d", (int)new_mode);
        return;
    }
    
    // Attempt mode change
    if (blimp.set_mode(new_mode, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Mode changed to %s", 
                       blimp.flightmode->name());
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mode change to %s failed", 
                       blimp.mode_from_mode_num(new_mode)->name());
    }
}
```

### Failsafe Integration

```cpp
// Implement comprehensive failsafe mode selection
void handle_failsafe_condition(ModeReason reason) {
    // Priority order for failsafe modes based on available systems
    
    if (blimp.position_ok() && reason != ModeReason::GPS_GLITCH) {
        // GPS available - use RTL for return to launch
        if (blimp.set_mode(Mode::Number::RTL, reason)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: RTL activated");
            return;
        }
    }
    
    if (blimp.position_ok()) {
        // GPS available but RTL failed - try loiter
        if (blimp.set_mode(Mode::Number::LOITER, reason)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: Loiter activated");  
            return;
        }
    }
    
    // No GPS or position modes failed - use manual if pilot available
    if (!blimp.failsafe.radio && 
        blimp.set_mode(Mode::Number::MANUAL, reason)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Failsafe: Manual control");
        return;
    }
    
    // Last resort - land mode stops all movement
    blimp.set_mode_land_failsafe(reason);
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Failsafe: Emergency landing");
}
```

### Parameter Configuration

```cpp
// Configure mode-specific parameters for optimal performance
void configure_flight_modes() {
    // Velocity mode parameters
    blimp.g.max_vel_xy = 5.0f;      // 5 m/s horizontal speed limit
    blimp.g.max_vel_z = 2.0f;       // 2 m/s vertical speed limit  
    blimp.g.max_vel_yaw = 90.0f;    // 90 deg/s yaw rate limit
    
    // Loiter mode parameters  
    blimp.g.max_pos_xy = 3.0f;      // 3 m/s position adjustment rate
    blimp.g.max_pos_z = 1.5f;       // 1.5 m/s vertical adjustment rate
    blimp.g.max_pos_yaw = 45.0f;    // 45 deg/s heading adjustment rate
    
    // Input mode configuration
    blimp.g.simple_mode = 0;        // 0=body frame, 1=earth frame input
    
    // Validate parameter ranges
    if (blimp.g.max_vel_xy < 0.1f || blimp.g.max_vel_xy > 20.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Invalid max_vel_xy: %.1f", 
                       blimp.g.max_vel_xy);
    }
}
```

### Performance Monitoring

```cpp
// Monitor mode performance and detect issues
void monitor_mode_performance() {
    static uint32_t last_mode_change = 0;
    static uint32_t mode_change_count = 0;
    
    // Detect excessive mode switching (potential instability)
    uint32_t now = AP_HAL::millis();
    if (blimp.control_mode != Mode::Number::LAND && 
        now - last_mode_change < 1000) { // Less than 1 second
        mode_change_count++;
        if (mode_change_count > 5) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Excessive mode switching detected");
            // Force stable mode
            blimp.set_mode_land_failsafe(ModeReason::UNKNOWN);
        }
    } else {
        mode_change_count = 0;
    }
    last_mode_change = now;
    
    // Monitor GPS-dependent mode health
    if (blimp.flightmode->requires_GPS() && !blimp.position_ok()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, 
                       "GPS lost in GPS-dependent mode!");
        handle_failsafe_condition(ModeReason::GPS_GLITCH);
    }
    
    // Monitor control loop performance
    float loop_time = blimp.scheduler.get_last_loop_time_s();
    if (loop_time > 0.02f) { // >20ms loop time
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Slow control loop: %.1fms", loop_time * 1000);
    }
}
```

## References

### Source Files
- `Blimp/mode.h` - Mode class definitions and interfaces
- `Blimp/mode.cpp` - Base mode implementation and transition logic
- `Blimp/mode_manual.cpp` - Manual mode implementation
- `Blimp/mode_velocity.cpp` - Velocity mode implementation  
- `Blimp/mode_loiter.cpp` - Loiter mode implementation
- `Blimp/mode_land.cpp` - Land mode implementation
- `Blimp/mode_rtl.cpp` - RTL mode implementation

### Related Systems
- `Blimp/Blimp.h` - Main blimp class and system integration
- `libraries/AC_Loiter/` - Position and velocity control algorithms
- `libraries/AP_Motors/` - Motor output and mixing algorithms
- `libraries/RC_Channel/` - RC input processing and calibration
- `libraries/AP_AHRS/` - Attitude and heading reference system
- `libraries/AP_InertialNav/` - Inertial navigation and position estimation

### Configuration Parameters  
- `FLTMODE_CH` - RC channel for flight mode selection
- `FLTMODE1-6` - Flight mode assignments for RC positions
- `SIMPLE_MODE` - Input coordinate frame selection
- Velocity limits: `max_vel_xy`, `max_vel_z`, `max_vel_yaw`
- Position limits: `max_pos_xy`, `max_pos_z`, `max_pos_yaw`

This comprehensive API reference provides complete documentation for the Blimp flight mode system, covering all interfaces, safety considerations, and usage patterns required for effective integration and operation.