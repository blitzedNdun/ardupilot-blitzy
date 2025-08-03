# AntennaTracker Arming System API Documentation

## Overview

The AntennaTracker arming system provides safety interlocks and servo control management for antenna tracking operations. Unlike other ArduPilot vehicles, the AntennaTracker has a simplified arming model focused on servo safety and operational readiness rather than flight-critical safety checks.

**Source References:**
- Header: `AntennaTracker/AP_Arming_Tracker.h`
- Base Class: `libraries/AP_Arming/AP_Arming.h`
- Implementation Context: `AntennaTracker/Tracker.h`, `AntennaTracker/system.cpp`, `AntennaTracker/tracking.cpp`

## Architecture Overview

```mermaid
graph TB
    subgraph "AntennaTracker Arming Architecture"
        AT[AP_Arming_Tracker] --> AB[AP_Arming Base Class]
        AB --> HAL[HAL Soft Armed State]
        AT --> TC[Tracker Class]
        TC --> SC[Servo Control]
        TC --> SS[Safety Switches]
        
        subgraph "Safety Interlocks"
            SW[Safety Switch State]
            SA[Soft Armed State]
            SD[Startup Delay]
            MC[Mode Controls]
        end
        
        HAL --> SW
        HAL --> SA
        TC --> SD
        TC --> MC
        
        SC --> SO[Servo Outputs]
        SW --> SO
        SA --> SO
    end
```

## Classes

### AP_Arming_Tracker

**Location:** `AntennaTracker/AP_Arming_Tracker.h`

#### Class Declaration

```cpp
/**
 * @brief Arming system for AntennaTracker
 * 
 * @details This class extends AP_Arming to provide the arming singleton
 *          for the AntennaTracker system. Unlike other vehicle types,
 *          the tracker has minimal arming requirements focused on servo
 *          safety rather than flight-critical systems.
 * 
 * @note This class doesn't add tracker-specific functionality beyond
 *       ensuring the AP_Arming singleton is properly instantiated.
 * 
 * @warning The class exists primarily to prevent nullptr returns from
 *          the arming singleton access patterns used throughout ArduPilot.
 */
class AP_Arming_Tracker : public AP_Arming
{
public:
    friend class Tracker;

private:
    // No additional members - inherits all functionality from AP_Arming
};
```

#### Class Purpose

The `AP_Arming_Tracker` class serves as a vehicle-specific extension of the base `AP_Arming` class. Its primary purposes are:

1. **Singleton Instantiation**: Ensures the `AP_Arming` singleton is properly created for the AntennaTracker
2. **Interface Compatibility**: Maintains compatibility with ArduPilot's arming framework patterns
3. **Friend Access**: Provides the `Tracker` class with privileged access to arming internals

⚠️ **Important Note**: This class contains no implementation beyond the base class. All arming functionality is inherited from `AP_Arming`.

## Arming System Integration

### Tracker Class Integration

The arming system is integrated into the main `Tracker` class as follows:

```cpp
class Tracker : public AP_Vehicle {
    // ... other members ...
    
    /**
     * @brief Arming/Disarming management instance
     * 
     * @details Provides safety interlocks and servo control authorization
     *          for antenna tracking operations. Inherits comprehensive
     *          pre-arm checks from AP_Arming base class.
     */
    AP_Arming_Tracker arming;
    
    // ... other members ...
};
```

### Servo Arming Functions

#### arm_servos()

**Location:** `AntennaTracker/system.cpp:143`

```cpp
/**
 * @brief Arms the tracker servos for movement
 * 
 * @details Enables servo movement by setting the HAL soft-armed state
 *          and updating the logger armed status. This function allows
 *          the servos to respond to tracking commands.
 * 
 * @note Called automatically when switching to modes that require
 *       active servo control (AUTO, MANUAL, GUIDED, SCAN, SERVOTEST)
 * 
 * @see disarm_servos()
 * @see Mode::requires_armed_servos()
 */
void arm_servos();
```

**Implementation:**
- Sets `hal.util->set_soft_armed(true)`
- Updates logger armed state when logging enabled
- No return value or parameters

#### disarm_servos()

**Location:** `AntennaTracker/system.cpp:151`

```cpp
/**
 * @brief Disarms the tracker servos to prevent movement
 * 
 * @details Disables servo movement by clearing the HAL soft-armed state
 *          and updating the logger disarmed status. Servos will output
 *          either TRIM or ZERO PWM based on configuration.
 * 
 * @note Called automatically when switching to modes that don't require
 *       servo movement (STOP, INITIALISING) or during startup
 * 
 * @see arm_servos()
 * @see prepare_servos()
 */
void disarm_servos();
```

**Implementation:**
- Sets `hal.util->set_soft_armed(false)`
- Updates logger disarmed state when logging enabled
- No return value or parameters

#### prepare_servos()

**Location:** `AntennaTracker/system.cpp:162`

```cpp
/**
 * @brief Prepares servos with TRIM values during initialization
 * 
 * @details Sets servo outputs to their TRIM positions to allow proper
 *          startup behavior. Some servos require initial positioning
 *          before normal operation can begin.
 * 
 * @note Called during initialization if startup_delay parameter > 0
 * @note Records startup time for delay calculations
 * 
 * @warning Only sets TRIM output - does not arm servos for tracking
 * 
 * @see arm_servos()
 * @see init_ardupilot()
 */
void prepare_servos();
```

**Implementation:**
- Records startup timestamp
- Sets both yaw and pitch channels to TRIM output limits
- Calculates and outputs PWM values
- Does not change armed state

## Safety System Integration

### Safety Interlocks

The arming system integrates with multiple safety mechanisms:

#### Hardware Safety Switch

**Location:** `AntennaTracker/tracking.cpp:103`

```cpp
// Safety switch check in main tracking loop
if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
    return; // Prevent servo updates
}
```

⚠️ **Safety Critical**: When the hardware safety switch is disarmed, all servo movement is prohibited regardless of soft-armed state.

#### Soft Armed State Check

**Location:** `AntennaTracker/tracking.cpp:107`

```cpp
// Soft armed state check
if (!hal.util->get_soft_armed()) {
    // Handle disarmed servo output based on configuration
    switch ((PWMDisarmed)g.disarm_pwm.get()) {
    case PWMDisarmed::TRIM:
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 0);
        break;
    default:
    case PWMDisarmed::ZERO:
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 0);
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 0);
        break;
    }
}
```

#### Startup Delay Protection

**Location:** `AntennaTracker/tracking.cpp:97`

```cpp
// Startup delay check
if (g.startup_delay > 0 &&
    AP_HAL::millis() - start_time_ms < g.startup_delay*1000) {
    return; // Prevent servo movement during startup delay
}
```

### Mode-Based Arming

Different tracking modes have different arming requirements:

```cpp
/**
 * @brief Mode-based servo arming logic
 * 
 * @details Automatically arms or disarms servos based on the tracking
 *          mode requirements. Some modes require active servo control
 *          while others operate in a passive state.
 * 
 * @param newmode The mode being switched to
 * @param reason Reason for the mode change
 * 
 * @see Mode::requires_armed_servos()
 */
void set_mode(Mode &newmode, const ModeReason reason) {
    // ... mode switching logic ...
    
    if (mode->requires_armed_servos()) {
        arm_servos();
    } else {
        disarm_servos();
    }
    
    // ... additional mode setup ...
}
```

#### Modes Requiring Armed Servos

| Mode | Requires Armed | Description |
|------|----------------|-------------|
| **MANUAL** | ✅ Yes | Direct RC control of servos |
| **AUTO** | ✅ Yes | Automatic target tracking |
| **GUIDED** | ✅ Yes | External command control |
| **SCAN** | ✅ Yes | Scanning pattern movement |
| **SERVOTEST** | ✅ Yes | Direct servo testing |
| **STOP** | ❌ No | Servos held in position |
| **INITIALISING** | ❌ No | System startup state |

## Pre-Arm Safety Checks

The AntennaTracker inherits comprehensive pre-arm safety checks from the base `AP_Arming` class. These include:

### Hardware Checks
- Safety switch status validation
- IOMCU communication verification  
- Servo output functionality
- Power system voltage monitoring

### Sensor Validation
- IMU health and calibration status
- Compass calibration and field strength
- GPS lock and accuracy (if used)
- Barometer functionality verification

### System State Checks
- Parameter integrity validation
- Configuration consistency verification
- Logging system readiness
- Communication link status

### Configuration Validation
- RC channel mapping and calibration
- Servo function assignments
- Control loop parameter validation
- Safety parameter range checking

⚠️ **Important**: While these checks are available, the AntennaTracker typically operates with a subset of checks enabled compared to flight vehicles, focusing on servo safety rather than flight-critical systems.

## Error Handling and Diagnostics

### Arming Failure Handling

When arming fails, the system provides diagnostic information:

```cpp
/**
 * @brief Arming failure diagnostics
 * 
 * @details The arming system provides detailed error messages when
 *          pre-arm checks fail, helping operators identify and resolve
 *          configuration or hardware issues.
 * 
 * @note Error messages are sent via MAVLink to ground control stations
 * @note Check results are logged for post-analysis
 */
```

### Common Arming Issues

| Issue | Symptoms | Resolution |
|-------|----------|------------|
| **Safety Switch Disarmed** | Servos won't move despite being armed | Enable safety switch or disable safety checks |
| **Startup Delay Active** | No servo movement after power-on | Wait for startup delay period to expire |
| **Invalid Mode Transition** | Mode change rejected | Verify mode requirements and system state |
| **Hardware Failure** | Intermittent servo control | Check power, connections, and servo health |

### Status Indication

The arming system provides status through multiple channels:

```cpp
/**
 * @brief Armed status indication
 * 
 * @details Updates visual and telemetry indicators based on system
 *          armed state and vehicle tracking status. LED indicators
 *          reflect both servo armed state and target tracking status.
 */
void update_armed_disarmed() const {
    if (vehicle.last_update_ms != 0 && 
        (AP_HAL::millis() - vehicle.last_update_ms) < TRACKING_TIMEOUT_MS) {
        AP_Notify::flags.armed = true; // Target being tracked
    } else {
        AP_Notify::flags.armed = false; // No target data
    }
}
```

## Configuration Parameters

### Disarmed PWM Behavior

**Parameter:** `DISARM_PWM` (PWMDisarmed enum)

Controls servo output when disarmed:
- **ZERO** (0): Output 0 PWM (servo power off)
- **TRIM** (1): Output trim PWM values (servo holds position)

### Startup Delay

**Parameter:** `STARTUP_DELAY` (seconds)

Prevents servo movement for specified time after power-on to allow system stabilization.

### Safety Switch Integration

The system respects hardware safety switch state when present:
- **DISARMED**: All servo movement prohibited
- **ARMED**: Normal operation permitted (subject to other checks)

## Usage Examples

### Basic Arming Sequence

```cpp
// Typical startup sequence
void init_ardupilot() {
    // ... other initialization ...
    
    // Initialize servos to safe state
    init_servos();
    
    // Set initial mode (may arm servos)
    set_mode(*newmode, ModeReason::STARTUP);
    
    // Prepare servos if startup delay configured
    if (g.startup_delay > 0) {
        prepare_servos();
    }
}
```

### Mode-Based Operation

```cpp
// Mode switching with automatic arming
bool set_tracking_mode(Mode::Number mode_num) {
    Mode *new_mode = mode_from_mode_num(mode_num);
    if (new_mode == nullptr) {
        return false;
    }
    
    // Automatic arming/disarming based on mode requirements
    set_mode(*new_mode, ModeReason::GCS_COMMAND);
    return true;
}
```

### Safety Check Example

```cpp
// Pre-movement safety validation
bool can_move_servos() {
    // Check hardware safety switch
    if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        return false;
    }
    
    // Check soft armed state
    if (!hal.util->get_soft_armed()) {
        return false;
    }
    
    // Check startup delay
    if (g.startup_delay > 0 &&
        AP_HAL::millis() - start_time_ms < g.startup_delay*1000) {
        return false;
    }
    
    return true;
}
```

## Troubleshooting Guide

### Servos Not Moving

1. **Check Safety Switch State**
   ```cpp
   if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
       // Safety switch is disarmed - servos blocked
   }
   ```

2. **Verify Soft Armed State**
   ```cpp
   if (!hal.util->get_soft_armed()) {
       // System not armed - check mode requirements
   }
   ```

3. **Confirm Mode Requirements**
   ```cpp
   if (!mode->requires_armed_servos()) {
       // Current mode doesn't require servo movement
   }
   ```

### Arming Issues

1. **Check Pre-Arm Status**
   - Verify all enabled pre-arm checks pass
   - Review error messages in ground control station
   - Check parameter configuration consistency

2. **Hardware Validation**
   - Verify servo power and connections
   - Test servo response in SERVOTEST mode
   - Confirm RC input calibration if using MANUAL mode

3. **System State Verification**
   - Ensure proper initialization sequence completed
   - Check for internal errors or exceptions
   - Verify communication with ground control station

### Performance Issues

1. **Servo Response Delays**
   - Check startup delay configuration
   - Verify servo update rates and filtering
   - Monitor system performance metrics

2. **Tracking Accuracy**
   - Validate sensor calibration (compass, GPS)
   - Check mechanical limits and servo trim
   - Verify PID controller tuning

## Safety Warnings

⚠️ **Critical Safety Requirements:**

1. **Hardware Safety Switch**: Always install and use hardware safety switch for emergency servo disable
2. **Startup Delay**: Configure appropriate startup delay to prevent unexpected servo movements
3. **Mechanical Limits**: Set proper servo limits to prevent damage to antenna mount hardware
4. **Power Requirements**: Ensure adequate servo power supply - do not rely on flight controller internal regulator
5. **Emergency Stop**: Verify ability to quickly disarm servos in emergency situations

⚠️ **Operational Precautions:**

1. **Mode Awareness**: Understand which modes require armed servos before switching
2. **Target Validation**: Verify target data validity before enabling automatic tracking
3. **Environmental Conditions**: Consider wind and weather impact on antenna stability
4. **Maintenance**: Regular calibration and testing of safety systems
5. **Backup Procedures**: Have manual override procedures ready for system failures

## Related Documentation

- [Tracker Class API](tracker_class.md) - Main tracker system interface
- [Mode System](../modes/README.md) - Flight mode implementations
- [Servo Control](../servo/README.md) - Servo output and mixing
- [Safety Systems](../safety/README.md) - Comprehensive safety documentation
- [Parameter Reference](../parameters/README.md) - Configuration parameter guide

## Version Information

- **ArduPilot Version**: 4.7.0-dev
- **API Stability**: Stable
- **Last Updated**: Documentation current as of codebase analysis
- **Compatibility**: Compatible with all AntennaTracker configurations

---

*This documentation is part of the ArduPilot AntennaTracker API reference. For the most current information, refer to the source code and official ArduPilot documentation.*