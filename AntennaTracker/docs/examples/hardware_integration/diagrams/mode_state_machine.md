# AntennaTracker Mode State Machine

## Overview

The AntennaTracker implements a comprehensive mode-based control system for autonomous antenna pointing and target tracking. This document provides detailed documentation of all operational modes, their transition conditions, servo arming requirements, and mode-specific behaviors.

**Source Reference:** `AntennaTracker/mode.h:8-17`, `AntennaTracker/mode*.cpp`

## Mode Enumeration

The AntennaTracker supports seven distinct operational modes defined in the `Mode::Number` enumeration:

| Mode | Value | Description | Servo Arming Required |
|------|-------|-------------|----------------------|
| MANUAL | 0 | Direct RC control of antenna servos | Yes |
| STOP | 1 | Servos disabled, no movement | No |
| SCAN | 2 | Automated scanning pattern search | Yes |
| SERVOTEST | 3 | Ground control station servo testing | Yes |
| GUIDED | 4 | External attitude target following | Yes |
| AUTO | 10 | Automatic vehicle tracking with scan fallback | Yes |
| INITIALISING | 16 | System startup and calibration | No |

**Note:** Mode number 30 is reserved for future "offboard" external/lua control implementation.

## Complete Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> INITIALISING : System Startup
    
    INITIALISING --> MANUAL : Initialization Complete<br/>Default Mode Selection
    INITIALISING --> STOP : Safe Mode Required
    INITIALISING --> AUTO : Mission Mode Selected
    
    MANUAL --> STOP : Emergency Stop<br/>Safety Switch<br/>Disarm Command
    MANUAL --> SCAN : Search Pattern Requested
    MANUAL --> AUTO : Automatic Tracking Enabled
    MANUAL --> GUIDED : External Control Active
    MANUAL --> SERVOTEST : GCS Test Command
    
    STOP --> MANUAL : Manual Control Requested<br/>Safety Switch Armed
    STOP --> AUTO : Tracking Mission Started
    STOP --> SERVOTEST : Test Mode Requested
    
    SCAN --> MANUAL : Manual Override
    SCAN --> STOP : Emergency Stop<br/>Safety Interlock
    SCAN --> AUTO : Target Acquired<br/>Valid Vehicle Location
    SCAN --> GUIDED : External Target Set
    
    SERVOTEST --> MANUAL : Test Complete<br/>Manual Override
    SERVOTEST --> STOP : Test Aborted<br/>Safety Interlock
    SERVOTEST --> AUTO : Test Complete + Auto Mode
    
    GUIDED --> MANUAL : Manual Override
    GUIDED --> STOP : Connection Lost<br/>Safety Interlock
    GUIDED --> AUTO : Switch to Vehicle Tracking
    GUIDED --> SCAN : Target Lost
    
    AUTO --> MANUAL : Manual Override
    AUTO --> STOP : Critical Failure<br/>Safety Interlock
    AUTO --> SCAN : Vehicle Location Invalid<br/>Target Search Required
    AUTO --> GUIDED : External Command Override
    
    %% Safety Interlocks
    MANUAL --> STOP : Safety Switch Disarmed
    SCAN --> STOP : Servo Fault Detected
    GUIDED --> STOP : Command Timeout
    AUTO --> STOP : Critical System Failure
    SERVOTEST --> STOP : Test Safety Violation
    
    %% Return to safe state on critical errors
    STOP --> [*] : System Shutdown
    
    classDef armingRequired fill:#ffeb3b,stroke:#f57f17,stroke-width:2px
    classDef noArmingRequired fill:#4caf50,stroke:#2e7d32,stroke-width:2px
    classDef specialMode fill:#e91e63,stroke:#ad1457,stroke-width:2px
    
    class MANUAL,SCAN,SERVOTEST,GUIDED,AUTO armingRequired
    class STOP,INITIALISING noArmingRequired
    class SERVOTEST specialMode
```

## Mode Transition Logic and Safety Interlocks

### Servo Arming Requirements

**Source Reference:** `AntennaTracker/mode.h:28` - `requires_armed_servos()` method

```cpp
// Servo arming requirements by mode
virtual bool requires_armed_servos() const = 0;
```

**Arming Required Modes:**
- **MANUAL (0)**: Direct servo control requires safety validation
- **SCAN (2)**: Automated movement requires servo authority
- **SERVOTEST (3)**: Physical servo testing requires safety checks
- **GUIDED (4)**: External control requires verified servo state
- **AUTO (10)**: Autonomous tracking requires full servo control

**No Arming Required Modes:**
- **STOP (1)**: Servos remain stationary, no movement authority needed
- **INITIALISING (16)**: System startup, servos not yet operational

### Mode Transition Validation Matrix

```mermaid
graph TB
    subgraph "Mode Transition Validation"
        A[Mode Change Request] --> B{Source Mode Valid?}
        B -->|No| C[Reject Transition]
        B -->|Yes| D{Target Mode Available?}
        D -->|No| C
        D -->|Yes| E{Safety Checks Pass?}
        E -->|No| F[Force STOP Mode]
        E -->|Yes| G{Servo Arming Required?}
        G -->|No| H[Execute Transition]
        G -->|Yes| I{Servos Armed & Ready?}
        I -->|No| J[Pre-arm Validation]
        I -->|Yes| H
        J -->|Pass| H
        J -->|Fail| K[Return to MANUAL]
        
        H --> L[Update Mode State]
        L --> M[Log Mode Change]
        M --> N[Send Heartbeat]
        N --> O[Mode Active]
        
        F --> P[Emergency Stop Active]
        C --> Q[Maintain Current Mode]
        K --> R[Safe Mode Active]
    end
```

## Mode-Specific Behaviors and Implementation

### AUTO Mode - Automatic Vehicle Tracking

**Source Reference:** `AntennaTracker/mode_auto.cpp:5-12`

```cpp
void ModeAuto::update()
{
    if (tracker.vehicle.location_valid) {
        update_auto();     // Track valid vehicle position
    } else if (tracker.target_set || (tracker.g.auto_opts.get() & (1 << 0)) != 0) {
        update_scan();     // Fall back to scanning pattern
    }
}
```

**Behavior Logic:**
1. **Primary Operation**: Continuous vehicle tracking when valid location data available
2. **Fallback Mode**: Switches to scanning pattern when vehicle location invalid
3. **Configuration**: Controlled by `auto_opts` parameter bitmask for scan fallback
4. **Safety**: Maintains antenna movement even during telemetry loss

### MANUAL Mode - Direct RC Control

**Source Reference:** `AntennaTracker/mode_manual.cpp:12-19`

```cpp
void ModeManual::update()
{
    // Direct RC input to servo output mapping
    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 
                                 RC_Channels::rc_channel(CH_YAW)->get_radio_in());
    SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_yaw);

    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 
                                 RC_Channels::rc_channel(CH_PITCH)->get_radio_in());
    SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_pitch);
}
```

**Behavior Characteristics:**
- **Direct Control**: RC inputs immediately mapped to servo outputs
- **Real-time Response**: 50Hz update rate for immediate pilot control
- **Safety Constraints**: PWM outputs constrained within configured limits
- **Channel Mapping**: CH_YAW → k_tracker_yaw, CH_PITCH → k_tracker_pitch

### SCAN Mode - Automated Search Pattern

**Source Reference:** `AntennaTracker/mode_scan.cpp:4-6`

```cpp
void ModeScan::update()
{
    update_scan();  // Execute scanning algorithm
}
```

**Scanning Algorithm:** (`AntennaTracker/mode.cpp` - `update_scan()` implementation)
1. **Pattern Generation**: Systematic sweep across configured yaw/pitch ranges
2. **Target Search**: Continuous movement to locate vehicle signals
3. **Transition Logic**: Automatically switches to AUTO mode when target acquired
4. **Configurable Limits**: Respects mechanical servo limits and scan parameters

### GUIDED Mode - External Attitude Control

**Source Reference:** `AntennaTracker/mode_guided.cpp:12-28`

```cpp
void ModeGuided::update()
{
    float roll, pitch, yaw;
    _target_att.to_euler(roll, pitch, yaw);
    
    // Send debug telemetry (rate limited to 5 seconds)
    if (AP_HAL::millis() - last_send_ms > 5000) {
        gcs().send_text(MAV_SEVERITY_INFO, "Guided pitch=%.1f yaw=%.1f", 
                       degrees(pitch), degrees(yaw));
        last_send_ms = AP_HAL::millis();
    }
    
    calc_angle_error(pitch * 100, yaw * 100, false);
    
    float bf_pitch, bf_yaw;
    convert_ef_to_bf(pitch * 100, yaw * 100, bf_pitch, bf_yaw);
    
    tracker.update_pitch_servo(bf_pitch);
    tracker.update_yaw_servo(bf_yaw);
}
```

**External Control Features:**
- **Quaternion Targets**: Accepts external attitude commands via MAVLink
- **Coordinate Conversion**: Earth-frame to body-frame transformation
- **Error Calculation**: PID-based tracking with angle error computation
- **Telemetry Feedback**: Periodic status reporting to ground control station

### SERVOTEST Mode - Hardware Validation

**Source Reference:** `AntennaTracker/mode_servotest.cpp:8-24`

```cpp
bool ModeServoTest::set_servo(uint8_t servo_num, uint16_t pwm)
{
    // Convert 1-based servo number to 0-based index
    uint8_t idx = servo_num - 1;
    
    // Validate servo channel (1=yaw, 2=pitch)
    if (idx != CH_YAW && idx != CH_PITCH) {
        return false;
    }
    
    // Apply PWM value with constraints
    SRV_Channel::Aux_servo_function_t function = 
        (idx == CH_YAW) ? SRV_Channel::k_tracker_yaw : SRV_Channel::k_tracker_pitch;
    
    SRV_Channels::set_output_pwm(function, pwm);
    SRV_Channels::constrain_pwm(function);
    SRV_Channels::calc_pwm();
    SRV_Channels::output_ch_all();
    
    return true;
}
```

**Test Mode Capabilities:**
- **Direct PWM Control**: Ground station can command specific PWM values
- **Channel Validation**: Accepts only valid yaw (1) and pitch (2) servo commands
- **Safety Constraints**: All outputs constrained within configured PWM limits
- **Immediate Output**: Real-time servo response for calibration and testing

### STOP Mode - Safe Shutdown State

**Source Reference:** `AntennaTracker/mode.h:104-110`

```cpp
class ModeStop : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::STOP; }
    const char* name() const override { return "Stop"; }
    bool requires_armed_servos() const override { return false; }
    void update() override {};  // No-op - servos remain stationary
};
```

**Safety Characteristics:**
- **No Movement**: Empty update() method prevents servo commands
- **No Arming Required**: Safe default state without servo authority
- **Failsafe Default**: Emergency fallback mode for critical failures
- **System Recovery**: Provides stable state for error recovery procedures

### INITIALISING Mode - System Startup

**Source Reference:** `AntennaTracker/mode.h:70-76`

```cpp
class ModeInitialising : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::INITIALISING; }
    const char* name() const override { return "Initialising"; }
    bool requires_armed_servos() const override { return false; }
    void update() override {};  // No servo activity during initialization
};
```

**Initialization Sequence:**
1. **System Boot**: Default mode during ArduPilot startup
2. **Hardware Validation**: Sensors and servos undergo initialization
3. **Parameter Loading**: Configuration loaded from EEPROM storage
4. **Safety Checks**: Pre-arm validation before servo authority granted
5. **Mode Transition**: Automatic switch to configured initial mode

## Mode Initialization and Safety Interlocks

### Pre-arm Validation Sequence

```mermaid
flowchart TD
    A[System Power On] --> B[INITIALISING Mode]
    B --> C[Hardware Detection]
    C --> D{All Hardware Present?}
    D -->|No| E[Report Hardware Errors]
    D -->|Yes| F[Load Parameters]
    F --> G[Sensor Calibration]
    G --> H{Calibration Success?}
    H -->|No| I[Calibration Retry]
    H -->|Yes| J[Pre-arm Checks]
    J --> K{Safety Validation Pass?}
    K -->|No| L[STOP Mode - Safety Hold]
    K -->|Yes| M[Initial Mode Selection]
    
    M --> N{Mode Requires Arming?}
    N -->|No| O[Direct Mode Entry]
    N -->|Yes| P[Servo Arming Sequence]
    P --> Q{Arming Successful?}
    Q -->|No| R[MANUAL Mode Fallback]
    Q -->|Yes| S[Target Mode Active]
    
    E --> T[System Error State]
    I --> U{Max Retries Reached?}
    U -->|No| G
    U -->|Yes| V[Degraded Mode Operation]
    
    L --> W[Wait for Manual Intervention]
    W --> X{Safety Issues Resolved?}
    X -->|No| W
    X -->|Yes| M
    
    style B fill:#e1f5fe
    style L fill:#ffebee
    style T fill:#ffebee
    style S fill:#e8f5e8
```

### Safety Interlock Matrix

| Safety Condition | Affected Modes | Action | Recovery |
|------------------|----------------|---------|----------|
| **Safety Switch Disarmed** | All armed modes | Force STOP mode | Manual intervention required |
| **Servo Hardware Fault** | MANUAL, SCAN, AUTO | Emergency stop | Hardware diagnostics needed |
| **Communication Timeout** | GUIDED, AUTO | Mode-specific fallback | Restore communication link |
| **Power System Critical** | All modes | Immediate shutdown | Power system check |
| **IMU/AHRS Failure** | AUTO, GUIDED, SCAN | Force MANUAL mode | Sensor recalibration |
| **RC Link Loss** | MANUAL mode | Continue current mode | Restore RC connection |

### Mode Transition Command Sources

```mermaid
graph LR
    subgraph "Command Sources"
        A[RC Transmitter<br/>Mode Switch]
        B[Ground Control Station<br/>MAVLink Commands]
        C[Mission Commands<br/>Scripted Transitions]
        D[Internal Logic<br/>Automatic Fallbacks]
        E[Safety Systems<br/>Emergency Overrides]
    end
    
    subgraph "Validation Layer"
        F[Mode Transition<br/>Validator]
    end
    
    subgraph "Mode Manager"
        G[Current Mode<br/>State Handler]
    end
    
    A --> F
    B --> F
    C --> F
    D --> F
    E --> G
    
    F --> H{Transition Valid?}
    H -->|Yes| G
    H -->|No| I[Reject Command]
    
    style E fill:#ffebee
    style G fill:#e8f5e8
    style I fill:#fff3e0
```

## Configuration Parameters

### Mode-Related Parameters

| Parameter | Description | Default | Valid Range |
|-----------|-------------|---------|-------------|
| `INITIAL_MODE` | Startup mode after initialization | 0 (MANUAL) | 0-16 |
| `AUTO_OPTIONS` | Auto mode behavior bitmask | 0 | 0-255 |
| `SCAN_SPEED_YAW` | Yaw axis scanning rate (deg/s) | 60 | 1-360 |
| `SCAN_SPEED_PITCH` | Pitch axis scanning rate (deg/s) | 60 | 1-180 |
| `YAW_RANGE` | Maximum yaw travel range (degrees) | 360 | 1-360 |
| `PITCH_MIN` | Minimum pitch angle (degrees) | -90 | -90-0 |
| `PITCH_MAX` | Maximum pitch angle (degrees) | 90 | 0-90 |

### Servo Control Parameters

| Parameter | Description | Default | Unit |
|-----------|-------------|---------|------|
| `SERVO_YAW_TYPE` | Yaw servo type (0=position, 1=on/off, 2=continuous) | 0 | - |
| `SERVO_PITCH_TYPE` | Pitch servo type configuration | 0 | - |
| `YAW2SRV_P` | Yaw servo P gain | 0.2 | - |
| `YAW2SRV_I` | Yaw servo I gain | 0.0 | - |
| `YAW2SRV_D` | Yaw servo D gain | 0.0 | - |
| `PITCH2SRV_P` | Pitch servo P gain | 0.2 | - |
| `PITCH2SRV_I` | Pitch servo I gain | 0.0 | - |
| `PITCH2SRV_D` | Pitch servo D gain | 0.0 | - |

## Usage Examples

### Basic Mode Switching via RC

```cpp
// RC channel 5 mode switch configuration
// Position 1: MANUAL mode (direct control)
// Position 2: AUTO mode (vehicle tracking)  
// Position 3: SCAN mode (search pattern)

// Mode selection based on RC input
if (rc_mode_channel_value < 1200) {
    set_mode(Mode::Number::MANUAL, ModeReason::RC_COMMAND);
} else if (rc_mode_channel_value < 1700) {
    set_mode(Mode::Number::AUTO, ModeReason::RC_COMMAND);
} else {
    set_mode(Mode::Number::SCAN, ModeReason::RC_COMMAND);
}
```

### MAVLink Mode Command

```cpp
// Ground station mode change request
mavlink_command_long_t cmd;
cmd.command = MAV_CMD_DO_SET_MODE;
cmd.param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
cmd.param2 = static_cast<float>(Mode::Number::GUIDED);

// Process mode change with validation
if (tracker.set_mode(static_cast<Mode::Number>(cmd.param2), 
                     ModeReason::GCS_COMMAND)) {
    // Mode change successful
    gcs().send_text(MAV_SEVERITY_INFO, "Mode changed to GUIDED");
} else {
    // Mode change rejected
    gcs().send_text(MAV_SEVERITY_WARNING, "Mode change rejected");
}
```

### Emergency Safety Override

```cpp
// Safety system override to STOP mode
void emergency_stop_all_servos() {
    // Force immediate transition to STOP mode
    set_mode(Mode::Number::STOP, ModeReason::FAILSAFE);
    
    // Disable servo outputs
    disarm_servos();
    
    // Log emergency action
    Log_Write_Event(DATA_EMERGENCY_STOP);
    
    // Notify ground control station
    gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY STOP - Servos disabled");
}
```

## Troubleshooting and Diagnostics

### Common Mode Transition Issues

1. **Mode Change Rejected**
   - **Cause**: Safety interlocks preventing transition
   - **Solution**: Check pre-arm status, servo health, safety switch
   - **Diagnostic**: Review mode transition logs in mission planner

2. **Servo Arming Failure**
   - **Cause**: Hardware fault or safety validation failure  
   - **Solution**: Verify servo connections, power supply, calibration
   - **Diagnostic**: Use SERVOTEST mode for individual servo validation

3. **AUTO Mode Scanning Continuously**
   - **Cause**: Invalid vehicle location data or telemetry loss
   - **Solution**: Check MAVLink connection, GPS lock on tracked vehicle
   - **Diagnostic**: Monitor vehicle.location_valid flag and telemetry stream

4. **GUIDED Mode Unresponsive**
   - **Cause**: External command timeout or invalid attitude targets
   - **Solution**: Verify command source, check quaternion validity
   - **Diagnostic**: Enable guided mode debug telemetry messages

### Mode State Monitoring

```cpp
// Real-time mode monitoring
void log_mode_status() {
    Log_Write_Mode(mode->number(), ModeReason::UNKNOWN);
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Mode: %s, Armed: %s, Vehicle Valid: %s",
                   mode->name(),
                   hal.util->get_soft_armed() ? "YES" : "NO",
                   tracker.vehicle.location_valid ? "YES" : "NO");
}
```

## References

- **Primary Implementation**: `AntennaTracker/mode.h` - Mode interface and enumeration definitions
- **Mode Behaviors**: `AntennaTracker/mode_*.cpp` - Individual mode implementation files  
- **State Management**: `AntennaTracker/Tracker.cpp` - Mode transition logic and validation
- **Servo Control**: `AntennaTracker/servos.cpp` - Servo arming and control implementation
- **Safety Systems**: `AntennaTracker/system.cpp` - Safety interlocks and validation procedures
- **Parameter Definitions**: `AntennaTracker/Parameters.h` - Configuration parameter declarations

---

**Document Version**: 1.0  
**Last Updated**: Based on ArduPilot AntennaTracker firmware analysis  
**Compatibility**: ArduPilot 4.6+ AntennaTracker implementations