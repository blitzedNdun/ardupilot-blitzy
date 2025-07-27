# AntennaTracker Flight Modes Guide

## Overview

The ArduPilot AntennaTracker system supports six primary operational flight modes, each designed for specific antenna tracking scenarios. This guide provides comprehensive documentation for each mode, including operational requirements, usage scenarios, and mode transition procedures.

The AntennaTracker flight modes are implemented through a polymorphic class hierarchy with each mode defining specific tracking behaviors for different operational requirements. All modes except STOP and INITIALISING require armed servos for operation.

## Architecture

The flight mode system is built on an abstract base class `Mode` with specialized implementations for each operational mode:

```mermaid
classDiagram
    class Mode {
        <<abstract>>
        +Number number()
        +const char* name()
        +bool requires_armed_servos()
        +void update()
        #update_scan()
        #update_auto()
        #calc_angle_error()
        #convert_ef_to_bf()
    }
    
    class ModeManual {
        +Number::MANUAL
        +requires_armed_servos() true
        +update()
    }
    
    class ModeStop {
        +Number::STOP
        +requires_armed_servos() false
        +update()
    }
    
    class ModeScan {
        +Number::SCAN
        +requires_armed_servos() true
        +update()
    }
    
    class ModeServoTest {
        +Number::SERVOTEST
        +requires_armed_servos() true
        +update()
        +set_servo()
    }
    
    class ModeGuided {
        +Number::GUIDED
        +requires_armed_servos() true
        +update()
        +set_angle()
    }
    
    class ModeAuto {
        +Number::AUTO
        +requires_armed_servos() true
        +update()
    }
    
    Mode <|-- ModeManual
    Mode <|-- ModeStop
    Mode <|-- ModeScan
    Mode <|-- ModeServoTest
    Mode <|-- ModeGuided
    Mode <|-- ModeAuto
```

**Source**: `/AntennaTracker/mode.h` - Mode class hierarchy and interface definitions

## Flight Mode Definitions

### MANUAL Mode (0)

**Purpose**: Direct manual control of antenna tracker servos via RC transmitter input.

**Operational Characteristics**:
- **Servo Control**: Direct pass-through of RC channel inputs to servo outputs
- **Update Rate**: 50Hz control loop execution
- **Armed Servos Required**: Yes - servos must be armed for movement
- **RC Channel Mapping**: 
  - CH_YAW (typically channel 1) → Tracker yaw servo
  - CH_PITCH (typically channel 2) → Tracker pitch servo

**Implementation Details**:
```cpp
void ModeManual::update()
{
    // Copy yaw and pitch input to output with PWM constraints
    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 
                                 RC_Channels::rc_channel(CH_YAW)->get_radio_in());
    SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_yaw);

    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 
                                 RC_Channels::rc_channel(CH_PITCH)->get_radio_in());
    SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_pitch);
}
```

**Usage Scenarios**:
- Initial system setup and servo range verification
- Manual antenna alignment for troubleshooting
- Direct operator control when automatic tracking is unavailable
- Backup control method during system malfunctions

**Safety Considerations**:
- PWM output constraints prevent servo over-travel
- RC signal loss will trigger configured failsafe actions
- Servo mechanical limits should be configured via parameters

**Source**: `/AntennaTracker/mode_manual.cpp` - Manual control implementation

---

### STOP Mode (1)

**Purpose**: Disable all antenna movement and maintain current position.

**Operational Characteristics**:
- **Servo Control**: No servo updates or movements
- **Update Rate**: No active processing required
- **Armed Servos Required**: No - operates in disarmed state
- **Power Consumption**: Minimal - servos receive no drive signals

**Implementation Details**:
```cpp
void ModeStop::update() 
{
    // No operation - servos maintain last commanded position
}
```

**Usage Scenarios**:
- System initialization and startup sequence
- Emergency stop situations requiring immediate cessation of movement
- Power conservation during extended idle periods
- Maintenance operations requiring stationary antenna
- Safe mode during system faults or configuration changes

**Safety Considerations**:
- Servos will hold last commanded position if configured for position holding
- No active position feedback or correction applied
- Suitable for emergency stop scenarios
- Recommended default mode for system startup

**Source**: `/AntennaTracker/mode.h` - ModeStop class definition

---

### SCAN Mode (2)

**Purpose**: Autonomous antenna scanning patterns for target search and acquisition.

**Operational Characteristics**:
- **Servo Control**: Automated sweeping patterns across configured angular ranges
- **Update Rate**: 50Hz position calculations with smooth trajectory generation
- **Armed Servos Required**: Yes - active servo movement required
- **Pattern Types**: Horizontal sweeps, vertical sweeps, and combination patterns

**Implementation Details**:
```cpp
void ModeScan::update()
{
    update_scan(); // Shared scanning algorithm implementation
}
```

**Usage Scenarios**:
- Target acquisition when vehicle location is unknown
- Systematic coverage of large areas for signal detection
- Antenna calibration and range-of-motion verification
- Backup mode when GPS tracking becomes unreliable
- Initial target search phase before engaging AUTO mode

**Configuration Parameters**:
- `SCAN_SPEED_YAW`: Horizontal scanning speed (degrees/second)
- `SCAN_SPEED_PITCH`: Vertical scanning speed (degrees/second)
- `YAW_RANGE`: Maximum yaw scanning range (degrees)
- `PITCH_RANGE`: Maximum pitch scanning range (degrees)

**Pattern Algorithm**:
The scanning pattern implements smooth sinusoidal movements with configurable speed and range limits. The shared `update_scan()` method provides consistent behavior across modes that utilize scanning functionality.

**Safety Considerations**:
- Respects configured servo travel limits
- Includes soft-stops at range boundaries
- Monitoring for mechanical binding or excessive current draw
- Automatic fallback to STOP mode on servo errors

**Source**: `/AntennaTracker/mode_scan.cpp` - Scan mode implementation

---

### SERVOTEST Mode (3)

**Purpose**: Direct ground control station control of individual servo positions for testing and calibration.

**Operational Characteristics**:
- **Servo Control**: Precise PWM value setting via MAVLink commands
- **Update Rate**: Command-driven updates (not continuous)
- **Armed Servos Required**: Yes - servo movement testing requires armed state
- **Resolution**: Full PWM range control (typically 1000-2000 microseconds)

**Implementation Details**:
```cpp
bool ModeServoTest::set_servo(uint8_t servo_num, uint16_t pwm)
{
    // Convert servo_num from 1~2 to 0~1 range
    servo_num--;
    
    // Validate servo number (1=yaw, 2=pitch)
    if (servo_num != CH_YAW && servo_num != CH_PITCH) {
        return false;
    }
    
    // Set appropriate servo PWM with constraints
    if (servo_num == CH_YAW) {
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, pwm);
        SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_yaw);
    }
    
    if (servo_num == CH_PITCH) {
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, pwm);
        SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_pitch);
    }
    
    // Apply changes immediately
    SRV_Channels::calc_pwm();
    SRV_Channels::output_ch_all();
    
    return true;
}
```

**Usage Scenarios**:
- Servo calibration and endpoint adjustment
- Mechanical range testing and verification
- Ground control station servo control validation
- System integration testing with external control systems
- Precision positioning for antenna alignment procedures

**Command Interface**:
- **Servo Numbers**: 1 = Yaw servo, 2 = Pitch servo
- **PWM Range**: Typically 1000-2000 microseconds with parameter-defined limits
- **GCS Integration**: MAVLink servo test commands for remote operation
- **Return Values**: Boolean success/failure indication

**Safety Considerations**:
- PWM values are constrained to configured servo limits
- Immediate servo output application for responsive control
- Parameter validation prevents invalid servo selection
- Suitable for controlled testing environments only

**Source**: `/AntennaTracker/mode_servotest.cpp` - ServoTest mode implementation

---

### GUIDED Mode (4)

**Purpose**: External system control of antenna pointing via precise attitude commands.

**Operational Characteristics**:
- **Servo Control**: Quaternion-based attitude targeting with optional angular rate control
- **Update Rate**: 50Hz attitude error calculation and servo positioning
- **Armed Servos Required**: Yes - precise servo control required
- **Command Interface**: MAVLink attitude commands from ground control stations or companion computers

**Implementation Details**:
```cpp
void ModeGuided::update()
{
    // Extract target attitude from quaternion
    float target_roll, target_pitch, target_yaw;
    _target_att.to_euler(target_roll, target_pitch, target_yaw);
    
    // Calculate angle errors in centidegrees
    calc_angle_error(degrees(target_pitch)*100, degrees(target_yaw)*100, false);
    
    // Convert earth-frame to body-frame coordinates
    float bf_pitch, bf_yaw;
    convert_ef_to_bf(target_pitch, target_yaw, bf_pitch, bf_yaw);
    
    // Update servo positions
    tracker.update_pitch_servo(bf_pitch);
    tracker.update_yaw_servo(bf_yaw);
}
```

**Usage Scenarios**:
- Precision antenna pointing for communication systems
- Integration with external tracking computers or vision systems
- Automated antenna alignment for fixed infrastructure
- Research applications requiring precise angular control
- Coordinated pointing with multiple tracker systems

**Command Interface**:
- **Target Attitude**: Quaternion representation for 3D orientation
- **Yaw Rate Control**: Optional angular rate commands for dynamic tracking
- **Coordinate Frames**: Earth-frame input with body-frame conversion
- **Debug Output**: Periodic target angle reporting via GCS telemetry

**Coordinate System**:
- **Earth Frame**: Navigation coordinate system (North-East-Down)
- **Body Frame**: Antenna tracker coordinate system
- **Conversion**: Automatic transformation between coordinate frames
- **Angle Error**: Calculated in centidegrees for precise control

**Safety Considerations**:
- Attitude commands validated against servo mechanical limits
- Coordinate frame conversion prevents orientation errors
- Debug telemetry enables monitoring of commanded positions
- Suitable for applications requiring precise external control

**Source**: `/AntennaTracker/mode_guided.cpp` - Guided mode implementation

---

### AUTO Mode (10)

**Purpose**: Autonomous vehicle tracking with automatic fallback to scanning mode.

**Operational Characteristics**:
- **Servo Control**: Dynamic tracking of moving vehicles with position prediction
- **Update Rate**: 50Hz position updates with vehicle state estimation
- **Armed Servos Required**: Yes - continuous servo movement for tracking
- **Tracking Priority**: Vehicle location tracking with scan fallback

**Implementation Details**:
```cpp
void ModeAuto::update()
{
    if (tracker.vehicle.location_valid) {
        // Track vehicle with valid GPS position
        update_auto();
    } else if (tracker.target_set || (tracker.g.auto_opts.get() & (1 << 0)) != 0) {
        // Fallback to scanning mode for target acquisition
        update_scan();
    }
}
```

**Usage Scenarios**:
- Primary tracking mode for UAV and aircraft following
- Autonomous ground vehicle tracking applications
- Maritime vessel tracking with GPS position data
- Multi-vehicle tracking with automatic target switching
- Long-duration surveillance and monitoring operations

**Tracking Algorithm**:
- **Vehicle Position**: Requires valid GPS location data from tracked vehicle
- **Position Prediction**: Compensates for communication delays and vehicle movement
- **Automatic Fallback**: Switches to scanning when vehicle location becomes invalid
- **Target Management**: Supports manual target setting and automatic acquisition

**Configuration Options**:
- **AUTO_OPTIONS**: Bit flags controlling automatic behavior
  - Bit 0: Enable scan fallback when no valid vehicle location
  - Additional options for tracking preferences and behavior
- **Target Selection**: Manual target setting via ground control station
- **Tracking Filters**: Position filtering and prediction algorithms

**Operational States**:
1. **Active Tracking**: Valid vehicle location with continuous antenna movement
2. **Scan Fallback**: No valid location data, scanning for target acquisition
3. **Target Set**: Manual target coordinates provided via GCS
4. **Idle State**: No target set and AUTO_OPTIONS scan disabled

**Safety Considerations**:
- Automatic fallback prevents loss of target in tracking scenarios
- Position validation ensures reliable vehicle location data
- Scan mode integration provides consistent target search capability
- Configurable options allow mission-specific behavior customization

**Source**: `/AntennaTracker/mode_auto.cpp` - Auto mode implementation

---

### INITIALISING Mode (16)

**Purpose**: System startup and initialization state before operational modes become available.

**Operational Characteristics**:
- **Servo Control**: No servo movement during initialization sequence
- **Update Rate**: Minimal processing required
- **Armed Servos Required**: No - initialization occurs in disarmed state
- **Duration**: Temporary mode during system boot sequence

**Implementation Details**:
```cpp
void ModeInitialising::update() 
{
    // No operation during initialization phase
}
```

**Usage Scenarios**:
- System boot and startup sequence
- Hardware initialization and self-test procedures
- Parameter loading and validation phase
- Safety system initialization and verification
- Transition state before operational mode selection

**Initialization Sequence**:
1. Hardware abstraction layer initialization
2. Sensor calibration and validation
3. Parameter loading from persistent storage
4. Communication system startup
5. Servo system initialization and testing
6. Transition to configured default operational mode

**Safety Considerations**:
- No servo movement prevents mechanical damage during startup
- Disarmed state ensures safe system initialization
- Automatic transition to safe operational mode
- Suitable for unattended system startup procedures

**Source**: `/AntennaTracker/mode.h` - ModeInitialising class definition

## Mode Transition Procedures

### Arming Requirements

Most operational modes require armed servos for proper functionality:

| Mode | Armed Servos Required | Reason |
|------|----------------------|---------|
| MANUAL | Yes | RC control requires servo movement |
| STOP | No | No servo movement required |
| SCAN | Yes | Automated scanning requires servo control |
| SERVOTEST | Yes | Direct servo positioning for testing |
| GUIDED | Yes | Precise attitude control requires servo movement |
| AUTO | Yes | Vehicle tracking requires continuous servo updates |
| INITIALISING | No | System startup state |

### Mode Change Validation

Before transitioning to a new mode, the system validates:

1. **Servo Arming State**: Target mode requirements vs. current arming status
2. **Hardware Prerequisites**: Required sensors and communication links
3. **Parameter Validation**: Mode-specific configuration parameters
4. **Safety Checks**: System health and error conditions
5. **Communication Status**: Required links for mode operation

### Transition State Machine

```mermaid
stateDiagram-v2
    [*] --> INITIALISING : System Startup
    
    INITIALISING --> STOP : Initialization Complete
    INITIALISING --> STOP : Initialization Failure
    
    STOP --> MANUAL : RC Control Available
    STOP --> AUTO : Vehicle Target Available
    STOP --> SCAN : Target Search Required
    STOP --> GUIDED : External Commands Available
    STOP --> SERVOTEST : GCS Test Commands
    
    MANUAL --> STOP : RC Signal Loss
    MANUAL --> AUTO : Mode Switch Command
    MANUAL --> SCAN : Mode Switch Command
    MANUAL --> GUIDED : Mode Switch Command
    
    AUTO --> SCAN : Vehicle Location Lost
    AUTO --> STOP : System Fault
    AUTO --> MANUAL : Operator Override
    
    SCAN --> AUTO : Vehicle Target Acquired
    SCAN --> STOP : Scan Complete
    SCAN --> MANUAL : Operator Override
    
    GUIDED --> STOP : Command Timeout
    GUIDED --> MANUAL : Operator Override
    GUIDED --> AUTO : Target Handoff
    
    SERVOTEST --> STOP : Test Complete
    SERVOTEST --> MANUAL : Test Exit
    
    note right of AUTO
        Automatic fallback to SCAN
        when vehicle location invalid
    end note
    
    note right of MANUAL
        Requires armed servos
        and valid RC signal
    end note
```

### Emergency Transitions

Critical system conditions can force immediate mode transitions:

- **RC Signal Loss**: MANUAL → STOP (configurable failsafe action)
- **Servo Fault**: Any armed mode → STOP
- **Communication Loss**: GUIDED → STOP (after timeout)
- **Power System Fault**: Any mode → STOP
- **Hardware Malfunction**: Any mode → STOP

### Mode Selection Priority

When multiple mode change conditions exist simultaneously:

1. **Emergency Stop**: Highest priority for safety-critical conditions
2. **Operator Override**: Manual mode selection via RC or GCS
3. **Automatic Transitions**: Built-in mode logic (AUTO → SCAN fallback)
4. **Default Mode**: Configured fallback mode for undefined conditions

## Configuration Parameters

### Mode-Specific Parameters

Each flight mode may utilize specific configuration parameters:

**MANUAL Mode**:
- RC channel assignments and calibration
- Servo output ranges and constraints
- RC failsafe configuration

**SCAN Mode**:
- `SCAN_SPEED_YAW`: Horizontal scanning rate
- `SCAN_SPEED_PITCH`: Vertical scanning rate  
- `YAW_RANGE`: Maximum yaw scanning extent
- `PITCH_RANGE`: Maximum pitch scanning extent

**AUTO Mode**:
- `AUTO_OPTIONS`: Behavior configuration flags
- Vehicle tracking filters and prediction
- Fallback mode selection

**GUIDED Mode**:
- Command timeout values
- Coordinate frame preferences
- Angular rate limits

**SERVOTEST Mode**:
- Servo PWM limits and constraints
- Test sequence parameters
- Safety interlocks

### System-Wide Parameters

- **Default Mode**: Initial mode after system startup
- **Failsafe Mode**: Emergency fallback mode selection
- **Servo Configuration**: PWM ranges, directions, and limits
- **Communication Settings**: MAVLink system ID and component ID

## Safety Systems Integration

### Failsafe Integration

Each flight mode integrates with the comprehensive failsafe system:

1. **Pre-arm Safety Checks**: Validate system health before enabling servo movement
2. **Runtime Monitoring**: Continuous system health assessment during operation
3. **Automatic Recovery**: Mode transitions based on fault conditions
4. **Emergency Stop**: Immediate transition to STOP mode for critical failures

### Parameter Protection

Critical configuration parameters are protected through:

- Parameter validation ranges preventing invalid configurations
- CRC checksums ensuring parameter integrity
- Backup parameter storage for recovery from corruption
- Write protection during critical operations

### Hardware Integration

Flight modes integrate with safety-critical hardware systems:

- **Servo Monitoring**: Current draw and position feedback monitoring
- **Communication Watchdogs**: Link health monitoring and timeout handling
- **Power System Integration**: Battery voltage and current monitoring
- **Emergency Stop Inputs**: Hardware-based emergency stop capability

## Integration Examples

### Ground Control Station Integration

```python
# Example GCS mode change command
def change_tracker_mode(connection, mode_number):
    """
    Change AntennaTracker flight mode via MAVLink
    """
    connection.mav.set_mode_send(
        connection.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_number
    )
```

### Parameter Configuration

```python
# Example parameter configuration for SCAN mode
scan_parameters = {
    'SCAN_SPEED_YAW': 30.0,    # degrees/second
    'SCAN_SPEED_PITCH': 15.0,  # degrees/second  
    'YAW_RANGE': 180.0,        # degrees
    'PITCH_RANGE': 60.0        # degrees
}
```

### Mission Integration

```xml
<!-- Example mission item for AUTO mode tracking -->
<mission_item>
    <command>MAV_CMD_DO_SET_MODE</command>
    <param1>10</param1>  <!-- AUTO mode -->
    <param2>0</param2>
    <param3>0</param3>
    <param4>0</param4>
</mission_item>
```

## Troubleshooting Guide

### Common Issues

**Mode Won't Change**:
- Verify servo arming requirements for target mode
- Check parameter validation for mode-specific settings
- Confirm communication link status for remote modes
- Review system health and error conditions

**Servos Not Responding**:
- Verify servo arming state and PWM output
- Check servo power supply and current limits
- Confirm servo direction and range parameters
- Test servo functionality in SERVOTEST mode

**Tracking Performance Issues**:
- Validate vehicle position data quality and update rate
- Check antenna mechanical balance and friction
- Review servo response speed and accuracy
- Confirm coordinate frame calibration

**Communication Problems**:
- Verify MAVLink system ID and component ID configuration
- Check communication link bandwidth and latency
- Confirm ground control station compatibility
- Review message rate and priority settings

### Diagnostic Procedures

1. **Mode Transition Testing**: Systematic verification of all mode changes
2. **Servo Calibration**: Full-range movement testing and endpoint adjustment
3. **Communication Validation**: MAVLink message flow verification
4. **Performance Assessment**: Tracking accuracy and response time measurement
5. **Safety System Testing**: Failsafe activation and recovery procedures

This comprehensive flight modes guide provides complete documentation for all AntennaTracker operational modes, enabling effective system configuration, operation, and troubleshooting across diverse antenna tracking applications.

## References

**Source Files Analyzed**:
- `/AntennaTracker/mode.h` - Mode class hierarchy and interface definitions
- `/AntennaTracker/mode_auto.cpp` - AUTO mode implementation with vehicle tracking
- `/AntennaTracker/mode_manual.cpp` - MANUAL mode RC control implementation  
- `/AntennaTracker/mode_scan.cpp` - SCAN mode automated pattern implementation
- `/AntennaTracker/mode_servotest.cpp` - SERVOTEST mode GCS control implementation
- `/AntennaTracker/mode_guided.cpp` - GUIDED mode external attitude control

**System Integration**:
- Servo control through SRV_Channels abstraction layer
- RC input processing via RC_Channels system
- MAVLink communication for mode control and telemetry
- Parameter system for persistent configuration storage
- Hardware abstraction layer for cross-platform compatibility