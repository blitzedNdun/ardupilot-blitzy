# ArduCopter RC Channel Processing API Documentation

## Overview

The ArduCopter RC channel processing system provides comprehensive manual control input handling, flight mode switching, and auxiliary function management for multirotor vehicles. The system is built around two primary classes: `RC_Channel_Copter` for individual channel processing and `RC_Channels_Copter` for multi-channel coordination and system-wide RC management.

## Architecture

### Class Hierarchy

```mermaid
classDiagram
    RC_Channel <|-- RC_Channel_Copter
    RC_Channels <|-- RC_Channels_Copter
    RC_Channels_Copter --> RC_Channel_Copter : manages
    Copter --> RC_Channels_Copter : contains
    
    class RC_Channel_Copter {
        +init_aux_function()
        +do_aux_function()
        +mode_switch_changed()
        -do_aux_function_change_mode()
        -do_aux_function_change_air_mode()
        -do_aux_function_change_force_flying()
    }
    
    class RC_Channels_Copter {
        +has_valid_input()
        +in_rc_failsafe()
        +get_arming_channel()
        +arming_check_throttle()
        +save_trim()
        +auto_trim_run()
        +flight_mode_channel_number()
    }
```

## Core Components

### Primary Flight Control Channels

ArduCopter maintains pointers to the four primary flight control channels within the main `Copter` class:

```cpp
RC_Channel *channel_roll;      ///< Roll axis control channel (default: channel 1)
RC_Channel *channel_pitch;     ///< Pitch axis control channel (default: channel 2) 
RC_Channel *channel_throttle;  ///< Throttle control channel (default: channel 3)
RC_Channel *channel_yaw;       ///< Yaw axis control channel (default: channel 4)
```

These channels provide direct access to pilot control inputs for the primary flight axes, with configurable mapping through the RC channel system.

### RC Channel Mapping System

The RC channel mapping system (`RCMapper rcmap`) provides flexible assignment of logical control functions to physical RC channels:

| Function | Parameter | Default Channel | Purpose |
|----------|-----------|----------------|---------|
| Roll | RCMAP_ROLL | 1 | Lateral movement control |
| Pitch | RCMAP_PITCH | 2 | Forward/backward movement |
| Throttle | RCMAP_THROTTLE | 3 | Vertical thrust control |
| Yaw | RCMAP_YAW | 4 | Rotational movement control |

## RC_Channel_Copter Class

### Public Interface

#### Core Functionality

```cpp
/**
 * @brief Initialize auxiliary function behavior for copter-specific operations
 * 
 * @param ch_option Auxiliary function type to initialize
 * @param ch_flag Initial switch position
 * 
 * @details Sets up auxiliary function behavior based on the configured switch type.
 *          Different auxiliary functions require different initialization procedures
 *          to ensure safe operation from system startup.
 * 
 * @note Called during system initialization for all configured auxiliary functions
 * @see AUX_FUNC enumeration for available auxiliary functions
 */
void init_aux_function(AUX_FUNC ch_option, AuxSwitchPos ch_flag) override;
```

```cpp
/**
 * @brief Execute auxiliary function based on switch trigger event
 * 
 * @param trigger Auxiliary function trigger containing function type, position, and source
 * @return true if function was handled successfully, false otherwise
 * 
 * @details Processes auxiliary switch position changes and executes the corresponding
 *          vehicle action. Handles over 50 different auxiliary functions including
 *          flight mode changes, system configuration, and specialized operations.
 * 
 * @warning Some auxiliary functions affect critical flight systems. Ensure proper
 *          understanding of function behavior before assignment to switches.
 * 
 * @see AuxFuncTrigger structure for trigger event details
 */
bool do_aux_function(const AuxFuncTrigger &trigger) override;
```

### Flight Mode Management

```cpp
/**
 * @brief Handle flight mode switch position changes
 * 
 * @param new_pos New flight mode switch position (0-5)
 * 
 * @details Processes flight mode switch position changes and transitions the vehicle
 *          to the configured flight mode. Also manages simple mode configuration
 *          based on stored parameters when auxiliary switches are not configured.
 * 
 * @note Flight mode mapping configured via FLTMODE* parameters
 * @warning Invalid flight mode positions are ignored for safety
 */
void mode_switch_changed(modeswitch_pos_t new_pos) override;
```

### Auxiliary Function Categories

#### Flight Mode Functions
Controls vehicle flight behavior and operational modes:

- **Primary Flight Modes**: `STABILIZE`, `ALTHOLD`, `LOITER`, `AUTO`, `RTL`, `LAND`
- **Advanced Modes**: `GUIDED`, `CIRCLE`, `POSHOLD`, `BRAKE`, `THROW`
- **Specialized Modes**: `SMART_RTL`, `ZIGZAG`, `FLOWHOLD`, `FOLLOW`

```cpp
// Example: RTL mode auxiliary function
case AUX_FUNC::RTL:
    do_aux_function_change_mode(Mode::Number::RTL, ch_flag);
    break;
```

#### Safety and Emergency Functions
Critical safety systems and emergency procedures:

- **Emergency Actions**: `PARACHUTE_RELEASE`, `PARACHUTE_3POS`, `MOTOR_INTERLOCK`
- **Safety Modes**: `SIMPLE_MODE`, `SUPERSIMPLE_MODE`, `STANDBY`

```cpp
// Example: Parachute deployment function
case AUX_FUNC::PARACHUTE_RELEASE:
    if (ch_flag == AuxSwitchPos::HIGH) {
        copter.parachute_manual_release();
    }
    break;
```

#### Control Enhancement Functions
Modify control behavior and response characteristics:

- **Control Modes**: `ACRO_TRAINER`, `ATTCON_FEEDFWD`, `ATTCON_ACCEL_LIM`
- **Flight Assist**: `PRECISION_LOITER`, `SURFACE_TRACKING`, `AIRMODE`

```cpp
// Example: Attitude control feedforward toggle
case AUX_FUNC::ATTCON_FEEDFWD:
    copter.attitude_control->bf_feedforward(ch_flag == AuxSwitchPos::HIGH);
    break;
```

## RC_Channels_Copter Class

### System Status and Validation

```cpp
/**
 * @brief Check if RC inputs are valid for flight control
 * 
 * @return true if RC inputs are valid and safe to use
 * 
 * @details Validates that RC system is not in failsafe condition and that
 *          radio communication is functioning normally. Used by flight control
 *          system to determine when manual control is available.
 * 
 * @note Returns false during radio failsafe or communication loss
 * @see in_rc_failsafe() for failsafe status checking
 */
bool has_valid_input() const override;
```

```cpp
/**
 * @brief Check if RC system is in failsafe condition
 * 
 * @return true if RC failsafe is active
 * 
 * @details Indicates whether the RC system has detected a failsafe condition
 *          such as signal loss, low signal quality, or communication timeout.
 *          Used to trigger failsafe recovery actions.
 * 
 * @warning Failsafe conditions require immediate attention and may trigger
 *          autonomous recovery modes like RTL or emergency landing.
 */
bool in_rc_failsafe() const;
```

### Arming and Safety Integration

```cpp
/**
 * @brief Get the RC channel used for vehicle arming
 * 
 * @return Pointer to the yaw channel used for arming sequences
 * 
 * @details Returns the RC channel that participates in the stick-based arming
 *          sequence. For copters, the yaw channel (rudder) is used in combination
 *          with throttle for arming and disarming commands.
 * 
 * @note Arming requires throttle low and yaw full right for arm sequence
 * @see AP_Arming system for complete arming requirements
 */
RC_Channel *get_arming_channel(void) const override;
```

```cpp
/**
 * @brief Determine if throttle arming checks should be performed
 * 
 * @return true if standard throttle arming checks should run
 * 
 * @details Checks whether the standard throttle-based arming validation should
 *          be performed. For copters with center-sprung throttle configuration,
 *          this returns false as the copter implements its own specialized checks.
 * 
 * @note Center-sprung throttle requires different arming validation logic
 */
bool arming_check_throttle() const override;
```

### Trim and Calibration System

```cpp
/**
 * @brief Save current stick positions as trim values
 * 
 * @details Captures current roll and pitch stick positions and adds them as
 *          permanent trim adjustments to the AHRS system. Used to compensate
 *          for systematic attitude errors or stick center offsets.
 * 
 * @warning Should only be called when vehicle is in stable hover with
 *          minimal control input required for level flight.
 * 
 * @note Trim values are stored persistently and affect all flight modes
 * @see AHRS trim system for attitude reference adjustment implementation
 */
void save_trim();
```

### Auto-Trim Functionality

When enabled, ArduCopter supports automatic trim adjustment during flight:

```cpp
/**
 * @brief Execute automatic trim adjustment process
 * 
 * @details Continuously adjusts AHRS trim values based on attitude control
 *          targets required to maintain level flight. Designed to compensate
 *          for center-of-gravity shifts or systematic attitude errors.
 * 
 * @warning Must be used only in appropriate flight modes and conditions.
 *          Improper use may introduce unwanted attitude offsets.
 * 
 * @note Auto-trim process requires stable flight conditions to work correctly
 */
void auto_trim_run();
```

```cpp
/**
 * @brief Cancel active auto-trim operation
 * 
 * @details Stops the automatic trim adjustment process and restores original
 *          trim values. Used when auto-trim operation needs to be aborted due
 *          to flight mode changes or pilot intervention.
 * 
 * @note Automatically called when switching to incompatible flight modes
 */
void auto_trim_cancel();
```

## Integration with Vehicle Systems

### Flight Mode Integration

The RC channel system integrates closely with the flight mode system to provide seamless mode transitions:

```cpp
// Flight mode switch processing
if (!copter.set_mode((Mode::Number)copter.flight_modes[new_pos].get(), 
                     ModeReason::RC_COMMAND)) {
    return; // Mode change failed, maintain current mode
}
```

### Simple Mode Management

ArduCopter supports simple and super simple modes for easier pilot control:

```cpp
// Simple mode configuration from RC input
if (BIT_IS_SET(copter.g.super_simple, new_pos)) {
    copter.set_simple_mode(Copter::SimpleMode::SUPERSIMPLE);
} else {
    copter.set_simple_mode(BIT_IS_SET(copter.g.simple_modes, new_pos) ? 
                          Copter::SimpleMode::SIMPLE : Copter::SimpleMode::NONE);
}
```

### Parameter Integration

The RC system integrates with the parameter system for flexible configuration:

| Parameter Category | Examples | Purpose |
|-------------------|----------|---------|
| Channel Mapping | `RCMAP_ROLL`, `RCMAP_PITCH` | Assign logical functions to physical channels |
| Flight Modes | `FLTMODE1`-`FLTMODE6` | Configure available flight modes per switch position |
| Auxiliary Functions | `RC7_OPTION`, `RC8_OPTION` | Assign auxiliary functions to spare channels |
| Failsafe | `RC_FS_THR`, `FS_THR_ENABLE` | Configure failsafe behavior and thresholds |

## Safety Considerations

### Critical Safety Features

1. **Failsafe Integration**: RC system monitors communication health and triggers failsafe actions
2. **Input Validation**: All RC inputs are range-checked and validated before use
3. **Mode Safety**: Flight mode changes include safety validation and prerequisite checking
4. **Emergency Override**: Pilot can override autonomous modes through RC input

### Failsafe Behavior

The RC system implements multiple layers of failsafe protection:

```cpp
// Radio failsafe detection
bool RC_Channels_Copter::in_rc_failsafe() const {
    return copter.failsafe.radio;
}

// Input validity checking  
bool RC_Channels_Copter::has_valid_input() const {
    if (in_rc_failsafe()) {
        return false;
    }
    if (copter.failsafe.radio_counter != 0) {
        return false;
    }
    return true;
}
```

### Arming Safety

The RC system participates in comprehensive arming safety checks:

- **Throttle Position**: Ensures throttle is at minimum before arming
- **Switch Positions**: Validates auxiliary switches are in safe positions  
- **Control Range**: Verifies all channels are properly calibrated
- **Failsafe Status**: Prevents arming during active failsafe conditions

## Configuration Examples

### Basic RC Setup

```cpp
// Configure primary control channels
RCMAP_ROLL     1    // Roll on channel 1
RCMAP_PITCH    2    // Pitch on channel 2  
RCMAP_THROTTLE 3    // Throttle on channel 3
RCMAP_YAW      4    // Yaw on channel 4

// Configure flight mode switch
FLIGHT_MODE_CHAN  5  // Flight mode switch on channel 5

// Set up flight modes
FLTMODE1  0          // Stabilize
FLTMODE2  2          // AltHold  
FLTMODE3  5          // Loiter
FLTMODE4  3          // Auto
FLTMODE5  6          // RTL
FLTMODE6  9          // Land
```

### Auxiliary Function Configuration

```cpp
// Configure auxiliary functions
RC7_OPTION   9       // Camera trigger on channel 7
RC8_OPTION   19      // Gripper control on channel 8
RC9_OPTION   21      // Parachute release on channel 9
RC10_OPTION  58      // Clear waypoints on channel 10

// Configure tuning channel
TUNE_CHAN    6       // Use channel 6 for in-flight tuning
```

### Failsafe Configuration

```cpp
// RC failsafe settings
RC_FS_THR     975    // Failsafe throttle threshold (PWM)
FS_THR_ENABLE 1      // Enable RC failsafe
FS_THR_VALUE  2      // RTL on RC failsafe

// GCS failsafe integration
FS_GCS_ENABLE 1      // Enable GCS failsafe
```

## Usage Patterns

### Custom RC Function Implementation

To add custom RC functionality:

1. **Define Function**: Add new `AUX_FUNC` enumeration value
2. **Initialize**: Add initialization case in `init_aux_function()`  
3. **Implement**: Add processing case in `do_aux_function()`
4. **Test**: Validate behavior in all flight modes

### In-Flight Parameter Tuning

The RC system supports real-time parameter adjustment:

```cpp
RC_Channel *rc_tuning;  // Pointer to tuning channel

// Tuning parameters
TUNE_PARAM     1        // Parameter to tune (Rate Roll P)
TUNE_RANGE     2.0      // Tuning range (+/- from default)
TUNE_LOW       0.1      // Minimum parameter value
TUNE_HIGH      0.3      // Maximum parameter value
```

## Performance Characteristics

### Update Rates

- **RC Input Reading**: 50Hz (standard servo refresh rate)
- **Auxiliary Function Processing**: On-change detection (immediate response)
- **Mode Switch Processing**: Immediate with debouncing
- **Failsafe Monitoring**: 50Hz continuous monitoring

### Memory Usage

- **RC_Channel_Copter**: ~64 bytes per channel instance
- **RC_Channels_Copter**: ~512 bytes for complete system
- **Channel Pointers**: 4 bytes per primary channel reference
- **Mode Configuration**: 6 bytes for flight mode array

## Integration Testing

### Validation Procedures

1. **Channel Calibration**: Verify full range and center positions
2. **Mode Switching**: Test all configured flight mode transitions
3. **Auxiliary Functions**: Validate each configured auxiliary function
4. **Failsafe Response**: Test failsafe detection and recovery actions
5. **Safety Interlocks**: Verify arming and disarming sequences

### Common Issues and Solutions

| Issue | Symptom | Solution |
|-------|---------|----------|
| Mode switch not working | Flight mode doesn't change | Check `FLIGHT_MODE_CHAN` parameter |
| Aux function not responding | Switch has no effect | Verify `RC*_OPTION` parameter assignment |
| Failsafe not triggering | No response to signal loss | Check `RC_FS_THR` threshold setting |
| Arming issues | Cannot arm via RC | Verify throttle and yaw channel mapping |

## References

### Source Files
- `RC_Channel_Copter.h`: Class definitions and interface declarations
- `RC_Channel_Copter.cpp`: Implementation of RC processing logic
- `Copter.h`: Integration with main vehicle class and channel pointers

### Related Systems
- **Mode System**: Flight mode implementations and transitions
- **Arming System**: Safety checks and arming/disarming logic
- **Failsafe System**: Emergency detection and recovery procedures
- **Parameter System**: Configuration storage and validation

### External Documentation
- **RC Channel Library**: Base RC channel functionality and protocols
- **MAVLink Protocol**: Ground control station communication
- **ArduPilot Parameters**: Complete parameter reference documentation