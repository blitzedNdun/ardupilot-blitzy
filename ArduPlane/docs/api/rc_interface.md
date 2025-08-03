# RC Interface API Documentation

## Overview

The ArduPlane RC Interface provides comprehensive pilot control input processing, failsafe detection, mode switching, and manual override capabilities for fixed-wing aircraft operation. This API enables safe and reliable radio control input handling with extensive failsafe protection and flexible configuration options.

**Source Files**: `ArduPlane/RC_Channel_Plane.h`, `ArduPlane/RC_Channel_Plane.cpp`, `ArduPlane/radio.cpp`

## Architecture

```mermaid
classDiagram
    RC_Channel <|-- RC_Channel_Plane
    RC_Channels <|-- RC_Channels_Plane
    
    class RC_Channel_Plane {
        +init_aux_function(AUX_FUNC, AuxSwitchPos)
        +do_aux_function(AuxFuncTrigger) bool
        +mode_switch_changed(modeswitch_pos_t)
        -do_aux_function_change_mode(Mode::Number, AuxSwitchPos)
        -do_aux_function_q_assist_state(AuxSwitchPos)
        -do_aux_function_crow_mode(AuxSwitchPos)
        -do_aux_function_soaring_3pos(AuxSwitchPos)
        -do_aux_function_flare(AuxSwitchPos)
    }
    
    class RC_Channels_Plane {
        +obj_channels[NUM_RC_CHANNELS]
        +channel(uint8_t) RC_Channel_Plane*
        +in_rc_failsafe() bool
        +has_valid_input() bool
        +get_arming_channel() RC_Channel*
        +read_mode_switch()
        -flight_mode_channel_number() int8_t
    }
```

## Core API Classes

### RC_Channel_Plane Class

The `RC_Channel_Plane` class extends the base `RC_Channel` functionality with fixed-wing specific auxiliary function handling and mode switching capabilities.

#### Constructor and Initialization

**Function Signature:**
```cpp
void RC_Channel_Plane::init_aux_function(const RC_Channel::AUX_FUNC ch_option,
                                         const RC_Channel::AuxSwitchPos ch_flag)
```

**Purpose:** Initialize auxiliary channel functions for plane-specific operations including flight mode switches, control surface configurations, and advanced features.

**Parameters:**
- `ch_option`: Auxiliary function type (see AUX_FUNC enum)
- `ch_flag`: Initial switch position (LOW, MIDDLE, HIGH)

**Critical Implementation Notes:**
- Must be called during system initialization after parameter load
- Handles reverse throttle configuration requiring special channel setup
- Initializes flight mode switches without triggering mode changes
- Configures hardware-specific functions like crow flaps and landing flare

**Example Usage:**
```cpp
// Initialize landing flare switch on channel 7
rc_channel_plane.init_aux_function(RC_Channel::AUX_FUNC::LANDING_FLARE, 
                                   RC_Channel::AuxSwitchPos::LOW);

// Initialize mode switch for AUTO mode
rc_channel_plane.init_aux_function(RC_Channel::AUX_FUNC::AUTO, 
                                   rc_channel.get_aux_switch_pos());
```

#### Auxiliary Function Processing

**Function Signature:**
```cpp
bool RC_Channel_Plane::do_aux_function(const AuxFuncTrigger &trigger)
```

**Purpose:** Process auxiliary switch changes and execute corresponding aircraft functions with comprehensive error handling and state validation.

**Parameters:**
- `trigger.func`: Function type to execute
- `trigger.pos`: New switch position
- `trigger.source`: Trigger source (RC, GCS, Script)

**Return Value:**
- `true`: Function executed successfully
- `false`: Function rejected or failed

**Safety Considerations:**
- All mode changes validate current flight state before execution
- Critical functions like parachute release require HIGH position
- Flight mode switches include automatic reversion logic
- Quadplane functions only available when HAL_QUADPLANE_ENABLED

**Supported Auxiliary Functions:**

| Function | Switch Positions | Description | Safety Notes |
|----------|------------------|-------------|--------------|
| `MANUAL` | HIGH=Enable | Switch to manual flight mode | Direct pilot control |
| `AUTO` | HIGH=Enable | Switch to autonomous mode | Requires valid mission |
| `RTL` | HIGH=Enable | Return to launch | Requires home position |
| `LANDING_FLARE` | LOW/MIDDLE/HIGH | Landing flare control | Affects landing approach |
| `PARACHUTE_RELEASE` | HIGH=Deploy | Emergency parachute deployment | **IRREVERSIBLE ACTION** |
| `CROW_SELECT` | 3-position | Crow flap configuration | Affects lift characteristics |

#### Mode Switch Processing

**Function Signature:**
```cpp
void RC_Channel_Plane::mode_switch_changed(modeswitch_pos_t new_pos)
```

**Purpose:** Handle primary flight mode switch changes with validation and safety checks.

**Parameters:**
- `new_pos`: New mode switch position

**Implementation Details:**
- Inherited from base RC_Channel class
- Triggers mode validation before switching
- Logs all mode change attempts for debugging
- Integrates with pre-arm checks for mode availability

**Warning:** Mode switches during critical flight phases may be ignored for safety reasons.

### RC_Channels_Plane Class

The `RC_Channels_Plane` class manages all RC channels for the aircraft and provides system-level RC functionality.

#### Channel Management

**Function Signature:**
```cpp
RC_Channel_Plane* RC_Channels_Plane::channel(const uint8_t chan)
```

**Purpose:** Retrieve specific RC channel instance with bounds checking.

**Parameters:**
- `chan`: Channel number (0-based indexing)

**Return Value:**
- Valid `RC_Channel_Plane*` pointer for valid channels
- `nullptr` for invalid channel numbers

**Thread Safety:** Safe for read access from multiple threads.

#### Failsafe Detection

**Function Signature:**
```cpp
bool RC_Channels_Plane::in_rc_failsafe() const
```

**Purpose:** Determine if RC failsafe condition is currently active based on signal quality and throttle position.

**Return Value:**
- `true`: RC failsafe active - invalid or lost RC signals
- `false`: RC signals valid and within acceptable parameters

**Failsafe Triggers:**
1. **Signal Loss**: No valid RC frames received for >1000ms
2. **Throttle Failsafe**: Throttle below configured failsafe threshold
3. **Channel Timeout**: Individual channel timeouts exceed limits

**Critical Implementation:**
```cpp
bool RC_Channels_Plane::in_rc_failsafe() const
{
    return (plane.rc_failsafe_active() || plane.failsafe.rc_failsafe);
}
```

#### Input Validation

**Function Signature:**
```cpp
bool RC_Channels_Plane::has_valid_input() const
```

**Purpose:** Validate RC input quality for control system use with comprehensive safety checks.

**Return Value:**
- `true`: RC input valid for flight control
- `false`: RC input invalid - fallback to autonomous control

**Validation Criteria:**
1. Not in RC failsafe condition
2. Throttle failsafe counter is zero
3. All primary channels receiving valid data

**Safety Implementation:**
- Used by flight mode transitions to prevent unsafe mode changes
- Integrates with pre-arm checks to prevent takeoff with bad RC
- Triggers automatic failsafe actions when validation fails

#### Arming Channel Configuration

**Function Signature:**
```cpp
RC_Channel* RC_Channels_Plane::get_arming_channel() const
```

**Purpose:** Return the designated arming channel (typically rudder) for arm/disarm operations.

**Return Value:** Pointer to rudder channel used for arming stick commands

**Usage Pattern:**
- Right rudder + throttle low = ARM
- Left rudder + throttle low = DISARM
- Must be held for configured duration (default 1 second)

## Radio Input Processing API

### Control Channel Setup

**Function Signature:**
```cpp
void Plane::set_control_channels()
```

**Purpose:** Configure primary control channels with appropriate scaling and limits for different aircraft configurations.

**Channel Assignments:**
- **Roll**: Aileron control (or rudder in rudder-only mode)
- **Pitch**: Elevator control
- **Throttle**: Engine/motor control with reverse thrust support
- **Rudder**: Yaw control

**Special Configurations:**

#### Rudder-Only Mode
```cpp
if (g.rudder_only) {
    // Roll and rudder channels are the same
    channel_roll = &rc().get_yaw_channel();
} else {
    channel_roll = &rc().get_roll_channel();
}
```

#### Reverse Thrust Support
```cpp
if (have_reverse_thrust()) {
    if (have_reverse_throttle_rc_option) {
        // Use throttle as range with RC switch for reverse
        channel_throttle->set_range(100);
    } else {
        // Use throttle as angle for bidirectional control
        channel_throttle->set_angle(100);
    }
}
```

### Input Reading and Processing

**Function Signature:**
```cpp
void Plane::read_radio()
```

**Purpose:** Read RC input data, validate signals, and trigger failsafe detection with comprehensive error handling.

**Processing Pipeline:**
1. **Read RC Input**: Attempt to read from configured RC protocol
2. **Validate Signals**: Check signal quality and timing
3. **Process Failsafe**: Update failsafe counters and states
4. **Apply Stick Mixing**: Combine manual and autonomous control
5. **Handle Special Modes**: Process tailsitter and tuning inputs

**Critical Safety Checks:**
```cpp
if (!rc().read_input()) {
    control_failsafe();  // Immediate failsafe activation
    return;
}
```

**Performance Optimization:**
- Updates failsafe timestamps only when signals are valid
- Implements efficient stick mixing with fence integration
- Processes tuning inputs only when required

### Failsafe Control Implementation

**Function Signature:**
```cpp
void Plane::control_failsafe()
```

**Purpose:** Implement RC failsafe response with safe control surface positioning and mode-specific throttle handling.

**Failsafe Actions:**

#### Control Surface Safety Positioning
When RC failsafe is active:
- **Roll**: Set to trim position (wings level)
- **Pitch**: Set to trim position (level flight)
- **Rudder**: Set to trim position (straight flight)
- **Control Inputs**: All set to zero (no pilot input)

#### Mode-Specific Throttle Handling

**Quadplane Modes:**
```cpp
case Mode::Number::QSTABILIZE:
case Mode::Number::QHOVER:
case Mode::Number::QLOITER:
    if (quadplane.motors->get_desired_spool_state() > AP_Motors::DesiredSpoolState::GROUND_IDLE) {
        // Set half throttle to prevent rapid descent
        channel_throttle->set_control_in(channel_throttle->get_range() / 2);
    }
    break;
```

**Fixed-Wing Modes:**
```cpp
default:
    channel_throttle->set_control_in(0);  // Zero throttle
    break;
```

#### Failsafe Detection Algorithm

**Throttle Failsafe Counter Logic:**
```cpp
if (rc_failsafe_active()) {
    failsafe.throttle_counter++;
    if (failsafe.throttle_counter == 10) {
        // Activate failsafe after 10 consecutive bad readings
        failsafe.rc_failsafe = true;
        AP_Notify::flags.failsafe_radio = true;
    }
} else if (failsafe.throttle_counter > 0) {
    // Recovery hysteresis - slower to clear than to set
    failsafe.throttle_counter--;
    if (failsafe.throttle_counter == 0) {
        failsafe.rc_failsafe = false;
        AP_Notify::flags.failsafe_radio = false;
    }
}
```

### Throttle Validation

**Function Signature:**
```cpp
bool Plane::rc_throttle_value_ok() const
```

**Purpose:** Validate throttle position against configured failsafe thresholds with reverse throttle support.

**Return Value:**
- `true`: Throttle position acceptable for normal operation
- `false`: Throttle in failsafe range - triggers safety response

**Validation Logic:**
```cpp
if (g.throttle_fs_enabled == ThrFailsafe::Disabled) {
    return true;  // Failsafe disabled
}
if (channel_throttle->get_reverse()) {
    return channel_throttle->get_radio_in() < g.throttle_fs_value;
} else {
    return channel_throttle->get_radio_in() > g.throttle_fs_value;
}
```

**Configuration Parameters:**
- `g.throttle_fs_value`: PWM threshold for failsafe detection
- `g.throttle_fs_enabled`: Enable/disable throttle failsafe
- Typical values: 975µs for standard RC systems

### Comprehensive RC Failsafe Detection

**Function Signature:**
```cpp
bool Plane::rc_failsafe_active() const
```

**Purpose:** Determine overall RC failsafe status combining throttle and signal timeout detection.

**Failsafe Conditions:**
1. **Throttle Failsafe**: `!rc_throttle_value_ok()`
2. **Signal Timeout**: No valid RC for >1000ms

**Implementation:**
```cpp
bool Plane::rc_failsafe_active() const
{
    if (!rc_throttle_value_ok()) {
        return true;
    }
    if (millis() - failsafe.last_valid_rc_ms > 1000) {
        return true;  // 1 second timeout
    }
    return false;
}
```

**Critical Timing:** 1000ms timeout provides balance between responsiveness and false-positive prevention.

## Manual Override and Pilot Authority

### Stick Mixing and Manual Control

ArduPlane provides sophisticated manual override capabilities allowing pilots to maintain control authority even during autonomous flight modes.

#### Rudder Input Processing

**Function Signature:**
```cpp
int16_t Plane::rudder_input()
```

**Purpose:** Process rudder input with mode-specific filtering and direct rudder control options.

**Input Filtering Logic:**
1. **Rudder-Only Mode**: Discard rudder input (roll control via rudder channel)
2. **Direct Rudder Mode**: Allow rudder only in MANUAL, STABILIZE, ACRO modes
3. **Stick Mixing**: Apply rudder input in autonomous modes when enabled

**Flight Option Integration:**
```cpp
if ((flight_option_enabled(FlightOptions::DIRECT_RUDDER_ONLY)) &&
    !(control_mode == &mode_manual || control_mode == &mode_stabilize || control_mode == &mode_acro)) {
    return 0;  // No rudder input in autonomous modes
}
```

#### Exponential Control Response

**Function Signatures:**
```cpp
float Plane::roll_in_expo(bool use_dz) const
float Plane::pitch_in_expo(bool use_dz) const  
float Plane::rudder_in_expo(bool use_dz) const
```

**Purpose:** Apply exponential curves to control inputs for improved feel and precision in manual flight modes.

**Parameters:**
- `use_dz`: Apply deadzone or use raw zero-deadzone input

**Expo Curve Implementation:**
```cpp
static float channel_expo(RC_Channel *chan, int8_t expo, bool use_dz)
{
    float rin = use_dz ? chan->get_control_in() : chan->get_control_in_zero_dz();
    return SERVO_MAX * expo_curve(constrain_float(expo*0.01, 0, 1), rin/SERVO_MAX);
}
```

**Configuration Parameters:**
- `g2.man_expo_roll`: Roll axis exponential (0-100%)
- `g2.man_expo_pitch`: Pitch axis exponential (0-100%)  
- `g2.man_expo_rudder`: Rudder axis exponential (0-100%)

### Throttle Control and Safety

#### Throttle Position Detection

**Function Signature:**
```cpp
bool Plane::throttle_at_zero() const
```

**Purpose:** Detect idle throttle position supporting both standard and center-trim throttle configurations.

**Configuration Support:**
```cpp
const bool center_trim = flight_option_enabled(FlightOptions::CENTER_THROTTLE_TRIM);
if (center_trim && channel_throttle->in_trim_dz()) {
    return true;  // Center-sprung throttle at trim
}
if (!center_trim && channel_throttle->in_min_dz()) {
    return true;  // Standard throttle at minimum
}
```

**Use Cases:**
- Pre-arm safety checks
- Engine shutdown detection
- Takeoff readiness validation

### Servo Trim and Calibration

**Function Signature:**
```cpp
void Plane::trim_radio()
```

**Purpose:** Calibrate servo trim positions to current control surface positions with comprehensive safety validation.

**Safety Preconditions:**
1. **Valid RC Input**: `!failsafe.rc_failsafe`
2. **Manual Mode**: `control_mode == &mode_manual`
3. **Centered Sticks**: Roll/pitch within 20% of center
4. **Aircraft Stable**: Gyro movement <30°/second

**Trim Process:**
1. **Primary Surfaces**: Aileron, elevator, rudder
2. **Elevon Surfaces**: Left/right elevon trim
3. **V-tail Surfaces**: Left/right V-tail trim
4. **Differential Spoilers**: Only if no rudder input
5. **Flaperons**: Only if no flap input

**Error Conditions:**
```cpp
if (labs(channel_roll->get_control_in()) > (channel_roll->get_range() * 0.2) ||
    labs(channel_pitch->get_control_in()) > (channel_pitch->get_range() * 0.2)) {
    gcs().send_text(MAV_SEVERITY_ERROR, "trim failed, large roll and pitch input");
    return;
}
```

## Configuration Examples

### Standard Fixed-Wing Configuration

**Basic Setup:**
```cpp
// Channel assignment (typical)
// CH1: Aileron (Roll)
// CH2: Elevator (Pitch)  
// CH3: Throttle
// CH4: Rudder (Yaw)
// CH5: Flight Mode Switch
// CH6: Landing Flare
// CH7: Crow Flaps
// CH8: Reverse Throttle

// Initialize primary channels
Plane::set_control_channels();

// Configure deadzone for smooth control
channel_roll->set_default_dead_zone(30);     // 30µs deadzone
channel_pitch->set_default_dead_zone(30);
channel_rudder->set_default_dead_zone(30);
channel_throttle->set_default_dead_zone(30);

// Setup exponential response for manual modes
g2.man_expo_roll = 30;    // 30% exponential on roll
g2.man_expo_pitch = 30;   // 30% exponential on pitch
g2.man_expo_rudder = 0;   // Linear rudder response
```

### Taildragger Configuration

**Special Considerations:**
```cpp
// Enable taildragger-specific features
rc().find_channel_for_option(RC_Channel::AUX_FUNC::FBWA_TAILDRAGGER);

// Configure ground steering
g.ground_steer_alt = 0;           // Always use rudder for steering
g.ground_steer_dps = 90;          // 90°/second max turn rate

// Wheelbarow-type steering setup
SRV_Channels::set_function(SRV_Channel::k_steering, SRV_Channel::k_rudder);
```

### Reverse Thrust Configuration

**Hardware Setup:**
```cpp
// Method 1: RC Switch Control
rc_channel_aux.init_aux_function(RC_Channel::AUX_FUNC::REVERSE_THROTTLE, 
                                 RC_Channel::AuxSwitchPos::LOW);
have_reverse_throttle_rc_option = true;

// Method 2: Bidirectional Throttle
channel_throttle->set_angle(100);  // -100 to +100 range
SRV_Channels::set_angle(SRV_Channel::k_throttle, 100);
```

### QuadPlane VTOL Configuration

**Transition Control:**
```cpp
#if HAL_QUADPLANE_ENABLED
// Q_ASSIST switch for transition assistance
rc_channel_aux.init_aux_function(RC_Channel::AUX_FUNC::Q_ASSIST,
                                 RC_Channel::AuxSwitchPos::MIDDLE);

// Forward throttle control in VTOL modes
quadplane.rc_fwd_thr_ch = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FWD_THR);

// VTOL mode switches
rc_channel_aux.init_aux_function(RC_Channel::AUX_FUNC::QSTABILIZE,
                                 RC_Channel::AuxSwitchPos::LOW);
rc_channel_aux.init_aux_function(RC_Channel::AUX_FUNC::QRTL,
                                 RC_Channel::AuxSwitchPos::HIGH);
#endif
```

## Safety Systems Integration

### Pre-arm Checks Integration

The RC interface integrates with ArduPlane's comprehensive pre-arm safety system:

**RC-Related Pre-arm Checks:**
1. **RC Calibration**: All channels within expected ranges
2. **Mode Switch**: Valid flight mode selected
3. **Throttle Position**: At idle for safety
4. **Failsafe Status**: No active RC failsafe condition
5. **Trim Positions**: Control surfaces properly trimmed

### Emergency Procedures

**Pilot Override Hierarchy:**
1. **Manual Mode**: Direct pilot control overrides all automation
2. **RC Failsafe**: Automatic reversion to safe flight mode
3. **Stick Mixing**: Pilot input combined with autonomous control
4. **Mode Switch**: Immediate pilot-commanded mode changes

**Critical Emergency Functions:**
```cpp
// Emergency landing enable
case AUX_FUNC::EMERGENCY_LANDING_EN:
    plane.emergency_landing = (ch_flag == AuxSwitchPos::HIGH);

// Parachute deployment (irreversible)
case AUX_FUNC::PARACHUTE_RELEASE:
    if (ch_flag == AuxSwitchPos::HIGH) {
        plane.parachute_manual_release();
    }

// Auto landing abort
case AUX_FUNC::PLANE_AUTO_LANDING_ABORT:
    if (ch_flag == AuxSwitchPos::HIGH) {
        plane.trigger_land_abort(0);
    }
```

## Performance Considerations

### Real-time Processing

**RC Input Timing:**
- **Read Rate**: 50Hz typical (20ms intervals)
- **Processing Time**: <1ms per cycle
- **Failsafe Detection**: <200ms response time
- **Mode Switching**: <100ms transition time

### Memory Usage

**Static Allocation:**
- `RC_Channel_Plane obj_channels[NUM_RC_CHANNELS]`: ~2KB
- Failsafe state variables: <100 bytes
- Configuration parameters: ~500 bytes

### CPU Load Impact

**Optimization Features:**
- Efficient channel polling with early termination
- Lazy evaluation of exponential curves
- Cached trim calculations
- Fast failsafe counter logic

## Error Handling and Diagnostics

### Error Reporting

**GCS Messages:**
```cpp
// Failsafe activation
gcs().send_text(MAV_SEVERITY_WARNING, "Throttle failsafe on");

// Trim operation results  
gcs().send_text(MAV_SEVERITY_ERROR, "trim failed, large roll and pitch input");

// Mode change notifications
gcs().send_text(MAV_SEVERITY_INFO, "RevThrottle: ENABLE");
```

### Diagnostic Parameters

**Key Status Variables:**
- `failsafe.rc_failsafe`: Overall RC failsafe state
- `failsafe.throttle_counter`: Consecutive bad throttle readings
- `failsafe.last_valid_rc_ms`: Timestamp of last valid RC frame
- `failsafe.AFS_last_valid_rc_ms`: Advanced failsafe RC timestamp

### Common Issues and Solutions

**Problem: RC Failsafe False Triggers**
- **Cause**: Throttle failsafe threshold too high
- **Solution**: Adjust `g.throttle_fs_value` parameter
- **Validation**: Monitor throttle PWM values during normal operation

**Problem: Mode Switch Not Responding**
- **Cause**: Invalid mode or pre-arm check failure
- **Solution**: Verify pre-arm status and mode availability
- **Debug**: Check GCS messages for specific error conditions

**Problem: Stick Mixing Not Working**
- **Cause**: Flight mode doesn't support stick mixing
- **Solution**: Enable appropriate flight options or change modes
- **Configuration**: Verify `stick_mixing_enabled()` for current mode

## Thread Safety and Concurrency

### Interrupt Safety

**RC Input Reading:**
- RC input processed in main thread only
- Failsafe detection uses atomic operations where possible
- Channel value updates are not interrupt-safe

**Critical Sections:**
```cpp
// Failsafe state updates must be atomic
hal.scheduler->disable_interrupts();
failsafe.rc_failsafe = true;
hal.scheduler->enable_interrupts();
```

### Multi-threading Considerations

**Safe Operations:**
- Reading channel values from control loops (read-only access)
- Failsafe status queries (atomic boolean reads)
- Mode switch requests (queued through main thread)

**Unsafe Operations:**
- Direct channel value modification from multiple threads
- Concurrent trim operations
- Simultaneous auxiliary function processing

## Integration with Other Systems

### Flight Mode System Integration

**Mode Change Validation:**
```cpp
void RC_Channel_Plane::do_aux_function_change_mode(const Mode::Number number,
                                                   const AuxSwitchPos ch_flag)
{
    switch(ch_flag) {
    case AuxSwitchPos::HIGH:
        // Validate mode availability before switching
        plane.set_mode_by_number(number, ModeReason::AUX_FUNCTION);
        break;
    default:
        // Return to mode switch position if currently in this mode
        if (plane.control_mode->mode_number() == number) {
            rc().reset_mode_switch();
        }
    }
}
```

### Servo Output Integration

**Control Surface Mapping:**
- RC inputs processed through servo output system
- Trim values applied at servo level
- Failsafe positions configured per servo channel
- Mix ratios applied for complex control surfaces

### Ground Control Station Integration

**MAVLink Integration:**
- RC channel values streamed in RC_CHANNELS_RAW messages
- Failsafe status reported in SYS_STATUS
- Parameter updates synchronized with RC configuration
- Remote RC override capability through MAVLink

## Conclusion

The ArduPlane RC Interface API provides comprehensive and safety-critical functionality for pilot control input processing. The system prioritizes flight safety through multiple layers of failsafe protection while maintaining flexibility for diverse aircraft configurations and operational requirements.

**Key Strengths:**
- Robust failsafe detection and response
- Flexible auxiliary function configuration
- Comprehensive manual override capabilities
- Integration with advanced features like QuadPlane VTOL

**Safety Features:**
- Multi-layer failsafe protection
- Pre-arm validation integration
- Emergency procedure support
- Real-time input validation

For additional information, refer to:
- [ArduPlane Flight Modes API](flight_modes.md)
- [ArduPlane Safety Systems API](safety_systems.md)
- [ArduPlane Core API](Plane.md)
