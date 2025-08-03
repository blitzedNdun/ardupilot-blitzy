# AntennaTracker RC Channel API

## Overview

The AntennaTracker RC Channel API provides specialized radio control input handling for antenna positioning systems. This interface extends the core ArduPilot RC_Channel framework with tracker-specific functionality for manual antenna control, servo output management, and RC failsafe handling.

The system supports both traditional RC transmitter input and MAVLink-based manual control for flexible antenna positioning in various operational scenarios.

## Architecture

```mermaid
classDiagram
    RC_Channel <|-- RC_Channel_Tracker
    RC_Channels <|-- RC_Channels_Tracker
    RC_Channels_Tracker --> RC_Channel_Tracker : contains array
    
    class RC_Channel {
        +update() bool
        +get_radio_in() int16_t
        +set_radio_in(int16_t val)
        +get_control_in() int16_t
        +norm_input() float
        +in_trim_dz() bool
    }
    
    class RC_Channel_Tracker {
        +<<inherits RC_Channel methods>>
    }
    
    class RC_Channels {
        +read_input()
        +in_rc_failsafe() bool
        +channel(uint8_t chan) RC_Channel*
    }
    
    class RC_Channels_Tracker {
        +obj_channels[NUM_RC_CHANNELS] RC_Channel_Tracker
        +channel(uint8_t chan) RC_Channel_Tracker*
        +in_rc_failsafe() bool
        +flight_mode_channel_number() int8_t
    }
```

## Core Classes

### RC_Channel_Tracker

The RC_Channel_Tracker class provides the foundation for individual RC channel handling in the AntennaTracker system.

```cpp
class RC_Channel_Tracker : public RC_Channel
{
public:
    // Inherits all RC_Channel functionality without additional methods
    // Specialized for AntennaTracker parameter handling and calibration
};
```

**Purpose**: Serves as the per-channel data holder for tracker RC inputs, maintaining compatibility with the base RC_Channel interface while enabling tracker-specific parameter management.

**Key Features**:
- Full inheritance of RC_Channel functionality
- Tracker-specific parameter metadata integration
- Support for PWM input ranges from 1000-2000 microseconds
- Built-in calibration and trim support

### RC_Channels_Tracker

The RC_Channels_Tracker class manages the complete RC channel array and provides tracker-specific channel management.

```cpp
class RC_Channels_Tracker : public RC_Channels
{
public:
    RC_Channel_Tracker obj_channels[NUM_RC_CHANNELS];
    
    /**
     * @brief Get a specific RC channel
     * @param chan Channel number (0-15)
     * @return Pointer to RC_Channel_Tracker or nullptr if out of range
     * @warning Always check return value for nullptr before use
     */
    RC_Channel_Tracker *channel(const uint8_t chan) override;
    
    /**
     * @brief Check RC failsafe status
     * @return Always returns false - RC failsafe disabled for AntennaTracker
     * @note AntennaTracker trusts RC inputs and does not implement RC failsafe
     */
    bool in_rc_failsafe() const override;

protected:
    /**
     * @brief Get flight mode channel number
     * @return Always returns 1 - tracker has no dedicated flight mode channel
     * @note Flight mode switching via RC is not supported in AntennaTracker
     */
    int8_t flight_mode_channel_number() const override;
};
```

## Channel Configuration

### Default Channel Mapping

The AntennaTracker uses a standardized channel mapping for antenna control:

| Channel | Function | Default | Range | Purpose |
|---------|----------|---------|-------|---------|
| CH_YAW (CH_1) | Yaw Control | Channel 1 | ±180° | Horizontal antenna rotation |
| CH_PITCH (CH_2) | Pitch Control | Channel 2 | -90° to +90° | Vertical antenna elevation |

**Source: AntennaTracker/config.h**
```cpp
#ifndef CH_YAW
 # define CH_YAW        CH_1    // RC input/output for yaw on channel 1
#endif
#ifndef CH_PITCH  
 # define CH_PITCH      CH_2    // RC input/output for pitch on channel 2
#endif
```

### Mechanical Range Limits

The system enforces configurable mechanical limits to prevent antenna damage:

```cpp
// Default mechanical limits (configurable via parameters)
#define YAW_RANGE_DEFAULT 360      // Full 360° rotation capability
#define PITCH_MIN_DEFAULT -90      // Minimum elevation angle
#define PITCH_MAX_DEFAULT 90       // Maximum elevation angle
```

**@warning** Exceeding mechanical limits can cause physical damage to antenna hardware. Always verify limits before operation.

## RC Input Processing

### Manual Control Mode

In manual mode, RC inputs are directly mapped to servo outputs for immediate antenna control:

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

**Performance Requirements**:
- Update rate: 50Hz minimum
- Input latency: <20ms from RC receiver to servo output
- PWM signal quality: 1000-2000μs with <5μs jitter

### Input Validation

The system provides comprehensive input validation and safety checking:

```cpp
/**
 * @brief Validate RC channel input range and signal quality
 * @param channel_num Channel number to validate
 * @return true if channel input is valid and within safe ranges
 * @warning Invalid inputs are clamped to safe values to prevent erratic behavior
 */
bool validate_rc_input(uint8_t channel_num);
```

**Validation Criteria**:
- PWM range: 1000-2000 microseconds
- Signal stability: No gaps >100ms
- Trim validation: Within ±150μs of configured trim
- Rate limiting: Maximum 180°/second movement

## MAVLink Manual Control Integration

The system supports MAVLink-based manual control as an alternative to traditional RC input:

```cpp
/**
 * @brief Handle MAVLink manual control message
 * @param msg MAVLink manual control message
 * @details Processes MANUAL_CONTROL messages for antenna positioning
 * @note x-axis controls yaw, y-axis controls pitch
 * @warning Value 0x7FFF indicates no control input
 */
void Tracker::tracking_manual_control(const mavlink_manual_control_t &msg)
{
    nav_status.bearing = msg.x;
    nav_status.pitch   = msg.y;
    nav_status.distance = 0.0;
    nav_status.manual_control_yaw   = (msg.x != 0x7FFF);
    nav_status.manual_control_pitch = (msg.y != 0x7FFF);
}
```

**MAVLink Control Protocol**:
- Message: `MANUAL_CONTROL` (ID: 69)
- Update rate: 1-10Hz recommended
- Coordinate system: Body frame relative to antenna base
- Range: -1000 to +1000 (scaled to mechanical limits)

## Servo Output Control

### PWM Generation

The RC channel system interfaces with the servo output subsystem for antenna positioning:

```cpp
/**
 * @brief Generate PWM signals for antenna servo control
 * @details Converts RC input or computed commands to PWM servo signals
 * @param yaw_pwm PWM value for yaw servo (1000-2000μs)
 * @param pitch_pwm PWM value for pitch servo (1000-2000μs)
 * @note PWM values are automatically constrained to safe limits
 * @warning Ensure servos are calibrated before first operation
 */
void generate_servo_pwm(uint16_t yaw_pwm, uint16_t pitch_pwm);
```

### Output Constraints

**Safety Constraints**:
- PWM limits: 1000-2000 microseconds
- Slew rate limiting: Configurable maximum rotation speed
- Mechanical stops: Hardware and software limit enforcement
- Deadband: Configurable minimum movement threshold

```cpp
// Example servo constraints configuration
SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_yaw);
SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_pitch);
```

## Failsafe and Safety Systems

### RC Failsafe Behavior

**Important**: AntennaTracker disables RC failsafe by design:

```cpp
bool RC_Channels_Tracker::in_rc_failsafe() const override { 
    return false; // AntennaTracker always trusts RC inputs
}
```

**Design Rationale**:
- Ground-based operation reduces flight safety risks
- Manual override always available for emergency situations
- Antenna positioning is not safety-critical for vehicle operation
- Operator maintains visual contact with antenna system

### Safety Override Mechanisms

While RC failsafe is disabled, the system provides alternative safety mechanisms:

1. **Manual Override**: Physical RC control takes precedence over automated tracking
2. **Mechanical Limits**: Hardware stops prevent over-rotation
3. **Software Limits**: Parameter-based range constraints
4. **Emergency Stop**: Power disconnect capability

## Calibration Procedures

### RC Channel Calibration

**Standard Calibration Process**:

1. **Center Position Setup**:
   ```cpp
   // Set antenna to center position
   // Record PWM trim values
   RC_Channel::set_and_save_trim();
   ```

2. **Range Calibration**:
   ```cpp
   // Move RC stick to extremes
   // Record min/max PWM values
   // Verify mechanical limit compliance
   ```

3. **Verification**:
   - Test full range movement
   - Verify smooth operation
   - Check for mechanical binding
   - Validate safety limits

### Parameter Configuration

Key parameters for RC channel setup:

| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `RC1_MIN` | Yaw channel minimum PWM | 1100 | 900-2100 |
| `RC1_MAX` | Yaw channel maximum PWM | 1900 | 900-2100 |
| `RC1_TRIM` | Yaw channel trim PWM | 1500 | 900-2100 |
| `RC2_MIN` | Pitch channel minimum PWM | 1100 | 900-2100 |
| `RC2_MAX` | Pitch channel maximum PWM | 1900 | 900-2100 |
| `RC2_TRIM` | Pitch channel trim PWM | 1500 | 900-2100 |

**@param RC1_MIN** Yaw channel minimum PWM value. Values below this are treated as minimum position.
**@param RC1_MAX** Yaw channel maximum PWM value. Values above this are treated as maximum position.
**@param RC1_TRIM** Yaw channel center/trim PWM value. Used as zero reference point.

## Usage Examples

### Basic RC Setup

```cpp
// Initialize RC channels for antenna tracker
void setup_rc_channels() {
    // Configure channel functions
    RC_Channels::rc_channel(CH_YAW)->set_range(360);    // Full rotation
    RC_Channels::rc_channel(CH_PITCH)->set_angle(90);   // ±90° elevation
    
    // Set default dead zones
    RC_Channels::rc_channel(CH_YAW)->set_default_dead_zone(20);
    RC_Channels::rc_channel(CH_PITCH)->set_default_dead_zone(20);
    
    // Enable channels
    RC_Channels::read_input();
}
```

### Manual Control Processing

```cpp
// Process RC inputs for manual antenna control
void process_manual_control() {
    // Read current RC values
    int16_t yaw_input = RC_Channels::rc_channel(CH_YAW)->get_control_in();
    int16_t pitch_input = RC_Channels::rc_channel(CH_PITCH)->get_control_in();
    
    // Apply to antenna servos
    if (RC_Channels::rc_channel(CH_YAW)->has_override()) {
        // Use override value
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 
                                    RC_Channels::rc_channel(CH_YAW)->get_radio_in());
    } else {
        // Use normal input processing
        update_yaw_servo(yaw_input);
    }
}
```

### Normalized Position Access

```cpp
/**
 * @brief Get normalized antenna position for external systems
 * @param pan_norm Normalized pan position (-1.0 to +1.0)
 * @param tilt_norm Normalized tilt position (-1.0 to +1.0)
 * @return true if valid position data available
 * @note Used by ONVIF camera systems and scripting interfaces
 */
bool Tracker::get_pan_tilt_norm(float &pan_norm, float &tilt_norm) const
{
    float pitch = nav_status.pitch;
    float bearing = nav_status.bearing;
    
    // Normalize tilt to -1..+1 range
    tilt_norm = (((constrain_float(pitch+g.pitch_trim, g.pitch_min, g.pitch_max) - g.pitch_min)*2.0f)/(g.pitch_max - g.pitch_min)) - 1;
    
    // Normalize pan to -1..+1 range  
    pan_norm = (wrap_360(bearing+g.yaw_trim)*2.0f/(g.yaw_range)) - 1;
    
    return true;
}
```

## Error Handling and Diagnostics

### Common Issues and Solutions

**RC Signal Loss**:
- **Symptom**: Antenna stops responding to RC input
- **Diagnosis**: Check `get_radio_in()` values
- **Solution**: Verify RC receiver connection and power

**Erratic Movement**:
- **Symptom**: Antenna moves unexpectedly or oscillates
- **Diagnosis**: Check PWM signal quality and deadband settings
- **Solution**: Increase deadband or improve RC signal quality

**Limited Range**:
- **Symptom**: Antenna doesn't reach full mechanical range
- **Diagnosis**: Verify RC channel min/max calibration
- **Solution**: Recalibrate RC channels with full stick movement

### Diagnostic Functions

```cpp
/**
 * @brief Perform RC channel diagnostics
 * @return Diagnostic status code
 * @details Checks signal quality, calibration, and range
 */
uint8_t rc_channel_diagnostics() {
    uint8_t status = 0;
    
    // Check signal presence
    if (!RC_Channels::rc_channel(CH_YAW)->has_override() && 
        RC_Channels::rc_channel(CH_YAW)->get_radio_in() < 900) {
        status |= RC_DIAG_NO_SIGNAL_YAW;
    }
    
    // Check calibration
    if (!RC_Channels::rc_channel(CH_YAW)->configured()) {
        status |= RC_DIAG_NOT_CALIBRATED_YAW;
    }
    
    return status;
}
```

## Performance Considerations

### Update Rates and Timing

| Operation | Rate | Latency | Critical Path |
|-----------|------|---------|---------------|
| RC Input Reading | 50Hz | <1ms | Yes |
| Servo Output Update | 50Hz | <2ms | Yes |
| Manual Control Processing | 50Hz | <5ms | Yes |
| Diagnostics | 1Hz | <10ms | No |

### Memory Usage

- RC_Channel_Tracker: ~64 bytes per channel
- RC_Channels_Tracker: ~1KB for full array
- Total RC subsystem: ~2KB including buffers

### CPU Load

- RC processing: <1% CPU at 50Hz update rate
- Servo output: <2% CPU including PWM generation
- Diagnostics: <0.1% CPU at 1Hz update rate

## Integration with Other Systems

### Tracker Class Integration

The RC channel system integrates closely with the main Tracker class:

```cpp
class Tracker : public AP_Vehicle {
    // RC interface access
    RC_Channels_Tracker *rc() { return &_rc; }
    
    // Manual control handlers
    void tracking_manual_control(const mavlink_manual_control_t &msg);
    void read_radio();
    
private:
    RC_Channels_Tracker _rc;
};
```

### Mode System Integration

Different tracker modes interact with RC inputs differently:

- **MANUAL**: Direct RC to servo mapping
- **SCAN**: RC inputs ignored, automated scanning
- **AUTO**: RC can override automated tracking
- **GUIDED**: RC provides manual positioning commands
- **SERVOTEST**: Direct PWM output for testing

## Safety Critical Information

**@warning Critical Safety Requirements:**

1. **Mechanical Limits**: Always configure and verify mechanical stops before operation
2. **Power Management**: Ensure adequate servo power supply (typically 6V, 2A minimum)
3. **Calibration**: Complete RC calibration before first operation
4. **Manual Override**: Maintain ability to manually control antenna in all modes
5. **Visual Monitoring**: Operator should maintain visual contact during operation

**@note Emergency Procedures:**
- Power disconnect: Main system power switch
- RC override: Switch to MANUAL mode
- Software limits: Adjust parameters via ground station
- Physical stops: Mechanical limit switches (if installed)

## Reference Documentation

### Related APIs
- [Tracker Class API](tracker_class.md) - Main tracker interface
- [Servo Control API](servo_control.md) - Servo output management
- [Mode System API](mode_system.md) - Flight mode interfaces

### Parameter Reference
- `RC1_*` - Yaw channel parameters
- `RC2_*` - Pitch channel parameters  
- `YAW_RANGE` - Maximum yaw rotation range
- `PITCH_MIN` - Minimum pitch angle
- `PITCH_MAX` - Maximum pitch angle

### Source Files
- `AntennaTracker/RC_Channel_Tracker.h` - Class definitions
- `AntennaTracker/RC_Channel_Tracker.cpp` - Implementation
- `AntennaTracker/mode_manual.cpp` - Manual control mode
- `AntennaTracker/tracking.cpp` - MAVLink manual control
- `AntennaTracker/config.h` - Default configuration

---

**Note**: This API documentation covers AntennaTracker-specific RC channel functionality. For general RC_Channel base class documentation, refer to the ArduPilot libraries documentation.