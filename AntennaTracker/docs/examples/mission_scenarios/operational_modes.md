# AntennaTracker Operational Modes

## Overview

The AntennaTracker supports multiple operational modes designed to accommodate different antenna tracking scenarios, from autonomous vehicle following to manual operator control and hardware validation. Each mode implements specific algorithms optimized for different use cases while maintaining safety through comprehensive failsafe mechanisms.

### Supported Operational Modes

| Mode | Number | Description | Servo Requirements |
|------|--------|-------------|-------------------|
| **Manual** | 0 | Direct RC input to servo output mapping | Armed servos required |
| **Stop** | 1 | Disables servo movement for safety | No servo movement |
| **Scan** | 2 | Oscillating search pattern for target acquisition | Armed servos required |
| **ServoTest** | 3 | Direct PWM control for hardware validation | Armed servos required |
| **Guided** | 4 | External attitude target control via MAVLink | Armed servos required |
| **Auto** | 10 | Automatic vehicle tracking with scan fallback | Armed servos required |
| **Initializing** | 16 | System startup mode | No servo control |

### Core Architecture

All operational modes inherit from a common `Mode` base class that provides shared functionality including:
- Earth-frame to body-frame coordinate transformations
- Angle error calculations with PID control integration
- Intelligent yaw direction determination to avoid mechanical limits
- Consistent servo update mechanisms

**Source Reference**: `AntennaTracker/mode.h`, `AntennaTracker/mode.cpp`

---

## Auto Mode (Mode 10)

### Overview

Auto mode provides intelligent vehicle tracking that automatically switches between target following and area scanning based on vehicle position validity. This mode represents the primary operational state for autonomous antenna tracking applications.

### Algorithm Implementation

```cpp
void ModeAuto::update()
{
    if (tracker.vehicle.location_valid) {
        update_auto();  // Track valid vehicle position
    } else if (tracker.target_set || (tracker.g.auto_opts.get() & (1 << 0)) != 0) {
        update_scan();  // Search for vehicle when position invalid
    }
}
```

**Source Reference**: `AntennaTracker/mode_auto.cpp`

### Vehicle Tracking Algorithm (`update_auto`)

When a valid vehicle position is available, Auto mode calculates precise pointing angles:

1. **Target Calculation**: Computes yaw and pitch angles from navigation bearing and elevation
2. **Trim Application**: Applies user-configured trim values for mechanical alignment
3. **Range Limiting**: Constrains pitch within configured minimum/maximum bounds
4. **Direction Optimization**: Determines optimal yaw direction to avoid hitting mechanical limits
5. **Coordinate Transformation**: Converts earth-frame angles to body-frame servo commands
6. **Distance Gating**: Only moves servos if target exceeds minimum distance threshold

**Key Parameters:**
- `YAW_TRIM`: Mechanical yaw offset compensation (degrees)
- `PITCH_TRIM`: Mechanical pitch offset compensation (degrees)  
- `PITCH_MIN`: Minimum pitch angle limit (degrees)
- `PITCH_MAX`: Maximum pitch angle limit (degrees)
- `DISTANCE_MIN`: Minimum target distance for servo activation (meters)

### Scan Mode Fallback

When vehicle position becomes invalid, Auto mode automatically transitions to scanning:

```cpp
// Yaw scanning with configurable speed and reversal
float yaw_delta = g.scan_speed_yaw * 0.02f;
nav_status.bearing += yaw_delta * (nav_status.scan_reverse_yaw ? -1 : 1);

// Pitch scanning within mechanical limits  
const float pitch_delta = g.scan_speed_pitch * 0.02f;
if (nav_status.scan_reverse_pitch) {
    nav_status.pitch -= pitch_delta;
} else {
    nav_status.pitch += pitch_delta;
}
```

### Configuration Example

```
# Auto mode configuration for fixed-wing tracking
AUTO_OPTS = 1        # Enable scan when no target
YAW_TRIM = 0.0       # No mechanical offset
PITCH_TRIM = 0.0     # No mechanical offset
PITCH_MIN = -90      # Full downward range
PITCH_MAX = 90       # Full upward range
DISTANCE_MIN = 50    # Minimum 50m tracking distance
YAW_RANGE = 360      # Full rotation capability
SCAN_SPEED_YAW = 10  # 10 degrees/second yaw scan
SCAN_SPEED_PITCH = 5 # 5 degrees/second pitch scan
```

### Use Case Scenarios

#### Commercial UAV Operations
- **Application**: Automated tracking of survey or inspection drones
- **Configuration**: `DISTANCE_MIN = 100` to avoid near-field effects
- **Benefits**: Maintains continuous high-gain antenna alignment during mission execution

#### Search and Rescue
- **Application**: Tracking emergency response vehicles with telemetry systems
- **Configuration**: `AUTO_OPTS = 1` to enable scanning when signal lost
- **Benefits**: Automatic target reacquisition after temporary signal blockage

#### Racing Events
- **Application**: Following high-speed FPV racing drones
- **Configuration**: Reduced `DISTANCE_MIN = 10` for close-range tracking
- **Benefits**: Maintains video link during rapid direction changes

---

## Scan Mode (Mode 2)

### Overview

Scan mode implements an oscillating search pattern designed for target acquisition and area surveillance. The mode creates systematic coverage patterns in both yaw and pitch axes, making it ideal for locating targets or maintaining situational awareness.

### Search Pattern Algorithm

Scan mode creates a coordinated two-axis search pattern:

```cpp
void Mode::update_scan(void)
{
    // Yaw axis oscillation (0-360 degrees)
    if (!nav_status.manual_control_yaw) {
        float yaw_delta = g.scan_speed_yaw * 0.02f;
        nav_status.bearing += yaw_delta * (nav_status.scan_reverse_yaw ? -1 : 1);
        
        // Direction reversal at limits
        if (nav_status.bearing < 0 && nav_status.scan_reverse_yaw) {
            nav_status.scan_reverse_yaw = false;
        }
        if (nav_status.bearing > 360 && !nav_status.scan_reverse_yaw) {
            nav_status.scan_reverse_yaw = true;
        }
    }

    // Pitch axis oscillation (within configured limits)
    if (!nav_status.manual_control_pitch) {
        const float pitch_delta = g.scan_speed_pitch * 0.02f;
        if (nav_status.scan_reverse_pitch) {
            nav_status.pitch -= pitch_delta;
            if (nav_status.pitch < g.pitch_min) {
                nav_status.scan_reverse_pitch = false;
            }
        } else {
            nav_status.pitch += pitch_delta;
            if (nav_status.pitch > g.pitch_max) {
                nav_status.scan_reverse_pitch = true;
            }
        }
    }
    
    update_auto();  // Apply calculated angles to servos
}
```

**Source Reference**: `AntennaTracker/mode.cpp` (lines 29-64)

### Manual Control Override

Scan mode supports manual control override through RC inputs:
- **Manual Yaw Control**: `nav_status.manual_control_yaw` flag disables automatic yaw scanning
- **Manual Pitch Control**: `nav_status.manual_control_pitch` flag disables automatic pitch scanning
- **Hybrid Operation**: Operator can control one axis while automation handles the other

### Configuration Parameters

| Parameter | Description | Range | Default |
|-----------|-------------|-------|---------|
| `SCAN_SPEED_YAW` | Yaw scan rate (degrees/second) | 1-90 | 10 |
| `SCAN_SPEED_PITCH` | Pitch scan rate (degrees/second) | 1-45 | 5 |
| `PITCH_MIN` | Minimum pitch scan limit (degrees) | -90 to 0 | -90 |
| `PITCH_MAX` | Maximum pitch scan limit (degrees) | 0 to 90 | 90 |

### Search Pattern Examples

#### Horizon Surveillance
```
# Configuration for perimeter monitoring
SCAN_SPEED_YAW = 5    # Slow yaw for detailed coverage
SCAN_SPEED_PITCH = 2  # Slow pitch for precision
PITCH_MIN = -10       # Limit to horizon band
PITCH_MAX = 10        # Limit to horizon band
```

#### Sky Search Pattern
```
# Configuration for aerial target acquisition
SCAN_SPEED_YAW = 15   # Faster yaw for wide coverage
SCAN_SPEED_PITCH = 8  # Moderate pitch speed
PITCH_MIN = 0         # Above horizon only
PITCH_MAX = 90        # Full upward range
```

#### Ground Surveillance
```
# Configuration for ground vehicle tracking
SCAN_SPEED_YAW = 8    # Moderate coverage speed
SCAN_SPEED_PITCH = 3  # Slow pitch for precision
PITCH_MIN = -45       # Below horizon focus
PITCH_MAX = 0         # Ground level maximum
```

### Safety Considerations

⚠️ **Warning**: Scan mode continuously moves servos within configured limits. Ensure mechanical stops and range limits are properly configured to prevent damage.

⚠️ **Critical**: Verify `PITCH_MIN` and `PITCH_MAX` parameters match physical antenna constraints before enabling scan mode.

### Use Case Scenarios

#### Signal Acquisition
- **Application**: Initial setup when antenna pointing is unknown
- **Procedure**: Enable scan mode to systematically search for telemetry signals
- **Transition**: Automatic switch to Auto mode when valid position received

#### Communication Surveys
- **Application**: RF environment mapping and interference assessment  
- **Configuration**: Slow scan speeds with signal strength logging
- **Data Collection**: Record RSSI values across scan area for coverage analysis

#### Target Reacquisition
- **Application**: Recovery after signal loss during mission
- **Integration**: Triggered automatically by Auto mode when `AUTO_OPTS` bit 0 set
- **Recovery**: Returns to tracking when valid vehicle position restored

---

## Manual Mode (Mode 0)

### Overview

Manual mode provides direct operator control over antenna positioning through RC transmitter inputs. This mode offers immediate response for manual target tracking, emergency overrides, and operator training scenarios.

### Control Implementation

Manual mode creates a direct mapping from RC channel inputs to servo PWM outputs:

```cpp
void ModeManual::update()
{
    // Direct RC input to servo output mapping
    // Yaw control from RC channel
    int16_t yaw_out = tracker.channel_yaw->get_radio_in();
    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, yaw_out);
    
    // Pitch control from RC channel  
    int16_t pitch_out = tracker.channel_pitch->get_radio_in();
    SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, pitch_out);
}
```

**Source Reference**: `AntennaTracker/mode_manual.cpp`

### RC Channel Configuration

Manual mode requires proper RC channel assignment and calibration:

| Function | Default Channel | PWM Range | Direction |
|----------|----------------|-----------|-----------|
| **Yaw Control** | Channel 1 | 1000-2000μs | Configurable |
| **Pitch Control** | Channel 2 | 1000-2000μs | Configurable |

### Control Characteristics

#### Response Time
- **Latency**: <20ms from RC input to servo output
- **Update Rate**: 50Hz servo update frequency
- **Resolution**: Full RC channel resolution (typically 1024 steps)

#### Control Authority
- **Full Range**: Complete servo travel available
- **No Limits**: Software limits bypassed for maximum authority
- **Direct Control**: No PID filtering or rate limiting applied

### Safety Mechanisms

⚠️ **Critical Safety Note**: Manual mode bypasses automated safety limits and requires operator awareness of mechanical constraints.

#### Mechanical Protection
- **Hardware Stops**: Physical end-stops must prevent damage from overtravel
- **Servo Limits**: PWM output constrained to servo-safe ranges (1000-2000μs)
- **Power Management**: Servo power monitoring prevents thermal damage

#### Operational Safety
- **Line of Sight**: Operator must maintain visual contact with antenna
- **Emergency Stop**: Mode switch provides immediate control recovery
- **Failsafe Integration**: RC loss triggers configured failsafe actions

### Configuration Example

```
# Manual mode RC setup
RCMAP_YAW = 1        # RC channel 1 for yaw control
RCMAP_PITCH = 2      # RC channel 2 for pitch control
RC1_MIN = 1000       # Minimum yaw PWM value
RC1_MAX = 2000       # Maximum yaw PWM value
RC1_TRIM = 1500      # Center yaw position
RC2_MIN = 1000       # Minimum pitch PWM value  
RC2_MAX = 2000       # Maximum pitch PWM value
RC2_TRIM = 1500      # Center pitch position
```

### Operational Procedures

#### Startup Sequence
1. **Power Check**: Verify servo power and RC transmitter status
2. **Range Test**: Test full control authority at safe speeds
3. **Center Position**: Confirm trim settings for neutral antenna position
4. **Mode Switch**: Practice mode transitions for emergency procedures

#### Normal Operation
1. **Target Acquisition**: Use smooth control inputs to locate target
2. **Tracking**: Apply lead/lag compensation for moving targets
3. **Fine Adjustment**: Use trim controls for precise alignment
4. **Mode Transition**: Switch to Auto mode when automatic tracking desired

#### Emergency Procedures
1. **Immediate Override**: Switch to Manual mode for instant control recovery
2. **Safe Position**: Move antenna to mechanically safe position
3. **System Check**: Verify all functions before resuming automatic modes
4. **Incident Logging**: Record any safety events for analysis

### Use Case Scenarios

#### Training and Familiarization
- **Application**: Operator training on antenna characteristics and limitations
- **Benefits**: Develops understanding of tracking requirements and challenges
- **Safety**: Controlled environment for learning emergency procedures

#### Precision Alignment
- **Application**: High-precision pointing for calibration or testing
- **Procedure**: Manual fine-tuning beyond automatic system accuracy
- **Use Cases**: Satellite alignment, RF measurement, system validation

#### Emergency Override
- **Application**: Recovery from automatic system failures
- **Response Time**: Immediate control authority for safety-critical situations
- **Integration**: Seamless transition from any automatic mode

#### Target Handoff
- **Application**: Manual target acquisition before automatic tracking
- **Procedure**: Operator locates target, then switches to Auto mode
- **Benefits": Reduced acquisition time and improved tracking performance

---

## Guided Mode (Mode 4)

### Overview

Guided mode enables external control systems and companion computers to command precise antenna pointing through MAVLink attitude commands. This mode supports integration with sophisticated tracking algorithms, computer vision systems, and multi-vehicle coordination.

### Target Control Interface

Guided mode accepts quaternion attitude targets with optional yaw rate control:

```cpp
void ModeGuided::set_angle(const Quaternion &target_att, bool use_yaw_rate, float yaw_rate_rads) {
    _target_att = target_att;        // Target attitude quaternion
    _use_yaw_rate = use_yaw_rate;    // Enable yaw rate control
    _yaw_rate_rads = yaw_rate_rads;  // Yaw rate in radians/second
}
```

**Source Reference**: `AntennaTracker/mode.h` (lines 58-62)

### Attitude Processing Algorithm

The mode converts quaternion targets to servo commands through coordinate transformation:

```cpp
void ModeGuided::update()
{
    // Extract Euler angles from quaternion target
    float target_roll, target_pitch, target_yaw;
    _target_att.to_euler(target_roll, target_pitch, target_yaw);
    
    // Calculate angle errors and convert to body frame
    calc_angle_error(degrees(target_pitch)*100, degrees(target_yaw)*100, false);
    
    // Transform to body-frame coordinates
    float bf_pitch, bf_yaw;
    convert_ef_to_bf(target_pitch, target_yaw, bf_pitch, bf_yaw);
    
    // Update servo positions
    tracker.update_pitch_servo(bf_pitch);
    tracker.update_yaw_servo(bf_yaw);
}
```

**Source Reference**: `AntennaTracker/mode_guided.cpp`

### MAVLink Integration

#### Command Interface
Guided mode responds to the following MAVLink messages:
- **SET_ATTITUDE_TARGET**: Quaternion attitude commands with optional rates
- **COMMAND_LONG**: Mode changes and parameter updates
- **PARAM_SET**: Real-time parameter adjustments

#### Telemetry Feedback
The system provides comprehensive feedback for closed-loop control:
- **ATTITUDE**: Current antenna pointing angles and rates
- **LOCAL_POSITION_NED**: Position and velocity estimates
- **SERVO_OUTPUT_RAW**: Actual servo PWM values

### PID Control Integration

Guided mode leverages the same PID controllers used by Auto mode:

#### Pitch Control Loop
```
PID_PITCH_2_SRV Configuration:
- P Gain: 0.2 (proportional response)
- I Gain: 0.0 (integral disabled by default)  
- D Gain: 0.05 (derivative damping)
- IMAX: 4000 (integrator limit)
- Filter: 0.1 Hz (noise reduction)
```

#### Yaw Control Loop
```
PID_YAW_2_SRV Configuration:
- P Gain: 0.2 (proportional response)
- I Gain: 0.0 (integral disabled by default)
- D Gain: 0.05 (derivative damping)  
- IMAX: 4000 (integrator limit)
- Filter: 0.1 Hz (noise reduction)
```

### Configuration Parameters

| Parameter | Description | Range | Default |
|-----------|-------------|-------|---------|
| `PITCH_2_SRV_P` | Pitch PID proportional gain | 0.1-2.0 | 0.2 |
| `PITCH_2_SRV_D` | Pitch PID derivative gain | 0.0-0.2 | 0.05 |
| `YAW_2_SRV_P` | Yaw PID proportional gain | 0.1-2.0 | 0.2 |
| `YAW_2_SRV_D` | Yaw PID derivative gain | 0.0-0.2 | 0.05 |
| `YAW_SLEW_TIME` | Maximum yaw slew rate (seconds) | 0.5-10.0 | 1.0 |
| `PITCH_SLEW_TIME` | Maximum pitch slew rate (seconds) | 0.5-10.0 | 1.0 |

### External System Integration

#### Computer Vision Integration
```python
# Example Python integration with computer vision
import pymavlink.mavutil as mavutil

# Connect to antenna tracker
connection = mavutil.mavlink_connection('/dev/ttyUSB0', baud=57600)

# Send attitude target from vision system
def send_attitude_target(roll, pitch, yaw):
    connection.mav.set_attitude_target_send(
        0,  # time_boot_ms
        connection.target_system,
        connection.target_component,
        0b00000000,  # type_mask (attitude only)
        mavutil.mavlink.quaternion_from_euler(roll, pitch, yaw),
        0, 0, 0,  # body rates (unused)
        0  # thrust (unused)
    )
```

#### ROS 2 Integration
```cpp
// ROS 2 node for antenna control
class AntennaController : public rclcpp::Node {
    void target_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        // Convert ROS pose to MAVLink attitude target
        auto q = msg->pose.orientation;
        send_attitude_target(q.x, q.y, q.z, q.w);
    }
};
```

### Use Case Scenarios

#### Multi-Vehicle Coordination
- **Application**: Coordinated tracking of multiple vehicles
- **Implementation**: External algorithm determines optimal pointing
- **Benefits**: Intelligent target prioritization and handoff

#### Computer Vision Tracking
- **Application**: Visual target tracking using camera systems
- **Integration**: Real-time processing feeds pointing commands
- **Capabilities**: Human recognition, object tracking, gesture following

#### Precision Scientific Applications
- **Application**: Radio astronomy and satellite communication
- **Requirements**: Sub-degree pointing accuracy with external ephemeris
- **Integration**: Astronomical software calculates precise pointing angles

#### Formation Flying Support
- **Application**: Following formation flight demonstrations
- **Algorithm**: Predictive tracking based on formation geometry  
- **Benefits**: Smooth tracking of coordinated vehicle movements

### Safety Considerations

⚠️ **Communication Loss**: Guided mode requires continuous MAVLink communication. Configure appropriate timeouts and failsafe actions.

⚠️ **Rate Limiting**: External commands are subject to slew rate limits to prevent mechanical damage.

⚠️ **Coordinate Systems**: Ensure proper coordinate frame alignment between external system and antenna tracker.

---

## ServoTest Mode (Mode 3)

### Overview

ServoTest mode provides direct PWM control over antenna servos for hardware validation, calibration, and troubleshooting. This mode bypasses all control algorithms to enable precise servo testing and mechanical system verification.

### Direct PWM Control Interface

ServoTest mode accepts direct PWM commands through MAVLink for precise servo positioning:

```cpp
bool ModeServoTest::set_servo(uint8_t servo_num, uint16_t pwm)
{
    // Convert servo_num from 1~2 to 0~1 range
    servo_num--;
    
    // Validate servo number (1=yaw, 2=pitch)
    if (servo_num != CH_YAW && servo_num != CH_PITCH) {
        return false;
    }
    
    // Set yaw servo PWM directly
    if (servo_num == CH_YAW) {
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, pwm);
        SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_yaw);
    }
    
    // Set pitch servo PWM directly
    if (servo_num == CH_PITCH) {
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, pwm);
        SRV_Channels::constrain_pwm(SRV_Channel::k_tracker_pitch);
    }
    
    // Apply PWM outputs to hardware
    SRV_Channels::calc_pwm();
    SRV_Channels::output_ch_all();
    
    return true;
}
```

**Source Reference**: `AntennaTracker/mode_servotest.cpp`

### MAVLink Command Interface

ServoTest mode responds to `DO_SET_SERVO` MAVLink commands:

#### Command Format
```
MAV_CMD_DO_SET_SERVO
- param1: Servo number (1=yaw, 2=pitch)
- param2: PWM value (1000-2000 microseconds)
- param3-7: Unused
```

#### Example Commands
```python
# Set yaw servo to center position
connection.mav.command_long_send(
    target_system, target_component,
    mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
    0, 1, 1500, 0, 0, 0, 0, 0)

# Set pitch servo to maximum position  
connection.mav.command_long_send(
    target_system, target_component,
    mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
    0, 2, 2000, 0, 0, 0, 0, 0)
```

### Safety Constraints

#### PWM Range Limiting
- **Minimum PWM**: 1000 microseconds (hardware protection)
- **Maximum PWM**: 2000 microseconds (hardware protection)
- **Constraint Function**: `SRV_Channels::constrain_pwm()` enforces limits

#### Mechanical Protection
⚠️ **Warning**: ServoTest mode can drive servos to mechanical limits. Ensure proper configuration of servo endpoints.

⚠️ **Critical**: Verify antenna mechanical constraints before testing extreme positions.

### Servo Validation Procedures

#### Basic Functionality Test
```
Test Sequence:
1. Center Position: PWM 1500μs (both servos)
2. Yaw Limits: PWM 1000μs → 2000μs → 1500μs
3. Pitch Limits: PWM 1000μs → 2000μs → 1500μs
4. Simultaneous: Combined movements
5. Response Test: Rapid position changes
```

#### Calibration Procedure
```
Calibration Steps:
1. Mechanical Centers: Align antenna to known reference
2. PWM Centers: Record PWM values for mechanical center
3. Range Mapping: Test full mechanical travel range
4. Endpoint Setting: Configure servo min/max PWM values
5. Verification: Confirm accurate position control
```

#### Performance Validation
```
Performance Metrics:
- Response Time: PWM command to movement initiation
- Settling Time: Time to reach stable position
- Accuracy: Position repeatability testing
- Backlash: Direction change positioning error
- Load Testing: Performance under antenna load
```

### Configuration Parameters

| Parameter | Description | Range | Purpose |
|-----------|-------------|-------|---------|
| `SERVO1_MIN` | Yaw servo minimum PWM | 900-1500 | Mechanical limit protection |
| `SERVO1_MAX` | Yaw servo maximum PWM | 1500-2100 | Mechanical limit protection |
| `SERVO1_TRIM` | Yaw servo center PWM | 1000-2000 | Neutral position calibration |
| `SERVO2_MIN` | Pitch servo minimum PWM | 900-1500 | Mechanical limit protection |
| `SERVO2_MAX` | Pitch servo maximum PWM | 1500-2100 | Mechanical limit protection |
| `SERVO2_TRIM` | Pitch servo center PWM | 1000-2000 | Neutral position calibration |

### Test Scenarios

#### Manufacturing Quality Control
```python
# Automated servo test sequence
def servo_quality_test():
    positions = [1000, 1250, 1500, 1750, 2000, 1500]
    for pwm in positions:
        set_servo(1, pwm)  # Test yaw servo
        time.sleep(2)
        measure_position()
        
        set_servo(2, pwm)  # Test pitch servo  
        time.sleep(2)
        measure_position()
```

#### Field Calibration
- **Application**: On-site antenna alignment and calibration
- **Procedure**: Incremental position testing to map mechanical behavior
- **Validation**: Compass/inclinometer verification of actual antenna angles

#### Troubleshooting
- **Symptom**: Erratic tracking behavior
- **Test**: ServoTest mode isolates mechanical vs. control system issues
- **Resolution**: Direct servo control validates hardware integrity

#### Maintenance Verification
- **Schedule**: Regular servo performance validation
- **Metrics**: Response time, accuracy, and repeatability measurements
- **Trending**: Performance degradation detection over time

### Integration with Ground Control Systems

#### Mission Planner Integration
```
ServoTest Functions:
- Manual servo sliders for real-time control
- Automated test sequences with logging
- Servo calibration wizards
- Performance graphing and analysis
```

#### Command Line Interface
```bash
# MAVProxy servo test commands
servo set 1 1500    # Set yaw servo to center
servo set 2 1750    # Set pitch servo to 3/4 position
servo test 1        # Run automated test on yaw servo
servo cal 2         # Calibrate pitch servo endpoints
```

### Safety Protocols

#### Pre-Test Safety Checks
1. **Visual Inspection**: Verify antenna mechanical freedom
2. **Range Verification**: Confirm safe movement area
3. **Power Check**: Validate servo power supply stability
4. **Emergency Stop**: Test mode switching for immediate control

#### Test Environment Requirements
- **Clearance**: Minimum 2x antenna dimension safety zone
- **Personnel**: Qualified operator with emergency stop access
- **Documentation**: Test procedures and safety limits clearly defined
- **Communication**: Clear protocols for test start/stop/abort

#### Post-Test Validation
1. **Functional Check**: Verify normal operation in other modes
2. **Parameter Validation**: Confirm all settings remain correct
3. **Performance Verification**: Test automatic modes for proper operation
4. **Documentation**: Record test results and any anomalies

---

## Stop Mode (Mode 1)

### Overview

Stop mode immediately disables all servo movement and provides a safety state for maintenance, emergency situations, and system shutdown procedures. This mode serves as a protective state that prevents antenna movement while maintaining system operation.

### Implementation

```cpp
class ModeStop : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::STOP; }
    const char* name() const override { return "Stop"; }
    bool requires_armed_servos() const override { return false; }
    void update() override {};  // No servo updates performed
};
```

**Source Reference**: `AntennaTracker/mode.h` (lines 104-110)

### Safety Characteristics

#### Servo Protection
- **No Movement**: All servo update commands bypassed
- **Position Hold**: Servos maintain last commanded position
- **Power Management**: Servo power maintained for position holding
- **Safety State**: Immediate transition available from any mode

#### System Monitoring
- **Telemetry Active**: All monitoring and communication systems remain operational
- **Parameter Access**: Configuration changes permitted while stopped
- **Logging Continues**: System state logging maintained for analysis
- **Health Monitoring**: All subsystem health checks continue normally

### Use Case Scenarios

#### Emergency Stop
- **Trigger**: Immediate safety response to unsafe conditions
- **Response**: Instant servo movement cessation
- **Recovery**: Manual mode selection required to resume operation

#### Maintenance Mode
- **Application**: Physical antenna maintenance and adjustment
- **Safety**: Prevents accidental movement during work
- **Access**: Full system parameter access while mechanically safe

#### System Configuration
- **Purpose**: Safe state for parameter changes requiring no movement
- **Benefits**: Prevents mechanical disturbance during critical updates
- **Validation**: Test configuration changes before resuming operation

---

## Initializing Mode (Mode 16)

### Overview

Initializing mode provides a safe startup state during system boot and initialization procedures. This mode prevents servo movement until all subsystems have completed their startup sequences and safety checks.

### Startup Protection

```cpp
class ModeInitialising : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::INITIALISING; }
    const char* name() const override { return "Initialising"; }
    bool requires_armed_servos() const override { return false; }
    void update() override {};  // No operations during initialization
};
```

**Source Reference**: `AntennaTracker/mode.h` (lines 70-76)

### System Initialization Sequence

#### Startup Delay Protection
The system implements a configurable startup delay to prevent servo movement during boot:

```cpp
// Startup delay check in tracking.cpp
if (g.startup_delay > 0 && 
    AP_HAL::millis() - start_time_ms < g.startup_delay*1000) {
    return;  // No servo updates until delay expires
}
```

**Source Reference**: `AntennaTracker/tracking.cpp` (lines 96-100)

#### Safety Integration
- **Parameter**: `STARTUP_DELAY` (seconds)
- **Default**: System-dependent, typically 3-5 seconds
- **Purpose**: Allow all subsystems to stabilize before servo operation
- **Override**: Manual mode switch can bypass delay for emergency control

---

## Advanced Configuration and Optimization

### PID Controller Tuning

The AntennaTracker uses AC_PID controllers for both pitch and yaw axes, providing precise servo control with configurable response characteristics.

#### Default PID Parameters
```cpp
// From Parameters.h constructor
pidPitch2Srv(0.2, 0.0f, 0.05f, 0.02f, 4000.0f, 0.0f, 0.0f, 0.0f, 0.1f)
pidYaw2Srv  (0.2, 0.0f, 0.05f, 0.02f, 4000.0f, 0.0f, 0.0f, 0.0f, 0.1f)

Parameters:
- P Gain: 0.2 (proportional response)
- I Gain: 0.0 (integral term disabled)
- D Gain: 0.05 (derivative damping)
- FF Gain: 0.02 (feedforward term)
- IMAX: 4000 (integrator windup limit)
- FLTT: 0.0 (target filter disabled)
- FLTE: 0.0 (error filter disabled)  
- FLTD: 0.0 (derivative filter disabled)
- DT: 0.1 (derivative filter time constant)
```

#### Tuning Procedures

##### Step 1: Basic Proportional Response
```
Configuration:
PITCH_2_SRV_P = 0.1    # Start conservatively
PITCH_2_SRV_I = 0.0    # Disable integral term
PITCH_2_SRV_D = 0.0    # Disable derivative term

Test: Command step inputs and observe response
Goal: Smooth movement without oscillation
Adjust: Increase P gain until slight overshoot observed
```

##### Step 2: Derivative Damping
```
Configuration:
PITCH_2_SRV_D = 0.02   # Add small derivative term

Test: Rapid target changes and settling behavior  
Goal: Reduced overshoot and faster settling
Adjust: Increase D gain to eliminate overshoot
```

##### Step 3: Integral Correction
```
Configuration:
PITCH_2_SRV_I = 0.01   # Add small integral term
PITCH_2_SRV_IMAX = 500 # Limit integrator windup

Test: Long-term tracking accuracy
Goal: Zero steady-state error
Adjust: Minimum I gain for error elimination
```

### Mechanical System Optimization

#### Servo Selection Criteria
| Specification | Minimum Requirement | Recommended | Purpose |
|---------------|-------------------|-------------|---------|
| **Torque** | 10 kg-cm | 20 kg-cm | Wind load resistance |
| **Speed** | 0.2 sec/60° | 0.15 sec/60° | Target tracking capability |
| **Resolution** | 1024 steps | 4096 steps | Pointing accuracy |
| **Backlash** | <0.5° | <0.2° | Tracking precision |

#### Mechanical Design Guidelines
- **Gear Reduction**: 3:1 to 5:1 ratio for precision and torque multiplication
- **Bearing Support**: Dual ball bearings for both yaw and pitch axes
- **Counterbalancing**: CG offset compensation for consistent servo loading
- **Cable Management**: Slip rings or flexible cables for continuous rotation

### Environmental Considerations

#### Wind Load Management
```
Configuration for High Wind Conditions:
PITCH_2_SRV_P = 0.3    # Higher gain for wind resistance
PITCH_2_SRV_D = 0.1    # Increased damping
YAW_2_SRV_P = 0.25     # Wind-resistant yaw control
SCAN_SPEED_YAW = 5     # Reduced scan speed in wind
```

#### Temperature Compensation
- **Servo Performance**: Monitor servo response degradation in extreme temperatures
- **Mechanical Expansion**: Account for thermal expansion in mechanical constraints
- **Electronics Protection**: Ensure control electronics operate within temperature limits

#### Weather Protection
- **Waterproofing**: IP65 minimum rating for outdoor installations
- **Lightning Protection**: Proper grounding and surge suppression
- **Snow/Ice**: Heating elements or covers for winter operation

### Performance Monitoring and Diagnostics

#### Key Performance Indicators
```
Tracking Performance Metrics:
- Position Error: Target vs. actual antenna pointing
- Response Time: Command to servo movement initiation  
- Settling Time: Time to reach stable tracking
- Tracking Jitter: High-frequency position variation
- Signal Strength: RF performance correlation with pointing accuracy
```

#### Diagnostic Data Logging
```python
# Enable comprehensive logging for performance analysis
LOG_BITMASK = 0xFFFF   # Enable all log messages
```

Essential log messages for antenna tracking analysis:
- **SERVO**: Servo PWM outputs and targets
- **ATTITUDE**: Antenna pointing angles and rates
- **PID**: PID controller performance data
- **RCIN/RCOUT**: Control input and output signals
- **GPS**: Vehicle and tracker position data

#### Troubleshooting Common Issues

##### Poor Tracking Accuracy
```
Diagnosis Steps:
1. Check mechanical backlash and binding
2. Verify PID controller tuning
3. Validate servo response and calibration
4. Confirm GPS/vehicle position accuracy
5. Analyze tracking algorithm performance
```

##### Oscillation or Instability
```
Corrective Actions:
1. Reduce P gain (PITCH_2_SRV_P, YAW_2_SRV_P)
2. Increase D gain for damping
3. Check for mechanical resonances
4. Verify servo power supply stability
5. Examine control loop timing
```

##### Slow Response
```
Performance Optimization:
1. Increase P gain within stability limits
2. Verify servo speed specifications
3. Check mechanical friction and binding
4. Optimize control loop update rates
5. Reduce servo slew rate limits if excessive
```

## Conclusion

The AntennaTracker's comprehensive operational modes provide flexible solutions for diverse antenna tracking applications, from basic manual control to sophisticated autonomous vehicle following. Each mode is designed with specific use cases in mind while maintaining safety through integrated failsafe mechanisms and parameter validation.

**Key Design Principles:**
- **Safety First**: All modes implement appropriate safety constraints and failsafe behaviors
- **Flexibility**: Multiple operational modes accommodate different applications and skill levels
- **Integration**: Seamless compatibility with external control systems and ground stations
- **Performance**: Optimized algorithms for accurate and responsive antenna control
- **Reliability**: Robust implementations tested across diverse operational environments

**Recommended Implementation Approach:**
1. Start with Manual mode for initial setup and familiarization
2. Use ServoTest mode for hardware validation and calibration
3. Configure Scan mode for target acquisition scenarios
4. Deploy Auto mode for routine autonomous tracking operations
5. Implement Guided mode for advanced integration requirements

By understanding each mode's capabilities and appropriate applications, operators can maximize the AntennaTracker's effectiveness while maintaining safe and reliable operation across all mission scenarios.