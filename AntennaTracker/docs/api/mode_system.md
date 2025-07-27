# AntennaTracker Mode System API Documentation

## Overview

The AntennaTracker mode system provides a flexible framework for controlling antenna tracking behavior through multiple operational modes. The system implements a polymorphic architecture where each mode inherits from an abstract `Mode` base class and provides specific tracking behaviors for different operational scenarios.

The mode system enables the tracker to:
- Follow moving targets automatically (Auto mode)
- Accept external guidance commands (Guided mode) 
- Perform manual pilot control (Manual mode)
- Execute scanning patterns (Scan mode)
- Test servo functionality (ServoTest mode)
- Maintain stationary position (Stop mode)

## Mode Base Class

### Abstract Mode Class

The `Mode` class serves as the abstract base class for all tracking modes, defining the common interface that all concrete modes must implement.

```cpp
class Mode {
public:
    enum class Number {
        MANUAL=0,      // Manual pilot control
        STOP=1,        // Stationary mode
        SCAN=2,        // Scanning pattern mode
        SERVOTEST=3,   // Servo testing mode
        GUIDED=4,      // External guidance mode
        AUTO=10,       // Automatic tracking mode
        INITIALISING=16 // System initialization mode
        // Mode number 30 reserved for "offboard" for external/lua control.
    };

    Mode() {}
    
    // Virtual interface methods (must be implemented by concrete modes)
    virtual Mode::Number number() const = 0;
    virtual const char* name() const = 0;
    virtual bool requires_armed_servos() const = 0;
    virtual void update() = 0;

protected:
    // Utility methods for coordinate conversion and tracking
    void update_scan();
    void update_auto();
    bool get_ef_yaw_direction();
    void calc_angle_error(float pitch, float yaw, bool direction_reversed);
    void convert_ef_to_bf(float pitch, float yaw, float& bf_pitch, float& bf_yaw);
    bool convert_bf_to_ef(float pitch, float yaw, float& ef_pitch, float& ef_yaw);
};
```

#### Core Virtual Methods

##### `number()` - Mode Identification
**Signature:** `virtual Mode::Number number() const = 0`

Returns the unique numerical identifier for this mode instance.

**Returns:** Mode enumeration value identifying the specific mode type

**Usage:** Used by the mode manager to identify and switch between different operational modes

##### `name()` - Human Readable Mode Name  
**Signature:** `virtual const char* name() const = 0`

Returns a human-readable string name for the mode.

**Returns:** Null-terminated string containing the mode name

**Usage:** Used for telemetry reporting, logging, and ground control station display

##### `requires_armed_servos()` - Servo Arming Requirements
**Signature:** `virtual bool requires_armed_servos() const = 0`

Indicates whether this mode requires the servo outputs to be armed before operation.

**Returns:** 
- `true` - Mode requires armed servos for safe operation
- `false` - Mode can operate with disarmed servos

**⚠️ Safety Warning:** Modes that return `true` will not function properly if servos are not armed. Ensure proper arming sequence before entering these modes.

##### `update()` - Main Mode Control Loop
**Signature:** `virtual void update() = 0` 

Main control loop method called at regular intervals (typically 50Hz) to execute mode-specific tracking behavior.

**⚠️ Safety Critical:** This method must complete execution within the allocated time budget to maintain real-time control performance.

## Mode Enumeration

The `Mode::Number` enumeration defines the numeric identifiers and mapping for all available tracking modes:

| Mode Value | Numeric ID | Description | Servo Arming Required |
|------------|------------|-------------|----------------------|
| `MANUAL` | 0 | Direct pilot control via RC inputs | ✓ |
| `STOP` | 1 | Stationary positioning, no movement | ✗ |
| `SCAN` | 2 | Automated scanning pattern | ✓ |
| `SERVOTEST` | 3 | Individual servo testing mode | ✓ |
| `GUIDED` | 4 | External command guidance | ✓ |
| `AUTO` | 10 | Automatic target tracking | ✓ |
| `INITIALISING` | 16 | System startup mode | ✗ |

**Note:** Mode number 30 is reserved for future "offboard" control via external scripts or Lua scripting.

## Concrete Mode Implementations

### ModeAuto - Automatic Target Tracking

Automatically tracks moving targets using position data from external sources (typically MAVLink telemetry).

```cpp
class ModeAuto : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::AUTO; }
    const char* name() const override { return "Auto"; }
    bool requires_armed_servos() const override { return true; }
    void update() override;
};
```

#### Behavior Description
- **Primary Function:** Automatically track moving vehicles or targets
- **Data Source:** Vehicle position data via MAVLink telemetry
- **Fallback Behavior:** Switches to scanning mode when no valid target is available
- **Update Rate:** 50Hz control loop execution

#### Operation Logic
1. **Target Valid:** When vehicle location is valid, executes precision tracking using `update_auto()`
2. **Target Invalid:** Falls back to scanning pattern using `update_scan()`  
3. **Distance Filtering:** Only moves servos if target distance exceeds minimum threshold (parameter: `DISTANCE_MIN`)

#### Configuration Parameters
- `YAW_TRIM`: Yaw offset adjustment in degrees
- `PITCH_TRIM`: Pitch offset adjustment in degrees  
- `DISTANCE_MIN`: Minimum target distance for servo movement
- `AUTO_OPTS`: Auto mode option flags (bit 0: enable scanning when no target)

### ModeGuided - External Guidance Control

Accepts attitude commands from external controllers via MAVLink or other communication interfaces.

```cpp
class ModeGuided : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::GUIDED; }
    const char* name() const override { return "Guided"; }
    bool requires_armed_servos() const override { return true; }
    void update() override;
    
    void set_angle(const Quaternion &target_att, bool use_yaw_rate, float yaw_rate_rads);

private:
    Quaternion _target_att;      // Target attitude quaternion
    bool _use_yaw_rate;          // Use yaw rate instead of absolute angle
    float _yaw_rate_rads;        // Target yaw rate in radians/second
};
```

#### Public Interface Methods

##### `set_angle()` - Set Target Attitude
**Signature:** `void set_angle(const Quaternion &target_att, bool use_yaw_rate, float yaw_rate_rads)`

Sets the target attitude for the tracker to achieve.

**Parameters:**
- `target_att`: Target attitude as quaternion (roll, pitch, yaw)
- `use_yaw_rate`: If true, use yaw rate control instead of position control
- `yaw_rate_rads`: Target yaw rate in radians per second (used when `use_yaw_rate` is true)

**Usage Example:**
```cpp
// Set target attitude: 10° pitch, 45° yaw  
Quaternion target;
target.from_euler(0, radians(10), radians(45));
guided_mode.set_angle(target, false, 0);

// Set yaw rate: 0.5 rad/s rotation
guided_mode.set_angle(target, true, 0.5f);
```

#### Operation Characteristics
- **Control Authority:** Full 3-axis attitude control (roll, pitch, yaw)
- **Command Source:** External controllers via MAVLink or API calls
- **Response Time:** Immediate response to new attitude commands
- **Debug Output:** Periodic debug messages showing target angles

### ModeManual - Direct Pilot Control

Provides direct manual control of tracker servos via RC transmitter inputs.

```cpp
class ModeManual : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::MANUAL; }
    const char* name() const override { return "Manual"; }
    bool requires_armed_servos() const override { return true; }
    void update() override;
};
```

#### Operation Characteristics
- **Control Method:** Direct RC input passthrough to servo outputs
- **Input Channels:** CH_YAW and CH_PITCH RC channels
- **Processing:** Raw PWM values from RC receiver mapped directly to servo outputs
- **Safety:** PWM values constrained to safe servo operating ranges

#### Control Mapping
- **Yaw Control:** RC Channel → `SRV_Channel::k_tracker_yaw`
- **Pitch Control:** RC Channel → `SRV_Channel::k_tracker_pitch`

**⚠️ Safety Warning:** Manual mode bypasses all software limiting and safety checks. Ensure RC transmitter is properly calibrated and failsafe configured.

### ModeScan - Automated Scanning Pattern

Executes automated scanning patterns when no target is available or when explicitly commanded.

```cpp
class ModeScan : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::SCAN; }
    const char* name() const override { return "Scan"; }
    bool requires_armed_servos() const override { return true; }
    void update() override;
};
```

#### Scanning Behavior
- **Pattern Type:** Bidirectional sweep in both pitch and yaw axes
- **Speed Control:** Configurable scan speeds for each axis
- **Limits:** Respects configured pitch and yaw range limits
- **Manual Override:** Allows manual control override during scanning

#### Configuration Parameters
- `SCAN_SPEED_YAW`: Yaw axis scanning speed (degrees/second)
- `SCAN_SPEED_PITCH`: Pitch axis scanning speed (degrees/second)
- `YAW_RANGE`: Maximum yaw movement range (degrees)
- `PITCH_MIN/PITCH_MAX`: Pitch movement limits (degrees)

#### Scanning Algorithm
1. **Yaw Sweep:** Oscillates between 0° and 360° at configured speed
2. **Pitch Sweep:** Oscillates between pitch_min and pitch_max limits  
3. **Direction Reversal:** Automatically reverses direction at limits
4. **Manual Override:** Stops automated movement when manual input detected

### ModeServoTest - Individual Servo Testing

Enables direct PWM control of individual servos for testing and calibration purposes.

```cpp
class ModeServoTest : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::SERVOTEST; }
    const char* name() const override { return "ServoTest"; }
    bool requires_armed_servos() const override { return true; }
    void update() override {};
    
    bool set_servo(uint8_t servo_num, uint16_t pwm);
};
```

#### Public Interface Methods

##### `set_servo()` - Direct Servo Control
**Signature:** `bool set_servo(uint8_t servo_num, uint16_t pwm)`

Directly sets PWM output value for specified servo channel.

**Parameters:**
- `servo_num`: Servo number (1=yaw, 2=pitch)  
- `pwm`: PWM value in microseconds (typically 1000-2000)

**Returns:**
- `true`: Servo command executed successfully
- `false`: Invalid servo number specified

**Usage Example:**
```cpp
// Test yaw servo at center position (1500μs)
bool success = servotest_mode.set_servo(1, 1500);

// Test pitch servo at maximum position (2000μs)  
success = servotest_mode.set_servo(2, 2000);
```

**⚠️ Safety Warning:** Direct PWM control bypasses all safety limits. Use with extreme caution and ensure values are within safe servo operating ranges (typically 1000-2000μs).

### ModeStop - Stationary Mode

Maintains tracker in stationary position with no servo movement.

```cpp
class ModeStop : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::STOP; }
    const char* name() const override { return "Stop"; }
    bool requires_armed_servos() const override { return false; }
    void update() override {};
};
```

#### Characteristics
- **Movement:** No servo movement commanded
- **Safety:** Does not require armed servos
- **Use Cases:** Emergency stop, maintenance mode, power saving

### ModeInitialising - System Startup Mode

Special mode used during tracker initialization and startup sequence.

```cpp
class ModeInitialising : public Mode {
public:
    Mode::Number number() const override { return Mode::Number::INITIALISING; }
    const char* name() const override { return "Initialising"; }
    bool requires_armed_servos() const override { return false; }
    void update() override {};
};
```

#### Characteristics  
- **Purpose:** System startup and initialization
- **Duration:** Temporary mode during boot sequence
- **Servo Requirements:** Does not require armed servos
- **Transition:** Automatically transitions to default operational mode

## Protected Utility Methods

The Mode base class provides several protected utility methods used by concrete mode implementations for coordinate conversion and tracking calculations.

### `update_auto()` - Automatic Tracking Implementation

**Signature:** `void update_auto(void)`

Core automatic tracking implementation that calculates servo positions based on target bearing and pitch.

#### Algorithm Flow
1. **Target Calculation:** Computes target yaw and pitch with trim adjustments
2. **Direction Logic:** Determines optimal rotation direction using `get_ef_yaw_direction()`
3. **Error Calculation:** Calculates tracking errors via `calc_angle_error()`
4. **Coordinate Conversion:** Converts earth-frame to body-frame coordinates
5. **Distance Filtering:** Only moves servos if target exceeds minimum distance threshold

**⚠️ Performance Note:** This method contains intensive trigonometric calculations and should be called at controlled intervals.

### `update_scan()` - Scanning Pattern Implementation

**Signature:** `void update_scan(void)`

Implements the scanning pattern logic for automated area coverage when no target is available.

#### Scanning Logic
```mermaid
graph TD
    A[Start Scan] --> B{Manual Control Active?}
    B -->|Yes| C[Skip Automated Movement]
    B -->|No| D[Calculate Scan Delta]
    D --> E[Update Yaw Position]
    E --> F{Hit Yaw Limit?}
    F -->|Yes| G[Reverse Yaw Direction]
    F -->|No| H[Update Pitch Position]
    G --> H
    H --> I{Hit Pitch Limit?}
    I -->|Yes| J[Reverse Pitch Direction]
    I -->|No| K[Constrain to Limits]
    J --> K
    K --> L[Call update_auto]
    C --> L
    L --> M[End Scan Cycle]
```

#### Configuration Integration
- Respects `SCAN_SPEED_YAW` and `SCAN_SPEED_PITCH` parameters
- Honors `PITCH_MIN`, `PITCH_MAX`, and `YAW_RANGE` limits
- Supports manual override via `nav_status.manual_control_*` flags

### `calc_angle_error()` - Tracking Error Calculation

**Signature:** `void calc_angle_error(float pitch, float yaw, bool direction_reversed)`

Calculates the angular errors between current tracker position and target position for servo control.

**Parameters:**
- `pitch`: Target pitch angle in centidegrees
- `yaw`: Target yaw angle in centidegrees  
- `direction_reversed`: Use reverse rotation direction if true

#### Error Calculation Process
1. **Pitch Error:** `target_pitch - current_pitch` (positive = target above current)
2. **Yaw Error:** `target_yaw - current_yaw` (positive = target right of current)
3. **Direction Logic:** Handles 360° wrap-around and reverse direction scenarios
4. **Coordinate Conversion:** Transforms earth-frame errors to body-frame for servo control
5. **PID Integration:** Updates PID controllers with target and actual values for logging

**Mathematical Foundation:**
- Earth-frame angles: Fixed reference frame (North/East/Down)
- Body-frame angles: Tracker-relative frame accounting for roll orientation
- Error signs: Positive errors indicate required positive servo movement

### `convert_ef_to_bf()` - Earth Frame to Body Frame Conversion

**Signature:** `void convert_ef_to_bf(float pitch, float yaw, float& bf_pitch, float& bf_yaw)`

Converts earth-frame angles to body-frame angles accounting for tracker roll orientation.

**Parameters:**
- `pitch`: Earth-frame pitch angle (input)
- `yaw`: Earth-frame yaw angle (input)
- `bf_pitch`: Body-frame pitch angle (output reference)
- `bf_yaw`: Body-frame yaw angle (output reference)

#### Transformation Mathematics
```
bf_pitch = cos(roll) * ef_pitch + sin(roll) * cos(pitch) * ef_yaw  
bf_yaw = -sin(roll) * ef_pitch + cos(pitch) * cos(roll) * ef_yaw
```

**Usage:** Required for servo control calculations when tracker platform has roll orientation.

### `convert_bf_to_ef()` - Body Frame to Earth Frame Conversion

**Signature:** `bool convert_bf_to_ef(float pitch, float yaw, float& ef_pitch, float& ef_yaw)`

Converts body-frame angles to earth-frame angles, inverse of the above transformation.

**Parameters:**
- `pitch`: Body-frame pitch angle (input)
- `yaw`: Body-frame yaw angle (input)
- `ef_pitch`: Earth-frame pitch angle (output reference)
- `ef_yaw`: Earth-frame yaw angle (output reference)

**Returns:**
- `true`: Conversion successful
- `false`: Conversion failed (divide by zero condition)

#### Mathematical Safety
The conversion checks for `cos(pitch) ≈ 0` to avoid division by zero errors when tracker is at ±90° pitch.

**⚠️ Numerical Warning:** Returns false when tracker pitch approaches ±90° to prevent mathematical instability.

### `get_ef_yaw_direction()` - Optimal Rotation Direction

**Signature:** `bool get_ef_yaw_direction()`

Determines the optimal rotation direction to reach target considering tracker mechanical limits.

**Returns:**
- `true`: Use reverse direction (longer path)
- `false`: Use normal direction (shorter path)

#### Direction Selection Logic
1. **Calculate Limits:** Determines earth-frame angle limits from body-frame servo constraints
2. **Path Comparison:** Compares clockwise vs counter-clockwise path lengths
3. **Limit Avoidance:** Chooses path that avoids hitting mechanical limits
4. **Optimization:** Selects path requiring minimum rotation when both are valid

This advanced algorithm prevents the tracker from hitting mechanical stops when tracking targets across the 0°/360° boundary.

## Mode State Machine

The tracker mode system implements a state machine that manages transitions between different operational modes based on system conditions and user commands.

```mermaid
stateDiagram-v2
    [*] --> INITIALISING : System Boot
    
    INITIALISING --> STOP : Initialization Complete
    INITIALISING --> MANUAL : RC Override
    
    STOP --> MANUAL : Manual Mode Selected
    STOP --> AUTO : Auto Mode Selected
    STOP --> SCAN : Scan Mode Selected
    STOP --> GUIDED : Guided Mode Selected
    STOP --> SERVOTEST : ServoTest Mode Selected
    
    MANUAL --> STOP : Stop Command
    MANUAL --> AUTO : Auto Mode Selected
    MANUAL --> SCAN : Scan Mode Selected
    MANUAL --> GUIDED : Guided Mode Selected
    MANUAL --> SERVOTEST : ServoTest Mode Selected
    
    AUTO --> STOP : Stop Command
    AUTO --> MANUAL : Manual Override
    AUTO --> GUIDED : Guided Command
    AUTO --> SCAN : No Target Available
    
    SCAN --> STOP : Stop Command  
    SCAN --> MANUAL : Manual Override
    SCAN --> AUTO : Target Acquired
    SCAN --> GUIDED : Guided Command
    
    GUIDED --> STOP : Stop Command
    GUIDED --> MANUAL : Manual Override
    GUIDED --> AUTO : Auto Mode Selected
    
    SERVOTEST --> STOP : Stop Command
    SERVOTEST --> MANUAL : Manual Override
    SERVOTEST --> AUTO : Auto Mode Selected
    
    note right of AUTO
        Automatically switches to
        SCAN when no valid target
        is available
    end note
    
    note right of INITIALISING
        Temporary state during
        system startup only
    end note
```

### Mode Transition Rules

#### Servo Arming Requirements
Modes requiring armed servos cannot be entered unless servo arming conditions are met:

| Mode | Arming Required | Entry Condition |
|------|----------------|-----------------|
| MANUAL | ✓ | Servo safety switch armed |
| AUTO | ✓ | Servo safety switch armed |
| GUIDED | ✓ | Servo safety switch armed |
| SCAN | ✓ | Servo safety switch armed |
| SERVOTEST | ✓ | Servo safety switch armed |
| STOP | ✗ | No arming required |
| INITIALISING | ✗ | System boot only |

#### Failsafe Transitions
The mode system implements automatic failsafe transitions under certain error conditions:

- **RC Signal Loss:** AUTO/GUIDED/SCAN modes continue operation, MANUAL switches to STOP
- **Target Loss:** AUTO mode automatically switches to SCAN mode (if enabled by AUTO_OPTS)
- **Servo Disarm:** All armed modes transition to STOP mode for safety

## Usage Examples

### Basic Mode Operation

```cpp
// Initialize mode instances
ModeAuto auto_mode;
ModeManual manual_mode;
ModeScan scan_mode;

// Check mode requirements
if (auto_mode.requires_armed_servos() && !servos_armed) {
    // Cannot enter auto mode without armed servos
    current_mode = &stop_mode;
} else {
    current_mode = &auto_mode;
}

// Execute mode control loop
current_mode->update();  // Called at 50Hz
```

### Guided Mode Target Setting

```cpp
// Set tracker to point at specific earth-frame coordinates
ModeGuided guided_mode;

// Target: 15° pitch up, 90° yaw (East)
Quaternion target_attitude;
target_attitude.from_euler(0, radians(15), radians(90));

// Command tracker to new position
guided_mode.set_angle(target_attitude, false, 0);

// Switch to guided mode
current_mode = &guided_mode;
```

### Servo Testing Sequence

```cpp
// Test servo range and center positions
ModeServoTest servo_test;

// Test yaw servo full range
servo_test.set_servo(1, 1000);  // Minimum position
delay(1000);
servo_test.set_servo(1, 1500);  // Center position  
delay(1000);
servo_test.set_servo(1, 2000);  // Maximum position

// Test pitch servo center position
servo_test.set_servo(2, 1500);
```

### Scanning Configuration

```cpp
// Configure scanning parameters before entering scan mode
g.scan_speed_yaw = 10.0f;      // 10 degrees/second yaw speed
g.scan_speed_pitch = 5.0f;     // 5 degrees/second pitch speed
g.pitch_min = -30.0f;          // -30° minimum pitch
g.pitch_max = 90.0f;           // +90° maximum pitch
g.yaw_range = 360.0f;          // Full 360° yaw range

// Enter scan mode
ModeScan scan_mode;
current_mode = &scan_mode;
```

## Safety Considerations

### Servo Arming Requirements
**⚠️ Critical Safety Warning:** Most operational modes require armed servos. Ensure proper arming sequence:

1. **Safety Switch:** Physical servo safety switch must be enabled
2. **Parameter Validation:** Verify all servo limit parameters are properly configured
3. **Range Testing:** Test servo range limits in SERVOTEST mode before operational use
4. **Failsafe Configuration:** Configure appropriate failsafe actions for communication loss

### Mechanical Limit Protection
The mode system includes several layers of mechanical limit protection:

- **Parameter Limits:** `PITCH_MIN`, `PITCH_MAX`, `YAW_RANGE` constrain movement
- **Software Limits:** PWM output values constrained to safe ranges
- **Direction Optimization:** `get_ef_yaw_direction()` prevents hitting stops
- **Emergency Stop:** STOP mode immediately ceases all movement

### Operational Warnings

**Manual Mode:** Direct RC control bypasses software safety limits
**ServoTest Mode:** Direct PWM control can damage servos if misconfigured  
**Guided Mode:** External commands can override safety logic
**Auto Mode:** Requires valid target data to prevent erratic behavior

### Recommended Safety Practices

1. **Initial Setup:** Always start with STOP mode and verify all parameters
2. **Range Testing:** Use SERVOTEST mode to verify mechanical limits
3. **Gradual Testing:** Test each mode individually before integrated operation
4. **Monitoring:** Monitor servo current draw and temperature during operation
5. **Emergency Stop:** Always have immediate access to STOP mode activation

## Integration Points

### Tracker Class Integration
The mode system integrates with the main Tracker class through several key interfaces:

- **NavStatus Structure:** Provides target position and tracking state data
- **Parameter System:** Accesses configuration parameters via `tracker.g`
- **Servo Control:** Controls servo outputs via `update_*_servo()` methods
- **AHRS Integration:** Uses attitude reference system for coordinate conversions

### MAVLink Protocol Integration
Modes support external control via MAVLink protocol:

- **Mode Changes:** `MAV_CMD_DO_SET_MODE` commands
- **Guided Commands:** `SET_ATTITUDE_TARGET` messages for guided mode
- **Parameter Updates:** Real-time parameter modification
- **Status Reporting:** Current mode reported in heartbeat messages

### Ground Control Station Integration
All modes provide full GCS integration:

- **Mode Selection:** Dropdown mode selection in mission planning software
- **Real-time Monitoring:** Live attitude and target position display
- **Parameter Tuning:** Runtime adjustment of scan speeds and limits
- **Status Indicators:** Visual mode status and servo arming indicators

This comprehensive mode system provides flexible and safe antenna tracking capabilities suitable for diverse operational requirements while maintaining strict safety standards and real-time performance.