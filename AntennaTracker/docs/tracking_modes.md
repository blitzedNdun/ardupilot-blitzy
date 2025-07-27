# AntennaTracker Tracking Modes

## Overview

The AntennaTracker autopilot system provides a comprehensive set of tracking modes designed for precise antenna pointing and target tracking applications. These modes enable the system to track moving vehicles, perform systematic scanning operations, and provide manual control for antenna positioning.

The tracking modes are implemented through a polymorphic class hierarchy with a base `Mode` class and specialized implementations for each tracking behavior. All modes operate at 50Hz update frequency to ensure precise servo control and responsive tracking performance.

### Key Features

- **Real-time Target Tracking**: Automatic tracking of MAVLink-enabled vehicles with position prediction
- **Intelligent Scanning**: Configurable oscillation patterns for target acquisition
- **Manual Control**: Direct RC input pass-through for manual antenna positioning
- **Servo Testing**: Ground control station-controlled servo positioning for calibration
- **Guided Operation**: External command-based precise pointing control
- **Safety Integration**: Comprehensive failsafe and servo protection mechanisms

## Mode Architecture

### Base Mode Class

The `Mode` base class (Source: `AntennaTracker/mode.h:6-41`) provides the fundamental interface and shared functionality for all tracking modes:

```cpp
class Mode {
public:
    enum class Number {
        MANUAL=0,
        STOP=1,
        SCAN=2,
        SERVOTEST=3,
        GUIDED=4,
        AUTO=10,
        INITIALISING=16
    };
    
    virtual Mode::Number number() const = 0;
    virtual const char* name() const = 0;
    virtual bool requires_armed_servos() const = 0;
    virtual void update() = 0;
};
```

### Shared Core Functions

The base class provides essential coordinate transformation and control algorithms used across multiple modes:

#### Earth Frame to Body Frame Conversion
**Function**: `convert_ef_to_bf()` (Source: `AntennaTracker/mode.cpp:104-110`)
- Transforms earth-frame pitch/yaw angles to body-frame coordinates
- Accounts for tracker roll angle using AHRS attitude data
- Essential for proper servo control regardless of tracker orientation

#### Body Frame to Earth Frame Conversion  
**Function**: `convert_bf_to_ef()` (Source: `AntennaTracker/mode.cpp:112-123`)
- Inverse transformation from body-frame to earth-frame coordinates
- Includes singularity protection for gimbal lock conditions
- Used for servo limit calculations and constraint checking

#### Angle Error Calculation
**Function**: `calc_angle_error()` (Source: `AntennaTracker/mode.cpp:66-102`)
- Computes pointing error between current and target positions
- Handles angle wrapping and direction optimization
- Updates PID controllers with current tracking performance data

## Tracking Mode State Machine

The AntennaTracker implements a comprehensive state machine managing transitions between tracking modes based on operational requirements and system conditions.

```mermaid
stateDiagram-v2
    [*] --> INITIALISING: System Startup
    
    INITIALISING --> STOP: Initialization Complete
    INITIALISING --> MANUAL: RC Override
    
    STOP --> MANUAL: RC Input Detected
    STOP --> AUTO: Vehicle Link Established
    STOP --> SCAN: Scan Mode Selected
    STOP --> GUIDED: External Command
    STOP --> SERVOTEST: Test Mode Request
    
    MANUAL --> STOP: RC Signal Lost
    MANUAL --> AUTO: Mode Switch
    MANUAL --> SCAN: Mode Switch
    MANUAL --> GUIDED: Mode Switch
    
    AUTO --> SCAN: Vehicle Link Lost + Auto Scan Enabled
    AUTO --> STOP: Vehicle Link Lost + Auto Scan Disabled
    AUTO --> MANUAL: RC Override
    AUTO --> GUIDED: External Command
    
    SCAN --> AUTO: Vehicle Link Restored
    SCAN --> MANUAL: RC Override
    SCAN --> STOP: Mode Switch
    SCAN --> GUIDED: External Command
    
    GUIDED --> AUTO: Mode Switch
    GUIDED --> MANUAL: RC Override
    GUIDED --> STOP: Mode Switch
    GUIDED --> SCAN: Mode Switch
    
    SERVOTEST --> STOP: Test Complete
    SERVOTEST --> MANUAL: RC Override
    
    note right of AUTO
        Primary tracking mode
        for vehicle following
    end note
    
    note right of SCAN
        Search pattern for
        target acquisition
    end note
```

## Individual Mode Documentation

### MANUAL Mode (Mode 0)

**Purpose**: Direct manual control of antenna servos through RC transmitter input.

**Implementation**: `ModeManual` class (Source: `AntennaTracker/mode_manual.cpp:11-19`)

#### Operational Behavior

MANUAL mode provides direct pass-through of RC transmitter signals to the yaw and pitch servos, enabling immediate manual control of antenna positioning. The mode bypasses all automatic tracking algorithms and coordinate transformations.

**Control Flow**:
1. Read RC channel inputs for yaw (CH_YAW) and pitch (CH_PITCH)
2. Apply input directly to servo outputs without processing
3. Constrain servo outputs within configured PWM limits
4. Update servo positions at 50Hz rate

#### Key Features

- **Zero Latency**: Direct RC input to servo output with minimal processing delay
- **Full Manual Authority**: Complete operator control over antenna positioning
- **Safety Constraints**: Servo output limiting prevents mechanical damage
- **Override Capability**: Can be activated from any other mode via RC input

#### Configuration Parameters

| Parameter | Description | Default Range |
|-----------|-------------|---------------|
| `RC_YAW_*` | Yaw channel configuration | 1000-2000 µs |
| `RC_PITCH_*` | Pitch channel configuration | 1000-2000 µs |
| `SERVO_YAW_*` | Yaw servo output limits | 1000-2000 µs |
| `SERVO_PITCH_*` | Pitch servo output limits | 1000-2000 µs |

#### Usage Example

```
# Configure for manual antenna positioning
FLTMODE1 = 0    # Set mode 1 to MANUAL
RC1_FUNCTION = 6    # Yaw control on channel 1
RC2_FUNCTION = 7    # Pitch control on channel 2
```

### STOP Mode (Mode 1)

**Purpose**: Passive mode that halts all servo movement and maintains current position.

**Implementation**: `ModeStop` class (Source: `AntennaTracker/mode.h:104-110`)

#### Operational Behavior

STOP mode immediately ceases all servo movement and maintains the current antenna position. This mode serves as a safe state for system initialization, emergency stops, and maintenance operations.

**Key Characteristics**:
- **No Servo Movement**: All tracking and movement algorithms disabled
- **Position Hold**: Maintains last known servo positions
- **Low Power State**: Minimal computational overhead
- **Safe Mode**: Does not require armed servos for operation

#### Entry Conditions

- System initialization default state
- Manual mode selection via ground control station
- Automatic activation when vehicle link is lost (if auto-scan disabled)
- Emergency stop command execution

#### Safety Features

- **Immediate Stop**: Instantaneous cessation of all servo movement
- **Power Conservation**: Minimal system resource utilization
- **Maintenance Safe**: Allows safe mechanical inspection and adjustment
- **Default Fallback**: Safe state for undefined conditions

### SCAN Mode (Mode 2)

**Purpose**: Systematic oscillating search pattern for target acquisition and area surveillance.

**Implementation**: `ModeScan` class utilizing shared `update_scan()` function (Source: `AntennaTracker/mode.cpp:29-64`)

#### Scanning Algorithm

The SCAN mode implements a sophisticated oscillating search pattern with independent yaw and pitch movement control:

**Yaw Scanning Pattern**:
```cpp
float yaw_delta = g.scan_speed_yaw * 0.02f;
nav_status.bearing += yaw_delta * (nav_status.scan_reverse_yaw?-1:1);
```

**Pitch Scanning Pattern**:
```cpp
const float pitch_delta = g.scan_speed_pitch * 0.02f;
if (nav_status.scan_reverse_pitch) {
    nav_status.pitch -= pitch_delta;
} else {
    nav_status.pitch += pitch_delta;
}
```

#### Operational Behavior

1. **Yaw Oscillation**: Sweeps horizontally between 0° and 360° at configurable speed
2. **Pitch Oscillation**: Sweeps vertically between `PITCH_MIN` and `PITCH_MAX` limits
3. **Direction Reversal**: Automatically reverses direction at movement limits
4. **Manual Override**: Allows RC input to override scan movement on either axis
5. **Position Output**: Uses standard `update_auto()` servo control for smooth movement

#### Configuration Parameters

| Parameter | Description | Units | Typical Range |
|-----------|-------------|-------|---------------|
| `SCAN_SPEED_YAW` | Yaw scan rate | degrees/second | 10-90 |
| `SCAN_SPEED_PITCH` | Pitch scan rate | degrees/second | 5-45 |
| `PITCH_MIN` | Minimum pitch angle | degrees | -90 to 0 |
| `PITCH_MAX` | Maximum pitch angle | degrees | 0 to 90 |

#### Scan Pattern Visualization

```mermaid
graph TB
    subgraph "Scanning Pattern Flow"
        A[Start Scan] --> B{Check Manual Override}
        B -->|No Override| C[Update Yaw Position]
        B -->|Override Active| H[Use RC Input]
        
        C --> D{At Yaw Limit?}
        D -->|Yes| E[Reverse Yaw Direction]
        D -->|No| F[Continue Yaw Movement]
        
        E --> F
        F --> G[Update Pitch Position]
        
        G --> I{At Pitch Limit?}
        I -->|Yes| J[Reverse Pitch Direction] 
        I -->|No| K[Continue Pitch Movement]
        
        J --> K
        K --> L[Calculate Servo Outputs]
        H --> L
        
        L --> M[Update Servos]
        M --> N[Wait 20ms]
        N --> B
    end
```

#### Usage Scenarios

- **Target Acquisition**: Systematic search for lost vehicle targets
- **Area Surveillance**: Continuous monitoring of designated zones
- **Range Testing**: Automated antenna movement for communication range validation
- **Demonstration Mode**: Visual demonstration of tracker capabilities

### SERVOTEST Mode (Mode 3)

**Purpose**: Ground control station-controlled servo positioning for calibration and testing.

**Implementation**: `ModeServoTest` class (Source: `AntennaTracker/mode_servotest.cpp:11-38`)

#### Operational Behavior

SERVOTEST mode provides precise servo control through MAVLink commands from ground control stations, enabling accurate calibration and mechanical testing of antenna positioning systems.

**Control Interface**:
```cpp
bool set_servo(uint8_t servo_num, uint16_t pwm) {
    // servo_num: 1 for yaw, 2 for pitch
    // pwm: Direct PWM value (1000-2000 microseconds)
}
```

#### Key Features

- **Direct PWM Control**: Bypasses all control algorithms for raw servo positioning
- **Individual Servo Access**: Independent control of yaw and pitch servos
- **Ground Station Interface**: MAVLink command integration for remote testing
- **Immediate Response**: Real-time servo positioning without filtering or ramping
- **Safety Constraints**: PWM output limiting prevents servo damage

#### Testing Procedures

1. **Mechanical Range Verification**:
   - Command full range motion on each axis
   - Verify mechanical stops and limits
   - Check for binding or interference

2. **Servo Calibration**:
   - Determine actual servo travel limits
   - Calibrate servo midpoints and endpoints
   - Validate PWM-to-angle relationships

3. **Performance Testing**:
   - Measure servo response times
   - Verify position accuracy and repeatability
   - Test servo holding torque and stability

#### Safety Considerations

- **Manual Supervision**: Requires operator oversight during testing
- **Mechanical Protection**: Respects configured servo limit parameters
- **Emergency Stop**: Manual mode can immediately override test commands
- **Controlled Environment**: Recommended for ground testing only

### GUIDED Mode (Mode 4)

**Purpose**: External command-based precise pointing control for integration with autonomous systems.

**Implementation**: `ModeGuided` class (Source: `AntennaTracker/mode_guided.cpp:6-22`)

#### Operational Behavior

GUIDED mode accepts external attitude commands through MAVLink messages, enabling precise antenna pointing control from companion computers, ground control stations, or autonomous navigation systems.

**Command Interface**:
```cpp
void set_angle(const Quaternion &target_att, bool use_yaw_rate, float yaw_rate_rads);
```

**Control Algorithm** (Source: `AntennaTracker/mode_guided.cpp:10-21`):
1. Convert quaternion target attitude to Euler angles
2. Calculate angle errors using `calc_angle_error()`
3. Transform earth frame targets to body frame coordinates
4. Update servo positions with precise positioning control

#### Integration Features

- **Quaternion Interface**: Accepts attitude commands as quaternions for precision
- **Rate Control Option**: Supports yaw rate commands for smooth tracking
- **External System Integration**: Designed for companion computer control
- **Debug Telemetry**: Provides target angle feedback for system verification

#### Command Processing Flow

```mermaid
sequenceDiagram
    participant EXT as External Controller
    participant GCS as Ground Control
    participant GM as Guided Mode
    participant SERVO as Servo Control
    
    EXT->>GCS: MAVLink Attitude Command
    GCS->>GM: set_angle(quaternion, use_rate, rate)
    GM->>GM: Convert quaternion to Euler
    GM->>GM: Calculate angle errors
    GM->>GM: Transform EF to BF coordinates
    GM->>SERVO: Update servo positions
    SERVO->>SERVO: Apply servo outputs
    GM->>GCS: Debug telemetry (5s interval)
```

#### Use Cases

- **Precision Pointing**: High-accuracy antenna positioning for communication links
- **Automated Surveys**: Computer-controlled systematic pointing patterns
- **Research Applications**: Precise attitude control for scientific measurements
- **Integration Testing**: Verification of external control system interfaces

### AUTO Mode (Mode 10)

**Purpose**: Primary autonomous tracking mode for real-time vehicle following with intelligent fallback behavior.

**Implementation**: `ModeAuto` class (Source: `AntennaTracker/mode_auto.cpp:5-12`)

#### Operational Behavior

AUTO mode represents the primary operational mode of the AntennaTracker, providing intelligent vehicle tracking with automatic fallback to scanning when target tracking is unavailable.

**Decision Logic** (Source: `AntennaTracker/mode_auto.cpp:7-11`):
```cpp
if (tracker.vehicle.location_valid) {
    update_auto();  // Track valid vehicle target
} else if (tracker.target_set || (tracker.g.auto_opts.get() & (1 << 0)) != 0) {
    update_scan();  // Fall back to scanning pattern
}
```

#### Tracking Algorithm

The `update_auto()` function (Source: `AntennaTracker/mode.cpp:5-27`) implements sophisticated target tracking:

1. **Target Position Processing**:
   - Retrieves vehicle position from navigation status
   - Applies yaw and pitch trim corrections
   - Constrains pitch within mechanical limits

2. **Direction Optimization**:
   - Calculates optimal rotation direction using `get_ef_yaw_direction()`
   - Considers servo travel limits and mechanical constraints
   - Minimizes rotation distance for efficient tracking

3. **Distance-Based Control**:
   - Implements minimum tracking distance (`DISTANCE_MIN`)
   - Prevents servo movement for nearby targets (reduces jitter)
   - Maintains tracking accuracy for distant targets

4. **Coordinate Transformation**:
   - Converts earth frame targets to body frame commands
   - Accounts for tracker attitude and orientation
   - Provides accurate servo positioning regardless of tracker mounting

#### Intelligent Direction Selection

The `get_ef_yaw_direction()` function (Source: `AntennaTracker/mode.cpp:126-176`) implements advanced logic for determining optimal tracking direction:

```mermaid
flowchart TD
    A[Target Position Update] --> B[Calculate Direct Angle Error]
    B --> C[Calculate Alternative Direction Error]
    C --> D{Within Servo Limits?}
    
    D -->|Both Directions Valid| E[Choose Shortest Path]
    D -->|One Direction Blocked| F[Use Available Direction]
    D -->|Both Directions Limited| G[Choose Best Available]
    
    E --> H[Update Servo Positions]
    F --> H
    G --> H
    
    H --> I[Apply Distance Threshold]
    I --> J{Distance > MIN_DISTANCE?}
    J -->|Yes| K[Execute Servo Movement]
    J -->|No| L[Hold Current Position]
    
    K --> M[Monitor Tracking Performance]
    L --> M
    M --> A
```

#### Configuration Parameters

| Parameter | Description | Units | Typical Range |
|-----------|-------------|-------|---------------|
| `YAW_TRIM` | Yaw angle offset correction | degrees | -45 to 45 |
| `PITCH_TRIM` | Pitch angle offset correction | degrees | -45 to 45 |
| `DISTANCE_MIN` | Minimum tracking distance | meters | 1-100 |
| `AUTO_OPTIONS` | Auto mode behavior flags | bitmask | 0-255 |
| `YAW_RANGE` | Maximum yaw servo travel | degrees | 90-360 |

#### Fallback Behavior

When vehicle tracking becomes unavailable, AUTO mode intelligently switches to scanning behavior:

- **Immediate Fallback**: Seamless transition to scan pattern
- **Target Memory**: Maintains last known target position
- **Recovery Capability**: Automatically resumes tracking when target reappears
- **Configurable Options**: `AUTO_OPTIONS` parameter controls fallback behavior

### INITIALISING Mode (Mode 16)

**Purpose**: System startup state providing safe initialization and startup sequence management.

**Implementation**: `ModeInitialising` class (Source: `AntennaTracker/mode.h:70-76`)

#### Operational Behavior

INITIALISING mode serves as the default startup state, providing a safe operational environment during system boot and initialization procedures.

**Key Characteristics**:
- **Passive Operation**: No servo movement during initialization
- **System Safety**: Does not require armed servos for operation
- **Startup State**: Default mode immediately after system power-on
- **Automatic Transition**: Exits to appropriate operational mode after initialization

#### Initialization Sequence

1. **Hardware Initialization**: GPIO, PWM, and communication interface setup
2. **Parameter Loading**: Configuration parameter retrieval from storage
3. **Sensor Calibration**: IMU, compass, and position sensor initialization
4. **System Checks**: Hardware and software component validation
5. **Mode Transition**: Automatic switch to operational mode (typically STOP or AUTO)

#### Safety Features

- **Non-destructive**: No mechanical movement during vulnerable startup period  
- **Fail-safe Default**: Safe state if initialization encounters errors
- **Diagnostic Support**: Provides stable state for system health assessment
- **Recovery Support**: Allows restart and re-initialization without mechanical risk

## Mode Transition Logic

### Transition Triggers

The AntennaTracker system monitors multiple conditions to determine appropriate mode transitions:

#### RC Control Override
- **Priority**: Highest priority interrupt capability
- **Response Time**: Immediate (<20ms response time)
- **Available From**: All modes except SERVOTEST
- **Target Mode**: MANUAL (direct RC control)

#### Vehicle Link Status
- **Monitor Frequency**: Continuous MAVLink heartbeat monitoring
- **Timeout Threshold**: Configurable vehicle timeout (default 5 seconds)
- **Auto Response**: AUTO → SCAN (if auto-scan enabled) or AUTO → STOP

#### Ground Control Commands
- **Interface**: MAVLink mode change commands
- **Validation**: Mode compatibility and safety checks
- **Authority**: Ground control station or companion computer

#### System State Changes
- **Startup**: INITIALISING → STOP (automatic)
- **Error Conditions**: Any mode → STOP (safety fallback)
- **Servo Health**: Monitors servo functionality and responds to failures

### Transition Safety Checks

```mermaid
flowchart TD
    A[Mode Change Request] --> B{Current Mode Safe to Exit?}
    B -->|No| C[Reject Transition]
    B -->|Yes| D{Target Mode Available?}
    
    D -->|No| C
    D -->|Yes| E{Servo Requirements Met?}
    
    E -->|No| F{Mode Requires Armed Servos?}
    F -->|Yes| C
    F -->|No| G[Execute Transition]
    
    E -->|Yes| G
    
    G --> H[Update Mode State]
    H --> I[Initialize New Mode]
    I --> J[Log Mode Change]
    
    C --> K[Log Rejection Reason]
    K --> L[Maintain Current Mode]
```

## Parameter Integration

### Critical Parameters

The tracking modes system integrates with numerous configuration parameters that affect operational behavior:

#### Servo Configuration
- **YAW_MIN/YAW_MAX**: Yaw servo travel limits (degrees)
- **PITCH_MIN/PITCH_MAX**: Pitch servo travel limits (degrees)  
- **YAW_TRIM/PITCH_TRIM**: Servo trim adjustments (degrees)
- **YAW_RANGE**: Maximum yaw servo travel range (degrees)

#### Tracking Behavior
- **DISTANCE_MIN**: Minimum target distance for tracking activation (meters)
- **AUTO_OPTIONS**: Auto mode behavior configuration bitmask
- **SCAN_SPEED_YAW**: Yaw scanning speed (degrees/second)
- **SCAN_SPEED_PITCH**: Pitch scanning speed (degrees/second)

#### Safety Parameters
- **SERVO_RATE_YAW/SERVO_RATE_PITCH**: Maximum servo movement rates
- **AHRS_ORIENTATION**: Tracker mounting orientation
- **MAV_SYS_ID**: System ID for MAVLink communication

### Parameter Validation

All mode-related parameters undergo validation during initialization and runtime updates:

- **Range Checking**: Values constrained within safe operational limits
- **Consistency Validation**: Cross-parameter compatibility verification
- **Safety Margins**: Automatic application of safety margins for critical parameters
- **Dynamic Updates**: Support for real-time parameter modification via ground control

## Safety Requirements

### Servo Protection Systems

#### Mechanical Limits
- **Hard Stops**: Servo output limiting prevents mechanical damage
- **Travel Constraints**: Software limits enforce safe servo travel ranges
- **Rate Limiting**: Maximum servo movement rate protection
- **Position Validation**: Continuous servo position monitoring

#### Electrical Protection
- **Overcurrent Detection**: Servo current monitoring and protection
- **Voltage Monitoring**: Supply voltage validation and protection
- **Temperature Monitoring**: Thermal protection for servo systems
- **Power Management**: Controlled servo power sequencing

### System Safety Features

#### Failsafe Integration
- **RC Link Loss**: Automatic transition to safe mode
- **Power Loss**: Battery voltage monitoring with safe shutdown
- **Communication Loss**: Vehicle link timeout handling
- **Sensor Failure**: IMU and position sensor error handling

#### Emergency Procedures
- **Immediate Stop**: STOP mode activation for emergency conditions
- **Manual Override**: RC control override from any operational mode
- **Safe Positioning**: Automatic safe position seeking during failures
- **System Reset**: Controlled restart capability for error recovery

## Performance Characteristics

### Real-Time Performance

#### Update Rates
- **Mode Update Frequency**: 50Hz (20ms cycle time)
- **Servo Output Rate**: 50Hz synchronized with mode updates
- **MAVLink Processing**: Variable rate based on message priority
- **Parameter Updates**: Immediate application with validation

#### Response Times
- **Mode Transition**: <20ms for mode change execution
- **Target Response**: <40ms for new target position processing
- **Manual Override**: <20ms for RC input response
- **Emergency Stop**: <20ms for immediate stop activation

### Accuracy Specifications

#### Positioning Accuracy
- **Static Pointing**: ±0.1° accuracy in calm conditions
- **Dynamic Tracking**: ±0.5° accuracy for moving targets
- **Angular Resolution**: Limited by servo resolution (typically 0.1°)
- **Repeatability**: ±0.2° for repeated positioning commands

#### Environmental Performance
- **Temperature Range**: Operational across -20°C to +60°C
- **Wind Resistance**: Stable operation in winds up to configured limits
- **Vibration Tolerance**: Mechanical isolation requirements for optimal performance
- **Weather Protection**: IP rating requirements for outdoor deployment

## Usage Examples and Best Practices

### Basic Configuration

#### Initial Setup
1. **Hardware Configuration**:
   ```
   # Servo output assignments
   SERVO1_FUNCTION = 6    # Yaw servo
   SERVO2_FUNCTION = 7    # Pitch servo
   
   # Mechanical limits
   YAW_RANGE = 360        # Full rotation capability
   PITCH_MIN = -90        # Look down limit
   PITCH_MAX = 90         # Look up limit
   ```

2. **Mode Configuration**:
   ```
   # Flight mode assignments
   FLTMODE1 = 0          # MANUAL mode
   FLTMODE2 = 10         # AUTO mode  
   FLTMODE3 = 2          # SCAN mode
   
   # Auto mode options
   AUTO_OPTIONS = 1       # Enable scan fallback
   ```

#### Operational Procedures

1. **Startup Sequence**:
   - Power on tracker system
   - Wait for INITIALISING mode completion
   - Verify servo operation in MANUAL mode
   - Switch to AUTO mode for tracking operations

2. **Target Acquisition**:
   - Establish MAVLink connection with target vehicle
   - Verify vehicle position data reception
   - AUTO mode will automatically begin tracking
   - Use SCAN mode if target location unknown

3. **Manual Intervention**:
   - RC transmitter provides immediate manual override
   - MANUAL mode enables direct antenna control
   - STOP mode provides safe stationary position

### Advanced Configuration

#### Precision Tracking Setup
```
# High-precision tracking configuration
DISTANCE_MIN = 10      # Minimum tracking distance
YAW_TRIM = 0.5        # Fine yaw adjustment
PITCH_TRIM = -1.2     # Compensate for mounting angle

# Smooth scanning parameters
SCAN_SPEED_YAW = 30   # Moderate yaw scan rate
SCAN_SPEED_PITCH = 15 # Slow pitch scan rate
```

#### Multi-Vehicle Support
```
# Vehicle identification
MAV_SYS_ID = 2        # Unique system ID
SYSID_THISMAV = 2     # This tracker's system ID

# Communication setup
SERIAL1_PROTOCOL = 2   # MAVLink on primary telemetry
SERIAL1_BAUD = 57     # 57600 baud rate
```

### Troubleshooting Guide

#### Common Issues and Solutions

1. **Tracking Jitter**:
   - Increase `DISTANCE_MIN` parameter
   - Verify servo mechanical alignment
   - Check for electrical interference

2. **Limited Range Motion**:
   - Verify `YAW_RANGE` and `PITCH_MIN/MAX` settings
   - Check mechanical clearance and cable routing
   - Validate servo travel limits

3. **Vehicle Link Issues**:
   - Verify MAVLink system ID configuration
   - Check radio link quality and range
   - Confirm vehicle heartbeat message reception

4. **Mode Transition Problems**:
   - Verify servo arming requirements
   - Check RC channel configuration
   - Validate parameter consistency

This comprehensive documentation provides complete coverage of the AntennaTracker tracking modes system, enabling operators to effectively configure, operate, and maintain antenna tracking systems for diverse applications including communication links, surveillance operations, and automated monitoring systems.