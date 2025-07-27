# ArduPilot AntennaTracker Library

## Overview

The AntennaTracker library provides automated antenna pointing control for tracking moving vehicles in real-time, enabling high-gain directional antennas to maintain optimal orientation toward target aircraft, ground vehicles, or marine vessels. This system significantly improves radio link quality and communication range compared to stationary or omnidirectional antenna installations.

**Key Capabilities:**
- **Real-Time Vehicle Tracking**: Continuous servo-controlled pan/tilt adjustment following target vehicle movement
- **Multi-Mode Operation**: Seven distinct operational modes including manual control, autonomous tracking, and scanning patterns
- **Precision Positioning**: Closed-loop feedback system using onboard IMU and compass for accurate antenna alignment
- **Flexible Deployment**: Supports both stationary ground installations and mobile tracker mounting on pursuit vehicles
- **MAVLink Integration**: Seamless communication with ArduPilot vehicles and ground control stations

**Hardware Requirements:**
- Alt-Azimuth mounted antenna tracker with dual servo configuration
- Pan/Yaw servo: ±180° rotation capability
- Tilt/Pitch servo: -90° to +90° elevation range
- ArduPilot-compatible flight controller with IMU and compass
- MAVLink radio or serial communication link to target vehicle

**Performance Specifications:**
- Tracking update rate: 50Hz for smooth servo movement
- Position accuracy: Dependent on GPS precision and servo resolution
- Communication range: Extended by high-gain antenna directivity
- Operating modes: 7 specialized tracking and control modes

Source: `AntennaTracker/AntennaTracker.txt:1-48`

## Architecture

The AntennaTracker system implements a multi-layered architecture with the Tracker class serving as the central coordinator for sensor fusion, navigation calculations, servo control, and communication management.

```mermaid
classDiagram
    class Tracker {
        +Parameters g
        +Location current_loc
        +vehicle_state vehicle
        +nav_status NavStatus
        +Mode* mode
        +RC_Channels_Tracker rc_channels
        +SRV_Channels servo_channels
        +GCS_Tracker gcs
        +AP_BattMonitor battery
        +AP_Mission mission
        +update_tracking()
        +update_vehicle_pos_estimate()
        +update_bearing_and_distance()
        +set_mode(Mode& newmode)
        +arm_servos()
        +disarm_servos()
    }
    
    class Mode {
        <<abstract>>
        +Number mode_number
        +name() string
        +requires_armed_servos() bool
        +update()
        +enter()
        +exit()
    }
    
    class ModeAuto {
        +update()
        +requires_armed_servos() bool
    }
    
    class ModeManual {
        +update()
        +requires_armed_servos() bool
    }
    
    class ModeScan {
        +update()
        +requires_armed_servos() bool
    }
    
    class ModeGuided {
        +update()
        +requires_armed_servos() bool
    }
    
    class ModeStop {
        +update()
        +requires_armed_servos() bool
    }
    
    class ModeServoTest {
        +update()
        +requires_armed_servos() bool
    }
    
    class ModeInitialising {
        +update()
        +requires_armed_servos() bool
    }
    
    class Parameters {
        +AC_PID pidPitch2Srv
        +AC_PID pidYaw2Srv
        +AP_Float yaw_slew_time
        +AP_Float pitch_slew_time
        +AP_Int16 yaw_range
        +AP_Int16 pitch_min
        +AP_Int16 pitch_max
        +AP_Int16 distance_min
        +AP_Float startup_delay
        +AP_Int8 servo_pitch_type
        +AP_Int8 servo_yaw_type
    }
    
    class NavStatus {
        +float bearing
        +float distance
        +float pitch
        +float angle_error_pitch
        +float angle_error_yaw
        +float alt_difference_baro
        +float alt_difference_gps
        +bool manual_control_yaw
        +bool manual_control_pitch
        +bool need_altitude_calibration
    }

    Tracker --> Mode : uses
    Tracker --> Parameters : contains
    Tracker --> NavStatus : contains
    Mode <|-- ModeAuto
    Mode <|-- ModeManual
    Mode <|-- ModeScan
    Mode <|-- ModeGuided
    Mode <|-- ModeStop
    Mode <|-- ModeServoTest
    Mode <|-- ModeInitialising
    Tracker --> AP_Vehicle : inherits
```

### Component Interaction Flow

```mermaid
flowchart TD
    A[MAVLink Vehicle Position] --> B[tracking_update_position]
    B --> C[Update Vehicle State]
    C --> D[update_vehicle_pos_estimate]
    D --> E[update_bearing_and_distance]
    E --> F[Calculate Nav Status]
    F --> G[Mode-Specific Update]
    G --> H[Servo Control Calculations]
    H --> I[PID Control Loops]
    I --> J[Servo Output Commands]
    J --> K[Physical Antenna Movement]
    
    L[RC Input] --> M[Manual Control Override]
    M --> G
    
    N[GPS/IMU Sensors] --> O[update_tracker_position]
    O --> E
    
    P[Barometer Data] --> Q[tracking_update_pressure]
    Q --> F
    
    style A fill:#e1f5fe
    style K fill:#c8e6c9
    style G fill:#fff3e0
```

Source: `AntennaTracker/Tracker.h:58-229`, `AntennaTracker/tracking.cpp:85-127`

## Key Components

### Tracker Class - Core System Controller

The Tracker class extends AP_Vehicle to provide specialized antenna tracking functionality with integrated sensor fusion, navigation computation, and servo control capabilities.

**Primary Responsibilities:**
- **Vehicle State Management**: Tracks target vehicle position, velocity, and altitude using MAVLink telemetry
- **Navigation Calculations**: Computes bearing, distance, and elevation angles to target vehicle
- **Servo Control**: Commands pan/tilt servos using PID feedback loops for precise antenna positioning
- **Mode Management**: Orchestrates transitions between seven operational modes with safety interlocks
- **Sensor Integration**: Fuses GPS, IMU, compass, and barometer data for accurate tracker positioning

**Key Methods:**
- `update_tracking()`: Main 50Hz control loop coordinating all tracking functions
- `update_vehicle_pos_estimate()`: Predicts vehicle position accounting for communication delays
- `update_bearing_and_distance()`: Calculates pointing angles based on relative geometry
- `set_mode()`: Handles mode transitions with appropriate safety checks and initialization

**Vehicle State Structure:**
```cpp
struct {
    bool location_valid;           // GPS position validity flag
    Location location;             // Target vehicle coordinates (lat/lon/alt)
    Location location_estimate;    // Position prediction with velocity compensation
    uint32_t last_update_us;       // Timestamp of most recent position update
    Vector3f vel;                  // Vehicle velocity vector (m/s)
    int32_t relative_alt;          // Relative altitude from vehicle barometer
} vehicle;
```

Source: `AntennaTracker/Tracker.h:108-117`, `AntennaTracker/tracking.cpp:7-26`

### Navigation Status System

The NavStatus structure maintains real-time tracking calculations and control state information essential for accurate antenna pointing and operational status monitoring.

**Navigation Parameters:**
- **bearing**: Magnetic bearing to target vehicle in centi-degrees
- **distance**: Horizontal distance to target vehicle in meters  
- **pitch**: Elevation angle to target (-90° to +90°, positive = above horizon)
- **angle_error_pitch/yaw**: PID control error values for servo feedback
- **alt_difference_baro/gps**: Altitude differential using barometric and GPS sources
- **manual_control flags**: Override status for pilot-controlled operation

**Altitude Source Selection:**
The system supports multiple altitude reference modes for enhanced accuracy:
- `ALT_SOURCE_GPS`: Uses GPS altitude differential between tracker and vehicle
- `ALT_SOURCE_GPS_VEH_ONLY`: Uses vehicle's relative altitude from takeoff point
- `ALT_SOURCE_BARO`: Uses barometric pressure differential for precision altitude tracking

Source: `AntennaTracker/Tracker.h:119-134`, `AntennaTracker/tracking.cpp:64-79`

### Mode System Architecture

The antenna tracker implements seven specialized operational modes, each optimized for specific tracking scenarios and operational requirements.

#### ModeAuto - Autonomous Vehicle Tracking
**Purpose**: Primary operational mode providing continuous automatic tracking of moving vehicles
**Behavior**: Uses real-time vehicle position data to calculate and maintain optimal antenna pointing
**Servo Control**: Full automated servo movement with PID feedback loops
**Requirements**: Valid vehicle position data and armed servo system

#### ModeManual - Direct RC Control  
**Purpose**: Pilot-controlled antenna positioning using RC transmitter inputs
**Behavior**: Direct mapping of RC stick inputs to servo positions with rate limiting
**Servo Control**: Manual override of automated tracking calculations
**Requirements**: Valid RC signal and configured control channels

#### ModeScan - Automated Target Search
**Purpose**: Systematic scanning pattern for target acquisition when vehicle position unknown
**Behavior**: Configurable scan patterns in both yaw and pitch axes with reversing limits
**Servo Control**: Programmed movement patterns with adjustable scan speeds
**Requirements**: Armed servos and configured scan parameters

#### ModeGuided - External Navigation Control
**Purpose**: Accept antenna pointing commands from external navigation systems
**Behavior**: Responds to MAVLink attitude commands from companion computers or GCS
**Servo Control**: Position commands processed through normal PID control loops
**Requirements**: MAVLink command interface and valid pointing targets

#### ModeStop - Emergency Stop Position
**Purpose**: Immediate cessation of antenna movement for safety or maintenance
**Behavior**: Holds current servo positions without further movement
**Servo Control**: Maintains last commanded positions with active holding
**Requirements**: Previously established servo positions

#### ModeServoTest - Individual Servo Testing
**Purpose**: Hardware validation and calibration of individual servo channels
**Behavior**: Allows independent testing of pan and tilt servo functionality
**Servo Control**: Direct servo position commands bypassing tracking calculations
**Requirements**: Disarmed system state for safety during testing

#### ModeInitialising - System Startup
**Purpose**: Initial system configuration and safety checks during power-on sequence
**Behavior**: Performs sensor initialization, parameter loading, and system validation
**Servo Control**: Servos remain disarmed until initialization complete
**Requirements**: Successful completion of all startup validation checks

Source: `AntennaTracker/mode.h:82-91`, `AntennaTracker/Tracker.h:98-106`

### PID Control System

The antenna tracker employs dual AC_PID controllers for precise servo positioning with configurable gain parameters optimized for different mechanical configurations.

**Pitch Control Loop (pidPitch2Srv):**
- **P Gain**: 0.2 - Proportional response to elevation error
- **I Gain**: 0.0 - Integral correction for steady-state error elimination
- **D Gain**: 0.05 - Derivative dampening to prevent oscillation
- **Filter**: 0.02 Hz low-pass filtering for noise reduction
- **Output Limits**: ±4000 servo units maximum command authority

**Yaw Control Loop (pidYaw2Srv):**
- **P Gain**: 0.2 - Proportional response to bearing error
- **I Gain**: 0.0 - Integral accumulation for tracking accuracy
- **D Gain**: 0.05 - Derivative control for smooth movement
- **Filter**: 0.02 Hz low-pass filtering for electrical noise immunity
- **Output Limits**: ±4000 servo units to prevent mechanical damage

**Control Loop Execution:**
The PID controllers execute within the main 50Hz tracking loop, providing:
- Continuous error calculation based on target vs actual antenna position
- Filtered servo output commands preventing mechanical stress
- Configurable slew rate limiting for smooth antenna movement
- Safety interlocks preventing operation when servos disarmed

Source: `AntennaTracker/Parameters.h:180-187`, `AntennaTracker/Tracker.h:81-85`

## Integration Guide

### Hardware Setup and Mechanical Installation

**Antenna Tracker Assembly Requirements:**
1. **Alt-Azimuth Mount Configuration**: Install antenna on dual-axis servo mount providing ±180° yaw rotation and -90° to +90° pitch elevation
2. **Flight Controller Mounting**: Mount ArduPilot flight controller rigidly on rotating antenna assembly, ensuring IMU moves with antenna
3. **Servo Selection**: Use servos with sufficient torque for antenna weight and wind loading (typically 20-40 kg-cm minimum)
4. **Power Supply**: Provide clean 5V power supply capable of driving servos without electrical noise affecting flight controller
5. **Communication Link**: Establish MAVLink radio or serial connection to target vehicle for position data reception

**Critical Mounting Considerations:**
- Flight controller must be mounted on moving antenna assembly for closed-loop feedback
- Compass calibration required in-situ with all metal components and electronics installed
- AHRS_ORIENTATION parameter must match physical mounting orientation
- Servo mechanical limits must align with configured software limits to prevent damage

Source: `AntennaTracker/AntennaTracker.txt:17-48`, `AntennaTracker/AntennaTracker.txt:87-101`

### Software Configuration Procedure

**Essential Parameter Configuration:**
The antenna tracker requires careful parameter setup matching mechanical and electronic characteristics:

**Servo Configuration Parameters:**
```
RC1_MIN, RC1_MAX, RC1_REV     # Yaw servo limits and direction
RC2_MIN, RC2_MAX, RC2_REV     # Pitch servo limits and direction
SERVO1_FUNCTION = 6           # RC output 1 assigned to tracker yaw
SERVO2_FUNCTION = 7           # RC output 2 assigned to tracker pitch
```

**PID Tuning Parameters:**
```
YAW2SRV_P = 0.2               # Yaw axis proportional gain
YAW2SRV_I = 0.0               # Yaw axis integral gain  
YAW2SRV_D = 0.05              # Yaw axis derivative gain
PITCH2SRV_P = 0.2             # Pitch axis proportional gain
PITCH2SRV_I = 0.0             # Pitch axis integral gain
PITCH2SRV_D = 0.05            # Pitch axis derivative gain
```

**Operational Configuration:**
```
INITIAL_MODE = 10             # Start in AUTO tracking mode
SYSID_TARGET = 1              # Target vehicle MAVLink system ID
YAW_RANGE = 360               # Total yaw rotation capability
PITCH_MIN = -90               # Minimum pitch angle (degrees)
PITCH_MAX = 90                # Maximum pitch angle (degrees)
DISTANCE_MIN = 5              # Minimum tracking distance (meters)
```

Source: `AntennaTracker/Parameters.h:145-172`, `AntennaTracker/AntennaTracker.txt:118-133`

### Ground Control Station Integration

**Mission Planner Setup:**
1. **Connection**: Connect to antenna tracker using appropriate COM port and baud rate
2. **Parameter Loading**: Upload antenna tracker parameter file or configure manually
3. **Compass Calibration**: Perform live compass calibration with complete assembled tracker
4. **Servo Testing**: Use manual control mode to verify servo direction and range
5. **Position Setting**: Configure HOME position if GPS not available

**MAVProxy Integration Commands:**
```bash
# Load tracker module for vehicle position forwarding
module load tracker
tracker set port /dev/ttyUSB0
tracker set baudrate 57600
tracker start

# Manual tracker control
disarm                        # Disable servo movement
level                         # Calibrate accelerometers at horizon
arm throttle                  # Enable servo operation
```

**Real-Time Operation Monitoring:**
- Vehicle position and status display in ground control station
- Antenna bearing and elevation angle feedback
- Servo command output and position error monitoring
- Battery voltage and system health status reporting

Source: `AntennaTracker/AntennaTracker.txt:75-86`, `AntennaTracker/AntennaTracker.txt:177-187`

### Communication Protocol Setup

**MAVLink Position Data Requirements:**
The antenna tracker requires continuous vehicle position updates via MAVLink protocol:

**Required Messages:**
- `GLOBAL_POSITION_INT`: Vehicle GPS coordinates, altitude, and velocity vectors
- `SCALED_PRESSURE`: Barometric pressure data for altitude differential calculation
- `HEARTBEAT`: System status and operational mode confirmation
- `MANUAL_CONTROL`: Optional pilot override commands for antenna positioning

**Communication Architecture:**
```mermaid
sequenceDiagram
    participant Vehicle as Target Vehicle
    participant Radio as Telemetry Radio  
    participant Tracker as Antenna Tracker
    participant GCS as Ground Control Station
    
    Vehicle->>Radio: GLOBAL_POSITION_INT (10Hz)
    Radio->>Tracker: Forward position data
    Tracker->>Tracker: Calculate bearing/elevation
    Tracker->>Radio: NAV_CONTROLLER_OUTPUT
    Radio->>GCS: Tracking status telemetry
    
    GCS->>Radio: Parameter updates
    Radio->>Tracker: Configuration changes
    Tracker->>Radio: Parameter confirmation
    Radio->>GCS: Configuration acknowledgment
```

**Network Configuration Options:**
- **Direct Serial**: Point-to-point connection between vehicle and tracker
- **Radio Modem**: Wireless MAVLink relay through ground station or dedicated radio
- **MAVLink Router**: Multi-client configuration sharing vehicle telemetry
- **Companion Computer**: ROS2/DDS bridge for advanced integration scenarios

Source: `AntennaTracker/tracking.cpp:132-152`, `AntennaTracker/Tracker.h:154-156`

## Configuration Parameters

### Servo Control Parameters

**Physical Servo Configuration:**
- **SERVO_YAW_TYPE** (k_param_servo_yaw_type=145): Servo control method selection
  - 0: Position control with feedback (default)
  - 1: On-off control for simple switching
  - 2: Continuous rotation servo support
- **SERVO_PITCH_TYPE** (k_param_servo_pitch_type=155): Pitch axis servo control method
  - Values and behavior identical to yaw axis configuration
  - Independent configuration allows mixed servo types

**Servo Range and Safety Limits:**
- **YAW_RANGE** (k_param_yaw_range=84): Total yaw rotation capability in degrees (default: 360°)
- **PITCH_MIN** (k_param_pitch_min=98): Minimum pitch angle in degrees (default: -90°)
- **PITCH_MAX** (k_param_pitch_max=99): Maximum pitch angle in degrees (default: +90°)
- **DISTANCE_MIN** (k_param_distance_min=86): Minimum tracking distance in meters (safety limit)

**Servo Timing and Movement Control:**
- **YAW_SLEW_TIME** (k_param_yaw_slew_time=66): Maximum time for 180° yaw rotation in seconds
- **PITCH_SLEW_TIME** (k_param_pitch_slew_time=67): Maximum time for 180° pitch movement in seconds
- **MIN_REVERSE_TIME** (k_param_min_reverse_time=68): Minimum time between direction reversals

Source: `AntennaTracker/Parameters.h:145-172`

### Tracking Behavior Parameters

**Position and Navigation Control:**
- **START_LATITUDE** (k_param_start_latitude=70): Fixed tracker position when GPS unavailable
- **START_LONGITUDE** (k_param_start_longitude=71): Fixed tracker longitude coordinate
- **STARTUP_DELAY** (k_param_startup_delay=72): Delay in seconds before servo movement begins
- **ALT_SOURCE** (k_param_alt_source=96): Altitude reference selection for elevation calculation
  - 0: GPS altitude differential
  - 1: Vehicle-only GPS relative altitude
  - 2: Barometric pressure differential

**Target Vehicle Configuration:**
- **SYSID_TARGET** (k_param_sysid_target=87): MAVLink system ID of vehicle to track
- **MAVLINK_UPDATE_RATE** (k_param_mavlink_update_rate=97): Telemetry transmission rate in Hz

**Scan Mode Parameters:**
- **SCAN_SPEED_YAW** (k_param_scan_speed_yaw=124): Yaw axis scan rate in degrees per second
- **SCAN_SPEED_PITCH** (k_param_scan_speed_pitch=125): Pitch axis scan rate in degrees per second

Source: `AntennaTracker/Parameters.h:70-97`, `AntennaTracker/Parameters.h:124-149`

### PID Control Tuning Parameters

**Yaw Axis PID Controller (pidYaw2Srv):**
```cpp
// Default PID gains for yaw servo control
AC_PID pidYaw2Srv(
    0.2,    // P gain - proportional response strength
    0.0,    // I gain - integral correction (typically zero for position control)
    0.05,   // D gain - derivative dampening
    0.02,   // Input filter frequency (Hz)
    4000.0, // Output range limit (servo units)
    0.0,    // Integrator range limit
    0.0,    // Derivative filter
    0.0,    // Feedforward gain
    0.1     // Filter change frequency
);
```

**Pitch Axis PID Controller (pidPitch2Srv):**
```cpp
// Default PID gains for pitch servo control  
AC_PID pidPitch2Srv(
    0.2,    // P gain - proportional response strength
    0.0,    // I gain - integral accumulation
    0.05,   // D gain - derivative smoothing
    0.02,   // Input filter frequency (Hz)
    4000.0, // Output range limit (servo units)
    0.0,    // Integrator windup protection
    0.0,    // Derivative filter frequency
    0.0,    // Feedforward compensation
    0.1     // Filter change frequency
);
```

**Advanced PID Configuration:**
- **Proportional Gain (P)**: Controls immediate response to tracking errors
- **Integral Gain (I)**: Eliminates steady-state tracking offset (usually disabled)
- **Derivative Gain (D)**: Provides smoothing and oscillation dampening
- **Output Filtering**: Prevents high-frequency servo commands that cause mechanical stress
- **Range Limiting**: Protects servos from excessive command authority

Source: `AntennaTracker/Parameters.h:184-187`

### Safety and Operational Parameters

**System Initialization Control:**
- **INITIAL_MODE** (k_param_initial_mode=126): Default operational mode after startup
  - 0: MANUAL - RC control required
  - 1: STOP - Hold position, no movement
  - 2: SCAN - Automated search pattern
  - 10: AUTO - Automatic vehicle tracking (recommended)
- **DISARM_PWM** (k_param_disarm_pwm=127): Servo behavior when system disarmed
  - 0: Zero PWM output (servos free-floating)
  - 1: Trim PWM output (servos hold center position)

**Trim and Calibration Offsets:**
- **YAW_TRIM** (k_param_yaw_trim=82): Mechanical alignment offset for yaw axis in degrees
- **PITCH_TRIM** (k_param_pitch_trim=83): Mechanical alignment offset for pitch axis in degrees

**On-Off Servo Control (Alternative to Position Control):**
- **ONOFF_YAW_RATE** (k_param_onoff_yaw_rate=78): Movement rate for binary yaw control
- **ONOFF_PITCH_RATE** (k_param_onoff_pitch_rate=79): Movement rate for binary pitch control
- **ONOFF_YAW_MINTIME** (k_param_onoff_yaw_mintime=80): Minimum activation time for yaw movement
- **ONOFF_PITCH_MINTIME** (k_param_onoff_pitch_mintime=81): Minimum activation time for pitch movement

Source: `AntennaTracker/Parameters.h:126-130`, `AntennaTracker/Parameters.h:159-172`

## Testing

### Hardware Validation Testing

**Servo Functionality Testing:**
1. **Individual Servo Test Mode**: Use SERVOTEST mode to validate each servo independently
   ```bash
   # Connect via MAVProxy or Mission Planner
   mode 3                    # Enter SERVOTEST mode
   # Test individual servo channels through parameter adjustment
   # Verify full range of motion and direction
   ```

2. **Mechanical Range Verification**: Confirm physical servo limits match parameter configuration
   - Verify YAW_RANGE parameter matches actual mechanical rotation capability
   - Test PITCH_MIN and PITCH_MAX limits against physical stops
   - Ensure no mechanical binding or excessive stress at travel limits

3. **Power Supply Validation**: Monitor voltage stability during servo operation
   - Measure supply voltage under maximum servo load conditions
   - Verify absence of voltage drops affecting flight controller operation
   - Test backup power failover if equipped

Source: `AntennaTracker/mode.h:86-87`

### Sensor Integration Testing

**IMU and Compass Calibration Validation:**
1. **Compass Accuracy Testing**: Verify magnetic heading accuracy against known references
   ```bash
   # Perform live compass calibration in Mission Planner
   # Compare tracker heading with external compass or GPS track
   # Test for magnetic interference from servo motors and electronics
   ```

2. **Accelerometer Leveling Verification**: Confirm pitch angle accuracy at known elevations
   ```bash
   disarm                    # Disable servo movement
   # Point antenna at horizon (0° elevation)
   level                     # Calibrate accelerometers
   # Verify pitch reading matches physical antenna angle
   ```

3. **GPS Position Accuracy**: Validate tracker position determination
   - Compare GPS coordinates with surveyed position
   - Test position hold accuracy during GPS signal variations
   - Verify automatic fallback to HOME position when GPS unavailable

Source: `AntennaTracker/AntennaTracker.txt:141-168`, `AntennaTracker/AntennaTracker.txt:169-187`

### Communication System Testing

**MAVLink Telemetry Validation:**
1. **Vehicle Position Reception Testing**: Verify continuous position data from target vehicle
   ```bash
   # Monitor MAVLink messages in ground control station
   # Confirm GLOBAL_POSITION_INT message reception at expected rate
   # Test communication link range and reliability
   ```

2. **Command and Control Testing**: Validate bidirectional communication capability
   - Test parameter modification from ground control station
   - Verify mode change commands execute correctly
   - Confirm antenna position feedback telemetry accuracy

3. **Communication Link Resilience Testing**: Evaluate behavior during signal loss
   - Test tracker behavior when vehicle telemetry interrupted
   - Verify automatic recovery when communication restored
   - Test manual control override during communication failure

### Tracking Performance Testing

**Static Tracking Accuracy Testing:**
1. **Fixed Target Pointing**: Use stationary target for precision measurement
   - Place reflector or target at known bearing and elevation
   - Command tracker to point at target coordinates
   - Measure actual antenna pointing accuracy with surveying equipment
   - Verify accuracy within ±1-2 degrees across full operating range

2. **PID Controller Tuning Validation**: Optimize servo response characteristics
   ```bash
   # Adjust PID parameters while monitoring tracking performance
   # Test step response to sudden target position changes
   # Verify absence of oscillation or overshoot in servo movement
   # Optimize settling time and steady-state accuracy
   ```

**Dynamic Tracking Performance Testing:**
1. **Moving Target Tracking**: Test with actual vehicle in motion
   - Verify smooth tracking of aircraft during various flight patterns
   - Test tracking performance during rapid vehicle maneuvers
   - Measure tracking lag and position prediction accuracy

2. **Multi-Mode Operation Testing**: Validate all seven operational modes
   - **AUTO Mode**: Continuous vehicle tracking with position updates
   - **MANUAL Mode**: RC control override functionality
   - **SCAN Mode**: Automated search pattern execution
   - **GUIDED Mode**: External command acceptance and execution
   - **STOP Mode**: Emergency stop and position hold capability

Source: `AntennaTracker/tracking.cpp:7-26`, `AntennaTracker/Tracker.h:119-134`

### Integration System Testing

**End-to-End System Validation:**
1. **Complete Mission Profile Testing**: Execute full operational scenarios
   - Power-on initialization and automatic mode entry
   - Vehicle acquisition and initial pointing
   - Continuous tracking throughout mission duration
   - Automatic handling of communication interruptions
   - Safe shutdown and position holding

2. **Failure Mode Testing**: Validate system behavior under fault conditions
   - GPS signal loss during tracking operation
   - Vehicle communication interruption testing
   - Servo power supply failure simulation
   - Manual override and recovery procedures

3. **Environmental Conditions Testing**: Verify operation across expected conditions
   - Temperature range testing for servo and electronics performance
   - Wind loading effects on tracking accuracy
   - Electromagnetic interference from nearby radio equipment

**Performance Benchmarking:**
- **Tracking Accuracy**: ±2° typical accuracy under normal conditions
- **Response Time**: <200ms from position update to servo command
- **Communication Range**: Limited by radio link, typically 10-50km depending on equipment
- **Operational Duration**: Limited by power supply capacity and mechanical wear

Source: `AntennaTracker/tracking.cpp:85-127`

### Simulation and Development Testing

**Software-in-the-Loop (SITL) Testing:**
```bash
# Run antenna tracker simulation with simulated vehicle
cd ArduPlane
../Tools/autotest/sim_arduplane.sh -T --aircraft test

# Start tracker simulation
tracker start

# Connect to simulated tracker
mavproxy.py --master tcp:127.0.0.1:5770
```

**Development and Debugging Tools:**
- **MAVLink Inspector**: Monitor real-time message traffic and system state
- **Parameter Analysis**: Compare configuration against recommended settings
- **Log File Analysis**: Post-mission performance evaluation and troubleshooting
- **Servo Output Monitoring**: Real-time servo command and position feedback

The comprehensive testing framework ensures reliable operation across diverse deployment scenarios while maintaining the precision and safety requirements essential for automated antenna tracking applications.

Source: `AntennaTracker/AntennaTracker.txt:214-233`

---

**File Citations and Implementation References:**
- Core Tracker class: `AntennaTracker/Tracker.h:58-229`
- Tracking algorithms: `AntennaTracker/tracking.cpp:1-233`
- Parameter definitions: `AntennaTracker/Parameters.h:1-191`
- Mode implementations: `AntennaTracker/mode.h:1-100`
- Historical documentation: `AntennaTracker/AntennaTracker.txt:1-233`

This comprehensive documentation provides complete coverage of the ArduPilot AntennaTracker system architecture, configuration requirements, operational procedures, and testing methodologies essential for successful deployment and maintenance of automated antenna tracking installations.