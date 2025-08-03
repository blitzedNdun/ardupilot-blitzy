# AntennaTracker Mission Scenarios

## Overview

The ArduPilot AntennaTracker system provides automated antenna pointing capabilities for tracking mavlink-equipped air or ground vehicles in real-time. This comprehensive guide covers mission scenarios, operational modes, and deployment configurations that enable high-quality radio links over extended distances compared to stationary or omnidirectional antennas.

**Key Capabilities:**
- **Real-time Vehicle Tracking**: Continuously points high-gain antennas at moving vehicles using GPS position data
- **Multi-Platform Support**: Compatible with planes, multirotors, rovers, boats, and submarines
- **Flexible Deployment**: Supports both stationary ground installations and mobile tracking systems
- **Precise Control**: Alt-azimuth servo control with closed-loop feedback positioning
- **Extended Range**: Enables longer-distance communications through directional antenna gain

**System Requirements:**
- ArduPilot-compatible flight controller (STM32-based, Linux systems)
- Alt-azimuth antenna mount with yaw (-180° to +180°) and pitch (-90° to +90°) servos
- MAVLink communication link (radio, WiFi, or hardwired serial connection)
- GPS receiver for mobile installations
- Compass and accelerometer for attitude determination
- Ground control station software (Mission Planner, QGroundControl, MAVProxy)

## Architecture

### System Component Overview

```mermaid
graph TB
    subgraph "Tracked Vehicle"
        TV[Vehicle with GPS] --> TM[MAVLink Telemetry]
        TM --> RL[Radio Link]
    end
    
    subgraph "AntennaTracker System"
        FC[Flight Controller] --> SM[Servo Motors]
        FC --> CP[Compass/IMU]
        FC --> GP[GPS Receiver]
        SM --> AM[Antenna Mount]
        AM --> HA[High-Gain Antenna]
    end
    
    subgraph "Ground Control"
        GCS[Ground Control Station]
        GCS --> CF[Configuration Interface]
        GCS --> MO[Mission Oversight]
    end
    
    RL --> FC
    FC <--> GCS
    
    subgraph "Communication Flow"
        TM -.->|GLOBAL_POSITION_INT| FC
        FC -.->|Bearing/Distance Calc| SM
        SM -.->|Servo Commands| AM
        AM -.->|Antenna Pointing| HA
    end
    
    style FC fill:#e1f5fe
    style TV fill:#f3e5f5
    style HA fill:#e8f5e8
```

### Tracking Control Loop Architecture

```mermaid
flowchart TD
    A[Vehicle Position Update<br/>GLOBAL_POSITION_INT] --> B[Position Estimation<br/>50Hz Update Rate]
    B --> C[Tracker Position Update<br/>GPS or Fixed Location]
    C --> D[Bearing & Distance Calculation<br/>Spherical Trigonometry]
    
    D --> E{Current Mode?}
    E -->|Auto| F[Automatic Tracking<br/>Vehicle Following]
    E -->|Manual| G[Manual Control<br/>RC Input]
    E -->|Scan| H[Scanning Pattern<br/>Search Mode]
    E -->|Guided| I[External Commands<br/>MAVLink Control]
    E -->|Stop| J[Hold Position<br/>Servo Disabled]
    E -->|ServoTest| K[Servo Testing<br/>Calibration Mode]
    
    F --> L[PID Control Loop<br/>Yaw & Pitch Correction]
    G --> L
    H --> L
    I --> L
    
    L --> M[Servo Output<br/>PWM Commands]
    M --> N[Antenna Movement<br/>Physical Pointing]
    N --> O[AHRS Feedback<br/>Attitude Verification]
    O --> L
    
    style A fill:#ffebee
    style L fill:#e8f5e8
    style N fill:#e3f2fd
```

### Communication Protocol Stack

```mermaid
graph LR
    subgraph "Vehicle Telemetry"
        A1[GPS Position Updates]
        A2[Velocity Vectors]
        A3[Altitude Data]
        A4[System Status]
    end
    
    subgraph "MAVLink Messages"
        B1[GLOBAL_POSITION_INT<br/>Vehicle Location]
        B2[SCALED_PRESSURE<br/>Altitude Reference]
        B3[MANUAL_CONTROL<br/>Override Commands]
        B4[HEARTBEAT<br/>System Health]
    end
    
    subgraph "Tracker Processing"
        C1[Position Estimation<br/>Velocity Projection]
        C2[Bearing Calculation<br/>Spherical Geometry]
        C3[Distance Calculation<br/>Haversine Formula]
        C4[Elevation Angle<br/>Trigonometric Calc]
    end
    
    subgraph "Servo Control"
        D1[PID Controllers<br/>Yaw & Pitch]
        D2[Servo Mixing<br/>Output Scaling]
        D3[PWM Generation<br/>Hardware Interface]
    end
    
    A1 --> B1
    A2 --> B1
    A3 --> B2
    A4 --> B4
    
    B1 --> C1
    B1 --> C2
    C1 --> C3
    C2 --> C4
    
    C2 --> D1
    C4 --> D1
    D1 --> D2
    D2 --> D3
    
    style B1 fill:#e8f5e8
    style C1 fill:#e1f5fe
    style D1 fill:#fff3e0
```

## Key Components

### Operational Modes

#### Auto Mode
- **Purpose**: Autonomous vehicle tracking using GPS position data
- **Operation**: Continuously calculates bearing and elevation to tracked vehicle
- **Requirements**: Valid GPS lock on tracked vehicle, MAVLink telemetry connection
- **Use Cases**: Primary tracking mode for active missions, surveillance operations
- **Key Parameters**: 
  - `SYSID_TARGET`: Target vehicle system ID for tracking
  - `DISTANCE_MIN`: Minimum tracking distance to prevent servo oscillation
  - `YAW_RANGE`: Maximum yaw range of motion (degrees)

```cpp
/**
 * @brief Auto mode tracks vehicle position automatically
 * @details Calculates bearing and elevation to tracked vehicle using GPS coordinates
 *          Updates servo positions to maintain antenna alignment
 * Source: AntennaTracker/mode.h:43-49
 */
class ModeAuto : public Mode {
    Mode::Number number() const override { return Mode::Number::AUTO; }
    bool requires_armed_servos() const override { return true; }
    void update() override; // Implements tracking algorithm
};
```

#### Manual Mode
- **Purpose**: Direct operator control of antenna pointing
- **Operation**: RC transmitter or GCS joystick controls yaw and pitch directly
- **Requirements**: RC receiver or MAVLink manual control messages
- **Use Cases**: Initial setup, manual target acquisition, backup control
- **Key Parameters**:
  - Manual control input mapping via RC channels
  - `YAW_TRIM`, `PITCH_TRIM`: Mechanical alignment offsets

#### Scan Mode
- **Purpose**: Systematic scanning pattern for target acquisition
- **Operation**: Automated sweep patterns to locate targets
- **Requirements**: Configured scan speed and range parameters
- **Use Cases**: Target search operations, communication link establishment
- **Key Parameters**:
  - `SCAN_SPEED_YAW`: Yaw axis scan rate (degrees/second)
  - `SCAN_SPEED_PITCH`: Pitch axis scan rate (degrees/second)

#### Guided Mode
- **Purpose**: External system control via MAVLink commands
- **Operation**: Accepts quaternion attitude targets and yaw rate commands
- **Requirements**: MAVLink connection with guidance system
- **Use Cases**: Computer vision tracking, coordinated multi-antenna operations
- **Implementation**: Supports both absolute positioning and rate control

#### Stop Mode
- **Purpose**: Immediately stops all servo movement
- **Operation**: Disables servo outputs, maintains current position
- **Requirements**: None - safety mode
- **Use Cases**: Emergency stop, maintenance operations, power conservation

#### ServoTest Mode
- **Purpose**: Individual servo testing and calibration
- **Operation**: Direct PWM output control for each servo channel
- **Requirements**: Ground control station with servo test capability
- **Use Cases**: Hardware validation, range of motion verification, troubleshooting

### Hardware Integration Components

#### Servo Control System
- **Yaw Servo**: Azimuth control with 360-degree range capability
- **Pitch Servo**: Elevation control typically -90° to +90° range
- **Control Method**: Closed-loop feedback using onboard AHRS system
- **Update Rate**: 50Hz servo command updates with PID control loops

#### Navigation Sensor Suite
- **GPS Receiver**: Position determination for mobile tracker installations
- **Compass/Magnetometer**: Absolute bearing reference for yaw control
- **Accelerometer**: Gravity vector sensing for pitch reference
- **Barometer**: Altitude source option for elevation calculations

#### Communication Interfaces
- **MAVLink Telemetry**: Primary vehicle position data source
- **RC Receiver**: Manual override and control input (optional)
- **Serial Ports**: Multiple interface options (UART, USB, radio modems)
- **CAN Bus**: DroneCAN support for distributed sensor networks

### Parameter Configuration System

```mermaid
graph TB
    subgraph "Servo Configuration"
        SC1[Servo Type Selection<br/>SERVO_YAW_TYPE, SERVO_PITCH_TYPE]
        SC2[Range Limits<br/>PITCH_MIN, PITCH_MAX, YAW_RANGE]
        SC3[Trim Adjustments<br/>YAW_TRIM, PITCH_TRIM]
        SC4[Slew Rate Limits<br/>YAW_SLEW_TIME, PITCH_SLEW_TIME]
    end
    
    subgraph "Tracking Parameters"
        TP1[Target Selection<br/>SYSID_TARGET]
        TP2[Distance Filtering<br/>DISTANCE_MIN]
        TP3[Altitude Source<br/>ALT_SOURCE]
        TP4[Update Rates<br/>MAVLINK_UPDATE_RATE]
    end
    
    subgraph "PID Control Tuning"
        PC1[Yaw Control<br/>YAW2SRV_P, YAW2SRV_I, YAW2SRV_D]
        PC2[Pitch Control<br/>PITCH2SRV_P, PITCH2SRV_I, PITCH2SRV_D]
        PC3[Rate Limiting<br/>ONOFF_YAW_RATE, ONOFF_PITCH_RATE]
    end
    
    subgraph "System Configuration"
        SYS1[Startup Behavior<br/>STARTUP_DELAY, INITIAL_MODE]
        SYS2[Home Position<br/>START_LATITUDE, START_LONGITUDE]
        SYS3[Safety Settings<br/>DISARM_PWM behavior]
    end
    
    SC1 --> TP1
    TP1 --> PC1
    PC1 --> SYS1
    
    style TP1 fill:#e8f5e8
    style PC1 fill:#e1f5fe
    style SYS1 fill:#fff3e0
```

## Mission Scenarios

### Stationary Ground Station Tracking

**Scenario Description**: Fixed antenna installation providing extended range communications for vehicle operations.

**Deployment Configuration**:
- Permanent ground installation with concrete foundation or tower mounting
- High-gain directional antenna (Yagi, parabolic dish, or helical)
- Continuous power supply with battery backup
- Network connection for remote monitoring and control

**Operational Parameters**:
```
# Fixed station configuration
START_LATITUDE: [Installation latitude in degrees]
START_LONGITUDE: [Installation longitude in degrees]
SYSID_TARGET: [Target vehicle system ID]
INITIAL_MODE: 10  # Auto mode for immediate tracking
DISTANCE_MIN: 50  # Minimum tracking distance (meters)
YAW_RANGE: 360    # Full rotation capability
PITCH_MIN: -10    # Below horizon capability
PITCH_MAX: 90     # Zenith pointing capability
```

**Mission Flow**:
1. **System Initialization**: Power-on startup with parameter loading
2. **Compass Calibration**: Automatic magnetometer calibration cycle
3. **Target Acquisition**: Monitor for target vehicle telemetry
4. **Tracking Engagement**: Automatic pointing when target detected
5. **Continuous Operation**: Real-time tracking throughout mission
6. **Mission Completion**: Return to home position after target loss

**Use Cases**:
- Long-range UAV operations beyond visual line of sight
- High-bandwidth data transmission (HD video, sensor data)
- Emergency communication relay stations
- Research and scientific missions requiring continuous data links

### Mobile Tracker Deployment

**Scenario Description**: Vehicle-mounted antenna system for pursuit operations and mobile communication support.

**Deployment Configuration**:
- Vehicle roof or trailer mounting with stabilization system
- Compact high-gain antenna suitable for mobile operations
- Vehicle electrical system integration with voltage regulation
- GPS receiver for tracker position updates during movement

**Operational Parameters**:
```
# Mobile configuration
ALT_SOURCE: 0     # GPS altitude source
STARTUP_DELAY: 10 # Allow GPS lock before operation
YAW_SLEW_TIME: 2.0    # Smooth tracking for vehicle motion
PITCH_SLEW_TIME: 2.0   # Prevent rapid movements
AUTO_OPTS: 1      # Enable mobile tracking optimizations
```

**Mission Flow**:
1. **Mobile Setup**: Vehicle positioning and antenna deployment
2. **GPS Lock Acquisition**: Ensure accurate tracker position
3. **Target Identification**: Establish communication with target vehicle
4. **Dynamic Tracking**: Continuous positioning updates during movement
5. **Coordinate Operation**: Maintain communication while both platforms move
6. **Recovery Operations**: Sustained tracking during emergency scenarios

**Use Cases**:
- Search and rescue operations with aerial asset coordination
- News gathering and surveillance operations
- Military convoy communications
- Emergency response team coordination

### Multi-Target Scanning Operations

**Scenario Description**: Systematic scanning patterns for target acquisition and multi-vehicle monitoring.

**Configuration Requirements**:
- Wide-coverage antenna with moderate gain characteristics
- Fast servo systems capable of rapid directional changes
- Multiple target identification and prioritization capability
- Automated scan pattern generation

**Operational Parameters**:
```
# Scanning configuration
INITIAL_MODE: 2   # Scan mode
SCAN_SPEED_YAW: 30    # 30 degrees/second yaw scan rate
SCAN_SPEED_PITCH: 15  # 15 degrees/second pitch scan rate
YAW_RANGE: 360        # Full azimuth coverage
PITCH_MIN: 0          # Horizon to zenith scanning
PITCH_MAX: 90
```

**Scanning Patterns**:

```mermaid
graph TB
    subgraph "Scan Pattern Types"
        SP1[Horizontal Sweep<br/>Fixed elevation, varying azimuth]
        SP2[Vertical Sweep<br/>Fixed azimuth, varying elevation]
        SP3[Raster Pattern<br/>Systematic grid coverage]
        SP4[Spiral Pattern<br/>Center-out or perimeter-in]
    end
    
    subgraph "Target Acquisition"
        TA1[Signal Strength Monitor<br/>RSSI threshold detection]
        TA2[MAVLink Discovery<br/>System ID identification]
        TA3[Position Validation<br/>GPS coordinate verification]
        TA4[Priority Assignment<br/>Multiple target handling]
    end
    
    subgraph "Mode Transitions"
        MT1[Scan → Auto<br/>Target lock acquired]
        MT2[Auto → Scan<br/>Target lost timeout]
        MT3[Manual Override<br/>Operator intervention]
        MT4[Emergency Stop<br/>Safety activation]
    end
    
    SP1 --> TA1
    TA1 --> MT1
    MT1 --> MT2
    MT2 --> SP1
    
    style TA1 fill:#e8f5e8
    style MT1 fill:#e1f5fe
```

### Precision Landing Support

**Scenario Description**: High-precision antenna tracking for landing approach guidance and data relay.

**Technical Requirements**:
- Sub-degree pointing accuracy for approach phase tracking
- High-speed servo response for rapid vehicle movements
- Redundant position data sources (GPS + visual tracking)
- Real-time telemetry relay for approach monitoring

**Operational Parameters**:
```
# Precision tracking configuration
PITCH2SRV_P: 0.5  # Increased proportional gain
YAW2SRV_P: 0.5    # Enhanced responsiveness
ONOFF_YAW_RATE: 45    # High slew rate capability
ONOFF_PITCH_RATE: 30  # Rapid elevation tracking
DISTANCE_MIN: 10  # Close-approach capability
```

**Landing Sequence Integration**:
1. **Approach Detection**: Long-range target acquisition and identification
2. **Precision Tracking**: High-accuracy pointing during approach phase
3. **Data Relay**: Real-time transmission of landing site conditions
4. **Final Approach**: Maintained communication through touchdown
5. **Post-Landing**: Continued monitoring for mission completion verification

### Emergency Communication Relay

**Scenario Description**: Rapid deployment communication support for emergency response operations.

**Deployment Strategy**:
- Portable antenna systems with rapid setup capability
- Emergency power systems (battery, generator, solar)
- Satellite uplink capability for remote area operations
- Multi-protocol communication support (voice, data, video)

**Emergency Response Parameters**:
```
# Emergency configuration
STARTUP_DELAY: 5  # Rapid deployment mode
INITIAL_MODE: 2   # Start in scan mode
AUTO_OPTS: 3      # Enable all emergency features
MAVLINK_UPDATE_RATE: 10  # High telemetry rate
```

**Response Scenarios**:
- **Search and Rescue**: Communication relay for rescue helicopter operations
- **Disaster Response**: Emergency communication restoration
- **Medical Emergency**: High-bandwidth medical data transmission
- **Security Operations**: Surveillance and reconnaissance support

## Integration Guide

### Ground Control Station Setup

#### Mission Planner Configuration
1. **Connection Setup**: Establish MAVLink connection to AntennaTracker
2. **Parameter Loading**: Configure tracker-specific parameters
3. **Compass Calibration**: Perform in-field magnetometer calibration
4. **Servo Configuration**: Set range limits and trim values
5. **PID Tuning**: Adjust control loop parameters for smooth tracking

#### QGroundControl Integration
- Vehicle setup wizard for AntennaTracker configuration
- Real-time telemetry monitoring and status display
- Mission planning integration for coordinated operations
- Parameter management with validation and safety checks

#### MAVProxy Automation
```python
# MAVProxy tracker module configuration
module load tracker
tracker set port /dev/ttyUSB0
tracker set baudrate 57600
tracker start

# Home position setting for GPS-less operation
wp sethome [latitude] [longitude] [altitude]
```

### Multi-Vehicle Operations

#### System ID Management
- **Primary Vehicle**: SYSID_TARGET configuration for main tracking target
- **Secondary Targets**: Priority-based switching algorithms
- **Ground Station**: Coordinate multiple tracker operations

#### Formation Flight Support
```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant AT1 as AntennaTracker 1
    participant AT2 as AntennaTracker 2
    participant V1 as Vehicle 1
    participant V2 as Vehicle 2
    
    GCS->>AT1: Set SYSID_TARGET=1
    GCS->>AT2: Set SYSID_TARGET=2
    
    V1->>AT1: GLOBAL_POSITION_INT
    V2->>AT2: GLOBAL_POSITION_INT
    
    AT1->>AT1: Calculate bearing to V1
    AT2->>AT2: Calculate bearing to V2
    
    Note over AT1,AT2: Independent tracking
    
    AT1->>GCS: Telemetry stream
    AT2->>GCS: Telemetry stream
    
    GCS->>GCS: Coordinate operations
```

### Hardware Integration Examples

#### Eagle Tree Pan-Tilt Mount Integration
```
# Servo configuration for Eagle Tree tracker
SERVO_YAW_TYPE: 1     # Standard servo
SERVO_PITCH_TYPE: 1   # Standard servo
YAW_RANGE: 360        # Full rotation
PITCH_MIN: -90        # Full down capability
PITCH_MAX: 90         # Full up capability
```

#### Custom High-Performance Mount
```
# High-speed servo configuration
YAW_SLEW_TIME: 0.5    # Fast response
PITCH_SLEW_TIME: 0.5  # Fast response
ONOFF_YAW_RATE: 90    # High slew rate
ONOFF_PITCH_RATE: 60  # High slew rate
```

## Configuration Parameters

### Critical Configuration Parameters

| Parameter | Default | Range | Description | Mission Impact |
|-----------|---------|-------|-------------|----------------|
| **SYSID_TARGET** | 1 | 1-255 | Target vehicle system ID | Determines which vehicle to track |
| **YAW_RANGE** | 360 | 0-360 | Yaw axis range of motion (degrees) | Limits tracking coverage area |
| **PITCH_MIN** | -90 | -90-0 | Minimum pitch angle (degrees) | Sets lower elevation limit |
| **PITCH_MAX** | 90 | 0-90 | Maximum pitch angle (degrees) | Sets upper elevation limit |
| **DISTANCE_MIN** | 5 | 0-1000 | Minimum tracking distance (meters) | Prevents close-range oscillation |

### PID Control Tuning Parameters

| Parameter | Default | Range | Description | Tuning Guidance |
|-----------|---------|-------|-------------|------------------|
| **YAW2SRV_P** | 0.2 | 0.0-2.0 | Yaw proportional gain | Increase for faster response |
| **YAW2SRV_I** | 0.0 | 0.0-1.0 | Yaw integral gain | Add for steady-state accuracy |
| **YAW2SRV_D** | 0.05 | 0.0-0.5 | Yaw derivative gain | Increase for stability |
| **PITCH2SRV_P** | 0.2 | 0.0-2.0 | Pitch proportional gain | Balance speed vs stability |
| **PITCH2SRV_I** | 0.0 | 0.0-1.0 | Pitch integral gain | Compensate for gravity effects |
| **PITCH2SRV_D** | 0.05 | 0.0-0.5 | Pitch derivative gain | Reduce oscillation |

### Advanced Configuration Options

| Parameter | Default | Description | Use Case |
|-----------|---------|-------------|----------|
| **ALT_SOURCE** | 0 | Altitude data source (0=GPS, 1=Baro, 2=GPS vehicle only) | Coordinate altitude references |
| **AUTO_OPTS** | 0 | Auto mode option flags | Enable advanced tracking features |
| **STARTUP_DELAY** | 10 | Startup delay before servo movement (seconds) | Allow system stabilization |
| **INITIAL_MODE** | 0 | Mode to enter on startup | Automatic operation configuration |

## Testing Procedures

### System Validation Checklist

#### Pre-Deployment Testing
- [ ] **Servo Range Verification**: Confirm full range of motion without binding
- [ ] **Compass Calibration**: Complete 3-dimensional calibration procedure
- [ ] **Leveling Procedure**: Set accurate horizon reference
- [ ] **Communication Link**: Verify MAVLink connection to target vehicle
- [ ] **Parameter Validation**: Confirm all critical parameters are set correctly
- [ ] **Power System**: Test battery backup and voltage regulation
- [ ] **Safety Systems**: Verify emergency stop and manual override functionality

#### Operational Testing
- [ ] **Target Acquisition**: Demonstrate automatic target detection and lock
- [ ] **Tracking Accuracy**: Measure pointing accuracy under various conditions
- [ ] **Mode Transitions**: Test all operational modes and transitions
- [ ] **Failsafe Response**: Verify behavior during communication loss
- [ ] **Mobile Operation**: Test dynamic tracking with moving tracker platform
- [ ] **Multi-Target**: Validate scanning and target switching capabilities

#### Performance Metrics
- **Pointing Accuracy**: ±2 degrees typical, ±1 degree with optimal tuning
- **Response Time**: <1 second for mode transitions and target acquisition
- **Tracking Rate**: Up to 45 degrees/second slew rate capability
- **Update Rate**: 50Hz tracking loop with real-time servo updates
- **Communication Range**: Limited by radio link quality and antenna characteristics

### Troubleshooting Guide

#### Common Issues and Solutions

**Antenna Points in Wrong Direction**:
- Verify compass calibration completed correctly
- Check AHRS_ORIENTATION parameter for mounting configuration
- Confirm YAW_TRIM and PITCH_TRIM settings

**Tracking Oscillation**:
- Reduce PID gains (YAW2SRV_P, PITCH2SRV_P)
- Increase DISTANCE_MIN to prevent close-range instability
- Check for mechanical binding or excessive backlash

**Target Not Acquired**:
- Verify SYSID_TARGET matches tracked vehicle
- Check MAVLink communication link quality
- Confirm GPS lock on both tracker and target vehicle

**Servo Movement Erratic**:
- Validate power supply voltage regulation
- Check servo range limits (RC1_MIN/MAX, RC2_MIN/MAX)
- Verify servo type configuration matches hardware

### Integration Testing with SITL

#### Simulation Setup
```bash
# Start AntennaTracker SITL simulation
cd ArduPilot/AntennaTracker
../Tools/autotest/sim_vehicle.py -v AntennaTracker

# Start target vehicle simulation
cd ../ArduPlane
../Tools/autotest/sim_vehicle.py -v ArduPlane -I 1 --out=udpout:127.0.0.1:14551
```

#### Automated Test Scenarios
```python
# Test script for automated validation
def test_tracking_accuracy():
    # Setup tracker and target positions
    # Command target vehicle to specific waypoints
    # Measure tracker pointing accuracy
    # Validate tracking performance metrics
    pass

def test_mode_transitions():
    # Test all mode transitions
    # Verify proper servo behavior
    # Check failsafe responses
    pass
```

## Examples

### Basic Auto Tracking Configuration

```python
# Mission Planner parameter setup for basic tracking
SYSID_TARGET = 1          # Track system ID 1
INITIAL_MODE = 10         # Start in Auto mode
YAW_RANGE = 360          # Full rotation capability
PITCH_MIN = -10          # Slight below horizon
PITCH_MAX = 90           # Full zenith capability
DISTANCE_MIN = 50        # 50 meter minimum distance

# PID tuning for smooth tracking
YAW2SRV_P = 0.3         # Moderate yaw response
YAW2SRV_I = 0.0         # No integral term initially
YAW2SRV_D = 0.1         # Damping for stability
PITCH2SRV_P = 0.3       # Moderate pitch response
PITCH2SRV_I = 0.05      # Slight integral for gravity compensation
PITCH2SRV_D = 0.1       # Damping for stability
```

### Advanced Mobile Tracker Setup

```python
# Mobile tracker optimized configuration
ALT_SOURCE = 0           # Use GPS altitude
AUTO_OPTS = 1            # Enable mobile optimizations
STARTUP_DELAY = 15       # Allow GPS stabilization
YAW_SLEW_TIME = 3.0     # Smooth movement for mobile platform
PITCH_SLEW_TIME = 2.0   # Smooth pitch changes

# Enhanced servo configuration
ONOFF_YAW_RATE = 30     # Controlled movement rate
ONOFF_PITCH_RATE = 20   # Prevent rapid movements
YAW_TRIM = 0            # Adjust for mounting alignment
PITCH_TRIM = 0          # Adjust for level reference
```

### Scanning Pattern Configuration

```python
# Wide-area scanning setup
INITIAL_MODE = 2         # Start in Scan mode
SCAN_SPEED_YAW = 20     # 20 degrees/second horizontal
SCAN_SPEED_PITCH = 10   # 10 degrees/second vertical
YAW_RANGE = 180         # Limited sector scanning
PITCH_MIN = 10          # Above horizon only
PITCH_MAX = 60          # Upper elevation limit

# Fast response for target acquisition
YAW2SRV_P = 0.5         # High proportional gain
PITCH2SRV_P = 0.5       # High proportional gain
DISTANCE_MIN = 25       # Closer minimum distance
```

### MAVProxy Integration Script

```python
#!/usr/bin/env python3
"""
AntennaTracker MAVProxy integration example
Demonstrates automated tracker setup and operation
"""

import time
from pymavlink import mavutil

def setup_antenna_tracker(connection_string):
    """Initialize and configure antenna tracker"""
    
    # Connect to tracker
    tracker = mavutil.mavlink_connection(connection_string)
    
    # Wait for heartbeat
    tracker.wait_heartbeat()
    print("Connected to AntennaTracker")
    
    # Set parameters
    tracker.param_set_send('SYSID_TARGET', 1)
    tracker.param_set_send('INITIAL_MODE', 10)  # Auto mode
    tracker.param_set_send('YAW_RANGE', 360)
    
    # Enable tracking
    tracker.set_mode('AUTO')
    
    return tracker

def monitor_tracking_status(tracker):
    """Monitor tracker operation and display status"""
    
    while True:
        msg = tracker.recv_match(type=['ATTITUDE', 'GPS_RAW_INT'], blocking=True)
        
        if msg.get_type() == 'ATTITUDE':
            print(f"Tracker Attitude - Yaw: {msg.yaw:.1f}°, Pitch: {msg.pitch:.1f}°")
        
        elif msg.get_type() == 'GPS_RAW_INT':
            print(f"Tracker Position - Lat: {msg.lat/1e7:.6f}, Lon: {msg.lon/1e7:.6f}")
        
        time.sleep(1)

if __name__ == "__main__":
    tracker = setup_antenna_tracker('udp:127.0.0.1:14550')
    monitor_tracking_status(tracker)
```

## References and Further Reading

### Technical Documentation
- **ArduPilot AntennaTracker Documentation**: Complete system reference and configuration guide
- **MAVLink Protocol Specification**: Communication protocol details and message definitions
- **Servo Control Theory**: PID tuning and control system optimization
- **GPS Coordinate Systems**: Understanding datum and projection considerations

### Hardware Resources
- **Eagle Tree Antenna Pan-Tilt System**: Popular commercial antenna tracking hardware
- **Servo Selection Guidelines**: Torque, speed, and precision requirements for tracking applications
- **Antenna Considerations**: High-gain antenna types and mounting requirements
- **Flight Controller Compatibility**: Supported hardware platforms and peripheral requirements

### Source Code References
- Source: `AntennaTracker/AntennaTracker.txt` - System overview and operational theory
- Source: `AntennaTracker/mode.h` - Mode definitions and control interfaces
- Source: `AntennaTracker/tracking.cpp` - Core tracking algorithms and position estimation
- Source: `AntennaTracker/Parameters.h` - Complete parameter system configuration

### Community Resources
- **ArduPilot Forum**: Community support and troubleshooting assistance
- **Discord Channel**: Real-time support and development discussions
- **GitHub Issues**: Bug reports and feature requests
- **Wiki Contributions**: Community-maintained documentation and examples

---

*This documentation is part of the comprehensive ArduPilot AntennaTracker system guide. For the most current information and updates, refer to the official ArduPilot documentation and source code repository.*