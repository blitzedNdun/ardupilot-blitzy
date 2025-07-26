# ArduPlane Ground Control Station Interface API

## Overview

The ArduPlane Ground Control Station (GCS) interface provides a comprehensive MAVLink-based communication layer enabling bidirectional telemetry exchange, remote configuration management, mission planning, and real-time vehicle control. This API documentation covers the complete interface implementation for external system integration with ArduPlane autonomous aircraft.

**Key Components:**
- **GCS_Plane**: Main GCS coordinator extending the core GCS framework
- **GCS_MAVLINK_Plane**: MAVLink protocol-specific message handler
- **MAVLink 2.0 Protocol**: Industry-standard communication protocol with message signing support
- **Real-time Telemetry**: Configurable streaming rates from 1-50Hz based on link capacity
- **Parameter Management**: Remote access to 1000+ configuration parameters with validation
- **Mission Interface**: Upload/download and execution control for complex flight plans

## Architecture Overview

```mermaid
graph TD
    subgraph "ArduPlane Core"
        A[Plane Vehicle Instance]
        B[Flight Control System]
        C[Navigation Subsystem]
        D[Parameter System]
        E[Mission Manager]
    end
    
    subgraph "GCS Interface Layer"
        F[GCS_Plane]
        G[GCS_MAVLINK_Plane]
        H[Message Router]
        I[Telemetry Scheduler]
    end
    
    subgraph "External Systems"
        J[Ground Control Station<br/>Mission Planner/QGC]
        K[Companion Computer<br/>ROS2/MAVLink Router]
        L[Telemetry Radio<br/>900MHz/2.4GHz]
        M[RC Transmitter OSD<br/>CRSF/S.PORT]
    end
    
    A --> F
    B --> G
    C --> G
    D --> G
    E --> G
    
    F --> G
    G --> H
    H --> I
    
    I --> J
    I --> K
    I --> L
    I --> M
    
    J -->|Commands/Parameters| H
    K -->|High-Level Commands| H
```

## Core API Classes

### GCS_Plane Class

**Source**: `ArduPlane/GCS_Plane.h`, `ArduPlane/GCS_Plane.cpp`

The primary GCS interface coordinator providing vehicle-specific customizations to the core GCS framework.

#### Class Definition

```cpp
/**
 * @brief ArduPlane Ground Control Station interface coordinator
 * 
 * @details Extends the base GCS class with plane-specific functionality
 *          including sensor status reporting, custom mode handling,
 *          and MAVLink backend management for fixed-wing aircraft.
 * 
 * @note This class integrates with the main Plane vehicle instance
 *       through friend class access for parameter declarations
 */
class GCS_Plane : public GCS
{
    friend class Plane;  // for access to _chan in parameter declarations

public:
    // MAVLink channel management methods
    GCS_MAVLINK_Plane *chan(const uint8_t ofs) override;
    const GCS_MAVLINK_Plane *chan(const uint8_t ofs) override const;

protected:
    void update_vehicle_sensor_status_flags(void) override;
    uint32_t custom_mode() const override;
    MAV_TYPE frame_type() const override;
    GCS_MAVLINK_Plane *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override;
    AP_GPS::GPS_Status min_status_for_gps_healthy() const override;
};
```

#### Key Methods

##### update_vehicle_sensor_status_flags()

```cpp
/**
 * @brief Updates MAVLink sensor status flags based on current vehicle state
 * 
 * @details Reports sensor availability, health, and enabled status through
 *          MAVLink SYS_STATUS message flags. Includes plane-specific sensors
 *          such as reverse thrust capability, terrain system, and rangefinder.
 * 
 * @note Called at telemetry rate to maintain current sensor status reporting
 * @warning Sensor flags directly affect ground station displays and warnings
 */
void update_vehicle_sensor_status_flags(void);
```

**Reported Sensor Categories:**
- **Flight Control**: Angular rate control, attitude stabilization, position control
- **Navigation**: GPS, compass, barometer, terrain system
- **Propulsion**: Reverse thrust capability and status
- **Safety**: Rangefinder for landing approach assistance
- **Mode-Specific**: Control authority based on current flight mode

##### custom_mode()

```cpp
/**
 * @brief Returns the current ArduPlane flight mode number
 * 
 * @return uint32_t Current mode enumeration value
 * 
 * @details Provides the custom mode field for MAVLink HEARTBEAT messages,
 *          enabling ground stations to display the current flight mode.
 *          Maps directly to Mode::Number enumeration values.
 */
uint32_t custom_mode() const;
```

##### frame_type()

```cpp
/**
 * @brief Determines the MAVLink vehicle frame type
 * 
 * @return MAV_TYPE Vehicle type enumeration
 * 
 * @details Returns MAV_TYPE_FIXED_WING for traditional aircraft or
 *          quadplane-specific types when VTOL functionality is enabled.
 *          Used by ground stations for appropriate UI and parameter sets.
 */
MAV_TYPE frame_type() const;
```

### GCS_MAVLINK_Plane Class

**Source**: `ArduPlane/GCS_MAVLink_Plane.h`, `ArduPlane/GCS_MAVLink_Plane.cpp`

The core MAVLink protocol implementation providing comprehensive message handling, telemetry streaming, and command processing for ArduPlane systems.

#### Class Definition

```cpp
/**
 * @brief ArduPlane MAVLink protocol handler
 * 
 * @details Implements the complete MAVLink 2.0 protocol for ArduPlane,
 *          handling telemetry streaming, command processing, parameter
 *          management, and mission upload/download operations.
 * 
 * @note Extends GCS_MAVLINK base class with plane-specific message
 *       handling and telemetry streaming capabilities
 */
class GCS_MAVLINK_Plane : public GCS_MAVLINK
{
public:
    using GCS_MAVLINK::GCS_MAVLINK;

protected:
    // Telemetry and status methods
    void send_attitude() const override;
    void send_attitude_target() override;
    void send_nav_controller_output() const override;
    void send_position_target_global_int() override;
    void send_aoa_ssa();
    void send_wind() const;
    void send_pid_tuning() override;
    
    // Command handling methods
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;
    MAV_RESULT handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;
    
    // Message processing
    void handle_message(const mavlink_message_t &msg) override;
    bool try_send_message(enum ap_message id) override;
    void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg) override;
    
    // Vehicle state methods
    uint8_t base_mode() const override;
    MAV_STATE vehicle_system_status() const override;
    uint64_t capabilities() const override;

private:
    // Specialized command handlers
    MAV_RESULT handle_command_int_do_reposition(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_DO_CHANGE_SPEED(const mavlink_command_int_t &packet);
    MAV_RESULT handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet);
    MAV_RESULT handle_command_DO_VTOL_TRANSITION(const mavlink_command_int_t &packet);
    
    // Target handling methods
    void handle_set_position_target_global_int(const mavlink_message_t &msg);
    void handle_set_attitude_target(const mavlink_message_t &msg);
    void handle_landing_target(const mavlink_landing_target_t &packet, uint32_t timestamp_ms);
};
```

## Telemetry Streaming API

### Real-Time Data Streams

The GCS interface provides configurable telemetry streaming with adaptive rate control based on link capacity and message priority.

#### Stream Configuration

```mermaid
graph LR
    subgraph "Telemetry Streams"
        A[Critical Stream<br/>10-50Hz]
        B[Navigation Stream<br/>5-10Hz] 
        C[Status Stream<br/>1-5Hz]
        D[Extended Stream<br/>0.5-2Hz]
    end
    
    subgraph "Message Categories"
        E[ATTITUDE<br/>GLOBAL_POSITION_INT<br/>VFR_HUD]
        F[NAV_CONTROLLER_OUTPUT<br/>POSITION_TARGET_GLOBAL_INT<br/>GPS_RAW_INT]
        G[SYS_STATUS<br/>BATTERY_STATUS<br/>RADIO_STATUS]
        H[PARAM_VALUE<br/>MISSION_ITEM<br/>TERRAIN_REPORT]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
```

#### Attitude Telemetry

```cpp
/**
 * @brief Sends vehicle attitude information via MAVLink
 * 
 * @details Transmits current roll, pitch, yaw angles and angular rates
 *          from the AHRS system with optional pitch trim compensation
 *          and quadplane view switching for VTOL aircraft.
 * 
 * @note Called at high rate (10-50Hz) for real-time attitude display
 * @note Pitch trim can be optionally removed via GCS_REMOVE_TRIM_PITCH flight option
 */
void send_attitude() const;
```

**Message Content:**
- **Roll/Pitch/Yaw**: Current attitude in radians with AHRS precision
- **Angular Rates**: Body-frame rotation rates from gyroscope integration
- **Timestamp**: System uptime in milliseconds for synchronization
- **VTOL Support**: Automatic view switching for quadplane operations

#### Navigation Controller Output

```cpp
/**
 * @brief Transmits navigation controller status and targets
 * 
 * @details Reports current navigation targets, errors, and controller
 *          outputs for waypoint following, loiter operations, and
 *          precision landing approaches.
 * 
 * @note Not transmitted in MANUAL mode as navigation is disabled
 * @note Supports both fixed-wing and quadplane navigation displays
 */
void send_nav_controller_output() const;
```

**Navigation Parameters:**
- **Roll/Pitch Targets**: Desired attitude commands in centidegrees
- **Bearing Information**: Target bearing and navigation bearing
- **Distance/Altitude Errors**: Cross-track and altitude deviation
- **Airspeed Error**: Speed tracking performance (legacy units)

#### Position Target Reporting

```cpp
/**
 * @brief Sends current navigation target position
 * 
 * @details Reports the next waypoint or guided mode target position
 *          in global coordinates with altitude reference frame
 *          information for ground station display.
 * 
 * @note Only active when not in MANUAL mode
 * @note Altitude reported in absolute reference frame
 */
void send_position_target_global_int();
```

### Sensor-Specific Telemetry

#### Wind Information

```cpp
/**
 * @brief Transmits estimated wind speed and direction
 * 
 * @details Reports wind velocity estimation from the AHRS wind
 *          estimation algorithm, providing both speed and direction
 *          in ground-relative coordinates.
 * 
 * @note Essential for flight planning and energy management
 * @note Used by ground stations for tactical flight displays
 */
void send_wind() const;
```

#### Angle of Attack and Sideslip

```cpp
/**
 * @brief Sends angle of attack and sideslip angle measurements
 * 
 * @details Transmits aerodynamic angle measurements when available
 *          from specialized sensors or AHRS estimation algorithms
 *          for advanced flight analysis and tuning.
 * 
 * @note High-precision timestamp using microsecond resolution
 * @note Used for aerodynamic analysis and performance optimization
 */
void send_aoa_ssa();
```

## Command Processing API

### Command Interface Overview

The command processing system handles MAVLink command messages with comprehensive validation, execution, and acknowledgment patterns.

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant MAV as GCS_MAVLINK_Plane
    participant CMD as Command Handler
    participant PLANE as Vehicle System
    
    GCS->>MAV: COMMAND_INT Message
    MAV->>MAV: Message Validation
    MAV->>CMD: Route to Specific Handler
    CMD->>PLANE: Execute Vehicle Command
    PLANE->>CMD: Return Execution Status
    CMD->>MAV: Generate MAV_RESULT
    MAV->>GCS: COMMAND_ACK Response
    
    Note over CMD,PLANE: Command-specific validation<br/>and safety checks applied
```

### Core Command Handlers

#### Flight Mode Commands

```cpp
/**
 * @brief Processes flight mode change commands
 * 
 * @param packet MAVLink command parameters
 * @param msg Original message for context
 * @return MAV_RESULT Command execution result
 * 
 * @details Handles various navigation and flight mode commands including
 *          AUTO mission start, RTL activation, LOITER engagement, and
 *          TAKEOFF sequences with comprehensive mode transition validation.
 * 
 * @note Mode changes include safety checks and current state validation
 * @warning Invalid mode transitions return MAV_RESULT_FAILED
 */
MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg);
```

**Supported Commands:**
- **MAV_CMD_MISSION_START**: Initiate autonomous mission execution
- **MAV_CMD_NAV_RETURN_TO_LAUNCH**: Activate return-to-launch mode
- **MAV_CMD_NAV_LOITER_UNLIM**: Enter unlimited loiter mode
- **MAV_CMD_NAV_TAKEOFF**: Execute autonomous takeoff sequence
- **MAV_CMD_DO_GO_AROUND**: Abort landing and execute go-around
- **MAV_CMD_DO_LAND_START**: Jump to landing sequence in mission

#### Vehicle Positioning Commands

```cpp
/**
 * @brief Handles vehicle repositioning commands in guided mode
 * 
 * @param packet Command parameters with target location
 * @return MAV_RESULT Acceptance or rejection status
 * 
 * @details Processes MAV_CMD_DO_REPOSITION for guided flight to specified
 *          locations with altitude, speed, and heading constraints.
 *          Includes comprehensive coordinate validation and safety checks.
 * 
 * @note Only accepted when vehicle is in GUIDED mode
 * @note Coordinates validated against reasonable geographic bounds
 */
MAV_RESULT handle_command_int_do_reposition(const mavlink_command_int_t &packet);
```

#### Speed and Altitude Control

```cpp
/**
 * @brief Processes dynamic speed change commands
 * 
 * @param packet Speed command parameters
 * @return MAV_RESULT Command acceptance status
 * 
 * @details Handles MAV_CMD_DO_CHANGE_SPEED for dynamic airspeed or
 *          groundspeed changes during autonomous flight operations.
 *          Validates speed limits and flight mode compatibility.
 * 
 * @note Rejected in manual and training modes
 * @note Supports both airspeed and groundspeed control types
 */
MAV_RESULT handle_command_DO_CHANGE_SPEED(const mavlink_command_int_t &packet);
```

### VTOL-Specific Commands

For quadplane-enabled aircraft, additional VTOL command handlers provide transition control and motor testing capabilities.

#### VTOL Transition Control

```cpp
/**
 * @brief Handles VTOL transition commands for quadplane aircraft
 * 
 * @param packet Transition command parameters
 * @return MAV_RESULT Command execution result
 * 
 * @details Processes MAV_CMD_DO_VTOL_TRANSITION for switching between
 *          fixed-wing and multirotor flight modes on VTOL aircraft.
 *          Includes transition state validation and safety monitoring.
 * 
 * @note Only available on quadplane-enabled builds
 * @note Validates current flight state before allowing transitions
 */
MAV_RESULT handle_command_DO_VTOL_TRANSITION(const mavlink_command_int_t &packet);
```

#### Motor Testing

```cpp
/**
 * @brief Executes motor test sequences for VTOL aircraft
 * 
 * @param packet Motor test parameters
 * @return MAV_RESULT Test execution status
 * 
 * @details Handles MAV_CMD_DO_MOTOR_TEST for individual motor testing
 *          during ground operations and system validation procedures.
 *          Includes comprehensive safety interlocks and test limitations.
 * 
 * @note Requires vehicle to be disarmed for safety
 * @note Limited test duration and power levels enforced
 */
MAV_RESULT handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet);
```

## Parameter Management API

### Parameter Access Interface

The parameter system provides remote access to over 1000 configuration parameters with comprehensive validation, range checking, and persistent storage.

#### Parameter Categories

| Category | Count | Description | Access Level |
|----------|-------|-------------|-------------|
| **Flight Control** | 200+ | PID gains, control limits, mixing | Advanced |
| **Navigation** | 150+ | Waypoint behavior, loiter settings | Standard |
| **Safety Systems** | 100+ | Failsafe thresholds, geofence | Critical |
| **Sensor Configuration** | 200+ | Calibration, filtering, health | Standard |
| **Communication** | 50+ | Telemetry rates, protocols | Basic |
| **Mission Planning** | 75+ | Auto modes, landing sequences | Standard |

#### Parameter Validation

```cpp
/**
 * @brief Validates parameter changes before storage
 * 
 * @details All parameter modifications undergo comprehensive validation
 *          including range checking, dependency verification, and
 *          safety constraint enforcement before persistent storage.
 * 
 * @note Invalid parameters rejected with detailed error reporting
 * @note Some parameters require vehicle disarming for modification
 */
```

**Validation Levels:**
- **Range Validation**: Numeric bounds checking against defined minimums and maximums
- **Dependency Checking**: Cross-parameter consistency validation
- **Safety Constraints**: Critical parameter protection during flight operations
- **Type Validation**: Data type and format verification

### Parameter Synchronization

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station  
    participant PAR as Parameter System
    participant VAL as Validator
    participant STOR as Storage Manager
    
    GCS->>PAR: PARAM_SET Request
    PAR->>VAL: Validate New Value
    VAL->>VAL: Range & Safety Check
    
    alt Valid Parameter
        VAL->>STOR: Store to EEPROM
        STOR->>PAR: Confirm Storage
        PAR->>GCS: PARAM_VALUE Response
    else Invalid Parameter  
        VAL->>PAR: Reject Change
        PAR->>GCS: PARAM_VALUE (unchanged)
    end
    
    Note over PAR,STOR: Parameters persist across<br/>power cycles with CRC validation
```

## Mission Interface API

### Mission Upload/Download

The mission interface provides comprehensive support for complex flight plan management with waypoint validation, conditional logic, and mission state persistence.

#### Mission Message Processing

```cpp
/**
 * @brief Handles mission item upload and validation
 * 
 * @details Processes MISSION_ITEM_INT messages for waypoint upload,
 *          rally point configuration, and geofence boundary definition.
 *          Includes comprehensive coordinate validation and mission logic checking.
 * 
 * @note Supports up to 1000+ waypoints with persistent storage
 * @note Mission items validated for coordinate bounds and command compatibility
 */
void handle_mission_item_int(const mavlink_message_t &msg);
```

#### Mission State Management

```cpp
/**
 * @brief Updates current mission item during execution
 * 
 * @param mission Mission manager instance
 * @param msg MAVLink message containing new current item
 * 
 * @details Handles MISSION_SET_CURRENT for jump operations and
 *          mission restart functionality during autonomous flight.
 *          Validates mission index bounds and item accessibility.
 * 
 * @note Mission changes logged for flight analysis
 * @note Invalid indices rejected with appropriate error responses
 */
void handle_mission_set_current(AP_Mission &mission, const mavlink_message_t &msg);
```

### Mission Execution Control

#### Guided Mode Integration

```cpp
/**
 * @brief Processes guided mode requests from mission items
 * 
 * @param cmd Mission command with target location
 * @return bool Request acceptance status
 * 
 * @details Handles transition from autonomous mission execution to
 *          guided mode flight with external target specification.
 *          Validates command parameters and flight mode compatibility.
 * 
 * @note Seamless transition between AUTO and GUIDED modes
 * @note Target validation ensures safe guided flight operations  
 */
bool handle_guided_request(AP_Mission::Mission_Command &cmd);
```

#### Altitude Change Requests

```cpp
/**
 * @brief Handles dynamic altitude changes during mission execution
 * 
 * @param location Target location with new altitude
 * 
 * @details Processes altitude modification requests for active waypoints,
 *          supporting both absolute and terrain-relative altitude references.
 *          Includes terrain following and obstacle avoidance integration.
 * 
 * @note Supports terrain-relative and absolute altitude frames
 * @note Altitude changes affect subsequent waypoint navigation
 */
void handle_change_alt_request(Location &location);
```

## Communication Protocols

### MAVLink 2.0 Implementation

The GCS interface implements complete MAVLink 2.0 protocol support with message signing, routing, and backward compatibility.

#### Protocol Features

| Feature | Implementation | Security Level |
|---------|---------------|----------------|
| **Message Signing** | HMAC-SHA256 authentication | High |
| **Protocol Version** | MAVLink 2.0 with v1.0 fallback | Standard |
| **Message Routing** | Multi-channel support | Medium |
| **Flow Control** | Adaptive rate limiting | Standard |

#### Connection Management

```mermaid
stateDiagram-v2
    [*] --> Disconnected
    Disconnected --> Connecting: Link Established
    Connecting --> Connected: Heartbeat Received
    Connected --> Authenticated: Signing Enabled
    Connected --> Active: Commands Accepted
    Authenticated --> Active: Signature Valid
    Active --> Connected: Link Degraded
    Connected --> Disconnected: Heartbeat Timeout
    Authenticated --> Disconnected: Signature Failure
    Active --> Disconnected: Communication Lost
```

### Message Prioritization

The telemetry system implements intelligent message prioritization to optimize bandwidth usage and ensure critical information delivery.

#### Priority Levels

```cpp
/**
 * @brief Message priority classification for bandwidth management
 * 
 * @details Implements four-level priority system for optimal bandwidth
 *          utilization during communication link constraints or degradation.
 * 
 * Priority Levels:
 * - CRITICAL: Safety-critical messages (heartbeat, system status)
 * - HIGH: Navigation and attitude data (attitude, position)  
 * - NORMAL: Standard telemetry (battery, GPS, sensors)
 * - LOW: Diagnostic and debug information
 */
enum class MessagePriority {
    CRITICAL = 0,  // Always transmitted
    HIGH = 1,      // Transmitted unless severe bandwidth limits
    NORMAL = 2,    // Standard telemetry data
    LOW = 3        // Diagnostic and debug data
};
```

## Integration Patterns

### Typical GCS Interaction Workflow

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant LINK as Communication Link
    participant PLANE as ArduPlane GCS Interface
    participant VEHICLE as Vehicle Systems
    
    Note over GCS,VEHICLE: Connection Establishment
    GCS->>LINK: Request Connection
    LINK->>PLANE: Serial/UDP Link Active
    PLANE->>GCS: Heartbeat Message
    GCS->>PLANE: Parameter Request List
    PLANE->>GCS: Parameter Stream
    
    Note over GCS,VEHICLE: Mission Upload
    GCS->>PLANE: Mission Count
    PLANE->>GCS: Mission Request (item 0)
    GCS->>PLANE: Mission Item 0
    PLANE->>GCS: Mission Request (item 1)
    GCS->>PLANE: Mission Item 1
    PLANE->>GCS: Mission ACK
    
    Note over GCS,VEHICLE: Flight Operations
    loop Telemetry Streaming
        PLANE->>GCS: Attitude/Position/Status
        VEHICLE->>PLANE: Sensor Updates
    end
    
    GCS->>PLANE: Mode Change Command
    PLANE->>VEHICLE: Execute Mode Change
    VEHICLE->>PLANE: Mode Change Result
    PLANE->>GCS: Command Acknowledgment
    
    Note over GCS,VEHICLE: Emergency Procedures
    VEHICLE->>PLANE: Failsafe Triggered
    PLANE->>GCS: System Status (CRITICAL)
    PLANE->>VEHICLE: Execute Recovery Action
```

### Real-Time Performance Characteristics

| Operation Type | Typical Latency | Maximum Rate | Resource Usage |
|---------------|----------------|--------------|----------------|
| **Command Processing** | <10ms | 50 commands/sec | Low CPU |
| **Telemetry Streaming** | <50ms | 50Hz sustainable | Medium bandwidth |
| **Parameter Access** | <100ms | 10 ops/sec | Low impact |
| **Mission Upload** | 1-30 seconds | 1000+ waypoints | High memory |
| **Status Updates** | <25ms | 25Hz critical data | Medium CPU |

## Error Handling and Diagnostics

### Command Validation

All incoming commands undergo comprehensive validation before execution:

```cpp
/**
 * @brief Command validation result codes
 * 
 * @details Standardized MAVLink result codes for command acknowledgment
 *          providing detailed feedback on command acceptance and execution.
 */
typedef enum {
    MAV_RESULT_ACCEPTED = 0,        // Command accepted and executed
    MAV_RESULT_TEMPORARILY_REJECTED = 1,  // Command temporarily rejected
    MAV_RESULT_DENIED = 2,          // Command denied (invalid parameters)
    MAV_RESULT_UNSUPPORTED = 3,     // Command not supported
    MAV_RESULT_FAILED = 4,          // Command failed during execution
    MAV_RESULT_IN_PROGRESS = 5      // Command execution in progress
} MAV_RESULT;
```

### Communication Diagnostics

The interface provides comprehensive communication health monitoring:

- **Link Quality**: Signal strength and packet loss statistics
- **Message Statistics**: Transmission rates and error counts  
- **Bandwidth Utilization**: Adaptive rate control status
- **Protocol Errors**: Message parsing and validation failures

## Safety Considerations

### Command Authorization

Critical commands require appropriate authorization levels:

- **Flight Mode Changes**: Unrestricted when armed and in appropriate states
- **Emergency Commands**: Always accepted regardless of authorization level
- **Parameter Changes**: Some require disarmed state for safety
- **Mission Modifications**: Validated against current flight state

### Failsafe Integration

The GCS interface integrates with ArduPlane failsafe systems:

- **Communication Loss**: Automatic failsafe activation after timeout
- **Command Validation**: Invalid commands logged and rejected
- **State Monitoring**: Continuous vehicle state validation
- **Recovery Procedures**: Automatic recovery action execution

## Usage Examples

### Basic Telemetry Monitoring

```cpp
// Ground station receives continuous telemetry stream
// Attitude data at 10Hz
ATTITUDE: roll=-0.05, pitch=0.12, yaw=1.23, rates=[0.1, -0.02, 0.03]

// Position data at 5Hz  
GLOBAL_POSITION_INT: lat=123456789, lon=-987654321, alt=1500, rel_alt=100

// System status at 1Hz
SYS_STATUS: battery=14.2V, current=5.3A, remaining=85%
```

### Mission Upload Sequence

```cpp
// 1. Ground station initiates mission upload
MISSION_COUNT: count=5, target_system=1, target_component=1

// 2. ArduPlane requests mission items sequentially
MISSION_REQUEST: seq=0, target_system=255, target_component=190

// 3. Ground station sends waypoint data
MISSION_ITEM_INT: seq=0, command=NAV_WAYPOINT, lat=123456789, lng=-987654321

// 4. Mission upload completion
MISSION_ACK: target_system=255, type=MAV_MISSION_ACCEPTED
```

### Command Execution Example

```cpp
// Mode change command
COMMAND_INT: command=MAV_CMD_NAV_RETURN_TO_LAUNCH, target_system=1

// Command acknowledgment  
COMMAND_ACK: command=MAV_CMD_NAV_RETURN_TO_LAUNCH, result=MAV_RESULT_ACCEPTED

// Resulting mode change notification
HEARTBEAT: custom_mode=11 (RTL_MODE), system_status=MAV_STATE_ACTIVE
```

## Conclusion

The ArduPlane Ground Control Station interface provides a comprehensive, robust API for external system integration through standardized MAVLink protocols. The interface supports real-time telemetry streaming, complete parameter management, complex mission planning, and reliable command execution with appropriate safety validations and error handling.

**Key Capabilities:**
- **Complete MAVLink 2.0 Implementation**: Industry-standard protocol with signing support
- **Real-Time Performance**: Sub-10ms command processing with configurable telemetry rates
- **Comprehensive Parameter Access**: Remote configuration of 1000+ parameters with validation
- **Advanced Mission Support**: Complex flight plans with conditional logic and waypoint validation
- **Safety Integration**: Failsafe system integration with command authorization and validation
- **Multi-Platform Compatibility**: Support for diverse ground control station applications

This API enables sophisticated autonomous aircraft operations through reliable, high-performance ground control station integration suitable for commercial, research, and recreational applications.

**Source Files:**
- `ArduPlane/GCS_Plane.h` - Primary GCS interface definitions
- `ArduPlane/GCS_Plane.cpp` - Core GCS functionality implementation  
- `ArduPlane/GCS_MAVLink_Plane.h` - MAVLink protocol interface
- `ArduPlane/GCS_MAVLink_Plane.cpp` - Complete MAVLink message handling

**Related Documentation:**
- [ArduPlane Core API](Plane.md) - Main vehicle interface documentation
- [Parameter System](parameters.md) - Complete parameter reference
- [Flight Modes](flight_modes.md) - Flight mode interface documentation