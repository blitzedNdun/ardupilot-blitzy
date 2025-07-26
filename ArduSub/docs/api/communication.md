# ArduSub Communication Systems API Reference

## Overview

The ArduSub communication system provides comprehensive ground control station (GCS) integration and MAVLink protocol implementation specifically optimized for underwater vehicle operations. This API reference documents the complete communication architecture including the GCS_Sub class, MAVLink message handling, and submarine-specific protocol adaptations.

**Key Features:**
- Complete MAVLink 2.0 protocol implementation for underwater vehicles
- Specialized sensor status reporting for submarine operations
- Underwater-specific failsafe and emergency communication protocols
- Optimized telemetry streaming for low-bandwidth underwater links
- Integration with companion computers for advanced autonomous operations

## Architecture Overview

```mermaid
graph TB
    subgraph "ArduSub Communication Architecture"
        subgraph "Application Layer"
            A1[Sub Vehicle Controller]
            A2[Mode Management]
            A3[Sensor Systems]
            A4[Mission Planning]
        end
        
        subgraph "Communication Layer"
            B1[GCS_Sub Class]
            B2[GCS_MAVLINK_Sub Class]
            B3[Message Routing]
            B4[Command Processing]
        end
        
        subgraph "Protocol Layer"
            C1[MAVLink 2.0 Protocol]
            C2[Message Serialization]
            C3[Channel Management]
            C4[Flow Control]
        end
        
        subgraph "Transport Layer"
            D1[Serial UART]
            D2[USB Interface]
            D3[Ethernet/WiFi]
            D4[Radio Telemetry]
        end
        
        subgraph "External Systems"
            E1[Ground Control Station]
            E2[Companion Computer]
            E3[Mobile Apps]
            E4[ROV Control Console]
        end
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B1
    A4 --> B2
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> C4
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
    
    D1 --> E1
    D2 --> E2
    D3 --> E3
    D4 --> E4
```

---

## GCS_Sub Class API

The `GCS_Sub` class serves as the primary interface for ArduSub's ground control station communication, extending the base GCS class with submarine-specific functionality.

### Class Definition

```cpp
/**
 * @brief Ground Control Station interface for ArduSub vehicles
 * 
 * @details The GCS_Sub class provides the primary communication interface between
 *          ArduSub and ground control stations, implementing submarine-specific
 *          sensor reporting, status updates, and vehicle state management.
 *          
 *          This class handles vehicle initialization state, custom mode reporting,
 *          and underwater-specific sensor status flags including depth sensors,
 *          rangefinders, and terrain following capabilities.
 * 
 * @note Inherits from the base GCS class and works with GCS_MAVLINK_Sub backends
 * @warning Critical for maintaining communication link during dive operations
 */
class GCS_Sub : public GCS
```

### Public Methods

#### update_vehicle_sensor_status_flags()

```cpp
/**
 * @brief Updates MAVLink sensor status flags for submarine operations
 * 
 * @details This method configures the control_sensors_present, control_sensors_enabled,
 *          and control_sensors_health flags specific to underwater vehicle operations.
 *          It handles depth sensor reporting, terrain following status, and
 *          flight mode-dependent sensor configurations.
 *          
 *          Key submarine-specific adaptations:
 *          - Overrides ABSOLUTE_PRESSURE to report water pressure sensors only
 *          - Enables position/altitude control flags based on current flight mode
 *          - Integrates rangefinder status for underwater obstacle avoidance
 *          - Reports terrain database status for bottom-following operations
 * 
 * @note Called periodically to maintain accurate sensor status reporting
 * @warning Depth sensor failures will disable pressure-based altitude control
 * 
 * Mode-specific sensor enabling:
 * - ALT_HOLD, AUTO, GUIDED, CIRCLE, SURFACE, POSHOLD: Enable Z/XY position control
 * - All other modes: Disable advanced position control sensors
 */
void update_vehicle_sensor_status_flags() override;
```

**Implementation Details:**
- **Angular Rate Control**: Always present, enabled, and healthy for submarine stabilization
- **Attitude Stabilization**: Core capability for underwater vehicle control
- **Yaw Position Control**: Essential for submarine heading maintenance
- **Depth Sensor Integration**: Replaces barometric pressure with water pressure sensors
- **Terrain Following**: Optional capability based on terrain database availability
- **Rangefinder Support**: Enables laser/sonar position sensing when configured

#### custom_mode()

```cpp
/**
 * @brief Returns the current ArduSub flight mode as MAVLink custom mode
 * 
 * @details Provides the current submarine control mode as a 32-bit integer value
 *          that corresponds to the ArduSub Mode::Number enumeration. This enables
 *          ground control stations to display and understand the current operational
 *          mode of the underwater vehicle.
 * 
 * @return uint32_t Current flight mode number cast from Mode::Number enum
 * 
 * @note Ground control stations use this value to display mode-specific UI elements
 * @note Custom modes are ArduPilot-specific and require GCS knowledge of mode meanings
 * 
 * Available submarine modes:
 * - MANUAL: Direct pilot control without stabilization
 * - STABILIZE: Attitude stabilization with manual depth control
 * - ACRO: Acrobatic mode for advanced piloting
 * - ALT_HOLD: Automatic depth holding with manual horizontal control
 * - AUTO: Autonomous mission execution
 * - GUIDED: External computer control via MAVLink commands
 * - POSHOLD: Position and depth hold
 * - SURFACE: Automatic surface ascent mode
 * - CIRCLE: Circular pattern following
 */
uint32_t custom_mode() const override;
```

#### frame_type()

```cpp
/**
 * @brief Returns the MAVLink vehicle frame type for submarines
 * 
 * @details Identifies this vehicle as a submarine (MAV_TYPE_SUBMARINE) to ground
 *          control stations and companion computers. This classification enables
 *          GCS software to apply submarine-specific UI elements, parameter sets,
 *          and operational procedures.
 * 
 * @return MAV_TYPE Always returns MAV_TYPE_SUBMARINE for ArduSub vehicles
 * 
 * @note This value determines how ground control stations present the vehicle interface
 * @note Affects available mission commands and parameter categories in GCS software
 * 
 * Frame type implications:
 * - Enables underwater-specific mission planning tools
 * - Activates depth-based altitude displays instead of barometric altitude
 * - Provides submarine-specific parameter organization in ground stations
 * - Enables ROV-specific control interfaces and joystick mappings
 */
MAV_TYPE frame_type() const override;
```

#### vehicle_initialised()

```cpp
/**
 * @brief Reports ArduSub initialization completion status
 * 
 * @details Returns the current initialization state of the ArduSub vehicle,
 *          indicating whether all critical systems have completed their startup
 *          sequences and the vehicle is ready for operation.
 *          
 *          This status is used by ground control stations to determine when
 *          the vehicle can accept configuration changes, arming commands,
 *          and mission uploads.
 * 
 * @return bool True if vehicle initialization is complete, false during startup
 * 
 * @note Ground control stations may restrict certain operations until initialization completes
 * @warning Do not attempt to arm the vehicle until this returns true
 * 
 * Initialization dependencies:
 * - All sensor drivers loaded and calibrated
 * - Flight mode system initialized
 * - Motor configuration validated
 * - Parameter system loaded and validated
 * - Safety systems online and functional
 */
bool vehicle_initialised() const override;
```

### Protected Methods

#### min_loop_time_remaining_for_message_send_us()

```cpp
/**
 * @brief Returns minimum scheduler time required before sending MAVLink messages
 * 
 * @details Specifies the minimum amount of time (in microseconds) that must remain
 *          in the main scheduler loop before MAVLink message transmission is permitted.
 *          This ensures that critical flight control operations maintain priority
 *          over communication tasks.
 * 
 * @return uint16_t 250 microseconds minimum remaining loop time
 * 
 * @note Lower values allow more aggressive communication but may impact control performance
 * @warning Values below 200us may cause control loop timing violations underwater
 */
uint16_t min_loop_time_remaining_for_message_send_us() const override;
```

#### new_gcs_mavlink_backend()

```cpp
/**
 * @brief Creates new GCS_MAVLINK_Sub backend instance for communication channel
 * 
 * @details Factory method that instantiates submarine-specific MAVLink backend
 *          handlers for each active communication channel. Each backend manages
 *          protocol-specific message handling for its assigned UART interface.
 * 
 * @param uart Reference to HAL UART driver for this communication channel
 * @return GCS_MAVLINK_Sub* Pointer to newly created backend instance
 * 
 * @note Each active telemetry port gets its own backend instance
 * @warning Backend creation failure will disable communication on that channel
 */
GCS_MAVLINK_Sub *new_gcs_mavlink_backend(AP_HAL::UARTDriver &uart) override;
```

---

## GCS_MAVLINK_Sub Class API

The `GCS_MAVLINK_Sub` class implements the MAVLink protocol backend specifically for submarine operations, handling message processing, command execution, and telemetry streaming.

### Class Definition

```cpp
/**
 * @brief MAVLink protocol backend for ArduSub submarine operations
 * 
 * @details Implements submarine-specific MAVLink message handling, command processing,
 *          and telemetry streaming. This class manages the complete MAVLink protocol
 *          interface including message parsing, command validation, and response
 *          generation optimized for underwater vehicle operations.
 *          
 *          Key capabilities include underwater position control, depth-based navigation,
 *          specialized sensor telemetry, and safety-critical emergency procedures
 *          adapted for submarine environments.
 * 
 * @note Each communication channel (telemetry port) has its own backend instance
 * @warning Message handling failures can compromise vehicle safety and control
 */
class GCS_MAVLINK_Sub : public GCS_MAVLINK
```

### Message Processing Architecture

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant Backend as GCS_MAVLINK_Sub
    participant Router as Message Router
    participant Handler as Command Handler
    participant Vehicle as Sub Controller
    participant Response as Response Generator
    
    Note over GCS,Response: MAVLink Message Flow
    
    GCS->>Backend: MAVLink Message
    Backend->>Backend: Message Validation
    Backend->>Router: Route by Message ID
    
    alt Command Message
        Router->>Handler: Process Command
        Handler->>Vehicle: Execute Command
        Vehicle->>Handler: Return Result
        Handler->>Response: Generate ACK/NACK
    else Telemetry Request
        Router->>Vehicle: Request Data
        Vehicle->>Response: Provide Telemetry
    else Configuration Change
        Router->>Handler: Validate Parameters
        Handler->>Vehicle: Apply Changes
        Vehicle->>Response: Confirm Changes
    end
    
    Response->>Backend: Format Response
    Backend->>GCS: Send Response
    
    Note over GCS,Response: Continuous Telemetry Stream
    loop Telemetry Streaming
        Vehicle->>Backend: System State Update
        Backend->>Backend: Apply Rate Limiting
        Backend->>GCS: Stream Telemetry
    end
```

### Core Protocol Methods

#### handle_message()

```cpp
/**
 * @brief Main MAVLink message processing dispatcher for submarine operations
 * 
 * @details Central message handling method that processes incoming MAVLink messages
 *          and routes them to appropriate handlers. Implements submarine-specific
 *          message processing including manual control, RC overrides, attitude targets,
 *          and position commands optimized for underwater operations.
 * 
 * @param msg Incoming MAVLink message structure containing command and data
 * 
 * @note Processes messages at rates up to main loop frequency (typically 50-400Hz)
 * @warning Invalid messages are logged but do not affect vehicle operation
 * @warning Security: Only accepts control messages from authorized ground stations
 * 
 * Supported message types:
 * - MANUAL_CONTROL (69): Joystick/gamepad input for direct piloting
 * - RC_CHANNELS_OVERRIDE (70): RC channel override for backup control
 * - SET_ATTITUDE_TARGET (82): Attitude control with thrust commands
 * - SET_POSITION_TARGET_LOCAL_NED (84): Local position/velocity control
 * - SET_POSITION_TARGET_GLOBAL_INT (86): GPS-based position commands
 */
void handle_message(const mavlink_message_t &msg) override;
```

**Message Processing Details:**

**MANUAL_CONTROL Processing:**
- Accepts joystick input from authorized ground control stations only
- Transforms manual control axes to RC channel overrides
- Updates failsafe timer to prevent communication loss triggers
- Supports extended control axes for lights, cameras, and manipulators
- Validates control authority and pilot input ranges

**SET_ATTITUDE_TARGET Processing:**
- Converts quaternion attitude targets to submarine attitude control
- Translates thrust commands to depth rate control
- Supports attitude-only or combined attitude+thrust control modes
- Implements safety limits on attitude and climb rate commands

**SET_POSITION_TARGET_LOCAL_NED Processing:**
- Processes local coordinate system position/velocity commands
- Supports multiple coordinate frames (LOCAL_NED, BODY_NED, OFFSET_NED)
- Validates coordinate frame compatibility with current vehicle state
- Implements position, velocity, and acceleration control modes
- Handles yaw and yaw rate commands for submarine heading control

#### capabilities()

```cpp
/**
 * @brief Reports supported MAVLink protocol capabilities for submarine operations
 * 
 * @details Returns a bitmask of supported MAVLink protocol capabilities specific
 *          to submarine operations. This information enables ground control stations
 *          to determine which features and commands are available for use.
 * 
 * @return uint64_t Bitmask of supported MAV_PROTOCOL_CAPABILITY flags
 * 
 * @note Ground control stations use this to enable/disable UI features
 * @note Capabilities may vary based on hardware configuration and enabled features
 * 
 * Supported capabilities:
 * - MISSION_FLOAT: Floating-point precision mission commands
 * - MISSION_INT: Integer-based mission commands for improved precision
 * - SET_POSITION_TARGET_LOCAL_NED: Local coordinate position control
 * - SET_POSITION_TARGET_GLOBAL_INT: Global coordinate position control
 * - FLIGHT_TERMINATION: Emergency motor disarm capability
 * - TERRAIN: Terrain following and bottom-relative navigation (if enabled)
 * - SET_ATTITUDE_TARGET: Direct attitude and thrust control
 */
uint64_t capabilities() const override;
```

### Telemetry and Status Methods

#### send_nav_controller_output()

```cpp
/**
 * @brief Transmits navigation controller status for submarine operations
 * 
 * @details Sends current navigation controller outputs including attitude targets,
 *          waypoint bearing, distance to destination, and position errors. This
 *          telemetry is essential for monitoring autonomous navigation performance
 *          and diagnosing navigation issues during submarine missions.
 * 
 * @note Transmitted at configurable rate (typically 2-10Hz) based on telemetry settings
 * @note Critical for monitoring waypoint navigation and position hold performance
 * 
 * Transmitted data:
 * - Roll/Pitch/Yaw attitude targets in degrees
 * - Bearing to destination waypoint in degrees
 * - Distance to destination in meters (limited to UINT16_MAX)
 * - Vertical position error in meters
 * - Navigation status and error flags
 */
void send_nav_controller_output() const override;
```

#### send_scaled_pressure3()

```cpp
/**
 * @brief Transmits underwater temperature sensor data via pressure message
 * 
 * @details Repurposes the SCALED_PRESSURE3 MAVLink message to transmit water
 *          temperature data from external temperature sensors. This workaround
 *          enables ground control stations to display critical environmental
 *          data without requiring custom message types.
 * 
 * @note Only transmits when AP_TEMPERATURE_SENSOR is enabled and sensor data is valid
 * @note Temperature transmitted in centidegrees Celsius (value * 100)
 * @warning Pressure fields are set to zero as they're not used for temperature data
 * 
 * Transmitted data:
 * - Timestamp: System time in milliseconds
 * - Pressure absolute: 0 (unused)
 * - Pressure differential: 0 (unused)  
 * - Temperature: Water temperature in centidegrees Celsius
 * - Temperature differential: 0 (future use for differential sensors)
 */
void send_scaled_pressure3() override;
```

#### send_banner()

```cpp
/**
 * @brief Sends vehicle identification banner on connection establishment
 * 
 * @details Transmits submarine identification information when a ground control
 *          station connects, including vehicle type, firmware version, and
 *          motor frame configuration. This information helps operators verify
 *          the correct vehicle configuration and capabilities.
 * 
 * @note Called automatically when new GCS connections are established
 * @note Includes submarine-specific frame information from motor configuration
 * 
 * Banner information:
 * - Vehicle type: ArduSub submarine
 * - Firmware version and build information
 * - Motor frame configuration (vectored, standard, custom)
 * - Hardware platform and capabilities
 */
void send_banner() override;
```

#### send_pid_tuning()

```cpp
/**
 * @brief Transmits PID controller tuning data for submarine control loops
 * 
 * @details Sends real-time PID controller performance data for roll, pitch, yaw,
 *          and vertical position control. This telemetry is essential for tuning
 *          submarine control parameters and diagnosing stability issues.
 *          
 *          Transmission is controlled by the GCS_PID_MASK parameter, allowing
 *          operators to select which control axes to monitor.
 * 
 * @note Transmitted at high rate (typically 25-50Hz) when enabled
 * @note Essential for real-time control loop tuning and performance analysis
 * @warning High-rate PID telemetry can consume significant bandwidth
 * 
 * Available PID controllers:
 * - Bit 0: Roll rate controller (angular velocity control)
 * - Bit 1: Pitch rate controller (angular velocity control)  
 * - Bit 2: Yaw rate controller (angular velocity control)
 * - Bit 3: Vertical position controller (depth/altitude control)
 * 
 * Transmitted data per controller:
 * - Target setpoint value
 * - Current measured value (gyro rate or acceleration)
 * - Feed-forward component
 * - Proportional component
 * - Integral component
 * - Derivative component
 * - Slew rate limit status
 * - Derivative modification factor
 */
void send_pid_tuning() override;
```

### Command Handling Methods

#### handle_command_int_packet()

```cpp
/**
 * @brief Processes MAVLink command_int messages for submarine operations
 * 
 * @details Main command dispatcher that routes integer-based MAVLink commands
 *          to appropriate submarine-specific handlers. Supports navigation commands,
 *          motor testing, speed changes, and mission control adapted for underwater
 *          vehicle operations.
 * 
 * @param packet MAVLink command_int structure containing command ID and parameters
 * @param msg Original MAVLink message for additional context and validation
 * @return MAV_RESULT Command execution result (ACCEPTED, DENIED, FAILED, etc.)
 * 
 * @note Commands are validated for parameter ranges and operational context
 * @warning Failed commands may indicate safety violations or hardware issues
 * 
 * Supported submarine commands:
 * - MAV_CMD_CONDITION_YAW: Set target heading with rate and direction control
 * - MAV_CMD_DO_CHANGE_SPEED: Modify horizontal movement speed during missions
 * - MAV_CMD_DO_MOTOR_TEST: Individual motor/thruster testing for diagnostics
 * - MAV_CMD_DO_REPOSITION: Dynamic position updates during guided mode
 * - MAV_CMD_MISSION_START: Begin autonomous mission execution
 * - MAV_CMD_NAV_LOITER_UNLIM: Enter position hold mode at current location
 * - MAV_CMD_NAV_LAND: Surface ascent mode (submarine equivalent of landing)
 */
MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, 
                                     const mavlink_message_t &msg) override;
```

#### handle_MAV_CMD_CONDITION_YAW()

```cpp
/**
 * @brief Handles yaw/heading control commands for submarine operations
 * 
 * @details Processes heading control commands that set the submarine's target
 *          yaw angle, rotation rate, direction, and reference frame. This is
 *          essential for precise underwater navigation and station-keeping.
 * 
 * @param packet Command parameters containing yaw control settings
 * @return MAV_RESULT ACCEPTED if parameters valid, DENIED if invalid
 * 
 * @note Yaw commands are active in AUTO mode and guided operations
 * @warning Invalid heading commands may cause navigation failures
 * 
 * Parameter interpretation:
 * - param1: Target angle [0-360 degrees] - final heading setpoint
 * - param2: Angular rate [deg/s] - maximum rotation speed during turn
 * - param3: Direction [-1:CCW, +1:CW] - rotation direction preference
 * - param4: Reference [0:absolute, 1:relative] - angle reference frame
 * 
 * Validation rules:
 * - Target angle must be within 0-360 degree range
 * - Rotation rate must be positive (0 = use default rate)
 * - Direction must be -1, 0 (auto), or +1
 * - Reference must be 0 (absolute) or 1 (relative to current heading)
 */
MAV_RESULT handle_MAV_CMD_CONDITION_YAW(const mavlink_command_int_t &packet);
```

#### handle_MAV_CMD_DO_MOTOR_TEST()

```cpp
/**
 * @brief Handles individual motor/thruster testing commands
 * 
 * @details Processes motor test commands that allow ground control stations
 *          to test individual thrusters for diagnostic purposes. This is
 *          critical for verifying thruster functionality and motor mapping
 *          on submarine vehicles.
 * 
 * @param packet Command parameters for motor test configuration  
 * @return MAV_RESULT ACCEPTED if test executed, FAILED if test conditions not met
 * 
 * @warning Motor tests should only be performed in safe environments
 * @warning Vehicle must be disarmed or in specific test modes for safety
 * @note Essential for commissioning and troubleshooting thruster systems
 * 
 * Parameter interpretation:
 * - param1: Motor sequence number [1 to max motors] - which thruster to test
 * - param2: Throttle type [0:percentage, 1:PWM, 2:pilot_channel] - control method
 * - param3: Throttle value [range depends on param2] - test output level
 * - param4: Timeout [seconds] - maximum test duration for safety
 * 
 * Safety considerations:
 * - Tests timeout automatically to prevent runaway thrusters
 * - Vehicle attitude monitoring during test execution
 * - Emergency stop capability if vehicle moves unexpectedly
 * - Test results logged for analysis and troubleshooting
 */
MAV_RESULT handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet);
```

### Vehicle State Methods

#### base_mode()

```cpp
/**
 * @brief Returns MAVLink base mode flags for submarine operations
 * 
 * @details Calculates the current vehicle base mode flags that indicate
 *          the general operational state to ground control stations. These
 *          flags provide high-level status information about automation level,
 *          manual input availability, and safety state.
 * 
 * @return uint8_t Bitmask of MAV_MODE_FLAG values
 * 
 * @note Base mode provides general status; custom_mode() gives specific flight mode
 * @note Used by ground control stations for status displays and safety checks
 * 
 * Base mode flag interpretation:
 * - STABILIZE_ENABLED: Always set for submarine attitude stabilization
 * - GUIDED_ENABLED: Set in AUTO, GUIDED, CIRCLE, POSHOLD modes
 * - MANUAL_INPUT_ENABLED: Set when pilot can override (stick mixing available)
 * - SAFETY_ARMED: Set when motors are armed and ready for operation
 * - CUSTOM_MODE_ENABLED: Always set to indicate custom mode validity
 * 
 * Mode-specific behavior:
 * - Manual modes: Only STABILIZE and MANUAL_INPUT flags
 * - Autonomous modes: Add GUIDED flag for automated navigation
 * - All modes: CUSTOM_MODE flag enables ArduSub-specific mode identification
 */
uint8_t base_mode() const override;
```

#### vehicle_system_status()

```cpp
/**
 * @brief Returns overall submarine system status for MAVLink reporting
 * 
 * @details Evaluates the current submarine system state and returns the
 *          appropriate MAVLink system status. This provides ground control
 *          stations with critical information about vehicle readiness and
 *          operational status.
 * 
 * @return MAV_STATE Current system status based on vehicle condition
 * 
 * @note Status changes trigger GCS alerts and operational procedure changes
 * @warning CRITICAL status indicates immediate operator attention required
 * 
 * Status determination logic:
 * - MAV_STATE_CRITICAL: Any failsafe condition active (battery, sensors, communication)
 * - MAV_STATE_ACTIVE: Motors armed and vehicle operational
 * - MAV_STATE_BOOT: Vehicle still initializing systems
 * - MAV_STATE_STANDBY: Ready for operation but motors disarmed
 * 
 * Critical conditions include:
 * - Battery voltage below critical threshold
 * - Depth sensor failure during underwater operations
 * - GPS loss during surface operations
 * - Communication link degradation
 * - Motor/thruster failures affecting vehicle control
 */
MAV_STATE vehicle_system_status() const override;
```

### Altitude and Position Methods

#### vfr_hud_throttle()

```cpp
/**
 * @brief Returns current throttle percentage for VFR HUD display
 * 
 * @details Provides the current motor throttle setting as a percentage
 *          for display in ground control station HUD (Heads-Up Display)
 *          interfaces. For submarines, this represents the combined
 *          thruster output level.
 * 
 * @return int16_t Throttle percentage [0-100%]
 * 
 * @note Displayed in ground control station flight instruments
 * @note Represents overall propulsion system output level
 * 
 * Throttle interpretation:
 * - 0%: All thrusters at minimum output
 * - 50%: Neutral/hover throttle for depth maintenance
 * - 100%: Maximum forward/upward thrust output
 * - Negative values: Not used in submarine configuration
 */
int16_t vfr_hud_throttle() const override;
```

#### vfr_hud_alt()

```cpp
/**
 * @brief Returns current altitude for VFR HUD display (MSL depth for submarines)
 * 
 * @details Provides the current submarine depth/altitude relative to mean sea level
 *          for display in ground control station instruments. For underwater vehicles,
 *          this represents depth below surface rather than altitude above ground.
 * 
 * @return float Current depth/altitude in meters (negative values indicate underwater)
 * 
 * @note Ground control stations display this as depth when vehicle type is submarine
 * @note Uses mean sea level reference for consistency with surface operations
 * 
 * Depth reporting conventions:
 * - Positive values: Above water surface (surface operations)
 * - Zero: At water surface level
 * - Negative values: Below water surface (normal submarine operations)
 * - Accuracy depends on depth sensor calibration and water density
 */
float vfr_hud_alt() const override;
```

#### global_position_int_alt()

```cpp
/**
 * @brief Returns altitude in millimeters for global position reporting
 * 
 * @details Provides submarine altitude/depth relative to mean sea level
 *          with millimeter precision for high-accuracy position reporting.
 *          Used in GLOBAL_POSITION_INT MAVLink messages.
 * 
 * @return int32_t Altitude in millimeters (MSL reference)
 * 
 * @note Higher precision than VFR HUD altitude for navigation accuracy
 * @note Critical for precise underwater positioning and depth control
 */
int32_t global_position_int_alt() const override;
```

#### global_position_int_relative_alt()

```cpp
/**
 * @brief Returns relative altitude in millimeters for position reporting
 * 
 * @details Provides submarine depth relative to dive start point or surface
 *          reference with millimeter precision. This relative measurement
 *          is useful for mission planning and depth change monitoring.
 * 
 * @return int32_t Relative altitude in millimeters
 * 
 * @note Relative to initial dive point or surface reference
 * @note Used for depth change calculations and mission altitude references
 */
int32_t global_position_int_relative_alt() const override;
```

### High Latency Communication Support

#### high_latency_target_altitude()

```cpp
/**
 * @brief Returns target altitude for high-latency communication links
 * 
 * @details Provides the target depth/altitude for low-bandwidth communication
 *          systems where detailed telemetry is not feasible. Used for
 *          satellite communication or long-range radio systems.
 * 
 * @return int16_t Target altitude in meters
 * 
 * @note Only active in AUTO and GUIDED modes with active navigation targets
 * @note Includes position error compensation for accurate target reporting
 * @warning Limited precision for bandwidth conservation
 * 
 * @conditional Compiled only when HAL_HIGH_LATENCY2_ENABLED is defined
 */
int16_t high_latency_target_altitude() const override;
```

#### high_latency_tgt_heading()

```cpp
/**
 * @brief Returns target heading for high-latency communication
 * 
 * @details Provides current navigation target heading with reduced precision
 *          for bandwidth-constrained communication links. Essential for
 *          monitoring submarine navigation progress over satellite links.
 * 
 * @return uint8_t Target heading in degrees/2 [0-180 representing 0-360°]
 * 
 * @note Heading resolution reduced to 2-degree increments for bandwidth savings
 * @note Only reported during AUTO and GUIDED mode navigation
 * 
 * @conditional Compiled only when HAL_HIGH_LATENCY2_ENABLED is defined
 */
uint8_t high_latency_tgt_heading() const override;
```

### Safety and Emergency Methods

#### handle_flight_termination()

```cpp
/**
 * @brief Handles emergency flight termination commands
 * 
 * @details Processes emergency termination commands that immediately disarm
 *          the submarine's motors for safety purposes. This is a critical
 *          safety feature for emergency situations where immediate motor
 *          shutdown is required.
 * 
 * @param packet Command packet containing termination parameters
 * @return MAV_RESULT ACCEPTED if termination executed, FAILED otherwise
 * 
 * @warning This is an emergency procedure that immediately disarms motors
 * @warning Vehicle will lose power and may sink if underwater
 * @note Should only be used in genuine emergency situations
 * 
 * Termination behavior:
 * - param1 > 0.5: Execute immediate motor disarm
 * - param1 ≤ 0.5: Ignore termination request (safety check)
 * - Disarm method: TERMINATION (logged separately from normal disarm)
 * - No confirmation dialog - executes immediately for safety
 */
MAV_RESULT handle_flight_termination(const mavlink_command_int_t &packet) override;
```

---

## Safety-Critical Communication Patterns

### Failsafe Communication Protocol

```mermaid
stateDiagram-v2
    [*] --> Normal_Comms: Link Established
    
    Normal_Comms --> Link_Degraded: Signal Strength Low
    Normal_Comms --> Link_Lost: Heartbeat Timeout
    
    Link_Degraded --> Normal_Comms: Signal Recovered
    Link_Degraded --> Link_Lost: Complete Loss
    Link_Degraded --> Reduced_Rate: Adapt to Bandwidth
    
    Reduced_Rate --> Normal_Comms: Full Bandwidth Restored
    Reduced_Rate --> Link_Lost: Signal Lost
    
    Link_Lost --> Emergency_Surface: Underwater + No Link
    Link_Lost --> Position_Hold: Surface + No Link
    Link_Lost --> Normal_Comms: Link Restored
    
    Emergency_Surface --> [*]: Surface Reached
    Position_Hold --> Normal_Comms: Link Restored
    
    note right of Link_Degraded
        - Reduce telemetry rate
        - Prioritize critical messages
        - Increase heartbeat frequency
    end note
    
    note right of Emergency_Surface
        - Execute emergency ascent
        - Activate surface beacon
        - Preserve critical data logs
    end note
```

### Underwater Communication Constraints

**Key Safety Considerations:**

1. **Limited Communication Range**: Underwater radio signals are severely attenuated
   - **Depth Impact**: Communication range decreases exponentially with depth
   - **Frequency Constraints**: Higher frequencies blocked by water, lower frequencies have limited bandwidth
   - **Tether Dependence**: Many ROV operations rely on physical tether for reliable communication

2. **High Latency Operations**: Surface relay systems introduce communication delays
   - **Satellite Links**: Can introduce 500ms+ round-trip delays for command acknowledgment
   - **Acoustic Modems**: Very low bandwidth (typically <1000 bits/second) for long-range underwater communication
   - **Emergency Protocols**: Vehicle must operate autonomously during communication blackouts

3. **Environmental Interference**: Underwater electromagnetic environment affects communication
   - **Water Conductivity**: Salt water provides electrical grounding that affects radio propagation
   - **Thermal Layers**: Temperature variations can create communication dead zones
   - **Metal Structures**: Shipwrecks and infrastructure create RF shadows and reflections

### Emergency Communication Procedures

**Critical Communication Protocols:**

```cpp
/**
 * @brief Emergency communication sequence for submarine operations
 * 
 * @details When primary communication is lost underwater, ArduSub implements
 *          a cascading emergency protocol to ensure vehicle and operator safety:
 * 
 * Phase 1: Link Degradation Response (0-30 seconds)
 * - Reduce telemetry rate to conserve bandwidth
 * - Increase heartbeat message frequency
 * - Switch to high-priority message queue only
 * - Attempt to re-establish communication on alternate channels
 * 
 * Phase 2: Communication Loss Response (30-60 seconds)  
 * - Activate emergency ascent if underwater and depth > 10m
 * - Begin surfacing at controlled rate (0.5-2.0 m/s)
 * - Continuously attempt communication re-establishment
 * - Log all critical system state information
 * 
 * Phase 3: Extended Loss Response (>60 seconds)
 * - Complete emergency surface procedure
 * - Activate emergency beacon/locator if available
 * - Enter low-power survival mode to preserve battery
 * - Maintain position at surface for recovery operations
 * 
 * @warning These procedures execute automatically and cannot be overridden
 * @note Communication loss timing is configurable via FS_GCS_TIMEOUT parameter
 */
```

---

## MAVLink Message Flow Diagrams

### Mission Execution Communication

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant ArduSub as ArduSub Flight Controller
    participant Motors as Motor Controller
    participant Sensors as Sensor Suite
    
    Note over GCS,Sensors: Mission Upload and Execution
    
    GCS->>ArduSub: MISSION_COUNT (Upload mission)
    ArduSub->>GCS: MISSION_REQUEST (Request waypoint 0)
    GCS->>ArduSub: MISSION_ITEM_INT (Send waypoint)
    ArduSub->>GCS: MISSION_REQUEST (Request next)
    
    loop For each waypoint
        GCS->>ArduSub: MISSION_ITEM_INT
        ArduSub->>GCS: MISSION_REQUEST (next)
    end
    
    ArduSub->>GCS: MISSION_ACK (Upload complete)
    
    Note over GCS,Sensors: Mission Execution
    
    GCS->>ArduSub: COMMAND_INT (MAV_CMD_MISSION_START)
    ArduSub->>ArduSub: Switch to AUTO mode
    ArduSub->>GCS: COMMAND_ACK (Mission started)
    
    loop Mission execution
        ArduSub->>Sensors: Read navigation sensors
        Sensors->>ArduSub: Position/Attitude data
        ArduSub->>Motors: Calculate motor outputs
        ArduSub->>GCS: MISSION_CURRENT (Current waypoint)
        ArduSub->>GCS: NAV_CONTROLLER_OUTPUT (Navigation status)
        ArduSub->>GCS: GLOBAL_POSITION_INT (Current position)
    end
    
    ArduSub->>GCS: MISSION_CURRENT (Mission complete)
    ArduSub->>GCS: STATUSTEXT (Mission completed)
```

### Emergency Procedures Communication

```mermaid
sequenceDiagram
    participant ArduSub as ArduSub Flight Controller
    participant GCS as Ground Control Station
    participant Safety as Safety Systems
    participant Motors as Motor Controller
    
    Note over ArduSub,Motors: Emergency Situation Detection
    
    ArduSub->>Safety: Monitor system health
    Safety->>Safety: Detect critical failure
    Safety->>ArduSub: Trigger emergency response
    
    alt Battery Critical Emergency
        ArduSub->>GCS: SYS_STATUS (Battery critical)
        ArduSub->>GCS: STATUSTEXT (Emergency ascent)
        ArduSub->>ArduSub: Switch to SURFACE mode
        ArduSub->>Motors: Execute emergency ascent
        
    else Communication Loss
        ArduSub->>ArduSub: GCS heartbeat timeout
        ArduSub->>ArduSub: Activate failsafe protocol
        ArduSub->>Motors: Emergency surface ascent
        Note over ArduSub: No GCS communication possible
        
    else Depth Sensor Failure
        ArduSub->>GCS: SYS_STATUS (Sensor failure)
        ArduSub->>GCS: STATUSTEXT (Depth sensor fail)
        ArduSub->>ArduSub: Switch to manual depth control
        ArduSub->>GCS: Request immediate pilot takeover
        
    else Flight Termination Command
        GCS->>ArduSub: COMMAND_INT (MAV_CMD_DO_FLIGHTTERMINATION)
        ArduSub->>Motors: Immediate disarm
        ArduSub->>GCS: COMMAND_ACK (Termination executed)
        ArduSub->>Safety: Log termination event
    end
    
    Note over ArduSub,Motors: Post-Emergency Recovery
    
    ArduSub->>GCS: System status updates
    ArduSub->>GCS: Error code and recovery options
    GCS->>ArduSub: Recovery commands (if communication restored)
```

---

## Performance Characteristics

### Communication Performance Metrics

| Parameter | Typical Value | Range | Notes |
|-----------|--------------|-------|-------|
| **Message Processing Rate** | 50-400 Hz | 10-1000 Hz | Limited by main loop frequency |
| **Telemetry Stream Rate** | 4 Hz default | 0.1-50 Hz | Configurable per message type |
| **Command Response Time** | <10 ms | 1-50 ms | Depends on command complexity |
| **Channel Bandwidth Usage** | 5000 bits/sec | 1200-115200 bits/sec | Hardware dependent |
| **Message Queue Depth** | 16 messages | 8-64 messages | Per-channel buffering |
| **Heartbeat Interval** | 1 Hz | 0.5-10 Hz | GCS connection monitoring |

### Memory and Resource Usage

| Resource | Typical Usage | Maximum | Impact |
|----------|---------------|---------|---------|
| **RAM per Channel** | 2-4 KB | 8 KB | Message buffers and state |
| **Flash Memory** | 50-80 KB | 120 KB | Protocol implementation |
| **CPU Usage** | 2-5% | 15% | Message processing overhead |
| **UART Buffer Size** | 512 bytes | 2048 bytes | Hardware flow control |

---

## Integration Examples

### Basic Telemetry Setup

```cpp
// Example GCS initialization and telemetry configuration
void setup_gcs_communication() {
    // Initialize GCS system with submarine-specific parameters
    gcs().set_dataflash(&logger);
    
    // Configure telemetry rates for submarine operations
    // Reduced rates for underwater communication constraints
    gcs().set_stream_rate(STREAM_HEARTBEAT, 1.0f);      // 1 Hz heartbeat
    gcs().set_stream_rate(STREAM_ATTITUDE, 10.0f);      // 10 Hz attitude
    gcs().set_stream_rate(STREAM_POSITION, 5.0f);       // 5 Hz position
    gcs().set_stream_rate(STREAM_RC_CHANNELS, 2.0f);    // 2 Hz RC inputs
    gcs().set_stream_rate(STREAM_SENSORS, 2.0f);        // 2 Hz sensors
    
    // Enable submarine-specific telemetry
    gcs().set_stream_rate(STREAM_NAMED_FLOAT, 1.0f);    // ROV-specific data
}
```

### Custom Command Handler Integration

```cpp
// Example custom command integration for submarine operations
MAV_RESULT handle_custom_submarine_command(const mavlink_command_int_t &packet) {
    switch(packet.command) {
        case MAV_CMD_USER_1: // Custom lights control
            if (packet.param1 >= 0 && packet.param1 <= 100) {
                // Set light brightness (0-100%)
                SRV_Channels::set_output_norm(SRV_Channel::k_lights1, 
                                              packet.param1 / 100.0f);
                return MAV_RESULT_ACCEPTED;
            }
            return MAV_RESULT_DENIED;
            
        case MAV_CMD_USER_2: // Custom camera tilt
            if (packet.param1 >= -90 && packet.param1 <= 90) {
                // Set camera tilt angle (-90 to +90 degrees)
                float tilt_norm = packet.param1 / 90.0f;
                SRV_Channels::set_output_norm(SRV_Channel::k_mount_tilt, tilt_norm);
                return MAV_RESULT_ACCEPTED;
            }
            return MAV_RESULT_DENIED;
            
        default:
            return MAV_RESULT_UNSUPPORTED;
    }
}
```

---

## Troubleshooting Guide

### Common Communication Issues

**Problem: No MAVLink communication with ground station**
- **Symptoms**: Ground station shows "No Heartbeat" or connection timeout
- **Diagnosis**: Check SERIAL parameters, baud rate matching, physical connections
- **Solution**: Verify SERIAL1_PROTOCOL=2 (MAVLink2), matching baud rates, cable integrity

**Problem: High communication latency underwater**
- **Symptoms**: Delayed command responses, choppy telemetry updates
- **Diagnosis**: Check signal strength, communication range, interference sources
- **Solution**: Reduce telemetry rates, use tethered connection, implement relay systems

**Problem: Frequent communication dropouts**
- **Symptoms**: Intermittent connection loss, failsafe activations
- **Diagnosis**: Environmental interference, power issues, antenna problems
- **Solution**: Improve antenna positioning, check power supply stability, relocate ground station

### Debug Communication Flow

```cpp
// Enable communication debugging
void enable_communication_debug() {
    // Enable MAVLink message logging
    logger.Write_Message("Starting MAVLink debug");
    
    // Monitor message rates
    gcs().setup_message_interval_reporting();
    
    // Enable protocol debugging
    #if DEBUG_ENABLED
    gcs().set_debug_level(GCS_DEBUG_VERBOSE);
    #endif
    
    // Log communication statistics
    gcs().log_communication_stats(true);
}
```

---

## See Also

- [ArduSub Core API Reference](core.md) - Core vehicle systems and initialization
- [ArduSub Mission Planning API](missions.md) - Autonomous mission execution systems  
- [ArduSub Sensor API](sensors.md) - Sensor integration and health monitoring
- [MAVLink Protocol Documentation](https://mavlink.io/) - Complete protocol specification
- [ArduPilot GCS Integration Guide](https://ardupilot.org/dev/docs/mavlink-basics.html) - Integration examples and tutorials

---

**Document Information:**
- **Created**: Based on ArduSub GCS_Sub.h, GCS_Sub.cpp, GCS_MAVLink_Sub.h, GCS_MAVLink_Sub.cpp
- **API Version**: ArduPilot 4.5+
- **Last Updated**: Current with latest ArduSub communication implementation
- **Maintainer**: ArduPilot Development Team