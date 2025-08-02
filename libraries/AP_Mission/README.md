# AP_Mission Library

## Overview

The AP_Mission library provides comprehensive mission planning and execution capabilities for ArduPilot autonomous vehicle control systems. This library manages the storage, validation, and execution of complex mission commands across all supported vehicle types including planes, multirotors, helicopters, rovers, boats, and submarines.

The mission system enables autonomous operations through three primary command types:
- **Navigation Commands**: Define vehicle movement and waypoint navigation (e.g., WAYPOINT, LOITER, LAND)
- **Do Commands**: Execute immediate actions during mission execution (e.g., camera control, servo commands)
- **Conditional Commands**: Implement logic-based mission flow control (e.g., delays, distance conditions)

**Key Features:**
- Support for up to 32,766 mission commands with persistent storage
- Complex mission logic including conditional commands and jump operations
- Real-time mission execution with 10Hz+ update rates
- MAVLink integration for ground control station mission management
- Robust storage with EEPROM/SD card persistence and corruption recovery
- Mission change detection for advanced path planning integration
- Comprehensive safety validation and error handling

**Source:** Primary implementation in `libraries/AP_Mission/AP_Mission.h` and `libraries/AP_Mission/AP_Mission.cpp`

## Architecture

The AP_Mission library implements a state-driven architecture for reliable mission execution with comprehensive error handling and recovery mechanisms.

### Core Architecture Diagram

```mermaid
graph TB
    subgraph "AP_Mission Core Architecture"
        subgraph "Mission Management Layer"
            A[Mission State Machine<br/>STOPPED/RUNNING/COMPLETE]
            B[Command Validation<br/>Parameter & Safety Checks]
            C[Jump Tracking<br/>Loop Detection & Counting]
        end
        
        subgraph "Command Processing Layer"
            D[Navigation Commands<br/>Waypoint, Loiter, Land]
            E[Do Commands<br/>Camera, Servo, Relay]
            F[Conditional Commands<br/>Delay, Distance, Yaw]
        end
        
        subgraph "Storage Management Layer"
            G[StorageManager Interface<br/>EEPROM/Flash Access]
            H[Mission Persistence<br/>Command Serialization]
            I[Version Management<br/>Schema Migration]
        end
        
        subgraph "Integration Layer"
            J[MAVLink Protocol<br/>GCS Communication]
            K[Vehicle Interface<br/>Command Execution]
            L[Change Detection<br/>Path Planning Support]
        end
    end
    
    A --> D
    A --> E
    A --> F
    
    B --> G
    C --> H
    D --> I
    
    G --> J
    H --> K
    I --> L
    
    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style C fill:#e8f5e8
    style D fill:#fff3e0
```

### Mission Execution State Machine

```mermaid
stateDiagram-v2
    [*] --> STOPPED: System Initialize
    
    STOPPED --> RUNNING: start() or start_or_resume()
    STOPPED --> STOPPED: stop() - No effect
    
    RUNNING --> RUNNING: update() - Normal execution
    RUNNING --> COMPLETE: Final command reached
    RUNNING --> STOPPED: stop() - Pause execution
    
    COMPLETE --> RUNNING: start() - Restart from beginning
    COMPLETE --> COMPLETE: update() - No effect
    
    note right of RUNNING
        Mission execution with:
        - Navigation command processing
        - Do command execution
        - Jump command handling
        - Failsafe validation
    end note
    
    note right of COMPLETE
        Mission completion triggers:
        - Mission complete callback
        - Final command execution
        - State cleanup
    end note
```

**Source:** State machine implementation in `libraries/AP_Mission/AP_Mission.cpp:109-191`

## Key Components

### Mission Command Structure

The `Mission_Command` structure provides a unified interface for all mission command types with efficient storage optimization.

```cpp
struct Mission_Command {
    uint16_t index;             // Command position in mission list
    uint16_t id;                // MAVLink command ID (MAV_CMD_*)
    uint16_t p1;                // General purpose parameter 1
    Content content;            // Command-specific data union
    uint8_t type_specific_bits; // Additional storage for specialized commands
};
```

**Command Content Union**: Provides type-safe access to command-specific parameters through a unified `Content` union supporting:
- Location-based commands (waypoints with lat/lon/alt)
- Action commands (servo, relay, camera control)
- Conditional commands (delays, distance triggers)
- Specialized commands (jump, scripting, gimbal control)

**Source:** Command structure definition in `libraries/AP_Mission/AP_Mission.h:409-438`

### Storage Management System

The mission storage system provides persistent, fault-tolerant storage with automatic corruption recovery.

**Storage Architecture:**
- **Primary Storage**: EEPROM/Flash memory with 15-byte command encoding
- **Backup Storage**: Optional SD card storage for extended mission capacity
- **Version Control**: Schema versioning with automatic migration support
- **Corruption Protection**: CRC validation and dual-block redundancy

**Storage Layout:**
```
Mission Storage Structure:
┌─────────────────┬──────────────┬─────────────────┐
│ Header (4 bytes)│ Command Block│ Command Block N │
│ Version + Magic │ 15 bytes     │ 15 bytes        │
├─────────────────┼──────────────┼─────────────────┤
│ 0x65AE version  │ Index 0      │ Index N         │
│ Magic number    │ Home position│ Mission command │
└─────────────────┴──────────────┴─────────────────┘
```

**Memory Management:**
- Maximum commands: `(_storage.size()-4) / AP_MISSION_EEPROM_COMMAND_SIZE`
- Command size: 15 bytes per command (AP_MISSION_EEPROM_COMMAND_SIZE)
- Version header: 4 bytes (AP_MISSION_EEPROM_VERSION)

**Source:** Storage implementation in `libraries/AP_Mission/AP_Mission.cpp:813-863`

### Jump Command Processing

Mission jump commands enable complex mission logic with loop counting and infinite repeat capabilities.

**Jump Command Features:**
- **Target Validation**: Ensures jump targets are valid mission indices
- **Loop Counting**: Tracks execution count to prevent infinite loops
- **Jump Tracking Array**: Supports up to 15-100 simultaneous jump commands (memory dependent)
- **Safety Limits**: Maximum 32,767 jump executions per command

**Jump Tracking Structure:**
```cpp
struct jump_tracking_struct {
    uint16_t index;           // Index of do-jump command in mission
    int16_t num_times_run;    // Number of times this jump has executed
} _jump_tracking[AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS];
```

**Jump Execution Logic:**
1. Validate target index within mission bounds
2. Check if jump limit reached (prevent infinite loops)
3. Update jump tracking counter
4. Set mission index to target command
5. Continue normal command processing

**Source:** Jump handling implementation in `libraries/AP_Mission/AP_Mission.cpp:854-860`

### Command Type Categories

The mission system processes three distinct command categories with specialized handling:

#### Navigation Commands
Navigation commands control vehicle movement and define the primary mission path.

| Command Type | MAV_CMD ID | Function | Parameters |
|-------------|------------|----------|------------|
| WAYPOINT | 16 | Navigate to location | lat, lon, alt, acceptance radius |
| LOITER_UNLIM | 17 | Loiter indefinitely | lat, lon, alt, radius |
| LOITER_TURNS | 18 | Loiter for N turns | lat, lon, alt, radius, turns |
| LOITER_TIME | 19 | Loiter for time | lat, lon, alt, radius, time_s |
| RETURN_TO_LAUNCH | 20 | Return to home position | - |
| LAND | 21 | Land at location | lat, lon, abort_alt, land_dir |
| TAKEOFF | 22 | Takeoff to altitude | pitch, yaw, lat, lon, alt |
| DELAY | 93 | Navigation delay | time_s, hour, minute, second |

#### Do Commands
Do commands execute immediate actions without affecting the navigation path.

| Command Type | MAV_CMD ID | Function | Parameters |
|-------------|------------|----------|------------|
| SET_SERVO | 183 | Set servo position | channel, pwm |
| SET_RELAY | 181 | Set relay state | relay_num, state |
| SET_CAM_TRIGG_DIST | 206 | Camera trigger distance | distance, trigger |
| DO_JUMP | 177 | Jump to mission item | target_index, repeat_count |
| GIMBAL_MANAGER_PITCHYAW | 1000 | Control gimbal | pitch, yaw, pitch_rate, yaw_rate |
| AUX_FUNCTION | 217 | Trigger RC function | function_id, switch_pos |

#### Conditional Commands
Conditional commands implement logic-based mission flow control.

| Command Type | MAV_CMD ID | Function | Parameters |
|-------------|------------|----------|------------|
| CONDITION_DELAY | 112 | Wait for time | time_s |
| CONDITION_DISTANCE | 114 | Wait for distance | distance_m |
| CONDITION_YAW | 115 | Wait for yaw angle | angle, turn_rate, direction, relative |

**Source:** Command type validation in `libraries/AP_Mission/AP_Mission.h:557-558`

## Integration Guide

### Basic Usage Pattern

```cpp
// Mission initialization and setup
void Vehicle::init_mission()
{
    // Initialize mission with callback functions
    mission.init();
    
    // Set mission restart behavior
    mission.set_force_resume(false); // Use MIS_RESTART parameter
    
    // Start mission execution
    if (mission.num_commands() > 1) {
        mission.start_or_resume();
    }
}

// Main loop integration (10Hz minimum)
void Vehicle::update_mission()
{
    if (mission.state() == AP_Mission::MISSION_RUNNING) {
        mission.update(); // Process current commands
    }
}

// Command execution callbacks
bool Vehicle::mission_start_cmd(const AP_Mission::Mission_Command& cmd)
{
    switch (cmd.id) {
        case MAV_CMD_NAV_WAYPOINT:
            return start_nav_waypoint(cmd);
        case MAV_CMD_DO_SET_SERVO:
            return start_do_servo(cmd);
        default:
            return false;
    }
}

bool Vehicle::mission_verify_cmd(const AP_Mission::Mission_Command& cmd)
{
    switch (cmd.id) {
        case MAV_CMD_NAV_WAYPOINT:
            return verify_nav_waypoint(cmd);
        default:
            return true; // Do commands complete immediately
    }
}

void Vehicle::mission_complete()
{
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission Complete");
    // Handle mission completion (RTL, disarm, etc.)
}
```

### Vehicle Integration Requirements

**Mandatory Callback Functions:**
All vehicles must implement three callback functions for mission integration:

1. **Command Start Function** (`mission_cmd_fn_t`): Initiates execution of a new mission command
2. **Command Verify Function** (`mission_cmd_fn_t`): Checks if current command is complete
3. **Mission Complete Function** (`mission_complete_fn_t`): Handles mission completion

**Integration Points:**
- **Main Loop**: Call `mission.update()` at 10Hz minimum for timely command processing
- **Mode Changes**: Integration with AUTO flight mode for mission execution
- **Failsafe Handling**: Mission abort and recovery in emergency situations
- **Parameter System**: Mission options accessible through ground control stations

**Source:** Vehicle integration example in `libraries/AP_Mission/AP_Mission.h:441-467`

### MAVLink Protocol Integration

The mission system provides complete MAVLink protocol support for ground control station integration.

**Mission Upload/Download Protocol:**
```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant MP as MAVLink Parser
    participant MS as Mission System
    participant ST as Storage
    
    Note over GCS,ST: Mission Upload Process
    GCS->>MP: MISSION_COUNT (total items)
    MP->>MS: Set mission size
    MS->>ST: Prepare storage space
    
    loop For each mission item
        GCS->>MP: MISSION_ITEM_INT
        MP->>MS: mavlink_int_to_mission_cmd()
        MS->>MS: Validate command
        MS->>ST: write_cmd_to_storage()
        MS->>MP: MISSION_ACK
        MP->>GCS: Acknowledgment
    end
    
    Note over GCS,ST: Mission Download Process
    GCS->>MP: MISSION_REQUEST_LIST
    MP->>MS: mission_cmd_to_mavlink_int()
    
    loop For each stored command
        MS->>ST: read_cmd_from_storage()
        MS->>MP: Format MAVLink message
        MP->>GCS: MISSION_ITEM_INT
    end
```

**MAVLink Command Conversion:**
- **Upload**: `mavlink_int_to_mission_cmd()` converts MAVLink messages to internal format
- **Download**: `mission_cmd_to_mavlink_int()` converts internal commands to MAVLink
- **Validation**: Parameter range checking and command type validation
- **Error Handling**: Comprehensive error reporting via MAV_MISSION_RESULT

**Source:** MAVLink integration in `libraries/AP_Mission/AP_Mission.h:646-652`

### Advanced Path Planning Integration

The mission system supports advanced path planning through the change detection subsystem.

**Change Detection API:**
```cpp
#include "AP_Mission_ChangeDetector.h"

AP_Mission_ChangeDetector change_detector;

// Check for mission changes affecting path planning
void PathPlanner::update()
{
    if (change_detector.check_for_mission_change()) {
        // Mission changed - recalculate splines/curves
        recalculate_path();
    }
}
```

**Change Detection Features:**
- **Multi-Command Monitoring**: Tracks changes in next 3 navigation commands
- **Real-time Updates**: Immediate notification of mission modifications
- **Path Planning Support**: Enables S-curve and spline trajectory optimization
- **Performance Optimized**: Minimal overhead change detection

**Source:** Change detection implementation in `libraries/AP_Mission/AP_Mission_ChangeDetector.h:26-28`

## Configuration Parameters

### Mission Control Parameters

The AP_Mission library provides three user-configurable parameters for mission behavior control:

#### MIS_TOTAL (Mission Total Commands)
- **Type**: AP_Int16 (16-bit integer)
- **Range**: 0 to 32,766 commands
- **Default**: 0 (no mission loaded)
- **Access**: Read-only (automatically managed)
- **Function**: Tracks the total number of mission commands loaded from ground control station

**Usage Notes:**
- Automatically updated during mission upload/download
- Includes index 0 (home position) in the count
- Used for mission validation and storage management
- **Safety Consideration**: Manual modification can corrupt mission state

#### MIS_RESTART (Mission Restart Behavior)
- **Type**: AP_Int8 (8-bit integer)  
- **Values**: 
  - 0 = Resume Mission (continue from last executed command)
  - 1 = Restart Mission (begin from first command)
- **Default**: 0 (Resume Mission)
- **Access**: User configurable
- **Function**: Controls mission starting point when entering AUTO mode

**Operational Behavior:**
- **Resume Mode (0)**: Mission continues from last active navigation command
- **Restart Mode (1)**: Mission always begins from command index 1
- **Override**: `set_force_resume()` can temporarily override this setting
- **Safety Consideration**: Resume mode may cause unexpected behavior if mission was modified

#### MIS_OPTIONS (Mission Options Bitmask)
- **Type**: AP_Int16 (16-bit integer)
- **Format**: Bitmask (multiple options can be combined)
- **Default**: 0 (no special options enabled)
- **Access**: User configurable
- **Function**: Controls advanced mission behavior options

**Bitmask Values:**
| Bit | Option | Function | Vehicle Support |
|-----|--------|----------|----------------|
| 0 | Clear Mission on Reboot | Automatically clear mission on system startup | All vehicles |
| 1 | Use Distance to Land on Battery Failsafe | Calculate shortest path to landing during battery failsafe | Plane, Copter |
| 2 | Continue After Land | Continue mission after landing if next command is takeoff | All vehicles |
| 3 | Don't Zero Counter | Preserve jump counters on mission completion | All vehicles |

**Configuration Examples:**
```cpp
// Enable mission clearing on reboot
mission._options.set(1);  // Bit 0 = Clear on Boot

// Enable continue after land + distance calculation
mission._options.set(6);  // Bits 1 and 2 = Distance calc + Continue after land

// Check if option is enabled
if (mission.option_is_set(AP_Mission::Option::CLEAR_ON_BOOT)) {
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission will clear on next reboot");
}
```

**Source:** Parameter definitions in `libraries/AP_Mission/AP_Mission.cpp:22-50`

### Storage Configuration

**Maximum Mission Commands:**
The maximum number of mission commands depends on available storage:
```cpp
// Calculate maximum commands based on storage size
uint16_t max_commands = (_storage.size() - 4) / AP_MISSION_EEPROM_COMMAND_SIZE;

// Typical storage allocations:
// - Internal EEPROM: ~512 commands (8KB storage)
// - SD Card storage: ~16,000+ commands (256KB+ allocation)
```

**Storage Options:**
- **Internal Storage**: Always available, limited capacity
- **SD Card Storage**: Optional expansion via `BRD_SD_MISSION` parameter
- **Format Version**: Automatic schema migration on firmware updates

**Source:** Storage configuration in `libraries/AP_Mission/AP_Mission.cpp:81-88`

## Safety Considerations

### Mission Validation Framework

The AP_Mission library implements comprehensive validation to ensure safe mission execution across all operational scenarios.

#### Pre-Mission Validation

**Command Structure Validation:**
```cpp
// Parameter sanity checking prevents dangerous values
static MAV_MISSION_RESULT sanity_check_params(const mavlink_mission_item_int_t& packet)
{
    // Check for NaN and infinite values in critical parameters
    if (!isfinite(packet.param1) || !isfinite(packet.param2) || 
        !isfinite(packet.param3) || !isfinite(packet.param4)) {
        return MAV_MISSION_ERROR;
    }
    
    // Validate coordinate ranges
    if (packet.x < -90e7 || packet.x > 90e7) {  // Latitude bounds
        return MAV_MISSION_ERROR;
    }
    if (packet.y < -180e7 || packet.y > 180e7) { // Longitude bounds
        return MAV_MISSION_ERROR;
    }
    
    return MAV_MISSION_ACCEPTED;
}
```

**Mission Integrity Checks:**
- **Storage Validation**: EEPROM version checking and corruption detection
- **Index Validation**: Command indices within storage bounds
- **Jump Validation**: Target validation and infinite loop prevention
- **Command Type Validation**: Supported command verification

#### Runtime Safety Mechanisms

**Jump Command Safety:**
The mission system implements multiple layers of protection against infinite loops and stack overflow:

```cpp
// Jump tracking prevents infinite loops
struct jump_tracking_struct {
    uint16_t index;           // Command index being tracked
    int16_t num_times_run;    // Execution counter
} _jump_tracking[AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS];

// Safety limits
#define AP_MISSION_JUMP_TIMES_MAX 32767  // Maximum jump executions
#define AP_MISSION_JUMP_REPEAT_FOREVER -1 // Infinite repeat indicator

// Jump execution validation
if (jump_cmd.content.jump.num_times != AP_MISSION_JUMP_REPEAT_FOREVER) {
    if (times_run >= jump_cmd.content.jump.num_times) {
        // Jump limit reached - continue to next command
        return get_next_cmd(cmd.index + 1, cmd, increment_jump_num_times_if_found);
    }
}
```

**Critical Safety Features:**
- **Armed State Protection**: Mission clearing disabled during armed operation
- **Storage Corruption Recovery**: Automatic fallback to default parameters
- **Command Validation**: Real-time parameter range checking
- **Failsafe Integration**: Emergency mission abort capabilities

#### Landing Sequence Safety

**Precision Landing Support:**
```cpp
// Find safe landing sequences with validation
uint16_t get_landing_sequence_start(const Location &current_loc)
{
    // Search for DO_LAND_START markers
    // Validate landing approach parameters
    // Calculate distance and feasibility
    // Return safest landing option
}

// Emergency landing with path optimization
bool jump_to_abort_landing_sequence(const Location &current_loc)
{
    // Find nearest abort landing sequence
    // Validate approach corridor
    // Ensure adequate altitude for approach
    // Execute immediate transition
}
```

**Landing Safety Features:**
- **Multiple Landing Options**: Primary and abort landing sequences
- **Distance Calculation**: Optimal path selection for emergency situations
- **Terrain Validation**: Integration with terrain databases
- **Approach Validation**: Safe landing corridor verification

**Source:** Safety implementations in `libraries/AP_Mission/AP_Mission.cpp:662-683`

### Error Handling and Recovery

**Storage Error Recovery:**
```cpp
void check_eeprom_version()
{
    uint16_t version;
    _storage.read_block(&version, 0, sizeof(version));
    
    if (version != AP_MISSION_EEPROM_VERSION) {
        // Version mismatch - clear mission for safety
        clear();
        // Write new version header
        _storage.write_block(0, &version_header, 4);
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission storage reset");
    }
}
```

**Command Execution Error Handling:**
- **Invalid Command Recovery**: Skip malformed commands with logging
- **Callback Failure Handling**: Graceful degradation on execution failure
- **State Consistency**: Automatic state recovery on unexpected errors
- **Mission Abort**: Safe termination with vehicle-specific procedures

**Source:** Error handling in `libraries/AP_Mission/AP_Mission.cpp:862-863`

### Critical Safety Warnings

⚠️ **CRITICAL SAFETY CONSIDERATIONS**

1. **Mission Validation Required**: Always validate missions before autonomous execution
2. **Emergency Procedures**: Maintain manual override capability during mission execution  
3. **Storage Integrity**: Regular verification of mission storage integrity recommended
4. **Jump Command Limits**: Avoid complex jump logic that may cause unpredictable behavior
5. **Landing Sequences**: Ensure adequate abort landing options for emergency situations
6. **Parameter Ranges**: Verify all mission parameters within safe operational limits

**Regulatory Compliance**: Mission planning must comply with local aviation regulations and safety requirements.

## Usage Examples

### Basic Mission Creation and Execution

```cpp
#include "AP_Mission.h"
#include <GCS_MAVLink/GCS.h>

// Mission callback implementations
bool vehicle_start_cmd(const AP_Mission::Mission_Command& cmd) {
    switch (cmd.id) {
        case MAV_CMD_NAV_WAYPOINT:
            return start_waypoint_navigation(cmd);
        case MAV_CMD_DO_SET_SERVO:
            return execute_servo_command(cmd);
        default:
            return false;
    }
}

bool vehicle_verify_cmd(const AP_Mission::Mission_Command& cmd) {
    switch (cmd.id) {
        case MAV_CMD_NAV_WAYPOINT:
            return check_waypoint_reached(cmd);
        default:
            return true; // Do commands complete immediately
    }
}

void vehicle_mission_complete() {
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission Complete - Returning to Launch");
    set_mode(Mode::RTL);
}

// Mission initialization
AP_Mission mission(vehicle_start_cmd, vehicle_verify_cmd, vehicle_mission_complete);

void setup() {
    // Initialize mission system
    mission.init();
    
    // Configure mission behavior
    mission._restart.set(0);  // Resume mission on restart
    mission._options.set(0);  // Default options
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission system initialized");
}

void loop() {
    // Update mission at 10Hz minimum
    if (mode == Mode::AUTO && mission.state() == AP_Mission::MISSION_RUNNING) {
        mission.update();
    }
}
```

### Manual Mission Creation

```cpp
// Create waypoint mission programmatically
void create_test_mission() {
    // Clear any existing mission
    mission.clear();
    
    // Create waypoint command
    AP_Mission::Mission_Command cmd = {};
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.content.location.lat = -35.363261f * 1.0e7f;  // Latitude in 1E7 format
    cmd.content.location.lng = 149.165230f * 1.0e7f;  // Longitude in 1E7 format
    cmd.content.location.alt = 100 * 100;             // Altitude in cm
    cmd.content.location.relative_alt = true;
    cmd.p1 = 0;  // Hold time in seconds
    
    // Add command to mission
    if (mission.add_cmd(cmd)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Added waypoint at index %d", cmd.index);
    }
    
    // Create landing command
    cmd = {};
    cmd.id = MAV_CMD_NAV_LAND;
    cmd.content.location.lat = -35.363261f * 1.0e7f;
    cmd.content.location.lng = 149.165230f * 1.0e7f;
    cmd.content.location.alt = 0;
    cmd.content.location.relative_alt = true;
    
    if (mission.add_cmd(cmd)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Added landing command at index %d", cmd.index);
    }
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Test mission created with %d commands", 
                  mission.num_commands());
}
```

### Advanced Mission Features

```cpp
// Mission with conditional logic and camera control
void create_survey_mission() {
    AP_Mission::Mission_Command cmd = {};
    
    // Takeoff command
    cmd.id = MAV_CMD_NAV_TAKEOFF;
    cmd.content.location.alt = 50 * 100;  // 50m altitude
    cmd.content.location.relative_alt = true;
    cmd.p1 = 0;  // Minimum pitch
    mission.add_cmd(cmd);
    
    // Start camera recording
    cmd = {};
    cmd.id = MAV_CMD_VIDEO_START_CAPTURE;
    cmd.content.video_start_capture.video_stream_id = 0;
    mission.add_cmd(cmd);
    
    // Survey waypoints with camera trigger distance
    for (int i = 0; i < 4; i++) {
        // Set camera trigger distance
        cmd = {};
        cmd.id = MAV_CMD_DO_SET_CAM_TRIGG_DIST;
        cmd.content.cam_trigg_dist.meters = 25.0f;  // Trigger every 25m
        cmd.content.cam_trigg_dist.trigger = 0;
        mission.add_cmd(cmd);
        
        // Survey waypoint
        cmd = {};
        cmd.id = MAV_CMD_NAV_WAYPOINT;
        cmd.content.location.lat = (-35.363261f + i * 0.001f) * 1.0e7f;
        cmd.content.location.lng = 149.165230f * 1.0e7f;
        cmd.content.location.alt = 50 * 100;
        cmd.content.location.relative_alt = true;
        mission.add_cmd(cmd);
    }
    
    // Stop camera recording
    cmd = {};
    cmd.id = MAV_CMD_VIDEO_STOP_CAPTURE;
    cmd.content.video_stop_capture.video_stream_id = 0;
    mission.add_cmd(cmd);
    
    // Return to launch
    cmd = {};
    cmd.id = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    mission.add_cmd(cmd);
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Survey mission created with %d commands",
                  mission.num_commands());
}

// Mission monitoring and status reporting
void monitor_mission_progress() {
    if (mission.state() == AP_Mission::MISSION_RUNNING) {
        const AP_Mission::Mission_Command& current_cmd = mission.get_current_nav_cmd();
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Executing command %d: %s", 
                      current_cmd.index, current_cmd.type());
        
        // Check for mission completion
        uint16_t total_commands = mission.num_commands();
        uint16_t current_index = mission.get_current_nav_index();
        float progress = (float)current_index / total_commands * 100.0f;
        
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission Progress: %.1f%% (%d/%d)",
                      progress, current_index, total_commands);
    }
}
```

### Error Handling and Recovery

```cpp
// Robust mission execution with error handling
void safe_mission_execution() {
    // Validate mission before starting
    if (!mission.present()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "No mission loaded");
        return;
    }
    
    // Check for critical mission requirements
    if (!mission.starts_with_takeoff_cmd() && !hal.util->get_soft_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission does not start with takeoff");
    }
    
    // Start mission with error handling
    try {
        mission.start_or_resume();
        
        if (mission.state() == AP_Mission::MISSION_RUNNING) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission started successfully");
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Failed to start mission");
            handle_mission_failure();
        }
    } catch (...) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Mission startup exception");
        emergency_mission_abort();
    }
}

// Mission failsafe handling
void handle_mission_failure() {
    // Stop current mission
    mission.stop();
    
    // Check for emergency landing sequence
    if (mission.jump_to_abort_landing_sequence()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Switched to abort landing sequence");
        mission.resume();
    } else {
        // No abort sequence available - immediate RTL
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Emergency RTL - No abort sequence");
        set_mode(Mode::RTL);
    }
}

// Mission storage validation
bool validate_mission_storage() {
    // Check storage integrity
    if (!mission.get_semaphore().take(100)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Failed to acquire mission semaphore");
        return false;
    }
    
    bool storage_valid = true;
    
    // Validate each stored command
    for (uint16_t i = 0; i < mission.num_commands(); i++) {
        AP_Mission::Mission_Command cmd;
        if (!mission.read_cmd_from_storage(i, cmd)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Command %d read failure", i);
            storage_valid = false;
            break;
        }
        
        // Validate command parameters
        if (cmd.id == 0 && i > 0) {  // Invalid command ID (except home)
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Invalid command ID at index %d", i);
            storage_valid = false;
            break;
        }
    }
    
    mission.get_semaphore().give();
    
    if (!storage_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Mission storage corrupted - clearing");
        mission.clear();
    }
    
    return storage_valid;
}
```

## Testing Procedures

### Unit Testing Framework

The AP_Mission library includes comprehensive unit tests to validate core functionality and ensure reliability across different scenarios.

**Test Structure:**
```cpp
#include <AP_gtest.h>
#include "AP_Mission.h"

class AP_Mission_Test : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize mission with test callbacks
        mission = new AP_Mission(test_start_cmd, test_verify_cmd, test_complete);
        mission->init();
    }
    
    void TearDown() override {
        delete mission;
    }
    
    static bool test_start_cmd(const AP_Mission::Mission_Command& cmd) {
        return true;  // Always successful for testing
    }
    
    static bool test_verify_cmd(const AP_Mission::Mission_Command& cmd) {
        return true;  // Commands complete immediately
    }
    
    static void test_complete() {
        completion_called = true;
    }
    
    AP_Mission* mission;
    static bool completion_called;
};

bool AP_Mission_Test::completion_called = false;
```

**Core Functionality Tests:**
```cpp
TEST_F(AP_Mission_Test, BasicMissionExecution) {
    // Test basic mission start/stop/complete cycle
    EXPECT_EQ(mission->state(), AP_Mission::MISSION_STOPPED);
    
    // Add test waypoint
    AP_Mission::Mission_Command cmd = {};
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.content.location.lat = -35.363261f * 1.0e7f;
    cmd.content.location.lng = 149.165230f * 1.0e7f;
    cmd.content.location.alt = 100 * 100;
    
    EXPECT_TRUE(mission->add_cmd(cmd));
    EXPECT_EQ(mission->num_commands(), 2); // Home + waypoint
    
    // Start and verify mission execution
    mission->start();
    EXPECT_EQ(mission->state(), AP_Mission::MISSION_RUNNING);
    
    // Complete mission
    mission->update();  // Process current command
    EXPECT_TRUE(completion_called);
}

TEST_F(AP_Mission_Test, JumpCommandHandling) {
    // Create mission with jump loop
    AP_Mission::Mission_Command waypoint = {};
    waypoint.id = MAV_CMD_NAV_WAYPOINT;
    waypoint.content.location.lat = -35.363261f * 1.0e7f;
    waypoint.content.location.lng = 149.165230f * 1.0e7f;
    waypoint.content.location.alt = 100 * 100;
    mission->add_cmd(waypoint);
    
    AP_Mission::Mission_Command jump = {};
    jump.id = MAV_CMD_DO_JUMP;
    jump.content.jump.target = 1;      // Jump to first waypoint
    jump.content.jump.num_times = 3;   // Repeat 3 times
    mission->add_cmd(jump);
    
    // Verify jump execution
    mission->start();
    
    // Execute jump multiple times
    for (int i = 0; i < 3; i++) {
        mission->update();
        EXPECT_EQ(mission->get_current_nav_index(), 1);
    }
    
    // After 3 jumps, should proceed past jump command
    mission->update();
    EXPECT_NE(mission->get_current_nav_index(), 1);
}

TEST_F(AP_Mission_Test, StorageValidation) {
    // Test storage corruption detection
    AP_Mission::Mission_Command cmd = {};
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.content.location.lat = -35.363261f * 1.0e7f;
    cmd.content.location.lng = 149.165230f * 1.0e7f;
    
    // Add and verify storage
    EXPECT_TRUE(mission->add_cmd(cmd));
    
    AP_Mission::Mission_Command read_cmd;
    EXPECT_TRUE(mission->read_cmd_from_storage(cmd.index, read_cmd));
    EXPECT_EQ(read_cmd.id, cmd.id);
    EXPECT_EQ(read_cmd.content.location.lat, cmd.content.location.lat);
}
```

### Software-in-the-Loop (SITL) Testing

**Mission SITL Test Suite:**
```bash
# Run ArduCopter mission tests
cd Tools/autotest
python autotest.py --vehicle=ArduCopter --test=Mission

# Specific mission test cases
python autotest.py --vehicle=ArduCopter --test=MissionTest.test_mission_jump
python autotest.py --vehicle=ArduCopter --test=MissionTest.test_mission_landing_sequence
python autotest.py --vehicle=ArduCopter --test=MissionTest.test_mission_storage_failure
```

**SITL Mission Test Examples:**
```python
# Python SITL mission test
def test_complex_mission(self):
    """Test complex mission with multiple command types"""
    self.start_subtest("Upload complex mission")
    
    # Create mission with various command types
    mission_items = [
        # Takeoff
        self.mavlink_mission_item(
            seq=1, command=mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            param1=0, param2=0, param3=0, param4=0,
            x=0, y=0, z=50
        ),
        # Waypoint with camera trigger
        self.mavlink_mission_item(
            seq=2, command=mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            param1=0, param2=0, param3=0, param4=0,
            x=-35.363261*1e7, y=149.165230*1e7, z=50
        ),
        # Camera trigger distance
        self.mavlink_mission_item(
            seq=3, command=mavutil.mavlink.MAV_CMD_DO_SET_CAM_TRIGG_DIST,
            param1=25, param2=0, param3=1, param4=0,
            x=0, y=0, z=0
        ),
        # Return to launch
        self.mavlink_mission_item(
            seq=4, command=mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            param1=0, param2=0, param3=0, param4=0,
            x=0, y=0, z=0
        )
    ]
    
    # Upload mission
    self.upload_mission(mission_items)
    self.progress("Mission uploaded successfully")
    
    # Start mission and verify execution
    self.change_mode('AUTO')
    self.wait_mission_complete()
    
    self.progress("Complex mission test completed successfully")
```

### Hardware-in-the-Loop (HIL) Testing

**HIL Mission Validation:**
```cpp
// HIL mission stress test
void hil_mission_stress_test() {
    // Create large mission to test storage limits
    mission.clear();
    
    const int NUM_WAYPOINTS = 100;
    for (int i = 0; i < NUM_WAYPOINTS; i++) {
        AP_Mission::Mission_Command cmd = {};
        cmd.id = MAV_CMD_NAV_WAYPOINT;
        cmd.content.location.lat = (-35.363261f + i * 0.0001f) * 1.0e7f;
        cmd.content.location.lng = (149.165230f + i * 0.0001f) * 1.0e7f;
        cmd.content.location.alt = (50 + i) * 100;
        cmd.content.location.relative_alt = true;
        
        if (!mission.add_cmd(cmd)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Failed to add command %d", i);
            break;
        }
    }
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Stress test: %d commands loaded", 
                  mission.num_commands());
    
    // Test rapid mission execution
    mission.start();
    uint32_t start_time = AP_HAL::millis();
    
    while (mission.state() == AP_Mission::MISSION_RUNNING && 
           AP_HAL::millis() - start_time < 300000) {  // 5 minute timeout
        mission.update();
        hal.scheduler->delay(10);  // 100Hz update rate
    }
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission completed in %d seconds",
                  (AP_HAL::millis() - start_time) / 1000);
}
```

### Performance Benchmarking

**Mission Update Performance Test:**
```cpp
void benchmark_mission_performance() {
    // Create test mission
    setup_benchmark_mission();
    
    // Measure update performance
    const int ITERATIONS = 10000;
    uint32_t start_time = AP_HAL::micros();
    
    for (int i = 0; i < ITERATIONS; i++) {
        mission.update();
    }
    
    uint32_t total_time = AP_HAL::micros() - start_time;
    float avg_time = (float)total_time / ITERATIONS;
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission update: %.2f µs average (%.1f Hz)",
                  avg_time, 1000000.0f / avg_time);
    
    // Performance requirements validation
    if (avg_time > 100.0f) {  // Should complete in < 100µs
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission update performance degraded");
    }
}
```

**Memory Usage Validation:**
```cpp
void validate_mission_memory_usage() {
    size_t free_heap_start = hal.util->available_memory();
    
    // Load maximum size mission
    create_maximum_mission();
    
    size_t free_heap_after = hal.util->available_memory();
    size_t memory_used = free_heap_start - free_heap_after;
    
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mission memory usage: %d bytes", memory_used);
    
    // Validate memory limits
    const size_t MAX_MISSION_MEMORY = 8192;  // 8KB limit
    if (memory_used > MAX_MISSION_MEMORY) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission exceeds memory limits");
    }
}
```

### Test Automation Integration

**Continuous Integration Test Suite:**
```yaml
# .github/workflows/mission_tests.yml
name: Mission Library Tests
on: [push, pull_request]

jobs:
  unit_tests:
    runs-on: ubuntu-latest
    steps:
    - uses: actions/checkout@v2
    - name: Setup test environment
      run: |
        sudo apt-get update
        sudo apt-get install -y python3-dev python3-pip
        pip3 install pymavlink
    
    - name: Build and run unit tests
      run: |
        cd libraries/AP_Mission
        make clean && make test
        ./test_mission_unit
    
    - name: Run SITL mission tests
      run: |
        cd Tools/autotest
        python autotest.py --vehicle=ArduCopter --test=Mission --timeout=1800
```

**Source:** Testing examples based on ArduPilot's autotest framework in `Tools/autotest/`

## Architecture Diagrams

### Mission Command Processing Flow

```mermaid
flowchart TD
    A[Mission Update Called] --> B{Mission State Check}
    B -->|STOPPED| C[Return - No Processing]
    B -->|COMPLETE| C
    B -->|RUNNING| D[Check Current Commands]
    
    D --> E{Navigation Command Loaded?}
    E -->|No| F[Advance Navigation Command]
    E -->|Yes| G[Verify Navigation Command]
    
    F --> H{Command Available?}
    H -->|No| I[Mission Complete]
    H -->|Yes| J[Start Navigation Command]
    
    G --> K{Command Complete?}
    K -->|No| L[Check Do Commands]
    K -->|Yes| F
    
    J --> M{Start Successful?}
    M -->|No| N[Log Error & Continue]
    M -->|Yes| L
    
    L --> O{Do Command Loaded?}
    O -->|No| P[Load Next Do Command]
    O -->|Yes| Q[Continue Processing]
    
    P --> R{Do Command Found?}
    R -->|Yes| S[Start Do Command]
    R -->|No| Q
    
    S --> T{Do Start Successful?}
    T -->|Yes| Q
    T -->|No| U[Log Error & Continue]
    
    I --> V[Call Mission Complete Callback]
    N --> Q
    U --> Q
    Q --> W[End Update Cycle]
    
    style A fill:#e1f5fe
    style I fill:#ffebee
    style V fill:#e8f5e8
    style W fill:#f3e5f5
```

### Mission Storage Architecture

```mermaid
graph TB
    subgraph "Mission Storage Architecture"
        subgraph "Application Layer"
            A1[Vehicle Mission Management]
            A2[Ground Control Station]
            A3[Mission Planning Tools]
        end
        
        subgraph "AP_Mission API Layer"
            B1[Mission Command Interface<br/>add_cmd(), replace_cmd()]
            B2[Mission Control Interface<br/>start(), stop(), resume()]
            B3[Mission Query Interface<br/>get_current_nav_cmd()]
            B4[MAVLink Interface<br/>mavlink_to_mission_cmd()]
        end
        
        subgraph "Mission Processing Layer"
            C1[Command Validation<br/>Parameter & Range Checks]
            C2[Jump Tracking<br/>Loop Detection & Counting]
            C3[State Management<br/>Navigation & Do Commands]
            C4[Format Conversion<br/>MAVLink ↔ Internal Format]
        end
        
        subgraph "Storage Management Layer"
            D1[StorageManager Interface<br/>EEPROM/Flash Abstraction]
            D2[Command Serialization<br/>15-byte Packed Format]
            D3[Version Management<br/>Schema Migration]
            D4[Corruption Protection<br/>CRC & Backup Blocks]
        end
        
        subgraph "Physical Storage Layer"
            E1[Internal EEPROM<br/>4-16KB Capacity]
            E2[External Flash<br/>SPI DataFlash]
            E3[SD Card Storage<br/>Extended Capacity]
            E4[Mission Cache<br/>RAM Working Set]
        end
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A2 --> B4
    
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
    
    style A1 fill:#e1f5fe
    style A2 fill:#f3e5f5
    style A3 fill:#e8f5e8
    style B1 fill:#fff3e0
    style B2 fill:#fce4ec
    style B3 fill:#e0f2f1
    style B4 fill:#f1f8e9
```

### Mission Change Detection System

```mermaid
sequenceDiagram
    participant PP as Path Planner
    participant CD as Change Detector
    participant MS as Mission System
    participant ST as Storage
    
    Note over PP,ST: Initialization Phase
    PP->>CD: Initialize change detection
    CD->>MS: Get current mission state
    MS->>ST: Read mission commands
    ST-->>MS: Return command data
    MS-->>CD: Current mission snapshot
    CD-->>PP: Detection system ready
    
    Note over PP,ST: Runtime Monitoring
    loop Every path planning cycle
        PP->>CD: check_for_mission_change()
        CD->>MS: Get current command index
        CD->>MS: Get mission change timestamp
        
        alt Mission changed
            CD->>MS: Read updated commands
            MS->>ST: Fetch command data
            ST-->>MS: Updated command set
            MS-->>CD: New mission data
            CD-->>PP: true (mission changed)
            PP->>PP: Recalculate splines/curves
        else No changes detected
            CD-->>PP: false (no changes)
            PP->>PP: Continue current path
        end
    end
    
    Note over PP,ST: Mission Upload Scenario
    PP->>CD: Normal change check
    CD->>MS: Get change timestamp
    Note over MS: GCS uploads new mission
    MS->>MS: Update change timestamp
    MS->>ST: Store new commands
    CD->>MS: Detect timestamp change
    CD->>MS: Read new command sequence
    MS->>ST: Fetch updated data
    ST-->>MS: New mission commands
    MS-->>CD: Updated mission state
    CD-->>PP: true (major change detected)
    PP->>PP: Full path recalculation
```

**Source:** Architecture diagrams based on implementation analysis of `libraries/AP_Mission/AP_Mission.h`, `libraries/AP_Mission/AP_Mission.cpp`, and `libraries/AP_Mission/AP_Mission_ChangeDetector.h`

---

## Implementation Notes

### Performance Characteristics

**Update Rate Requirements:**
- **Minimum**: 10Hz for basic mission execution
- **Recommended**: 50Hz for smooth navigation transitions
- **Maximum**: 400Hz (limited by callback execution time)

**Memory Usage:**
- **Static allocation**: ~2KB for mission management structures
- **Dynamic storage**: 15 bytes per mission command in persistent storage
- **Runtime overhead**: <1% CPU utilization at 50Hz update rate

### Integration Dependencies

**Required Libraries:**
- `AP_HAL`: Hardware abstraction for storage and timing
- `AP_Param`: Parameter management for mission configuration
- `StorageManager`: Persistent storage interface
- `GCS_MAVLink`: Ground control station communication
- `AP_Common`: Location and math utilities

**Optional Libraries:**
- `AP_Scripting`: For NAV_SCRIPT_TIME command support
- `AP_Camera`: Camera control command integration
- `AP_Gripper`: Gripper command support
- `AC_Fence`: Geofence integration for safety

### Version History

**Current Version**: AP_MISSION_EEPROM_VERSION (0x65AE)
- Support for extended command sets
- Improved jump tracking
- Enhanced error handling
- Mission change detection integration

**Source:** Version information in `libraries/AP_Mission/AP_Mission.h:26`

---

*This documentation was generated for ArduPilot AP_Mission library. For the latest updates and additional information, refer to the official ArduPilot documentation at ardupilot.org/dev*