# AP_Mission Library

## Overview

The AP_Mission library provides comprehensive mission planning, execution, and management capabilities for ArduPilot's autonomous vehicle control systems. This library handles the complete mission lifecycle from upload and storage through execution and completion, supporting complex three-dimensional flight paths with conditional logic and jump commands.

As a core component of ArduPilot's autonomous operation framework, AP_Mission manages MAVLink command sequences, provides persistent mission storage, and coordinates with vehicle-specific flight control systems to execute navigation waypoints, conditional commands, and do-commands with precise timing and error handling.

**Key Capabilities:**
- Mission command storage and retrieval with EEPROM/SD card persistence
- MAVLink protocol integration for ground control station compatibility
- Support for navigation, conditional, and do-command types with jump logic
- Real-time mission execution with progress tracking and state management
- Robust error handling and mission validation with safety checks
- Integration with vehicle-specific control systems across multiple platform types

## Architecture

The AP_Mission library implements a state machine-based architecture that coordinates mission storage, command processing, and execution control through well-defined interfaces with the vehicle control system.

```mermaid
classDiagram
    class AP_Mission {
        +Mission_Command _nav_cmd
        +Mission_Command _do_cmd
        +mission_state _flags.state
        +uint16_t _cmd_total
        +mission_cmd_fn_t _cmd_start_fn
        +mission_cmd_fn_t _cmd_verify_fn
        +mission_complete_fn_t _mission_complete_fn
        
        +init() void
        +start() void
        +stop() void
        +resume() void
        +update() void
        +add_cmd(Mission_Command&) bool
        +replace_cmd(uint16_t, Mission_Command&) bool
        +read_cmd_from_storage(uint16_t, Mission_Command&) bool
        +set_current_cmd(uint16_t) bool
        +get_current_nav_cmd() Mission_Command&
        +get_next_nav_cmd(uint16_t, Mission_Command&) bool
    }
    
    class Mission_Command {
        +uint16_t index
        +uint16_t id
        +uint16_t p1
        +Content content
        +uint8_t type_specific_bits
        
        +type() const char*
        +get_loiter_turns() float
    }
    
    class Content {
        <<union>>
        +Jump_Command jump
        +Location location
        +Yaw_Command yaw
        +Change_Speed_Command speed
        +Conditional_Delay_Command delay
        +Mount_Control mount_control
        +Digicam_Control digicam_control
        +Gripper_Command gripper
    }
    
    class StorageAccess {
        +read(uint16_t, void*, uint16_t) void
        +write(uint16_t, void*, uint16_t) void
        +size() uint16_t
    }
    
    class MAVLink_Interface {
        +mavlink_int_to_mission_cmd(mavlink_mission_item_int_t&, Mission_Command&) MAV_MISSION_RESULT
        +mission_cmd_to_mavlink_int(Mission_Command&, mavlink_mission_item_int_t&) bool
        +convert_MISSION_ITEM_to_MISSION_ITEM_INT(mavlink_mission_item_t&, mavlink_mission_item_int_t&) MAV_MISSION_RESULT
    }
    
    AP_Mission *-- Mission_Command : manages
    Mission_Command *-- Content : contains
    AP_Mission --> StorageAccess : uses
    AP_Mission --> MAVLink_Interface : integrates
    
    note for AP_Mission "Source: libraries/AP_Mission/AP_Mission.h:62"
    note for Mission_Command "Source: libraries/AP_Mission/AP_Mission.h:409"
    note for Content "Source: libraries/AP_Mission/AP_Mission.h:305"
```

### Mission Execution Flow

```mermaid
stateDiagram-v2
    [*] --> MISSION_STOPPED: init()
    
    MISSION_STOPPED --> MISSION_RUNNING: start() called
    MISSION_STOPPED --> MISSION_RUNNING: resume() called
    
    MISSION_RUNNING --> LoadNavCommand: advance_current_nav_cmd()
    LoadNavCommand --> LoadDoCommand: get_next_do_cmd()
    LoadDoCommand --> ExecuteCommands: start_command()
    ExecuteCommands --> VerifyCommands: verify_command()
    
    VerifyCommands --> ExecuteCommands: command not complete
    VerifyCommands --> LoadNavCommand: nav command complete
    VerifyCommands --> MISSION_COMPLETE: all commands complete
    
    MISSION_RUNNING --> MISSION_STOPPED: stop() called
    MISSION_COMPLETE --> MISSION_STOPPED: reset() called
    MISSION_COMPLETE --> MISSION_RUNNING: start() called
    
    note right of LoadNavCommand
        Source: AP_Mission.cpp:advance_current_nav_cmd()
        Handles DO_JUMP commands and mission sequencing
    end note
    
    note right of ExecuteCommands
        Source: AP_Mission.cpp:start_command()
        Calls vehicle-specific start_fn callback
    end note
```

## Key Components

### Core Mission Management

**AP_Mission Class (Source: `libraries/AP_Mission/AP_Mission.h:62`)**
The central mission management class that orchestrates all mission operations through a singleton pattern with vehicle-specific callback integration.

- **State Management**: Tracks mission execution state (STOPPED/RUNNING/COMPLETE) with atomic state transitions
- **Command Queuing**: Maintains separate navigation and do-command queues for parallel execution
- **Storage Interface**: Provides persistent mission storage with EEPROM/SD card backends and checksum validation
- **MAVLink Integration**: Converts between MAVLink messages and internal command structures with protocol version handling

**Mission_Command Structure (Source: `libraries/AP_Mission/AP_Mission.h:409`)**
Unified command representation supporting all MAVLink command types with efficient binary storage format.

- **Command Identification**: Index-based positioning with MAVLink command ID mapping
- **Content Union**: Type-safe parameter storage for different command categories
- **Location Handling**: Integrated GPS coordinate and altitude management with frame reference support
- **Type-Specific Extensions**: Additional data storage for complex command types like loiter turns

### Command Processing System

**Navigation Command Processing (Source: `libraries/AP_Mission/AP_Mission.cpp:advance_current_nav_cmd`)**
Handles sequential navigation waypoint execution with jump command support and error recovery.

**Do Command Processing (Source: `libraries/AP_Mission/AP_Mission.cpp:advance_current_do_cmd`)**
Manages immediate-action commands that execute in parallel with navigation commands.

**Jump Command Handling (Source: `libraries/AP_Mission/AP_Mission.cpp:get_jump_times_run`)**
Implements conditional looping with jump count tracking and infinite loop protection.

### Storage and Persistence

**EEPROM Integration (Source: `libraries/AP_Mission/AP_Mission.cpp:write_cmd_to_storage`)**
Provides reliable mission persistence across power cycles with wear leveling and error detection.

**SD Card Support (Source: `libraries/AP_Mission/AP_Mission.h:53`)**
Extended mission storage capability for large mission sets with file-based backup and recovery.

## Integration Guide

### Basic Mission Setup

The AP_Mission library integrates with vehicle control systems through callback functions that handle command execution and verification:

```cpp
// Source: libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:55
AP_Mission mission{
    FUNCTOR_BIND_MEMBER(&VehicleClass::start_cmd, bool, const AP_Mission::Mission_Command &),
    FUNCTOR_BIND_MEMBER(&VehicleClass::verify_cmd, bool, const AP_Mission::Mission_Command &),
    FUNCTOR_BIND_MEMBER(&VehicleClass::mission_complete, void)
};

// Initialize mission system
void VehicleClass::init() {
    mission.init();  // Source: AP_Mission.cpp:64
}

// Command start callback implementation
bool VehicleClass::start_cmd(const AP_Mission::Mission_Command& cmd) {
    if (AP_Mission::is_nav_cmd(cmd)) {
        // Handle navigation commands (waypoints, takeoff, landing)
        return start_navigation_command(cmd);
    } else {
        // Handle do commands (servo, relay, camera control)
        return start_do_command(cmd);
    }
}

// Command verification callback implementation
bool VehicleClass::verify_cmd(const AP_Mission::Mission_Command& cmd) {
    // Return true when command execution is complete
    return check_command_completion(cmd);
}
```

### Mission Creation and Management

```cpp
// Source: libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:172
void create_sample_mission() {
    AP_Mission::Mission_Command cmd;
    
    // Command #0: Home location (always required)
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.content.location = Location{
        12345678,  // latitude in 1e7 degrees
        23456789,  // longitude in 1e7 degrees
        0,         // altitude in centimeters
        Location::AltFrame::ABSOLUTE
    };
    mission.add_cmd(cmd);
    
    // Command #1: Takeoff command
    cmd.id = MAV_CMD_NAV_TAKEOFF;
    cmd.p1 = 0;  // minimum pitch
    cmd.content.location = Location{
        0, 0, 1000,  // 10 meter takeoff altitude
        Location::AltFrame::ABSOLUTE
    };
    mission.add_cmd(cmd);
    
    // Command #2: Navigation waypoint
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.p1 = 0;  // hold time in seconds
    cmd.content.location = Location{
        12345678, 23456789, 1500,  // 15 meter altitude
        Location::AltFrame::ABSOLUTE
    };
    mission.add_cmd(cmd);
    
    // Command #3: Do-Jump command (repeat previous waypoint)
    cmd.id = MAV_CMD_DO_JUMP;
    cmd.content.jump.target = 2;     // jump to command #2
    cmd.content.jump.num_times = 1;  // repeat once
    mission.add_cmd(cmd);
}
```

### Mission Execution Control

```cpp
// Source: libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:160
void execute_mission() {
    // Start mission execution
    mission.start();  // Source: AP_Mission.cpp:start()
    
    // Main execution loop (typically called at 10Hz or higher)
    while (mission.state() != AP_Mission::MISSION_COMPLETE) {
        mission.update();  // Source: AP_Mission.cpp:update()
        
        // Handle mission pause/resume
        if (user_requested_pause) {
            mission.stop();  // Source: AP_Mission.cpp:stop()
        }
        if (user_requested_resume) {
            mission.resume();  // Source: AP_Mission.cpp:resume()
        }
        
        // Access current mission state
        auto current_nav = mission.get_current_nav_cmd();
        auto current_do = mission.get_current_do_cmd();
        
        // Get mission progress information
        uint16_t current_index = mission.get_current_nav_index();
        uint16_t total_commands = mission.num_commands();
    }
}
```

### MAVLink Protocol Integration

```cpp
// Source: libraries/AP_Mission/AP_Mission.h:647
void handle_mavlink_mission_upload(const mavlink_mission_item_int_t& mavlink_cmd) {
    AP_Mission::Mission_Command cmd;
    
    // Convert MAVLink command to internal format
    MAV_MISSION_RESULT result = AP_Mission::mavlink_int_to_mission_cmd(mavlink_cmd, cmd);
    
    if (result == MAV_MISSION_ACCEPTED) {
        // Add command to mission
        if (!mission.add_cmd(cmd)) {
            // Handle storage failure
            send_mission_ack(MAV_MISSION_NO_SPACE);
            return;
        }
        send_mission_ack(MAV_MISSION_ACCEPTED);
    } else {
        send_mission_ack(result);
    }
}

// Source: libraries/AP_Mission/AP_Mission.h:652
void handle_mavlink_mission_request(uint16_t sequence) {
    AP_Mission::Mission_Command cmd;
    
    if (mission.read_cmd_from_storage(sequence, cmd)) {
        mavlink_mission_item_int_t mavlink_cmd;
        
        // Convert internal command to MAVLink format
        if (AP_Mission::mission_cmd_to_mavlink_int(cmd, mavlink_cmd)) {
            send_mission_item_int(mavlink_cmd);
        } else {
            send_mission_ack(MAV_MISSION_ERROR);
        }
    } else {
        send_mission_ack(MAV_MISSION_INVALID_SEQUENCE);
    }
}
```

## Configuration Parameters

### Mission Control Parameters

| Parameter | Type | Default | Description | Safety Implications |
|-----------|------|---------|-------------|-------------------|
| **MIS_TOTAL** | AP_Int16 | 0 | Total number of mission commands loaded by ground station | Read-only parameter tracking mission size for validation |
| **MIS_RESTART** | AP_Int8 | 0 | Mission restart behavior when entering Auto mode | 0=Resume from last command, 1=Restart from beginning. Critical for mission continuation after mode changes |
| **MIS_OPTIONS** | AP_Int16 | 0 | Mission options bitmask controlling advanced behaviors | See Mission Options table below for safety-critical settings |

**Source References:**
- Parameter definitions: `libraries/AP_Mission/AP_Mission.cpp:22-49`
- Parameter access: `libraries/AP_Mission/AP_Mission.h:898-900`

### Mission Options Bitmask (MIS_OPTIONS)

| Bit | Option Name | Description | Safety Impact |
|-----|-------------|-------------|---------------|
| 0 | CLEAR_ON_BOOT | Clear mission on vehicle reboot | **HIGH**: Prevents unintended mission execution after reboot |
| 1 | FAILSAFE_TO_BEST_LANDING | Use distance calculation for battery failsafe landing | **CRITICAL**: Affects emergency landing site selection during failsafe |
| 2 | CONTINUE_AFTER_LAND | Continue mission after landing if next command is takeoff | **MEDIUM**: Enables multi-segment missions with intermediate landings |
| 3 | DONT_ZERO_COUNTER | Preserve jump counters on mission completion | **LOW**: Affects mission replay behavior |

**Critical Safety Notes:**
- **FAILSAFE_TO_BEST_LANDING**: When enabled, the system calculates the shortest route to a safe landing during battery failsafe conditions. Requires careful mission planning with designated landing zones.
- **CLEAR_ON_BOOT**: Recommended for operational safety to prevent accidental mission execution after system restart.

**Source Reference:** `libraries/AP_Mission/AP_Mission.h:735-743`

### Storage Configuration

| Constant | Value | Description | Storage Implications |
|----------|-------|-------------|-------------------|
| **AP_MISSION_EEPROM_COMMAND_SIZE** | 15 bytes | Size of each mission command in storage | Determines maximum mission length based on available EEPROM |
| **AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS** | 15-100 | Maximum DO_JUMP commands tracked | Prevents infinite loop scenarios in mission execution |
| **AP_MISSION_SDCARD_FILENAME** | "APM/mission.stg" | SD card mission storage filename | Extended storage for large missions beyond EEPROM capacity |

**Source Reference:** `libraries/AP_Mission/AP_Mission.h:26-56`

## Testing Procedures

### Unit Testing Framework

The AP_Mission library includes comprehensive test procedures validating mission execution logic, storage integrity, and edge case handling through the provided test harness.

**Test Harness Setup (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:18`)**
```cpp
class MissionTest {
private:
    // Configurable test parameters
    uint8_t verify_nav_cmd_iterations_to_complete = 3;
    uint8_t verify_do_cmd_iterations_to_complete = 1;
    
    // Mission instance with test callbacks
    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&MissionTest::start_cmd, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&MissionTest::verify_cmd, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&MissionTest::mission_complete, void)
    };
};
```

### Core Test Scenarios

**1. Basic Mission Execution Test (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:170`)**
- Tests sequential navigation command execution with jump logic
- Validates command completion detection and mission state transitions
- Verifies do-command parallel execution with navigation commands

**2. Mission Pause/Resume Test (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:752`)**
- Tests mission interruption and continuation functionality
- Validates active command restart behavior after resume
- Ensures mission state consistency across stop/start cycles

**3. Jump Command Validation (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:314`)**
- Tests DO_JUMP command execution with repeat count limits
- Validates infinite loop prevention mechanisms
- Verifies jump target validation and bounds checking

**4. Storage Integrity Testing (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:1268`)**
- Tests maximum mission capacity and storage limits
- Validates command serialization and deserialization
- Verifies EEPROM write/read consistency and error handling

### Edge Case Testing

**Mission with No Navigation Commands (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:252`)**
```cpp
void init_mission_no_nav_commands() {
    // Test mission completion with only do-commands
    // Expected behavior: Execute do-commands and complete immediately
}
```

**Endless Loop Prevention (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:315`)**
```cpp
void init_mission_endless_loop() {
    // Test jump command to itself with multiple repetitions
    // Expected behavior: Execute limited repetitions and continue
}
```

**Mission Boundary Conditions (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:534`)**
```cpp
void init_mission_ends_with_do_commands() {
    // Test mission ending with do-commands instead of navigation
    // Expected behavior: Execute final do-commands and complete cleanly
}
```

### Runtime Validation Tests

**Command Replacement Testing (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:1147`)**
- Tests dynamic mission modification during execution
- Validates command index consistency after replacement
- Ensures mission execution continuity with modified commands

**Current Command Setting (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:873`)**
- Tests mission restart from arbitrary command indices
- Validates do-command synchronization after navigation jumps
- Ensures proper mission state initialization for resumed commands

### Performance and Capacity Testing

**Maximum Command Storage Test (Source: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp:1268`)**
```cpp
void run_max_cmd_test() {
    // Fill EEPROM to capacity and verify storage integrity
    while (!failed_to_add) {
        if (!mission.add_cmd(cmd)) {
            // Test passes when storage limit reached
            failed_to_add = true;
        }
    }
    
    // Verify all stored commands can be retrieved correctly
    for (i=0; i<num_commands; i++) {
        mission.read_cmd_from_storage(i, cmd);
        // Validate command integrity
    }
}
```

**Mission Execution Performance**
- Validates 10Hz minimum update rate capability
- Tests command processing latency under load
- Measures memory usage and storage access patterns

### Integration Testing with Vehicle Systems

**Vehicle-Specific Command Handling**
- Tests navigation command integration with flight control systems
- Validates do-command execution with vehicle subsystems (servo, relay, camera)
- Ensures proper error propagation from vehicle to mission system

**MAVLink Protocol Compliance**
- Tests mission upload/download with various ground control stations
- Validates command format conversion accuracy
- Ensures protocol error handling and recovery

### Safety-Critical Test Validation

**Failsafe Integration Testing**
- Tests mission behavior during communication loss scenarios
- Validates mission continuation vs. termination decision logic
- Ensures proper landing sequence execution during emergencies

**Parameter Validation Testing**
- Tests mission command parameter range validation
- Validates altitude and position constraint enforcement
- Ensures invalid command rejection with appropriate error reporting

All test procedures should be executed with both SITL (Software-In-The-Loop) simulation and hardware-in-the-loop testing to validate real-world performance and timing characteristics.

## Cross-References

### Source File Documentation
- **Main Implementation**: `libraries/AP_Mission/AP_Mission.cpp` - Core mission management logic and state machine
- **Header Definitions**: `libraries/AP_Mission/AP_Mission.h` - Class interfaces and command structures  
- **Command Processing**: `libraries/AP_Mission/AP_Mission_Commands.cpp` - Vehicle-specific command implementations
- **Logging Integration**: `libraries/AP_Mission/LogStructure.h` - Mission command logging definitions
- **Test Framework**: `libraries/AP_Mission/examples/AP_Mission_test/AP_Mission_test.cpp` - Comprehensive test suite

### Related ArduPilot Subsystems
- **Vehicle Control**: `libraries/AP_Vehicle/` - Base vehicle class integration points
- **Navigation**: `libraries/AC_WPNav/` - Waypoint navigation implementation  
- **Communication**: `libraries/GCS_MAVLink/` - Ground control station protocol handling
- **Storage**: `libraries/StorageManager/` - Persistent mission storage backend
- **Parameters**: `libraries/AP_Param/` - Mission parameter management system

### External Documentation References
- **MAVLink Protocol**: [MAVLink Mission Protocol](https://mavlink.io/en/services/mission.html) - Command format specifications
- **ArduPilot Wiki**: [Mission Planning Documentation](https://ardupilot.org/copter/docs/common-planning-a-mission-with-waypoints-and-events.html) - User-facing mission planning guides
- **Parameter Reference**: [Complete Parameter Documentation](https://ardupilot.org/copter/docs/parameters.html#mis-parameters) - Mission parameter descriptions and safety notes