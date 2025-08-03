# AP_Mission Library API Documentation

**Version:** ArduPilot 4.5+ Compatible  
**Status:** Stable API with backward compatibility guarantee  
**Last Updated:** 2024

## Overview

The AP_Mission library provides comprehensive mission planning and execution capabilities for ArduPilot autonomous vehicles. This library manages MAVLink command sequences, handles mission storage and retrieval, and provides real-time mission execution with advanced features like conditional commands, loops, and dynamic mission modification.

## Quick Start

```cpp
// Initialize mission with command callbacks
AP_Mission mission(cmd_start_fn, cmd_verify_fn, mission_complete_fn);

// Basic mission operations
mission.init();                    // Initialize mission system
mission.start();                   // Start mission execution
bool loaded = mission.present();   // Check if mission is loaded
uint16_t count = mission.num_commands(); // Get command count
```

## API Reference

### Core Classes

| Class | Purpose | Stability |
|-------|---------|-----------|
| **[AP_Mission](#ap_mission-class)** | Main mission management class | Stable |
| **[AP_Mission_ChangeDetector](#ap_mission_changedetector-class)** | Mission change detection utility | Stable |
| **[Mission_Command](#mission_command-structure)** | Individual mission command structure | Stable |

### Key Enumerations

| Enumeration | Purpose | Source |
|-------------|---------|--------|
| **[mission_state](#mission-state)** | Mission execution states | `AP_Mission.h:478` |
| **[Option](#mission-options)** | Mission behavior options | `AP_Mission.h:735` |

---

## AP_Mission Class

**Source:** `libraries/AP_Mission/AP_Mission.h`

The primary interface for mission planning and execution, providing comprehensive command management, storage operations, and execution control.

### Constructor

```cpp
AP_Mission(mission_cmd_fn_t cmd_start_fn, 
          mission_cmd_fn_t cmd_verify_fn, 
          mission_complete_fn_t mission_complete_fn)
```

**Parameters:**
- `cmd_start_fn`: Function called when starting a new command
- `cmd_verify_fn`: Function called to verify command progress  
- `mission_complete_fn`: Function called when mission completes

### Core Mission Control

#### Lifecycle Management

| Method | Description | Return Type |
|--------|-------------|-------------|
| `init()` | Initialize mission system and storage | `void` |
| `start()` | Begin mission execution from start | `void` |
| `stop()` | Halt mission execution | `void` |
| `resume()` | Continue mission from last position | `void` |
| `reset()` | Reset to first command | `void` |
| `clear()` | Remove all mission commands | `bool` |

#### Mission Status

| Method | Description | Return Type |
|--------|-------------|-------------|
| `state()` | Get current mission execution state | `mission_state` |
| `present()` | Check if mission is loaded | `bool` |
| `num_commands()` | Get total command count | `uint16_t` |
| `num_commands_max()` | Get maximum storage capacity | `uint16_t` |

### Command Management

#### Command Access

| Method | Description | Return Type |
|--------|-------------|-------------|
| `get_current_nav_cmd()` | Get active navigation command | `const Mission_Command&` |
| `get_current_nav_index()` | Get current navigation index | `uint16_t` |
| `get_current_nav_id()` | Get current navigation command ID | `uint16_t` |
| `get_current_do_cmd()` | Get active DO command | `const Mission_Command&` |
| `read_cmd_from_storage(index, cmd)` | Load command from storage | `bool` |

#### Command Modification

| Method | Description | Return Type |
|--------|-------------|-------------|
| `add_cmd(cmd)` | Add command to mission end | `bool` |
| `replace_cmd(index, cmd)` | Replace command at index | `bool` |
| `set_current_cmd(index)` | Jump to specific command | `bool` |
| `truncate(index)` | Remove commands beyond index | `void` |

### Advanced Navigation

#### Landing Sequences

| Method | Description | Return Type |
|--------|-------------|-------------|
| `get_landing_sequence_start(location)` | Find nearest landing start | `uint16_t` |
| `jump_to_landing_sequence(location)` | Switch to landing sequence | `bool` |
| `jump_to_abort_landing_sequence(location)` | Jump to abort landing | `bool` |
| `jump_to_closest_mission_leg(location)` | Resume at closest point | `bool` |

#### Mission Intelligence

| Method | Description | Return Type |
|--------|-------------|-------------|
| `contains_item(command)` | Check for specific command type | `bool` |
| `contains_terrain_alt_items()` | Check for terrain-relative items | `bool` |
| `starts_with_takeoff_cmd()` | Validate takeoff requirement | `bool` |
| `get_next_ground_course_cd(default)` | Get next navigation bearing | `int32_t` |

### Jump Tags and Branching

| Method | Description | Return Type |
|--------|-------------|-------------|
| `jump_to_tag(tag)` | Jump to specific tag | `bool` |
| `get_index_of_jump_tag(tag)` | Find tag index | `uint16_t` |
| `get_last_jump_tag(tag, age)` | Get recent tag info | `bool` |

### Thread Safety

| Method | Description | Return Type |
|--------|-------------|-------------|
| `get_semaphore()` | Get mission semaphore | `HAL_Semaphore&` |

---

## Mission_Command Structure

**Source:** `libraries/AP_Mission/AP_Mission.h:409`

Represents individual mission commands with type-safe parameter storage.

### Core Fields

| Field | Type | Description |
|-------|------|-------------|
| `index` | `uint16_t` | Command position in mission |
| `id` | `uint16_t` | MAVLink command ID |
| `p1` | `uint16_t` | General purpose parameter |
| `content` | `Content` | Command-specific data union |
| `type_specific_bits` | `uint8_t` | Additional storage bits |

### Methods

| Method | Description | Return Type |
|--------|-------------|-------------|
| `type()` | Get human-readable command type | `const char*` |
| `get_loiter_turns()` | Extract loiter turn count | `float` |
| `operator==(other)` | Compare commands | `bool` |
| `operator!=(other)` | Compare commands | `bool` |

### Content Union

The `Content` union provides type-safe access to command parameters:

```cpp
union Content {
    Location location;                    // Navigation waypoints
    Jump_Command jump;                   // DO_JUMP commands
    Conditional_Delay_Command delay;     // Conditional delays
    Change_Speed_Command speed;          // Speed changes
    Mount_Control mount_control;         // Gimbal control
    // ... 30+ specialized command types
};
```

---

## AP_Mission_ChangeDetector Class

**Source:** `libraries/AP_Mission/AP_Mission_ChangeDetector.h`

Utility class for detecting changes in upcoming navigation commands, critical for path planning algorithms like S-curves and splines.

### Methods

| Method | Description | Return Type |
|--------|-------------|-------------|
| `check_for_mission_change()` | Check for mission modifications | `bool` |

### Use Case

```cpp
AP_Mission_ChangeDetector detector;

// In path planning loop
if (detector.check_for_mission_change()) {
    // Recalculate spline paths
    update_path_planning();
}
```

---

## Mission State Management

### Mission States

**Source:** `AP_Mission.h:479`

```cpp
enum mission_state {
    MISSION_STOPPED  = 0,  // Mission not running
    MISSION_RUNNING  = 1,  // Mission actively executing
    MISSION_COMPLETE = 2   // Mission finished successfully
};
```

### Mission Options

**Source:** `AP_Mission.h:735`

```cpp
enum class Option {
    CLEAR_ON_BOOT            = (1U<<0), // Clear mission on boot
    FAILSAFE_TO_BEST_LANDING = (1U<<1), // Smart failsafe routing
    CONTINUE_AFTER_LAND      = (1U<<2), // Continue after landing
    DONT_ZERO_COUNTER        = (1U<<3)  // Preserve mission counter
};
```

---

## Architecture Overview

### Component Relationships

```mermaid
graph TB
    subgraph "AP_Mission Library Architecture"
        A[AP_Mission<br/>Main Controller] --> B[StorageManager<br/>EEPROM/Flash]
        A --> C[MAVLink Protocol<br/>GCS Communication]
        A --> D[Mission_Command<br/>Command Structures]
        
        E[AP_Mission_ChangeDetector<br/>Change Detection] --> A
        F[Vehicle Control<br/>Navigation Systems] --> A
        G[Ground Control Station<br/>Mission Planning] --> C
        
        subgraph "Command Types"
            H[Navigation Commands<br/>WAYPOINT, LOITER, etc.]
            I[DO Commands<br/>SET_SERVO, CAMERA, etc.]
            J[Conditional Commands<br/>DELAY, DISTANCE, etc.]
        end
        
        D --> H
        D --> I
        D --> J
        
        subgraph "Storage Layers"
            K[Parameter System<br/>AP_Param]
            L[File System<br/>SD Card Storage]
            M[DataFlash<br/>High-rate Logging]
        end
        
        B --> K
        B --> L
        A --> M
    end
    
    style A fill:#e1f5fe
    style E fill:#f3e5f5
    style F fill:#e8f5e8
    style G fill:#fff3e0
```

### Data Flow Architecture

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant MAV as MAVLink Handler
    participant MIS as AP_Mission
    participant STO as Storage Manager
    participant VEH as Vehicle Controller
    
    Note over GCS,VEH: Mission Upload Process
    GCS->>MAV: Upload Mission Items
    MAV->>MIS: mavlink_int_to_mission_cmd()
    MIS->>STO: write_cmd_to_storage()
    STO-->>MIS: Storage Confirmation
    MIS-->>MAV: Upload ACK
    MAV-->>GCS: Mission Upload Complete
    
    Note over GCS,VEH: Mission Execution Process
    VEH->>MIS: start()
    MIS->>STO: read_cmd_from_storage()
    STO-->>MIS: Command Data
    MIS->>VEH: cmd_start_fn(command)
    
    loop Mission Execution
        VEH->>MIS: update()
        MIS->>VEH: cmd_verify_fn(command)
        VEH-->>MIS: Command Status
        
        alt Command Complete
            MIS->>MIS: advance_current_nav_cmd()
            MIS->>VEH: cmd_start_fn(next_command)
        end
    end
    
    MIS->>VEH: mission_complete_fn()
```

---

## Integration Patterns

### Basic Mission Integration

```cpp
class Vehicle {
private:
    AP_Mission mission;
    
    // Command execution callbacks
    bool start_command(const AP_Mission::Mission_Command& cmd);
    bool verify_command(const AP_Mission::Mission_Command& cmd);
    void mission_complete();
    
public:
    Vehicle() : mission(
        FUNCTOR_BIND_MEMBER(&Vehicle::start_command, bool, const AP_Mission::Mission_Command&),
        FUNCTOR_BIND_MEMBER(&Vehicle::verify_command, bool, const AP_Mission::Mission_Command&),
        FUNCTOR_BIND_MEMBER(&Vehicle::mission_complete, void)
    ) {}
    
    void init() {
        mission.init();
    }
    
    void update() {
        mission.update();  // Call at 10Hz minimum
    }
};
```

### Thread-Safe Mission Access

```cpp
void modify_mission_safely() {
    // Lock mission for multi-step operations
    WITH_SEMAPHORE(mission.get_semaphore());
    
    // Safe to perform multiple operations
    mission.clear();
    mission.add_cmd(takeoff_cmd);
    mission.add_cmd(waypoint_cmd);
    mission.add_cmd(land_cmd);
}
```

---

## Performance Characteristics

### Timing Requirements

| Operation | Frequency | Max Duration | Notes |
|-----------|-----------|--------------|-------|
| `update()` | 10Hz minimum | <1ms | Critical path |
| `add_cmd()` | On-demand | <10ms | Storage write |
| `read_cmd_from_storage()` | As needed | <1ms | EEPROM read |
| Command callbacks | 10Hz | <5ms | Vehicle-dependent |

### Memory Usage

| Component | RAM Usage | Flash Usage | Storage |
|-----------|-----------|-------------|---------|
| Mission Commands | ~100 bytes/cmd | Variable | EEPROM/SD |
| Jump Tracking | ~400 bytes | Fixed | RAM |
| Change Detection | ~200 bytes | Fixed | RAM |

---

## Error Handling

### Return Values

Most mission operations return `bool` indicating success/failure:

```cpp
if (!mission.add_cmd(cmd)) {
    // Handle storage full or invalid command
    gcs().send_text(MAV_SEVERITY_ERROR, "Mission add failed");
}

if (!mission.set_current_cmd(index)) {
    // Handle invalid index
    gcs().send_text(MAV_SEVERITY_ERROR, "Invalid mission index");
}
```

### Error Conditions

| Condition | Detection | Recovery Action |
|-----------|-----------|-----------------|
| Storage full | `add_cmd()` returns false | Remove old commands or expand storage |
| Invalid command | `mavlink_int_to_mission_cmd()` error | Reject command, notify GCS |
| Corrupted storage | `init()` version check | Clear mission, request re-upload |
| Jump loop | Jump limit exceeded | Limit iterations, continue mission |

---

## Compatibility and Versioning

### API Stability

- **Stable:** Core mission operations, command structures
- **Evolving:** Advanced navigation features, specialized commands  
- **Experimental:** Scripting integration, dynamic mission generation

### Breaking Changes

#### Version 4.5+
- Added terrain-relative command support
- Enhanced jump tag functionality
- Improved landing sequence detection

#### Version 4.0+
- MAVLink 2.0 command format migration
- Extended command parameter storage
- Enhanced thread safety

### Backward Compatibility

The AP_Mission library maintains backward compatibility for:
- Mission file formats (automatic conversion)
- Core API methods (deprecated methods maintained)
- MAVLink protocol (v1.0 and v2.0 support)

---

## Configuration Options

**Source:** `libraries/AP_Mission/AP_Mission_config.h`

### Compile-Time Configuration

| Option | Default | Description |
|--------|---------|-------------|
| `AP_MISSION_ENABLED` | 1 | Enable mission library |
| `AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED` | 1 | Enable payload placement commands |

### Runtime Parameters

| Parameter | Range | Default | Description |
|-----------|-------|---------|-------------|
| `MIS_TOTAL` | 0-65535 | 0 | Total mission commands |
| `MIS_RESTART` | 0-1 | 0 | Resume vs restart behavior |
| `MIS_OPTIONS` | 0-15 | 0 | Mission option bitmask |

---

## Logging and Diagnostics

### Log Messages

**Source:** `libraries/AP_Mission/LogStructure.h`

| Message | Rate | Purpose |
|---------|------|---------|
| **CMD** | Upload | Mission command structure |
| **MISE** | Execution | Mission command execution |

### Debug Information

```cpp
// Enable mission execution logging
mission.set_log_start_mission_item_bit(LOG_BITMASK_CMD_BIT);

// Access mission statistics
uint32_t last_change = mission.last_change_time_ms();
bool has_terrain = mission.contains_terrain_alt_items();
```

---

## Advanced Features

### Scripting Integration

```cpp
#if AP_SCRIPTING_ENABLED
// Lua script integration
bool mission.jump_to_landing_sequence();  // Auto-location
bool mission.jump_to_abort_landing_sequence();
#endif
```

### SD Card Storage

When available, missions can be stored on SD card:
- Filename: `APM/mission.stg` (ChibiOS) or `mission.stg` (other platforms)
- Automatic failover to EEPROM storage
- Large mission support (1000+ commands)

---

## See Also

### Related Documentation
- [MAVLink Mission Protocol](../protocol/mavlink.md)
- [Navigation System Integration](../navigation/integration.md)
- [Storage Manager API](../../StorageManager/docs/api/)

### Code Examples
- [Basic Mission Usage](../examples/basic_mission.md)
- [Advanced Navigation](../examples/advanced_nav.md)
- [Custom Command Types](../examples/custom_commands.md)

### External Resources
- [MAVLink Common Message Set](https://mavlink.io/en/messages/common.html)
- [ArduPilot Mission Planning](https://ardupilot.org/copter/docs/common-planning-a-mission-with-waypoints-and-events.html)

---

**Documentation generated from ArduPilot source code**  
**For technical support, visit:** https://github.com/ArduPilot/ardupilot/issues