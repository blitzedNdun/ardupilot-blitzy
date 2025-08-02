# AP_Mission Configuration API Reference

## Overview

The AP_Mission library provides a comprehensive mission planning and execution system for ArduPilot autonomous vehicles. This document covers the complete configuration system including compile-time feature flags, board-specific options, storage configuration, build system integration, and resource management patterns.

**Configuration Philosophy**: AP_Mission follows ArduPilot's modular architecture principles, allowing precise control over enabled features to optimize memory usage and processing overhead for different hardware platforms and deployment scenarios.

## Table of Contents

1. [Core Configuration Macros](#core-configuration-macros)
2. [Build System Integration](#build-system-integration)
3. [Board-Specific Configuration](#board-specific-configuration)
4. [Memory and Resource Management](#memory-and-resource-management)
5. [Storage Configuration](#storage-configuration)
6. [Feature Gating and Dependencies](#feature-gating-and-dependencies)
7. [HAL Integration Patterns](#hal-integration-patterns)
8. [Troubleshooting Guide](#troubleshooting-guide)
9. [Examples and Use Cases](#examples-and-use-cases)

## Core Configuration Macros

### Primary Mission Control

#### AP_MISSION_ENABLED
```cpp
#ifndef AP_MISSION_ENABLED
#define AP_MISSION_ENABLED 1
#endif
```

**Purpose**: Master enable/disable flag for the entire AP_Mission subsystem.

**Default Value**: `1` (enabled)

**Resource Impact**: 
- **RAM Usage**: ~8-12KB when enabled (varies by configuration)
- **Flash Usage**: ~25-40KB code space
- **CPU Impact**: Background mission processing at ~10Hz

**Build Integration**:
```cpp
#if AP_MISSION_ENABLED
    // Mission-dependent code
    mission->update();
#endif
```

**Disable Scenarios**:
- Resource-constrained platforms (< 256KB RAM)
- Manual-only flight applications
- Custom control systems not requiring waypoint navigation

**Dependencies**: When disabled, affects:
- MAVLink mission protocol handlers
- Auto flight modes requiring waypoint navigation
- Mission-based failsafe actions

#### AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
```cpp
#ifndef AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
#endif
```

**Purpose**: Controls payload placement navigation command support (MAV_CMD_NAV_PAYLOAD_PLACE).

**Default Value**: `1` (enabled)

**Resource Impact**:
- **RAM Usage**: ~500 bytes additional structures
- **Flash Usage**: ~2-3KB specialized payload handling code
- **Features**: Precision landing, cargo delivery operations

**Use Cases**:
- Cargo delivery drones
- Precision agriculture applications
- Search and rescue payload deployment

**Disable Rationale**:
- General aviation applications
- Racing/sport configurations
- Platforms without payload mechanisms

### Memory-Based Configuration

#### AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS
```cpp
#ifndef AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_500
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 100
#else
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 15
#endif
#endif
```

**Purpose**: Configures maximum number of DO_JUMP commands trackable simultaneously.

**Memory Classes**:
- **HAL_MEM_CLASS_500+**: 100 jump commands (high-memory platforms)
- **< HAL_MEM_CLASS_500**: 15 jump commands (resource-constrained)

**Memory Impact**: Each jump tracking entry uses 4 bytes:
```cpp
struct jump_tracking_struct {
    uint16_t index;           // 2 bytes
    int16_t num_times_run;    // 2 bytes
};
```

**Configuration Override**:
```cpp
// Custom configuration for specific applications
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 50
```

## Build System Integration

### Conditional Compilation Patterns

#### Basic Feature Testing
```cpp
#if AP_MISSION_ENABLED
void setup_mission_subsystem() {
    mission = new AP_Mission(cmd_start_fn, cmd_verify_fn, mission_complete_fn);
    mission->init();
}
#endif
```

#### Advanced Feature Dependencies
```cpp
#if AP_MISSION_ENABLED && AP_SCRIPTING_ENABLED
bool mission_supports_scripting() {
    return mission->contains_item(MAV_CMD_NAV_SCRIPT_TIME);
}
#endif
```

### waf Build System Integration

#### Build Configuration Files
```python
# In libraries/AP_Mission/wscript
def configure(cfg):
    cfg.define('AP_MISSION_ENABLED', 1)
    if cfg.options.enable_payload_place:
        cfg.define('AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED', 1)
```

#### Board-Specific Overrides
```python
# In boards/board_name.py
def configure_env(cfg, env):
    if env.BOARD_CLASS == 'minimal':
        cfg.define('AP_MISSION_ENABLED', 0)
```

#### Feature Matrix Generation
```bash
# Query enabled features
./waf configure --board=MatekH743 --enable-checking
./waf build --target=bin/arducopter
```

## Board-Specific Configuration

### Platform Categories

#### High-Performance Platforms
```cpp
// CubePilot, Pixhawk 6X, etc.
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS && HAL_MEM_CLASS >= HAL_MEM_CLASS_1000
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 100
#endif
```

**Resource Allocation**:
- **RAM**: 12-16KB mission subsystem
- **Flash**: 40-50KB with all features
- **Storage**: 32KB+ EEPROM/Flash for missions

#### Mid-Range Platforms
```cpp
// Pixhawk 4, CubeOrange, etc.
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_500
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 50
#endif
```

#### Resource-Constrained Platforms
```cpp
// ESP32, minimal STM32F4, etc.
#if HAL_MEM_CLASS < HAL_MEM_CLASS_500
#define AP_MISSION_ENABLED 0  // Disable missions entirely
// OR
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 5  // Minimal capability
#endif
```

### HAL Backend Configuration

#### ChibiOS/STM32 Platforms
```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#define AP_MISSION_SDCARD_FILENAME "APM/mission.stg"
// Use optimized EEPROM storage
#define AP_MISSION_EEPROM_STORAGE_ENABLED 1
#endif
```

#### Linux Companion Computers
```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_LINUX
#define AP_MISSION_SDCARD_FILENAME "mission.stg"
// Use filesystem-based storage
#define AP_MISSION_FILESYSTEM_STORAGE_ENABLED 1
#endif
```

#### SITL Development Environment
```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
// Enable all features for testing
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
// Unlimited resources in simulation
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 1000
#endif
```

## Memory and Resource Management

### Memory Usage Analysis

#### Static Memory Allocation
```cpp
class AP_Mission {
private:
    Mission_Command _nav_cmd;     // ~64 bytes - current navigation command
    Mission_Command _do_cmd;      // ~64 bytes - current do command
    Mission_Command _resume_cmd;  // ~64 bytes - resume position
    
    // Jump tracking array
    jump_tracking_struct _jump_tracking[AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS];
    // Size: AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS * 4 bytes
    
    // Waypoint history for resume capability
    uint16_t _wp_index_history[AP_MISSION_MAX_WP_HISTORY]; // 7 * 2 = 14 bytes
};
```

#### Dynamic Memory Considerations
- **No Dynamic Allocation**: AP_Mission uses only static memory allocation
- **Storage Access**: Uses StorageManager for persistent parameter storage
- **Thread Safety**: Employs HAL_Semaphore for multi-thread protection

### Resource Scaling by Configuration

| Configuration | RAM Usage | Flash Usage | Max Missions | Jump Commands |
|---------------|-----------|-------------|--------------|---------------|
| **Full Featured** | 12-16KB | 40-50KB | 1000+ waypoints | 100 jumps |
| **Standard** | 8-12KB | 25-35KB | 500 waypoints | 50 jumps |
| **Minimal** | 4-6KB | 15-20KB | 100 waypoints | 15 jumps |
| **Disabled** | 0KB | 0KB | No mission support | N/A |

### Performance Characteristics

#### CPU Impact by Update Rate
```cpp
// Mission update frequency and CPU load
void AP_Mission::update() {
    // Recommended call rate: 10-50Hz
    // CPU usage: 0.1-0.5% on 400MHz ARM Cortex-M7
    // Higher rates improve responsiveness but increase overhead
}
```

#### Storage Performance
- **EEPROM Access**: 1-5ms per command read/write
- **SD Card Access**: 10-50ms per bulk operation
- **Mission Upload**: ~100ms for 100 waypoint mission via MAVLink

## Storage Configuration

### Storage Backend Selection

#### EEPROM-Based Storage (Default)
```cpp
#define AP_MISSION_EEPROM_VERSION 0x65AE
#define AP_MISSION_EEPROM_COMMAND_SIZE 15

// Storage layout in EEPROM
// Offset 0: Version header (4 bytes)
// Offset 4: Command count (2 bytes)
// Offset 6: Commands (15 bytes each)
```

**Advantages**:
- Fast access (< 1ms per command)
- No filesystem dependencies
- Power-loss safe with proper implementation

**Limitations**:
- Limited capacity (typically 4-32KB)
- Wear leveling considerations
- No human-readable format

#### SD Card Storage
```cpp
#if AP_SDCARD_STORAGE_ENABLED
#define AP_MISSION_SDCARD_FILENAME "APM/mission.stg"

bool AP_Mission::failed_sdcard_storage() const {
    return _failed_sdcard_storage;
}
#endif
```

**Advantages**:
- Large capacity (gigabytes)
- Human-readable mission files possible
- Easy mission sharing between vehicles

**Considerations**:
- Slower access (10-100ms)
- Filesystem corruption risk
- Requires SD card hardware

### Storage Format Configuration

#### Packed Binary Format
```cpp
#define AP_MISSION_EEPROM_COMMAND_SIZE 15  // bytes per command

struct PackedContent {
    // Optimized packing for 15-byte storage constraint
    // Uses Float16_t for space efficiency where precision allows
    uint8_t data[AP_MISSION_EEPROM_COMMAND_SIZE];
};
```

#### Version Management
```cpp
#define AP_MISSION_EEPROM_VERSION 0x65AE

void AP_Mission::check_eeprom_version() {
    // Automatic migration between storage format versions
    // Ensures backward compatibility across firmware updates
}
```

## Feature Gating and Dependencies

### Mission Command Dependencies

#### Scripting Integration
```cpp
#if AP_SCRIPTING_ENABLED
    // Enable scripting-based navigation commands
    case MAV_CMD_NAV_SCRIPT_TIME:
        return start_command_nav_script_time(cmd);
#endif
```

#### Camera/Gimbal Integration
```cpp
#if AP_CAMERA_ENABLED
    case MAV_CMD_DO_DIGICAM_CONFIGURE:
    case MAV_CMD_DO_DIGICAM_CONTROL:
        return start_command_camera(cmd);
#endif
```

#### Gripper/Payload Integration
```cpp
#if AP_GRIPPER_ENABLED
    case MAV_CMD_DO_GRIPPER:
        return start_command_do_gripper(cmd);
#endif
```

### Vehicle-Specific Dependencies

#### Copter-Specific Commands
```cpp
#if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
    case MAV_CMD_NAV_TAKEOFF:
        // Multirotor-specific takeoff behavior
        return start_command_nav_takeoff_copter(cmd);
#endif
```

#### Plane-Specific Commands
```cpp
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    case MAV_CMD_NAV_LAND:
        // Fixed-wing landing patterns
        return start_command_nav_land_plane(cmd);
#endif
```

### Conditional Feature Compilation

#### Complex Dependencies
```cpp
#if AP_MISSION_ENABLED && AP_CAMERA_ENABLED && AP_MOUNT_ENABLED
bool mission_camera_mount_control() {
    // Only available when all subsystems enabled
    return mission->contains_item(MAV_CMD_DO_MOUNT_CONTROL);
}
#endif
```

## HAL Integration Patterns

### Hardware Abstraction Layer Interface

#### Storage Manager Integration
```cpp
#include <StorageManager/StorageManager.h>

class AP_Mission {
private:
    static StorageAccess _storage;
    
    bool write_cmd_to_storage(uint16_t index, const Mission_Command& cmd) {
        // Uses HAL storage interface for persistence
        return _storage.write_block(index * AP_MISSION_EEPROM_COMMAND_SIZE, 
                                   &cmd, sizeof(cmd));
    }
};
```

#### Semaphore Integration
```cpp
#include <AP_HAL/AP_HAL.h>

class AP_Mission {
private:
    static HAL_Semaphore _rsem;
    
public:
    HAL_Semaphore &get_semaphore() {
        return _rsem;  // Allow external thread synchronization
    }
};
```

### Platform-Specific Optimizations

#### ARM Cortex-M Optimization
```cpp
#if defined(__ARM_ARCH) && (__ARM_ARCH >= 7)
    // Use ARM-specific optimized memory operations
    #define MISSION_MEMCPY_OPTIMIZED 1
#endif
```

#### SIMD Optimization Patterns
```cpp
#if defined(__ARM_NEON__) || defined(__SSE2__)
    // Vector operations for bulk mission processing
    void bulk_mission_transform(Mission_Command* commands, size_t count);
#endif
```

### Board Configuration Integration

#### Automatic Feature Detection
```cpp
void configure_mission_features() {
#if HAL_WITH_UAVCAN
    // Enable CAN-based mission commands
    enable_uavcan_mission_support();
#endif

#if AP_AHRS_NAVEKF3_AVAILABLE
    // Enable advanced navigation commands
    enable_ekf3_dependent_commands();
#endif
}
```

## Troubleshooting Guide

### Common Configuration Issues

#### Mission Not Starting
```cpp
// Diagnostic checks
#if AP_MISSION_ENABLED == 0
    #error "AP_Mission disabled - cannot start mission"
#endif

// Runtime validation
if (!AP::mission()) {
    // Mission subsystem not initialized
    gcs().send_text(MAV_SEVERITY_ERROR, "Mission: subsystem disabled");
}
```

#### Memory Exhaustion
```bash
# Check memory usage during build
arm-none-eabi-size build/MatekH743/bin/arducopter.elf

# Look for mission-related symbols
arm-none-eabi-nm build/MatekH743/bin/arducopter.elf | grep mission
```

#### Storage Failures
```cpp
#if AP_SDCARD_STORAGE_ENABLED
if (mission->failed_sdcard_storage()) {
    gcs().send_text(MAV_SEVERITY_WARNING, 
                   "Mission: SD card storage failed, using EEPROM");
}
#endif
```

### Debug Configuration Options

#### Verbose Logging
```cpp
#if HAL_LOGGING_ENABLED
void AP_Mission::set_log_start_mission_item_bit(uint32_t bit) {
    // Enable detailed mission logging
    log_start_mission_item_bit = bit;
}
#endif
```

#### Development Testing
```cpp
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // Enable additional validation in SITL
    #define AP_MISSION_DEBUG_ENABLED 1
    #define AP_MISSION_VALIDATE_ALL_COMMANDS 1
#endif
```

### Performance Troubleshooting

#### High CPU Usage
```cpp
// Reduce mission update rate
void slow_mission_update() {
    static uint32_t last_update_ms = 0;
    uint32_t now = AP_HAL::millis();
    
    if (now - last_update_ms > 200) {  // 5Hz instead of 10Hz
        mission->update();
        last_update_ms = now;
    }
}
```

#### Memory Fragmentation
```cpp
// Check for memory leaks
void monitor_mission_memory() {
    static size_t baseline_free = hal.util->available_memory();
    size_t current_free = hal.util->available_memory();
    
    if (current_free < baseline_free - 1024) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Mission: potential memory leak detected");
    }
}
```

## Examples and Use Cases

### Minimal Configuration Example

#### Resource-Constrained Platform
```cpp
// In AP_Mission_config.h for minimal platform
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 0
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 5

// Disable advanced features
#define AP_MISSION_SCRIPTING_SUPPORT 0
#define AP_MISSION_TERRAIN_FOLLOWING 0
```

```cpp
// In vehicle code
#if AP_MISSION_ENABLED
void setup_minimal_mission() {
    // Basic waypoint navigation only
    mission = new AP_Mission(simple_cmd_start, simple_cmd_verify, mission_done);
    mission->init();
    
    // Limit mission complexity
    if (mission->num_commands() > 20) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Mission too complex for this platform");
        mission->clear();
    }
}
#endif
```

### Full-Featured Configuration

#### High-End Platform Setup
```cpp
// In AP_Mission_config.h for advanced platform
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 100

// Enable all advanced features
#define AP_MISSION_TERRAIN_FOLLOWING 1
#define AP_MISSION_PRECISION_LANDING 1
```

```cpp
// In vehicle code
void setup_advanced_mission() {
    mission = new AP_Mission(advanced_cmd_start, advanced_cmd_verify, mission_complete);
    mission->init();
    
    // Enable comprehensive logging
    mission->set_log_start_mission_item_bit(LOG_BITMASK_BIT_MISSION);
    
    // Configure for complex missions
    mission->set_force_resume(true);  // Always resume on restart
}
```

### Custom Application Integration

#### Delivery Drone Configuration
```cpp
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1  // Essential for delivery

// Custom command validation
bool validate_delivery_mission(const AP_Mission::Mission_Command& cmd) {
#if AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
    if (cmd.id == MAV_CMD_NAV_PAYLOAD_PLACE) {
        // Validate delivery parameters
        return validate_delivery_location(cmd.content.location);
    }
#endif
    return true;
}
```

#### Racing/Aerobatic Configuration
```cpp
#define AP_MISSION_ENABLED 1
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 0  // Not needed for racing
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 50  // Moderate complexity

// Focus on speed and agility
void setup_racing_mission() {
    mission = new AP_Mission(racing_cmd_start, racing_cmd_verify, race_complete);
    
    // Optimize for quick waypoint transitions
    mission->set_speed_target(20.0);  // 20 m/s racing speed
}
```

## Configuration Best Practices

### Platform Selection Guidelines

1. **Memory Budget Planning**:
   - Reserve 10-15KB RAM for full mission functionality
   - Plan 30-50KB flash storage for complete feature set
   - Consider EEPROM requirements (16-32KB for mission storage)

2. **Feature Prioritization**:
   - Enable only required mission command types
   - Consider vehicle-specific command requirements
   - Balance functionality vs. resource constraints

3. **Build System Integration**:
   - Use board-specific configuration files
   - Implement feature dependency checking
   - Provide clear error messages for misconfigurations

4. **Testing and Validation**:
   - Test mission functionality on target hardware
   - Validate memory usage under peak mission complexity
   - Verify storage persistence across power cycles

### Security Considerations

#### Mission Validation
```cpp
bool validate_mission_security(const AP_Mission::Mission_Command& cmd) {
    // Implement mission security policies
    if (cmd.id == MAV_CMD_NAV_WAYPOINT) {
        // Check if waypoint is within allowed geographic bounds
        return geofence_check(cmd.content.location);
    }
    return true;
}
```

#### Storage Protection
```cpp
void protect_mission_storage() {
    // Enable mission storage checksums
    mission->enable_storage_validation(true);
    
    // Implement mission backup strategies
    mission->backup_to_secondary_storage();
}
```

This comprehensive configuration reference provides complete documentation for customizing AP_Mission functionality across diverse hardware platforms and application requirements. The modular design enables optimal resource utilization while maintaining the flexibility needed for complex autonomous vehicle operations.

---

**Version**: ArduPilot 4.5+  
**Last Updated**: 2024  
**Dependencies**: AP_HAL, StorageManager, AP_Param  
**Source Files**: `libraries/AP_Mission/AP_Mission_config.h`, `libraries/AP_Mission/AP_Mission.h`