# AP_Mission Library Configuration Guide

## Overview

The AP_Mission library provides comprehensive mission planning and execution capabilities for ArduPilot autonomous vehicles. This guide covers configuration parameters, compile-time options, storage management, capacity planning, and safety considerations for optimal mission system setup.

## Table of Contents

1. [Compile-Time Configuration](#compile-time-configuration)
2. [Runtime Parameters](#runtime-parameters)
3. [Storage Configuration](#storage-configuration)
4. [Capacity Planning](#capacity-planning)
5. [Safety Considerations](#safety-considerations)
6. [Troubleshooting](#troubleshooting)

## Compile-Time Configuration

### Available Compile-Time Options

The AP_Mission library supports several compile-time configuration options defined in `AP_Mission_config.h`:

| Option | Default | Description | Impact |
|--------|---------|-------------|--------|
| `AP_MISSION_ENABLED` | 1 | Enable/disable entire mission system | Disabling saves ~40KB flash, ~8KB RAM |
| `AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED` | 1 | Enable payload place navigation command | Required for precision delivery operations |

### Memory Configuration by Platform

Different hardware platforms have varying memory constraints that affect mission capacity:

```cpp
// Jump command limits based on available memory
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_500
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 100     // High-memory platforms
#else
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 15      // Resource-constrained platforms
#endif
```

**Platform Memory Classes:**
- **HAL_MEM_CLASS_500+**: STM32H7, Linux systems - Support up to 100 jump commands
- **HAL_MEM_CLASS_<500**: STM32F4 and below - Limited to 15 jump commands

### Storage Backend Selection

Mission storage can be configured for different backends:

```cpp
// SD Card storage configuration (ChibiOS platforms)
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#define AP_MISSION_SDCARD_FILENAME "APM/mission.stg"
#else
#define AP_MISSION_SDCARD_FILENAME "mission.stg"
#endif
```

## Runtime Parameters

### Core Mission Parameters

The AP_Mission library exposes three runtime parameters accessible via ground control stations:

#### MIS_TOTAL (Read-Only)
- **Description**: Total number of mission commands loaded
- **Range**: 0-32766
- **Access**: Internal use only (automatically managed)
- **Purpose**: Tracks the total mission item count for validation and navigation

#### MIS_RESTART
- **Description**: Mission restart behavior when entering Auto mode
- **Values**: 
  - `0`: Resume Mission (continue from last executed command)
  - `1`: Restart Mission (begin from first command)
- **Default**: 0 (Resume)
- **Safety Consideration**: Resume mode may cause unexpected behavior if mission was modified between flights

#### MIS_OPTIONS (Bitmask)
- **Description**: Mission behavior options bitmask
- **Bits**:
  - **Bit 0**: Clear Mission on reboot
  - **Bit 1**: Use distance to land calculation on battery failsafe (Plane only)
  - **Bit 2**: Continue After Land (don't disarm after landing if next waypoint is takeoff)
  - **Bit 3**: Don't Zero Counter (preserve jump counters on mission completion)
- **Default**: 0 (all options disabled)
- **Vehicle-Specific Support**:
  - **Copter**: Bits 0, 2
  - **Plane**: Bits 0, 1, 2, 3
  - **Rover/Sub**: Bit 0 only

### Parameter Configuration Examples

```
# Basic configuration - resume mission on Auto mode entry
MIS_RESTART = 0

# Safety configuration - clear mission on reboot
MIS_OPTIONS = 1

# Advanced configuration - continue after landing + preserve jump counters
MIS_OPTIONS = 12  # (Bit 2 + Bit 3 = 4 + 8 = 12)
```

## Storage Configuration

### Storage Architecture

The AP_Mission system uses a multi-tiered storage approach:

1. **Primary Storage**: Internal EEPROM/Flash (always available)
2. **Extended Storage**: SD Card (optional, configured via `BRD_SD_MISSION`)
3. **Storage Format**: Binary packed format with version control

### Storage Layout

```
Storage Memory Layout:
├── Header (4 bytes)
│   ├── Version Number (2 bytes): 0x65AE
│   └── Reserved (2 bytes)
├── Mission Commands (15 bytes each)
│   ├── Command Index (2 bytes)
│   ├── Command ID (2 bytes)
│   ├── Parameter 1 (2 bytes)
│   ├── Command Content (8 bytes)
│   └── Type-specific bits (1 byte)
└── Capacity based on storage size
```

### SD Card Extended Storage

For missions requiring more than ~200 waypoints, SD card storage can be enabled:

```
# Enable SD card mission storage (in kilobytes)
BRD_SD_MISSION = 64    # 64KB = ~4000 mission items

# Storage capacity calculations
# EEPROM: (storage_size - 4) / 15 = max_commands
# 4KB EEPROM: (4096 - 4) / 15 = 272 commands
# 64KB SD: (65536 - 4) / 15 = 4368 commands
```

**SD Card Storage Benefits:**
- Massive mission capacity (thousands of waypoints)
- Persistent storage across firmware updates
- File-based mission backup and transfer

**SD Card Storage Limitations:**
- Requires SD card hardware support
- Potential for storage corruption
- Mission loss if SD card fails

### Version Management

The mission storage system includes automatic version control:

- **Current Version**: `0x65AE` (stored in first 2 bytes)
- **Version Mismatch**: Automatic mission clear on incompatible versions
- **Upgrade Protection**: Version checking prevents data corruption

## Capacity Planning

### Mission Size Calculations

Calculate maximum mission capacity based on storage configuration:

```
Available Storage Calculation:
total_storage_bytes = platform_eeprom_size + sd_card_allocation
header_overhead = 4 bytes
command_size = 15 bytes per command
max_commands = (total_storage_bytes - header_overhead) / command_size

Example Calculations:
┌─────────────────────┬──────────────┬─────────────────┬─────────────┐
│ Platform            │ Storage Size │ Usable Storage  │ Max Commands│
├─────────────────────┼──────────────┼─────────────────┼─────────────┤
│ Pixhawk1 (EEPROM)   │ 4KB          │ 4092 bytes     │ 272         │
│ CubeOrange (EEPROM) │ 16KB         │ 16380 bytes    │ 1092        │
│ With 32KB SD        │ 48KB         │ 49148 bytes    │ 3276        │
│ With 128KB SD       │ 144KB        │ 147452 bytes   │ 9830        │
└─────────────────────┴──────────────┴─────────────────┴─────────────┘
```

### Mission Complexity Limits

Beyond storage capacity, consider computational limits:

| Constraint Type | Limit | Rationale |
|----------------|-------|-----------|
| **DO_JUMP Commands** | 15-100 (platform dependent) | Prevents infinite loops and stack overflow |
| **Jump Iterations** | 32767 maximum | Prevents excessive computation in mission logic |
| **Mission Nesting** | 8 levels maximum | Stack depth limitation for complex missions |
| **History Tracking** | 7 waypoints | Memory allocation for mission resume |

### Performance Considerations

Mission execution performance is affected by:

- **Mission Size**: Larger missions increase lookup time
- **Jump Complexity**: Nested jumps increase computation overhead
- **Storage Backend**: SD card access is slower than EEPROM
- **Mission Validation**: Real-time validation overhead

**Optimization Recommendations:**
- Keep active mission sections under 1000 waypoints
- Minimize DO_JUMP nesting depth
- Use conditional commands instead of complex jump logic
- Prefer EEPROM storage for time-critical missions

## Safety Considerations

### Critical Mission Parameters

Certain mission configurations have safety implications:

#### Mission Restart Behavior (MIS_RESTART)
- **Safety Risk**: Resume mode may continue from unexpected waypoint
- **Mitigation**: Always verify current mission index before flight
- **Recommendation**: Use restart mode (1) for predictable behavior

#### Mission Clear on Boot (MIS_OPTIONS bit 0)
- **Safety Benefit**: Ensures clean mission state after reboot
- **Safety Risk**: May clear intentionally loaded missions
- **Recommendation**: Enable for test flights, disable for operations

#### Continue After Land (MIS_OPTIONS bit 2)
- **Safety Risk**: Vehicle may not disarm after landing
- **Use Case**: Multi-segment missions with takeoff after landing
- **Requirement**: Next waypoint after landing must be takeoff

### Mission Validation Guidelines

Implement these validation procedures:

```
Pre-Flight Mission Validation Checklist:
□ Mission total matches expected waypoint count
□ First waypoint is valid takeoff command
□ Landing sequences are properly configured
□ Jump commands have valid targets and reasonable repeat counts
□ No infinite loops or excessive nesting
□ Altitude limits appropriate for operational area
□ Geofence compatibility verified
□ Emergency procedures (RTL/land) accessible
```

### Storage Safety

Protect against mission corruption:

```
Storage Safety Measures:
□ Regular mission backups to ground station
□ Verify mission upload completion before flight
□ Monitor storage health (SD card errors)
□ Use EEPROM for critical missions
□ Implement mission checksums in planning software
```

### Failsafe Integration

Mission system integrates with vehicle failsafes:

- **Battery Failsafe**: May trigger jump to landing sequence (MIS_OPTIONS bit 1)
- **Radio Failsafe**: Mission continues if in Auto mode
- **GPS Failsafe**: Mission suspended until GPS recovery
- **Geofence**: Mission may be interrupted for boundary compliance

## Troubleshooting

### Common Issues and Solutions

#### Mission Not Loading
```
Symptoms: MIS_TOTAL shows 0 after upload
Possible Causes:
- SD card storage failure (check BRD_SD_MISSION)
- Version mismatch cleared mission
- Storage corruption
- Insufficient storage space

Solutions:
1. Check SD card functionality and reformatting
2. Verify available storage capacity
3. Re-upload mission after storage verification
4. Check for firmware version compatibility
```

#### Mission Stops Unexpectedly
```
Symptoms: Vehicle exits Auto mode or stops mid-mission
Possible Causes:
- Jump command infinite loop
- Invalid waypoint data
- Storage read failure
- Mission validation failure

Solutions:
1. Validate jump command targets and counts
2. Verify waypoint data integrity
3. Check storage backend health
4. Review mission logs for error messages
```

#### Jump Commands Not Working
```
Symptoms: DO_JUMP commands ignored or behave unexpectedly
Possible Causes:
- Jump limit exceeded (15-100 depending on platform)
- Target waypoint invalid
- Jump counter tracking failure

Solutions:
1. Reduce number of jump commands in mission
2. Verify jump targets are valid waypoint indices
3. Use MIS_OPTIONS bit 3 to preserve counters
4. Simplify jump logic to reduce nesting
```

#### Storage Capacity Exceeded
```
Symptoms: Mission upload fails or truncated
Possible Causes:
- Mission too large for available storage
- SD card storage not configured
- Storage fragmentation

Solutions:
1. Enable SD card storage with BRD_SD_MISSION
2. Reduce mission size or split into segments
3. Clear and reinitialize storage
4. Upgrade to higher-capacity hardware
```

### Debug Configuration

Enable additional debugging:

```
Debug Parameters:
LOG_BITMASK: Enable mission logging (bit varies by vehicle)
MIS_OPTIONS: Use bit combinations for testing

Debug Procedures:
1. Enable mission logging before upload
2. Monitor MAVLink messages during upload
3. Verify mission readback matches upload
4. Check storage usage after upload
5. Test mission execution in SITL first
```

### Parameter Validation

Verify parameter settings:

```bash
# Parameter verification commands (via MAVProxy)
param show MIS_*        # Show all mission parameters
param check MIS_TOTAL   # Verify mission count
param set MIS_RESTART 1 # Force mission restart
```

### Storage Diagnostics

Monitor storage health:

```
Storage Health Indicators:
- Successful mission upload/download cycles
- Consistent MIS_TOTAL values across reboots
- No SD card error messages in logs
- Mission execution proceeds without interruption
```

## Advanced Configuration

### Custom Storage Paths

For specialized applications, customize storage paths:

```cpp
// Custom SD card storage path (requires compilation)
#define AP_MISSION_SDCARD_FILENAME "custom/mission.dat"
```

### Memory Optimization

For resource-constrained applications:

```cpp
// Reduce jump command support to save memory
#define AP_MISSION_MAX_NUM_DO_JUMP_COMMANDS 5

// Disable payload place to save flash
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 0
```

### Integration with External Systems

Mission system integration considerations:

- **Ground Control Stations**: Ensure MAVLink protocol compatibility
- **Companion Computers**: Use MAVLink mission protocol for uploads
- **Custom Applications**: Implement proper mission validation
- **Simulation**: Use SITL for mission testing before field deployment

## Conclusion

Proper AP_Mission configuration is critical for safe and reliable autonomous operations. This guide provides the foundation for understanding mission system capabilities, limitations, and best practices. Always validate mission configurations in simulation before field deployment, and implement appropriate safety measures for your specific operational requirements.

For additional support, refer to the ArduPilot documentation wiki and community forums for vehicle-specific mission configuration guidance.