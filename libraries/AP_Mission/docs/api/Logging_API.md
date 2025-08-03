# AP_Mission Logging API Reference

## Overview

The AP_Mission logging system provides comprehensive binary logging capabilities for mission command upload, execution, and troubleshooting. This system integrates with the ArduPilot AP_Logger framework to record detailed mission events for analysis, debugging, and performance monitoring.

The logging system captures two primary categories of mission events:
- **Mission Upload Events (CMD)**: Records all mission commands as they are uploaded to the vehicle
- **Mission Execution Events (MISE)**: Records mission commands as they begin execution during flight

## Binary Log Message Structures

### log_CMD Structure

The `log_CMD` structure is the core binary logging format used for both CMD and MISE message types. It provides a complete record of mission command parameters and location data.

**Source**: `libraries/AP_Mission/LogStructure.h:23-37`

```c
struct PACKED log_CMD {
    LOG_PACKET_HEADER;
    uint64_t time_us;        // Time since system startup (microseconds)
    uint16_t command_total;  // Total number of mission commands
    uint16_t sequence;       // This command's offset in mission
    uint16_t command;        // Command type (MAVLink command ID)
    float param1;            // Parameter 1
    float param2;            // Parameter 2
    float param3;            // Parameter 3
    float param4;            // Parameter 4
    int32_t latitude;        // Command latitude (degrees * 1e7)
    int32_t longitude;       // Command longitude (degrees * 1e7)
    float altitude;          // Command altitude (meters)
    uint8_t frame;           // Frame used for position
};
```

### Field Descriptions

| Field | Type | Units | Description |
|-------|------|-------|-------------|
| `time_us` | uint64_t | Microseconds | System timestamp when message was logged |
| `command_total` | uint16_t | Count | Total number of commands in the mission |
| `sequence` | uint16_t | Index | Zero-based index of this command in the mission |
| `command` | uint16_t | MAV_CMD | MAVLink command identifier (e.g., MAV_CMD_NAV_WAYPOINT=16) |
| `param1` | float | Varies | Command parameter 1 (command-specific meaning) |
| `param2` | float | Varies | Command parameter 2 (command-specific meaning) |
| `param3` | float | Varies | Command parameter 3 (command-specific meaning) |
| `param4` | float | Varies | Command parameter 4 (command-specific meaning) |
| `latitude` | int32_t | degrees * 1e7 | Target latitude in WGS84 coordinate system |
| `longitude` | int32_t | degrees * 1e7 | Target longitude in WGS84 coordinate system |
| `altitude` | float | Meters | Target altitude in specified frame |
| `frame` | uint8_t | Enum | Coordinate frame (MAV_FRAME_*) |

### Message Type Definitions

**Source**: `libraries/AP_Mission/LogStructure.h:5-7`

```c
#define LOG_IDS_FROM_MISSION \
    LOG_MISE_MSG,            \
    LOG_CMD_MSG
```

Two distinct message types use the same binary structure:

#### CMD Message (Mission Upload)
- **Purpose**: Records mission commands during upload from ground control station
- **Logger Message Annotation**: `@LoggerMessage: CMD`
- **Description**: "Uploaded mission command information"
- **Timing**: Generated when mission commands are received and stored

#### MISE Message (Mission Execution)
- **Purpose**: Records mission commands as they begin execution
- **Logger Message Annotation**: `@LoggerMessage: MISE` 
- **Description**: "Executed mission command information; emitted when we start to run an item"
- **Timing**: Generated when mission command execution starts during autonomous flight

## AP_Logger Integration

### Log Structure Registration

The mission logging system integrates with AP_Logger through the `LOG_STRUCTURE_FROM_MISSION` macro:

**Source**: `libraries/AP_Mission/LogStructure.h:55-59`

```c
#define LOG_STRUCTURE_FROM_MISSION      \
        { LOG_CMD_MSG, sizeof(log_CMD), \
      "CMD", "QHHHffffLLfB","TimeUS,CTot,CNum,CId,Prm1,Prm2,Prm3,Prm4,Lat,Lng,Alt,Frame", "s-------DUm-", "F-------GG0-" }, \
        { LOG_MISE_MSG, sizeof(log_CMD), \
      "MISE", "QHHHffffLLfB","TimeUS,CTot,CNum,CId,Prm1,Prm2,Prm3,Prm4,Lat,Lng,Alt,Frame", "s-------DUm-", "F-------GG0-" },
```

### Format String Breakdown

The AP_Logger format strings define the binary structure and metadata:

| Component | Description |
|-----------|-------------|
| `"QHHHffffLLfB"` | Binary format: Q=uint64, H=uint16, f=float, L=int32, B=uint8 |
| `"TimeUS,CTot,CNum,CId,Prm1,Prm2,Prm3,Prm4,Lat,Lng,Alt,Frame"` | Field names |
| `"s-------DUm-"` | Units: s=seconds, D=degrees, U=degrees, m=meters |
| `"F-------GG0-"` | Multipliers: F=1e-6, G=1e-7, 0=1 |

### Message Registration Pattern

To integrate mission logging in vehicle-specific code:

```cpp
// Include mission log structures in vehicle log definitions
#include <AP_Mission/LogStructure.h>

// Register in vehicle's log structure array
const struct LogStructure log_structure[] = {
    // Vehicle-specific messages...
    LOG_STRUCTURE_FROM_MISSION
    // Additional messages...
};
```

### Conditional Logging Control

Mission item logging can be controlled through the LOG_BITMASK parameter:

**Source**: `libraries/AP_Mission/AP_Mission.h:962-963`

```cpp
#if HAL_LOGGING_ENABLED
    uint32_t log_start_mission_item_bit = -1;
#endif
```

**Usage**:
```cpp
// Enable mission item logging by setting appropriate bit
mission.set_log_start_mission_item_bit(19); // Example: use bit 19 in LOG_BITMASK
```

## Logging Mechanisms

### Mission Upload Logging (CMD)

CMD messages are generated during mission upload operations when:
- Ground control station uploads a new mission
- Mission commands are modified or replaced
- Mission validation and storage occurs

**Key Characteristics**:
- One CMD message per mission command uploaded
- Sequential logging preserves mission command order
- Includes complete mission metadata (total command count)

### Mission Execution Logging (MISE)

MISE messages are generated during autonomous mission execution when:
- A new navigation command begins execution
- The mission state machine advances to the next command
- Mission resumption occurs after interruption

**Key Characteristics**:
- Real-time execution logging during flight
- Synchronized with vehicle state changes
- Critical for mission performance analysis

### Logging Performance Characteristics

| Aspect | Specification | Notes |
|--------|---------------|-------|
| **Message Size** | 37 bytes | Fixed size for efficient storage |
| **Logging Rate** | Event-driven | Not periodic - triggered by mission events |
| **Storage Impact** | Low | Minimal due to event-based nature |
| **Timing Precision** | Microsecond | Uses system timestamp for accurate timing |

## Log Analysis and Debugging

### Ground Station Tool Compatibility

The mission logging format is compatible with standard ArduPilot log analysis tools:

#### Mission Planner
- **Log Review Tab**: Displays CMD and MISE messages in chronological order
- **Mission Validation**: Compare uploaded (CMD) vs. executed (MISE) commands
- **Timeline Analysis**: Correlate mission events with vehicle telemetry

#### MAVExplorer
```python
# Load mission logs using pymavlink
from pymavlink import mavutil

# Open log file
mlog = mavutil.mavlink_connection('flight.bin')

# Extract mission upload events
cmd_messages = []
while True:
    msg = mlog.recv_match(type='CMD')
    if msg is None:
        break
    cmd_messages.append(msg)

# Extract mission execution events  
mise_messages = []
mlog.rewind()
while True:
    msg = mlog.recv_match(type='MISE')
    if msg is None:
        break
    mise_messages.append(msg)
```

#### UAV Log Viewer
Web-based log analysis supporting mission event visualization and timeline correlation with flight data.

### Debugging Mission Issues

#### Upload Validation
```python
# Verify mission upload completeness
def validate_mission_upload(cmd_messages):
    if not cmd_messages:
        return "No mission uploaded"
    
    total_commands = cmd_messages[0].CTot
    uploaded_commands = len(cmd_messages)
    
    if uploaded_commands != total_commands:
        return f"Incomplete upload: {uploaded_commands}/{total_commands}"
    
    # Check sequence integrity
    sequences = [msg.CNum for msg in cmd_messages]
    expected = list(range(len(sequences)))
    
    if sequences != expected:
        return f"Sequence mismatch: {sequences} vs {expected}"
    
    return "Upload validation passed"
```

#### Execution Analysis
```python
# Analyze mission execution timing
def analyze_execution_timing(mise_messages):
    execution_times = []
    
    for i in range(len(mise_messages) - 1):
        current = mise_messages[i]
        next_cmd = mise_messages[i + 1]
        
        duration = (next_cmd.TimeUS - current.TimeUS) / 1e6  # Convert to seconds
        execution_times.append({
            'command': current.CId,
            'sequence': current.CNum,
            'duration': duration
        })
    
    return execution_times
```

#### Common Issues and Solutions

| Issue | CMD Log Signature | MISE Log Signature | Solution |
|-------|-------------------|-------------------|----------|
| **Mission Upload Failure** | Missing CMD messages | No MISE messages | Check GCS connection, retry upload |
| **Partial Mission Upload** | Incomplete CMD sequence | Partial MISE execution | Verify mission size limits, check storage |
| **Mission Execution Skipped** | Complete CMD sequence | Missing MISE entries | Check pre-arm conditions, flight mode |
| **Command Parameter Errors** | Invalid param values in CMD | MISE shows default values | Validate mission before upload |

### Performance Monitoring

#### Mission Upload Performance
```python
# Calculate upload rate
def calculate_upload_rate(cmd_messages):
    if len(cmd_messages) < 2:
        return None
    
    start_time = cmd_messages[0].TimeUS
    end_time = cmd_messages[-1].TimeUS
    duration = (end_time - start_time) / 1e6  # seconds
    
    return len(cmd_messages) / duration  # commands per second
```

#### Execution Efficiency
```python
# Measure command execution efficiency
def measure_execution_efficiency(cmd_messages, mise_messages):
    cmd_dict = {msg.CNum: msg for msg in cmd_messages}
    
    efficiency_metrics = []
    for mise in mise_messages:
        if mise.CNum in cmd_dict:
            cmd = cmd_dict[mise.CNum]
            # Compare uploaded vs executed parameters
            param_match = (
                cmd.Prm1 == mise.Prm1 and
                cmd.Prm2 == mise.Prm2 and
                cmd.Prm3 == mise.Prm3 and
                cmd.Prm4 == mise.Prm4
            )
            efficiency_metrics.append({
                'sequence': mise.CNum,
                'parameter_match': param_match,
                'execution_time': mise.TimeUS
            })
    
    return efficiency_metrics
```

## Log Storage and Retrieval

### Storage Backends

Mission logs are stored through the AP_Logger system supporting multiple backends:

| Backend | Description | Capacity | Performance |
|---------|-------------|----------|-------------|
| **DataFlash** | On-board SPI flash memory | 8-32MB | High-rate logging |
| **SD Card** | Removable storage with filesystem | 32GB+ | Sustained logging |
| **MAVLink** | Real-time streaming to GCS | Buffer-limited | Live monitoring |

### Retrieval Methods

#### MAVLink Log Download
```cpp
// Request mission logs via MAVLink
mavlink_log_request_list_t request;
request.target_system = system_id;
request.target_component = component_id;
request.start = 0;  // First log
request.end = 0xFFFF;  // All logs
```

#### Direct SD Card Access
- Physical SD card removal for direct file access
- Log files in binary format (.bin extension)
- Compatible with standard ArduPilot log analysis tools

#### USB/Serial Download
- Direct serial connection for log retrieval
- Mission Planner "Download DataFlash Logs" feature
- Automated log download during maintenance

### Log Retention Policies

Mission logs follow AP_Logger retention policies:
- **Circular buffer**: Oldest logs overwritten when storage full
- **Critical message priority**: Mission events preserved over debug data
- **Configurable rates**: Mission logging can be enabled/disabled independently

## API Usage Examples

### Enable Mission Logging

```cpp
#include <AP_Mission/AP_Mission.h>
#include <AP_Logger/AP_Logger.h>

// Enable mission logging (typically in vehicle setup)
void setup_mission_logging() {
    // Set mission logging bit in LOG_BITMASK
    mission->set_log_start_mission_item_bit(19);
}
```

### Custom Mission Analysis

```cpp
// Example: Log custom mission metrics
void log_mission_performance(const AP_Mission::Mission_Command& cmd) {
    uint64_t now = AP_HAL::micros64();
    
    // Custom analysis logging
    AP::logger().Write("MPER", 
                      "TimeUS,CId,ExecTime,MemUsage", 
                      "s#-B", 
                      "F000",
                      now,
                      cmd.id,
                      execution_time_us,
                      free_memory_bytes);
}
```

### Mission Validation

```cpp
// Validate mission command logging
bool validate_mission_command(const mavlink_mission_item_int_t& item) {
    AP_Mission::Mission_Command cmd;
    
    // Convert MAVLink to internal format
    MAV_MISSION_RESULT result = AP_Mission::mavlink_int_to_mission_cmd(item, cmd);
    
    if (result == MAV_MISSION_ACCEPTED) {
        // Log successful validation
        struct log_CMD log_data;
        log_data.time_us = AP_HAL::micros64();
        log_data.command_total = mission->num_commands();
        log_data.sequence = item.seq;
        log_data.command = item.command;
        // ... populate remaining fields
        
        AP::logger().WriteBlock(&log_data, sizeof(log_data));
        return true;
    }
    
    return false;
}
```

## Integration with Vehicle Systems

### Vehicle-Specific Integration

Each vehicle type integrates mission logging through their respective log structure definitions:

```cpp
// ArduCopter example
#include <AP_Mission/LogStructure.h>

const struct LogStructure Copter::log_structure[] = {
    LOG_COMMON_STRUCTURES,
    LOG_STRUCTURE_FROM_MISSION,
    // Copter-specific messages...
};
```

### Thread Safety

Mission logging operations are thread-safe through the AP_Mission semaphore:

```cpp
// Safe multi-threaded access
HAL_Semaphore& sem = mission->get_semaphore();
WITH_SEMAPHORE(sem);
// Perform mission operations safely
```

### Resource Management

Mission logging is designed for minimal resource impact:
- **Memory**: Fixed-size structures with no dynamic allocation
- **CPU**: Event-driven logging with minimal processing overhead  
- **Storage**: Efficient binary format optimized for embedded systems

## Troubleshooting Guide

### Common Log Analysis Issues

1. **Missing CMD Messages**
   - **Cause**: Mission upload failure or incomplete transfer
   - **Investigation**: Check GCS connection logs, verify mission parameters
   - **Solution**: Retry mission upload, check communication link quality

2. **MISE Without Corresponding CMD**
   - **Cause**: Mission loaded from storage without recent upload
   - **Investigation**: Check mission storage timestamps, compare with CMD logs
   - **Solution**: Normal during mission resume operations

3. **Parameter Mismatches**
   - **Cause**: Mission modification after upload, precision limitations
   - **Investigation**: Compare CMD vs MISE parameter values
   - **Solution**: Verify mission validation, check parameter precision

4. **Timing Anomalies**
   - **Cause**: Clock synchronization issues, system load
   - **Investigation**: Correlate with other timestamped messages
   - **Solution**: Check system clock stability, reduce logging load

### Debug Log Configuration

```cpp
// Enable verbose mission debugging
#define AP_MISSION_DEBUG 1

// Additional debug output during mission operations
void debug_mission_state() {
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Mission state: %d, nav_cmd: %d, do_cmd: %d",
                   mission->state(),
                   mission->get_current_nav_id(),
                   mission->get_current_do_cmd_id());
}
```

---

## References

- **LogStructure.h**: Binary log structure definitions and AP_Logger integration macros
- **AP_Mission.h**: Mission management class with logging integration points
- **AP_Logger Documentation**: Core logging framework documentation
- **MAVLink Protocol**: Mission command format specifications
- **Ground Station Manuals**: Tool-specific log analysis procedures

This documentation provides comprehensive coverage of the AP_Mission logging API, enabling developers to effectively integrate, analyze, and troubleshoot mission logging functionality within the ArduPilot ecosystem.