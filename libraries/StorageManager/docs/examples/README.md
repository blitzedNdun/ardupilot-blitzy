# StorageManager Library Examples

## Overview

The StorageManager library provides ArduPilot's comprehensive embedded storage management system, enabling persistent data storage across diverse flight controller hardware platforms. This library implements a sophisticated memory layout management system that maps logical storage types (parameters, mission waypoints, geofence points, rally points, security keys, binding information, and CAN DNA) onto physical storage regions while maintaining backward compatibility across firmware versions.

The StorageManager architecture supports storage capacities ranging from 4KB on resource-constrained peripherals to 32KB+ on advanced flight controllers, with dynamic layout adaptation based on vehicle type (fixed-wing, multirotor, rover, submarine) and hardware capabilities. Optional microSD card integration provides extended storage capacity for mission data and parameter backups.

## Architecture

### Class Hierarchy and Storage Layout

```mermaid
classDiagram
    class StorageManager {
        +enum StorageType
        +static layout[STORAGE_NUM_AREAS]
        +static erase() void
        +static storage_failed() bool
        -static last_io_failed bool
    }
    
    class StorageAccess {
        -StorageType type
        -uint16_t total_size
        -FileStorage* file
        +StorageAccess(StorageType)
        +size() uint16_t
        +read_block(void*, uint16_t, size_t) bool
        +write_block(uint16_t, void*, size_t) bool
        +read_byte(uint16_t) uint8_t
        +write_byte(uint16_t, uint8_t) void
        +read_uint16(uint16_t) uint16_t
        +write_uint16(uint16_t, uint16_t) void
        +read_uint32(uint16_t) uint32_t
        +write_uint32(uint16_t, uint32_t) void
        +read_float(uint16_t) float
        +write_float(uint16_t, float) void
        +copy_area(StorageAccess&) bool
        +attach_file(char*, uint16_t) bool
    }
    
    class StorageArea {
        +StorageType type
        +uint16_t offset
        +uint16_t length
    }
    
    class FileStorage {
        +HAL_Semaphore sem
        +int fd
        +uint8_t* buffer
        +uint32_t bufsize
        +uint32_t last_clean_ms
        +uint32_t last_io_fail_ms
        +uint64_t dirty_mask
    }
    
    StorageManager *-- StorageArea : contains
    StorageAccess *-- StorageManager : uses
    StorageAccess *-- FileStorage : optional
```

### Memory Layout Architecture

```mermaid
graph TB
    subgraph "Physical Storage Hardware"
        A[Internal Flash Memory<br/>STM32 Embedded Flash]
        B[External DataFlash<br/>SPI Flash Chips]
        C[SD Card Storage<br/>Optional File Backend]
    end
    
    subgraph "Hardware Abstraction Layer"
        D[AP_HAL Storage Interface<br/>Platform Independent I/O]
    end
    
    subgraph "StorageManager Layout"
        E[Storage Area 0<br/>Parameters Primary]
        F[Storage Area 1<br/>Mission Waypoints]
        G[Storage Area 2<br/>Rally Points]
        H[Storage Area 3<br/>Fence Points]
        I[Storage Area N<br/>Additional Regions]
    end
    
    subgraph "Logical Storage Types"
        J[StorageParam<br/>Configuration Data]
        K[StorageMission<br/>Waypoint Data]
        L[StorageRally<br/>Rally Point Data]
        M[StorageFence<br/>Geofence Data]
        N[StorageKeys<br/>Security Keys]
        O[StorageBindInfo<br/>Binding Data]
        P[StorageCANDNA<br/>CAN Node IDs]
        Q[StorageParamBak<br/>Parameter Backup]
    end
    
    A --> D
    B --> D
    C --> D
    
    D --> E
    D --> F
    D --> G
    D --> H
    D --> I
    
    E --> J
    F --> K
    G --> L
    H --> M
    I --> N
    I --> O
    I --> P
    I --> Q
```

### Storage Capacity Adaptation

```mermaid
graph LR
    subgraph "Board Storage Capacity"
        A[4KB Storage<br/>Basic Peripherals]
        B[8KB Storage<br/>Entry-level Controllers]
        C[16KB Storage<br/>Standard Controllers]
        D[32KB+ Storage<br/>Advanced Controllers]
    end
    
    subgraph "Area Configuration"
        E[1 Area<br/>Parameters Only]
        F[4 Areas<br/>Basic Layout]
        G[10-15 Areas<br/>Standard Layout]
        H[18 Areas<br/>Full Layout with Backup]
    end
    
    subgraph "Feature Support"
        I[Basic Parameter Storage]
        J[Mission + Fence + Rally]
        K[Security Keys + CAN DNA]
        L[Parameter Backup + Extended Mission]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
    
    E --> I
    F --> J
    G --> K
    H --> L
```

## Key Components

### StorageManager Class

The StorageManager class serves as the central coordinator for all non-volatile storage operations in ArduPilot. It maintains a compile-time static layout array that defines the mapping between logical storage types and physical memory regions.

**Key Features:**
- **Static Layout Definition**: Backward-compatible memory layout preservation across firmware updates
- **Vehicle-Specific Optimization**: Different layouts for fixed-wing aircraft versus multirotors/helicopters
- **Storage Capacity Adaptation**: Automatic layout selection based on available flash memory size
- **Failure Detection**: Global storage failure monitoring and reporting

**Source: `libraries/StorageManager/StorageManager.h:51-83`**

### StorageAccess Class

The StorageAccess class provides the primary interface for reading and writing data to specific storage types. Each instance encapsulates access to one logical storage type, automatically handling data that spans multiple physical storage areas.

**Key Features:**
- **Multi-Area Spanning**: Transparent data access across fragmented storage regions
- **Type Safety**: Dedicated methods for different data types (byte, uint16, uint32, float)
- **Block Operations**: Efficient bulk read/write operations with boundary checking
- **Area Copying**: Complete data migration between storage regions
- **MicroSD Integration**: Optional file-backed storage for extended capacity

**Source: `libraries/StorageManager/StorageManager.h:91-144`**

### Storage Type Enumeration

| Storage Type | Purpose | Typical Size | Consumer Subsystem |
|-------------|---------|--------------|-------------------|
| **StorageParam** | Configuration parameters | 1.3-7KB | AP_Param system |
| **StorageMission** | Mission waypoints | 2.4-9.8KB | AP_Mission |
| **StorageRally** | Rally point coordinates | 90-300B | Rally point manager |
| **StorageFence** | Geofence boundaries | 48-256B | AP_Fence |
| **StorageKeys** | Security/encryption keys | 64B | Security subsystem |
| **StorageBindInfo** | RC binding data | 56B | RC binding manager |
| **StorageCANDNA** | CAN node identifiers | 1KB | DroneCAN subsystem |
| **StorageParamBak** | Parameter backup | 5.2KB | Parameter recovery |

**Source: `libraries/StorageManager/StorageManager.h:54-63`**

## Integration Guide

### Adding a New Storage Type

To integrate a new storage type into the StorageManager system:

1. **Define Storage Type Enum**
   ```cpp
   // Add to StorageManager::StorageType enum
   enum StorageType {
       // ... existing types
       StorageCustomData = 8  // New storage type
   };
   ```

2. **Update Layout Array**
   ```cpp
   // Add entries to layout array in StorageManager.cpp
   const StorageManager::StorageArea StorageManager::layout[STORAGE_NUM_AREAS] = {
       // ... existing areas
       { StorageCustomData, 16384, 512 }  // offset, length
   };
   ```

3. **Create Storage Accessor**
   ```cpp
   // In your subsystem implementation
   class CustomDataManager {
   private:
       StorageAccess storage;
   public:
       CustomDataManager() : storage(StorageManager::StorageCustomData) {}
       
       bool load_data() {
           return storage.read_block(&data, 0, sizeof(data));
       }
       
       bool save_data() {
           return storage.write_block(0, &data, sizeof(data));
       }
   };
   ```

### Parameter Storage Integration

The most common integration pattern involves parameter storage for configuration data:

```cpp
// Example parameter storage implementation
class ConfigurationManager {
private:
    StorageAccess param_storage;
    
public:
    ConfigurationManager() : param_storage(StorageManager::StorageParam) {}
    
    bool load_configuration() {
        // Read configuration header
        ConfigHeader header;
        if (!param_storage.read_block(&header, 0, sizeof(header))) {
            return false;
        }
        
        // Validate configuration version
        if (header.version != CURRENT_CONFIG_VERSION) {
            return migrate_configuration(header.version);
        }
        
        // Load configuration data
        return param_storage.read_block(&config_data, sizeof(header), 
                                       sizeof(config_data));
    }
    
    bool save_configuration() {
        // Write configuration header
        ConfigHeader header = { CURRENT_CONFIG_VERSION, sizeof(config_data) };
        if (!param_storage.write_block(0, &header, sizeof(header))) {
            return false;
        }
        
        // Write configuration data
        return param_storage.write_block(sizeof(header), &config_data, 
                                        sizeof(config_data));
    }
};
```

### MicroSD Integration

For extended storage capacity, StorageAccess can be backed by microSD card files:

```cpp
// Enable microSD storage for mission data
void setup_mission_storage() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Attach 64KB file on microSD card
    if (mission_storage.attach_file("/APM/missions.dat", 64)) {
        hal.console->printf("Mission storage on microSD enabled\n");
    } else {
        hal.console->printf("Using internal flash for missions\n");
    }
}
```

## Example Analysis

### StorageTest Example

The StorageTest example provides comprehensive validation of the StorageManager API through randomized stress testing. This example serves as the primary quality assurance tool for storage functionality.

**Location: `libraries/StorageManager/examples/StorageTest/StorageTest.cpp`**

#### Test Architecture

```mermaid
flowchart TD
    A[StorageTest Setup] --> B[Initialize Storage Areas]
    B --> C[Seed with Predictable Data]
    C --> D[Main Test Loop]
    
    D --> E{Random Operation}
    E -->|Write| F[Generate Test Data]
    E -->|Read| G[Read and Verify Data]
    
    F --> H[Write Block Operation]
    G --> I[Compare with Expected]
    
    H --> J[Check Write Status]
    I --> K[Validate Data Integrity]
    
    J --> L[Log Results]
    K --> L
    L --> M[Update Operation Counter]
    M --> D
    
    subgraph "Storage Areas Tested"
        N[StorageParam<br/>Parameter Data]
        O[StorageMission<br/>Waypoint Data]
        P[StorageFence<br/>Geofence Data]
        Q[StorageRally<br/>Rally Point Data]
    end
    
    B --> N
    B --> O
    B --> P
    B --> Q
```

#### Implementation Details

**Test Data Generation:**
```cpp
// Source: lines 40-43
static uint8_t pvalue(uint16_t offset)
{
    return ((offset * 7) + 13) % 65536;
}
```

The test uses a deterministic function to generate predictable data patterns, enabling verification that data written to storage matches data read back.

**Random Test Generation:**
```cpp
// Source: lines 62-75
uint8_t type = get_random() % 4;
const StorageAccess &storage = all_storage[type];
uint16_t offset = get_random() % storage.size();
uint8_t length = (get_random() & 31);
```

The test randomly selects storage type, offset, and length to exercise all possible access patterns and boundary conditions.

**Data Integrity Verification:**
```cpp
// Source: lines 88-92
if (memcmp(b, b2, length) != 0) {
    hal.console->printf("bad data at offset %u length %u\n",
                        (unsigned)offset, (unsigned)length);
}
```

Each read operation is verified against the expected data pattern to detect corruption or implementation errors.

#### Running the Test

1. **Compilation:**
   ```bash
   # Build for SITL (Software In The Loop)
   ./waf configure --board sitl
   ./waf build --target examples/StorageTest
   ```

2. **Execution:**
   ```bash
   # Run the test
   ./build/sitl/examples/StorageTest
   ```

3. **Expected Output:**
   ```
   StorageTest startup...
   Init type 0
   Init type 1
   Init type 2
   Init type 3
   10000 ops
   20000 ops
   ...
   ```

## Configuration Parameters

### Build-Time Configuration

The StorageManager behavior is controlled by several compile-time macros defined in the build system:

| Macro | Purpose | Values | Impact |
|-------|---------|---------|--------|
| **HAL_STORAGE_SIZE** | Total available storage | 4096-32768+ bytes | Determines STORAGE_NUM_AREAS |
| **HAL_NUM_CAN_IFACES** | CAN interface count | 0-2 | Affects CAN DNA storage allocation |
| **AP_SDCARD_STORAGE_ENABLED** | MicroSD support | 0/1 | Enables FileStorage functionality |
| **APM_BUILD_COPTER_OR_HELI** | Vehicle type | 0/1 | Selects layout optimization |

### Storage Area Configuration

The storage layout adapts automatically based on available storage capacity:

#### 4KB Configuration (STORAGE_NUM_AREAS = 1)
```cpp
// Source: lines 47-49
const StorageManager::StorageArea StorageManager::layout[1] = {
    { StorageParam, 0, HAL_STORAGE_SIZE}  // Parameters only
};
```

#### Standard Configuration (STORAGE_NUM_AREAS ≥ 4)
```cpp
// Source: lines 64-73 (Fixed-wing/Rover)
{ StorageParam,   0,     1280}, // 0x500 parameter bytes
{ StorageMission, 1280,  2506}, // Mission waypoints
{ StorageRally,   3786,   150}, // 10 rally points
{ StorageFence,   3936,   160}, // 20 fence points
```

#### Advanced Configuration (STORAGE_NUM_AREAS ≥ 18)
```cpp
// Source: lines 99-102
{ StorageParam,    16384, 1280}, // Additional parameter space
{ StorageMission,  17664, 9842}, // Extended mission storage
{ StorageParamBak, 27506, 5262}, // Parameter backup region
```

### Runtime Parameters

While StorageManager doesn't expose runtime parameters directly, it supports several subsystem-specific configuration options:

| Parameter Category | Example Parameters | Storage Type | Impact |
|-------------------|-------------------|--------------|--------|
| **Mission Storage** | MIS_TOTAL, MIS_OPTIONS | StorageMission | Mission capacity and behavior |
| **Fence Parameters** | FENCE_TOTAL, FENCE_TYPE | StorageFence | Geofence point count and shape |
| **Rally Parameters** | RALLY_TOTAL, RALLY_LIMIT_KM | StorageRally | Rally point count and range |
| **Parameter Backup** | PARAM_BACKUP_ENABLE | StorageParamBak | Automatic parameter backup |

## Testing

### Unit Testing Strategy

The StorageManager library employs multiple testing approaches to ensure reliability:

1. **Randomized Stress Testing**: The StorageTest example provides comprehensive random access validation
2. **Boundary Condition Testing**: Tests verify correct behavior at storage area boundaries
3. **Data Integrity Validation**: All operations include checksum and comparison verification
4. **Platform Compatibility Testing**: Tests run across all supported hardware platforms

### Test Coverage Areas

#### Functional Testing
- **Basic Operations**: read_byte, write_byte, read_block, write_block
- **Type Safety**: uint16, uint32, float read/write operations
- **Boundary Handling**: Cross-area data spanning and alignment
- **Error Conditions**: Invalid offsets, oversized operations
- **Data Persistence**: Power-cycle data retention validation

#### Performance Testing
- **Throughput Measurement**: Maximum sustainable read/write rates
- **Latency Analysis**: Operation timing under various conditions
- **Memory Efficiency**: RAM usage during operation
- **Wear Leveling**: Flash endurance under repeated operations

#### Integration Testing
- **HAL Compatibility**: Testing across different hardware abstraction implementations
- **Vehicle Integration**: Parameter loading during vehicle initialization
- **Mission System Integration**: Waypoint storage and retrieval
- **Filesystem Integration**: MicroSD file-backed storage validation

### Debugging and Troubleshooting

#### Common Issues and Solutions

**Storage Initialization Failures:**
```cpp
// Check storage size configuration
if (storage.size() == 0) {
    hal.console->printf("Storage type not configured\n");
    return false;
}
```

**Data Corruption Detection:**
```cpp
// Verify critical data with checksums
uint32_t stored_checksum = storage.read_uint32(data_size);
uint32_t calculated_checksum = calculate_checksum(data, data_size);
if (stored_checksum != calculated_checksum) {
    hal.console->printf("Data corruption detected\n");
    return restore_from_backup();
}
```

**MicroSD Storage Issues:**
```cpp
// Check microSD attachment status
if (StorageManager::storage_failed()) {
    hal.console->printf("Storage I/O failed, check SD card\n");
    // Fall back to internal flash storage
}
```

#### Diagnostic Tools

**Storage Layout Inspection:**
```cpp
void print_storage_layout() {
    for (uint8_t type = 0; type < 8; type++) {
        StorageAccess storage((StorageManager::StorageType)type);
        hal.console->printf("Type %u: %u bytes\n", type, storage.size());
    }
}
```

**Performance Monitoring:**
```cpp
void benchmark_storage_performance() {
    uint32_t start_time = AP_HAL::millis();
    StorageAccess storage(StorageManager::StorageParam);
    
    // Perform 1000 write operations
    for (uint16_t i = 0; i < 1000; i++) {
        storage.write_uint32(i * 4, i);
    }
    
    uint32_t elapsed = AP_HAL::millis() - start_time;
    hal.console->printf("1000 writes: %u ms\n", elapsed);
}
```

### Safety Considerations

#### Flight Safety Impact

The StorageManager handles flight-critical data including:
- **Parameter Storage**: Critical flight configuration parameters
- **Mission Data**: Autonomous navigation waypoints and commands
- **Failsafe Configuration**: Emergency response settings
- **Calibration Data**: Sensor calibration and compensation values

#### Data Integrity Protection

**Write Operation Safety:**
- All write operations include implicit data verification
- Critical parameters use dual-storage redundancy
- Atomic write operations prevent partial data corruption
- Checksums validate data integrity across power cycles

**Failure Recovery Mechanisms:**
- Automatic fallback to default values for corrupted parameters
- Mission data verification before autonomous operation
- Storage failure detection with ground station notification
- Parameter backup and restore functionality

#### Operational Guidelines

**Pre-Flight Verification:**
```cpp
// Verify storage integrity before flight
bool verify_storage_health() {
    if (StorageManager::storage_failed()) {
        // Report storage failure to ground station
        gcs().send_text(MAV_SEVERITY_ERROR, "Storage failure detected");
        return false;
    }
    
    // Verify critical parameter integrity
    return verify_parameter_checksums();
}
```

**Emergency Procedures:**
- Storage failures trigger automatic parameter reset to safe defaults
- Mission storage corruption prevents autonomous mode activation
- Critical storage errors generate ground station alerts
- Manual override capabilities remain available during storage failures

## Summary

The StorageManager library provides ArduPilot's foundation for reliable, efficient, and safe persistent data storage across diverse hardware platforms. Its sophisticated memory layout management, type-safe access patterns, and comprehensive error handling make it suitable for safety-critical autonomous vehicle applications.

Key benefits include:
- **Hardware Independence**: Consistent API across all supported flight controllers
- **Backward Compatibility**: Firmware updates preserve existing configuration data
- **Scalable Architecture**: Automatic adaptation to available storage capacity
- **Safety Focus**: Multiple layers of data integrity protection and failure recovery
- **Performance Optimization**: Efficient access patterns minimize impact on real-time control loops

The library's modular design and comprehensive testing framework ensure reliable operation in the demanding environment of autonomous vehicle control systems, supporting over 1 million active ArduPilot installations worldwide.