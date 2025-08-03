# StorageManager Library API Documentation

## Overview

The StorageManager library provides a comprehensive non-volatile storage management system for ArduPilot, enabling backward-compatible mapping of storage offsets to available storage across diverse hardware platforms. The library implements a layered architecture that abstracts hardware-specific storage implementations while maintaining data integrity and supporting multiple storage backends including embedded flash memory, EEPROM, and SD card storage.

### Key Features

- **Hardware Abstraction**: Platform-independent storage access across different flight controller hardware
- **Memory Layout Management**: Efficient organization of storage areas for different data types
- **Backward Compatibility**: Maintains compatibility with older firmware storage layouts
- **Multi-Backend Support**: Supports both embedded storage and SD card file storage
- **Type-Safe Access**: Provides typed read/write operations for various data formats
- **Safety-Critical Design**: Implements robust error handling and data validation for flight-critical systems

## Architecture Overview

The StorageManager library consists of two primary classes working together to provide comprehensive storage management:

```mermaid
classDiagram
    class StorageManager {
        +enum StorageType
        +static erase() void
        +static storage_failed() bool
        -static last_io_failed bool
        -static layout[] StorageArea
    }
    
    class StorageAccess {
        +StorageAccess(StorageType)
        +size() uint16_t
        +read_block(void*, uint16_t, size_t) bool
        +write_block(uint16_t, void*, size_t) bool
        +read_byte(uint16_t) uint8_t
        +read_uint16(uint16_t) uint16_t
        +read_uint32(uint16_t) uint32_t
        +read_float(uint16_t) float
        +write_byte(uint16_t, uint8_t) void
        +write_uint16(uint16_t, uint16_t) void
        +write_uint32(uint16_t, uint32_t) void
        +write_float(uint16_t, float) void
        +copy_area(StorageAccess&) bool
        +attach_file(char*, uint16_t) bool
        -type StorageType
        -total_size uint16_t
        -file* FileStorage
    }
    
    class StorageArea {
        +type StorageType
        +offset uint16_t
        +length uint16_t
    }
    
    StorageManager --> StorageArea : contains
    StorageAccess --> StorageManager : uses
    StorageAccess "friend" --> StorageManager
```

### Storage Type Hierarchy

The system organizes data into distinct storage types, each optimized for specific use cases:

```mermaid
graph TB
    subgraph "Storage Type Categories"
        A[StorageParam<br/>Parameter Data]
        B[StorageFence<br/>Geofence Points]
        C[StorageRally<br/>Rally Points]
        D[StorageMission<br/>Mission Waypoints]
        E[StorageKeys<br/>Security Keys]
        F[StorageBindInfo<br/>Binding Information]
        G[StorageCANDNA<br/>CAN Node DNA]
        H[StorageParamBak<br/>Parameter Backup]
    end
    
    subgraph "Memory Layout"
        I[Area 0] --> A
        J[Area 1] --> B
        K[Area 2] --> C
        L[Area 3] --> D
        M[Area 4] --> E
        N[Area 5] --> F
        O[Area 6] --> G
        P[Area 7] --> H
    end
    
    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style C fill:#e8f5e8
    style D fill:#fff3e0
```

## Memory Layout Architecture

### Dynamic Layout Sizing

The StorageManager adapts its memory layout based on available hardware storage capacity, ensuring optimal utilization across different platforms:

| Storage Capacity | Areas | Configuration | Typical Hardware |
|-----------------|-------|---------------|------------------|
| **32KB+** | 18 areas | Full feature set with backup | Advanced flight controllers |
| **16KB** | 15 areas | Extended features | Standard Pixhawk |
| **15KB** | 11-12 areas | Optimized for OSD boards | Specialized controllers |
| **8KB** | 10 areas | Reduced feature set | Basic flight controllers |
| **4KB** | 4 areas | Minimal configuration | Resource-constrained |
| **<4KB** | 1 area | Parameters only | Peripheral devices |

### Storage Layout Examples

#### Standard Configuration (Copter/Heli)
```
Offset Range    | Type          | Size   | Purpose
0x0000-0x05FF  | StorageParam  | 1536B  | Primary parameters
0x0600-0x0F75  | StorageMission| 2422B  | Mission waypoints
0x0F76-0x1015  | StorageRally  | 90B    | Rally points (6 points)
0x1016-0x1045  | StorageFence  | 48B    | Fence points (6 points)
```

#### Extended Configuration (Plane/Rover)
```
Offset Range    | Type          | Size   | Purpose
0x0000-0x04FF  | StorageParam  | 1280B  | Primary parameters
0x0500-0x0ED9  | StorageMission| 2506B  | Mission waypoints
0x0EDA-0x0F6F  | StorageRally  | 150B   | Rally points (10 points)
0x0F70-0x100F  | StorageFence  | 160B   | Fence points (20 points)
```

## Class Reference

### StorageManager Class

The `StorageManager` class serves as the central coordinator for storage layout management and provides static utility functions for storage operations.

#### Public Interface

##### Storage Type Enumeration

```cpp
enum StorageType {
    StorageParam   = 0,    ///< Parameter storage for configuration values
    StorageFence   = 1,    ///< Geofence boundary points
    StorageRally   = 2,    ///< Rally point coordinates for failsafe actions
    StorageMission = 3,    ///< Mission waypoint data
    StorageKeys    = 4,    ///< Cryptographic keys for security
    StorageBindInfo= 5,    ///< Radio binding information
    StorageCANDNA  = 6,    ///< CAN bus device DNA identification
    StorageParamBak = 7    ///< Parameter backup area
};
```

**Storage Type Descriptions:**
- **StorageParam**: Primary parameter storage containing system configuration, tuning values, and operational settings
- **StorageFence**: Geofence data including circular and polygon boundary definitions for safety containment
- **StorageRally**: Rally point coordinates used as alternate landing sites during failsafe conditions
- **StorageMission**: Complete mission data including waypoints, commands, and conditional logic
- **StorageKeys**: Security-related data including encryption keys and authentication tokens
- **StorageBindInfo**: Radio receiver binding information and protocol-specific configuration
- **StorageCANDNA**: CAN bus device identification data for network management
- **StorageParamBak**: Backup parameter storage for system recovery operations

##### Static Methods

```cpp
/**
 * @brief Erase entire storage area
 * 
 * @details Performs complete erasure of all storage areas, resetting the system
 *          to factory defaults. This operation is irreversible and should only
 *          be used for complete system reset or initialization.
 * 
 * @warning This operation will destroy all stored parameters, mission data,
 *          and configuration. Ensure critical data is backed up before calling.
 * 
 * @note This is a safety-critical operation that may affect vehicle behavior
 */
static void erase(void);

/**
 * @brief Check storage system health status
 * 
 * @details Returns the current health status of the storage system based on
 *          the most recent I/O operations. Used for monitoring storage integrity
 *          and detecting hardware failures.
 * 
 * @return true if the last storage operation failed, false if successful
 * 
 * @note Critical for failsafe operations - persistent storage failures may
 *       indicate hardware problems requiring immediate attention
 */
static bool storage_failed(void);
```

### StorageAccess Class

The `StorageAccess` class provides type-specific access to storage areas, implementing the primary interface for reading and writing persistent data.

#### Constructor

```cpp
/**
 * @brief Construct a storage accessor for specific storage type
 * 
 * @details Creates a StorageAccess instance configured for the specified storage
 *          type. The constructor calculates total available space across all
 *          storage areas matching the requested type.
 * 
 * @param[in] _type Storage type identifier from StorageManager::StorageType enum
 * 
 * @note This object may be declared on the stack and is not zero-initialized
 * @warning Ensure the storage type is valid before performing operations
 */
StorageAccess(StorageManager::StorageType _type);
```

#### Size and Capacity Methods

```cpp
/**
 * @brief Get total size of accessible storage
 * 
 * @details Returns the combined size of all storage areas allocated to this
 *          storage type, providing the maximum addressable space for data operations.
 * 
 * @return Total accessible storage size in bytes
 * 
 * @note Size may vary between hardware platforms based on available storage
 */
uint16_t size(void) const;
```

#### Block-Level Access Methods

```cpp
/**
 * @brief Read data block from storage
 * 
 * @details Performs block read operation from the specified offset within the
 *          storage type's allocated space. Handles spanning across multiple
 *          storage areas transparently.
 * 
 * @param[out] dst Destination buffer for read data
 * @param[in] src Source offset within storage type's address space
 * @param[in] n Number of bytes to read
 * 
 * @return true if read operation completed successfully, false on error
 * 
 * @warning Ensure destination buffer has sufficient capacity for requested data
 * @note Critical for parameter loading during system initialization
 */
bool read_block(void *dst, uint16_t src, size_t n) const;

/**
 * @brief Write data block to storage
 * 
 * @details Performs block write operation to the specified offset within the
 *          storage type's allocated space. Implements wear leveling and 
 *          cross-area boundary handling.
 * 
 * @param[in] dst Destination offset within storage type's address space
 * @param[in] src Source data buffer
 * @param[in] n Number of bytes to write
 * 
 * @return true if write operation completed successfully, false on error
 * 
 * @warning Write failures may indicate hardware problems or storage exhaustion
 * @note Changes are typically committed immediately to non-volatile storage
 */
bool write_block(uint16_t dst, const void* src, size_t n) const;
```

#### Type-Specific Read Methods

```cpp
/**
 * @brief Read single byte from storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @return Byte value from storage location
 * 
 * @note Convenience method for single-byte access operations
 */
uint8_t read_byte(uint16_t loc) const;

/**
 * @brief Read unsigned 8-bit integer from storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @return 8-bit unsigned integer value from storage
 * 
 * @note Alias for read_byte() providing explicit type semantics
 */
uint8_t read_uint8(uint16_t loc) const;

/**
 * @brief Read unsigned 16-bit integer from storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @return 16-bit unsigned integer value from storage (little-endian)
 * 
 * @note Handles endianness conversion automatically
 */
uint16_t read_uint16(uint16_t loc) const;

/**
 * @brief Read unsigned 32-bit integer from storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @return 32-bit unsigned integer value from storage (little-endian)
 * 
 * @note Critical for parameter IDs and large numeric values
 */
uint32_t read_uint32(uint16_t loc) const;

/**
 * @brief Read IEEE 754 single-precision float from storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @return Single-precision floating-point value from storage
 * 
 * @warning Ensure proper alignment for optimal performance
 * @note Used extensively for tuning parameters and configuration values
 */
float read_float(uint16_t loc) const;
```

#### Type-Specific Write Methods

```cpp
/**
 * @brief Write single byte to storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @param[in] value Byte value to store
 * 
 * @note Immediate write to non-volatile storage
 */
void write_byte(uint16_t loc, uint8_t value) const;

/**
 * @brief Write unsigned 8-bit integer to storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @param[in] value 8-bit unsigned integer value to store
 * 
 * @note Alias for write_byte() providing explicit type semantics
 */
void write_uint8(uint16_t loc, uint8_t value) const;

/**
 * @brief Write unsigned 16-bit integer to storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @param[in] value 16-bit unsigned integer value to store
 * 
 * @note Handles endianness conversion automatically
 */
void write_uint16(uint16_t loc, uint16_t value) const;

/**
 * @brief Write unsigned 32-bit integer to storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @param[in] value 32-bit unsigned integer value to store
 * 
 * @note Essential for parameter storage and large configuration values
 */
void write_uint32(uint16_t loc, uint32_t value) const;

/**
 * @brief Write IEEE 754 single-precision float to storage
 * 
 * @param[in] loc Byte offset within storage type's address space
 * @param[in] value Single-precision floating-point value to store
 * 
 * @warning Critical for flight control parameters - ensure value validity
 * @note Changes take effect immediately in non-volatile storage
 */
void write_float(uint16_t loc, float value) const;
```

#### Advanced Operations

```cpp
/**
 * @brief Copy data from another storage area
 * 
 * @details Implements efficient block-wise copying between storage areas of
 *          potentially different types. Supports partial copies when source
 *          area is smaller than destination.
 * 
 * @param[in] source Source StorageAccess object to copy from
 * @return true if copy operation completed successfully, false on error
 * 
 * @note Used for parameter backup and restoration operations
 * @warning Destination data will be overwritten completely
 */
bool copy_area(const StorageAccess &source) const;

/**
 * @brief Attach external file storage (SD card support)
 * 
 * @details Attaches a file on the SD card as storage backend for this storage
 *          type, enabling expanded storage capacity beyond embedded limitations.
 *          Only available when AP_SDCARD_STORAGE_ENABLED is defined.
 * 
 * @param[in] fname Filename on SD card for storage
 * @param[in] size_kbyte File size in kilobytes (maximum 64KB)
 * @return true if file attachment successful, false on error
 * 
 * @note Limited to one attachment per boot cycle
 * @warning SD card failures may cause data loss - monitor storage_failed()
 */
bool attach_file(const char *fname, uint16_t size_kbyte);
```

## Safety-Critical Considerations

### Data Integrity Protection

The StorageManager implements multiple layers of protection for safety-critical flight data:

#### Hardware Failure Detection
- **I/O Monitoring**: Continuous monitoring of storage operation success/failure status
- **Health Reporting**: `storage_failed()` method provides real-time storage health indication
- **Automatic Retry**: Failed operations trigger automatic retry mechanisms with backoff
- **Graceful Degradation**: System continues operation with reduced functionality during storage failures

#### Data Validation Mechanisms
- **Boundary Checking**: All read/write operations validate address ranges and data sizes
- **Cross-Area Handling**: Transparent handling of data spanning multiple storage areas
- **Type Safety**: Strong typing prevents incorrect data format storage and retrieval
- **Atomic Operations**: Block-level operations ensure data consistency during power failures

### Failsafe Integration Points

The storage system integrates with ArduPilot's comprehensive failsafe architecture:

```mermaid
graph TD
    A[Parameter Load Failure] --> B[Default Parameter Loading]
    C[Mission Storage Failure] --> D[Mission Mode Disabled]
    E[Rally Point Read Error] --> F[Home Position Fallback]
    G[Storage Hardware Failure] --> H[Ground Control Alert]
    
    B --> I[Safe Flight Operation]
    D --> I
    F --> I
    H --> J[Operator Intervention Required]
    
    style A fill:#ffebee
    style C fill:#ffebee
    style E fill:#ffebee
    style G fill:#ffebee
    style I fill:#e8f5e8
    style J fill:#fff3e0
```

#### Critical Failure Responses
- **Parameter Storage Failure**: System loads factory defaults and notifies ground control
- **Mission Storage Failure**: Autonomous missions disabled, manual control maintained
- **Rally Point Corruption**: Fallback to home position for failsafe actions
- **Persistent Storage Errors**: Alert generation and limitation of storage-dependent features

### Performance and Timing Constraints

#### Real-Time Considerations
- **Non-Blocking Operations**: Storage access designed to minimize impact on control loops
- **Background Processing**: SD card file operations use background task scheduling
- **Priority Management**: Critical parameter access prioritized over non-essential data
- **Timeout Protection**: All storage operations include timeout mechanisms

#### Resource Management
- **Memory Efficiency**: Minimal RAM usage through direct storage access patterns
- **Wear Leveling**: Automatic wear distribution for flash memory longevity
- **Buffer Management**: Efficient buffering for SD card operations with dirty page tracking
- **Cache Optimization**: Strategic caching of frequently accessed configuration data

## Usage Examples

### Basic Parameter Storage

```cpp
// Create storage accessor for parameters
StorageAccess param_storage(StorageManager::StorageParam);

// Read a floating-point parameter
float pid_gain = param_storage.read_float(0x100);

// Update parameter value
param_storage.write_float(0x100, 2.5f);

// Check total available parameter space
uint16_t param_space = param_storage.size();
```

### Mission Data Management

```cpp
// Access mission storage
StorageAccess mission_storage(StorageManager::StorageMission);

// Read waypoint data structure
struct waypoint_t {
    float lat, lon, alt;
    uint16_t command;
} waypoint;

mission_storage.read_block(&waypoint, offset, sizeof(waypoint));

// Write new mission data
mission_storage.write_block(offset, &waypoint, sizeof(waypoint));
```

### Storage Health Monitoring

```cpp
// Monitor storage system health
if (StorageManager::storage_failed()) {
    // Handle storage failure condition
    gcs().send_text(MAV_SEVERITY_ERROR, "Storage failure detected");
    
    // Switch to degraded operation mode
    enable_safe_mode();
}
```

### Parameter Backup Operations

```cpp
// Create backup of parameters
StorageAccess param_storage(StorageManager::StorageParam);
StorageAccess backup_storage(StorageManager::StorageParamBak);

// Perform backup copy
if (backup_storage.copy_area(param_storage)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Parameter backup completed");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Parameter backup failed");
}
```

### SD Card Storage Expansion

```cpp
// Attach SD card file for extended mission storage
StorageAccess mission_storage(StorageManager::StorageMission);

if (mission_storage.attach_file("mission.dat", 64)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Extended mission storage available");
} else {
    gcs().send_text(MAV_SEVERITY_WARNING, "SD card storage unavailable");
}
```

## Integration Patterns

### AP_Param Integration

The StorageManager works closely with the AP_Param system for parameter management:

```cpp
// Parameter system uses StorageManager for persistence
StorageAccess *AP_Param::storage = new StorageAccess(StorageManager::StorageParam);

// Parameter loading during initialization
AP_Param::load_all();

// Parameter saving during configuration changes
AP_Param::save_all();
```

### Mission Planning Integration

```cpp
// Mission library uses dedicated storage area
StorageAccess mission_storage(StorageManager::StorageMission);

// Load mission from storage during initialization
AP_Mission::load();

// Save mission changes from ground control station
AP_Mission::write_mission_item(index, mission_item);
```

### Geofence System Integration

```cpp
// Geofence system accesses dedicated fence storage
StorageAccess fence_storage(StorageManager::StorageFence);

// Load fence points during system startup
AC_Fence::load_fence_from_storage();

// Update fence configuration from parameters
AC_Fence::save_fence_to_storage();
```

## Performance Characteristics

### Storage Access Patterns

| Operation Type | Typical Latency | Throughput | Use Case |
|---------------|----------------|------------|----------|
| **Single Parameter Read** | 10-50μs | N/A | Real-time parameter access |
| **Parameter Block Write** | 100-500μs | 2-10KB/s | Configuration updates |
| **Mission Item Access** | 20-100μs | N/A | Waypoint navigation |
| **SD Card Block Write** | 1-10ms | 100KB/s+ | Extended data logging |

### Memory Usage Optimization

- **Zero Dynamic Allocation**: All storage structures use static allocation
- **Minimal RAM Footprint**: Typically <1KB RAM usage for storage management
- **Efficient Addressing**: Direct offset calculation without complex indexing
- **Optimized Data Structures**: Packed structures minimize storage requirements

## Platform Compatibility

### Supported Hardware Platforms

| Platform | Storage Backend | Typical Capacity | Features |
|----------|----------------|------------------|----------|
| **STM32F4/F7/H7** | Internal Flash | 4-32KB | Hardware abstraction |
| **ESP32** | NVS Flash | 4-16KB | WiFi configuration |
| **Linux** | File System | Unlimited | Development/SITL |
| **ChibiOS** | FRAM/EEPROM | 4-32KB | Real-time operation |

### Cross-Platform Considerations

- **Endianness Handling**: Automatic little-endian conversion on all platforms
- **Alignment Requirements**: Proper data alignment for optimal performance
- **Storage Technology**: Transparent handling of different storage types (Flash, EEPROM, FRAM)
- **Power Management**: Safe shutdown procedures to prevent data corruption

## Error Handling and Diagnostics

### Error Detection Mechanisms

```cpp
// Storage operation with error checking
if (!storage_access.write_block(offset, data, size)) {
    // Handle write failure
    log_storage_error("Write operation failed");
    
    // Check overall storage health
    if (StorageManager::storage_failed()) {
        // Escalate to system-level error handling
        trigger_storage_failsafe();
    }
}
```

### Diagnostic Tools Integration

- **MAVLink Integration**: Storage health reporting via telemetry
- **Log File Integration**: Detailed storage operation logging
- **Ground Station Alerts**: Real-time error notification system
- **Debug Output**: Comprehensive debug information for troubleshooting

## Migration and Versioning

### Backward Compatibility Strategy

The StorageManager maintains backward compatibility across firmware versions through:

- **Layout Versioning**: Storage area layouts versioned for compatibility tracking
- **Migration Support**: Automatic data migration during firmware updates
- **Fallback Handling**: Graceful handling of unknown or corrupted storage formats
- **Default Value Support**: Safe fallback to default values for missing parameters

### Storage Layout Evolution

```mermaid
graph LR
    A[Legacy Layout<br/>v1.0] --> B[Migration Logic<br/>Data Conversion]
    B --> C[Current Layout<br/>v2.0]
    C --> D[Future Layout<br/>v3.0]
    
    E[Compatibility Layer] --> A
    E --> C
    E --> D
    
    style E fill:#e1f5fe
    style B fill:#fff3e0
```

This comprehensive API documentation provides complete coverage of the StorageManager library's architecture, public interfaces, safety considerations, and integration patterns. The documentation serves as both a reference for developers and a guide for safe, efficient use of the storage management system in safety-critical autonomous vehicle applications.

## See Also

- **AP_Param Documentation**: Parameter system integration patterns
- **AP_Mission Documentation**: Mission storage implementation details  
- **Hardware Abstraction Layer (HAL)**: Low-level storage interface implementation
- **Safety and Failsafe Systems**: Integration with ArduPilot's safety architecture
- **Performance Monitoring**: Storage health monitoring and diagnostics