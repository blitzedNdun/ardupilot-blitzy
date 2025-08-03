# StorageAccess Class API Documentation

## Overview

The `StorageAccess` class provides a type-safe interface for accessing non-volatile storage regions in ArduPilot. This class abstracts the underlying storage implementation and provides consistent access to different storage types including parameters, missions, rally points, fence data, and other persistent configuration data.

The storage system supports both internal flash memory and optional microSD card storage, with automatic management of storage layout and area boundaries. This enables reliable persistence of critical flight data across power cycles while maintaining backwards compatibility with existing storage layouts.

## Table of Contents

- [Class Declaration](#class-declaration)
- [Constructor](#constructor)
- [Public Methods](#public-methods)
  - [Size Query](#size-query)
  - [Block Operations](#block-operations)
  - [Typed Read Operations](#typed-read-operations)
  - [Typed Write Operations](#typed-write-operations)
  - [Advanced Operations](#advanced-operations)
- [Usage Examples](#usage-examples)
- [Safety Considerations](#safety-considerations)
- [Performance Characteristics](#performance-characteristics)

## Class Declaration

```cpp
class StorageAccess {
public:
    // Constructor
    StorageAccess(StorageManager::StorageType _type);
    
    // Size query
    uint16_t size(void) const;
    
    // Block operations
    bool read_block(void *dst, uint16_t src, size_t n) const;
    bool write_block(uint16_t dst, const void* src, size_t n) const;
    
    // Typed read operations
    uint8_t  read_byte(uint16_t loc) const;
    uint8_t  read_uint8(uint16_t loc) const;
    uint16_t read_uint16(uint16_t loc) const;
    uint32_t read_uint32(uint16_t loc) const;
    float    read_float(uint16_t loc) const;
    
    // Typed write operations
    void write_byte(uint16_t loc, uint8_t value) const;
    void write_uint8(uint16_t loc, uint8_t value) const;
    void write_uint16(uint16_t loc, uint16_t value) const;
    void write_uint32(uint16_t loc, uint32_t value) const;
    void write_float(uint16_t loc, float value) const;
    
    // Advanced operations
    bool copy_area(const StorageAccess &source) const;
    bool attach_file(const char *fname, uint16_t size_kbyte);
};
```

## Constructor

### StorageAccess(StorageManager::StorageType _type)

**Brief**: Constructs a StorageAccess object for accessing a specific storage type.

**Details**: The constructor initializes the storage accessor for a particular storage type and calculates the total available storage size by examining all storage areas assigned to the specified type. Multiple storage areas of the same type are automatically concatenated to provide a contiguous address space.

**Parameters**:
- `_type` - The storage type to access. Valid values include:
  - `StorageManager::StorageParam` - Parameter storage for persistent configuration
  - `StorageManager::StorageFence` - Geofence boundary data storage
  - `StorageManager::StorageRally` - Rally point storage for alternate landing sites
  - `StorageManager::StorageMission` - Mission waypoint and command storage
  - `StorageManager::StorageKeys` - Cryptographic key storage
  - `StorageManager::StorageBindInfo` - RC receiver binding information
  - `StorageManager::StorageCANDNA` - CAN device DNA storage
  - `StorageManager::StorageParamBak` - Parameter backup storage

**Note**: This object may be declared on the stack and will not be zero-initialized. The constructor handles all necessary initialization.

**Warning**: Ensure the specified storage type is valid for your hardware configuration. Some storage types may not be available on systems with limited storage capacity.

**Example**:
```cpp
// Create storage accessor for mission data
StorageAccess mission_storage(StorageManager::StorageMission);

// Create storage accessor for parameters
StorageAccess param_storage(StorageManager::StorageParam);
```

## Public Methods

### Size Query

#### uint16_t size(void) const

**Brief**: Returns the total size of storage available for this storage type.

**Details**: This method returns the combined size of all storage areas allocated to the storage type specified in the constructor. The size represents the maximum valid address range for read/write operations.

**Returns**: Total available storage size in bytes

**Note**: The returned size may vary across different hardware platforms due to varying storage layouts optimized for different use cases.

**Example**:
```cpp
StorageAccess param_storage(StorageManager::StorageParam);
uint16_t param_size = param_storage.size();
hal.console->printf("Parameter storage size: %u bytes\n", param_size);
```

### Block Operations

#### bool read_block(void *dst, uint16_t src, size_t n) const

**Brief**: Reads a block of data from storage into a destination buffer.

**Details**: This is the fundamental read operation that handles storage area boundaries automatically. When a read operation spans multiple storage areas, the method transparently handles the boundary crossing and continues reading from the next appropriate area of the same storage type. The operation supports both internal flash storage and optional microSD card storage.

**Parameters**:
- `dst` - Pointer to destination buffer where read data will be stored
- `src` - Source offset within the storage type's address space (0-based)
- `n` - Number of bytes to read

**Returns**: 
- `true` if the read operation completed successfully
- `false` if the read failed due to invalid addresses or I/O errors

**Warning**: Ensure the destination buffer has sufficient space for the requested read size. Buffer overflow may occur if dst buffer is smaller than n bytes.

**Note**: This method handles endianness automatically and works correctly across different storage backends.

**Performance**: Optimized for sequential reads. Random access patterns may have reduced performance on some storage backends.

**Example**:
```cpp
StorageAccess mission_storage(StorageManager::StorageMission);
uint8_t buffer[64];
if (mission_storage.read_block(buffer, 0, sizeof(buffer))) {
    hal.console->printf("Successfully read %u bytes\n", sizeof(buffer));
} else {
    hal.console->printf("Read operation failed\n");
}
```

#### bool write_block(uint16_t dst, const void* src, size_t n) const

**Brief**: Writes a block of data from a source buffer to storage.

**Details**: This is the fundamental write operation that handles storage area boundaries and implements wear leveling strategies. The method automatically manages storage area transitions and ensures data integrity through proper sector alignment and atomic write operations where supported by the underlying storage hardware.

**Parameters**:
- `dst` - Destination offset within the storage type's address space (0-based)
- `src` - Pointer to source buffer containing data to write
- `n` - Number of bytes to write

**Returns**: 
- `true` if the write operation completed successfully
- `false` if the write failed due to invalid addresses, storage exhaustion, or I/O errors

**Warning**: Write operations to flash memory have limited endurance. Minimize unnecessary writes to extend storage lifetime. Critical data should be validated after writing to ensure integrity.

**Note**: For microSD storage, writes are buffered and flushed periodically to improve performance and reduce wear.

**Safety**: Write operations include automatic data validation and error recovery mechanisms to prevent data corruption.

**Example**:
```cpp
StorageAccess param_storage(StorageManager::StorageParam);
const char data[] = "Configuration data";
if (param_storage.write_block(100, data, strlen(data))) {
    hal.console->printf("Write successful\n");
} else {
    hal.console->printf("Write failed\n");
}
```

### Typed Read Operations

#### uint8_t read_byte(uint16_t loc) const
#### uint8_t read_uint8(uint16_t loc) const

**Brief**: Reads a single byte (8-bit unsigned integer) from storage.

**Details**: These methods provide type-safe access to 8-bit data stored in non-volatile memory. `read_uint8()` is an alias for `read_byte()` providing consistent naming with other typed access methods.

**Parameters**:
- `loc` - Storage location offset (0-based) within the storage type's address space

**Returns**: 8-bit unsigned integer value stored at the specified location

**Note**: No bounds checking is performed. Ensure the location is within the valid address range returned by `size()`.

**Example**:
```cpp
StorageAccess config_storage(StorageManager::StorageParam);
uint8_t config_flag = config_storage.read_byte(0);
uint8_t status_byte = config_storage.read_uint8(1);
```

#### uint16_t read_uint16(uint16_t loc) const

**Brief**: Reads a 16-bit unsigned integer from storage.

**Details**: Reads two consecutive bytes from storage and combines them into a 16-bit value using the platform's native endianness. The method handles storage area boundaries automatically if the 16-bit value spans multiple areas.

**Parameters**:
- `loc` - Storage location offset (0-based) where the 16-bit value begins

**Returns**: 16-bit unsigned integer value stored at the specified location

**Warning**: Ensure sufficient space exists at the specified location. Reading beyond storage boundaries results in undefined behavior.

**Note**: Multi-byte reads are atomic at the storage layer to prevent data corruption during concurrent access.

**Example**:
```cpp
StorageAccess rally_storage(StorageManager::StorageRally);
uint16_t waypoint_count = rally_storage.read_uint16(0);
uint16_t altitude_cm = rally_storage.read_uint16(2);
```

#### uint32_t read_uint32(uint16_t loc) const

**Brief**: Reads a 32-bit unsigned integer from storage.

**Details**: Reads four consecutive bytes from storage and combines them into a 32-bit value. This method is commonly used for reading timestamps, large counters, and 32-bit configuration values that require persistence across power cycles.

**Parameters**:
- `loc` - Storage location offset (0-based) where the 32-bit value begins

**Returns**: 32-bit unsigned integer value stored at the specified location

**Performance**: 32-bit reads may be split into multiple hardware operations on some platforms. Consider alignment for optimal performance.

**Example**:
```cpp
StorageAccess mission_storage(StorageManager::StorageMission);
uint32_t mission_timestamp = mission_storage.read_uint32(0);
uint32_t waypoint_mask = mission_storage.read_uint32(4);
```

#### float read_float(uint16_t loc) const

**Brief**: Reads a floating-point value from storage.

**Details**: Reads four consecutive bytes from storage and interprets them as an IEEE 754 single-precision floating-point value. This method is essential for reading navigation parameters, PID gains, and other control system parameters that require floating-point precision.

**Parameters**:
- `loc` - Storage location offset (0-based) where the float value begins

**Returns**: Single-precision floating-point value stored at the specified location

**Warning**: Floating-point values must be properly aligned in storage for correct interpretation. Misaligned reads may produce incorrect values.

**Note**: IEEE 754 format is used consistently across all supported platforms to ensure portability.

**Example**:
```cpp
StorageAccess param_storage(StorageManager::StorageParam);
float p_gain = param_storage.read_float(8);
float max_velocity = param_storage.read_float(12);
hal.console->printf("P gain: %.3f, Max velocity: %.1f\n", p_gain, max_velocity);
```

### Typed Write Operations

#### void write_byte(uint16_t loc, uint8_t value) const
#### void write_uint8(uint16_t loc, uint8_t value) const

**Brief**: Writes a single byte (8-bit unsigned integer) to storage.

**Details**: These methods provide type-safe writing of 8-bit values to non-volatile storage. `write_uint8()` is an alias for `write_byte()` maintaining consistency with the read operations. Both methods ensure atomic write operations at the byte level.

**Parameters**:
- `loc` - Storage location offset (0-based) where the byte will be written
- `value` - 8-bit unsigned integer value to store

**Warning**: Repeated writes to the same location will reduce flash memory endurance. Implement write minimization strategies for frequently updated values.

**Safety**: Write operations include implicit validation to ensure data integrity.

**Example**:
```cpp
StorageAccess status_storage(StorageManager::StorageParam);
status_storage.write_byte(0, 0x42);    // Write configuration flag
status_storage.write_uint8(1, 100);    // Write status value
```

#### void write_uint16(uint16_t loc, uint16_t value) const

**Brief**: Writes a 16-bit unsigned integer to storage.

**Details**: Stores a 16-bit value by writing two consecutive bytes using the platform's native endianness. The write operation is optimized to minimize flash wear through efficient block operations.

**Parameters**:
- `loc` - Storage location offset (0-based) where the 16-bit value will be written
- `value` - 16-bit unsigned integer value to store

**Note**: Multi-byte writes are performed atomically to prevent partial updates during power failures or system resets.

**Example**:
```cpp
StorageAccess fence_storage(StorageManager::StorageFence);
fence_storage.write_uint16(0, 1500);   // Write fence altitude in meters
fence_storage.write_uint16(2, 0xFF00); // Write fence enable flags
```

#### void write_uint32(uint16_t loc, uint32_t value) const

**Brief**: Writes a 32-bit unsigned integer to storage.

**Details**: Stores a 32-bit value by writing four consecutive bytes. This method is commonly used for storing timestamps, large configuration values, and 32-bit counters that must persist across system reboots.

**Parameters**:
- `loc` - Storage location offset (0-based) where the 32-bit value will be written
- `value` - 32-bit unsigned integer value to store

**Performance**: 32-bit writes are optimized for the underlying storage technology. Flash-based storage may use sector optimization.

**Example**:
```cpp
StorageAccess mission_storage(StorageManager::StorageMission);
uint32_t current_time = AP_HAL::millis();
mission_storage.write_uint32(0, current_time);  // Store mission creation time
mission_storage.write_uint32(4, 0x12345678);    // Store mission checksum
```

#### void write_float(uint16_t loc, float value) const

**Brief**: Writes a floating-point value to storage.

**Details**: Stores an IEEE 754 single-precision floating-point value by writing four consecutive bytes. This method is critical for persisting navigation parameters, control gains, and calibration coefficients that require floating-point precision.

**Parameters**:
- `loc` - Storage location offset (0-based) where the float value will be written
- `value` - Single-precision floating-point value to store

**Warning**: Ensure floating-point values are within reasonable ranges for your application. Invalid values (NaN, infinity) should be validated before storage.

**Note**: IEEE 754 format ensures consistent representation across different hardware platforms.

**Example**:
```cpp
StorageAccess param_storage(StorageManager::StorageParam);
param_storage.write_float(8, 1.25f);     // Store P gain
param_storage.write_float(12, 15.5f);    // Store maximum velocity
param_storage.write_float(16, -0.123f);  // Store calibration offset
```

### Advanced Operations

#### bool copy_area(const StorageAccess &source) const

**Brief**: Copies data from another storage area to this storage area.

**Details**: Performs a complete copy operation from the source storage area to the current storage area. The copy operation handles different storage sizes gracefully - when copying from smaller to larger areas, only the source size is copied. When copying from larger to smaller areas, the copy is truncated to fit the destination size. This method is commonly used for parameter backup and restoration operations.

**Parameters**:
- `source` - Reference to the source StorageAccess object from which data will be copied

**Returns**: 
- `true` if the copy operation completed successfully
- `false` if the copy failed due to read/write errors

**Warning**: This operation overwrites all existing data in the destination storage area. Ensure you have appropriate backups before performing copy operations.

**Safety**: The copy operation uses small block sizes (32 bytes) to minimize memory usage and allow for error detection and recovery during the copy process.

**Note**: Copy operations are performed in chunks to accommodate memory-constrained environments and provide progress indication for large storage areas.

**Performance**: Copy speed depends on the underlying storage technology. Flash-to-flash copies are generally fast, while operations involving microSD storage may be slower.

**Example**:
```cpp
// Create storage accessors
StorageAccess param_storage(StorageManager::StorageParam);
StorageAccess backup_storage(StorageManager::StorageParamBak);

// Copy parameters to backup area
if (backup_storage.copy_area(param_storage)) {
    hal.console->printf("Parameter backup successful\n");
} else {
    hal.console->printf("Parameter backup failed\n");
}

// Restore parameters from backup
if (param_storage.copy_area(backup_storage)) {
    hal.console->printf("Parameter restore successful\n");
} else {
    hal.console->printf("Parameter restore failed\n");
}
```

#### bool attach_file(const char *fname, uint16_t size_kbyte)

**Brief**: Attaches a microSD card file as storage backend for this storage area.

**Details**: This method enables using a file on the microSD card as the storage backend instead of the internal flash memory. This is particularly useful for mission storage where large amounts of data may be required. The file is created if it doesn't exist, and existing data from internal storage is copied to initialize the file. The attached file provides buffered write operations with periodic flushing to optimize microSD card performance and longevity.

**Parameters**:
- `fname` - Filename on the microSD card to use for storage
- `size_kbyte` - Size of the storage file in kilobytes (maximum 65535 KB)

**Returns**: 
- `true` if the file was successfully attached and initialized
- `false` if the attachment failed due to file system errors, memory allocation failure, or other I/O issues

**Warning**: Only one file attachment per boot cycle is supported. Subsequent calls to attach_file() will fail. The microSD card must be properly mounted and accessible before calling this method.

**Safety**: The implementation includes error recovery mechanisms and validates file operations to prevent data corruption. Failed writes trigger error messages via the GCS telemetry system.

**Note**: This feature requires `AP_SDCARD_STORAGE_ENABLED` to be compiled in. Not all storage types support file attachment - currently optimized for mission storage.

**Performance**: File-based storage uses a write-back cache with 1KB granularity and periodic flushing to optimize microSD card performance. Dirty blocks are flushed every 1 second when data is available.

**Memory Usage**: The attached file allocates a buffer equal to the specified size in RAM, which may impact available memory for other operations.

**Example**:
```cpp
StorageAccess mission_storage(StorageManager::StorageMission);

// Attach a 32KB mission file on microSD
if (mission_storage.attach_file("/APM/mission.dat", 32)) {
    hal.console->printf("Mission file attached successfully\n");
    hal.console->printf("Available mission storage: %u bytes\n", mission_storage.size());
} else {
    hal.console->printf("Failed to attach mission file\n");
}

// Normal read/write operations now use the attached file
uint8_t mission_data[100];
memset(mission_data, 0x42, sizeof(mission_data));
if (mission_storage.write_block(0, mission_data, sizeof(mission_data))) {
    hal.console->printf("Mission data written to SD card\n");
}
```

## Usage Examples

### Basic Storage Operations

```cpp
#include <StorageManager/StorageManager.h>

void example_basic_operations() {
    // Create storage accessor for parameters
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Query storage size
    uint16_t total_size = param_storage.size();
    hal.console->printf("Parameter storage size: %u bytes\n", total_size);
    
    // Write different data types
    param_storage.write_uint8(0, 42);           // Configuration flag
    param_storage.write_uint16(1, 1500);        // Altitude limit
    param_storage.write_uint32(3, 0x12345678);  // Serial number
    param_storage.write_float(7, 3.14159f);     // PI constant
    
    // Read the same data types
    uint8_t config_flag = param_storage.read_uint8(0);
    uint16_t altitude_limit = param_storage.read_uint16(1);
    uint32_t serial_number = param_storage.read_uint32(3);
    float pi_value = param_storage.read_float(7);
    
    hal.console->printf("Config: %u, Altitude: %u, Serial: 0x%08x, PI: %.5f\n",
                       config_flag, altitude_limit, serial_number, pi_value);
}
```

### Block Operations for Complex Data

```cpp
struct MissionWaypoint {
    uint32_t command;
    float param1;
    float param2;
    float param3;
    float param4;
    int32_t latitude;
    int32_t longitude;
    float altitude;
};

void example_block_operations() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Create a sample waypoint
    MissionWaypoint waypoint = {
        .command = 16,  // MAV_CMD_NAV_WAYPOINT
        .param1 = 0.0f,
        .param2 = 0.0f,
        .param3 = 0.0f,
        .param4 = 0.0f,
        .latitude = -353632620,   // -35.3632620 degrees (scaled)
        .longitude = 1491652370,  // 149.1652370 degrees (scaled)
        .altitude = 100.0f
    };
    
    // Write waypoint to storage
    uint16_t waypoint_offset = 0;
    if (mission_storage.write_block(waypoint_offset, &waypoint, sizeof(waypoint))) {
        hal.console->printf("Waypoint stored successfully\n");
    } else {
        hal.console->printf("Failed to store waypoint\n");
    }
    
    // Read waypoint back from storage
    MissionWaypoint loaded_waypoint;
    if (mission_storage.read_block(&loaded_waypoint, waypoint_offset, sizeof(loaded_waypoint))) {
        hal.console->printf("Loaded waypoint - Lat: %ld, Lon: %ld, Alt: %.1f\n",
                           loaded_waypoint.latitude, 
                           loaded_waypoint.longitude,
                           loaded_waypoint.altitude);
    } else {
        hal.console->printf("Failed to load waypoint\n");
    }
}
```

### Parameter Backup and Restore

```cpp
void example_parameter_backup() {
    StorageAccess param_storage(StorageManager::StorageParam);
    StorageAccess backup_storage(StorageManager::StorageParamBak);
    
    // Create backup of current parameters
    hal.console->printf("Creating parameter backup...\n");
    if (backup_storage.copy_area(param_storage)) {
        hal.console->printf("Parameter backup created successfully\n");
    } else {
        hal.console->printf("Parameter backup failed\n");
        return;
    }
    
    // Simulate parameter corruption by writing invalid data
    hal.console->printf("Simulating parameter corruption...\n");
    for (uint16_t i = 0; i < 100; i++) {
        param_storage.write_byte(i, 0xFF);
    }
    
    // Restore parameters from backup
    hal.console->printf("Restoring parameters from backup...\n");
    if (param_storage.copy_area(backup_storage)) {
        hal.console->printf("Parameter restore successful\n");
    } else {
        hal.console->printf("Parameter restore failed\n");
    }
}
```

### MicroSD Storage Integration

```cpp
void example_sdcard_storage() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Attach SD card file for mission storage
    const char* mission_file = "/APM/large_mission.dat";
    uint16_t mission_size_kb = 64;  // 64KB for large missions
    
    hal.console->printf("Attaching mission file: %s (%u KB)\n", 
                       mission_file, mission_size_kb);
    
    if (mission_storage.attach_file(mission_file, mission_size_kb)) {
        hal.console->printf("Mission file attached successfully\n");
        hal.console->printf("Available mission storage: %u bytes\n", 
                           mission_storage.size());
        
        // Test write performance with large data block
        uint8_t test_data[1024];
        for (uint16_t i = 0; i < sizeof(test_data); i++) {
            test_data[i] = i % 256;
        }
        
        uint32_t start_time = AP_HAL::millis();
        for (uint16_t block = 0; block < 10; block++) {
            uint16_t offset = block * sizeof(test_data);
            if (!mission_storage.write_block(offset, test_data, sizeof(test_data))) {
                hal.console->printf("Write failed at block %u\n", block);
                break;
            }
        }
        uint32_t write_time = AP_HAL::millis() - start_time;
        
        hal.console->printf("Wrote 10KB in %u ms (%.1f KB/s)\n", 
                           write_time, 10000.0f / write_time);
        
    } else {
        hal.console->printf("Failed to attach mission file\n");
        hal.console->printf("Using internal flash storage (%u bytes)\n", 
                           mission_storage.size());
    }
}
```

## Safety Considerations

### Data Integrity Validation

The StorageAccess class implements several mechanisms to ensure data integrity in safety-critical flight systems:

- **Atomic Operations**: Single-byte writes are atomic. Multi-byte operations use block writes to minimize corruption windows during power failures.
- **Error Detection**: All storage operations return status indicators enabling error detection and recovery strategies.
- **Boundary Checking**: Internal boundary validation prevents writes beyond allocated storage areas.
- **Power-Loss Protection**: Storage layouts are designed to minimize data corruption during unexpected power loss events.

### Flash Memory Endurance Management

Flash memory has limited write endurance, making write optimization critical for long-term reliability:

```cpp
// Bad: Frequent unnecessary writes
void bad_practice() {
    StorageAccess storage(StorageManager::StorageParam);
    for (int i = 0; i < 1000; i++) {
        storage.write_uint32(0, i);  // Wearing out same location
    }
}

// Good: Minimize writes and use wear distribution
void good_practice() {
    StorageAccess storage(StorageManager::StorageParam);
    static uint32_t last_value = 0;
    uint32_t new_value = get_current_value();
    
    // Only write if value actually changed
    if (new_value != last_value) {
        storage.write_uint32(0, new_value);
        last_value = new_value;
    }
}
```

### Error Handling Patterns

Robust error handling is essential for safety-critical applications:

```cpp
void safe_storage_operations() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Always check return values for critical operations
    uint8_t critical_data[32];
    bool read_success = param_storage.read_block(critical_data, 0, sizeof(critical_data));
    
    if (!read_success) {
        // Handle read failure - use safe defaults
        hal.console->printf("Critical: Parameter read failed, using defaults\n");
        memset(critical_data, 0, sizeof(critical_data));
        // Initialize with known-safe values
        critical_data[0] = SAFE_DEFAULT_VALUE;
    }
    
    // Validate data integrity after read
    if (validate_parameter_checksum(critical_data)) {
        apply_parameters(critical_data);
    } else {
        hal.console->printf("Critical: Parameter corruption detected\n");
        // Initiate parameter recovery procedure
        recover_parameters_from_backup();
    }
}
```

### Concurrent Access Protection

While StorageAccess objects can be used from multiple threads, proper synchronization is required:

```cpp
// Use HAL semaphores for thread-safe access
static HAL_Semaphore storage_semaphore;

void thread_safe_storage_write() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    WITH_SEMAPHORE(storage_semaphore);
    
    // Critical section - atomic read-modify-write
    uint32_t current_value = param_storage.read_uint32(0);
    current_value++;
    param_storage.write_uint32(0, current_value);
}
```

## Performance Characteristics

### Read Performance

Storage read performance varies by backend and access pattern:

| Operation Type | Internal Flash | MicroSD Card | Notes |
|----------------|---------------|--------------|-------|
| Single byte read | ~1-5 μs | ~10-50 μs | Cache-dependent |
| Block read (32B) | ~5-20 μs | ~50-200 μs | Sequential optimal |
| Block read (1KB) | ~50-200 μs | ~1-5 ms | Sector-aligned best |

### Write Performance  

Write operations have different characteristics and limitations:

| Operation Type | Internal Flash | MicroSD Card | Endurance |
|----------------|---------------|--------------|-----------|
| Single byte write | ~100-500 μs | ~10-50 μs | 10K-100K cycles |
| Block write (32B) | ~200-1000 μs | ~1-10 ms | Sector-dependent |
| Block write (1KB) | ~1-5 ms | ~10-50 ms | Wear leveling |

### Memory Usage

StorageAccess objects have minimal memory footprint:

- **Object size**: ~8 bytes (type + total_size + file pointer)
- **Stack usage**: Minimal for normal operations
- **Heap usage**: Only for microSD file buffers (optional)

### Optimization Guidelines

For optimal performance in real-time flight systems:

1. **Batch Operations**: Use block operations instead of multiple single-byte operations
2. **Sequential Access**: Access storage sequentially when possible for better cache performance
3. **Write Minimization**: Only write when data has actually changed
4. **Alignment**: Align multi-byte values to natural boundaries when possible
5. **Error Handling**: Always check return values and implement appropriate fallback strategies

```cpp
// Optimized storage pattern
void optimized_storage_pattern() {
    StorageAccess storage(StorageManager::StorageParam);
    
    // Read entire parameter block at once
    struct ParameterBlock {
        uint32_t version;
        float gains[4];
        uint16_t limits[8];
        uint8_t flags;
    } params;
    
    // Single block read - more efficient than individual reads
    if (storage.read_block(&params, 0, sizeof(params))) {
        // Process parameters
        validate_and_apply_parameters(&params);
    }
    
    // Later, write back only if changed
    if (parameters_modified) {
        storage.write_block(0, &params, sizeof(params));
    }
}
```

This comprehensive API documentation provides complete coverage of the StorageAccess class functionality, including safety considerations and performance optimization guidelines essential for reliable operation in safety-critical autonomous vehicle systems.