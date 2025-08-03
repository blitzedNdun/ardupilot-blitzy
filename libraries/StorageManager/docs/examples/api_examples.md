# StorageManager API Usage Examples

## Overview

The ArduPilot StorageManager provides a hardware abstraction layer for persistent storage operations across different storage types including parameters, missions, fence definitions, rally points, encryption keys, and binding information. This documentation provides comprehensive examples for all StorageManager and StorageAccess methods with detailed error handling patterns and best practices.

## Table of Contents

1. [Storage Architecture Overview](#storage-architecture-overview)
2. [Basic API Usage](#basic-api-usage)
3. [Block Operations](#block-operations)
4. [Typed Helper Methods](#typed-helper-methods)
5. [Area Copy Operations](#area-copy-operations)
6. [MicroSD File Storage](#microsd-file-storage)
7. [Error Handling Patterns](#error-handling-patterns)
8. [Performance Considerations](#performance-considerations)
9. [Safety-Critical Usage](#safety-critical-usage)

## Storage Architecture Overview

### Storage Types

The StorageManager supports multiple storage types, each optimized for specific data categories:

```cpp
/**
 * @brief Enumeration of supported storage types in ArduPilot
 * 
 * Each storage type is allocated specific regions of non-volatile memory
 * with layout optimized for backwards compatibility and efficient access.
 * 
 * @note Storage layouts vary based on vehicle type and available storage size
 * @warning Modifying storage layouts requires careful consideration of backwards compatibility
 */
enum StorageType {
    StorageParam   = 0,  ///< Vehicle parameters and configuration data
    StorageFence   = 1,  ///< Geofence boundary definitions
    StorageRally   = 2,  ///< Rally point coordinates for emergency landing
    StorageMission = 3,  ///< Mission waypoints and command sequences
    StorageKeys    = 4,  ///< Encryption keys and security credentials
    StorageBindInfo= 5,  ///< RC receiver binding information
    StorageCANDNA  = 6,  ///< CAN bus device network addressing
    StorageParamBak = 7  ///< Parameter backup region for recovery
};
```

### Memory Layout Examples

The storage layout adapts to available memory size:

```cpp
/**
 * @brief Example storage layouts for different hardware configurations
 * 
 * These layouts ensure backwards compatibility while maximizing
 * available space for each storage type based on vehicle requirements.
 */

// Large memory configuration (32KB+ storage)
const StorageArea layout_large[] = {
    { StorageParam,   0,     1536}, // 0x600 parameter bytes
    { StorageMission, 1536,  2422}, // Mission data
    { StorageRally,   3958,    90}, // 6 rally points
    { StorageFence,   4048,    48}, // 6 fence points
    { StorageParam,   4096,  1280}, // Extended parameters
    { StorageRally,   5376,   300}, // Additional rally points
    { StorageFence,   5676,   256}, // Extended fence data
    { StorageMission, 5932,  2132}, // Extended mission storage
    { StorageKeys,    8064,    64}, // Security keys
    { StorageBindInfo,8128,    56}, // Binding information
    // Additional areas for larger storage...
};

// Minimal configuration (4KB storage)
const StorageArea layout_minimal[] = {
    { StorageParam,   0,     4096}  // Parameters only
};
```

## Basic API Usage

### StorageAccess Constructor

```cpp
/**
 * @brief Create a StorageAccess object for specific storage type
 * 
 * The constructor calculates total available storage across all
 * memory areas allocated to the specified storage type.
 * 
 * @param _type Storage type to access
 * 
 * @note Object may be declared on stack - not zero-initialized
 * @warning Ensure storage type is valid before use
 */

// Example: Parameter storage access
StorageAccess param_storage(StorageManager::StorageParam);

// Example: Mission storage access
StorageAccess mission_storage(StorageManager::StorageMission);

// Example: Multiple storage type access
StorageAccess fence_storage(StorageManager::StorageFence);
StorageAccess rally_storage(StorageManager::StorageRally);

// Check available storage size
uint16_t param_size = param_storage.size();
uint16_t mission_size = mission_storage.size();

printf("Parameter storage: %u bytes\n", param_size);
printf("Mission storage: %u bytes\n", mission_size);
```

### Storage Size Information

```cpp
/**
 * @brief Query available storage space for capacity planning
 * 
 * This example demonstrates how to check storage availability
 * before performing operations that require specific amounts of space.
 */

void check_storage_capacity() {
    StorageAccess param_storage(StorageManager::StorageParam);
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Get total available space
    uint16_t param_capacity = param_storage.size();
    uint16_t mission_capacity = mission_storage.size();
    
    // Calculate usage estimates
    const uint16_t PARAM_SIZE_ESTIMATE = sizeof(float) * 500; // ~500 parameters
    const uint16_t MISSION_ITEM_SIZE = 15; // Typical mission item size
    
    // Check if we have sufficient space
    if (param_capacity >= PARAM_SIZE_ESTIMATE) {
        printf("Parameter storage sufficient: %u/%u bytes\n", 
               PARAM_SIZE_ESTIMATE, param_capacity);
    } else {
        printf("WARNING: Parameter storage limited: %u/%u bytes\n",
               PARAM_SIZE_ESTIMATE, param_capacity);
    }
    
    uint16_t max_waypoints = mission_capacity / MISSION_ITEM_SIZE;
    printf("Maximum waypoint capacity: %u waypoints\n", max_waypoints);
}
```

## Block Operations

### Reading Data Blocks

```cpp
/**
 * @brief Read data blocks with comprehensive error handling
 * 
 * The read_block() method provides the foundation for all read operations,
 * handling storage area boundaries and cross-area reads transparently.
 * 
 * @param dst Destination buffer for read data
 * @param src Source offset within storage type
 * @param n Number of bytes to read
 * @return true if successful, false on error
 * 
 * @note Source offset is relative to storage type, not absolute memory
 * @warning Ensure destination buffer is sufficient for requested bytes
 */

bool read_mission_data_example() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Define mission item structure
    struct MissionItem {
        uint16_t command;      // MAVLink command ID
        float param1, param2;  // Command parameters
        float param3, param4;
        int32_t lat, lng;      // Coordinates (degrees * 1e7)
        float alt;             // Altitude in meters
        uint8_t frame;         // Coordinate frame
        uint8_t autocontinue;  // Auto-continue flag
    };
    
    // Read mission header
    const uint16_t HEADER_OFFSET = 0;
    const uint16_t HEADER_SIZE = 4;
    uint8_t header[HEADER_SIZE];
    
    if (!mission_storage.read_block(header, HEADER_OFFSET, HEADER_SIZE)) {
        printf("ERROR: Failed to read mission header\n");
        return false;
    }
    
    // Extract mission count from header
    uint16_t mission_count = (header[1] << 8) | header[0];
    uint16_t version = (header[3] << 8) | header[2];
    
    printf("Mission header: count=%u, version=%u\n", mission_count, version);
    
    // Validate mission count
    const uint16_t MAX_MISSIONS = (mission_storage.size() - HEADER_SIZE) / sizeof(MissionItem);
    if (mission_count > MAX_MISSIONS) {
        printf("ERROR: Mission count %u exceeds capacity %u\n", 
               mission_count, MAX_MISSIONS);
        return false;
    }
    
    // Read mission items
    for (uint16_t i = 0; i < mission_count; i++) {
        MissionItem item;
        uint16_t item_offset = HEADER_SIZE + (i * sizeof(MissionItem));
        
        if (!mission_storage.read_block(&item, item_offset, sizeof(MissionItem))) {
            printf("ERROR: Failed to read mission item %u at offset %u\n", 
                   i, item_offset);
            return false;
        }
        
        // Validate mission item data
        if (item.command == 0 || item.command > 65535) {
            printf("WARNING: Invalid command %u in mission item %u\n", 
                   item.command, i);
        }
        
        printf("Mission %u: cmd=%u, lat=%ld, lng=%ld, alt=%.1f\n",
               i, item.command, item.lat, item.lng, item.alt);
    }
    
    return true;
}
```

### Writing Data Blocks

```cpp
/**
 * @brief Write data blocks with atomic operations and validation
 * 
 * The write_block() method ensures data persistence across power cycles
 * and handles storage area fragmentation transparently.
 * 
 * @param dst Destination offset within storage type
 * @param src Source data buffer
 * @param n Number of bytes to write
 * @return true if successful, false on error
 * 
 * @note Write operations may cross storage area boundaries
 * @warning Ensure write operations are atomic for critical data
 */

bool write_parameter_example() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Define parameter structure with validation
    struct Parameter {
        uint16_t key;         // Parameter identifier
        uint8_t type;         // Data type (float, int32, etc.)
        uint8_t flags;        // Parameter flags
        union {
            float f_value;    // Float value
            int32_t i_value;  // Integer value
            uint32_t u_value; // Unsigned value
        } value;
        uint16_t checksum;    // Data integrity checksum
    };
    
    // Calculate checksum for parameter integrity
    auto calculate_checksum = [](const Parameter& p) -> uint16_t {
        uint16_t checksum = 0;
        const uint8_t* data = (const uint8_t*)&p;
        for (size_t i = 0; i < sizeof(Parameter) - sizeof(uint16_t); i++) {
            checksum += data[i];
        }
        return checksum;
    };
    
    // Example parameter data
    Parameter test_param = {
        .key = 0x1234,
        .type = 1, // Float type
        .flags = 0x80, // Read-write parameter
        .value = { .f_value = 12.5f },
        .checksum = 0
    };
    
    // Calculate and set checksum
    test_param.checksum = calculate_checksum(test_param);
    
    // Write parameter to storage
    const uint16_t PARAM_OFFSET = 100; // Example offset
    
    if (!param_storage.write_block(PARAM_OFFSET, &test_param, sizeof(Parameter))) {
        printf("ERROR: Failed to write parameter at offset %u\n", PARAM_OFFSET);
        return false;
    }
    
    // Verify write by reading back
    Parameter verify_param;
    if (!param_storage.read_block(&verify_param, PARAM_OFFSET, sizeof(Parameter))) {
        printf("ERROR: Failed to verify parameter write\n");
        return false;
    }
    
    // Validate data integrity
    uint16_t verify_checksum = calculate_checksum(verify_param);
    if (verify_checksum != verify_param.checksum) {
        printf("ERROR: Parameter checksum mismatch: expected %u, got %u\n",
               verify_param.checksum, verify_checksum);
        return false;
    }
    
    printf("Parameter written successfully: key=0x%04X, value=%.2f\n",
           verify_param.key, verify_param.value.f_value);
    
    return true;
}
```

### Cross-Boundary Operations

```cpp
/**
 * @brief Handle storage operations that cross area boundaries
 * 
 * This example demonstrates how the StorageManager transparently
 * handles reads and writes that span multiple storage areas.
 */

bool test_cross_boundary_operations() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Create test data that may span boundaries
    const uint16_t TEST_SIZE = 256;
    uint8_t write_data[TEST_SIZE];
    uint8_t read_data[TEST_SIZE];
    
    // Initialize test pattern
    for (uint16_t i = 0; i < TEST_SIZE; i++) {
        write_data[i] = (i * 7 + 13) & 0xFF; // Predictable pattern
    }
    
    // Test write near potential boundary
    uint16_t test_offset = param_storage.size() - (TEST_SIZE / 2);
    
    if (test_offset + TEST_SIZE > param_storage.size()) {
        printf("Adjusting test size for storage capacity\n");
        return true; // Skip test if insufficient space
    }
    
    // Perform cross-boundary write
    if (!param_storage.write_block(test_offset, write_data, TEST_SIZE)) {
        printf("ERROR: Cross-boundary write failed at offset %u\n", test_offset);
        return false;
    }
    
    // Verify with cross-boundary read
    memset(read_data, 0, sizeof(read_data));
    if (!param_storage.read_block(read_data, test_offset, TEST_SIZE)) {
        printf("ERROR: Cross-boundary read failed at offset %u\n", test_offset);
        return false;
    }
    
    // Validate data integrity
    for (uint16_t i = 0; i < TEST_SIZE; i++) {
        if (read_data[i] != write_data[i]) {
            printf("ERROR: Data mismatch at index %u: expected 0x%02X, got 0x%02X\n",
                   i, write_data[i], read_data[i]);
            return false;
        }
    }
    
    printf("Cross-boundary operation successful: %u bytes at offset %u\n",
           TEST_SIZE, test_offset);
    
    return true;
}
```

## Typed Helper Methods

### Reading Typed Values

```cpp
/**
 * @brief Type-safe read operations with range validation
 * 
 * The typed helper methods provide convenient access to common
 * data types while ensuring proper endianness and alignment.
 * 
 * @note All typed reads use the underlying read_block() method
 * @warning Validate ranges before reading to prevent buffer overruns
 */

void read_typed_values_example() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Example parameter layout offsets
    const uint16_t VERSION_OFFSET = 0;    // uint16_t version
    const uint16_t FLAGS_OFFSET = 2;      // uint8_t flags  
    const uint16_t COUNT_OFFSET = 3;      // uint8_t count
    const uint16_t TIMEOUT_OFFSET = 4;    // uint32_t timeout_ms
    const uint16_t THRESHOLD_OFFSET = 8;  // float threshold
    
    // Range validation helper
    auto validate_offset = [&param_storage](uint16_t offset, size_t size) -> bool {
        if (offset + size > param_storage.size()) {
            printf("ERROR: Read would exceed storage bounds: offset %u + size %zu > %u\n",
                   offset, size, param_storage.size());
            return false;
        }
        return true;
    };
    
    // Read and validate version information
    if (validate_offset(VERSION_OFFSET, sizeof(uint16_t))) {
        uint16_t version = param_storage.read_uint16(VERSION_OFFSET);
        printf("Parameter version: %u\n", version);
        
        // Validate version range
        if (version < 1 || version > 100) {
            printf("WARNING: Version %u outside expected range [1-100]\n", version);
        }
    }
    
    // Read system flags
    if (validate_offset(FLAGS_OFFSET, sizeof(uint8_t))) {
        uint8_t flags = param_storage.read_byte(FLAGS_OFFSET);
        printf("System flags: 0x%02X\n", flags);
        
        // Decode flag bits
        if (flags & 0x01) printf("  - Armed enabled\n");
        if (flags & 0x02) printf("  - GPS required\n");
        if (flags & 0x04) printf("  - Failsafe active\n");
        if (flags & 0x80) printf("  - Debug mode\n");
    }
    
    // Read parameter count with validation
    if (validate_offset(COUNT_OFFSET, sizeof(uint8_t))) {
        uint8_t count = param_storage.read_uint8(COUNT_OFFSET);
        printf("Parameter count: %u\n", count);
        
        // Validate count against storage capacity
        const uint16_t MAX_PARAMS = (param_storage.size() - 16) / 8; // Estimate
        if (count > MAX_PARAMS) {
            printf("ERROR: Parameter count %u exceeds capacity %u\n", 
                   count, MAX_PARAMS);
        }
    }
    
    // Read timeout value with range checking
    if (validate_offset(TIMEOUT_OFFSET, sizeof(uint32_t))) {
        uint32_t timeout_ms = param_storage.read_uint32(TIMEOUT_OFFSET);
        printf("Timeout: %u ms\n", timeout_ms);
        
        // Validate timeout range (1 second to 10 minutes)
        if (timeout_ms < 1000 || timeout_ms > 600000) {
            printf("WARNING: Timeout %u ms outside safe range [1000-600000]\n",
                   timeout_ms);
        }
    }
    
    // Read floating-point threshold with NaN checking
    if (validate_offset(THRESHOLD_OFFSET, sizeof(float))) {
        float threshold = param_storage.read_float(THRESHOLD_OFFSET);
        printf("Threshold: %.3f\n", threshold);
        
        // Validate float value
        if (isnan(threshold)) {
            printf("ERROR: Threshold value is NaN\n");
        } else if (isinf(threshold)) {
            printf("ERROR: Threshold value is infinite\n");
        } else if (threshold < 0.0f || threshold > 100.0f) {
            printf("WARNING: Threshold %.3f outside normal range [0-100]\n",
                   threshold);
        }
    }
}
```

### Writing Typed Values

```cpp
/**
 * @brief Type-safe write operations with validation and atomic updates
 * 
 * These methods ensure data consistency and provide type safety
 * for common storage operations.
 */

bool write_typed_values_example() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Configuration structure for validation
    struct SystemConfig {
        uint16_t version;
        uint8_t flags;
        uint8_t param_count;
        uint32_t timeout_ms;
        float threshold;
        float reserved[2]; // Future expansion
    };
    
    // Example configuration data
    SystemConfig config = {
        .version = 2,
        .flags = 0x83, // Armed + GPS + Debug
        .param_count = 25,
        .timeout_ms = 5000,
        .threshold = 12.5f,
        .reserved = {0.0f, 0.0f}
    };
    
    // Validation functions
    auto validate_version = [](uint16_t version) -> bool {
        return version >= 1 && version <= 100;
    };
    
    auto validate_timeout = [](uint32_t timeout) -> bool {
        return timeout >= 1000 && timeout <= 600000;
    };
    
    auto validate_threshold = [](float threshold) -> bool {
        return !isnan(threshold) && !isinf(threshold) && 
               threshold >= 0.0f && threshold <= 100.0f;
    };
    
    // Validate configuration before writing
    if (!validate_version(config.version)) {
        printf("ERROR: Invalid version %u\n", config.version);
        return false;
    }
    
    if (!validate_timeout(config.timeout_ms)) {
        printf("ERROR: Invalid timeout %u ms\n", config.timeout_ms);
        return false;
    }
    
    if (!validate_threshold(config.threshold)) {
        printf("ERROR: Invalid threshold %.3f\n", config.threshold);
        return false;
    }
    
    // Write configuration with proper offsets
    const uint16_t CONFIG_BASE = 0;
    
    param_storage.write_uint16(CONFIG_BASE + 0, config.version);
    param_storage.write_byte(CONFIG_BASE + 2, config.flags);
    param_storage.write_uint8(CONFIG_BASE + 3, config.param_count);
    param_storage.write_uint32(CONFIG_BASE + 4, config.timeout_ms);
    param_storage.write_float(CONFIG_BASE + 8, config.threshold);
    
    // Write reserved area for future expansion
    param_storage.write_float(CONFIG_BASE + 12, config.reserved[0]);
    param_storage.write_float(CONFIG_BASE + 16, config.reserved[1]);
    
    // Verify writes by reading back
    if (param_storage.read_uint16(CONFIG_BASE + 0) != config.version) {
        printf("ERROR: Version write verification failed\n");
        return false;
    }
    
    if (param_storage.read_byte(CONFIG_BASE + 2) != config.flags) {
        printf("ERROR: Flags write verification failed\n");
        return false;
    }
    
    if (param_storage.read_uint32(CONFIG_BASE + 4) != config.timeout_ms) {
        printf("ERROR: Timeout write verification failed\n");
        return false;
    }
    
    float read_threshold = param_storage.read_float(CONFIG_BASE + 8);
    if (fabsf(read_threshold - config.threshold) > 0.001f) {
        printf("ERROR: Threshold write verification failed: %.3f != %.3f\n",
               read_threshold, config.threshold);
        return false;
    }
    
    printf("Configuration written successfully\n");
    printf("  Version: %u\n", config.version);
    printf("  Flags: 0x%02X\n", config.flags);
    printf("  Param count: %u\n", config.param_count);
    printf("  Timeout: %u ms\n", config.timeout_ms);
    printf("  Threshold: %.3f\n", config.threshold);
    
    return true;
}
```

### Endianness and Alignment Considerations

```cpp
/**
 * @brief Handle endianness and alignment for cross-platform compatibility
 * 
 * This example shows how ArduPilot's storage system handles
 * multi-byte values consistently across different hardware platforms.
 */

void test_endianness_handling() {
    StorageAccess test_storage(StorageManager::StorageParam);
    
    // Test multi-byte value consistency
    const uint16_t TEST_OFFSET = 50;
    
    // Test 16-bit values
    const uint16_t test_u16 = 0x1234;
    test_storage.write_uint16(TEST_OFFSET, test_u16);
    uint16_t read_u16 = test_storage.read_uint16(TEST_OFFSET);
    
    printf("16-bit test: wrote 0x%04X, read 0x%04X %s\n",
           test_u16, read_u16, (test_u16 == read_u16) ? "PASS" : "FAIL");
    
    // Test 32-bit values
    const uint32_t test_u32 = 0x12345678;
    test_storage.write_uint32(TEST_OFFSET + 2, test_u32);
    uint32_t read_u32 = test_storage.read_uint32(TEST_OFFSET + 2);
    
    printf("32-bit test: wrote 0x%08X, read 0x%08X %s\n",
           test_u32, read_u32, (test_u32 == read_u32) ? "PASS" : "FAIL");
    
    // Test floating-point values
    const float test_float = 3.14159265f;
    test_storage.write_float(TEST_OFFSET + 6, test_float);
    float read_float = test_storage.read_float(TEST_OFFSET + 6);
    
    printf("Float test: wrote %.8f, read %.8f %s\n",
           test_float, read_float, 
           (fabsf(test_float - read_float) < 1e-6f) ? "PASS" : "FAIL");
    
    // Demonstrate byte-level access for debugging
    printf("Byte-level inspection at offset %u:\n", TEST_OFFSET);
    for (int i = 0; i < 10; i++) {
        uint8_t byte_val = test_storage.read_byte(TEST_OFFSET + i);
        printf("  [%d]: 0x%02X\n", i, byte_val);
    }
}
```

## Area Copy Operations

### Basic Copy Operations

```cpp
/**
 * @brief Copy data between storage areas for backup and migration
 * 
 * The copy_area() method provides atomic copying between storage
 * types, useful for parameter backup and system migration scenarios.
 * 
 * @param source Source StorageAccess object to copy from
 * @return true if copy successful, false on error
 * 
 * @note Copies minimum of source and destination sizes
 * @warning Ensure sufficient space in destination before copying
 */

bool parameter_backup_example() {
    // Access primary and backup parameter storage
    StorageAccess primary_params(StorageManager::StorageParam);
    StorageAccess backup_params(StorageManager::StorageParamBak);
    
    printf("Parameter backup operation:\n");
    printf("  Primary storage size: %u bytes\n", primary_params.size());
    printf("  Backup storage size: %u bytes\n", backup_params.size());
    
    // Check if backup area exists and has sufficient space
    if (backup_params.size() == 0) {
        printf("ERROR: No backup parameter storage available\n");
        return false;
    }
    
    // Determine copy size (minimum of source and destination)
    uint16_t copy_size = (primary_params.size() < backup_params.size()) 
                         ? primary_params.size() 
                         : backup_params.size();
    
    printf("  Copy size: %u bytes\n", copy_size);
    
    // Perform the backup copy
    if (!backup_params.copy_area(primary_params)) {
        printf("ERROR: Parameter backup failed\n");
        return false;
    }
    
    // Verify backup integrity by comparing critical values
    bool backup_valid = true;
    
    // Check first few parameters for verification
    for (uint16_t offset = 0; offset < 32 && offset < copy_size; offset += 4) {
        uint32_t primary_val = primary_params.read_uint32(offset);
        uint32_t backup_val = backup_params.read_uint32(offset);
        
        if (primary_val != backup_val) {
            printf("ERROR: Backup verification failed at offset %u: "
                   "primary=0x%08X, backup=0x%08X\n",
                   offset, primary_val, backup_val);
            backup_valid = false;
        }
    }
    
    if (backup_valid) {
        printf("Parameter backup completed successfully\n");
    } else {
        printf("WARNING: Backup verification detected inconsistencies\n");
    }
    
    return backup_valid;
}
```

### Incremental Copy Operations

```cpp
/**
 * @brief Implement incremental copying for large storage areas
 * 
 * This example shows how to implement progress monitoring
 * and interruption handling for large copy operations.
 */

bool incremental_copy_example() {
    StorageAccess source_storage(StorageManager::StorageMission);
    StorageAccess dest_storage(StorageManager::StorageParam); // For demo
    
    // Configuration for incremental copy
    const uint16_t BLOCK_SIZE = 64;    // Copy 64 bytes at a time
    const uint32_t MAX_COPY_TIME_MS = 1000; // Maximum copy duration
    
    uint16_t total_size = (source_storage.size() < dest_storage.size()) 
                          ? source_storage.size() 
                          : dest_storage.size();
    
    printf("Starting incremental copy: %u bytes in %u-byte blocks\n", 
           total_size, BLOCK_SIZE);
    
    uint32_t start_time = AP_HAL::millis();
    uint16_t bytes_copied = 0;
    
    while (bytes_copied < total_size) {
        // Check for timeout
        uint32_t elapsed_ms = AP_HAL::millis() - start_time;
        if (elapsed_ms > MAX_COPY_TIME_MS) {
            printf("WARNING: Copy operation timed out after %u ms\n", elapsed_ms);
            break;
        }
        
        // Calculate block size for this iteration
        uint16_t remaining = total_size - bytes_copied;
        uint16_t block_size = (remaining < BLOCK_SIZE) ? remaining : BLOCK_SIZE;
        
        // Copy block
        uint8_t block_data[BLOCK_SIZE];
        if (!source_storage.read_block(block_data, bytes_copied, block_size)) {
            printf("ERROR: Failed to read block at offset %u\n", bytes_copied);
            return false;
        }
        
        if (!dest_storage.write_block(bytes_copied, block_data, block_size)) {
            printf("ERROR: Failed to write block at offset %u\n", bytes_copied);
            return false;
        }
        
        bytes_copied += block_size;
        
        // Progress reporting
        if (bytes_copied % (BLOCK_SIZE * 4) == 0 || bytes_copied == total_size) {
            uint16_t progress = (bytes_copied * 100) / total_size;
            printf("  Progress: %u%% (%u/%u bytes)\n", 
                   progress, bytes_copied, total_size);
        }
        
        // Yield CPU for other tasks
        hal.scheduler->delay_microseconds(100);
    }
    
    uint32_t total_time = AP_HAL::millis() - start_time;
    printf("Copy completed: %u bytes in %u ms (%.1f KB/s)\n",
           bytes_copied, total_time, 
           (bytes_copied / 1024.0f) / (total_time / 1000.0f));
    
    return bytes_copied == total_size;
}
```

### Selective Area Copying

```cpp
/**
 * @brief Copy specific data ranges between storage areas
 * 
 * This example demonstrates how to copy only relevant portions
 * of storage areas, useful for partial backup scenarios.
 */

bool selective_copy_example() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    StorageAccess rally_storage(StorageManager::StorageRally);
    
    // Define structure for mission header
    struct MissionHeader {
        uint16_t magic;        // Magic number for validation
        uint16_t version;      // Data format version
        uint16_t count;        // Number of mission items
        uint16_t checksum;     // Header checksum
    };
    
    const uint16_t MISSION_HEADER_SIZE = sizeof(MissionHeader);
    
    // Read mission header to determine what to copy
    MissionHeader header;
    if (!mission_storage.read_block(&header, 0, MISSION_HEADER_SIZE)) {
        printf("ERROR: Failed to read mission header\n");
        return false;
    }
    
    // Validate header
    const uint16_t MISSION_MAGIC = 0x4D56; // "MV"
    if (header.magic != MISSION_MAGIC) {
        printf("ERROR: Invalid mission magic: 0x%04X\n", header.magic);
        return false;
    }
    
    printf("Mission data found: version %u, %u items\n", 
           header.version, header.count);
    
    // Calculate actual data size to copy
    const uint16_t MISSION_ITEM_SIZE = 15; // Typical mission item size
    uint16_t data_size = MISSION_HEADER_SIZE + (header.count * MISSION_ITEM_SIZE);
    
    // Ensure we don't exceed storage boundaries
    if (data_size > mission_storage.size()) {
        printf("WARNING: Calculated size %u exceeds storage %u, truncating\n",
               data_size, mission_storage.size());
        data_size = mission_storage.size();
    }
    
    if (data_size > rally_storage.size()) {
        printf("WARNING: Destination too small: need %u, have %u\n",
               data_size, rally_storage.size());
        data_size = rally_storage.size();
    }
    
    // Perform selective copy in chunks
    const uint16_t CHUNK_SIZE = 32;
    uint16_t copied = 0;
    
    while (copied < data_size) {
        uint16_t chunk_size = ((data_size - copied) < CHUNK_SIZE) 
                              ? (data_size - copied) 
                              : CHUNK_SIZE;
        
        uint8_t chunk[CHUNK_SIZE];
        if (!mission_storage.read_block(chunk, copied, chunk_size)) {
            printf("ERROR: Read failed at offset %u\n", copied);
            return false;
        }
        
        if (!rally_storage.write_block(copied, chunk, chunk_size)) {
            printf("ERROR: Write failed at offset %u\n", copied);
            return false;
        }
        
        copied += chunk_size;
    }
    
    printf("Selective copy completed: %u bytes of mission data\n", copied);
    return true;
}
```

## MicroSD File Storage

### Attaching File Storage

```cpp
/**
 * @brief Attach microSD file storage for expanded capacity
 * 
 * When AP_SDCARD_STORAGE_ENABLED is defined, StorageAccess can
 * use microSD files for storage, providing much larger capacity
 * than internal flash memory.
 * 
 * @param filename File path on microSD card
 * @param size_kbyte File size in kilobytes
 * @return true if attachment successful, false on error
 * 
 * @note Only one file attachment per StorageAccess object
 * @warning Requires sufficient free space on microSD card
 */

#if AP_SDCARD_STORAGE_ENABLED
bool setup_extended_mission_storage() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Configuration for extended mission storage
    const char* MISSION_FILE = "/APM/mission_extended.dat";
    const uint16_t EXTENDED_SIZE_KB = 512; // 512KB for large missions
    
    printf("Setting up extended mission storage:\n");
    printf("  File: %s\n", MISSION_FILE);
    printf("  Size: %u KB\n", EXTENDED_SIZE_KB);
    printf("  Internal storage: %u bytes\n", mission_storage.size());
    
    // Attempt to attach file storage
    if (!mission_storage.attach_file(MISSION_FILE, EXTENDED_SIZE_KB)) {
        printf("ERROR: Failed to attach extended storage file\n");
        printf("Possible causes:\n");
        printf("  - SD card not mounted\n");
        printf("  - Insufficient free space\n");
        printf("  - File system error\n");
        printf("  - Already attached\n");
        return false;
    }
    
    printf("Extended storage attached successfully\n");
    printf("  Total capacity: %u bytes (%.1f KB)\n", 
           mission_storage.size(), mission_storage.size() / 1024.0f);
    
    // Test extended storage with a large data pattern
    const uint16_t TEST_SIZE = 1024; // 1KB test
    uint8_t test_data[TEST_SIZE];
    
    // Generate test pattern
    for (uint16_t i = 0; i < TEST_SIZE; i++) {
        test_data[i] = (i ^ (i >> 8)) & 0xFF;
    }
    
    // Write test data to extended storage
    uint16_t test_offset = mission_storage.size() - TEST_SIZE;
    if (!mission_storage.write_block(test_offset, test_data, TEST_SIZE)) {
        printf("ERROR: Failed to write test data to extended storage\n");
        return false;
    }
    
    // Verify test data
    uint8_t verify_data[TEST_SIZE];
    if (!mission_storage.read_block(verify_data, test_offset, TEST_SIZE)) {
        printf("ERROR: Failed to read test data from extended storage\n");
        return false;
    }
    
    bool data_valid = true;
    for (uint16_t i = 0; i < TEST_SIZE; i++) {
        if (verify_data[i] != test_data[i]) {
            printf("ERROR: Data mismatch at index %u: expected 0x%02X, got 0x%02X\n",
                   i, test_data[i], verify_data[i]);
            data_valid = false;
            break;
        }
    }
    
    if (data_valid) {
        printf("Extended storage verification successful\n");
    }
    
    return data_valid;
}

/**
 * @brief Migrate existing data to extended storage
 * 
 * This example shows how to safely migrate from internal
 * storage to extended file storage while preserving data.
 */
bool migrate_to_extended_storage() {
    // Create temporary storage access for migration
    StorageAccess internal_storage(StorageManager::StorageMission);
    
    // Save existing internal data before attachment
    uint16_t internal_size = internal_storage.size();
    uint8_t* backup_data = new uint8_t[internal_size];
    
    if (backup_data == nullptr) {
        printf("ERROR: Failed to allocate backup buffer\n");
        return false;
    }
    
    // Read all internal data
    if (!internal_storage.read_block(backup_data, 0, internal_size)) {
        printf("ERROR: Failed to read internal storage for backup\n");
        delete[] backup_data;
        return false;
    }
    
    printf("Internal storage backed up: %u bytes\n", internal_size);
    
    // Attach extended storage
    if (!internal_storage.attach_file("/APM/mission_extended.dat", 256)) {
        printf("ERROR: Failed to attach extended storage during migration\n");
        delete[] backup_data;
        return false;
    }
    
    // Restore data to extended storage
    if (!internal_storage.write_block(0, backup_data, internal_size)) {
        printf("ERROR: Failed to restore data to extended storage\n");
        delete[] backup_data;
        return false;
    }
    
    printf("Migration completed successfully\n");
    printf("  Old capacity: %u bytes\n", internal_size);
    printf("  New capacity: %u bytes\n", internal_storage.size());
    
    delete[] backup_data;
    return true;
}

/**
 * @brief Monitor extended storage health and performance
 * 
 * This example demonstrates monitoring file storage operations
 * for performance analysis and error detection.
 */
void monitor_extended_storage() {
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Performance test parameters
    const uint16_t BLOCK_SIZE = 256;
    const uint16_t NUM_BLOCKS = 10;
    
    printf("Extended storage performance test:\n");
    
    uint32_t total_write_time = 0;
    uint32_t total_read_time = 0;
    
    for (uint16_t block = 0; block < NUM_BLOCKS; block++) {
        uint8_t test_data[BLOCK_SIZE];
        uint16_t offset = block * BLOCK_SIZE;
        
        // Generate block data
        for (uint16_t i = 0; i < BLOCK_SIZE; i++) {
            test_data[i] = (block + i) & 0xFF;
        }
        
        // Time write operation
        uint32_t write_start = AP_HAL::micros();
        bool write_success = mission_storage.write_block(offset, test_data, BLOCK_SIZE);
        uint32_t write_time = AP_HAL::micros() - write_start;
        
        if (!write_success) {
            printf("ERROR: Write failed for block %u\n", block);
            continue;
        }
        
        // Time read operation
        uint8_t read_data[BLOCK_SIZE];
        uint32_t read_start = AP_HAL::micros();
        bool read_success = mission_storage.read_block(read_data, offset, BLOCK_SIZE);
        uint32_t read_time = AP_HAL::micros() - read_start;
        
        if (!read_success) {
            printf("ERROR: Read failed for block %u\n", block);
            continue;
        }
        
        // Verify data
        bool data_valid = (memcmp(test_data, read_data, BLOCK_SIZE) == 0);
        
        printf("Block %2u: Write %4u µs, Read %4u µs %s\n",
               block, write_time, read_time, data_valid ? "OK" : "FAIL");
        
        total_write_time += write_time;
        total_read_time += read_time;
    }
    
    // Calculate performance statistics
    uint32_t avg_write_time = total_write_time / NUM_BLOCKS;
    uint32_t avg_read_time = total_read_time / NUM_BLOCKS;
    
    float write_speed_kbps = (BLOCK_SIZE * 1000.0f) / avg_write_time;
    float read_speed_kbps = (BLOCK_SIZE * 1000.0f) / avg_read_time;
    
    printf("Performance summary:\n");
    printf("  Average write time: %u µs (%.1f KB/s)\n", 
           avg_write_time, write_speed_kbps);
    printf("  Average read time: %u µs (%.1f KB/s)\n", 
           avg_read_time, read_speed_kbps);
    
    // Check for storage I/O failures
    if (StorageManager::storage_failed()) {
        printf("WARNING: Storage I/O failures detected\n");
        printf("  Check SD card health and connection\n");
    }
}
#endif // AP_SDCARD_STORAGE_ENABLED
```

## Error Handling Patterns

### Comprehensive Error Detection

```cpp
/**
 * @brief Implement robust error handling for storage operations
 * 
 * This section demonstrates best practices for detecting,
 * handling, and recovering from storage-related errors.
 */

enum StorageErrorType {
    STORAGE_OK = 0,
    STORAGE_READ_FAILED,
    STORAGE_WRITE_FAILED,
    STORAGE_BOUNDS_ERROR,
    STORAGE_CORRUPTION,
    STORAGE_TIMEOUT,
    STORAGE_HARDWARE_FAILURE
};

struct StorageResult {
    StorageErrorType error;
    uint16_t bytes_processed;
    const char* error_message;
};

/**
 * @brief Safe parameter read with comprehensive error checking
 */
StorageResult safe_parameter_read(uint16_t param_id, float& value) {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Parameter layout: [id:2][type:1][flags:1][value:4][checksum:2] = 10 bytes
    const uint16_t PARAM_SIZE = 10;
    const uint16_t PARAM_OFFSET = param_id * PARAM_SIZE;
    
    // Bounds checking
    if (PARAM_OFFSET + PARAM_SIZE > param_storage.size()) {
        return {
            STORAGE_BOUNDS_ERROR, 
            0, 
            "Parameter ID exceeds storage bounds"
        };
    }
    
    // Read parameter block
    uint8_t param_data[PARAM_SIZE];
    if (!param_storage.read_block(param_data, PARAM_OFFSET, PARAM_SIZE)) {
        return {
            STORAGE_READ_FAILED,
            0,
            "Failed to read parameter block"
        };
    }
    
    // Parse parameter structure
    uint16_t stored_id = (param_data[1] << 8) | param_data[0];
    uint8_t type = param_data[2];
    uint8_t flags = param_data[3];
    float stored_value;
    memcpy(&stored_value, &param_data[4], sizeof(float));
    uint16_t stored_checksum = (param_data[9] << 8) | param_data[8];
    
    // Validate parameter ID
    if (stored_id != param_id) {
        return {
            STORAGE_CORRUPTION,
            PARAM_SIZE,
            "Parameter ID mismatch"
        };
    }
    
    // Validate type for float
    if (type != 1) { // Assuming type 1 = float
        return {
            STORAGE_CORRUPTION,
            PARAM_SIZE,
            "Parameter type mismatch"
        };
    }
    
    // Calculate and verify checksum
    uint16_t calculated_checksum = 0;
    for (int i = 0; i < PARAM_SIZE - 2; i++) {
        calculated_checksum += param_data[i];
    }
    
    if (calculated_checksum != stored_checksum) {
        return {
            STORAGE_CORRUPTION,
            PARAM_SIZE,
            "Parameter checksum validation failed"
        };
    }
    
    // Validate float value
    if (isnan(stored_value) || isinf(stored_value)) {
        return {
            STORAGE_CORRUPTION,
            PARAM_SIZE,
            "Parameter contains invalid float value"
        };
    }
    
    value = stored_value;
    return {
        STORAGE_OK,
        PARAM_SIZE,
        "Parameter read successful"
    };
}

/**
 * @brief Safe parameter write with transaction-like behavior
 */
StorageResult safe_parameter_write(uint16_t param_id, float value) {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Validate input parameters
    if (isnan(value) || isinf(value)) {
        return {
            STORAGE_CORRUPTION,
            0,
            "Cannot write invalid float value"
        };
    }
    
    const uint16_t PARAM_SIZE = 10;
    const uint16_t PARAM_OFFSET = param_id * PARAM_SIZE;
    
    // Bounds checking
    if (PARAM_OFFSET + PARAM_SIZE > param_storage.size()) {
        return {
            STORAGE_BOUNDS_ERROR,
            0,
            "Parameter ID exceeds storage bounds"
        };
    }
    
    // Prepare parameter data
    uint8_t param_data[PARAM_SIZE];
    param_data[0] = param_id & 0xFF;
    param_data[1] = (param_id >> 8) & 0xFF;
    param_data[2] = 1; // Type: float
    param_data[3] = 0x80; // Flags: read-write
    memcpy(&param_data[4], &value, sizeof(float));
    
    // Calculate checksum
    uint16_t checksum = 0;
    for (int i = 0; i < PARAM_SIZE - 2; i++) {
        checksum += param_data[i];
    }
    param_data[8] = checksum & 0xFF;
    param_data[9] = (checksum >> 8) & 0xFF;
    
    // Backup existing data for rollback
    uint8_t backup_data[PARAM_SIZE];
    bool backup_valid = param_storage.read_block(backup_data, PARAM_OFFSET, PARAM_SIZE);
    
    // Write new parameter data
    if (!param_storage.write_block(PARAM_OFFSET, param_data, PARAM_SIZE)) {
        return {
            STORAGE_WRITE_FAILED,
            0,
            "Failed to write parameter block"
        };
    }
    
    // Verify write by reading back
    uint8_t verify_data[PARAM_SIZE];
    if (!param_storage.read_block(verify_data, PARAM_OFFSET, PARAM_SIZE)) {
        // Write failed verification - attempt rollback
        if (backup_valid) {
            param_storage.write_block(PARAM_OFFSET, backup_data, PARAM_SIZE);
        }
        return {
            STORAGE_READ_FAILED,
            PARAM_SIZE,
            "Parameter write verification failed"
        };
    }
    
    // Compare written data
    if (memcmp(param_data, verify_data, PARAM_SIZE) != 0) {
        // Data corruption detected - attempt rollback
        if (backup_valid) {
            param_storage.write_block(PARAM_OFFSET, backup_data, PARAM_SIZE);
        }
        return {
            STORAGE_CORRUPTION,
            PARAM_SIZE,
            "Parameter write verification detected corruption"
        };
    }
    
    return {
        STORAGE_OK,
        PARAM_SIZE,
        "Parameter write successful"
    };
}
```

### Retry and Recovery Mechanisms

```cpp
/**
 * @brief Implement retry logic for transient failures
 */
class StorageRetryManager {
private:
    static const uint8_t MAX_RETRIES = 3;
    static const uint32_t RETRY_DELAY_MS = 100;
    
public:
    /**
     * @brief Execute storage operation with automatic retry
     */
    template<typename Operation>
    static StorageResult execute_with_retry(Operation op, const char* operation_name) {
        StorageResult result;
        
        for (uint8_t attempt = 0; attempt < MAX_RETRIES; attempt++) {
            result = op();
            
            if (result.error == STORAGE_OK) {
                if (attempt > 0) {
                    printf("Storage operation '%s' succeeded on attempt %u\n",
                           operation_name, attempt + 1);
                }
                return result;
            }
            
            // Log retry attempt
            printf("Storage operation '%s' failed (attempt %u/%u): %s\n",
                   operation_name, attempt + 1, MAX_RETRIES, result.error_message);
            
            // Don't retry certain types of errors
            if (result.error == STORAGE_BOUNDS_ERROR || 
                result.error == STORAGE_CORRUPTION) {
                printf("Non-retryable error detected, aborting\n");
                break;
            }
            
            // Delay before retry
            if (attempt < MAX_RETRIES - 1) {
                hal.scheduler->delay(RETRY_DELAY_MS);
            }
        }
        
        printf("Storage operation '%s' failed after %u attempts\n",
               operation_name, MAX_RETRIES);
        return result;
    }
};

/**
 * @brief Example usage of retry mechanism
 */
void test_retry_mechanism() {
    // Example: Retry parameter write operation
    auto write_operation = []() -> StorageResult {
        return safe_parameter_write(123, 45.67f);
    };
    
    StorageResult result = StorageRetryManager::execute_with_retry(
        write_operation, "Parameter Write"
    );
    
    if (result.error == STORAGE_OK) {
        printf("Parameter write completed successfully\n");
    } else {
        printf("Parameter write failed permanently: %s\n", result.error_message);
    }
}
```

### Hardware Failure Detection

```cpp
/**
 * @brief Monitor storage hardware health
 */
class StorageHealthMonitor {
private:
    static uint32_t consecutive_failures;
    static uint32_t total_operations;
    static uint32_t failed_operations;
    static uint32_t last_failure_time;
    
public:
    /**
     * @brief Record storage operation result for health monitoring
     */
    static void record_operation(bool success) {
        total_operations++;
        
        if (success) {
            consecutive_failures = 0;
        } else {
            failed_operations++;
            consecutive_failures++;
            last_failure_time = AP_HAL::millis();
            
            // Check for hardware failure patterns
            check_failure_patterns();
        }
    }
    
    /**
     * @brief Check for patterns indicating hardware failure
     */
    static void check_failure_patterns() {
        const uint32_t FAILURE_THRESHOLD = 5;
        const uint32_t FAILURE_RATE_THRESHOLD = 50; // 50% failure rate
        
        // Check consecutive failures
        if (consecutive_failures >= FAILURE_THRESHOLD) {
            printf("CRITICAL: %u consecutive storage failures detected\n",
                   consecutive_failures);
            printf("Possible hardware failure - consider system reset\n");
        }
        
        // Check overall failure rate
        if (total_operations >= 100) {
            uint32_t failure_rate = (failed_operations * 100) / total_operations;
            if (failure_rate >= FAILURE_RATE_THRESHOLD) {
                printf("WARNING: High storage failure rate: %u%%\n", failure_rate);
                printf("Storage hardware may be degrading\n");
            }
        }
        
        // Check for rapid failures
        uint32_t now = AP_HAL::millis();
        if (consecutive_failures >= 3 && 
            (now - last_failure_time) < 1000) {
            printf("WARNING: Rapid storage failures detected\n");
            printf("Consider reducing storage operation frequency\n");
        }
    }
    
    /**
     * @brief Get current storage health status
     */
    static bool is_storage_healthy() {
        if (consecutive_failures >= 5) {
            return false;
        }
        
        if (total_operations >= 100) {
            uint32_t failure_rate = (failed_operations * 100) / total_operations;
            if (failure_rate >= 50) {
                return false;
            }
        }
        
        return true;
    }
    
    /**
     * @brief Print storage health statistics
     */
    static void print_health_status() {
        printf("Storage Health Status:\n");
        printf("  Total operations: %u\n", total_operations);
        printf("  Failed operations: %u\n", failed_operations);
        printf("  Consecutive failures: %u\n", consecutive_failures);
        
        if (total_operations > 0) {
            uint32_t success_rate = ((total_operations - failed_operations) * 100) / total_operations;
            printf("  Success rate: %u%%\n", success_rate);
        }
        
        printf("  Overall health: %s\n", is_storage_healthy() ? "GOOD" : "POOR");
        
        if (StorageManager::storage_failed()) {
            printf("  Hardware status: FAILED\n");
        } else {
            printf("  Hardware status: OK\n");
        }
    }
};

// Initialize static members
uint32_t StorageHealthMonitor::consecutive_failures = 0;
uint32_t StorageHealthMonitor::total_operations = 0;
uint32_t StorageHealthMonitor::failed_operations = 0;
uint32_t StorageHealthMonitor::last_failure_time = 0;
```

## Performance Considerations

### Memory Usage Patterns

```cpp
/**
 * @brief Understand StorageManager memory usage and optimization
 * 
 * This section provides guidance on memory-efficient storage operations
 * and understanding the memory footprint of different usage patterns.
 */

/**
 * @brief Analyze memory usage for different storage access patterns
 */
void analyze_memory_usage() {
    printf("StorageManager Memory Usage Analysis:\n\n");
    
    // StorageAccess object overhead
    printf("Object Overhead:\n");
    printf("  StorageAccess size: %zu bytes\n", sizeof(StorageAccess));
    printf("  Contains: type enum, total_size, file pointer\n");
    
    // Static storage layout overhead
    printf("\nStatic Layout Overhead:\n");
    printf("  Storage areas: %u\n", STORAGE_NUM_AREAS);
    printf("  Layout table size: %zu bytes\n", 
           sizeof(StorageManager::layout));
    
    // Per-storage-type analysis
    StorageAccess storages[] = {
        StorageAccess(StorageManager::StorageParam),
        StorageAccess(StorageManager::StorageMission),
        StorageAccess(StorageManager::StorageFence),
        StorageAccess(StorageManager::StorageRally),
        StorageAccess(StorageManager::StorageKeys),
        StorageAccess(StorageManager::StorageBindInfo),
        StorageAccess(StorageManager::StorageCANDNA),
        StorageAccess(StorageManager::StorageParamBak)
    };
    
    const char* type_names[] = {
        "Parameters", "Mission", "Fence", "Rally",
        "Keys", "BindInfo", "CAN DNA", "Param Backup"
    };
    
    uint16_t total_allocated = 0;
    printf("\nStorage Allocation:\n");
    
    for (uint8_t i = 0; i < 8; i++) {
        uint16_t size = storages[i].size();
        total_allocated += size;
        printf("  %-12s: %5u bytes", type_names[i], size);
        
        if (size > 0) {
            printf(" (%.1f KB)\n", size / 1024.0f);
        } else {
            printf(" (not allocated)\n");
        }
    }
    
    printf("\nTotal allocated: %u bytes (%.1f KB)\n", 
           total_allocated, total_allocated / 1024.0f);
    printf("Storage efficiency: %.1f%%\n", 
           (total_allocated * 100.0f) / HAL_STORAGE_SIZE);
}

/**
 * @brief Demonstrate efficient bulk operations
 */
void efficient_bulk_operations() {
    StorageAccess param_storage(StorageManager::StorageParam);
    
    printf("Efficient Bulk Operation Patterns:\n\n");
    
    // Pattern 1: Batch small writes into larger blocks
    const uint16_t BATCH_SIZE = 64;
    uint8_t batch_buffer[BATCH_SIZE];
    uint16_t batch_offset = 0;
    uint16_t buffer_used = 0;
    
    // Simulate multiple small parameter updates
    for (uint8_t param_id = 0; param_id < 10; param_id++) {
        // Prepare parameter data (simplified 4-byte format)
        uint8_t param_data[4] = {
            param_id,
            0x01, // Type: float
            static_cast<uint8_t>((param_id * 3.14f) * 100), // Value scaled
            0x80  // Flags
        };
        
        // Add to batch buffer
        if (buffer_used + sizeof(param_data) <= BATCH_SIZE) {
            memcpy(&batch_buffer[buffer_used], param_data, sizeof(param_data));
            buffer_used += sizeof(param_data);
        } else {
            // Flush current batch
            if (buffer_used > 0) {
                param_storage.write_block(batch_offset, batch_buffer, buffer_used);
                printf("Flushed batch: %u bytes at offset %u\n", 
                       buffer_used, batch_offset);
                batch_offset += buffer_used;
                buffer_used = 0;
            }
            
            // Add current parameter to new batch
            memcpy(&batch_buffer[buffer_used], param_data, sizeof(param_data));
            buffer_used += sizeof(param_data);
        }
    }
    
    // Flush remaining data
    if (buffer_used > 0) {
        param_storage.write_block(batch_offset, batch_buffer, buffer_used);
        printf("Final flush: %u bytes at offset %u\n", buffer_used, batch_offset);
    }
    
    // Pattern 2: Use typed helpers for aligned access
    printf("\nAligned Access Pattern:\n");
    
    uint16_t aligned_offset = 100; // Start at aligned boundary
    
    // Write aligned 32-bit values efficiently
    for (uint8_t i = 0; i < 8; i++) {
        uint32_t value = 0x12345678 + i;
        param_storage.write_uint32(aligned_offset, value);
        aligned_offset += sizeof(uint32_t); // Maintain alignment
    }
    
    printf("Wrote 8 aligned uint32 values efficiently\n");
    
    // Pattern 3: Sequential access for better cache performance
    printf("\nSequential Access Pattern:\n");
    
    const uint16_t SEQUENTIAL_SIZE = 256;
    uint8_t sequential_data[SEQUENTIAL_SIZE];
    
    // Generate sequential test data
    for (uint16_t i = 0; i < SEQUENTIAL_SIZE; i++) {
        sequential_data[i] = i & 0xFF;
    }
    
    uint32_t start_time = AP_HAL::micros();
    
    // Single large sequential write
    bool success = param_storage.write_block(200, sequential_data, SEQUENTIAL_SIZE);
    
    uint32_t write_time = AP_HAL::micros() - start_time;
    
    printf("Sequential write: %u bytes in %u µs (%.1f KB/s)\n",
           SEQUENTIAL_SIZE, write_time,
           (SEQUENTIAL_SIZE * 1000.0f) / write_time);
    
    if (!success) {
        printf("WARNING: Sequential write failed\n");
    }
}
```

### Storage Access Optimization

```cpp
/**
 * @brief Optimize storage access patterns for performance
 */
class StorageOptimizer {
private:
    struct AccessPattern {
        uint16_t offset;
        uint16_t size;
        uint32_t frequency;
        bool is_write;
    };
    
    static AccessPattern access_history[32];
    static uint8_t history_count;
    
public:
    /**
     * @brief Record access pattern for optimization analysis
     */
    static void record_access(uint16_t offset, uint16_t size, bool is_write) {
        // Find existing pattern or create new one
        for (uint8_t i = 0; i < history_count; i++) {
            if (access_history[i].offset == offset && 
                access_history[i].size == size && 
                access_history[i].is_write == is_write) {
                access_history[i].frequency++;
                return;
            }
        }
        
        // Add new pattern if space available
        if (history_count < 32) {
            access_history[history_count] = {
                .offset = offset,
                .size = size,
                .frequency = 1,
                .is_write = is_write
            };
            history_count++;
        }
    }
    
    /**
     * @brief Analyze access patterns and provide optimization recommendations
     */
    static void analyze_patterns() {
        printf("Storage Access Pattern Analysis:\n");
        
        uint32_t total_read_ops = 0;
        uint32_t total_write_ops = 0;
        uint16_t smallest_access = 65535;
        uint16_t largest_access = 0;
        
        for (uint8_t i = 0; i < history_count; i++) {
            const AccessPattern& pattern = access_history[i];
            
            if (pattern.is_write) {
                total_write_ops += pattern.frequency;
            } else {
                total_read_ops += pattern.frequency;
            }
            
            if (pattern.size < smallest_access) {
                smallest_access = pattern.size;
            }
            if (pattern.size > largest_access) {
                largest_access = pattern.size;
            }
            
            if (pattern.frequency > 5) {
                printf("  Frequent access: offset %u, size %u, %s (%u times)\n",
                       pattern.offset, pattern.size,
                       pattern.is_write ? "write" : "read",
                       pattern.frequency);
            }
        }
        
        printf("\nAccess Statistics:\n");
        printf("  Total read operations: %u\n", total_read_ops);
        printf("  Total write operations: %u\n", total_write_ops);
        printf("  Smallest access size: %u bytes\n", smallest_access);
        printf("  Largest access size: %u bytes\n", largest_access);
        
        // Provide optimization recommendations
        printf("\nOptimization Recommendations:\n");
        
        if (smallest_access < 4) {
            printf("  - Consider batching small accesses (<4 bytes)\n");
        }
        
        if (total_write_ops > total_read_ops * 2) {
            printf("  - High write ratio detected - consider caching\n");
        }
        
        // Analyze access locality
        bool has_sequential_pattern = false;
        for (uint8_t i = 0; i < history_count - 1; i++) {
            for (uint8_t j = i + 1; j < history_count; j++) {
                uint16_t gap = (access_history[j].offset > access_history[i].offset) 
                               ? (access_history[j].offset - access_history[i].offset - access_history[i].size)
                               : (access_history[i].offset - access_history[j].offset - access_history[j].size);
                
                if (gap <= 16) { // Sequential or near-sequential
                    has_sequential_pattern = true;
                    break;
                }
            }
        }
        
        if (has_sequential_pattern) {
            printf("  - Sequential access patterns detected - good locality\n");
        } else {
            printf("  - Random access patterns detected - consider reorganization\n");
        }
    }
    
    /**
     * @brief Demonstrate optimized parameter loading
     */
    static bool optimized_parameter_load(StorageAccess& storage) {
        const uint16_t PARAM_BLOCK_SIZE = 64; // Load parameters in 64-byte blocks
        const uint16_t PARAM_ENTRY_SIZE = 8;  // 8 bytes per parameter
        
        printf("Loading parameters with optimized block access:\n");
        
        uint16_t params_loaded = 0;
        uint16_t offset = 0;
        
        while (offset < storage.size()) {
            uint8_t block_data[PARAM_BLOCK_SIZE];
            uint16_t block_size = ((storage.size() - offset) < PARAM_BLOCK_SIZE) 
                                  ? (storage.size() - offset) 
                                  : PARAM_BLOCK_SIZE;
            
            // Load entire block
            uint32_t start_time = AP_HAL::micros();
            if (!storage.read_block(block_data, offset, block_size)) {
                printf("ERROR: Failed to load parameter block at offset %u\n", offset);
                return false;
            }
            uint32_t load_time = AP_HAL::micros() - start_time;
            
            // Process parameters in loaded block
            for (uint16_t i = 0; i < block_size; i += PARAM_ENTRY_SIZE) {
                if (i + PARAM_ENTRY_SIZE <= block_size) {
                    // Process parameter entry
                    uint16_t param_id = (block_data[i+1] << 8) | block_data[i];
                    uint8_t param_type = block_data[i+2];
                    uint8_t param_flags = block_data[i+3];
                    
                    // Validate parameter
                    if (param_id != 0xFFFF && param_type != 0xFF) {
                        params_loaded++;
                    }
                }
            }
            
            printf("  Block at %u: %u bytes in %u µs (%.1f KB/s)\n",
                   offset, block_size, load_time,
                   (block_size * 1000.0f) / load_time);
            
            offset += block_size;
            record_access(offset - block_size, block_size, false);
        }
        
        printf("Parameter loading completed: %u parameters\n", params_loaded);
        return true;
    }
};

// Initialize static members
StorageOptimizer::AccessPattern StorageOptimizer::access_history[32];
uint8_t StorageOptimizer::history_count = 0;
```

## Safety-Critical Usage

### Parameter System Integration

```cpp
/**
 * @brief Safety-critical parameter management patterns
 * 
 * This section demonstrates how to safely manage flight-critical
 * parameters with validation, backup, and recovery mechanisms.
 */

/**
 * @brief Critical parameter categories for safety validation
 */
enum ParameterCriticality {
    PARAM_CRITICAL_FLIGHT = 0,    // Flight control parameters
    PARAM_CRITICAL_SAFETY = 1,    // Safety system parameters  
    PARAM_IMPORTANT = 2,          // Important but not critical
    PARAM_OPTIONAL = 3            // Optional parameters
};

struct CriticalParameter {
    uint16_t param_id;
    ParameterCriticality criticality;
    float min_value;
    float max_value;
    float default_value;
    const char* name;
    const char* description;
};

/**
 * @brief Define critical parameters with safety constraints
 */
static const CriticalParameter critical_params[] = {
    {
        .param_id = 1,
        .criticality = PARAM_CRITICAL_FLIGHT,
        .min_value = 0.1f,
        .max_value = 2.0f,
        .default_value = 1.0f,
        .name = "ATTITUDE_P_GAIN",
        .description = "Attitude controller P gain"
    },
    {
        .param_id = 2,
        .criticality = PARAM_CRITICAL_SAFETY,
        .min_value = 10.0f,
        .max_value = 18.0f,
        .default_value = 12.6f,
        .name = "BATT_LOW_VOLT",
        .description = "Low battery voltage threshold"
    },
    {
        .param_id = 3,
        .criticality = PARAM_CRITICAL_SAFETY,
        .min_value = 1.0f,
        .max_value = 30.0f,
        .default_value = 5.0f,
        .name = "FS_TIMEOUT",
        .description = "Failsafe timeout in seconds"
    }
};

/**
 * @brief Safe parameter update with validation and backup
 */
class SafeParameterManager {
private:
    StorageAccess param_storage;
    StorageAccess backup_storage;
    
    static const uint16_t PARAM_MAGIC = 0x5041; // "PA"
    static const uint16_t PARAM_VERSION = 2;
    
    struct ParameterHeader {
        uint16_t magic;
        uint16_t version;
        uint16_t param_count;
        uint16_t checksum;
        uint32_t timestamp;
    };
    
public:
    SafeParameterManager() : 
        param_storage(StorageManager::StorageParam),
        backup_storage(StorageManager::StorageParamBak) {
    }
    
    /**
     * @brief Validate parameter value against safety constraints
     */
    bool validate_parameter(uint16_t param_id, float value, char* error_msg, size_t error_size) {
        // Find parameter definition
        const CriticalParameter* param_def = nullptr;
        for (size_t i = 0; i < sizeof(critical_params) / sizeof(critical_params[0]); i++) {
            if (critical_params[i].param_id == param_id) {
                param_def = &critical_params[i];
                break;
            }
        }
        
        if (param_def == nullptr) {
            snprintf(error_msg, error_size, "Unknown parameter ID %u", param_id);
            return false;
        }
        
        // Validate basic float properties
        if (isnan(value)) {
            snprintf(error_msg, error_size, "Parameter %s cannot be NaN", param_def->name);
            return false;
        }
        
        if (isinf(value)) {
            snprintf(error_msg, error_size, "Parameter %s cannot be infinite", param_def->name);
            return false;
        }
        
        // Validate range constraints
        if (value < param_def->min_value || value > param_def->max_value) {
            snprintf(error_msg, error_size, 
                    "Parameter %s value %.3f outside safe range [%.3f, %.3f]",
                    param_def->name, value, param_def->min_value, param_def->max_value);
            return false;
        }
        
        // Additional safety checks for critical parameters
        if (param_def->criticality == PARAM_CRITICAL_FLIGHT) {
            // Flight control parameters require extra validation
            if (param_id == 1) { // ATTITUDE_P_GAIN
                if (value < 0.5f) {
                    snprintf(error_msg, error_size, 
                            "Attitude P gain %.3f too low - may cause instability", value);
                    return false;
                }
            }
        }
        
        if (param_def->criticality == PARAM_CRITICAL_SAFETY) {
            // Safety parameters require conservative validation
            if (param_id == 2) { // BATT_LOW_VOLT
                if (value > 15.0f) {
                    snprintf(error_msg, error_size,
                            "Battery low voltage %.1fV too high - may not trigger in time", value);
                    return false;
                }
            }
        }
        
        return true;
    }
    
    /**
     * @brief Safely update parameter with backup and verification
     */
    bool update_parameter(uint16_t param_id, float value) {
        char error_msg[128];
        
        // Validate parameter value
        if (!validate_parameter(param_id, value, error_msg, sizeof(error_msg))) {
            printf("ERROR: Parameter validation failed: %s\n", error_msg);
            return false;
        }
        
        // Create backup before modification
        if (backup_storage.size() > 0) {
            if (!create_parameter_backup()) {
                printf("WARNING: Failed to create parameter backup\n");
                // Continue with update but log the failure
            }
        }
        
        // Calculate parameter storage offset
        const uint16_t HEADER_SIZE = sizeof(ParameterHeader);
        const uint16_t PARAM_ENTRY_SIZE = 12; // Extended parameter format
        uint16_t param_offset = HEADER_SIZE + (param_id * PARAM_ENTRY_SIZE);
        
        // Check bounds
        if (param_offset + PARAM_ENTRY_SIZE > param_storage.size()) {
            printf("ERROR: Parameter %u exceeds storage bounds\n", param_id);
            return false;
        }
        
        // Prepare parameter entry with validation data
        struct ParameterEntry {
            uint16_t param_id;
            uint8_t param_type;    // 1 = float
            uint8_t criticality;   // Safety criticality level
            float value;
            uint16_t checksum;
            uint16_t flags;        // Status flags
        } param_entry;
        
        // Find parameter definition for criticality
        uint8_t param_criticality = PARAM_OPTIONAL;
        for (size_t i = 0; i < sizeof(critical_params) / sizeof(critical_params[0]); i++) {
            if (critical_params[i].param_id == param_id) {
                param_criticality = critical_params[i].criticality;
                break;
            }
        }
        
        param_entry.param_id = param_id;
        param_entry.param_type = 1; // Float
        param_entry.criticality = param_criticality;
        param_entry.value = value;
        param_entry.flags = 0x8000; // Valid flag
        
        // Calculate entry checksum
        uint16_t checksum = 0;
        const uint8_t* entry_data = (const uint8_t*)&param_entry;
        for (size_t i = 0; i < sizeof(ParameterEntry) - sizeof(uint16_t); i++) {
            checksum += entry_data[i];
        }
        param_entry.checksum = checksum;
        
        // Write parameter entry
        if (!param_storage.write_block(param_offset, &param_entry, sizeof(ParameterEntry))) {
            printf("ERROR: Failed to write parameter %u\n", param_id);
            return false;
        }
        
        // Verify write
        ParameterEntry verify_entry;
        if (!param_storage.read_block(&verify_entry, param_offset, sizeof(ParameterEntry))) {
            printf("ERROR: Failed to verify parameter %u write\n", param_id);
            return false;
        }
        
        // Validate verification
        if (memcmp(&param_entry, &verify_entry, sizeof(ParameterEntry)) != 0) {
            printf("ERROR: Parameter %u write verification failed\n", param_id);
            return false;
        }
        
        printf("Parameter %u updated successfully: %.3f\n", param_id, value);
        
        // Update parameter header
        update_parameter_header();
        
        return true;
    }
    
    /**
     * @brief Create parameter backup for recovery
     */
    bool create_parameter_backup() {
        if (backup_storage.size() == 0) {
            return false; // No backup storage available
        }
        
        printf("Creating parameter backup...\n");
        
        if (!backup_storage.copy_area(param_storage)) {
            printf("ERROR: Parameter backup copy failed\n");
            return false;
        }
        
        // Add backup timestamp
        uint32_t timestamp = AP_HAL::millis();
        backup_storage.write_uint32(backup_storage.size() - 4, timestamp);
        
        printf("Parameter backup created with timestamp %u\n", timestamp);
        return true;
    }
    
    /**
     * @brief Restore parameters from backup
     */
    bool restore_from_backup() {
        if (backup_storage.size() == 0) {
            printf("ERROR: No backup storage available\n");
            return false;
        }
        
        printf("Restoring parameters from backup...\n");
        
        // Validate backup integrity
        if (!validate_parameter_storage(backup_storage)) {
            printf("ERROR: Backup storage validation failed\n");
            return false;
        }
        
        // Copy backup to main storage
        if (!param_storage.copy_area(backup_storage)) {
            printf("ERROR: Parameter restore copy failed\n");
            return false;
        }
        
        printf("Parameters restored from backup successfully\n");
        return true;
    }
    
    /**
     * @brief Validate parameter storage integrity
     */
    bool validate_parameter_storage(const StorageAccess& storage) {
        ParameterHeader header;
        
        // Read and validate header
        if (!storage.read_block(&header, 0, sizeof(ParameterHeader))) {
            printf("ERROR: Failed to read parameter header\n");
            return false;
        }
        
        if (header.magic != PARAM_MAGIC) {
            printf("ERROR: Invalid parameter magic: 0x%04X\n", header.magic);
            return false;
        }
        
        if (header.version > PARAM_VERSION) {
            printf("ERROR: Unsupported parameter version: %u\n", header.version);
            return false;
        }
        
        printf("Parameter storage validation passed: %u parameters, version %u\n",
               header.param_count, header.version);
        
        return true;
    }
    
private:
    /**
     * @brief Update parameter header after modifications
     */
    void update_parameter_header() {
        ParameterHeader header = {
            .magic = PARAM_MAGIC,
            .version = PARAM_VERSION,
            .param_count = 0, // Will be calculated
            .checksum = 0,    // Will be calculated
            .timestamp = AP_HAL::millis()
        };
        
        // Count valid parameters
        const uint16_t HEADER_SIZE = sizeof(ParameterHeader);
        const uint16_t PARAM_ENTRY_SIZE = 12;
        
        for (uint16_t i = 0; (HEADER_SIZE + i * PARAM_ENTRY_SIZE) < param_storage.size(); i++) {
            uint16_t flags = param_storage.read_uint16(HEADER_SIZE + i * PARAM_ENTRY_SIZE + 10);
            if (flags & 0x8000) { // Valid flag
                header.param_count++;
            }
        }
        
        // Calculate header checksum
        uint16_t checksum = 0;
        const uint8_t* header_data = (const uint8_t*)&header;
        for (size_t i = 0; i < sizeof(ParameterHeader) - sizeof(uint16_t); i++) {
            checksum += header_data[i];
        }
        header.checksum = checksum;
        
        // Write updated header
        param_storage.write_block(0, &header, sizeof(ParameterHeader));
    }
};
```

### Mission Data Safety

```cpp
/**
 * @brief Safety-critical mission data management
 * 
 * Mission data requires special handling due to its impact on
 * autonomous flight safety and navigation integrity.
 */

class SafeMissionManager {
private:
    StorageAccess mission_storage;
    
    static const uint16_t MISSION_MAGIC = 0x4D56; // "MV"
    static const uint16_t MISSION_VERSION = 3;
    
    struct MissionHeader {
        uint16_t magic;
        uint16_t version;
        uint16_t item_count;
        uint16_t sequence;      // Current mission sequence
        uint32_t checksum;      // Full mission checksum
        uint32_t upload_time;   // Mission upload timestamp
        uint16_t flags;         // Mission status flags
        uint16_t reserved;
    };
    
    struct MissionItem {
        uint16_t command;       // MAVLink command
        uint8_t frame;          // Coordinate frame
        uint8_t autocontinue;   // Auto-continue flag
        float param1, param2;   // Command parameters
        float param3, param4;
        int32_t x, y;          // Position (lat/lon or local)
        float z;               // Altitude
        uint16_t flags;        // Item flags
        uint16_t checksum;     // Item checksum
    };
    
public:
    SafeMissionManager() : mission_storage(StorageManager::StorageMission) {}
    
    /**
     * @brief Upload mission with comprehensive safety validation
     */
    bool upload_mission(const MissionItem* items, uint16_t count) {
        printf("Uploading mission with %u items...\n", count);
        
        // Validate mission constraints
        if (!validate_mission_constraints(items, count)) {
            return false;
        }
        
        // Calculate required storage space
        uint16_t required_size = sizeof(MissionHeader) + (count * sizeof(MissionItem));
        if (required_size > mission_storage.size()) {
            printf("ERROR: Mission too large: %u bytes required, %u available\n",
                   required_size, mission_storage.size());
            return false;
        }
        
        // Create mission header
        MissionHeader header = {
            .magic = MISSION_MAGIC,
            .version = MISSION_VERSION,
            .item_count = count,
            .sequence = 0,
            .checksum = 0, // Will be calculated
            .upload_time = AP_HAL::millis(),
            .flags = 0x0001, // Valid mission flag
            .reserved = 0
        };
        
        // Calculate mission checksum
        uint32_t mission_checksum = calculate_mission_checksum(items, count);
        header.checksum = mission_checksum;
        
        // Write mission header
        if (!mission_storage.write_block(0, &header, sizeof(MissionHeader))) {
            printf("ERROR: Failed to write mission header\n");
            return false;
        }
        
        // Write mission items with individual validation
        uint16_t items_written = 0;
        for (uint16_t i = 0; i < count; i++) {
            uint16_t item_offset = sizeof(MissionHeader) + (i * sizeof(MissionItem));
            
            // Validate individual item
            if (!validate_mission_item(items[i], i)) {
                printf("ERROR: Mission item %u failed validation\n", i);
                return false;
            }
            
            // Calculate item checksum
            MissionItem item_with_checksum = items[i];
            item_with_checksum.checksum = calculate_item_checksum(items[i]);
            
            // Write mission item
            if (!mission_storage.write_block(item_offset, &item_with_checksum, sizeof(MissionItem))) {
                printf("ERROR: Failed to write mission item %u\n", i);
                return false;
            }
            
            items_written++;
        }
        
        // Verify mission integrity
        if (!verify_mission_integrity()) {
            printf("ERROR: Mission integrity verification failed\n");
            return false;
        }
        
        printf("Mission uploaded successfully: %u items\n", items_written);
        return true;
    }
    
    /**
     * @brief Validate mission against safety constraints
     */
    bool validate_mission_constraints(const MissionItem* items, uint16_t count) {
        if (count == 0) {
            printf("ERROR: Empty mission not allowed\n");
            return false;
        }
        
        if (count > 1000) {
            printf("ERROR: Mission too large: %u items (max 1000)\n", count);
            return false;
        }
        
        // Check for required mission elements
        bool has_takeoff = false;
        bool has_landing = false;
        bool has_home = false;
        
        for (uint16_t i = 0; i < count; i++) {
            const MissionItem& item = items[i];
            
            // Check for required commands
            switch (item.command) {
                case 22: // MAV_CMD_NAV_TAKEOFF
                    has_takeoff = true;
                    
                    // Validate takeoff altitude
                    if (item.z < 2.0f || item.z > 150.0f) {
                        printf("ERROR: Takeoff altitude %.1fm outside safe range [2-150]\n", item.z);
                        return false;
                    }
                    break;
                    
                case 21: // MAV_CMD_NAV_LAND
                    has_landing = true;
                    break;
                    
                case 16: // MAV_CMD_NAV_WAYPOINT
                    // Validate waypoint altitude
                    if (item.z < 5.0f || item.z > 400.0f) {
                        printf("ERROR: Waypoint %u altitude %.1fm outside safe range [5-400]\n", i, item.z);
                        return false;
                    }
                    
                    // Validate coordinates (basic sanity check)
                    if (abs(item.x) > 900000000 || abs(item.y) > 1800000000) {
                        printf("ERROR: Waypoint %u coordinates invalid\n", i);
                        return false;
                    }
                    break;
                    
                case 179: // MAV_CMD_DO_SET_HOME
                    has_home = true;
                    break;
            }
            
            // Validate item parameters for safety
            if (isnan(item.param1) || isnan(item.param2) || 
                isnan(item.param3) || isnan(item.param4) || isnan(item.z)) {
                printf("ERROR: Mission item %u contains NaN values\n", i);
                return false;
            }
        }
        
        // Check mission completeness
        if (!has_takeoff) {
            printf("WARNING: Mission missing takeoff command\n");
        }
        
        if (!has_landing) {
            printf("WARNING: Mission missing landing command\n");
        }
        
        printf("Mission validation passed\n");
        return true;
    }
    
    /**
     * @brief Validate individual mission item
     */
    bool validate_mission_item(const MissionItem& item, uint16_t index) {
        // Validate command range
        if (item.command == 0 || item.command > 65535) {
            printf("ERROR: Invalid command %u in item %u\n", item.command, index);
            return false;
        }
        
        // Validate coordinate frame
        if (item.frame > 13) { // MAV_FRAME enum max value
            printf("ERROR: Invalid frame %u in item %u\n", item.frame, index);
            return false;
        }
        
        // Command-specific validation
        switch (item.command) {
            case 16: // MAV_CMD_NAV_WAYPOINT
                // Validate hold time
                if (item.param1 < 0.0f || item.param1 > 3600.0f) {
                    printf("ERROR: Waypoint hold time %.1fs outside range [0-3600]\n", item.param1);
                    return false;
                }
                
                // Validate acceptance radius
                if (item.param2 < 0.0f || item.param2 > 1000.0f) {
                    printf("ERROR: Waypoint radius %.1fm outside range [0-1000]\n", item.param2);
                    return false;
                }
                break;
                
            case 22: // MAV_CMD_NAV_TAKEOFF
                // Validate pitch angle
                if (item.param1 < -45.0f || item.param1 > 45.0f) {
                    printf("ERROR: Takeoff pitch %.1f° outside range [-45, 45]\n", item.param1);
                    return false;
                }
                break;
                
            case 178: // MAV_CMD_DO_CHANGE_SPEED
                // Validate speed
                if (item.param2 < 0.1f || item.param2 > 50.0f) {
                    printf("ERROR: Speed command %.1fm/s outside range [0.1-50]\n", item.param2);
                    return false;
                }
                break;
        }
        
        return true;
    }
    
    /**
     * @brief Calculate mission checksum for integrity verification
     */
    uint32_t calculate_mission_checksum(const MissionItem* items, uint16_t count) {
        uint32_t checksum = 0;
        
        for (uint16_t i = 0; i < count; i++) {
            const uint8_t* item_data = (const uint8_t*)&items[i];
            for (size_t j = 0; j < sizeof(MissionItem) - sizeof(uint16_t); j++) {
                checksum += item_data[j];
            }
        }
        
        return checksum;
    }
    
    /**
     * @brief Calculate individual item checksum
     */
    uint16_t calculate_item_checksum(const MissionItem& item) {
        uint16_t checksum = 0;
        const uint8_t* item_data = (const uint8_t*)&item;
        
        // Calculate checksum excluding the checksum field itself
        for (size_t i = 0; i < sizeof(MissionItem) - sizeof(uint16_t); i++) {
            checksum += item_data[i];
        }
        
        return checksum;
    }
    
    /**
     * @brief Verify mission integrity after upload
     */
    bool verify_mission_integrity() {
        MissionHeader header;
        
        // Read mission header
        if (!mission_storage.read_block(&header, 0, sizeof(MissionHeader))) {
            printf("ERROR: Failed to read mission header for verification\n");
            return false;
        }
        
        // Validate header
        if (header.magic != MISSION_MAGIC) {
            printf("ERROR: Mission header magic mismatch\n");
            return false;
        }
        
        // Verify each mission item
        uint32_t calculated_checksum = 0;
        
        for (uint16_t i = 0; i < header.item_count; i++) {
            MissionItem item;
            uint16_t item_offset = sizeof(MissionHeader) + (i * sizeof(MissionItem));
            
            if (!mission_storage.read_block(&item, item_offset, sizeof(MissionItem))) {
                printf("ERROR: Failed to read mission item %u for verification\n", i);
                return false;
            }
            
            // Verify item checksum
            uint16_t expected_checksum = item.checksum;
            item.checksum = 0; // Clear for calculation
            uint16_t calculated_item_checksum = calculate_item_checksum(item);
            
            if (calculated_item_checksum != expected_checksum) {
                printf("ERROR: Mission item %u checksum mismatch\n", i);
                return false;
            }
            
            // Add to overall checksum
            const uint8_t* item_data = (const uint8_t*)&item;
            for (size_t j = 0; j < sizeof(MissionItem) - sizeof(uint16_t); j++) {
                calculated_checksum += item_data[j];
            }
        }
        
        // Verify overall mission checksum
        if (calculated_checksum != header.checksum) {
            printf("ERROR: Mission checksum mismatch: expected %u, calculated %u\n",
                   header.checksum, calculated_checksum);
            return false;
        }
        
        printf("Mission integrity verification passed\n");
        return true;
    }
};
```

## Conclusion

This comprehensive API documentation provides detailed examples and best practices for using the ArduPilot StorageManager system. The examples demonstrate:

1. **Complete API Coverage**: All StorageAccess methods with practical usage examples
2. **Error Handling**: Robust error detection, retry mechanisms, and recovery procedures
3. **Safety-Critical Usage**: Parameter and mission management with validation and backup
4. **Performance Optimization**: Efficient storage access patterns and memory usage
5. **Platform Features**: MicroSD file storage integration and cross-platform compatibility

### Key Safety Considerations

- Always validate data before writing to storage
- Implement backup and recovery mechanisms for critical data
- Use checksums and integrity verification for important storage operations
- Monitor storage health and implement graceful degradation
- Follow atomic operation patterns to ensure data consistency

### Performance Best Practices

- Batch small operations into larger block transfers
- Use aligned access patterns for optimal performance
- Monitor access patterns to identify optimization opportunities
- Consider storage medium characteristics (flash vs. file system)
- Implement appropriate retry and timeout mechanisms

For additional information, refer to the StorageManager source code in `libraries/StorageManager/` and the Hardware Abstraction Layer documentation in `libraries/AP_HAL/`.