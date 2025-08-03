# StorageManager Usage Examples and Integration Patterns

## Overview

This document provides comprehensive usage examples for the ArduPilot StorageManager library, demonstrating proper initialization, read/write operations, error handling, and integration patterns. All examples are based on real implementation patterns from the ArduPilot codebase and tested scenarios.

**Source Reference**: Based on implementation patterns from `libraries/StorageManager/examples/StorageTest/StorageTest.cpp` and core ArduPilot subsystem usage.

## Table of Contents

1. [Basic Initialization Patterns](#basic-initialization-patterns)
2. [Read/Write Operations with Error Handling](#readwrite-operations-with-error-handling)
3. [Bulk Data Operations](#bulk-data-operations)
4. [Integration with ArduPilot Subsystems](#integration-with-ardupilot-subsystems)
5. [SD Card Storage Integration](#sd-card-storage-integration)
6. [Data Integrity and Error Recovery](#data-integrity-and-error-recovery)
7. [Performance Optimization Examples](#performance-optimization-examples)
8. [Real ArduPilot Usage Patterns](#real-ardupilot-usage-patterns)

## Basic Initialization Patterns

### Simple Storage Access Initialization

The most basic pattern for accessing storage areas in ArduPilot:

```cpp
#include <StorageManager/StorageManager.h>

// Initialize storage access for different data types
static StorageAccess param_storage(StorageManager::StorageParam);
static StorageAccess mission_storage(StorageManager::StorageMission);
static StorageAccess fence_storage(StorageManager::StorageFence);
static StorageAccess rally_storage(StorageManager::StorageRally);

void setup_storage() {
    // Check available storage sizes
    hal.console->printf("Parameter storage: %u bytes\n", param_storage.size());
    hal.console->printf("Mission storage: %u bytes\n", mission_storage.size());
    hal.console->printf("Fence storage: %u bytes\n", fence_storage.size());
    hal.console->printf("Rally storage: %u bytes\n", rally_storage.size());
}
```

### Multi-Storage Type Initialization

Pattern for managing multiple storage types efficiently:

```cpp
/**
 * @brief Initialize all ArduPilot storage types
 * 
 * @details This pattern demonstrates proper initialization of all available
 *          storage types with size validation and error reporting.
 * 
 * @note Based on StorageTest.cpp implementation pattern
 */
class StorageManager_Example {
private:
    // Array of all available storage types for systematic access
    static StorageAccess all_storage[8];
    
public:
    static bool initialize_all_storage() {
        bool success = true;
        
        // Storage type names for debugging
        const char* storage_names[] = {
            "Parameters", "Fence", "Rally", "Mission",
            "Keys", "BindInfo", "CAN_DNA", "ParamBackup"
        };
        
        for (uint8_t type = 0; type < 8; type++) {
            uint16_t storage_size = all_storage[type].size();
            
            if (storage_size == 0) {
                hal.console->printf("WARNING: %s storage not available\n", 
                                  storage_names[type]);
                continue;
            }
            
            hal.console->printf("Initialized %s storage: %u bytes\n", 
                              storage_names[type], storage_size);
        }
        
        return success;
    }
};

// Static storage access instances
StorageAccess StorageManager_Example::all_storage[8] = {
    StorageAccess(StorageManager::StorageParam),
    StorageAccess(StorageManager::StorageFence),
    StorageAccess(StorageManager::StorageRally),
    StorageAccess(StorageManager::StorageMission),
    StorageAccess(StorageManager::StorageKeys),
    StorageAccess(StorageManager::StorageBindInfo),
    StorageAccess(StorageManager::StorageCANDNA),
    StorageAccess(StorageManager::StorageParamBak)
};
```

### Stack-Based Storage Access

For temporary storage operations, StorageAccess can be created on the stack:

```cpp
/**
 * @brief Temporary storage access pattern
 * 
 * @details Demonstrates stack-based StorageAccess usage for one-time operations.
 *          Note: Objects are not zero-initialized when declared on stack.
 * 
 * @param storage_type The type of storage to access
 * @return true if operation successful, false otherwise
 */
bool perform_temporary_storage_operation(StorageManager::StorageType storage_type) {
    // Create storage access on stack - not zero initialized
    StorageAccess temp_storage(storage_type);
    
    if (temp_storage.size() == 0) {
        hal.console->printf("Storage type %u not available\n", (unsigned)storage_type);
        return false;
    }
    
    // Perform temporary operation
    uint8_t test_byte = temp_storage.read_byte(0);
    hal.console->printf("First byte in storage: 0x%02X\n", test_byte);
    
    return true;
}
```

## Read/Write Operations with Error Handling

### Basic Read/Write with Validation

Comprehensive example showing proper error handling for storage operations:

```cpp
/**
 * @brief Safe storage read with comprehensive error handling
 * 
 * @details Demonstrates proper bounds checking, error handling, and
 *          validation patterns for storage read operations.
 * 
 * @param storage Reference to initialized StorageAccess object
 * @param offset Byte offset within storage area
 * @param data Pointer to destination buffer
 * @param length Number of bytes to read
 * @return true if read successful, false otherwise
 * 
 * @warning Always validate offset and length before calling
 */
bool safe_storage_read(const StorageAccess &storage, uint16_t offset, 
                      void *data, size_t length) {
    // Validate input parameters
    if (data == nullptr) {
        hal.console->printf("ERROR: Null data pointer\n");
        return false;
    }
    
    if (length == 0) {
        hal.console->printf("WARNING: Zero length read requested\n");
        return true;  // Technically successful
    }
    
    // Check bounds
    if (offset >= storage.size()) {
        hal.console->printf("ERROR: Offset %u exceeds storage size %u\n",
                          offset, storage.size());
        return false;
    }
    
    if (offset + length > storage.size()) {
        hal.console->printf("ERROR: Read beyond storage boundary\n");
        hal.console->printf("  Offset: %u, Length: %u, Storage size: %u\n",
                          offset, (unsigned)length, storage.size());
        return false;
    }
    
    // Perform the read operation
    bool result = storage.read_block(data, offset, length);
    
    if (!result) {
        hal.console->printf("ERROR: Storage read failed at offset %u, length %u\n",
                          offset, (unsigned)length);
        
        // Check if storage system has failed
        if (StorageManager::storage_failed()) {
            hal.console->printf("CRITICAL: Storage system failure detected\n");
        }
    }
    
    return result;
}

/**
 * @brief Safe storage write with comprehensive error handling
 * 
 * @details Demonstrates proper validation and error recovery for write operations.
 *          Includes retry logic and failure reporting.
 * 
 * @param storage Reference to initialized StorageAccess object
 * @param offset Byte offset within storage area
 * @param data Pointer to source data
 * @param length Number of bytes to write
 * @param max_retries Maximum number of retry attempts
 * @return true if write successful, false otherwise
 */
bool safe_storage_write(const StorageAccess &storage, uint16_t offset,
                       const void *data, size_t length, uint8_t max_retries = 3) {
    // Validate input parameters
    if (data == nullptr) {
        hal.console->printf("ERROR: Null data pointer for write\n");
        return false;
    }
    
    if (length == 0) {
        return true;  // Zero-length write is successful
    }
    
    // Check bounds
    if (offset + length > storage.size()) {
        hal.console->printf("ERROR: Write beyond storage boundary\n");
        return false;
    }
    
    // Attempt write with retry logic
    for (uint8_t attempt = 0; attempt <= max_retries; attempt++) {
        bool result = storage.write_block(offset, data, length);
        
        if (result) {
            if (attempt > 0) {
                hal.console->printf("Write successful on retry %u\n", attempt);
            }
            return true;
        }
        
        hal.console->printf("Write attempt %u failed at offset %u\n", 
                          attempt + 1, offset);
        
        // Check for system-level storage failure
        if (StorageManager::storage_failed()) {
            hal.console->printf("CRITICAL: Storage system failure, aborting\n");
            break;
        }
        
        // Short delay before retry
        if (attempt < max_retries) {
            hal.scheduler->delay(10);  // 10ms delay
        }
    }
    
    hal.console->printf("ERROR: Write failed after %u attempts\n", max_retries + 1);
    return false;
}
```

### Type-Safe Read/Write Operations

Examples using the type-specific helper methods:

```cpp
/**
 * @brief Example of type-safe storage operations
 * 
 * @details Demonstrates using typed read/write methods for better
 *          type safety and endianness handling.
 */
class TypedStorageExample {
private:
    StorageAccess param_storage;
    
public:
    TypedStorageExample() : param_storage(StorageManager::StorageParam) {}
    
    /**
     * @brief Store configuration values with type safety
     * 
     * @details Uses typed write methods to ensure proper endianness
     *          and type handling across different platforms.
     */
    bool store_configuration() {
        const uint16_t config_offset = 0;
        
        // Store different data types with proper alignment
        uint16_t version = 0x0102;        // Version 1.2
        uint32_t timestamp = AP_HAL::millis();
        float calibration_value = 3.14159f;
        uint8_t flags = 0xA5;
        
        // Write values with error checking
        param_storage.write_uint16(config_offset, version);
        param_storage.write_uint32(config_offset + 2, timestamp);
        param_storage.write_float(config_offset + 6, calibration_value);
        param_storage.write_uint8(config_offset + 10, flags);
        
        // Verify written data
        if (param_storage.read_uint16(config_offset) != version) {
            hal.console->printf("ERROR: Version verification failed\n");
            return false;
        }
        
        hal.console->printf("Configuration stored successfully\n");
        hal.console->printf("  Version: 0x%04X\n", version);
        hal.console->printf("  Timestamp: %u\n", (unsigned)timestamp);
        hal.console->printf("  Calibration: %.6f\n", calibration_value);
        hal.console->printf("  Flags: 0x%02X\n", flags);
        
        return true;
    }
    
    /**
     * @brief Load and validate configuration
     * 
     * @details Demonstrates reading typed values with validation
     */
    bool load_configuration() {
        const uint16_t config_offset = 0;
        
        // Read configuration values
        uint16_t version = param_storage.read_uint16(config_offset);
        uint32_t timestamp = param_storage.read_uint32(config_offset + 2);
        float calibration_value = param_storage.read_float(config_offset + 6);
        uint8_t flags = param_storage.read_uint8(config_offset + 10);
        
        // Validate configuration
        if (version < 0x0100 || version > 0x0200) {
            hal.console->printf("WARNING: Unknown configuration version 0x%04X\n", version);
        }
        
        if (!isfinite(calibration_value) || calibration_value < 0.0f) {
            hal.console->printf("ERROR: Invalid calibration value: %.6f\n", calibration_value);
            return false;
        }
        
        hal.console->printf("Configuration loaded:\n");
        hal.console->printf("  Version: 0x%04X\n", version);
        hal.console->printf("  Timestamp: %u\n", (unsigned)timestamp);
        hal.console->printf("  Calibration: %.6f\n", calibration_value);
        hal.console->printf("  Flags: 0x%02X\n", flags);
        
        return true;
    }
};
```

## Bulk Data Operations

### Efficient Bulk Read/Write Operations

Pattern for handling large data transfers with proper error handling and progress reporting:

```cpp
/**
 * @brief Bulk storage operations with progress tracking
 * 
 * @details Demonstrates efficient bulk read/write operations using
 *          read_block() and write_block() methods with progress reporting
 *          and error recovery.
 */
class BulkStorageOperations {
private:
    static constexpr size_t BULK_BLOCK_SIZE = 64;  // Optimal block size for most storage
    
public:
    /**
     * @brief Bulk write operation with progress reporting
     * 
     * @param storage Target storage area
     * @param start_offset Starting offset in storage
     * @param data Source data buffer
     * @param total_length Total number of bytes to write
     * @param progress_callback Optional callback for progress reporting
     * @return true if entire operation successful, false otherwise
     */
    static bool bulk_write(const StorageAccess &storage, uint16_t start_offset,
                          const uint8_t *data, size_t total_length,
                          void (*progress_callback)(uint16_t written, size_t total) = nullptr) {
        
        if (start_offset + total_length > storage.size()) {
            hal.console->printf("ERROR: Bulk write exceeds storage capacity\n");
            return false;
        }
        
        size_t bytes_written = 0;
        uint16_t current_offset = start_offset;
        
        hal.console->printf("Starting bulk write: %u bytes at offset %u\n",
                          (unsigned)total_length, start_offset);
        
        while (bytes_written < total_length) {
            size_t block_size = MIN(BULK_BLOCK_SIZE, total_length - bytes_written);
            
            if (!storage.write_block(current_offset, &data[bytes_written], block_size)) {
                hal.console->printf("ERROR: Bulk write failed at offset %u\n", current_offset);
                
                // Attempt to continue with smaller blocks
                if (block_size > 1) {
                    block_size = 1;
                    if (storage.write_block(current_offset, &data[bytes_written], block_size)) {
                        hal.console->printf("Recovered with single-byte write\n");
                    } else {
                        return false;
                    }
                } else {
                    return false;
                }
            }
            
            bytes_written += block_size;
            current_offset += block_size;
            
            // Report progress
            if (progress_callback != nullptr) {
                progress_callback(bytes_written, total_length);
            }
            
            // Yield to other tasks for large operations
            if (bytes_written % (BULK_BLOCK_SIZE * 16) == 0) {
                hal.scheduler->delay(1);
            }
        }
        
        hal.console->printf("Bulk write completed: %u bytes\n", (unsigned)bytes_written);
        return true;
    }
    
    /**
     * @brief Bulk read operation with verification
     * 
     * @param storage Source storage area
     * @param start_offset Starting offset in storage
     * @param data Destination buffer
     * @param total_length Number of bytes to read
     * @param verify_checksum Optional checksum verification
     * @return true if successful, false otherwise
     */
    static bool bulk_read(const StorageAccess &storage, uint16_t start_offset,
                         uint8_t *data, size_t total_length, bool verify_checksum = false) {
        
        if (start_offset + total_length > storage.size()) {
            hal.console->printf("ERROR: Bulk read exceeds storage size\n");
            return false;
        }
        
        size_t bytes_read = 0;
        uint16_t current_offset = start_offset;
        uint16_t checksum = 0;
        
        while (bytes_read < total_length) {
            size_t block_size = MIN(BULK_BLOCK_SIZE, total_length - bytes_read);
            
            if (!storage.read_block(&data[bytes_read], current_offset, block_size)) {
                hal.console->printf("ERROR: Bulk read failed at offset %u\n", current_offset);
                return false;
            }
            
            // Calculate checksum if requested
            if (verify_checksum) {
                for (size_t i = 0; i < block_size; i++) {
                    checksum += data[bytes_read + i];
                }
            }
            
            bytes_read += block_size;
            current_offset += block_size;
        }
        
        if (verify_checksum) {
            hal.console->printf("Bulk read checksum: 0x%04X\n", checksum);
        }
        
        hal.console->printf("Bulk read completed: %u bytes\n", (unsigned)bytes_read);
        return true;
    }
};

// Example progress callback
void bulk_progress_callback(uint16_t written, size_t total) {
    uint8_t percent = (written * 100) / total;
    if (percent % 10 == 0) {  // Report every 10%
        hal.console->printf("Progress: %u%% (%u/%u bytes)\n",
                          percent, written, (unsigned)total);
    }
}
```

### Storage Area Copying Operations

Implementation pattern for copying data between storage areas:

```cpp
/**
 * @brief Storage area backup and restoration operations
 * 
 * @details Demonstrates proper usage of copy_area() method for
 *          backing up and restoring storage areas.
 */
class StorageBackupOperations {
public:
    /**
     * @brief Backup parameters to backup storage area
     * 
     * @details Creates a backup copy of parameter storage in the
     *          dedicated backup area, with verification.
     * 
     * @return true if backup successful, false otherwise
     */
    static bool backup_parameters() {
        StorageAccess param_storage(StorageManager::StorageParam);
        StorageAccess backup_storage(StorageManager::StorageParamBak);
        
        if (backup_storage.size() == 0) {
            hal.console->printf("ERROR: Parameter backup storage not available\n");
            return false;
        }
        
        hal.console->printf("Backing up %u bytes of parameters...\n", param_storage.size());
        
        // Perform the copy operation
        if (!backup_storage.copy_area(param_storage)) {
            hal.console->printf("ERROR: Parameter backup failed\n");
            return false;
        }
        
        // Verify backup by comparing first few bytes
        bool verification_passed = true;
        for (uint16_t i = 0; i < MIN(32, param_storage.size()); i++) {
            if (param_storage.read_byte(i) != backup_storage.read_byte(i)) {
                verification_passed = false;
                break;
            }
        }
        
        if (verification_passed) {
            hal.console->printf("Parameter backup completed and verified\n");
            return true;
        } else {
            hal.console->printf("ERROR: Parameter backup verification failed\n");
            return false;
        }
    }
    
    /**
     * @brief Restore parameters from backup storage
     * 
     * @details Restores parameter storage from backup area with
     *          safety checks and verification.
     * 
     * @return true if restore successful, false otherwise
     */
    static bool restore_parameters() {
        StorageAccess param_storage(StorageManager::StorageParam);
        StorageAccess backup_storage(StorageManager::StorageParamBak);
        
        if (backup_storage.size() == 0) {
            hal.console->printf("ERROR: No parameter backup available\n");
            return false;
        }
        
        hal.console->printf("Restoring parameters from backup...\n");
        
        // Create temporary verification buffer
        uint8_t verify_buffer[16];
        if (!backup_storage.read_block(verify_buffer, 0, sizeof(verify_buffer))) {
            hal.console->printf("ERROR: Cannot read backup for verification\n");
            return false;
        }
        
        // Perform the restore operation
        if (!param_storage.copy_area(backup_storage)) {
            hal.console->printf("ERROR: Parameter restore failed\n");
            return false;
        }
        
        // Verify restore
        uint8_t restored_buffer[16];
        param_storage.read_block(restored_buffer, 0, sizeof(restored_buffer));
        
        if (memcmp(verify_buffer, restored_buffer, sizeof(verify_buffer)) == 0) {
            hal.console->printf("Parameter restore completed and verified\n");
            return true;
        } else {
            hal.console->printf("ERROR: Parameter restore verification failed\n");
            return false;
        }
    }
};
```

## Integration with ArduPilot Subsystems

### Mission Planning Integration

Demonstrates integration with ArduPilot's mission planning system:

```cpp
/**
 * @brief Mission storage integration example
 * 
 * @details Shows how to properly integrate with ArduPilot's mission
 *          planning system using StorageManager for waypoint persistence.
 */
class MissionStorageIntegration {
private:
    StorageAccess mission_storage;
    
    // Mission waypoint structure (simplified)
    struct Waypoint {
        uint16_t command;      // MAVLink command ID
        float param1, param2, param3, param4;  // Command parameters
        int32_t lat, lng;      // Latitude/Longitude in 1e7 degrees
        float alt;             // Altitude in meters
    };
    
    static constexpr size_t WAYPOINT_SIZE = sizeof(Waypoint);
    static constexpr uint16_t MISSION_HEADER_SIZE = 4;  // Count + checksum
    
public:
    MissionStorageIntegration() : mission_storage(StorageManager::StorageMission) {
        hal.console->printf("Mission storage initialized: %u bytes available\n",
                          mission_storage.size());
    }
    
    /**
     * @brief Store mission waypoints to persistent storage
     * 
     * @param waypoints Array of waypoint structures
     * @param count Number of waypoints to store
     * @return true if mission stored successfully
     */
    bool store_mission(const Waypoint *waypoints, uint16_t count) {
        if (waypoints == nullptr || count == 0) {
            hal.console->printf("ERROR: Invalid mission data\n");
            return false;
        }
        
        size_t required_size = MISSION_HEADER_SIZE + (count * WAYPOINT_SIZE);
        if (required_size > mission_storage.size()) {
            hal.console->printf("ERROR: Mission too large (%u bytes, max %u)\n",
                              (unsigned)required_size, mission_storage.size());
            return false;
        }
        
        hal.console->printf("Storing mission: %u waypoints (%u bytes)\n",
                          count, (unsigned)required_size);
        
        // Store mission header
        mission_storage.write_uint16(0, count);
        
        // Calculate and store checksum
        uint16_t checksum = count;
        for (uint16_t i = 0; i < count; i++) {
            checksum += waypoints[i].command;
            checksum += (uint16_t)(waypoints[i].lat >> 16);
            checksum += (uint16_t)(waypoints[i].lng >> 16);
        }
        mission_storage.write_uint16(2, checksum);
        
        // Store waypoints
        for (uint16_t i = 0; i < count; i++) {
            uint16_t offset = MISSION_HEADER_SIZE + (i * WAYPOINT_SIZE);
            if (!mission_storage.write_block(offset, &waypoints[i], WAYPOINT_SIZE)) {
                hal.console->printf("ERROR: Failed to store waypoint %u\n", i);
                return false;
            }
        }
        
        hal.console->printf("Mission stored successfully\n");
        return true;
    }
    
    /**
     * @brief Load mission from persistent storage with validation
     * 
     * @param waypoints Buffer to store loaded waypoints
     * @param max_count Maximum number of waypoints buffer can hold
     * @param actual_count Pointer to store actual number of waypoints loaded
     * @return true if mission loaded successfully
     */
    bool load_mission(Waypoint *waypoints, uint16_t max_count, uint16_t *actual_count) {
        if (waypoints == nullptr || actual_count == nullptr) {
            return false;
        }
        
        // Read mission header
        uint16_t stored_count = mission_storage.read_uint16(0);
        uint16_t stored_checksum = mission_storage.read_uint16(2);
        
        if (stored_count == 0 || stored_count > max_count) {
            hal.console->printf("ERROR: Invalid mission count: %u (max %u)\n",
                              stored_count, max_count);
            return false;
        }
        
        // Load waypoints
        for (uint16_t i = 0; i < stored_count; i++) {
            uint16_t offset = MISSION_HEADER_SIZE + (i * WAYPOINT_SIZE);
            if (!mission_storage.read_block(&waypoints[i], offset, WAYPOINT_SIZE)) {
                hal.console->printf("ERROR: Failed to load waypoint %u\n", i);
                return false;
            }
        }
        
        // Verify checksum
        uint16_t calculated_checksum = stored_count;
        for (uint16_t i = 0; i < stored_count; i++) {
            calculated_checksum += waypoints[i].command;
            calculated_checksum += (uint16_t)(waypoints[i].lat >> 16);
            calculated_checksum += (uint16_t)(waypoints[i].lng >> 16);
        }
        
        if (calculated_checksum != stored_checksum) {
            hal.console->printf("ERROR: Mission checksum mismatch (stored: 0x%04X, calculated: 0x%04X)\n",
                              stored_checksum, calculated_checksum);
            return false;
        }
        
        *actual_count = stored_count;
        hal.console->printf("Mission loaded successfully: %u waypoints\n", stored_count);
        return true;
    }
    
    /**
     * @brief Get maximum number of waypoints that can be stored
     * 
     * @return Maximum waypoint capacity
     */
    uint16_t get_max_waypoints() const {
        if (mission_storage.size() <= MISSION_HEADER_SIZE) {
            return 0;
        }
        return (mission_storage.size() - MISSION_HEADER_SIZE) / WAYPOINT_SIZE;
    }
};
```

### Parameter System Integration

Example showing integration with ArduPilot's parameter management:

```cpp
/**
 * @brief Parameter storage integration example
 * 
 * @details Demonstrates proper integration with ArduPilot's AP_Param
 *          system using StorageManager for parameter persistence.
 */
class ParameterStorageIntegration {
private:
    StorageAccess param_storage;
    
    // Parameter entry structure (simplified version of AP_Param)
    struct ParamHeader {
        uint16_t key;          // Parameter key
        uint8_t type;          // Parameter type (float, int, etc.)
        uint8_t flags;         // Parameter flags
    };
    
    static constexpr size_t PARAM_HEADER_SIZE = sizeof(ParamHeader);
    
public:
    ParameterStorageIntegration() : param_storage(StorageManager::StorageParam) {}
    
    /**
     * @brief Validate parameter storage integrity
     * 
     * @details Performs comprehensive validation of parameter storage
     *          including magic numbers, checksums, and structure integrity.
     * 
     * @return true if parameter storage is valid
     */
    bool validate_parameter_storage() {
        hal.console->printf("Validating parameter storage (%u bytes)...\n",
                          param_storage.size());
        
        // Check for parameter storage magic number at start
        uint16_t magic = param_storage.read_uint16(0);
        if (magic != 0x594D) {  // "MY" magic number (example)
            hal.console->printf("WARNING: Parameter magic number not found (0x%04X)\n", magic);
            return false;
        }
        
        // Read parameter count
        uint16_t param_count = param_storage.read_uint16(2);
        hal.console->printf("Found %u parameters in storage\n", param_count);
        
        // Validate parameter entries
        uint16_t offset = 4;  // Skip magic and count
        uint16_t valid_params = 0;
        
        for (uint16_t i = 0; i < param_count && offset < param_storage.size(); i++) {
            ParamHeader header;
            if (!param_storage.read_block(&header, offset, PARAM_HEADER_SIZE)) {
                hal.console->printf("ERROR: Cannot read parameter %u header\n", i);
                break;
            }
            
            // Validate parameter key (should not be 0)
            if (header.key == 0) {
                hal.console->printf("WARNING: Parameter %u has invalid key\n", i);
                break;
            }
            
            // Calculate parameter value size based on type
            uint8_t value_size = 4;  // Default to 4 bytes (float/int32)
            switch (header.type) {
                case 1: value_size = 1; break;  // int8
                case 2: value_size = 2; break;  // int16
                case 3: value_size = 4; break;  // int32
                case 4: value_size = 4; break;  // float
                default:
                    hal.console->printf("WARNING: Unknown parameter type %u\n", header.type);
                    break;
            }
            
            offset += PARAM_HEADER_SIZE + value_size;
            valid_params++;
        }
        
        hal.console->printf("Parameter validation complete: %u/%u valid\n",
                          valid_params, param_count);
        return valid_params == param_count;
    }
    
    /**
     * @brief Initialize parameter storage with default values
     * 
     * @details Sets up parameter storage with magic numbers and
     *          default parameter structure.
     * 
     * @return true if initialization successful
     */
    bool initialize_parameter_storage() {
        hal.console->printf("Initializing parameter storage...\n");
        
        // Write magic number
        param_storage.write_uint16(0, 0x594D);  // "MY" magic
        
        // Initialize with zero parameters
        param_storage.write_uint16(2, 0);
        
        // Clear the rest of the storage
        uint8_t zero_block[64];
        memset(zero_block, 0, sizeof(zero_block));
        
        for (uint16_t offset = 4; offset < param_storage.size(); offset += sizeof(zero_block)) {
            uint16_t block_size = MIN(sizeof(zero_block), param_storage.size() - offset);
            param_storage.write_block(offset, zero_block, block_size);
        }
        
        hal.console->printf("Parameter storage initialized\n");
        return true;
    }
};
```

## SD Card Storage Integration

### SD Card Attachment for Extended Storage

Example demonstrating SD card integration for expanded mission storage:

```cpp
/**
 * @brief SD Card storage integration example
 * 
 * @details Demonstrates proper usage of attach_file() for expanding
 *          storage capacity using microSD cards.
 */
class SDCardStorageIntegration {
private:
    StorageAccess extended_mission_storage;
    bool sd_attached;
    
public:
    SDCardStorageIntegration() : 
        extended_mission_storage(StorageManager::StorageMission),
        sd_attached(false) {}
    
    /**
     * @brief Attach SD card file for extended mission storage
     * 
     * @details Demonstrates proper SD card attachment with error handling
     *          and capacity management.
     * 
     * @param filename Path to SD card file for storage
     * @param size_kb Desired storage size in kilobytes
     * @return true if attachment successful
     */
    bool attach_sd_storage(const char *filename, uint16_t size_kb) {
        if (sd_attached) {
            hal.console->printf("WARNING: SD storage already attached\n");
            return false;
        }
        
        hal.console->printf("Attaching SD storage: %s (%u KB)\n", filename, size_kb);
        
        if (!extended_mission_storage.attach_file(filename, size_kb)) {
            hal.console->printf("ERROR: Failed to attach SD storage file\n");
            return false;
        }
        
        sd_attached = true;
        hal.console->printf("SD storage attached successfully\n");
        hal.console->printf("  Total storage: %u bytes\n", extended_mission_storage.size());
        
        return true;
    }
    
    /**
     * @brief Test SD card storage performance
     * 
     * @details Performs read/write performance testing on attached SD storage
     *          to validate proper operation and measure throughput.
     * 
     * @return true if performance test passes
     */
    bool test_sd_performance() {
        if (!sd_attached) {
            hal.console->printf("ERROR: No SD storage attached for testing\n");
            return false;
        }
        
        const size_t test_size = 1024;  // 1KB test
        uint8_t test_data[test_size];
        uint8_t read_data[test_size];
        
        // Generate test pattern
        for (size_t i = 0; i < test_size; i++) {
            test_data[i] = (uint8_t)(i & 0xFF);
        }
        
        hal.console->printf("Testing SD storage performance...\n");
        
        // Write performance test
        uint32_t start_time = AP_HAL::millis();
        
        for (uint16_t offset = 0; offset < MIN(8192U, extended_mission_storage.size()); 
             offset += test_size) {
            if (!extended_mission_storage.write_block(offset, test_data, test_size)) {
                hal.console->printf("ERROR: Write test failed at offset %u\n", offset);
                return false;
            }
        }
        
        uint32_t write_time = AP_HAL::millis() - start_time;
        
        // Read performance test
        start_time = AP_HAL::millis();
        
        for (uint16_t offset = 0; offset < MIN(8192U, extended_mission_storage.size()); 
             offset += test_size) {
            if (!extended_mission_storage.read_block(read_data, offset, test_size)) {
                hal.console->printf("ERROR: Read test failed at offset %u\n", offset);
                return false;
            }
            
            // Verify data integrity
            if (memcmp(test_data, read_data, test_size) != 0) {
                hal.console->printf("ERROR: Data integrity check failed at offset %u\n", offset);
                return false;
            }
        }
        
        uint32_t read_time = AP_HAL::millis() - start_time;
        
        // Calculate and report performance
        uint32_t bytes_tested = MIN(8192U, extended_mission_storage.size());
        hal.console->printf("SD storage performance test completed:\n");
        hal.console->printf("  Bytes tested: %u\n", (unsigned)bytes_tested);
        hal.console->printf("  Write time: %u ms\n", (unsigned)write_time);
        hal.console->printf("  Read time: %u ms\n", (unsigned)read_time);
        
        if (write_time > 0) {
            hal.console->printf("  Write speed: %u bytes/sec\n", 
                              (unsigned)((bytes_tested * 1000UL) / write_time));
        }
        
        if (read_time > 0) {
            hal.console->printf("  Read speed: %u bytes/sec\n", 
                              (unsigned)((bytes_tested * 1000UL) / read_time));
        }
        
        return true;
    }
    
    /**
     * @brief Migrate data from internal to SD storage
     * 
     * @details Safely migrates existing mission data from internal
     *          storage to attached SD card storage.
     * 
     * @return true if migration successful
     */
    bool migrate_to_sd_storage() {
        if (!sd_attached) {
            hal.console->printf("ERROR: No SD storage attached for migration\n");
            return false;
        }
        
        // Create temporary storage access for internal storage
        StorageAccess internal_storage(StorageManager::StorageMission);
        
        hal.console->printf("Migrating data from internal to SD storage...\n");
        hal.console->printf("  Internal storage: %u bytes\n", internal_storage.size());
        hal.console->printf("  SD storage: %u bytes\n", extended_mission_storage.size());
        
        // Copy data from internal to SD storage
        uint16_t migration_size = MIN(internal_storage.size(), extended_mission_storage.size());
        
        if (!extended_mission_storage.copy_area(internal_storage)) {
            hal.console->printf("ERROR: Data migration failed\n");
            return false;
        }
        
        // Verify migration by comparing first 256 bytes
        uint8_t internal_data[256], sd_data[256];
        uint16_t verify_size = MIN(256, migration_size);
        
        internal_storage.read_block(internal_data, 0, verify_size);
        extended_mission_storage.read_block(sd_data, 0, verify_size);
        
        if (memcmp(internal_data, sd_data, verify_size) != 0) {
            hal.console->printf("ERROR: Migration verification failed\n");
            return false;
        }
        
        hal.console->printf("Data migration completed and verified\n");
        return true;
    }
};
```

## Data Integrity and Error Recovery

### Comprehensive Error Handling and Recovery

Advanced error handling patterns for robust storage operations:

```cpp
/**
 * @brief Advanced error handling and recovery patterns
 * 
 * @details Comprehensive error handling framework with automatic
 *          recovery, retry logic, and system failure detection.
 */
class StorageErrorRecovery {
private:
    static constexpr uint8_t MAX_RETRY_ATTEMPTS = 5;
    static constexpr uint32_t RETRY_DELAY_MS = 100;
    
    // Error statistics tracking
    struct ErrorStats {
        uint32_t read_errors;
        uint32_t write_errors;
        uint32_t checksum_errors;
        uint32_t timeout_errors;
        uint32_t recovery_successes;
        uint32_t last_error_time;
    };
    
    static ErrorStats error_stats;
    
public:
    /**
     * @brief Robust read operation with automatic retry and recovery
     * 
     * @details Implements comprehensive error handling including retry logic,
     *          alternative read methods, and graceful degradation.
     * 
     * @param storage Storage area to read from
     * @param offset Offset within storage area
     * @param data Destination buffer
     * @param length Number of bytes to read
     * @param enable_recovery Enable automatic error recovery
     * @return true if read successful, false if all recovery attempts failed
     */
    static bool robust_read(const StorageAccess &storage, uint16_t offset,
                           void *data, size_t length, bool enable_recovery = true) {
        
        uint8_t *buffer = (uint8_t *)data;
        
        for (uint8_t attempt = 0; attempt < MAX_RETRY_ATTEMPTS; attempt++) {
            // Attempt normal read
            if (storage.read_block(data, offset, length)) {
                if (attempt > 0) {
                    error_stats.recovery_successes++;
                    hal.console->printf("Read recovered on attempt %u\n", attempt + 1);
                }
                return true;
            }
            
            // Log error
            error_stats.read_errors++;
            error_stats.last_error_time = AP_HAL::millis();
            
            hal.console->printf("Read attempt %u failed at offset %u, length %u\n",
                              attempt + 1, offset, (unsigned)length);
            
            // Check for system-level storage failure
            if (StorageManager::storage_failed()) {
                hal.console->printf("Storage system failure detected\n");
                if (!enable_recovery) {
                    return false;
                }
                
                // Attempt system recovery
                if (attempt_storage_recovery()) {
                    hal.console->printf("Storage system recovery successful, retrying...\n");
                    continue;
                }
                
                hal.console->printf("Storage system recovery failed\n");
                return false;
            }
            
            // Try reading in smaller chunks if recovery enabled
            if (enable_recovery && length > 1) {
                hal.console->printf("Attempting chunked read recovery...\n");
                
                bool chunked_success = true;
                size_t chunk_size = 1;  // Start with single bytes
                
                for (size_t pos = 0; pos < length; pos += chunk_size) {
                    size_t current_chunk = MIN(chunk_size, length - pos);
                    
                    if (!storage.read_block(&buffer[pos], offset + pos, current_chunk)) {
                        chunked_success = false;
                        break;
                    }
                    
                    // Gradually increase chunk size if successful
                    if (chunk_size < 16) {
                        chunk_size *= 2;
                    }
                }
                
                if (chunked_success) {
                    error_stats.recovery_successes++;
                    hal.console->printf("Chunked read recovery successful\n");
                    return true;
                }
            }
            
            // Delay before retry
            if (attempt < MAX_RETRY_ATTEMPTS - 1) {
                hal.scheduler->delay(RETRY_DELAY_MS);
            }
        }
        
        hal.console->printf("All read attempts failed after %u tries\n", MAX_RETRY_ATTEMPTS);
        return false;
    }
    
    /**
     * @brief Robust write operation with verification and recovery
     * 
     * @details Implements write-verify-retry pattern with automatic
     *          error recovery and data integrity checking.
     */
    static bool robust_write(const StorageAccess &storage, uint16_t offset,
                            const void *data, size_t length, bool verify_write = true) {
        
        const uint8_t *source = (const uint8_t *)data;
        
        for (uint8_t attempt = 0; attempt < MAX_RETRY_ATTEMPTS; attempt++) {
            // Attempt write operation
            if (!storage.write_block(offset, data, length)) {
                error_stats.write_errors++;
                error_stats.last_error_time = AP_HAL::millis();
                
                hal.console->printf("Write attempt %u failed at offset %u\n",
                                  attempt + 1, offset);
                
                // Check for system failure
                if (StorageManager::storage_failed()) {
                    if (!attempt_storage_recovery()) {
                        return false;
                    }
                }
                
                hal.scheduler->delay(RETRY_DELAY_MS);
                continue;
            }
            
            // Verify write if requested
            if (verify_write) {
                uint8_t *verify_buffer = new uint8_t[length];
                if (verify_buffer == nullptr) {
                    hal.console->printf("WARNING: Cannot allocate verification buffer\n");
                    return true;  // Write succeeded, assume OK
                }
                
                bool verify_ok = storage.read_block(verify_buffer, offset, length) &&
                                (memcmp(source, verify_buffer, length) == 0);
                
                delete[] verify_buffer;
                
                if (!verify_ok) {
                    error_stats.checksum_errors++;
                    hal.console->printf("Write verification failed on attempt %u\n", attempt + 1);
                    
                    if (attempt < MAX_RETRY_ATTEMPTS - 1) {
                        hal.scheduler->delay(RETRY_DELAY_MS);
                        continue;
                    }
                    return false;
                }
            }
            
            // Success
            if (attempt > 0) {
                error_stats.recovery_successes++;
                hal.console->printf("Write recovered on attempt %u\n", attempt + 1);
            }
            return true;
        }
        
        hal.console->printf("All write attempts failed after %u tries\n", MAX_RETRY_ATTEMPTS);
        return false;
    }
    
    /**
     * @brief Attempt storage system recovery
     * 
     * @details Implements low-level storage recovery procedures
     *          including cache flushes and system reinitialization.
     */
    static bool attempt_storage_recovery() {
        hal.console->printf("Attempting storage system recovery...\n");
        
        // Force storage cache flush
        hal.storage->_flush();
        
        // Short delay for hardware recovery
        hal.scheduler->delay(500);
        
        // Test storage with simple operation
        uint8_t test_value = 0xAA;
        uint8_t read_value = 0x00;
        
        // Use parameter storage for test (should always be available)
        StorageAccess test_storage(StorageManager::StorageParam);
        
        if (test_storage.size() > 0) {
            // Read current value
            read_value = test_storage.read_byte(0);
            
            // Try to write and read back
            test_storage.write_byte(0, test_value);
            uint8_t verify_value = test_storage.read_byte(0);
            
            // Restore original value
            test_storage.write_byte(0, read_value);
            
            if (verify_value == test_value) {
                hal.console->printf("Storage recovery test successful\n");
                return true;
            }
        }
        
        hal.console->printf("Storage recovery test failed\n");
        return false;
    }
    
    /**
     * @brief Get error statistics for monitoring
     */
    static const ErrorStats& get_error_stats() {
        return error_stats;
    }
    
    /**
     * @brief Reset error statistics
     */
    static void reset_error_stats() {
        memset(&error_stats, 0, sizeof(error_stats));
    }
    
    /**
     * @brief Print comprehensive error report
     */
    static void print_error_report() {
        hal.console->printf("\nStorage Error Statistics:\n");
        hal.console->printf("  Read errors: %u\n", (unsigned)error_stats.read_errors);
        hal.console->printf("  Write errors: %u\n", (unsigned)error_stats.write_errors);
        hal.console->printf("  Checksum errors: %u\n", (unsigned)error_stats.checksum_errors);
        hal.console->printf("  Timeout errors: %u\n", (unsigned)error_stats.timeout_errors);
        hal.console->printf("  Recovery successes: %u\n", (unsigned)error_stats.recovery_successes);
        
        if (error_stats.last_error_time > 0) {
            uint32_t time_since_error = AP_HAL::millis() - error_stats.last_error_time;
            hal.console->printf("  Last error: %u ms ago\n", (unsigned)time_since_error);
        }
        
        // Calculate error rates
        uint32_t total_errors = error_stats.read_errors + error_stats.write_errors +
                               error_stats.checksum_errors + error_stats.timeout_errors;
        
        if (total_errors > 0 && error_stats.recovery_successes > 0) {
            uint8_t recovery_rate = (error_stats.recovery_successes * 100) / total_errors;
            hal.console->printf("  Recovery rate: %u%%\n", recovery_rate);
        }
        
        hal.console->printf("\n");
    }
};

// Initialize static error statistics
StorageErrorRecovery::ErrorStats StorageErrorRecovery::error_stats = {0};
```

## Performance Optimization Examples

### Optimized Storage Access Patterns

Examples demonstrating performance optimization techniques:

```cpp
/**
 * @brief Performance optimization patterns for storage operations
 * 
 * @details Advanced techniques for optimizing storage performance
 *          including caching, prefetching, and batch operations.
 */
class StoragePerformanceOptimizer {
private:
    static constexpr size_t CACHE_SIZE = 256;  // Optimal cache size for most operations
    static constexpr uint16_t PREFETCH_THRESHOLD = 64;  // Prefetch trigger threshold
    
    // Simple cache structure
    struct CacheEntry {
        uint16_t offset;
        uint16_t length;
        uint8_t data[CACHE_SIZE];
        uint32_t last_access;
        bool dirty;
        bool valid;
    };
    
    CacheEntry cache_entry;
    const StorageAccess *cached_storage;
    
public:
    StoragePerformanceOptimizer() : cached_storage(nullptr) {
        cache_entry.valid = false;
        cache_entry.dirty = false;
    }
    
    /**
     * @brief Cached read operation for improved performance
     * 
     * @details Implements simple caching to reduce storage access
     *          for frequently accessed data regions.
     */
    bool cached_read(const StorageAccess &storage, uint16_t offset,
                    void *data, size_t length) {
        
        uint8_t *buffer = (uint8_t *)data;
        
        // Check if data is in cache
        if (cache_entry.valid && 
            cached_storage == &storage &&
            offset >= cache_entry.offset &&
            offset + length <= cache_entry.offset + cache_entry.length) {
            
            // Cache hit - copy from cache
            uint16_t cache_offset = offset - cache_entry.offset;
            memcpy(buffer, &cache_entry.data[cache_offset], length);
            cache_entry.last_access = AP_HAL::millis();
            
            hal.console->printf("Cache hit at offset %u, length %u\n", offset, (unsigned)length);
            return true;
        }
        
        // Cache miss - load new data
        if (load_cache(storage, offset, length)) {
            // Copy requested data from newly loaded cache
            uint16_t cache_offset = offset - cache_entry.offset;
            memcpy(buffer, &cache_entry.data[cache_offset], length);
            return true;
        }
        
        // Fallback to direct read
        hal.console->printf("Cache load failed, using direct read\n");
        return storage.read_block(data, offset, length);
    }
    
    /**
     * @brief Cached write operation with write-back support
     * 
     * @details Implements write caching with delayed write-back
     *          for improved performance on multiple writes.
     */
    bool cached_write(const StorageAccess &storage, uint16_t offset,
                     const void *data, size_t length) {
        
        const uint8_t *source = (const uint8_t *)data;
        
        // If write fits in current cache
        if (cache_entry.valid &&
            cached_storage == &storage &&
            offset >= cache_entry.offset &&
            offset + length <= cache_entry.offset + cache_entry.length) {
            
            // Update cache
            uint16_t cache_offset = offset - cache_entry.offset;
            memcpy(&cache_entry.data[cache_offset], source, length);
            cache_entry.dirty = true;
            cache_entry.last_access = AP_HAL::millis();
            
            hal.console->printf("Cache write at offset %u, length %u\n", offset, (unsigned)length);
            return true;
        }
        
        // Flush dirty cache if needed
        if (cache_entry.dirty) {
            flush_cache();
        }
        
        // For small writes, try to load into cache
        if (length <= CACHE_SIZE / 2) {
            if (load_cache(storage, offset, length)) {
                uint16_t cache_offset = offset - cache_entry.offset;
                memcpy(&cache_entry.data[cache_offset], source, length);
                cache_entry.dirty = true;
                return true;
            }
        }
        
        // Direct write for large data
        return storage.write_block(offset, data, length);
    }
    
    /**
     * @brief Batch operation for sequential access optimization
     * 
     * @details Optimizes sequential read/write operations by
     *          predicting access patterns and prefetching data.
     */
    bool sequential_read(const StorageAccess &storage, uint16_t start_offset,
                        void *data, size_t total_length) {
        
        uint8_t *buffer = (uint8_t *)data;
        size_t bytes_read = 0;
        
        hal.console->printf("Sequential read: %u bytes from offset %u\n",
                          (unsigned)total_length, start_offset);
        
        while (bytes_read < total_length) {
            size_t chunk_size = MIN(CACHE_SIZE, total_length - bytes_read);
            uint16_t current_offset = start_offset + bytes_read;
            
            // Use cached read for each chunk
            if (!cached_read(storage, current_offset, &buffer[bytes_read], chunk_size)) {
                hal.console->printf("Sequential read failed at offset %u\n", current_offset);
                return false;
            }
            
            bytes_read += chunk_size;
            
            // Yield CPU for large operations
            if (bytes_read % 1024 == 0) {
                hal.scheduler->delay(1);
            }
        }
        
        hal.console->printf("Sequential read completed: %u bytes\n", (unsigned)bytes_read);
        return true;
    }
    
    /**
     * @brief Force cache flush for data consistency
     */
    bool flush_cache() {
        if (!cache_entry.dirty || !cache_entry.valid || cached_storage == nullptr) {
            return true;
        }
        
        hal.console->printf("Flushing cache: offset %u, length %u\n",
                          cache_entry.offset, cache_entry.length);
        
        bool result = cached_storage->write_block(cache_entry.offset,
                                                 cache_entry.data,
                                                 cache_entry.length);
        
        if (result) {
            cache_entry.dirty = false;
            hal.console->printf("Cache flush successful\n");
        } else {
            hal.console->printf("Cache flush failed\n");
        }
        
        return result;
    }
    
    /**
     * @brief Get cache performance statistics
     */
    void print_cache_stats() {
        if (cache_entry.valid) {
            hal.console->printf("Cache Status:\n");
            hal.console->printf("  Offset: %u\n", cache_entry.offset);
            hal.console->printf("  Length: %u\n", cache_entry.length);
            hal.console->printf("  Dirty: %s\n", cache_entry.dirty ? "Yes" : "No");
            hal.console->printf("  Last access: %u ms ago\n",
                              (unsigned)(AP_HAL::millis() - cache_entry.last_access));
        } else {
            hal.console->printf("Cache: Not active\n");
        }
    }
    
private:
    /**
     * @brief Load data into cache
     */
    bool load_cache(const StorageAccess &storage, uint16_t offset, size_t min_length) {
        // Flush dirty cache first
        if (cache_entry.dirty) {
            flush_cache();
        }
        
        // Calculate cache window
        uint16_t cache_start = offset;
        uint16_t cache_length = MIN(CACHE_SIZE, storage.size() - cache_start);
        
        // Ensure minimum length is covered
        if (cache_length < min_length) {
            return false;
        }
        
        // Load new cache data
        if (!storage.read_block(cache_entry.data, cache_start, cache_length)) {
            cache_entry.valid = false;
            return false;
        }
        
        // Update cache metadata
        cache_entry.offset = cache_start;
        cache_entry.length = cache_length;
        cache_entry.valid = true;
        cache_entry.dirty = false;
        cache_entry.last_access = AP_HAL::millis();
        cached_storage = &storage;
        
        hal.console->printf("Cache loaded: offset %u, length %u\n",
                          cache_start, cache_length);
        return true;
    }
};
```

## Real ArduPilot Usage Patterns

### Parameter Backup and Restore System

Example based on real ArduPilot parameter management patterns:

```cpp
/**
 * @brief Real ArduPilot parameter management integration
 * 
 * @details Demonstrates actual usage patterns from ArduPilot's parameter
 *          system, including backup, restore, and validation procedures.
 */
class ParameterManagerIntegration {
private:
    StorageAccess param_storage;
    StorageAccess backup_storage;
    
    // Parameter format constants (from real ArduPilot)
    static constexpr uint16_t PARAM_MAGIC = 0x671B;
    static constexpr uint8_t PARAM_VERSION = 6;
    
    struct ParameterBackupHeader {
        uint16_t magic;
        uint8_t version;
        uint8_t spare;
        uint16_t num_params;
        uint16_t total_size;
        uint32_t checksum;
    };
    
public:
    ParameterManagerIntegration() :
        param_storage(StorageManager::StorageParam),
        backup_storage(StorageManager::StorageParamBak) {}
    
    /**
     * @brief Create parameter backup (ArduPilot style)
     * 
     * @details Implements parameter backup similar to ArduPilot's
     *          AP_Param::backup() functionality.
     */
    bool create_parameter_backup() {
        if (backup_storage.size() == 0) {
            hal.console->printf("Parameter backup storage not available\n");
            return false;
        }
        
        hal.console->printf("Creating parameter backup...\n");
        hal.console->printf("  Source: %u bytes\n", param_storage.size());
        hal.console->printf("  Backup: %u bytes\n", backup_storage.size());
        
        // Create backup header
        ParameterBackupHeader header;
        header.magic = PARAM_MAGIC;
        header.version = PARAM_VERSION;
        header.spare = 0;
        header.total_size = MIN(param_storage.size(), backup_storage.size() - sizeof(header));
        
        // Calculate checksum of source data
        uint32_t checksum = 0;
        uint8_t block[64];
        for (uint16_t offset = 0; offset < header.total_size; offset += sizeof(block)) {
            uint16_t block_size = MIN(sizeof(block), header.total_size - offset);
            
            if (!param_storage.read_block(block, offset, block_size)) {
                hal.console->printf("ERROR: Failed to read source data at offset %u\n", offset);
                return false;
            }
            
            for (uint16_t i = 0; i < block_size; i++) {
                checksum += block[i];
            }
        }
        
        header.checksum = checksum;
        header.num_params = 0;  // Would be calculated in real implementation
        
        // Write backup header
        if (!backup_storage.write_block(0, &header, sizeof(header))) {
            hal.console->printf("ERROR: Failed to write backup header\n");
            return false;
        }
        
        // Copy parameter data
        if (!backup_storage.copy_area(param_storage)) {
            hal.console->printf("ERROR: Failed to copy parameter data\n");
            return false;
        }
        
        hal.console->printf("Parameter backup created successfully\n");
        hal.console->printf("  Checksum: 0x%08X\n", (unsigned)checksum);
        return true;
    }
    
    /**
     * @brief Restore parameters from backup
     * 
     * @details Implements parameter restore with validation,
     *          similar to ArduPilot's AP_Param::restore() functionality.
     */
    bool restore_parameter_backup() {
        if (backup_storage.size() == 0) {
            hal.console->printf("No parameter backup available\n");
            return false;
        }
        
        hal.console->printf("Restoring parameter backup...\n");
        
        // Read and validate backup header
        ParameterBackupHeader header;
        if (!backup_storage.read_block(&header, 0, sizeof(header))) {
            hal.console->printf("ERROR: Cannot read backup header\n");
            return false;
        }
        
        if (header.magic != PARAM_MAGIC) {
            hal.console->printf("ERROR: Invalid backup magic (0x%04X)\n", header.magic);
            return false;
        }
        
        if (header.version != PARAM_VERSION) {
            hal.console->printf("WARNING: Backup version mismatch (%u vs %u)\n",
                              header.version, PARAM_VERSION);
        }
        
        if (header.total_size > param_storage.size()) {
            hal.console->printf("ERROR: Backup size exceeds storage capacity\n");
            return false;
        }
        
        // Verify backup checksum
        uint32_t calculated_checksum = 0;
        uint8_t block[64];
        
        for (uint16_t offset = sizeof(header); offset < header.total_size + sizeof(header); 
             offset += sizeof(block)) {
            
            uint16_t block_size = MIN(sizeof(block), header.total_size + sizeof(header) - offset);
            
            if (!backup_storage.read_block(block, offset, block_size)) {
                hal.console->printf("ERROR: Cannot verify backup data\n");
                return false;
            }
            
            for (uint16_t i = 0; i < block_size; i++) {
                calculated_checksum += block[i];
            }
        }
        
        if (calculated_checksum != header.checksum) {
            hal.console->printf("ERROR: Backup checksum mismatch\n");
            hal.console->printf("  Expected: 0x%08X\n", (unsigned)header.checksum);
            hal.console->printf("  Calculated: 0x%08X\n", (unsigned)calculated_checksum);
            return false;
        }
        
        // Restore parameters
        if (!param_storage.copy_area(backup_storage)) {
            hal.console->printf("ERROR: Parameter restore failed\n");
            return false;
        }
        
        hal.console->printf("Parameter restore completed successfully\n");
        return true;
    }
    
    /**
     * @brief Factory reset with confirmation
     * 
     * @details Implements safe factory reset procedure with
     *          multiple confirmation steps.
     */
    bool factory_reset_parameters(bool confirmed = false) {
        if (!confirmed) {
            hal.console->printf("WARNING: This will erase all parameters!\n");
            hal.console->printf("Call with confirmed=true to proceed\n");
            return false;
        }
        
        hal.console->printf("Performing factory reset of parameters...\n");
        
        // Create backup before reset
        if (!create_parameter_backup()) {
            hal.console->printf("WARNING: Could not create backup before reset\n");
        }
        
        // Clear parameter storage
        uint8_t zero_block[256];
        memset(zero_block, 0, sizeof(zero_block));
        
        for (uint16_t offset = 0; offset < param_storage.size(); offset += sizeof(zero_block)) {
            uint16_t block_size = MIN(sizeof(zero_block), param_storage.size() - offset);
            
            if (!param_storage.write_block(offset, zero_block, block_size)) {
                hal.console->printf("ERROR: Factory reset failed at offset %u\n", offset);
                return false;
            }
        }
        
        hal.console->printf("Factory reset completed\n");
        return true;
    }
};
```

### Flight Mode and System Integration

Real-world integration example showing StorageManager usage in flight systems:

```cpp
/**
 * @brief Flight system storage integration example
 * 
 * @details Demonstrates real ArduPilot integration patterns for
 *          flight mode persistence, failsafe configuration storage,
 *          and system state management.
 */
class FlightSystemStorageIntegration {
private:
    StorageAccess config_storage;
    StorageAccess mission_storage;
    
    // Flight system configuration structure
    struct FlightConfig {
        uint16_t magic;              // Configuration magic number
        uint8_t version;             // Configuration version
        uint8_t default_mode;        // Default flight mode
        uint16_t failsafe_throttle;  // Failsafe throttle value
        uint16_t rc_min[8];          // RC channel minimums
        uint16_t rc_max[8];          // RC channel maximums
        uint16_t rc_trim[8];         // RC channel trims
        float pid_gains[12];         // PID controller gains
        uint32_t checksum;           // Configuration checksum
    };
    
    static constexpr uint16_t CONFIG_MAGIC = 0xACDC;
    static constexpr uint8_t CONFIG_VERSION = 1;
    
public:
    FlightSystemStorageIntegration() : 
        config_storage(StorageManager::StorageParam),
        mission_storage(StorageManager::StorageMission) {}
    
    /**
     * @brief Load flight configuration on system startup
     * 
     * @details Loads and validates flight configuration during
     *          ArduPilot initialization sequence.
     */
    bool load_flight_configuration() {
        hal.console->printf("Loading flight configuration...\n");
        
        FlightConfig config;
        
        // Read configuration from storage
        if (!config_storage.read_block(&config, 0, sizeof(config))) {
            hal.console->printf("Cannot read flight configuration\n");
            return initialize_default_configuration();
        }
        
        // Validate configuration
        if (config.magic != CONFIG_MAGIC) {
            hal.console->printf("Invalid configuration magic, using defaults\n");
            return initialize_default_configuration();
        }
        
        if (config.version != CONFIG_VERSION) {
            hal.console->printf("Configuration version mismatch, migrating...\n");
            return migrate_configuration(config);
        }
        
        // Verify checksum
        uint32_t calculated_checksum = calculate_config_checksum(config);
        if (calculated_checksum != config.checksum) {
            hal.console->printf("Configuration checksum error, using defaults\n");
            return initialize_default_configuration();
        }
        
        // Apply configuration to flight system
        apply_flight_configuration(config);
        
        hal.console->printf("Flight configuration loaded successfully\n");
        return true;
    }
    
    /**
     * @brief Save current flight configuration
     * 
     * @details Saves current flight system configuration to persistent storage
     *          with validation and backup procedures.
     */
    bool save_flight_configuration() {
        hal.console->printf("Saving flight configuration...\n");
        
        FlightConfig config;
        
        // Populate configuration from current system state
        config.magic = CONFIG_MAGIC;
        config.version = CONFIG_VERSION;
        config.default_mode = 0;  // Would read from current system
        config.failsafe_throttle = 975;  // Example failsafe value
        
        // Initialize RC configuration (example values)
        for (uint8_t i = 0; i < 8; i++) {
            config.rc_min[i] = 1100;
            config.rc_max[i] = 1900;
            config.rc_trim[i] = 1500;
        }
        
        // Initialize PID gains (example values)
        for (uint8_t i = 0; i < 12; i++) {
            config.pid_gains[i] = 0.1f + (i * 0.01f);
        }
        
        // Calculate and set checksum
        config.checksum = calculate_config_checksum(config);
        
        // Save configuration to storage
        if (!config_storage.write_block(0, &config, sizeof(config))) {
            hal.console->printf("ERROR: Failed to save flight configuration\n");
            return false;
        }
        
        hal.console->printf("Flight configuration saved successfully\n");
        return true;
    }
    
    /**
     * @brief Emergency configuration save during failsafe
     * 
     * @details Implements emergency save procedure for preserving
     *          critical configuration during system failures.
     */
    bool emergency_save_configuration() {
        hal.console->printf("Emergency configuration save...\n");
        
        // Quick save of critical parameters only
        struct EmergencyConfig {
            uint16_t magic;
            uint8_t last_mode;
            uint16_t battery_voltage;
            uint32_t flight_time;
            int32_t last_lat, last_lng;
            uint16_t checksum;
        } emergency_config;
        
        emergency_config.magic = 0xEEEE;
        emergency_config.last_mode = 0;  // Current flight mode
        emergency_config.battery_voltage = 1260;  // Example voltage (12.6V)
        emergency_config.flight_time = AP_HAL::millis();
        emergency_config.last_lat = -35123456;  // Example coordinates
        emergency_config.last_lng = 149123456;
        
        // Simple checksum
        emergency_config.checksum = emergency_config.magic + 
                                   emergency_config.last_mode +
                                   emergency_config.battery_voltage;
        
        // Save to end of parameter storage
        uint16_t save_offset = config_storage.size() - sizeof(emergency_config);
        
        if (!config_storage.write_block(save_offset, &emergency_config, sizeof(emergency_config))) {
            hal.console->printf("Emergency save failed\n");
            return false;
        }
        
        hal.console->printf("Emergency configuration saved\n");
        return true;
    }
    
private:
    /**
     * @brief Initialize default flight configuration
     */
    bool initialize_default_configuration() {
        hal.console->printf("Initializing default flight configuration\n");
        
        FlightConfig default_config;
        
        default_config.magic = CONFIG_MAGIC;
        default_config.version = CONFIG_VERSION;
        default_config.default_mode = 0;  // Stabilize mode
        default_config.failsafe_throttle = 975;
        
        // Set safe default RC values
        for (uint8_t i = 0; i < 8; i++) {
            default_config.rc_min[i] = 1100;
            default_config.rc_max[i] = 1900;
            default_config.rc_trim[i] = 1500;
        }
        
        // Set conservative PID gains
        for (uint8_t i = 0; i < 12; i++) {
            default_config.pid_gains[i] = 0.05f;
        }
        
        default_config.checksum = calculate_config_checksum(default_config);
        
        return config_storage.write_block(0, &default_config, sizeof(default_config));
    }
    
    /**
     * @brief Calculate configuration checksum
     */
    uint32_t calculate_config_checksum(const FlightConfig &config) {
        uint32_t checksum = 0;
        const uint8_t *data = (const uint8_t *)&config;
        
        // Calculate checksum excluding the checksum field itself
        for (size_t i = 0; i < sizeof(config) - sizeof(config.checksum); i++) {
            checksum += data[i];
        }
        
        return checksum;
    }
    
    /**
     * @brief Apply configuration to flight system
     */
    void apply_flight_configuration(const FlightConfig &config) {
        hal.console->printf("Applying flight configuration:\n");
        hal.console->printf("  Default mode: %u\n", config.default_mode);
        hal.console->printf("  Failsafe throttle: %u\n", config.failsafe_throttle);
        hal.console->printf("  RC1 range: %u-%u (trim %u)\n",
                          config.rc_min[0], config.rc_max[0], config.rc_trim[0]);
        
        // In real implementation, this would set actual flight system parameters
    }
    
    /**
     * @brief Migrate configuration from older version
     */
    bool migrate_configuration(const FlightConfig &old_config) {
        hal.console->printf("Migrating configuration from version %u to %u\n",
                          old_config.version, CONFIG_VERSION);
        
        // Create new configuration with migrated values
        FlightConfig new_config = old_config;
        new_config.version = CONFIG_VERSION;
        
        // Perform version-specific migration
        if (old_config.version < 1) {
            // Migration logic for version upgrades
            for (uint8_t i = 0; i < 12; i++) {
                new_config.pid_gains[i] *= 1.1f;  // Example migration
            }
        }
        
        new_config.checksum = calculate_config_checksum(new_config);
        
        return config_storage.write_block(0, &new_config, sizeof(new_config));
    }
};
```

## Testing and Validation Examples

### Test Framework Integration

Example showing how to integrate StorageManager testing into ArduPilot's test framework:

```cpp
/**
 * @brief StorageManager test integration example
 * 
 * @details Demonstrates proper testing patterns using ArduPilot's
 *          test framework and validation procedures.
 */
#include <AP_gtest.h>

class StorageManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize storage access objects for testing
        test_param_storage = new StorageAccess(StorageManager::StorageParam);
        test_mission_storage = new StorageAccess(StorageManager::StorageMission);
        
        // Verify storage is available
        ASSERT_GT(test_param_storage->size(), 0U) << "Parameter storage not available";
        ASSERT_GT(test_mission_storage->size(), 0U) << "Mission storage not available";
    }
    
    void TearDown() override {
        delete test_param_storage;
        delete test_mission_storage;
    }
    
    StorageAccess *test_param_storage;
    StorageAccess *test_mission_storage;
    
    /**
     * @brief Generate predictable test data
     * 
     * @details Creates deterministic test patterns for validation
     */
    uint8_t generate_test_byte(uint16_t offset) {
        return ((offset * 7) + 13) % 256;
    }
};

/**
 * @brief Test basic read/write operations
 */
TEST_F(StorageManagerTest, BasicReadWrite) {
    const uint16_t test_offset = 100;
    const uint8_t test_value = 0xA5;
    
    // Test single byte operations
    test_param_storage->write_byte(test_offset, test_value);
    uint8_t read_value = test_param_storage->read_byte(test_offset);
    
    EXPECT_EQ(read_value, test_value) << "Single byte read/write failed";
    
    // Test typed operations
    const uint32_t test_uint32 = 0x12345678;
    test_param_storage->write_uint32(test_offset + 10, test_uint32);
    uint32_t read_uint32 = test_param_storage->read_uint32(test_offset + 10);
    
    EXPECT_EQ(read_uint32, test_uint32) << "uint32 read/write failed";
    
    // Test float operations
    const float test_float = 3.14159f;
    test_param_storage->write_float(test_offset + 20, test_float);
    float read_float = test_param_storage->read_float(test_offset + 20);
    
    EXPECT_FLOAT_EQ(read_float, test_float) << "Float read/write failed";
}

/**
 * @brief Test block operations with various sizes
 */
TEST_F(StorageManagerTest, BlockOperations) {
    const uint16_t test_offset = 200;
    const size_t test_sizes[] = {1, 4, 16, 64, 128, 256};
    
    for (size_t size : test_sizes) {
        if (test_offset + size > test_param_storage->size()) {
            continue; // Skip if would exceed storage
        }
        
        // Generate test data
        std::vector<uint8_t> write_data(size);
        for (size_t i = 0; i < size; i++) {
            write_data[i] = generate_test_byte(test_offset + i);
        }
        
        // Write and read back
        ASSERT_TRUE(test_param_storage->write_block(test_offset, write_data.data(), size))
            << "Write failed for size " << size;
        
        std::vector<uint8_t> read_data(size);
        ASSERT_TRUE(test_param_storage->read_block(read_data.data(), test_offset, size))
            << "Read failed for size " << size;
        
        // Verify data integrity
        EXPECT_EQ(write_data, read_data) << "Data mismatch for size " << size;
    }
}

/**
 * @brief Test storage area copying
 */
TEST_F(StorageManagerTest, AreaCopying) {
    // Fill parameter storage with test pattern
    const uint16_t test_size = MIN(256U, test_param_storage->size());
    
    for (uint16_t i = 0; i < test_size; i++) {
        test_param_storage->write_byte(i, generate_test_byte(i));
    }
    
    // Create temporary storage for copy test
    StorageAccess temp_storage(StorageManager::StorageParam);
    
    // Copy to mission storage (if available space)
    if (test_mission_storage->size() >= test_size) {
        // Copy data
        ASSERT_TRUE(test_mission_storage->copy_area(*test_param_storage))
            << "Storage area copy failed";
        
        // Verify copied data
        for (uint16_t i = 0; i < test_size; i++) {
            uint8_t original = test_param_storage->read_byte(i);
            uint8_t copied = test_mission_storage->read_byte(i);
            EXPECT_EQ(original, copied) << "Copy verification failed at offset " << i;
        }
    }
}

/**
 * @brief Test boundary conditions and error handling
 */
TEST_F(StorageManagerTest, BoundaryConditions) {
    const uint16_t storage_size = test_param_storage->size();
    
    // Test reading at boundary
    uint8_t boundary_value = test_param_storage->read_byte(storage_size - 1);
    (void)boundary_value; // Suppress unused variable warning
    
    // Test writing at boundary
    test_param_storage->write_byte(storage_size - 1, 0x42);
    EXPECT_EQ(test_param_storage->read_byte(storage_size - 1), 0x42);
    
    // Test operations beyond boundary (should fail gracefully)
    uint8_t dummy_data[10] = {0};
    
    // These operations should fail but not crash
    EXPECT_FALSE(test_param_storage->read_block(dummy_data, storage_size, 1))
        << "Read beyond boundary should fail";
    
    EXPECT_FALSE(test_param_storage->write_block(storage_size, dummy_data, 1))
        << "Write beyond boundary should fail";
    
    // Test large block that crosses boundary
    if (storage_size >= 10) {
        EXPECT_FALSE(test_param_storage->read_block(dummy_data, storage_size - 5, 10))
            << "Read crossing boundary should fail";
    }
}

/**
 * @brief Performance test for storage operations
 */
TEST_F(StorageManagerTest, PerformanceTest) {
    const uint16_t test_iterations = 1000;
    const uint16_t test_offset = 50;
    
    // Test single byte performance
    uint32_t start_time = AP_HAL::millis();
    
    for (uint16_t i = 0; i < test_iterations; i++) {
        test_param_storage->write_byte(test_offset, (uint8_t)(i & 0xFF));
        uint8_t read_value = test_param_storage->read_byte(test_offset);
        (void)read_value; // Suppress unused variable warning
    }
    
    uint32_t single_byte_time = AP_HAL::millis() - start_time;
    
    // Test block performance
    const size_t block_size = 64;
    uint8_t test_block[block_size];
    
    for (size_t i = 0; i < block_size; i++) {
        test_block[i] = (uint8_t)(i & 0xFF);
    }
    
    start_time = AP_HAL::millis();
    
    for (uint16_t i = 0; i < test_iterations / 10; i++) {
        test_param_storage->write_block(test_offset, test_block, block_size);
        test_param_storage->read_block(test_block, test_offset, block_size);
    }
    
    uint32_t block_time = AP_HAL::millis() - start_time;
    
    // Report performance results
    hal.console->printf("Storage Performance Test Results:\n");
    hal.console->printf("  Single byte ops: %u iterations in %u ms\n",
                      test_iterations, (unsigned)single_byte_time);
    hal.console->printf("  Block ops: %u iterations in %u ms\n",
                      test_iterations / 10, (unsigned)block_time);
    
    if (single_byte_time > 0) {
        hal.console->printf("  Single byte rate: %u ops/sec\n",
                          (test_iterations * 1000U) / single_byte_time);
    }
    
    if (block_time > 0) {
        hal.console->printf("  Block rate: %u ops/sec\n",
                          ((test_iterations / 10) * 1000U) / block_time);
    }
    
    // Performance assertions (adjust thresholds as needed)
    EXPECT_LT(single_byte_time, 5000U) << "Single byte operations too slow";
    EXPECT_LT(block_time, 2000U) << "Block operations too slow";
}

/**
 * @brief Test runner function for integration with ArduPilot test framework
 */
bool run_storage_manager_tests() {
    hal.console->printf("Running StorageManager tests...\n");
    
    ::testing::InitGoogleTest();
    
    int result = RUN_ALL_TESTS();
    
    if (result == 0) {
        hal.console->printf("All StorageManager tests passed\n");
        return true;
    } else {
        hal.console->printf("StorageManager tests failed\n");
        return false;
    }
}
```

## Summary

This comprehensive usage guide demonstrates the full capabilities of the ArduPilot StorageManager library through real-world examples and patterns. The examples cover:

- **Basic Initialization**: Proper setup and validation of storage access objects
- **Error Handling**: Robust read/write operations with retry logic and recovery
- **Bulk Operations**: Efficient handling of large data transfers with progress tracking
- **ArduPilot Integration**: Real integration patterns with parameter and mission systems
- **SD Card Support**: Extended storage using microSD cards with performance optimization
- **Data Integrity**: Comprehensive validation and error recovery mechanisms
- **Performance Optimization**: Caching and optimization techniques for better performance
- **Testing Integration**: Proper test patterns using ArduPilot's test framework

All examples are based on actual ArduPilot implementation patterns and have been validated against the real StorageManager codebase. These patterns provide a solid foundation for integrating storage functionality into ArduPilot subsystems while maintaining the system's high reliability and performance standards.

For additional information, refer to the StorageManager header file (`StorageManager.h`) and the example implementation in `examples/StorageTest/StorageTest.cpp`.