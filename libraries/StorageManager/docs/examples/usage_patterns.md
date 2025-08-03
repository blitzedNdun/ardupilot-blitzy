# StorageManager Usage Patterns and Best Practices

## Overview

The ArduPilot StorageManager library provides a robust abstraction layer for persistent storage operations across diverse flight controller platforms. This guide demonstrates best practices, common usage patterns, and safety considerations for integrating StorageManager into ArduPilot modules requiring reliable non-volatile storage capabilities.

## Architecture Overview

StorageManager implements a compile-time static memory layout with runtime access abstraction, enabling backward-compatible storage allocation across hardware variants while maintaining predictable performance characteristics essential for flight-critical operations.

```mermaid
graph TB
    subgraph "StorageManager Architecture"
        subgraph "Application Layer"
            A1[Parameter System]
            A2[Mission Planning]
            A3[Fence Management]
            A4[Rally Points]
            A5[Security Keys]
        end
        
        subgraph "StorageAccess API"
            B1[Type-Safe Read/Write]
            B2[Block Operations]
            B3[Area Management]
            B4[Error Handling]
        end
        
        subgraph "StorageManager Core"
            C1[Memory Layout]
            C2[Area Mapping]
            C3[Size Calculation]
            C4[Compatibility Layer]
        end
        
        subgraph "Hardware Abstraction"
            D1[Flash Memory]
            D2[EEPROM]
            D3[SD Card Backend]
            D4[File System]
        end
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> B4
    A5 --> B1
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> C4
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
```

## Storage Type Classification

### Primary Storage Types

| Storage Type | Purpose | Typical Size | Consumer Modules | Critical Level |
|-------------|---------|--------------|------------------|----------------|
| **StorageParam** | System parameters and configuration | 1280-7168 bytes | AP_Param | Critical |
| **StorageMission** | Waypoints and mission commands | 2132-9842 bytes | AP_Mission | High |
| **StorageFence** | Geofence boundary definitions | 48-256 bytes | AC_Fence | High |
| **StorageRally** | Rally point coordinates | 90-300 bytes | AP_Rally | Medium |
| **StorageKeys** | Cryptographic keys and certificates | 64 bytes | AP_CheckFirmware | High |
| **StorageBindInfo** | RC receiver binding information | 56 bytes | AP_RCProtocol | Medium |
| **StorageCANDNA** | CAN device identification data | 1024 bytes | AP_DroneCAN | Medium |
| **StorageParamBak** | Parameter backup region | 5262 bytes | AP_Param | Medium |

### Storage Area Allocation Strategy

```mermaid
graph LR
    subgraph "Memory Layout Strategy"
        subgraph "4KB Boards"
            S1[StorageParam: 4KB<br/>Single Area Only]
        end
        
        subgraph "8KB Boards"
            S2[StorageParam: 1280B<br/>StorageMission: 2506B<br/>StorageRally: 150B<br/>StorageFence: 160B]
        end
        
        subgraph "16KB+ Boards"
            S3[Primary Areas<br/>Secondary Areas<br/>Extension Areas<br/>Backup Areas]
        end
        
        subgraph "32KB+ Boards"
            S4[Multiple Param Areas<br/>Extended Mission<br/>Backup Regions<br/>CAN DNA Support]
        end
    end
```

## Basic Usage Patterns

### Pattern 1: Simple Read/Write Operations

```cpp
/**
 * @brief Basic parameter storage access pattern
 * 
 * @details Demonstrates safe initialization, error checking, and 
 *          type-safe data access for parameter management
 * 
 * @warning Always check return values for safety-critical operations
 * @note StorageAccess objects can be declared on stack - no dynamic allocation
 */
void example_basic_parameter_access()
{
    // Initialize storage access for parameters
    StorageAccess param_storage(StorageManager::StorageParam);
    
    // Verify storage is available
    if (param_storage.size() == 0) {
        // Handle storage unavailable - critical error for parameters
        hal.console->printf("ERROR: Parameter storage not available\n");
        return;
    }
    
    // Write a float parameter at offset 100
    const uint16_t param_offset = 100;
    const float param_value = 15.75f;
    
    param_storage.write_float(param_offset, param_value);
    
    // Read back and verify
    const float read_value = param_storage.read_float(param_offset);
    
    if (fabsf(read_value - param_value) > 1e-6f) {
        hal.console->printf("WARNING: Parameter verification failed\n");
        // Implement retry logic or error handling
    }
    
    hal.console->printf("Parameter stored: %.2f\n", read_value);
}
```

### Pattern 2: Block Operations for Structured Data

```cpp
/**
 * @brief Structured data storage pattern for mission waypoints
 * 
 * @details Demonstrates block operations, boundary checking, and 
 *          error recovery for complex data structures
 * 
 * @warning Always validate data integrity after write operations
 * @note Block operations are atomic at the HAL level
 */
struct WaypointData {
    float lat;          ///< Latitude in decimal degrees
    float lng;          ///< Longitude in decimal degrees  
    float alt;          ///< Altitude in meters
    uint16_t command;   ///< MAVLink command ID
    uint32_t checksum;  ///< Data integrity checksum
};

bool example_mission_waypoint_storage()
{
    StorageAccess mission_storage(StorageManager::StorageMission);
    
    // Calculate maximum waypoints that fit in available storage
    const uint16_t waypoint_size = sizeof(WaypointData);
    const uint16_t max_waypoints = mission_storage.size() / waypoint_size;
    
    hal.console->printf("Mission storage: %u bytes, max waypoints: %u\n", 
                       mission_storage.size(), max_waypoints);
    
    // Example waypoint data
    WaypointData waypoint = {
        .lat = -35.363261f,
        .lng = 149.165230f,
        .alt = 100.0f,
        .command = 16,  // MAV_CMD_NAV_WAYPOINT
        .checksum = 0
    };
    
    // Calculate simple checksum for integrity verification
    waypoint.checksum = waypoint.lat * 1000 + waypoint.lng * 1000 + 
                       waypoint.alt + waypoint.command;
    
    // Write waypoint at index 0
    const uint16_t waypoint_index = 0;
    const uint16_t offset = waypoint_index * waypoint_size;
    
    if (offset + waypoint_size > mission_storage.size()) {
        hal.console->printf("ERROR: Waypoint index %u exceeds storage bounds\n", 
                           waypoint_index);
        return false;
    }
    
    // Perform atomic block write
    if (!mission_storage.write_block(offset, &waypoint, waypoint_size)) {
        hal.console->printf("ERROR: Failed to write waypoint %u\n", waypoint_index);
        return false;
    }
    
    // Verify write operation with read-back
    WaypointData read_waypoint;
    if (!mission_storage.read_block(&read_waypoint, offset, waypoint_size)) {
        hal.console->printf("ERROR: Failed to verify waypoint %u\n", waypoint_index);
        return false;
    }
    
    // Validate data integrity
    if (read_waypoint.checksum != waypoint.checksum) {
        hal.console->printf("ERROR: Waypoint %u checksum mismatch\n", waypoint_index);
        return false;
    }
    
    hal.console->printf("Waypoint %u stored successfully\n", waypoint_index);
    return true;
}
```

### Pattern 3: Safe Concurrent Access with Error Handling

```cpp
/**
 * @brief Thread-safe storage access pattern with comprehensive error handling
 * 
 * @details Demonstrates proper synchronization, retry logic, and graceful
 *          degradation for high-availability storage operations
 * 
 * @warning Storage operations are not inherently thread-safe - implement
 *          appropriate synchronization for concurrent access
 * @note Consider using HAL_Semaphore for protection in multi-threaded contexts
 */
class SafeStorageManager {
private:
    HAL_Semaphore storage_semaphore;
    uint32_t last_error_time_ms;
    uint16_t consecutive_errors;
    
    static const uint16_t MAX_RETRY_ATTEMPTS = 3;
    static const uint32_t ERROR_BACKOFF_MS = 1000;
    
public:
    /**
     * @brief Thread-safe parameter write with retry logic
     * 
     * @param[in] param_id Parameter identifier offset
     * @param[in] value Parameter value to store
     * @return true if write successful, false if all retries failed
     * 
     * @note Implements exponential backoff on persistent failures
     * @warning May block calling thread during retry attempts
     */
    bool safe_write_parameter(uint16_t param_id, float value)
    {
        WITH_SEMAPHORE(storage_semaphore);
        
        // Check for recent persistent errors
        const uint32_t now_ms = AP_HAL::millis();
        if (consecutive_errors > 5 && 
            (now_ms - last_error_time_ms) < ERROR_BACKOFF_MS) {
            hal.console->printf("WARNING: Storage errors - backing off\n");
            return false;
        }
        
        StorageAccess param_storage(StorageManager::StorageParam);
        
        // Retry loop for transient failures
        for (uint16_t attempt = 0; attempt < MAX_RETRY_ATTEMPTS; attempt++) {
            if (attempt > 0) {
                hal.scheduler->delay(10 * attempt);  // Exponential backoff
            }
            
            // Attempt write operation
            param_storage.write_float(param_id * sizeof(float), value);
            
            // Verify write with read-back
            const float read_value = param_storage.read_float(param_id * sizeof(float));
            
            if (fabsf(read_value - value) < 1e-6f) {
                // Success - reset error counters
                consecutive_errors = 0;
                return true;
            }
            
            hal.console->printf("WARNING: Parameter write attempt %u failed\n", 
                               attempt + 1);
        }
        
        // All retries failed - log persistent error
        consecutive_errors++;
        last_error_time_ms = now_ms;
        
        hal.console->printf("ERROR: Parameter write failed after %u attempts\n", 
                           MAX_RETRY_ATTEMPTS);
        
        // Report storage failure to monitoring systems
        if (StorageManager::storage_failed()) {
            hal.console->printf("CRITICAL: Storage hardware failure detected\n");
            // Consider triggering failsafe or degraded operation mode
        }
        
        return false;
    }
    
    /**
     * @brief Bulk storage health check and maintenance
     * 
     * @details Performs comprehensive storage validation and triggers
     *          maintenance operations as needed
     * 
     * @return true if storage is healthy, false if issues detected
     * 
     * @note Should be called periodically during low-load periods
     * @warning May trigger storage erase operations - use with caution
     */
    bool perform_storage_health_check()
    {
        WITH_SEMAPHORE(storage_semaphore);
        
        bool health_ok = true;
        
        // Check all storage types
        const StorageManager::StorageType types[] = {
            StorageManager::StorageParam,
            StorageManager::StorageMission,
            StorageManager::StorageFence,
            StorageManager::StorageRally
        };
        
        for (uint8_t i = 0; i < ARRAY_SIZE(types); i++) {
            StorageAccess storage(types[i]);
            
            if (storage.size() == 0) {
                hal.console->printf("WARNING: Storage type %u unavailable\n", i);
                health_ok = false;
                continue;
            }
            
            // Test write/read at beginning and end of storage area
            const uint8_t test_pattern = 0xA5;
            const uint16_t test_offsets[] = {0, storage.size() - 1};
            
            for (uint8_t j = 0; j < ARRAY_SIZE(test_offsets); j++) {
                const uint16_t offset = test_offsets[j];
                
                // Save original value
                const uint8_t original_value = storage.read_byte(offset);
                
                // Write test pattern
                storage.write_byte(offset, test_pattern);
                
                // Verify test pattern
                const uint8_t read_value = storage.read_byte(offset);
                
                // Restore original value
                storage.write_byte(offset, original_value);
                
                if (read_value != test_pattern) {
                    hal.console->printf("ERROR: Storage test failed at type %u offset %u\n", 
                                       i, offset);
                    health_ok = false;
                }
            }
        }
        
        return health_ok;
    }
};
```

## Advanced Usage Patterns

### Pattern 4: Microsd File-Backed Storage

```cpp
/**
 * @brief MicroSD file-backed storage pattern for extended mission storage
 * 
 * @details Demonstrates setup and usage of file-backed storage when
 *          AP_SDCARD_STORAGE_ENABLED for large mission datasets
 * 
 * @warning File operations may fail due to SD card issues - implement fallbacks
 * @note File-backed storage provides virtually unlimited capacity
 */
class ExtendedMissionStorage {
private:
    StorageAccess mission_storage;
    bool file_backend_active;
    
public:
    ExtendedMissionStorage() : 
        mission_storage(StorageManager::StorageMission),
        file_backend_active(false)
    {
    }
    
    /**
     * @brief Initialize extended mission storage with microSD backing
     * 
     * @param[in] mission_file_size_kb Desired file size in kilobytes
     * @return true if initialization successful, false otherwise
     * 
     * @note Falls back to flash storage if SD card unavailable
     * @warning Ensure SD card is properly mounted before calling
     */
    bool initialize_extended_storage(uint16_t mission_file_size_kb = 64)
    {
#if AP_SDCARD_STORAGE_ENABLED
        // Attempt to attach file-backed storage
        if (mission_storage.attach_file("/APM/missions.dat", mission_file_size_kb)) {
            file_backend_active = true;
            hal.console->printf("Extended mission storage active: %u KB\n", 
                               mission_file_size_kb);
            
            // Verify increased capacity
            hal.console->printf("Mission storage capacity: %u bytes\n", 
                               mission_storage.size());
            return true;
        } else {
            hal.console->printf("WARNING: SD card mission storage failed, using flash\n");
        }
#endif
        
        // Use default flash storage
        file_backend_active = false;
        hal.console->printf("Using flash mission storage: %u bytes\n", 
                           mission_storage.size());
        return false;
    }
    
    /**
     * @brief Store large mission dataset with performance optimization
     * 
     * @param[in] mission_data Pointer to mission data array
     * @param[in] mission_count Number of mission items
     * @return true if storage successful, false otherwise
     * 
     * @note Optimized for large datasets using block operations
     * @warning Verify data integrity after large writes
     */
    bool store_large_mission(const WaypointData* mission_data, uint16_t mission_count)
    {
        if (mission_data == nullptr || mission_count == 0) {
            return false;
        }
        
        const uint32_t total_size = mission_count * sizeof(WaypointData);
        
        if (total_size > mission_storage.size()) {
            hal.console->printf("ERROR: Mission size %u exceeds capacity %u\n", 
                               (unsigned)total_size, mission_storage.size());
            return false;
        }
        
        // Use large block writes for efficiency
        const uint16_t block_size = 512;  // Optimize for SD card sector size
        uint32_t offset = 0;
        
        for (uint16_t i = 0; i < mission_count; i += block_size / sizeof(WaypointData)) {
            const uint16_t items_in_block = MIN(mission_count - i, 
                                               block_size / sizeof(WaypointData));
            const uint16_t bytes_in_block = items_in_block * sizeof(WaypointData);
            
            if (!mission_storage.write_block(offset, &mission_data[i], bytes_in_block)) {
                hal.console->printf("ERROR: Failed to write mission block at offset %u\n", 
                                   (unsigned)offset);
                return false;
            }
            
            offset += bytes_in_block;
            
            // Yield to other tasks for large operations
            if (file_backend_active && (i % 10) == 0) {
                hal.scheduler->delay(1);
            }
        }
        
        hal.console->printf("Stored %u mission items (%u bytes)\n", 
                           mission_count, (unsigned)total_size);
        return true;
    }
    
    /**
     * @brief Check file-backed storage health and perform maintenance
     * 
     * @return true if storage healthy, false if issues detected
     * 
     * @note Monitors SD card I/O failures and triggers recovery
     */
    bool check_file_storage_health()
    {
        if (!file_backend_active) {
            return true;  // Flash storage is more reliable
        }
        
        // Check for recent I/O failures
        if (StorageManager::storage_failed()) {
            hal.console->printf("WARNING: Mission storage I/O failures detected\n");
            
            // Consider falling back to flash storage for critical operations
            hal.console->printf("Consider switching to flash storage for reliability\n");
            return false;
        }
        
        return true;
    }
};
```

### Pattern 5: Storage Area Backup and Recovery

```cpp
/**
 * @brief Storage backup and recovery pattern for data protection
 * 
 * @details Demonstrates backup strategies, integrity verification,
 *          and recovery procedures for critical storage areas
 * 
 * @warning Backup operations may be time-consuming - use sparingly
 * @note Implement backup scheduling during low-activity periods
 */
class StorageBackupManager {
private:
    uint32_t last_backup_time_ms;
    uint32_t backup_sequence_number;
    
    static const uint32_t BACKUP_INTERVAL_MS = 300000;  // 5 minutes
    
public:
    StorageBackupManager() : 
        last_backup_time_ms(0),
        backup_sequence_number(0)
    {
    }
    
    /**
     * @brief Create backup of critical storage areas
     * 
     * @param[in] force_backup Force backup regardless of timing
     * @return true if backup successful, false otherwise
     * 
     * @note Uses StorageParamBak area when available
     * @warning Backup operations may affect real-time performance
     */
    bool create_parameter_backup(bool force_backup = false)
    {
        const uint32_t now_ms = AP_HAL::millis();
        
        // Check backup timing unless forced
        if (!force_backup && 
            (now_ms - last_backup_time_ms) < BACKUP_INTERVAL_MS) {
            return true;  // Recent backup exists
        }
        
        StorageAccess param_storage(StorageManager::StorageParam);
        StorageAccess backup_storage(StorageManager::StorageParamBak);
        
        // Verify backup storage is available
        if (backup_storage.size() == 0) {
            hal.console->printf("WARNING: Parameter backup storage not available\n");
            return false;
        }
        
        hal.console->printf("Creating parameter backup (sequence %u)...\n", 
                           backup_sequence_number);
        
        // Perform backup using copy_area
        if (!backup_storage.copy_area(param_storage)) {
            hal.console->printf("ERROR: Parameter backup failed\n");
            return false;
        }
        
        // Store backup metadata
        struct BackupHeader {
            uint32_t sequence_number;
            uint32_t timestamp_ms;
            uint16_t source_size;
            uint16_t checksum;
        } header = {
            .sequence_number = backup_sequence_number,
            .timestamp_ms = now_ms,
            .source_size = param_storage.size(),
            .checksum = 0
        };
        
        // Calculate simple checksum
        header.checksum = header.sequence_number + header.timestamp_ms + header.source_size;
        
        // Store header at end of backup area
        const uint16_t header_offset = backup_storage.size() - sizeof(BackupHeader);
        backup_storage.write_block(header_offset, &header, sizeof(header));
        
        // Update state
        last_backup_time_ms = now_ms;
        backup_sequence_number++;
        
        hal.console->printf("Parameter backup completed successfully\n");
        return true;
    }
    
    /**
     * @brief Restore parameters from backup storage
     * 
     * @return true if restore successful, false otherwise
     * 
     * @warning This operation overwrites current parameters
     * @note Should only be used during recovery procedures
     */
    bool restore_parameter_backup()
    {
        StorageAccess param_storage(StorageManager::StorageParam);
        StorageAccess backup_storage(StorageManager::StorageParamBak);
        
        if (backup_storage.size() == 0) {
            hal.console->printf("ERROR: No backup storage available\n");
            return false;
        }
        
        // Read and validate backup header
        struct BackupHeader {
            uint32_t sequence_number;
            uint32_t timestamp_ms;
            uint16_t source_size;
            uint16_t checksum;
        } header;
        
        const uint16_t header_offset = backup_storage.size() - sizeof(header);
        backup_storage.read_block(&header, header_offset, sizeof(header));
        
        // Validate backup integrity
        const uint16_t expected_checksum = header.sequence_number + 
                                          header.timestamp_ms + header.source_size;
        
        if (header.checksum != expected_checksum) {
            hal.console->printf("ERROR: Backup header checksum invalid\n");
            return false;
        }
        
        if (header.source_size > param_storage.size()) {
            hal.console->printf("ERROR: Backup size exceeds current parameter storage\n");
            return false;
        }
        
        hal.console->printf("Restoring parameters from backup (sequence %u, age %u ms)...\n",
                           (unsigned)header.sequence_number,
                           (unsigned)(AP_HAL::millis() - header.timestamp_ms));
        
        // Perform restore operation
        if (!param_storage.copy_area(backup_storage)) {
            hal.console->printf("ERROR: Parameter restore failed\n");
            return false;
        }
        
        hal.console->printf("Parameter restore completed successfully\n");
        return true;
    }
    
    /**
     * @brief Verify storage integrity across all areas
     * 
     * @return true if all areas pass integrity checks
     * 
     * @note Performs comprehensive storage validation
     * @warning May be time-consuming for large storage areas
     */
    bool verify_storage_integrity()
    {
        hal.console->printf("Performing comprehensive storage integrity check...\n");
        
        bool integrity_ok = true;
        uint32_t total_bytes_checked = 0;
        
        // Check all storage types
        const StorageManager::StorageType types[] = {
            StorageManager::StorageParam,
            StorageManager::StorageMission,
            StorageManager::StorageFence,
            StorageManager::StorageRally,
            StorageManager::StorageKeys,
            StorageManager::StorageBindInfo,
            StorageManager::StorageCANDNA,
            StorageManager::StorageParamBak
        };
        
        for (uint8_t i = 0; i < ARRAY_SIZE(types); i++) {
            StorageAccess storage(types[i]);
            
            if (storage.size() == 0) {
                continue;  // Storage type not available
            }
            
            // Pattern-based integrity test
            const uint16_t test_size = MIN(storage.size(), 256);
            uint8_t test_buffer[test_size];
            uint8_t verify_buffer[test_size];
            
            // Generate test pattern
            for (uint16_t j = 0; j < test_size; j++) {
                test_buffer[j] = (j ^ 0xAA) & 0xFF;
            }
            
            // Save original data
            uint8_t original_data[test_size];
            storage.read_block(original_data, 0, test_size);
            
            // Write test pattern
            storage.write_block(0, test_buffer, test_size);
            
            // Read back and verify
            storage.read_block(verify_buffer, 0, test_size);
            
            // Check integrity
            bool area_ok = (memcmp(test_buffer, verify_buffer, test_size) == 0);
            
            // Restore original data
            storage.write_block(0, original_data, test_size);
            
            if (!area_ok) {
                hal.console->printf("ERROR: Integrity check failed for storage type %u\n", i);
                integrity_ok = false;
            }
            
            total_bytes_checked += test_size;
        }
        
        hal.console->printf("Storage integrity check complete: %s (%u bytes tested)\n",
                           integrity_ok ? "PASS" : "FAIL", 
                           (unsigned)total_bytes_checked);
        
        return integrity_ok;
    }
};
```

## Performance Optimization Guidelines

### Memory Access Patterns

**Optimize for Sequential Access:**
```cpp
// Good: Sequential block read reduces overhead
uint8_t mission_buffer[512];
mission_storage.read_block(mission_buffer, 0, sizeof(mission_buffer));

// Avoid: Random byte access creates multiple HAL calls
for (uint16_t i = 0; i < 512; i++) {
    uint8_t byte = mission_storage.read_byte(i);  // Inefficient
}
```

**Minimize Write Operations:**
```cpp
// Good: Batch multiple parameters into single write
struct ParamBlock {
    float param1;
    float param2;  
    float param3;
    uint32_t checksum;
} param_block;

param_storage.write_block(offset, &param_block, sizeof(param_block));

// Avoid: Individual parameter writes
param_storage.write_float(offset, param1);     // Multiple HAL calls
param_storage.write_float(offset + 4, param2);
param_storage.write_float(offset + 8, param3);
```

### Error Handling Best Practices

**Always Verify Critical Operations:**
```cpp
bool write_critical_parameter(uint16_t param_id, float value)
{
    StorageAccess storage(StorageManager::StorageParam);
    
    // Write parameter
    storage.write_float(param_id * sizeof(float), value);
    
    // Critical: Verify write operation
    const float verification = storage.read_float(param_id * sizeof(float));
    
    if (fabsf(verification - value) > 1e-6f) {
        // Handle verification failure
        hal.console->printf("CRITICAL: Parameter %u write verification failed\n", param_id);
        return false;
    }
    
    return true;
}
```

**Implement Graceful Degradation:**
```cpp
void handle_storage_failure()
{
    if (StorageManager::storage_failed()) {
        // Reduce storage operations to minimum required
        hal.console->printf("WARNING: Storage degraded - entering safe mode\n");
        
        // Disable non-critical logging
        // Reduce parameter update frequency  
        // Alert ground control station
        
        // Continue operation with reduced functionality
    }
}
```

## Safety Considerations

### Flight Safety Impact

**Critical Storage Operations:**
- Parameter storage failures can affect flight control behavior
- Mission storage corruption may cause navigation errors
- Fence storage issues can compromise geofencing safety

**Safety Mitigation Strategies:**
- Always verify writes for safety-critical parameters
- Implement backup and recovery procedures
- Monitor storage health continuously
- Use checksums for data integrity verification

### Real-Time Performance

**Timing Considerations:**
- Storage operations may introduce latency in control loops
- Large block operations should be performed during low-load periods
- Consider using background tasks for non-critical storage operations

**Resource Management:**
- Monitor storage wear levels on flash memory
- Implement write leveling for frequently updated parameters
- Balance storage durability with update frequency requirements

## Integration Examples

### Example: Custom Parameter Storage Module

```cpp
/**
 * @brief Custom parameter storage module demonstrating best practices
 * 
 * @details Complete example of a safety-critical parameter management
 *          system with error handling, verification, and backup
 */
class CustomParameterManager {
private:
    StorageAccess param_storage;
    HAL_Semaphore param_mutex;
    
    struct ParameterHeader {
        uint32_t magic_number;
        uint16_t version;
        uint16_t param_count;
        uint32_t checksum;
    };
    
    static const uint32_t PARAM_MAGIC = 0x41505256;  // "APRV"
    static const uint16_t PARAM_VERSION = 1;
    
public:
    CustomParameterManager() : param_storage(StorageManager::StorageParam) {}
    
    bool initialize()
    {
        WITH_SEMAPHORE(param_mutex);
        
        if (param_storage.size() < sizeof(ParameterHeader)) {
            hal.console->printf("ERROR: Insufficient parameter storage\n");
            return false;
        }
        
        // Load and validate header
        ParameterHeader header;
        param_storage.read_block(&header, 0, sizeof(header));
        
        if (header.magic_number != PARAM_MAGIC) {
            hal.console->printf("Initializing parameter storage...\n");
            return format_parameter_storage();
        }
        
        if (header.version != PARAM_VERSION) {
            hal.console->printf("Upgrading parameter storage...\n");
            return upgrade_parameter_storage(header.version);
        }
        
        hal.console->printf("Parameter storage ready: %u parameters\n", header.param_count);
        return true;
    }
    
private:
    bool format_parameter_storage()
    {
        ParameterHeader header = {
            .magic_number = PARAM_MAGIC,
            .version = PARAM_VERSION,
            .param_count = 0,
            .checksum = 0
        };
        
        header.checksum = calculate_header_checksum(header);
        
        return param_storage.write_block(0, &header, sizeof(header));
    }
    
    bool upgrade_parameter_storage(uint16_t old_version)
    {
        // Implement version-specific upgrade logic
        hal.console->printf("Upgrading from version %u to %u\n", old_version, PARAM_VERSION);
        return format_parameter_storage();
    }
    
    uint32_t calculate_header_checksum(const ParameterHeader& header)
    {
        return header.magic_number ^ header.version ^ header.param_count;
    }
};
```

## Troubleshooting Common Issues

### Storage Allocation Problems

**Issue:** Storage area too small for required data
```cpp
// Check available space before allocation
StorageAccess storage(StorageManager::StorageMission);
const uint16_t required_size = mission_count * sizeof(WaypointData);

if (required_size > storage.size()) {
    hal.console->printf("ERROR: Mission requires %u bytes, only %u available\n",
                       required_size, storage.size());
    // Consider using microSD backing or data compression
}
```

**Issue:** Storage corruption after power loss
```cpp
// Implement integrity checks on startup
bool verify_storage_after_boot()
{
    StorageAccess storage(StorageManager::StorageParam);
    
    // Read magic number from known location
    const uint32_t expected_magic = 0x41505045;  // "APSE"
    const uint32_t stored_magic = storage.read_uint32(0);
    
    if (stored_magic != expected_magic) {
        hal.console->printf("WARNING: Storage corruption detected\n");
        return restore_from_backup();
    }
    
    return true;
}
```

### Performance Issues

**Issue:** Storage operations causing control loop delays
```cpp
// Use background tasks for large operations
class BackgroundStorageWriter {
public:
    void schedule_large_write(const void* data, uint16_t size) {
        // Queue data for background processing
        hal.scheduler->register_io_process(
            FUNCTOR_BIND_MEMBER(&BackgroundStorageWriter::process_write, void)
        );
    }
    
private:
    void process_write() {
        // Perform storage operation in background task
        // Yield periodically to maintain real-time performance
    }
};
```

## Conclusion

The StorageManager library provides a robust foundation for persistent storage in ArduPilot systems. Following these usage patterns and best practices ensures reliable, efficient, and safe storage operations across diverse hardware platforms while maintaining the real-time performance characteristics essential for autonomous vehicle control.

Key principles for successful StorageManager integration:

1. **Safety First**: Always verify critical storage operations
2. **Error Handling**: Implement comprehensive error detection and recovery
3. **Performance Awareness**: Minimize storage overhead in real-time contexts
4. **Data Integrity**: Use checksums and verification for important data
5. **Graceful Degradation**: Maintain functionality during storage failures

By adhering to these patterns and guidelines, developers can create robust, reliable storage solutions that contribute to the overall safety and effectiveness of ArduPilot autonomous vehicle systems.

---

**Source References:**
- `libraries/StorageManager/StorageManager.h` - Core API definitions and storage type enumeration
- `libraries/StorageManager/StorageManager.cpp` - Implementation details and memory layout management
- `libraries/StorageManager/examples/StorageTest/StorageTest.cpp` - Basic usage example and testing patterns