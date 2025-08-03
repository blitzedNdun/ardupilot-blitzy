# StorageManager Integration Guide

## Overview

The ArduPilot StorageManager provides a comprehensive non-volatile storage abstraction layer for persistent data management across diverse embedded hardware platforms. This integration guide demonstrates how to effectively utilize the StorageAccess class for robust data storage operations in safety-critical autonomous vehicle applications.

The StorageManager implements a backwards-compatible storage layout system that automatically adapts to available hardware storage capacity (4KB to 32KB+) while maintaining data integrity through checksum validation, wear leveling, and atomic write operations.

## Architecture Integration

The StorageManager operates through a two-tier architecture optimizing for embedded system constraints:

```mermaid
graph TB
    subgraph "Application Layer"
        A[Your Subsystem]
        B[Parameter System]
        C[Mission Planning]
        D[Geofence System]
    end
    
    subgraph "StorageManager API Layer"
        E[StorageAccess Class]
        F[StorageType Selection]
        G[Error Handling]
    end
    
    subgraph "Storage Implementation"
        H[EEPROM/Flash Storage]
        I[SD Card Storage]
        J[Memory Layout Manager]
    end
    
    subgraph "Hardware Abstraction"
        K[AP_HAL Storage]
        L[Filesystem Interface]
        M[Hardware Drivers]
    end
    
    A --> E
    B --> E
    C --> E
    D --> E
    
    E --> F
    F --> G
    
    E --> H
    E --> I
    G --> J
    
    H --> K
    I --> L
    J --> M
    
    style E fill:#e1f5fe
    style F fill:#f3e5f5
    style G fill:#ffebee
```

## StorageAccess Class Integration

### Basic Instantiation and Usage

The StorageAccess class provides the primary interface for interacting with persistent storage. Each instance is tied to a specific storage type and automatically manages memory layout across multiple storage areas.

```cpp
#include <StorageManager/StorageManager.h>

/**
 * @brief Basic StorageAccess instantiation for different storage types
 * 
 * @details Each StorageAccess instance manages access to a specific storage type
 *          with automatic area aggregation and bounds checking.
 */

// Primary storage types for different subsystems
StorageAccess param_storage(StorageManager::StorageParam);     // System parameters
StorageAccess mission_storage(StorageManager::StorageMission); // Mission waypoints
StorageAccess fence_storage(StorageManager::StorageFence);     // Geofence data
StorageAccess rally_storage(StorageManager::StorageRally);     // Rally points
StorageAccess keys_storage(StorageManager::StorageKeys);       // Encryption keys
StorageAccess bind_storage(StorageManager::StorageBindInfo);   // RC binding data
StorageAccess can_storage(StorageManager::StorageCANDNA);      // CAN device DNA
StorageAccess backup_storage(StorageManager::StorageParamBak); // Parameter backup

/**
 * @brief Query available storage space for capacity planning
 * 
 * @warning Always check available space before attempting large writes
 */
void check_storage_capacity() {
    hal.console->printf("Parameter storage: %u bytes\n", param_storage.size());
    hal.console->printf("Mission storage: %u bytes\n", mission_storage.size());
    hal.console->printf("Fence storage: %u bytes\n", fence_storage.size());
}
```

### Data Type Operations

The StorageAccess class provides type-safe methods for reading and writing primitive data types with automatic endianness handling:

```cpp
/**
 * @brief Comprehensive data type read/write operations
 * 
 * @details Demonstrates type-safe storage operations with proper error handling
 *          and alignment considerations for embedded systems.
 */

class MySubsystemStorage {
private:
    StorageAccess storage;
    
    // Storage layout offsets (should be aligned for efficiency)
    static constexpr uint16_t OFFSET_CONFIG_VERSION = 0;     // uint16_t
    static constexpr uint16_t OFFSET_CALIBRATION_DATA = 2;   // float[6] - 24 bytes
    static constexpr uint16_t OFFSET_USER_SETTINGS = 26;     // uint32_t
    static constexpr uint16_t OFFSET_STATUS_FLAGS = 30;      // uint8_t
    static constexpr uint16_t OFFSET_CHECKSUM = 31;          // uint8_t
    
public:
    MySubsystemStorage() : storage(StorageManager::StorageParam) {}
    
    /**
     * @brief Write configuration data with integrity validation
     * 
     * @param version Configuration version for migration support
     * @param cal_data Six-element calibration array
     * @param settings User configuration flags
     * @param status Current system status
     * @return true if write successful, false on error
     * 
     * @warning Always validate input parameters before writing to storage
     */
    bool write_config(uint16_t version, const float cal_data[6], 
                     uint32_t settings, uint8_t status) {
        
        // Input validation
        if (version == 0 || cal_data == nullptr) {
            return false;
        }
        
        // Calculate simple checksum for integrity
        uint8_t checksum = (version & 0xFF) ^ ((version >> 8) & 0xFF);
        for (int i = 0; i < 6; i++) {
            uint32_t val = *(uint32_t*)&cal_data[i];
            checksum ^= (val & 0xFF) ^ ((val >> 8) & 0xFF) ^ 
                       ((val >> 16) & 0xFF) ^ ((val >> 24) & 0xFF);
        }
        checksum ^= (settings & 0xFF) ^ status;
        
        // Atomic write sequence
        storage.write_uint16(OFFSET_CONFIG_VERSION, version);
        
        // Write calibration data as sequential floats
        for (int i = 0; i < 6; i++) {
            storage.write_float(OFFSET_CALIBRATION_DATA + (i * sizeof(float)), 
                              cal_data[i]);
        }
        
        storage.write_uint32(OFFSET_USER_SETTINGS, settings);
        storage.write_uint8(OFFSET_STATUS_FLAGS, status);
        storage.write_uint8(OFFSET_CHECKSUM, checksum);
        
        return true;
    }
    
    /**
     * @brief Read configuration data with integrity verification
     * 
     * @param version [out] Configuration version
     * @param cal_data [out] Six-element calibration array
     * @param settings [out] User configuration flags
     * @param status [out] System status
     * @return true if read successful and data valid, false on error/corruption
     */
    bool read_config(uint16_t &version, float cal_data[6], 
                    uint32_t &settings, uint8_t &status) {
        
        // Read all data
        version = storage.read_uint16(OFFSET_CONFIG_VERSION);
        
        for (int i = 0; i < 6; i++) {
            cal_data[i] = storage.read_float(OFFSET_CALIBRATION_DATA + 
                                           (i * sizeof(float)));
        }
        
        settings = storage.read_uint32(OFFSET_USER_SETTINGS);
        status = storage.read_uint8(OFFSET_STATUS_FLAGS);
        uint8_t stored_checksum = storage.read_uint8(OFFSET_CHECKSUM);
        
        // Verify data integrity
        uint8_t calculated_checksum = (version & 0xFF) ^ ((version >> 8) & 0xFF);
        for (int i = 0; i < 6; i++) {
            uint32_t val = *(uint32_t*)&cal_data[i];
            calculated_checksum ^= (val & 0xFF) ^ ((val >> 8) & 0xFF) ^ 
                                 ((val >> 16) & 0xFF) ^ ((val >> 24) & 0xFF);
        }
        calculated_checksum ^= (settings & 0xFF) ^ status;
        
        return (calculated_checksum == stored_checksum && version != 0);
    }
};
```

### Block Operations for Complex Data Structures

For larger data structures, use block operations for improved performance and atomicity:

```cpp
/**
 * @brief Block operations for complex data structures
 * 
 * @details Demonstrates efficient storage of structured data with proper
 *          alignment and error handling for mission-critical applications.
 */

struct WaypointData {
    float latitude;          // Degrees
    float longitude;         // Degrees
    float altitude;          // Meters MSL
    uint16_t command;        // MAVLink command
    uint8_t frame;           // Coordinate frame
    uint8_t autocontinue;    // Auto-continue flag
    float param1, param2, param3, param4; // Command parameters
} __attribute__((packed));   // Ensure consistent memory layout

class MissionStorageManager {
private:
    StorageAccess storage;
    static constexpr uint16_t WAYPOINT_SIZE = sizeof(WaypointData);
    static constexpr uint16_t MAX_WAYPOINTS = 100; // Adjust based on storage size
    
public:
    MissionStorageManager() : storage(StorageManager::StorageMission) {
        // Verify storage capacity
        uint16_t available_space = storage.size();
        if (available_space < (MAX_WAYPOINTS * WAYPOINT_SIZE)) {
            hal.console->printf("WARNING: Limited mission storage capacity\n");
        }
    }
    
    /**
     * @brief Write waypoint with bounds checking and error handling
     * 
     * @param index Waypoint index (0-based)
     * @param waypoint Waypoint data structure
     * @return true if write successful, false on bounds error
     * 
     * @warning Waypoint indices must be within available storage capacity
     */
    bool write_waypoint(uint16_t index, const WaypointData &waypoint) {
        if (index >= MAX_WAYPOINTS) {
            return false;
        }
        
        uint16_t offset = index * WAYPOINT_SIZE;
        if (offset + WAYPOINT_SIZE > storage.size()) {
            return false;
        }
        
        return storage.write_block(offset, &waypoint, WAYPOINT_SIZE);
    }
    
    /**
     * @brief Read waypoint with validation
     * 
     * @param index Waypoint index (0-based)
     * @param waypoint [out] Waypoint data structure
     * @return true if read successful, false on bounds error
     */
    bool read_waypoint(uint16_t index, WaypointData &waypoint) {
        if (index >= MAX_WAYPOINTS) {
            return false;
        }
        
        uint16_t offset = index * WAYPOINT_SIZE;
        if (offset + WAYPOINT_SIZE > storage.size()) {
            return false;
        }
        
        return storage.read_block(&waypoint, offset, WAYPOINT_SIZE);
    }
    
    /**
     * @brief Bulk mission operations for efficiency
     * 
     * @param mission_data Array of waypoints
     * @param count Number of waypoints
     * @return Number of waypoints successfully written
     */
    uint16_t write_mission(const WaypointData mission_data[], uint16_t count) {
        uint16_t written = 0;
        
        for (uint16_t i = 0; i < count && i < MAX_WAYPOINTS; i++) {
            if (write_waypoint(i, mission_data[i])) {
                written++;
            } else {
                break; // Stop on first error
            }
        }
        
        return written;
    }
};
```

## Storage Type Selection Guide

### Storage Characteristics and Use Cases

Select storage types based on data characteristics and access patterns for optimal performance and reliability:

| Storage Type | Capacity Range | Access Pattern | Durability | Best Use Cases |
|-------------|----------------|----------------|------------|----------------|
| **StorageParam** | 1.5-8KB | Frequent read/write | High | System configuration, calibration data |
| **StorageMission** | 2-10KB | Sequential read/write | Medium | Waypoints, mission commands |
| **StorageFence** | 48-256B | Infrequent read/write | High | Geofence boundaries, safety limits |
| **StorageRally** | 90-300B | Infrequent read/write | High | Rally/safe landing points |
| **StorageKeys** | 64B | Rare read/write | Very High | Encryption keys, certificates |
| **StorageBindInfo** | 56B | Setup-time write | High | RC receiver binding data |
| **StorageCANDNA** | 1KB | Rare read/write | High | CAN device identification |
| **StorageParamBak** | 5KB | Backup operations | High | Parameter backup/recovery |

### Storage Type Selection Strategy

```cpp
/**
 * @brief Storage type selection decision framework
 * 
 * @details Provides guidance for choosing appropriate storage types based
 *          on data characteristics and system requirements.
 */

class StorageTypeSelector {
public:
    /**
     * @brief Recommend storage type based on data characteristics
     * 
     * @param data_size Size of data in bytes
     * @param write_frequency Expected write operations per flight
     * @param criticality Data importance (0=low, 5=critical)
     * @return Recommended storage type
     */
    static StorageManager::StorageType recommend_storage_type(
        uint16_t data_size, 
        uint16_t write_frequency, 
        uint8_t criticality) {
        
        // Critical data with infrequent writes
        if (criticality >= 4 && write_frequency < 10) {
            if (data_size <= 64) return StorageManager::StorageKeys;
            if (data_size <= 256) return StorageManager::StorageFence;
            return StorageManager::StorageParam;
        }
        
        // Medium-frequency parameter updates
        if (write_frequency >= 10 && write_frequency < 100) {
            return StorageManager::StorageParam;
        }
        
        // Large datasets with sequential access
        if (data_size > 1024) {
            return StorageManager::StorageMission;
        }
        
        // Default to parameter storage for general use
        return StorageManager::StorageParam;
    }
    
    /**
     * @brief Validate storage capacity for planned usage
     * 
     * @param type Storage type to check
     * @param required_size Minimum required capacity
     * @return true if sufficient capacity available
     */
    static bool validate_capacity(StorageManager::StorageType type, 
                                uint16_t required_size) {
        StorageAccess test_storage(type);
        return test_storage.size() >= required_size;
    }
};
```

## Error Handling and Recovery Strategies

### Comprehensive Error Detection

Implement robust error handling to maintain system stability during storage failures:

```cpp
/**
 * @brief Comprehensive error handling framework for storage operations
 * 
 * @details Implements multi-layer error detection and recovery strategies
 *          for safety-critical autonomous vehicle applications.
 */

class StorageErrorHandler {
private:
    StorageAccess storage;
    uint32_t error_count;
    uint32_t last_error_time;
    
public:
    StorageErrorHandler(StorageManager::StorageType type) 
        : storage(type), error_count(0), last_error_time(0) {}
    
    /**
     * @brief Safe write operation with error detection and retry logic
     * 
     * @param offset Storage offset
     * @param data Data to write
     * @param size Data size in bytes
     * @param max_retries Maximum retry attempts
     * @return true if write successful, false if all retries failed
     * 
     * @warning Critical data writes should implement backup strategies
     */
    bool safe_write_block(uint16_t offset, const void* data, size_t size, 
                         uint8_t max_retries = 3) {
        
        // Input validation
        if (data == nullptr || size == 0) {
            log_error("Invalid write parameters");
            return false;
        }
        
        if (offset + size > storage.size()) {
            log_error("Write beyond storage bounds");
            return false;
        }
        
        // Retry loop with exponential backoff
        for (uint8_t attempt = 0; attempt < max_retries; attempt++) {
            if (storage.write_block(offset, data, size)) {
                // Verify write by reading back
                uint8_t verify_buffer[size];
                if (storage.read_block(verify_buffer, offset, size)) {
                    if (memcmp(data, verify_buffer, size) == 0) {
                        return true; // Write successful and verified
                    }
                }
                log_error("Write verification failed");
            }
            
            error_count++;
            
            // Exponential backoff delay
            if (attempt < max_retries - 1) {
                hal.scheduler->delay(10 * (1 << attempt)); // 10, 20, 40ms delays
            }
        }
        
        log_critical_error("Storage write failed after retries");
        return false;
    }
    
    /**
     * @brief Safe read operation with error detection
     * 
     * @param data [out] Buffer for read data
     * @param offset Storage offset
     * @param size Data size in bytes
     * @return true if read successful, false on error
     */
    bool safe_read_block(void* data, uint16_t offset, size_t size) {
        if (data == nullptr || size == 0) {
            log_error("Invalid read parameters");
            return false;
        }
        
        if (offset + size > storage.size()) {
            log_error("Read beyond storage bounds");
            return false;
        }
        
        if (storage.read_block(data, offset, size)) {
            return true;
        }
        
        error_count++;
        log_error("Storage read failed");
        return false;
    }
    
    /**
     * @brief Check storage health and generate diagnostics
     * 
     * @return Storage health status (0=failed, 100=excellent)
     */
    uint8_t check_storage_health() {
        // Check for recent errors
        uint32_t current_time = AP_HAL::millis();
        if (current_time - last_error_time < 5000) { // Errors in last 5 seconds
            return 0; // Failed
        }
        
        // Error rate assessment
        if (error_count == 0) {
            return 100; // Excellent
        } else if (error_count < 10) {
            return 80; // Good
        } else if (error_count < 50) {
            return 60; // Fair
        } else {
            return 20; // Poor
        }
    }
    
private:
    void log_error(const char* message) {
        last_error_time = AP_HAL::millis();
        hal.console->printf("Storage Error: %s\n", message);
    }
    
    void log_critical_error(const char* message) {
        log_error(message);
        // In a real implementation, trigger failsafe or recovery actions
        // GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Storage: %s", message);
    }
};
```

### Storage Failure Recovery Mechanisms

```cpp
/**
 * @brief Storage failure recovery system with backup strategies
 * 
 * @details Implements automatic failover to backup storage areas and
 *          recovery procedures for critical system data.
 */

class StorageRecoveryManager {
private:
    StorageAccess primary_storage;
    StorageAccess backup_storage;
    bool primary_failed;
    
public:
    StorageRecoveryManager() 
        : primary_storage(StorageManager::StorageParam),
          backup_storage(StorageManager::StorageParamBak),
          primary_failed(false) {}
    
    /**
     * @brief Backup critical data to secondary storage
     * 
     * @return true if backup successful, false on error
     * 
     * @note Should be called periodically for critical data preservation
     */
    bool backup_critical_data() {
        if (!backup_storage.copy_area(primary_storage)) {
            hal.console->printf("CRITICAL: Parameter backup failed\n");
            return false;
        }
        
        hal.console->printf("Parameter backup completed successfully\n");
        return true;
    }
    
    /**
     * @brief Restore data from backup storage
     * 
     * @return true if restore successful, false on error
     */
    bool restore_from_backup() {
        if (!primary_storage.copy_area(backup_storage)) {
            hal.console->printf("CRITICAL: Parameter restore failed\n");
            return false;
        }
        
        primary_failed = false;
        hal.console->printf("Parameters restored from backup\n");
        return true;
    }
    
    /**
     * @brief Intelligent storage selection with automatic failover
     * 
     * @return Reference to active storage (primary or backup)
     */
    StorageAccess& get_active_storage() {
        if (primary_failed || StorageManager::storage_failed()) {
            hal.console->printf("Using backup storage due to primary failure\n");
            return backup_storage;
        }
        return primary_storage;
    }
    
    /**
     * @brief Test storage integrity and trigger recovery if needed
     * 
     * @return true if storage operational, false if recovery needed
     */
    bool validate_and_recover() {
        // Perform integrity check on primary storage
        if (test_storage_integrity(primary_storage)) {
            primary_failed = false;
            return true;
        }
        
        hal.console->printf("Primary storage failed integrity check\n");
        primary_failed = true;
        
        // Attempt restore from backup
        if (test_storage_integrity(backup_storage)) {
            return restore_from_backup();
        }
        
        hal.console->printf("CRITICAL: Both primary and backup storage failed\n");
        return false;
    }
    
private:
    bool test_storage_integrity(StorageAccess& storage) {
        // Simple integrity test - write and read back test pattern
        const uint32_t test_pattern = 0xDEADBEEF;
        const uint16_t test_offset = storage.size() - sizeof(test_pattern);
        
        // Save original data
        uint32_t original_data = storage.read_uint32(test_offset);
        
        // Write test pattern
        storage.write_uint32(test_offset, test_pattern);
        
        // Read and verify
        uint32_t read_pattern = storage.read_uint32(test_offset);
        
        // Restore original data
        storage.write_uint32(test_offset, original_data);
        
        return (read_pattern == test_pattern);
    }
};
```

## SD Card Storage Integration

### Large Dataset Management

For mission data and large datasets, utilize SD card storage for expanded capacity:

```cpp
/**
 * @brief SD card storage integration for large datasets
 * 
 * @details Demonstrates attach_file() usage for mission data storage
 *          with automatic fallback and integrity management.
 */

class SDCardMissionStorage {
private:
    StorageAccess mission_storage;
    bool sd_attached;
    const char* mission_filename = "/mission_data.bin";
    
public:
    SDCardMissionStorage() : mission_storage(StorageManager::StorageMission), 
                           sd_attached(false) {}
    
    /**
     * @brief Initialize SD card storage for mission data
     * 
     * @param size_kb Requested storage size in kilobytes
     * @return true if SD storage attached successfully
     * 
     * @warning SD card must be present and functional
     * @note Automatically falls back to internal storage if SD unavailable
     */
    bool initialize_sd_storage(uint16_t size_kb = 64) {
        // Attempt to attach SD card file
        if (mission_storage.attach_file(mission_filename, size_kb)) {
            sd_attached = true;
            hal.console->printf("Mission storage: Using SD card (%u KB)\n", size_kb);
            return true;
        }
        
        sd_attached = false;
        hal.console->printf("Mission storage: Using internal memory (%u bytes)\n", 
                          mission_storage.size());
        return false;
    }
    
    /**
     * @brief Write large mission with progress reporting
     * 
     * @param mission_data Mission waypoint array
     * @param waypoint_count Number of waypoints
     * @return Number of waypoints successfully stored
     */
    uint16_t store_large_mission(const WaypointData* mission_data, 
                               uint16_t waypoint_count) {
        
        const uint16_t waypoint_size = sizeof(WaypointData);
        const uint16_t total_size = waypoint_count * waypoint_size;
        
        // Check storage capacity
        if (total_size > mission_storage.size()) {
            hal.console->printf("Mission too large: %u bytes required, %u available\n",
                              total_size, mission_storage.size());
            waypoint_count = mission_storage.size() / waypoint_size;
        }
        
        // Store waypoints with progress reporting
        uint16_t stored = 0;
        for (uint16_t i = 0; i < waypoint_count; i++) {
            uint16_t offset = i * waypoint_size;
            
            if (mission_storage.write_block(offset, &mission_data[i], waypoint_size)) {
                stored++;
                
                // Progress reporting every 10 waypoints
                if ((i + 1) % 10 == 0) {
                    hal.console->printf("Stored waypoint %u/%u\n", i + 1, waypoint_count);
                }
            } else {
                hal.console->printf("Failed to store waypoint %u\n", i);
                break;
            }
        }
        
        hal.console->printf("Mission storage complete: %u/%u waypoints\n", 
                          stored, waypoint_count);
        return stored;
    }
    
    /**
     * @brief Check SD card storage health and performance
     * 
     * @return Storage status report
     */
    void storage_diagnostics() {
        hal.console->printf("=== Mission Storage Diagnostics ===\n");
        hal.console->printf("Storage type: %s\n", 
                          sd_attached ? "SD Card" : "Internal Flash");
        hal.console->printf("Total capacity: %u bytes\n", mission_storage.size());
        hal.console->printf("Storage health: %s\n", 
                          StorageManager::storage_failed() ? "FAILED" : "OK");
        
        if (sd_attached) {
            hal.console->printf("SD file: %s\n", mission_filename);
        }
        
        // Performance test
        uint32_t start_time = AP_HAL::micros();
        uint8_t test_data[32];
        mission_storage.read_block(test_data, 0, sizeof(test_data));
        uint32_t read_time = AP_HAL::micros() - start_time;
        
        hal.console->printf("Read performance: %u µs for 32 bytes\n", read_time);
    }
};
```

## Performance Optimization Strategies

### Memory Access Optimization

Optimize storage operations for embedded system performance constraints:

```cpp
/**
 * @brief Performance optimization techniques for storage operations
 * 
 * @details Implements caching, batching, and alignment strategies for
 *          optimal embedded system performance.
 */

class PerformanceOptimizedStorage {
private:
    StorageAccess storage;
    
    // Cache for frequently accessed data
    struct ParameterCache {
        uint16_t offset;
        uint32_t value;
        uint32_t last_read_time;
        bool dirty;
        bool valid;
    };
    
    static constexpr uint8_t CACHE_SIZE = 8;
    ParameterCache cache[CACHE_SIZE];
    uint8_t cache_index;
    
public:
    PerformanceOptimizedStorage(StorageManager::StorageType type) 
        : storage(type), cache_index(0) {
        // Initialize cache
        for (uint8_t i = 0; i < CACHE_SIZE; i++) {
            cache[i].valid = false;
            cache[i].dirty = false;
        }
    }
    
    /**
     * @brief Cached parameter read with LRU replacement
     * 
     * @param offset Parameter offset
     * @return Cached parameter value
     * 
     * @note Reduces storage access frequency for frequently read parameters
     */
    uint32_t cached_read_uint32(uint16_t offset) {
        uint32_t current_time = AP_HAL::millis();
        
        // Check cache first
        for (uint8_t i = 0; i < CACHE_SIZE; i++) {
            if (cache[i].valid && cache[i].offset == offset) {
                cache[i].last_read_time = current_time;
                return cache[i].value;
            }
        }
        
        // Cache miss - read from storage
        uint32_t value = storage.read_uint32(offset);
        
        // Add to cache (LRU replacement)
        uint8_t lru_index = 0;
        uint32_t oldest_time = cache[0].last_read_time;
        
        for (uint8_t i = 1; i < CACHE_SIZE; i++) {
            if (!cache[i].valid) {
                lru_index = i;
                break;
            }
            if (cache[i].last_read_time < oldest_time) {
                oldest_time = cache[i].last_read_time;
                lru_index = i;
            }
        }
        
        // Flush dirty cache entry if needed
        if (cache[lru_index].valid && cache[lru_index].dirty) {
            storage.write_uint32(cache[lru_index].offset, cache[lru_index].value);
        }
        
        // Update cache entry
        cache[lru_index].offset = offset;
        cache[lru_index].value = value;
        cache[lru_index].last_read_time = current_time;
        cache[lru_index].dirty = false;
        cache[lru_index].valid = true;
        
        return value;
    }
    
    /**
     * @brief Cached parameter write with deferred storage
     * 
     * @param offset Parameter offset
     * @param value Parameter value
     * 
     * @note Writes are cached and flushed periodically to reduce wear
     */
    void cached_write_uint32(uint16_t offset, uint32_t value) {
        uint32_t current_time = AP_HAL::millis();
        
        // Update cache if present
        for (uint8_t i = 0; i < CACHE_SIZE; i++) {
            if (cache[i].valid && cache[i].offset == offset) {
                cache[i].value = value;
                cache[i].dirty = true;
                cache[i].last_read_time = current_time;
                return;
            }
        }
        
        // Not in cache - find slot and add
        uint8_t slot = cache_index;
        cache_index = (cache_index + 1) % CACHE_SIZE;
        
        // Flush existing entry if dirty
        if (cache[slot].valid && cache[slot].dirty) {
            storage.write_uint32(cache[slot].offset, cache[slot].value);
        }
        
        // Add new entry
        cache[slot].offset = offset;
        cache[slot].value = value;
        cache[slot].last_read_time = current_time;
        cache[slot].dirty = true;
        cache[slot].valid = true;
    }
    
    /**
     * @brief Batch write operations for efficiency
     * 
     * @param updates Array of offset/value pairs
     * @param count Number of updates
     * @return Number of successful writes
     */
    struct UpdatePair {
        uint16_t offset;
        uint32_t value;
    };
    
    uint16_t batch_write(const UpdatePair updates[], uint16_t count) {
        uint16_t written = 0;
        
        // Sort updates by offset for sequential access
        // (In real implementation, use a proper sorting algorithm)
        
        for (uint16_t i = 0; i < count; i++) {
            storage.write_uint32(updates[i].offset, updates[i].value);
            written++;
            
            // Yield CPU periodically for real-time requirements
            if (i % 10 == 9) {
                hal.scheduler->delay_microseconds(100);
            }
        }
        
        return written;
    }
    
    /**
     * @brief Flush all cached writes to storage
     */
    void flush_cache() {
        for (uint8_t i = 0; i < CACHE_SIZE; i++) {
            if (cache[i].valid && cache[i].dirty) {
                storage.write_uint32(cache[i].offset, cache[i].value);
                cache[i].dirty = false;
            }
        }
    }
    
    /**
     * @brief Memory alignment helper for optimal performance
     * 
     * @param offset Requested offset
     * @return Aligned offset for optimal access
     */
    static uint16_t align_offset(uint16_t offset, uint8_t alignment = 4) {
        return (offset + alignment - 1) & ~(alignment - 1);
    }
};
```

## Thread Safety and Concurrency

### Multi-threaded Access Patterns

ArduPilot's multi-threaded architecture requires careful consideration of storage access patterns:

```cpp
/**
 * @brief Thread-safe storage operations for multi-threaded ArduPilot environment
 * 
 * @details Implements synchronization mechanisms to ensure data integrity
 *          across multiple threads accessing shared storage resources.
 */

class ThreadSafeStorage {
private:
    StorageAccess storage;
    HAL_Semaphore access_semaphore;
    
    // Thread-safe operation counters
    volatile uint32_t read_operations;
    volatile uint32_t write_operations;
    volatile uint32_t last_access_time;
    
public:
    ThreadSafeStorage(StorageManager::StorageType type) 
        : storage(type), read_operations(0), write_operations(0), 
          last_access_time(0) {}
    
    /**
     * @brief Thread-safe parameter read with timeout protection
     * 
     * @param offset Storage offset
     * @param value [out] Read value
     * @param timeout_ms Maximum wait time for semaphore
     * @return true if read successful, false on timeout or error
     * 
     * @warning Must not be called from interrupt context
     */
    bool thread_safe_read_uint32(uint16_t offset, uint32_t &value, 
                                uint32_t timeout_ms = 100) {
        // Acquire semaphore with timeout
        if (!access_semaphore.take(timeout_ms)) {
            hal.console->printf("Storage read timeout at offset %u\n", offset);
            return false;
        }
        
        // Perform read operation
        value = storage.read_uint32(offset);
        last_access_time = AP_HAL::millis();
        read_operations++;
        
        // Release semaphore
        access_semaphore.give();
        
        return true;
    }
    
    /**
     * @brief Thread-safe parameter write with atomic commit
     * 
     * @param offset Storage offset
     * @param value Value to write
     * @param timeout_ms Maximum wait time for semaphore
     * @return true if write successful, false on timeout or error
     */
    bool thread_safe_write_uint32(uint16_t offset, uint32_t value, 
                                 uint32_t timeout_ms = 100) {
        // Acquire semaphore with timeout
        if (!access_semaphore.take(timeout_ms)) {
            hal.console->printf("Storage write timeout at offset %u\n", offset);
            return false;
        }
        
        // Perform write operation
        storage.write_uint32(offset, value);
        last_access_time = AP_HAL::millis();
        write_operations++;
        
        // Release semaphore
        access_semaphore.give();
        
        return true;
    }
    
    /**
     * @brief Atomic read-modify-write operation
     * 
     * @param offset Storage offset
     * @param mask Bit mask for modification
     * @param new_bits New bit values
     * @return true if operation successful
     */
    bool atomic_modify_bits(uint16_t offset, uint32_t mask, uint32_t new_bits) {
        WITH_SEMAPHORE(access_semaphore);
        
        uint32_t current_value = storage.read_uint32(offset);
        uint32_t modified_value = (current_value & ~mask) | (new_bits & mask);
        storage.write_uint32(offset, modified_value);
        
        write_operations++;
        last_access_time = AP_HAL::millis();
        
        return true;
    }
    
    /**
     * @brief Bulk operation with minimal lock time
     * 
     * @param operations Array of read/write operations
     * @param count Number of operations
     * @return Number of successful operations
     */
    struct StorageOperation {
        enum Type { READ, WRITE } type;
        uint16_t offset;
        uint32_t value;
    };
    
    uint16_t bulk_operations(StorageOperation operations[], uint16_t count) {
        WITH_SEMAPHORE(access_semaphore);
        
        uint16_t completed = 0;
        
        for (uint16_t i = 0; i < count; i++) {
            if (operations[i].type == StorageOperation::READ) {
                operations[i].value = storage.read_uint32(operations[i].offset);
                read_operations++;
            } else {
                storage.write_uint32(operations[i].offset, operations[i].value);
                write_operations++;
            }
            completed++;
            
            // Yield periodically for other threads
            if (i % 5 == 4) {
                access_semaphore.give();
                hal.scheduler->delay_microseconds(50);
                if (!access_semaphore.take(100)) {
                    break; // Timeout - return partial results
                }
            }
        }
        
        last_access_time = AP_HAL::millis();
        return completed;
    }
    
    /**
     * @brief Get thread-safe access statistics
     * 
     * @param stats [out] Access statistics structure
     */
    struct AccessStats {
        uint32_t total_reads;
        uint32_t total_writes;
        uint32_t last_access_ms;
        bool semaphore_available;
    };
    
    void get_access_stats(AccessStats &stats) {
        stats.total_reads = read_operations;
        stats.total_writes = write_operations;
        stats.last_access_ms = last_access_time;
        stats.semaphore_available = access_semaphore.take_nonblocking();
        
        if (stats.semaphore_available) {
            access_semaphore.give();
        }
    }
    
    /**
     * @brief Lock storage for exclusive access
     * 
     * @param timeout_ms Maximum wait time
     * @return true if lock acquired
     * 
     * @warning Must call unlock_storage() to release
     */
    bool lock_storage(uint32_t timeout_ms = 1000) {
        return access_semaphore.take(timeout_ms);
    }
    
    /**
     * @brief Release exclusive storage lock
     */
    void unlock_storage() {
        access_semaphore.give();
    }
};
```

## Real-World Implementation Examples

### Complete Subsystem Integration

Example of a complete subsystem using StorageManager for configuration persistence:

```cpp
/**
 * @brief Complete subsystem integration example
 * 
 * @details Demonstrates comprehensive StorageManager integration for
 *          a sensor calibration subsystem with safety-critical requirements.
 */

class SensorCalibrationManager {
private:
    static constexpr uint16_t MAGIC_NUMBER = 0xCAFE;
    static constexpr uint16_t CONFIG_VERSION = 2;
    
    // Storage layout
    static constexpr uint16_t OFFSET_MAGIC = 0;
    static constexpr uint16_t OFFSET_VERSION = 2;
    static constexpr uint16_t OFFSET_ACCEL_OFFSET = 4;    // 3 floats (12 bytes)
    static constexpr uint16_t OFFSET_ACCEL_SCALE = 16;    // 3 floats (12 bytes)
    static constexpr uint16_t OFFSET_GYRO_OFFSET = 28;    // 3 floats (12 bytes)
    static constexpr uint16_t OFFSET_GYRO_SCALE = 40;     // 3 floats (12 bytes)
    static constexpr uint16_t OFFSET_TEMPERATURE_REF = 52; // 1 float (4 bytes)
    static constexpr uint16_t OFFSET_CHECKSUM = 56;       // 2 bytes
    static constexpr uint16_t TOTAL_CONFIG_SIZE = 58;
    
    ThreadSafeStorage config_storage;
    PerformanceOptimizedStorage param_storage;
    StorageErrorHandler error_handler;
    
    struct CalibrationData {
        Vector3f accel_offset;
        Vector3f accel_scale;
        Vector3f gyro_offset;
        Vector3f gyro_scale;
        float temperature_ref;
    };
    
    CalibrationData current_calibration;
    bool calibration_valid;
    
public:
    SensorCalibrationManager() 
        : config_storage(StorageManager::StorageParam),
          param_storage(StorageManager::StorageParam),
          error_handler(StorageManager::StorageParam),
          calibration_valid(false) {}
    
    /**
     * @brief Initialize calibration manager and load stored data
     * 
     * @return true if initialization successful
     */
    bool initialize() {
        hal.console->printf("Initializing sensor calibration manager...\n");
        
        // Verify storage capacity
        if (!StorageTypeSelector::validate_capacity(StorageManager::StorageParam, 
                                                   TOTAL_CONFIG_SIZE)) {
            hal.console->printf("ERROR: Insufficient storage for calibration data\n");
            return false;
        }
        
        // Load calibration data
        if (load_calibration()) {
            hal.console->printf("Loaded existing calibration data (v%u)\n", CONFIG_VERSION);
            return true;
        }
        
        // Initialize with defaults
        hal.console->printf("Initializing default calibration values\n");
        set_default_calibration();
        return save_calibration();
    }
    
    /**
     * @brief Perform sensor calibration sequence
     * 
     * @param accel_samples Accelerometer sample array
     * @param gyro_samples Gyroscope sample array
     * @param sample_count Number of samples
     * @param temperature Current temperature
     * @return true if calibration successful
     */
    bool perform_calibration(const Vector3f accel_samples[], 
                           const Vector3f gyro_samples[],
                           uint16_t sample_count, 
                           float temperature) {
        
        if (sample_count < 100) {
            hal.console->printf("ERROR: Insufficient samples for calibration\n");
            return false;
        }
        
        hal.console->printf("Performing sensor calibration with %u samples...\n", 
                          sample_count);
        
        // Calculate accelerometer offset and scale
        Vector3f accel_sum = Vector3f(0, 0, 0);
        for (uint16_t i = 0; i < sample_count; i++) {
            accel_sum += accel_samples[i];
        }
        current_calibration.accel_offset = accel_sum / sample_count;
        
        // Calculate gyroscope offset (assume stationary calibration)
        Vector3f gyro_sum = Vector3f(0, 0, 0);
        for (uint16_t i = 0; i < sample_count; i++) {
            gyro_sum += gyro_samples[i];
        }
        current_calibration.gyro_offset = gyro_sum / sample_count;
        
        // Set scale factors (simplified - real implementation would be more complex)
        current_calibration.accel_scale = Vector3f(1.0f, 1.0f, 1.0f);
        current_calibration.gyro_scale = Vector3f(1.0f, 1.0f, 1.0f);
        current_calibration.temperature_ref = temperature;
        
        // Validate calibration quality
        if (!validate_calibration()) {
            hal.console->printf("ERROR: Calibration validation failed\n");
            return false;
        }
        
        // Save to storage
        if (save_calibration()) {
            calibration_valid = true;
            hal.console->printf("Calibration completed and saved successfully\n");
            return true;
        }
        
        hal.console->printf("ERROR: Failed to save calibration data\n");
        return false;
    }
    
    /**
     * @brief Apply calibration to sensor reading
     * 
     * @param raw_accel Raw accelerometer reading
     * @param raw_gyro Raw gyroscope reading
     * @param calibrated_accel [out] Calibrated accelerometer reading
     * @param calibrated_gyro [out] Calibrated gyroscope reading
     * @return true if calibration applied successfully
     */
    bool apply_calibration(const Vector3f& raw_accel, const Vector3f& raw_gyro,
                         Vector3f& calibrated_accel, Vector3f& calibrated_gyro) {
        
        if (!calibration_valid) {
            hal.console->printf("WARNING: No valid calibration data\n");
            calibrated_accel = raw_accel;
            calibrated_gyro = raw_gyro;
            return false;
        }
        
        // Apply calibration transformation
        calibrated_accel = (raw_accel - current_calibration.accel_offset).scale(
            current_calibration.accel_scale);
        calibrated_gyro = (raw_gyro - current_calibration.gyro_offset).scale(
            current_calibration.gyro_scale);
        
        return true;
    }
    
private:
    bool load_calibration() {
        // Check magic number and version
        uint16_t magic = 0, version = 0;
        if (!config_storage.thread_safe_read_uint32(OFFSET_MAGIC, 
                                                   *(uint32_t*)&magic) ||
            magic != MAGIC_NUMBER) {
            return false;
        }
        
        if (!config_storage.thread_safe_read_uint32(OFFSET_VERSION, 
                                                   *(uint32_t*)&version) ||
            version != CONFIG_VERSION) {
            hal.console->printf("Calibration version mismatch: %u vs %u\n", 
                              version, CONFIG_VERSION);
            return false;
        }
        
        // Load calibration data
        uint8_t cal_data[sizeof(CalibrationData)];
        StorageAccess::StorageOperation ops[] = {
            {StorageAccess::StorageOperation::READ, OFFSET_ACCEL_OFFSET, 0},
            {StorageAccess::StorageOperation::READ, OFFSET_ACCEL_SCALE, 0},
            {StorageAccess::StorageOperation::READ, OFFSET_GYRO_OFFSET, 0},
            {StorageAccess::StorageOperation::READ, OFFSET_GYRO_SCALE, 0},
            {StorageAccess::StorageOperation::READ, OFFSET_TEMPERATURE_REF, 0}
        };
        
        // Use bulk operation for efficiency
        if (config_storage.bulk_operations(ops, 5) != 5) {
            return false;
        }
        
        // Extract calibration values
        memcpy(&current_calibration.accel_offset, &ops[0].value, sizeof(Vector3f));
        memcpy(&current_calibration.accel_scale, &ops[1].value, sizeof(Vector3f));
        memcpy(&current_calibration.gyro_offset, &ops[2].value, sizeof(Vector3f));
        memcpy(&current_calibration.gyro_scale, &ops[3].value, sizeof(Vector3f));
        memcpy(&current_calibration.temperature_ref, &ops[4].value, sizeof(float));
        
        // Verify checksum
        uint16_t stored_checksum = param_storage.cached_read_uint32(OFFSET_CHECKSUM) & 0xFFFF;
        uint16_t calculated_checksum = calculate_checksum();
        
        if (stored_checksum != calculated_checksum) {
            hal.console->printf("Calibration checksum mismatch\n");
            return false;
        }
        
        calibration_valid = true;
        return true;
    }
    
    bool save_calibration() {
        // Calculate and store checksum first
        uint16_t checksum = calculate_checksum();
        
        // Prepare bulk write operations
        uint32_t magic_version = (MAGIC_NUMBER) | (CONFIG_VERSION << 16);
        
        if (!config_storage.thread_safe_write_uint32(OFFSET_MAGIC, magic_version) ||
            !error_handler.safe_write_block(OFFSET_ACCEL_OFFSET, 
                                           &current_calibration.accel_offset, 
                                           sizeof(Vector3f)) ||
            !error_handler.safe_write_block(OFFSET_ACCEL_SCALE, 
                                           &current_calibration.accel_scale, 
                                           sizeof(Vector3f)) ||
            !error_handler.safe_write_block(OFFSET_GYRO_OFFSET, 
                                           &current_calibration.gyro_offset, 
                                           sizeof(Vector3f)) ||
            !error_handler.safe_write_block(OFFSET_GYRO_SCALE, 
                                           &current_calibration.gyro_scale, 
                                           sizeof(Vector3f)) ||
            !error_handler.safe_write_block(OFFSET_TEMPERATURE_REF, 
                                           &current_calibration.temperature_ref, 
                                           sizeof(float)) ||
            !config_storage.thread_safe_write_uint32(OFFSET_CHECKSUM, checksum)) {
            return false;
        }
        
        // Flush cached writes
        param_storage.flush_cache();
        
        return true;
    }
    
    void set_default_calibration() {
        current_calibration.accel_offset = Vector3f(0, 0, 0);
        current_calibration.accel_scale = Vector3f(1.0f, 1.0f, 1.0f);
        current_calibration.gyro_offset = Vector3f(0, 0, 0);
        current_calibration.gyro_scale = Vector3f(1.0f, 1.0f, 1.0f);
        current_calibration.temperature_ref = 25.0f; // Room temperature
        calibration_valid = true;
    }
    
    bool validate_calibration() {
        // Sanity check calibration values
        if (isnan(current_calibration.accel_offset.length()) ||
            isnan(current_calibration.gyro_offset.length()) ||
            current_calibration.accel_offset.length() > 10.0f ||  // > 10 m/s²
            current_calibration.gyro_offset.length() > 1.0f) {   // > 1 rad/s
            return false;
        }
        
        return true;
    }
    
    uint16_t calculate_checksum() {
        uint16_t checksum = 0;
        uint8_t* data = (uint8_t*)&current_calibration;
        
        for (size_t i = 0; i < sizeof(CalibrationData); i++) {
            checksum ^= data[i];
            checksum = (checksum << 1) | (checksum >> 15); // Rotate left
        }
        
        return checksum;
    }
};
```

## Best Practices Summary

### Integration Checklist

When integrating StorageManager into your ArduPilot subsystem:

1. **Storage Type Selection**
   - [ ] Analyzed data characteristics (size, frequency, criticality)
   - [ ] Selected appropriate storage type based on usage patterns
   - [ ] Verified available storage capacity for requirements

2. **Error Handling Implementation**
   - [ ] Implemented bounds checking for all read/write operations
   - [ ] Added retry logic with exponential backoff for critical operations
   - [ ] Included data integrity verification (checksums, validation)
   - [ ] Designed graceful degradation for storage failures

3. **Thread Safety Considerations**
   - [ ] Used HAL_Semaphore for multi-threaded access protection
   - [ ] Implemented timeout mechanisms to prevent deadlocks
   - [ ] Designed atomic operations for critical data updates
   - [ ] Minimized lock duration for real-time performance

4. **Performance Optimization**
   - [ ] Implemented caching for frequently accessed parameters
   - [ ] Used block operations for large data transfers
   - [ ] Added batch operations to reduce storage access overhead
   - [ ] Aligned data structures for optimal memory access

5. **Safety-Critical Requirements**
   - [ ] Implemented backup and recovery mechanisms
   - [ ] Added comprehensive data validation and sanity checking
   - [ ] Designed fail-safe defaults for corrupted data
   - [ ] Included diagnostic and health monitoring capabilities

### Common Pitfalls to Avoid

- **Bounds Checking**: Always validate offsets and sizes before storage operations
- **Thread Safety**: Never access storage from multiple threads without synchronization
- **Error Handling**: Always check return values from storage operations
- **Data Validation**: Implement checksums and sanity checks for critical data
- **Storage Layout**: Plan storage layout for future expansion and alignment
- **Resource Management**: Flush caches and release semaphores properly

This comprehensive integration guide provides the foundation for robust, safety-critical storage operations in ArduPilot applications. Follow these patterns and best practices to ensure reliable data persistence across diverse embedded hardware platforms.

---

*Source: libraries/StorageManager/StorageManager.h, StorageManager.cpp, examples/StorageTest/StorageTest.cpp*  
*ArduPilot Documentation Project - Comprehensive Inline Code Documentation Initiative*