# AP_HAL::Storage API Reference

## Overview

The `AP_HAL::Storage` class provides a hardware-abstracted interface for persistent, non-volatile storage operations in ArduPilot. This interface enables platform-independent access to EEPROM, Flash memory, or other non-volatile storage media for parameter persistence, configuration data, and critical system state preservation.

The Storage interface is designed for block-based read/write operations with power-loss resilience, supporting the parameter system (`AP_Param`) and other subsystems requiring reliable data persistence across power cycles.

## Architecture Integration

```mermaid
graph TB
    subgraph "Application Layer"
        A[AP_Param System]
        B[Configuration Management]
        C[Mission Storage]
    end
    
    subgraph "AP_HAL Storage Interface"
        D[Storage Abstract Interface]
        E[Block Read Operations]
        F[Block Write Operations]
        G[Health Monitoring]
    end
    
    subgraph "Platform Implementations"
        H[ChibiOS Storage<br/>FRAM/Flash]
        I[Linux Storage<br/>File-based]
        J[SITL Storage<br/>Simulated]
        K[ESP32 Storage<br/>NVS/Flash]
    end
    
    A --> D
    B --> D
    C --> D
    
    D --> E
    D --> F
    D --> G
    
    E --> H
    F --> H
    G --> H
    
    E --> I
    F --> I
    G --> I
    
    E --> J
    F --> J
    G --> J
    
    E --> K
    F --> K
    G --> K
```

## Class Definition

```cpp
class AP_HAL::Storage {
public:
    /**
     * @brief Initialize the storage subsystem
     * 
     * @details Performs platform-specific initialization of the underlying 
     *          storage hardware or emulation. Must be called before any 
     *          read/write operations. Implementation may include:
     *          - Hardware interface setup (I2C, SPI, memory mapping)
     *          - Storage medium detection and validation
     *          - Error recovery from previous incomplete operations
     *          - Wear leveling initialization
     * 
     * @note Called once during system startup after HAL initialization
     * @warning System behavior is undefined if read/write operations occur before init()
     */
    virtual void init() = 0;
    
    /**
     * @brief Erase entire storage area to zero state
     * 
     * @details Overwrites the complete storage area with zero bytes using 
     *          16-byte block writes for optimal performance. The operation 
     *          covers the full range from offset 0 to HAL_STORAGE_SIZE.
     *          This is typically used for factory reset operations or 
     *          parameter system initialization.
     * 
     * @return true if erase completed successfully, false on hardware error
     * 
     * @note Default implementation provided - may be overridden for optimization
     * @warning This operation destroys all stored parameters and configuration data
     * @see HAL_STORAGE_SIZE platform-specific storage size constant
     * 
     * @code{.cpp}
     * // Factory reset example
     * if (storage->erase()) {
     *     // Storage cleared successfully
     *     // Reinitialize with default parameters
     * }
     * @endcode
     */
    virtual bool erase();
    
    /**
     * @brief Read data block from storage
     * 
     * @details Performs a block read operation from non-volatile storage.
     *          Data is read from the specified source offset and copied
     *          to the destination buffer. Read operations are atomic and
     *          guaranteed to return consistent data even during concurrent
     *          write operations on different storage regions.
     * 
     * @param[out] dst Destination buffer for read data (must be valid)
     * @param[in] src Storage offset to read from (must be < HAL_STORAGE_SIZE)
     * @param[in] n Number of bytes to read (src + n must be <= HAL_STORAGE_SIZE)
     * 
     * @pre dst buffer must have at least n bytes available
     * @pre src + n must not exceed HAL_STORAGE_SIZE
     * @post dst contains n bytes of data from storage[src:src+n]
     * 
     * @note Operation completes synchronously before return
     * @warning No bounds checking performed - caller must validate parameters
     * 
     * @code{.cpp}
     * // Read parameter header
     * struct param_header header;
     * storage->read_block(&header, 0, sizeof(header));
     * if (header.magic == PARAM_MAGIC) {
     *     // Valid parameter block detected
     * }
     * @endcode
     */
    virtual void read_block(void *dst, uint16_t src, size_t n) = 0;
    
    /**
     * @brief Write data block to storage
     * 
     * @details Performs a block write operation to non-volatile storage.
     *          Data is copied from the source buffer to the specified
     *          destination offset in storage. Write operations may include
     *          automatic wear leveling, error correction, and atomic
     *          commit mechanisms depending on the platform implementation.
     * 
     * @param[in] dst Storage offset to write to (must be < HAL_STORAGE_SIZE)
     * @param[in] src Source buffer containing data to write (must be valid)
     * @param[in] n Number of bytes to write (dst + n must be <= HAL_STORAGE_SIZE)
     * 
     * @pre src buffer must contain at least n bytes of valid data
     * @pre dst + n must not exceed HAL_STORAGE_SIZE
     * @post storage[dst:dst+n] contains n bytes from src buffer
     * 
     * @note Operation may complete asynchronously on some platforms
     * @note Write operations may be cached - use _timer_tick() for flush
     * @warning No bounds checking performed - caller must validate parameters
     * 
     * @code{.cpp}
     * // Write parameter data with checksum
     * struct param_data data = {0xABCD, 42.0f, 0x1234};
     * storage->write_block(PARAM_OFFSET, &data, sizeof(data));
     * // Data will be persistent across power cycles
     * @endcode
     */
    virtual void write_block(uint16_t dst, const void* src, size_t n) = 0;
    
    /**
     * @brief Background timer tick for maintenance operations
     * 
     * @details Called periodically by the scheduler to perform background
     *          maintenance operations including:
     *          - Flushing cached write operations to storage
     *          - Wear leveling management
     *          - Error detection and recovery
     *          - Storage health monitoring
     *          - Garbage collection for flash-based storage
     * 
     * @note Default implementation is a no-op - override as needed
     * @note Called at approximately 50Hz by the main scheduler
     * @note Should complete quickly to avoid impacting real-time performance
     * 
     * @code{.cpp}
     * // Example implementation with write cache flush
     * void MyStorage::_timer_tick(void) {
     *     if (pending_writes > 0) {
     *         flush_write_cache();
     *     }
     *     update_wear_leveling();
     * }
     * @endcode
     */
    virtual void _timer_tick(void) {};
    
    /**
     * @brief Check storage subsystem health status
     * 
     * @details Returns the current operational status of the storage
     *          subsystem. Health checks may include:
     *          - Hardware interface communication
     *          - Storage medium integrity
     *          - Wear leveling status
     *          - Error rate monitoring
     *          - Available storage capacity
     * 
     * @return true if storage is operational, false if degraded/failed
     * 
     * @note Default implementation returns true - override for real health checks
     * @note Called by system health monitoring for status reporting
     * @note Should complete quickly to avoid impacting system performance
     * 
     * @code{.cpp}
     * // Check storage before critical operations
     * if (!storage->healthy()) {
     *     // Attempt recovery or switch to backup storage
     *     handle_storage_failure();
     * }
     * @endcode
     */
    virtual bool healthy(void) { return true; }
    
    /**
     * @brief Get direct storage memory pointer (advanced use)
     * 
     * @details Attempts to provide direct memory access to the storage
     *          area for high-performance operations. This is only supported
     *          on platforms where storage is memory-mapped (e.g., SITL).
     *          Most embedded platforms will return false.
     * 
     * @param[out] ptr Reference to pointer that will be set to storage base
     * @param[out] size Reference to size_t that will be set to storage size
     * 
     * @return true if direct access available, false if not supported
     * 
     * @pre ptr and size references must be valid
     * @post If true returned: ptr points to writable storage, size = HAL_STORAGE_SIZE
     * @post If false returned: ptr and size values are undefined
     * 
     * @note Only use for performance-critical code with careful bounds checking
     * @warning Direct memory access bypasses safety checks and abstraction
     * @warning Changes through direct pointer may not trigger wear leveling
     * 
     * @code{.cpp}
     * // High-performance bulk operations (use with caution)
     * void* storage_ptr;
     * size_t storage_size;
     * if (storage->get_storage_ptr(storage_ptr, storage_size)) {
     *     // Direct memory access available
     *     memcpy(storage_ptr + offset, data, length);
     * } else {
     *     // Fall back to block operations
     *     storage->write_block(offset, data, length);
     * }
     * @endcode
     */
    virtual bool get_storage_ptr(void *&ptr, size_t &size) { return false; }
};
```

## Platform-Specific Storage Sizes

The storage size varies by platform and is defined by the `HAL_STORAGE_SIZE` constant:

| Platform | Storage Size | Storage Medium | Notes |
|----------|-------------|----------------|-------|
| **ChibiOS** | Board-dependent | FRAM/Flash/EEPROM | Typically 16-32KB, hardware-specific |
| **Linux** | 16,384 bytes (16KB) | File-based | Stored in `/var/lib/ardupilot/` directory |
| **SITL** | Configurable | File simulation | Default configurable, typically 16KB |
| **ESP32** | 16,384 bytes (16KB) | NVS partition | Non-volatile storage in Flash |
| **QURT** | 32,768 bytes (32KB) | Platform storage | Qualcomm QURT platform |
| **Empty** | 16,384 bytes (16KB) | Placeholder | Minimal/test configuration |

## Usage Patterns

### Parameter Storage Integration

The Storage interface is primarily used by the `AP_Param` system for persistent parameter storage:

```cpp
// Parameter system integration example
class ParameterManager {
    AP_HAL::Storage* storage;
    
public:
    bool save_parameter(uint16_t offset, float value) {
        // Validate offset bounds
        if (offset + sizeof(value) > HAL_STORAGE_SIZE) {
            return false;
        }
        
        // Write parameter with metadata
        struct param_entry entry = {
            .magic = PARAM_MAGIC,
            .value = value,
            .checksum = calculate_checksum(value)
        };
        
        storage->write_block(offset, &entry, sizeof(entry));
        return true;
    }
    
    bool load_parameter(uint16_t offset, float& value) {
        struct param_entry entry;
        storage->read_block(&entry, offset, sizeof(entry));
        
        // Validate parameter integrity
        if (entry.magic != PARAM_MAGIC || 
            entry.checksum != calculate_checksum(entry.value)) {
            return false;
        }
        
        value = entry.value;
        return true;
    }
};
```

### Mission Data Persistence

Storage can be used for mission waypoints and other structured data:

```cpp
// Mission storage example
class MissionStorage {
    static const uint16_t MISSION_BASE_OFFSET = 1024;
    static const uint16_t MAX_WAYPOINTS = 100;
    
public:
    bool store_waypoint(uint8_t index, const Waypoint& wp) {
        if (index >= MAX_WAYPOINTS) return false;
        
        uint16_t offset = MISSION_BASE_OFFSET + (index * sizeof(Waypoint));
        if (offset + sizeof(Waypoint) > HAL_STORAGE_SIZE) return false;
        
        storage->write_block(offset, &wp, sizeof(Waypoint));
        return storage->healthy();
    }
    
    bool load_waypoint(uint8_t index, Waypoint& wp) {
        if (index >= MAX_WAYPOINTS) return false;
        
        uint16_t offset = MISSION_BASE_OFFSET + (index * sizeof(Waypoint));
        storage->read_block(&wp, offset, sizeof(Waypoint));
        
        return validate_waypoint(wp);
    }
};
```

### Storage Health Monitoring

Implement robust error handling and health monitoring:

```cpp
// Storage health monitoring
class StorageMonitor {
    uint32_t error_count = 0;
    uint32_t last_health_check = 0;
    
public:
    void periodic_check() {
        uint32_t now = AP_HAL::millis();
        
        // Check health every 5 seconds
        if (now - last_health_check > 5000) {
            if (!storage->healthy()) {
                error_count++;
                
                if (error_count > 3) {
                    // Storage failing - trigger recovery
                    attempt_storage_recovery();
                }
            } else {
                error_count = 0;  // Reset on successful check
            }
            
            last_health_check = now;
        }
    }
    
private:
    void attempt_storage_recovery() {
        // Reinitialize storage
        storage->init();
        
        // Verify basic functionality
        uint8_t test_data = 0xAA;
        uint16_t test_offset = HAL_STORAGE_SIZE - 1;
        
        storage->write_block(test_offset, &test_data, 1);
        
        uint8_t read_data = 0;
        storage->read_block(&read_data, test_offset, 1);
        
        if (read_data != test_data) {
            // Storage hardware failure
            hal.console->printf("STORAGE: Hardware failure detected\n");
        }
    }
};
```

## Data Persistence Patterns

### Atomic Parameter Updates

For critical parameters requiring atomic updates:

```cpp
// Atomic parameter update pattern
class AtomicParameterUpdate {
    struct param_block {
        uint32_t magic;
        uint32_t version;
        uint8_t data[508];  // Align to 512 bytes
        uint32_t checksum;
    };
    
    static const uint32_t PARAM_MAGIC = 0x41504152;  // "APAR"
    static const uint16_t PRIMARY_BLOCK = 0;
    static const uint16_t BACKUP_BLOCK = 512;
    
public:
    bool update_parameters(const void* param_data, size_t size) {
        if (size > sizeof(param_block::data)) return false;
        
        // Read current version
        param_block primary;
        storage->read_block(&primary, PRIMARY_BLOCK, sizeof(primary));
        
        // Prepare new block
        param_block new_block = {0};
        new_block.magic = PARAM_MAGIC;
        new_block.version = primary.version + 1;
        memcpy(new_block.data, param_data, size);
        new_block.checksum = calculate_checksum(&new_block, 
                                               sizeof(new_block) - sizeof(uint32_t));
        
        // Write to backup location first
        storage->write_block(BACKUP_BLOCK, &new_block, sizeof(new_block));
        
        // Verify backup write
        param_block verify;
        storage->read_block(&verify, BACKUP_BLOCK, sizeof(verify));
        if (memcmp(&new_block, &verify, sizeof(new_block)) != 0) {
            return false;  // Backup write failed
        }
        
        // Atomic switch: copy backup to primary
        storage->write_block(PRIMARY_BLOCK, &new_block, sizeof(new_block));
        
        return true;
    }
};
```

### Wear Leveling Considerations

For flash-based storage with limited write cycles:

```cpp
// Wear leveling helper
class WearLevelingStorage {
    static const uint16_t BLOCK_SIZE = 512;
    static const uint8_t NUM_BLOCKS = HAL_STORAGE_SIZE / BLOCK_SIZE;
    
    uint8_t current_block = 0;
    uint32_t write_count[NUM_BLOCKS] = {0};
    
public:
    uint16_t allocate_block() {
        // Find block with lowest write count
        uint8_t best_block = 0;
        uint32_t min_writes = write_count[0];
        
        for (uint8_t i = 1; i < NUM_BLOCKS; i++) {
            if (write_count[i] < min_writes) {
                min_writes = write_count[i];
                best_block = i;
            }
        }
        
        write_count[best_block]++;
        return best_block * BLOCK_SIZE;
    }
    
    void write_with_wear_leveling(uint16_t logical_addr, const void* data, size_t size) {
        uint16_t physical_addr = allocate_block();
        
        // Write block header with logical address mapping
        struct block_header {
            uint16_t logical_addr;
            uint16_t data_size;
            uint32_t timestamp;
        } header = {logical_addr, (uint16_t)size, AP_HAL::millis()};
        
        storage->write_block(physical_addr, &header, sizeof(header));
        storage->write_block(physical_addr + sizeof(header), data, size);
    }
};
```

## Error Handling and Recovery

### Corruption Detection

Implement checksum validation for critical data:

```cpp
// Data integrity validation
class IntegrityChecker {
public:
    static uint32_t calculate_crc32(const void* data, size_t size) {
        const uint8_t* bytes = (const uint8_t*)data;
        uint32_t crc = 0xFFFFFFFF;
        
        for (size_t i = 0; i < size; i++) {
            crc ^= bytes[i];
            for (uint8_t bit = 0; bit < 8; bit++) {
                if (crc & 1) {
                    crc = (crc >> 1) ^ 0xEDB88320;
                } else {
                    crc >>= 1;
                }
            }
        }
        
        return ~crc;
    }
    
    static bool validate_storage_block(uint16_t offset, size_t size) {
        // Read data and stored checksum
        uint8_t* buffer = new uint8_t[size + sizeof(uint32_t)];
        storage->read_block(buffer, offset, size + sizeof(uint32_t));
        
        uint32_t stored_crc = *(uint32_t*)(buffer + size);
        uint32_t calculated_crc = calculate_crc32(buffer, size);
        
        delete[] buffer;
        return stored_crc == calculated_crc;
    }
};
```

## Integration Examples

### AP_Param Integration

The Storage interface seamlessly integrates with ArduPilot's parameter system:

```cpp
// Example from AP_Param system
void AP_Param::save_to_storage() {
    // Calculate storage requirements
    uint16_t total_size = calculate_param_storage_size();
    
    if (total_size > HAL_STORAGE_SIZE) {
        hal.console->printf("PARAM: Storage overflow - %u bytes needed, %u available\n",
                           total_size, HAL_STORAGE_SIZE);
        return;
    }
    
    // Save parameter header
    struct param_header header = {
        .magic = AP_PARAM_MAGIC,
        .version = AP_PARAM_VERSION,
        .total_params = count_parameters(),
        .checksum = 0  // Calculated below
    };
    
    header.checksum = calculate_header_checksum(&header);
    hal.storage->write_block(0, &header, sizeof(header));
    
    // Save each parameter with metadata
    uint16_t offset = sizeof(header);
    for (auto& param : parameter_list) {
        struct param_entry entry = {
            .key = param.key,
            .type = param.type,
            .flags = param.flags
        };
        
        memcpy(entry.data, param.value_ptr, param.size);
        entry.checksum = calculate_param_checksum(&entry);
        
        hal.storage->write_block(offset, &entry, sizeof(entry));
        offset += sizeof(entry);
    }
    
    hal.console->printf("PARAM: Saved %u parameters to storage\n", 
                       count_parameters());
}
```

## Performance Considerations

### Block Alignment

For optimal performance, align operations to platform-specific boundaries:

```cpp
// Optimized block operations
class OptimizedStorage {
    static const uint8_t ALIGNMENT = 16;  // Platform-specific alignment
    
public:
    void aligned_write(uint16_t offset, const void* data, size_t size) {
        // Ensure offset is aligned
        uint16_t aligned_offset = (offset + ALIGNMENT - 1) & ~(ALIGNMENT - 1);
        
        if (aligned_offset != offset) {
            // Handle unaligned write with read-modify-write
            uint8_t buffer[ALIGNMENT];
            storage->read_block(buffer, aligned_offset, ALIGNMENT);
            
            size_t copy_offset = offset - aligned_offset;
            size_t copy_size = min(size, ALIGNMENT - copy_offset);
            
            memcpy(buffer + copy_offset, data, copy_size);
            storage->write_block(aligned_offset, buffer, ALIGNMENT);
        } else {
            // Direct aligned write
            storage->write_block(offset, data, size);
        }
    }
};
```

### Background Operations

Utilize timer ticks for deferred operations:

```cpp
// Background storage management
class BackgroundStorage {
    struct pending_write {
        uint16_t offset;
        uint8_t data[32];
        uint8_t size;
        bool valid;
    };
    
    static const uint8_t MAX_PENDING = 8;
    pending_write pending_writes[MAX_PENDING];
    uint8_t write_index = 0;
    
public:
    void queue_write(uint16_t offset, const void* data, size_t size) {
        if (size > sizeof(pending_write::data)) {
            // Immediate write for large blocks
            storage->write_block(offset, data, size);
            return;
        }
        
        // Queue for background processing
        pending_write& pw = pending_writes[write_index];
        pw.offset = offset;
        pw.size = size;
        memcpy(pw.data, data, size);
        pw.valid = true;
        
        write_index = (write_index + 1) % MAX_PENDING;
    }
    
    void timer_tick() override {
        // Process one pending write per tick
        for (uint8_t i = 0; i < MAX_PENDING; i++) {
            pending_write& pw = pending_writes[i];
            if (pw.valid) {
                storage->write_block(pw.offset, pw.data, pw.size);
                pw.valid = false;
                break;  // Only one per tick to avoid timing issues
            }
        }
    }
};
```

## Best Practices

### Parameter Storage Guidelines

1. **Always validate bounds**: Check that offset + size ≤ HAL_STORAGE_SIZE
2. **Use checksums**: Implement data integrity validation for critical parameters
3. **Handle corruption gracefully**: Provide fallback to defaults when storage is corrupted
4. **Minimize write operations**: Batch updates and avoid unnecessary writes
5. **Test power-loss scenarios**: Ensure recovery from unexpected power loss

### Storage Layout Design

```cpp
// Recommended storage layout
namespace StorageLayout {
    // Reserve space for different subsystems
    static const uint16_t PARAM_BASE      = 0;      // Parameters: 0-8191
    static const uint16_t PARAM_SIZE      = 8192;
    
    static const uint16_t MISSION_BASE    = 8192;   // Mission: 8192-12287
    static const uint16_t MISSION_SIZE    = 4096;
    
    static const uint16_t FENCE_BASE      = 12288;  // Geofence: 12288-14335
    static const uint16_t FENCE_SIZE      = 2048;
    
    static const uint16_t RALLY_BASE      = 14336;  // Rally points: 14336-16383
    static const uint16_t RALLY_SIZE      = 2048;
    
    // Compile-time validation
    static_assert(RALLY_BASE + RALLY_SIZE <= HAL_STORAGE_SIZE, 
                  "Storage layout exceeds available space");
}
```

## See Also

- `AP_Param` - Parameter management system using Storage interface
- `StorageManager` - Storage allocation and management
- `AP_HAL::HAL` - Main HAL interface containing storage instance
- Platform-specific implementations in `libraries/AP_HAL_*/`

## References

- **Source Files**: `libraries/AP_HAL/Storage.h`, `libraries/AP_HAL/Storage.cpp`
- **Board Configurations**: `libraries/AP_HAL/board/*.h` - Platform-specific storage sizes
- **Implementation Examples**: `libraries/AP_HAL_*/Storage.*` - Platform-specific implementations
- **Usage Examples**: `libraries/AP_Param/` - Primary consumer of Storage interface