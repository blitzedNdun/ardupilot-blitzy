# StorageManager Integration Guide

## Overview

This guide provides comprehensive instructions for integrating ArduPilot's StorageManager subsystem into new modules and applications. The StorageManager provides a unified interface for persistent storage across diverse flight controller hardware platforms, handling memory layout management, wear leveling, and backward compatibility automatically.

**Source Reference**: `libraries/StorageManager/StorageManager.h`, `libraries/StorageManager/StorageManager.cpp`

## Architecture Overview

### Storage System Design

The StorageManager implements a **static memory layout approach** where storage areas are allocated at compile-time based on hardware capabilities and vehicle type. This design ensures deterministic memory usage and backward compatibility across firmware versions.

```mermaid
graph TB
    subgraph "StorageManager Architecture"
        subgraph "Application Layer"
            A1[Parameter Manager<br/>AP_Param]
            A2[Mission Manager<br/>AP_Mission]
            A3[Fence Manager<br/>AP_Fence]
            A4[Rally Manager<br/>AP_Rally]
        end
        
        subgraph "StorageAccess Interface"
            B1[StorageAccess Objects<br/>Per Storage Type]
            B2[Block I/O Operations<br/>read_block/write_block]
            B3[Typed Helper Methods<br/>read_uint32/write_float]
            B4[Area Management<br/>copy_area/size]
        end
        
        subgraph "StorageManager Core"
            C1[Static Layout Array<br/>Compile-time Configuration]
            C2[Storage Type Mapping<br/>Logical to Physical]
            C3[Multi-Area Spanning<br/>Transparent Boundaries]
            C4[Hardware Abstraction<br/>HAL Storage Interface]
        end
        
        subgraph "Physical Storage"
            D1[Internal Flash<br/>EEPROM/DataFlash]
            D2[External Storage<br/>SPI Flash/I2C EEPROM]
            D3[SD Card Support<br/>File-backed Storage]
        end
    end
    
    A1 --> B1
    A2 --> B1
    A3 --> B1
    A4 --> B1
    
    B1 --> B2
    B2 --> B3
    B3 --> B4
    
    B1 --> C1
    C1 --> C2
    C2 --> C3
    C3 --> C4
    
    C4 --> D1
    C4 --> D2
    C4 --> D3
```

### Storage Types and Allocation

| Storage Type | Purpose | Typical Size | Consuming Modules |
|-------------|---------|--------------|------------------|
| **StorageParam** | System parameters and configuration | 1280-7168 bytes | AP_Param |
| **StorageMission** | Mission waypoints and commands | 2132-9842 bytes | AP_Mission |
| **StorageRally** | Rally point coordinates | 90-300 bytes | AP_Rally |
| **StorageFence** | Geofence boundary definitions | 48-256 bytes | AP_Fence |
| **StorageKeys** | Encryption keys and certificates | 64 bytes | Security subsystem |
| **StorageBindInfo** | RC binding information | 56 bytes | RC protocols |
| **StorageCANDNA** | CAN device network addresses | 1024 bytes | DroneCAN/UAVCAN |
| **StorageParamBak** | Parameter backup region | 5262 bytes | AP_Param backup |

## Integration Patterns

### 1. Basic StorageAccess Construction

#### Simple Storage Access Pattern

```cpp
#include <StorageManager/StorageManager.h>

class MyModule {
private:
    // StorageAccess object for module-specific data
    StorageAccess storage_access;
    
public:
    MyModule() : storage_access(StorageManager::StorageParam) {
        // Constructor automatically calculates total available storage
        // No additional initialization required
    }
    
    bool save_configuration() {
        // Write configuration data using type-safe methods
        storage_access.write_uint32(0, my_config.version);
        storage_access.write_float(4, my_config.calibration_factor);
        storage_access.write_byte(8, my_config.flags);
        
        return true; // StorageAccess methods handle error conditions internally
    }
    
    bool load_configuration() {
        // Read configuration with automatic type conversion
        my_config.version = storage_access.read_uint32(0);
        my_config.calibration_factor = storage_access.read_float(4);
        my_config.flags = storage_access.read_byte(8);
        
        return true;
    }
};
```

**Source**: Based on implementation patterns in `libraries/StorageManager/StorageManager.cpp:119-133`

#### Advanced Block I/O Pattern

```cpp
#include <StorageManager/StorageManager.h>

class AdvancedStorageModule {
private:
    StorageAccess mission_storage;
    
    struct ComplexData {
        uint32_t timestamp;
        float coordinates[3];
        uint16_t flags;
        uint8_t checksum;
    } __attribute__((packed));
    
public:
    AdvancedStorageModule() : mission_storage(StorageManager::StorageMission) {}
    
    bool save_complex_data(uint16_t index, const ComplexData& data) {
        const uint16_t offset = index * sizeof(ComplexData);
        
        // Verify storage bounds before writing
        if (offset + sizeof(ComplexData) > mission_storage.size()) {
            return false;
        }
        
        // Use block I/O for structured data
        return mission_storage.write_block(offset, &data, sizeof(ComplexData));
    }
    
    bool load_complex_data(uint16_t index, ComplexData& data) {
        const uint16_t offset = index * sizeof(ComplexData);
        
        if (offset + sizeof(ComplexData) > mission_storage.size()) {
            return false;
        }
        
        return mission_storage.read_block(&data, offset, sizeof(ComplexData));
    }
    
    uint16_t get_max_entries() const {
        return mission_storage.size() / sizeof(ComplexData);
    }
};
```

**Source**: Based on block I/O implementation in `libraries/StorageManager/StorageManager.cpp:139-245`

### 2. Parameter System Integration

#### AP_Param Integration Pattern

```cpp
#include <AP_Param/AP_Param.h>
#include <StorageManager/StorageManager.h>

class ParameterizedModule {
public:
    // Define parameters using AP_Param system
    AP_Float calibration_factor;
    AP_Int32 operation_mode;
    AP_Int8  enable_feature;
    
    // Parameter table for automatic loading/saving
    static const struct AP_Param::GroupInfo var_info[];
    
private:
    // Additional non-parameter storage for runtime data
    StorageAccess runtime_storage;
    
public:
    ParameterizedModule() : runtime_storage(StorageManager::StorageKeys) {
        // AP_Param handles parameter storage automatically
        // Use separate StorageAccess for non-parameter data
    }
    
    void load_parameters() {
        // Parameters are loaded automatically by AP_Param system
        // Additional runtime data loaded manually
        
        uint32_t runtime_flags = runtime_storage.read_uint32(0);
        apply_runtime_configuration(runtime_flags);
    }
    
    void save_runtime_state() {
        // Save non-parameter runtime state
        uint32_t state = generate_runtime_state();
        runtime_storage.write_uint32(0, state);
        
        // Parameters are saved automatically by AP_Param
    }
};

// Parameter definition (in .cpp file)
const struct AP_Param::GroupInfo ParameterizedModule::var_info[] = {
    AP_GROUPINFO("CAL_FACTOR", 1, ParameterizedModule, calibration_factor, 1.0f),
    AP_GROUPINFO("OP_MODE",    2, ParameterizedModule, operation_mode, 0),
    AP_GROUPINFO("ENABLE",     3, ParameterizedModule, enable_feature, 1),
    AP_GROUPEND
};
```

**Integration Note**: The AP_Param system uses `StorageParam` type automatically. Use separate StorageAccess objects for module-specific data that shouldn't be exposed as parameters.

### 3. Mission Management Integration

#### Mission Data Storage Pattern

```cpp
#include <StorageManager/StorageManager.h>
#include <AP_Mission/AP_Mission_Command.h>

class MissionExtension {
private:
    StorageAccess mission_storage;
    static constexpr uint16_t HEADER_SIZE = 16;
    static constexpr uint16_t MAX_CUSTOM_COMMANDS = 100;
    
    struct MissionHeader {
        uint32_t magic_number;
        uint16_t version;
        uint16_t command_count;
        uint32_t checksum;
        uint32_t reserved[1];
    } __attribute__((packed));
    
public:
    MissionExtension() : mission_storage(StorageManager::StorageMission) {}
    
    bool initialize() {
        // Check if storage has been initialized
        MissionHeader header;
        if (!mission_storage.read_block(&header, 0, sizeof(MissionHeader))) {
            return false;
        }
        
        if (header.magic_number != 0x4D495353) { // "MISS"
            // Initialize storage with default header
            return format_storage();
        }
        
        return validate_header(header);
    }
    
    bool save_custom_command(uint16_t index, const AP_Mission::Mission_Command& cmd) {
        if (index >= MAX_CUSTOM_COMMANDS) {
            return false;
        }
        
        const uint16_t offset = HEADER_SIZE + (index * sizeof(AP_Mission::Mission_Command));
        
        if (offset + sizeof(AP_Mission::Mission_Command) > mission_storage.size()) {
            return false;
        }
        
        return mission_storage.write_block(offset, &cmd, sizeof(AP_Mission::Mission_Command));
    }
    
    bool load_custom_command(uint16_t index, AP_Mission::Mission_Command& cmd) {
        if (index >= MAX_CUSTOM_COMMANDS) {
            return false;
        }
        
        const uint16_t offset = HEADER_SIZE + (index * sizeof(AP_Mission::Mission_Command));
        return mission_storage.read_block(&cmd, offset, sizeof(AP_Mission::Mission_Command));
    }
    
private:
    bool format_storage() {
        MissionHeader header = {
            .magic_number = 0x4D495353,
            .version = 1,
            .command_count = 0,
            .checksum = 0,
            .reserved = {0}
        };
        
        header.checksum = calculate_checksum(header);
        return mission_storage.write_block(0, &header, sizeof(MissionHeader));
    }
    
    uint32_t calculate_checksum(const MissionHeader& header) {
        // Implement checksum algorithm
        return 0xDEADBEEF; // Placeholder
    }
    
    bool validate_header(const MissionHeader& header) {
        return header.version <= 1 && 
               header.command_count <= MAX_CUSTOM_COMMANDS &&
               header.checksum == calculate_checksum(header);
    }
};
```

**Source**: Based on mission storage patterns observed in `libraries/StorageManager/StorageManager.cpp:321-338`

### 4. Storage Area Copying and Backup

#### Data Backup Pattern

```cpp
#include <StorageManager/StorageManager.h>

class StorageBackupManager {
private:
    StorageAccess primary_storage;
    StorageAccess backup_storage;
    
public:
    StorageBackupManager() : 
        primary_storage(StorageManager::StorageParam),
        backup_storage(StorageManager::StorageParamBak) {}
    
    bool create_backup() {
        // Use built-in copy_area for efficient data transfer
        bool result = backup_storage.copy_area(primary_storage);
        
        if (result) {
            // Add backup timestamp
            uint32_t timestamp = AP_HAL::millis();
            backup_storage.write_uint32(backup_storage.size() - 4, timestamp);
        }
        
        return result;
    }
    
    bool restore_from_backup() {
        // Verify backup integrity before restoration
        if (!verify_backup_integrity()) {
            return false;
        }
        
        return primary_storage.copy_area(backup_storage);
    }
    
    bool verify_backup_integrity() {
        // Check backup timestamp is recent (within 30 days)
        uint32_t backup_timestamp = backup_storage.read_uint32(backup_storage.size() - 4);
        uint32_t current_time = AP_HAL::millis();
        
        const uint32_t THIRTY_DAYS_MS = 30 * 24 * 60 * 60 * 1000UL;
        
        return (current_time - backup_timestamp) < THIRTY_DAYS_MS;
    }
    
    void get_storage_info(uint16_t& primary_size, uint16_t& backup_size) {
        primary_size = primary_storage.size();
        backup_size = backup_storage.size();
    }
};
```

**Source**: Based on `copy_area` implementation in `libraries/StorageManager/StorageManager.cpp:321-338`

## HAL Dependencies and Requirements

### Required Headers and Dependencies

```cpp
// Essential headers for StorageManager integration
#include <AP_HAL/AP_HAL.h>                    // HAL singleton and basic types
#include <StorageManager/StorageManager.h>    // StorageManager and StorageAccess classes

// Optional headers for enhanced functionality
#include <AP_BoardConfig/AP_BoardConfig.h>    // Hardware configuration checks
#include <AP_Math/AP_Math.h>                  // Mathematical utilities (MIN, MAX)
#include <AP_Filesystem/AP_Filesystem.h>      // SD card support (if AP_SDCARD_STORAGE_ENABLED)
```

### HAL Interface Requirements

The StorageManager depends on the following HAL interfaces:

| HAL Interface | Purpose | Required Methods |
|--------------|---------|------------------|
| `hal.storage` | Raw flash storage access | `read_block()`, `write_block()`, `erase()` |
| `hal.scheduler` | SD card flush scheduling | `register_io_process()` |
| `AP_HAL::millis()` | Timing for SD card operations | Static timing function |

### Hardware Abstraction Considerations

```cpp
class HardwareAwareStorageModule {
private:
    StorageAccess storage;
    
public:
    HardwareAwareStorageModule() : storage(StorageManager::StorageParam) {
        // Storage size varies by hardware platform
        configure_for_hardware();
    }
    
private:
    void configure_for_hardware() {
        uint16_t available_storage = storage.size();
        
        // Adapt behavior based on available storage
        if (available_storage >= 8192) {
            // Full-featured configuration for high-capacity boards
            enable_extended_logging();
            set_large_cache_size();
        } else if (available_storage >= 4096) {
            // Standard configuration for medium-capacity boards
            enable_basic_logging();
            set_medium_cache_size();
        } else {
            // Minimal configuration for low-capacity boards
            disable_logging();
            set_small_cache_size();
        }
        
        // Check for SD card storage support
#if AP_SDCARD_STORAGE_ENABLED
        if (try_attach_sd_storage()) {
            // Extended storage available via SD card
            enable_extended_features();
        }
#endif
    }
    
#if AP_SDCARD_STORAGE_ENABLED
    bool try_attach_sd_storage() {
        // Attempt to attach SD card storage for extended capacity
        return storage.attach_file("/APM/storage_extension.dat", 32); // 32KB file
    }
#endif
    
    void enable_extended_logging() { /* Implementation */ }
    void enable_basic_logging() { /* Implementation */ }
    void disable_logging() { /* Implementation */ }
    void set_large_cache_size() { /* Implementation */ }
    void set_medium_cache_size() { /* Implementation */ }
    void set_small_cache_size() { /* Implementation */ }
    void enable_extended_features() { /* Implementation */ }
};
```

**Source**: Based on SD card support in `libraries/StorageManager/StorageManager.cpp:340-400`

## Build System Integration

### CMakeLists.txt Integration

```cmake
# Add StorageManager dependency to your module
set(SOURCES
    MyModule.cpp
    MyModule.h
)

# StorageManager dependency
target_link_libraries(MyModule
    PUBLIC
        AP_HAL
        StorageManager
)

# Optional dependencies for enhanced functionality
if(AP_SDCARD_STORAGE_ENABLED)
    target_link_libraries(MyModule
        PUBLIC
            AP_Filesystem
    )
endif()

# Compiler definitions for storage configuration
target_compile_definitions(MyModule
    PRIVATE
        $<$<BOOL:${AP_SDCARD_STORAGE_ENABLED}>:AP_SDCARD_STORAGE_ENABLED=1>
)
```

### waf Build Configuration

```python
# In libraries/MyModule/wscript
def build(bld):
    bld.ap_stlib(
        name='MyModule',
        ap_vehicle_project='copter',
        ap_libraries=[
            'AP_HAL',
            'StorageManager',
            'AP_Math',          # For mathematical utilities
            'AP_BoardConfig',   # For hardware configuration
        ],
        source=[
            'MyModule.cpp',
        ]
    )
```

### Conditional Compilation Patterns

```cpp
// Use preprocessor directives for optional features
#include <StorageManager/StorageManager.h>

class ConditionalStorageModule {
private:
    StorageAccess storage;
    
#if AP_SDCARD_STORAGE_ENABLED
    bool sd_storage_attached;
#endif

public:
    ConditionalStorageModule() : storage(StorageManager::StorageMission) {
#if AP_SDCARD_STORAGE_ENABLED
        sd_storage_attached = false;
#endif
    }
    
    bool initialize() {
        // Basic storage always available
        if (!basic_storage_init()) {
            return false;
        }
        
#if AP_SDCARD_STORAGE_ENABLED
        // Try to attach SD card storage if enabled
        sd_storage_attached = storage.attach_file("/APM/mission_data.bin", 64);
        if (sd_storage_attached) {
            return extended_storage_init();
        }
#endif
        
        return true;
    }
    
    uint16_t get_capacity() const {
#if AP_SDCARD_STORAGE_ENABLED
        if (sd_storage_attached) {
            return storage.size(); // SD card size
        }
#endif
        return calculate_flash_capacity();
    }
    
private:
    bool basic_storage_init() { /* Flash storage initialization */ return true; }
    
#if AP_SDCARD_STORAGE_ENABLED
    bool extended_storage_init() { /* SD card storage initialization */ return true; }
#endif
    
    uint16_t calculate_flash_capacity() const {
        // Calculate available flash storage
        return storage.size();
    }
};
```

## Error Handling and Safety Considerations

### Storage Failure Detection

```cpp
#include <StorageManager/StorageManager.h>
#include <GCS_MAVLink/GCS.h>

class SafeStorageModule {
private:
    StorageAccess storage;
    uint32_t last_error_time;
    uint16_t error_count;
    
public:
    SafeStorageModule() : 
        storage(StorageManager::StorageParam),
        last_error_time(0),
        error_count(0) {}
    
    bool write_with_verification(uint16_t offset, const void* data, size_t length) {
        // Attempt write operation
        if (!storage.write_block(offset, data, length)) {
            handle_write_error("Write operation failed");
            return false;
        }
        
        // Verify written data
        uint8_t verify_buffer[length];
        if (!storage.read_block(verify_buffer, offset, length)) {
            handle_write_error("Verification read failed");
            return false;
        }
        
        if (memcmp(data, verify_buffer, length) != 0) {
            handle_write_error("Data verification failed");
            return false;
        }
        
        // Reset error count on successful operation
        error_count = 0;
        return true;
    }
    
    bool read_with_retry(void* data, uint16_t offset, size_t length, uint8_t max_retries = 3) {
        for (uint8_t attempt = 0; attempt < max_retries; attempt++) {
            if (storage.read_block(data, offset, length)) {
                return true;
            }
            
            // Brief delay before retry
            hal.scheduler->delay_microseconds(100);
        }
        
        handle_read_error("Read operation failed after retries");
        return false;
    }
    
    void check_storage_health() {
        // Check for persistent storage failures
        if (StorageManager::storage_failed()) {
            uint32_t now = AP_HAL::millis();
            
            if (now - last_error_time > 5000) { // Report every 5 seconds
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Storage system failure detected");
                last_error_time = now;
            }
            
            // Take corrective action for persistent failures
            if (error_count > 10) {
                initiate_emergency_mode();
            }
        }
    }
    
private:
    void handle_write_error(const char* message) {
        error_count++;
        last_error_time = AP_HAL::millis();
        
        // Log error for debugging
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Storage write error: %s", message);
        
        // Consider storage health check
        check_storage_health();
    }
    
    void handle_read_error(const char* message) {
        error_count++;
        last_error_time = AP_HAL::millis();
        
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Storage read error: %s", message);
        check_storage_health();
    }
    
    void initiate_emergency_mode() {
        // Disable non-critical storage operations
        // Switch to read-only mode
        // Notify ground control station
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Storage emergency mode activated");
    }
};
```

**Source**: Based on error handling in `libraries/StorageManager/StorageManager.cpp:439-448`

## Testing Strategies and Validation

### Unit Testing Framework

```cpp
// In tests/test_my_storage_module.cpp
#include <gtest/gtest.h>
#include <StorageManager/StorageManager.h>
#include "MyStorageModule.h"

class MyStorageModuleTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize storage for testing
        StorageManager::erase(); // Clean slate for each test
        module = new MyStorageModule();
    }
    
    void TearDown() override {
        delete module;
        module = nullptr;
    }
    
    MyStorageModule* module;
};

TEST_F(MyStorageModuleTest, BasicReadWriteOperations) {
    // Test basic read/write functionality
    const uint32_t test_value = 0xDEADBEEF;
    
    ASSERT_TRUE(module->write_test_value(test_value));
    
    uint32_t read_value;
    ASSERT_TRUE(module->read_test_value(read_value));
    EXPECT_EQ(test_value, read_value);
}

TEST_F(MyStorageModuleTest, BoundaryConditions) {
    // Test storage boundary conditions
    StorageAccess storage(StorageManager::StorageParam);
    uint16_t storage_size = storage.size();
    
    // Test writing at maximum valid offset
    uint8_t test_byte = 0xAA;
    EXPECT_TRUE(storage.write_byte(storage_size - 1, test_byte));
    EXPECT_EQ(test_byte, storage.read_byte(storage_size - 1));
    
    // Test writing beyond storage bounds (should handle gracefully)
    // Note: This tests the module's error handling, not StorageManager internals
    EXPECT_FALSE(module->write_beyond_bounds());
}

TEST_F(MyStorageModuleTest, DataPersistence) {
    // Test data persistence across module recreation
    const float test_calibration = 3.14159f;
    
    module->set_calibration_factor(test_calibration);
    module->save_configuration();
    
    // Recreate module (simulates power cycle)
    delete module;
    module = new MyStorageModule();
    module->load_configuration();
    
    EXPECT_NEAR(test_calibration, module->get_calibration_factor(), 0.00001f);
}

TEST_F(MyStorageModuleTest, StorageCorruption) {
    // Test behavior with corrupted storage
    module->save_valid_configuration();
    
    // Simulate storage corruption
    StorageAccess storage(StorageManager::StorageParam);
    uint8_t corrupt_data[16];
    memset(corrupt_data, 0xFF, sizeof(corrupt_data));
    storage.write_block(0, corrupt_data, sizeof(corrupt_data));
    
    // Module should detect corruption and handle gracefully
    EXPECT_FALSE(module->validate_configuration());
    EXPECT_TRUE(module->restore_default_configuration());
}
```

### Integration Testing with SITL

```cpp
// In Tools/autotest/storage_integration_test.py
class StorageIntegrationTest(AutoTest):
    def test_storage_persistence(self):
        """Test parameter storage across SITL restarts"""
        
        # Set custom parameter values
        self.set_parameter('MY_MODULE_PARAM1', 42.5)
        self.set_parameter('MY_MODULE_PARAM2', 1234)
        
        # Restart SITL to test persistence
        self.stop_SITL()
        self.start_SITL()
        
        # Verify parameters were restored
        param1 = self.get_parameter('MY_MODULE_PARAM1')
        param2 = self.get_parameter('MY_MODULE_PARAM2')
        
        assert abs(param1 - 42.5) < 0.001
        assert param2 == 1234
    
    def test_mission_storage(self):
        """Test mission waypoint storage and retrieval"""
        
        # Upload test mission
        waypoints = [
            (35.3629, -149.1651, 100),  # Home
            (35.3630, -149.1651, 150),  # Waypoint 1
            (35.3631, -149.1651, 200),  # Waypoint 2
        ]
        
        self.upload_mission_from_waypoints(waypoints)
        
        # Download and verify mission
        downloaded_mission = self.download_mission()
        assert len(downloaded_mission) == len(waypoints)
        
        for i, wp in enumerate(waypoints):
            downloaded_wp = downloaded_mission[i]
            assert abs(downloaded_wp.lat - wp[0]) < 0.0001
            assert abs(downloaded_wp.lng - wp[1]) < 0.0001
            assert abs(downloaded_wp.alt - wp[2]) < 1.0
```

### Performance Validation

```cpp
// Performance testing for storage operations
class StoragePerformanceTest : public ::testing::Test {
protected:
    void SetUp() override {
        storage = new StorageAccess(StorageManager::StorageParam);
        start_time = AP_HAL::micros();
    }
    
    void TearDown() override {
        delete storage;
    }
    
    StorageAccess* storage;
    uint64_t start_time;
    
    uint64_t elapsed_micros() {
        return AP_HAL::micros() - start_time;
    }
};

TEST_F(StoragePerformanceTest, SingleByteOperations) {
    const uint16_t num_operations = 1000;
    
    // Measure write performance
    start_time = AP_HAL::micros();
    for (uint16_t i = 0; i < num_operations; i++) {
        storage->write_byte(i % storage->size(), i & 0xFF);
    }
    uint64_t write_time = elapsed_micros();
    
    // Measure read performance
    start_time = AP_HAL::micros();
    for (uint16_t i = 0; i < num_operations; i++) {
        uint8_t value = storage->read_byte(i % storage->size());
        (void)value; // Suppress unused variable warning
    }
    uint64_t read_time = elapsed_micros();
    
    // Performance expectations (adjust based on hardware)
    EXPECT_LT(write_time / num_operations, 1000); // < 1ms per write
    EXPECT_LT(read_time / num_operations, 100);   // < 0.1ms per read
    
    printf("Write performance: %lu us/op\n", (unsigned long)(write_time / num_operations));
    printf("Read performance: %lu us/op\n", (unsigned long)(read_time / num_operations));
}

TEST_F(StoragePerformanceTest, BlockOperations) {
    const uint16_t block_size = 256;
    const uint16_t num_blocks = 10;
    
    uint8_t test_data[block_size];
    memset(test_data, 0xAA, sizeof(test_data));
    
    // Measure block write performance
    start_time = AP_HAL::micros();
    for (uint16_t i = 0; i < num_blocks; i++) {
        uint16_t offset = (i * block_size) % (storage->size() - block_size);
        storage->write_block(offset, test_data, block_size);
    }
    uint64_t write_time = elapsed_micros();
    
    // Measure block read performance
    uint8_t read_buffer[block_size];
    start_time = AP_HAL::micros();
    for (uint16_t i = 0; i < num_blocks; i++) {
        uint16_t offset = (i * block_size) % (storage->size() - block_size);
        storage->read_block(read_buffer, offset, block_size);
    }
    uint64_t read_time = elapsed_micros();
    
    // Performance expectations for block operations
    EXPECT_LT(write_time / num_blocks, 10000); // < 10ms per block write
    EXPECT_LT(read_time / num_blocks, 1000);   // < 1ms per block read
    
    printf("Block write performance: %lu us/block\n", (unsigned long)(write_time / num_blocks));
    printf("Block read performance: %lu us/block\n", (unsigned long)(read_time / num_blocks));
}
```

## Advanced Integration Examples

### Multi-Storage Type Module

```cpp
// Example module using multiple storage types
class ComprehensiveStorageModule {
private:
    StorageAccess param_storage;    // For configuration parameters
    StorageAccess mission_storage;  // For mission-specific data
    StorageAccess key_storage;      // For security keys
    
    struct ModuleConfig {
        uint32_t version;
        float calibration_values[4];
        uint16_t operation_flags;
        uint8_t checksum;
    } __attribute__((packed));
    
    struct SecurityKeys {
        uint8_t encryption_key[32];
        uint8_t signing_key[32];
    } __attribute__((packed));
    
public:
    ComprehensiveStorageModule() :
        param_storage(StorageManager::StorageParam),
        mission_storage(StorageManager::StorageMission),
        key_storage(StorageManager::StorageKeys) {}
    
    bool initialize() {
        return load_configuration() && 
               load_mission_data() && 
               load_security_keys();
    }
    
    bool load_configuration() {
        ModuleConfig config;
        if (!param_storage.read_block(&config, 0, sizeof(ModuleConfig))) {
            return create_default_configuration();
        }
        
        if (!validate_configuration(config)) {
            return create_default_configuration();
        }
        
        apply_configuration(config);
        return true;
    }
    
    bool save_configuration() {
        ModuleConfig config = generate_current_configuration();
        config.checksum = calculate_checksum(config);
        
        return param_storage.write_block(0, &config, sizeof(ModuleConfig));
    }
    
    bool load_security_keys() {
        SecurityKeys keys;
        if (!key_storage.read_block(&keys, 0, sizeof(SecurityKeys))) {
            return generate_default_keys(keys);
        }
        
        install_security_keys(keys);
        return true;
    }
    
    // Mission data management
    bool save_mission_waypoint(uint16_t index, const waypoint_t& wp) {
        const uint16_t offset = index * sizeof(waypoint_t);
        if (offset + sizeof(waypoint_t) > mission_storage.size()) {
            return false;
        }
        
        return mission_storage.write_block(offset, &wp, sizeof(waypoint_t));
    }
    
    bool load_mission_waypoint(uint16_t index, waypoint_t& wp) {
        const uint16_t offset = index * sizeof(waypoint_t);
        if (offset + sizeof(waypoint_t) > mission_storage.size()) {
            return false;
        }
        
        return mission_storage.read_block(&wp, offset, sizeof(waypoint_t));
    }
    
    uint16_t get_max_waypoints() const {
        return mission_storage.size() / sizeof(waypoint_t);
    }
    
private:
    bool create_default_configuration() { /* Implementation */ return true; }
    bool validate_configuration(const ModuleConfig& config) { /* Implementation */ return true; }
    void apply_configuration(const ModuleConfig& config) { /* Implementation */ }
    ModuleConfig generate_current_configuration() { /* Implementation */ return {}; }
    uint8_t calculate_checksum(const ModuleConfig& config) { /* Implementation */ return 0; }
    bool load_mission_data() { /* Implementation */ return true; }
    bool generate_default_keys(SecurityKeys& keys) { /* Implementation */ return true; }
    void install_security_keys(const SecurityKeys& keys) { /* Implementation */ }
};
```

## Best Practices and Recommendations

### 1. Data Integrity and Validation

- **Always validate data before use**: Check magic numbers, versions, and checksums
- **Use packed structures**: Ensure consistent memory layout across platforms
- **Implement graceful fallbacks**: Provide default values when storage is corrupted
- **Verify critical writes**: Read back important data to confirm successful storage

### 2. Performance Optimization

- **Minimize storage operations**: Batch writes when possible to reduce wear
- **Use appropriate access methods**: Block I/O for large data, typed methods for single values
- **Consider storage layout**: Place frequently accessed data at lower offsets
- **Cache frequently accessed data**: Avoid repeated storage reads for static configuration

### 3. Error Handling

- **Check return values**: All StorageAccess methods return success/failure status
- **Monitor StorageManager::storage_failed()**: Detect persistent hardware failures
- **Implement retry logic**: Handle transient failures gracefully
- **Provide user feedback**: Use GCS messages to inform operators of storage issues

### 4. Memory Management

- **Respect storage boundaries**: Always check offset + size <= storage.size()
- **Use compile-time sizing**: Calculate maximum records based on available storage
- **Consider storage fragmentation**: Design layouts to minimize wasted space
- **Plan for future growth**: Reserve space for schema evolution

## Troubleshooting Common Issues

### Storage Size Mismatches

**Problem**: Module assumes more storage than available on target hardware.

**Solution**:
```cpp
void configure_for_available_storage() {
    uint16_t available = storage.size();
    
    if (available < MINIMUM_REQUIRED_STORAGE) {
        // Disable module or use reduced functionality
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, 
                     "Insufficient storage for module: %u < %u", 
                     available, MINIMUM_REQUIRED_STORAGE);
        return;
    }
    
    // Adapt behavior to available storage
    max_entries = available / sizeof(entry_t);
}
```

### SD Card Mount Failures

**Problem**: SD card storage fails to attach.

**Solution**:
```cpp
bool initialize_storage() {
#if AP_SDCARD_STORAGE_ENABLED
    if (!storage.attach_file("/APM/module_data.dat", 32)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SD storage unavailable, using flash");
        use_flash_storage_only = true;
    }
#endif
    return true;
}
```

### Data Corruption Detection

**Problem**: Storage corruption causes system instability.

**Solution**:
```cpp
bool validate_stored_data() {
    DataHeader header;
    if (!storage.read_block(&header, 0, sizeof(DataHeader))) {
        return false;
    }
    
    if (header.magic != EXPECTED_MAGIC || 
        header.version > CURRENT_VERSION ||
        !verify_checksum(header)) {
        
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Storage corruption detected");
        return reset_to_defaults();
    }
    
    return true;
}
```

## Conclusion

The StorageManager subsystem provides a robust foundation for persistent storage in ArduPilot modules. By following the patterns and best practices outlined in this guide, developers can integrate reliable storage capabilities while maintaining compatibility across diverse hardware platforms.

Key takeaways:
- Use StorageAccess objects for type-safe storage operations
- Implement proper error handling and data validation
- Consider hardware limitations and adapt functionality accordingly
- Test thoroughly with various storage configurations
- Follow established patterns for parameter integration and mission storage

For additional examples and testing frameworks, refer to:
- `libraries/StorageManager/examples/StorageTest/` - Reference implementation
- `libraries/AP_Param/` - Parameter system integration examples
- `libraries/AP_Mission/` - Mission storage implementation patterns

**Source References**:
- `libraries/StorageManager/StorageManager.h` - Core class definitions and interfaces
- `libraries/StorageManager/StorageManager.cpp` - Implementation details and algorithms
- Technical Specification sections 6.2 DATABASE DESIGN - Storage architecture overview