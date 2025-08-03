# AP_Param Configuration Reference

**AP_Param Configuration API Documentation**

This document provides comprehensive documentation of the AP_Param configuration system, including compile-time flags, configuration macros, HAL integration, and deployment scenarios for ArduPilot's parameter management subsystem.

Source: libraries/AP_Param/AP_Param.h, libraries/AP_Param/AP_Param_config.h

---

## Table of Contents

1. [Configuration Overview](#configuration-overview)
2. [Compile-Time Configuration Flags](#compile-time-configuration-flags)
3. [Configuration Macros](#configuration-macros)
4. [HAL Integration](#hal-integration)
5. [Filesystem Integration](#filesystem-integration)
6. [Frame Type Configuration](#frame-type-configuration)
7. [Storage System Integration](#storage-system-integration)
8. [Configuration Examples](#configuration-examples)
9. [Best Practices](#best-practices)

---

## Configuration Overview

The AP_Param system provides a flexible, configurable parameter management framework that adapts to different hardware platforms, vehicle types, and deployment scenarios. Configuration is primarily achieved through compile-time flags that enable/disable features based on system capabilities and requirements.

**Key Configuration Concepts:**
- **Compile-time feature gating**: Optional features enabled based on hardware capabilities
- **Vehicle-specific parameters**: Frame type filtering for relevant parameters only
- **Dynamic parameter tables**: Runtime parameter definition support via scripting
- **Filesystem integration**: External parameter file loading capabilities
- **HAL abstraction**: Hardware-independent storage and access patterns

---

## Compile-Time Configuration Flags

### Core System Flags

#### AP_PARAM_DEFAULTS_ENABLED
```cpp
#if defined(HAL_GCS_ENABLED)
    #define AP_PARAM_DEFAULTS_ENABLED HAL_GCS_ENABLED
#else
    #define AP_PARAM_DEFAULTS_ENABLED 1
#endif
```

**Purpose**: Controls availability of parameter default value management and GCS interaction capabilities.

**Impact on System Behavior**:
- **Enabled (1)**: Full parameter default system with GCS integration
- **Disabled (0)**: Minimal parameter system without default value management

**Usage Context**: Typically enabled for full autopilot builds, disabled for minimal embedded applications.

#### AP_PARAM_DYNAMIC_ENABLED
```cpp
#ifndef AP_PARAM_DYNAMIC_ENABLED
#define AP_PARAM_DYNAMIC_ENABLED AP_SCRIPTING_ENABLED
#endif
```

**Purpose**: Enables dynamic parameter table creation for runtime parameter definition.

**Dependencies**: Requires AP_Scripting to be enabled for Lua script parameter creation.

**System Impact**:
- **Enabled**: Allows scripts to create custom parameter tables at runtime
- **Disabled**: Static parameter tables only, reduced memory usage

**Memory Overhead**: ~2KB additional RAM when enabled for dynamic table management.

#### AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED
```cpp
#ifndef AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED
#define AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED AP_FILESYSTEM_FILE_READING_ENABLED
#endif
```

**Purpose**: Controls external parameter file parsing capabilities.

**Dependencies**: Requires filesystem support for reading parameter files.

**Functionality Impact**:
- **Enabled**: Can load parameters from @ROMFS and filesystem defaults.parm files
- **Disabled**: Parameters must be compiled into firmware or loaded via GCS

### Embedded Parameter System

#### FORCE_APJ_DEFAULT_PARAMETERS
```cpp
#ifndef FORCE_APJ_DEFAULT_PARAMETERS
#define FORCE_APJ_DEFAULT_PARAMETERS 0
#endif
```

**Purpose**: Controls embedded parameter file inclusion in firmware binary.

**Memory Usage**:
```cpp
#if FORCE_APJ_DEFAULT_PARAMETERS
    #if HAL_PROGRAM_SIZE_LIMIT_KB <= 1024
        #define AP_PARAM_MAX_EMBEDDED_PARAM 1024
    #else
        #define AP_PARAM_MAX_EMBEDDED_PARAM 8192
    #endif
#else
    #define AP_PARAM_MAX_EMBEDDED_PARAM 0
#endif
```

**Deployment Scenarios**:
- **Production firmware**: Usually disabled to save flash space
- **Custom deployments**: Enabled to embed parameter defaults without filesystem dependency

### Dynamic Parameter Configuration

#### AP_PARAM_MAX_DYNAMIC
```cpp
#ifndef AP_PARAM_MAX_DYNAMIC
#define AP_PARAM_MAX_DYNAMIC 10
#endif
#define AP_PARAM_DYNAMIC_KEY_BASE 300
```

**Purpose**: Defines maximum number of dynamically created parameter tables.

**Memory Impact**: Each dynamic table consumes ~200 bytes of RAM.

**Scripting Integration**: Provides parameter namespace for Lua scripts to create custom parameters.

### Debug and Development Flags

#### AP_PARAM_KEY_DUMP
```cpp
#ifndef AP_PARAM_KEY_DUMP
#define AP_PARAM_KEY_DUMP 0
#endif
```

**Purpose**: Enables parameter debugging and diagnostic capabilities.

**Debug Features When Enabled**:
- Parameter key dumping functionality
- Complete parameter tree visualization
- Internal parameter structure inspection

**Production Impact**: Should remain disabled in production builds to save flash space.

---

## Configuration Macros

### Parameter Declaration Macros

#### Basic Parameter Declarations

```cpp
// Standard parameter with default value
#define AP_GROUPINFO(name, idx, clazz, element, def) \
    AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, 0)

// Parameter with specific flags
#define AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, flags) \
    { name, AP_VAROFFSET(clazz, element), {def_value : def}, flags, idx, AP_CLASSTYPE(clazz, element)}

// Frame-specific parameter
#define AP_GROUPINFO_FRAME(name, idx, clazz, element, def, frame_flags) \
    AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, (frame_flags)<<AP_PARAM_FRAME_TYPE_SHIFT )
```

**Usage Example**:
```cpp
class Motors {
    static const struct AP_Param::GroupInfo var_info[];
    AP_Float spin_min;
    AP_Float spin_max;
};

const AP_Param::GroupInfo Motors::var_info[] = {
    // @Param: SPIN_MIN
    // @DisplayName: Motor Spin Minimum
    // @Description: Minimum throttle setting for motors when armed
    // @Range: 0.0 0.2
    AP_GROUPINFO("SPIN_MIN", 1, Motors, spin_min, 0.15f),
    
    // Frame-specific parameter for multicopters only
    AP_GROUPINFO_FRAME("SPIN_MAX", 2, Motors, spin_max, 0.95f, AP_PARAM_FRAME_COPTER),
    
    AP_GROUPEND
};
```

#### Advanced Parameter Declarations

```cpp
// Nested subgroup parameter
#define AP_SUBGROUPINFO(element, name, idx, thisclazz, elclazz) \
    { name, AP_VAROFFSET(thisclazz, element), { group_info : elclazz::var_info }, AP_PARAM_FLAG_NESTED_OFFSET, idx, AP_PARAM_GROUP }

// Pointer-based parameter group
#define AP_SUBGROUPPTR(element, name, idx, thisclazz, elclazz) \
    { name, AP_VAROFFSET(thisclazz, element), { group_info : elclazz::var_info }, AP_PARAM_FLAG_POINTER, idx, AP_PARAM_GROUP }

// Dynamic var_info pointer
#define AP_SUBGROUPVARPTR(element, name, idx, thisclazz, var_info) \
    { name, AP_VAROFFSET(thisclazz, element), { group_info_ptr : &var_info }, AP_PARAM_FLAG_POINTER | AP_PARAM_FLAG_INFO_POINTER, idx, AP_PARAM_GROUP }
```

### Parameter Flag Definitions

#### Basic Parameter Flags

```cpp
// Parameter visibility and behavior flags
#define AP_PARAM_FLAG_NESTED_OFFSET (1<<0)   // Subgroup parameter offset
#define AP_PARAM_FLAG_POINTER       (1<<1)   // Dynamically allocated object
#define AP_PARAM_FLAG_ENABLE        (1<<2)   // Enable/disable subtree visibility
#define AP_PARAM_FLAG_NO_SHIFT      (1<<3)   // Disable index shifting
#define AP_PARAM_FLAG_INFO_POINTER  (1<<4)   // Dynamic var_info definition
#define AP_PARAM_FLAG_INTERNAL_USE_ONLY (1<<5) // GCS visible, internal use only
#define AP_PARAM_FLAG_HIDDEN        (1<<6)   // Hidden from parameter download
#define AP_PARAM_FLAG_DEFAULT_POINTER (1<<7) // Default value pointer
```

**Flag Usage Examples**:
```cpp
// Internal parameter not settable by users
AP_GROUPINFO_FLAGS("_INTERNAL", 10, MyClass, internal_param, 0.0f, AP_PARAM_FLAG_INTERNAL_USE_ONLY),

// Hidden diagnostic parameter
AP_GROUPINFO_FLAGS("DEBUG_VAL", 11, MyClass, debug_val, 0.0f, AP_PARAM_FLAG_HIDDEN),

// Enable flag controlling parameter subtree
AP_GROUPINFO_FLAGS("ENABLED", 12, MyClass, enabled, 1.0f, AP_PARAM_FLAG_ENABLE),
```

### Vehicle-Level Parameter Macros

#### Top-Level Parameter Declarations

```cpp
// Standard scalar parameter
#define GSCALAR(v, name, def) \
    { name, &AP_PARAM_VEHICLE_NAME.g.v, {def_value : def}, 0, Parameters::k_param_ ## v, AP_PARAM_VEHICLE_NAME.g.v.vtype }

// Array parameter element
#define GARRAY(v, index, name, def) \
    { name, &AP_PARAM_VEHICLE_NAME.g.v[index], {def_value : def}, 0, Parameters::k_param_ ## v ## index, AP_PARAM_VEHICLE_NAME.g.v[index].vtype }

// Object parameter group
#define GOBJECT(v, name, class) \
    { name, (const void *)&AP_PARAM_VEHICLE_NAME.v, {group_info : class::var_info}, 0, Parameters::k_param_ ## v, AP_PARAM_GROUP }

// Pointer object parameter group
#define GOBJECTPTR(v, name, class) \
    { name, (const void *)&AP_PARAM_VEHICLE_NAME.v, {group_info : class::var_info}, AP_PARAM_FLAG_POINTER, Parameters::k_param_ ## v, AP_PARAM_GROUP }
```

---

## HAL Integration

### Hardware Abstraction Layer Interface

The AP_Param system integrates with the Hardware Abstraction Layer (HAL) to provide platform-independent parameter storage and access.

#### Storage Manager Integration

```cpp
#include <StorageManager/StorageManager.h>

class AP_Param {
private:
    // Storage interface for EEPROM/Flash access
    static StorageAccess _storage;
    
    // EEPROM operations with HAL abstraction
    static void eeprom_write_check(const void *ptr, uint16_t ofs, uint8_t size);
    static bool storage_read(uint16_t offset, void *buffer, uint16_t length);
    static void storage_write(uint16_t offset, const void *buffer, uint16_t length);
};
```

**HAL Storage Requirements**:
- **Persistent storage**: EEPROM, FRAM, or Flash memory for parameter persistence
- **Atomic operations**: Reliable read/write operations with power-loss protection
- **Wear leveling**: Storage manager handles flash memory wear distribution

#### Platform-Specific Storage Backends

| Platform | Storage Type | HAL Backend | Characteristics |
|----------|-------------|-------------|-----------------|
| **STM32/ChibiOS** | Internal Flash | `HAL_ChibiOS` | Fast access, limited write cycles |
| **Linux** | File system | `HAL_Linux` | Unlimited writes, OS-managed persistence |
| **ESP32** | NVS/SPIFFS | `HAL_ESP32` | Built-in wear leveling, encrypted storage |
| **SITL** | File emulation | `HAL_SITL` | Development/testing platform |

#### HAL Configuration Dependencies

```cpp
// HAL-dependent configuration
#if defined(HAL_GCS_ENABLED)
    #define AP_PARAM_DEFAULTS_ENABLED HAL_GCS_ENABLED
#endif

// Platform-specific storage size limits
#if HAL_PROGRAM_SIZE_LIMIT_KB <= 1024
    #define AP_PARAM_MAX_EMBEDDED_PARAM 1024
#else
    #define AP_PARAM_MAX_EMBEDDED_PARAM 8192
#endif
```

### HAL Integration Best Practices

#### Storage Access Patterns

```cpp
class HAL_Storage_Interface {
public:
    // HAL-abstracted storage operations
    virtual bool read_block(void *dst, uint16_t src, size_t n) = 0;
    virtual void write_block(uint16_t dst, const void *src, size_t n) = 0;
    
    // Platform-specific implementation
    virtual void flush(void) {}  // Ensure data persistence
    virtual bool healthy(void) { return true; }  // Storage health check
};
```

**Integration Guidelines**:
- **Atomic writes**: Ensure parameter updates are atomic at HAL level
- **Error handling**: Implement robust error recovery for storage failures
- **Performance optimization**: Batch writes to minimize storage access overhead

---

## Filesystem Integration

### Parameter File Loading System

The AP_Param system supports loading parameter defaults from external files through the AP_Filesystem interface, enabling flexible parameter management across different deployment scenarios.

#### Filesystem Configuration

```cpp
// Filesystem integration dependency
#include <AP_Filesystem/AP_Filesystem_config.h>

#ifndef AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED
#define AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED AP_FILESYSTEM_FILE_READING_ENABLED
#endif
```

#### Parameter File Sources

| File Source | Path Format | Loading Priority | Use Case |
|-------------|------------|------------------|----------|
| **ROMFS** | `@ROMFS/defaults.parm` | High | Embedded defaults in firmware |
| **SD Card** | `/APM/defaults.parm` | Medium | User-modifiable defaults |
| **Flash Filesystem** | `@PARAM/defaults.parm` | Medium | Protected default configurations |
| **Network** | Via companion computer | Low | Remote parameter management |

#### File Format Specification

```
# ArduPilot Parameter Defaults File
# Comments start with # and are ignored
# Format: PARAMETER_NAME,value[,readonly]

# Basic parameter setting
COMPASS_ENABLE,1

# Read-only parameter (cannot be changed via GCS)
SERIAL0_BAUD,115200,readonly

# Vehicle-specific parameters with frame filtering
# These will only be loaded if frame type matches
COPTER_ONLY_PARAM,100
PLANE_ONLY_PARAM,200

# Group parameters use dot notation
GPS_TYPE,1
GPS_TYPE2,0
```

#### Filesystem Loading API

```cpp
/**
 * @brief Load parameter defaults from filesystem
 * @param filename Path to parameter file (supports @ROMFS/ prefix)
 * @param last_pass True on final loading pass for optimization
 * @return True if file loaded successfully
 */
static bool load_defaults_file(const char *filename, bool last_pass);

/**
 * @brief Count parameters in defaults file for memory allocation
 * @param filename Path to parameter file
 * @param num_defaults Output parameter count
 * @return True if file processed successfully
 */
static bool count_defaults_in_file(const char *filename, uint16_t &num_defaults);

/**
 * @brief Parse single parameter line from file
 * @param line Input line from parameter file
 * @param vname Output parameter name pointer
 * @param value Output parameter value
 * @param read_only Output read-only flag
 * @return True if line parsed successfully
 */
static bool parse_param_line(char *line, char **vname, float &value, bool &read_only);
```

#### Loading Process Flow

```mermaid
graph TD
    A[System Startup] --> B[Initialize AP_Param]
    B --> C[Load Embedded Defaults]
    C --> D[Check for @ROMFS/defaults.parm]
    D --> E{ROMFS File Exists?}
    E -->|Yes| F[Load ROMFS Parameters]
    E -->|No| G[Check SD Card]
    F --> G
    G --> H{SD defaults.parm Exists?}
    H -->|Yes| I[Load SD Parameters]
    H -->|No| J[Load EEPROM Parameters]
    I --> J
    J --> K[Apply Frame Type Filtering]
    K --> L[Parameter System Ready]
```

### Filesystem Integration Examples

#### ROMFS Integration

```cpp
// Load built-in parameter defaults from ROMFS
void load_vehicle_defaults() {
    // First pass: count parameters for memory allocation
    if (!AP_Param::load_defaults_file("@ROMFS/defaults.parm", false)) {
        // Fallback to embedded defaults if ROMFS unavailable
        load_embedded_param_defaults(false);
    }
    
    // Second pass: actually load parameter values
    AP_Param::load_defaults_file("@ROMFS/defaults.parm", true);
}
```

#### SD Card Parameter Loading

```cpp
// Load user-customizable parameters from SD card
void load_user_defaults() {
    const char* default_files[] = {
        "/APM/defaults.parm",      // Primary user defaults
        "/APM/custom.parm",        // Custom configuration
        "/APM/vehicle_specific.parm" // Vehicle-specific overrides
    };
    
    for (const char* filename : default_files) {
        if (AP_Filesystem::exists(filename)) {
            AP_Param::load_defaults_file(filename, true);
        }
    }
}
```

#### Parameter File Generation

```cpp
/**
 * @brief Generate parameter file for backup/deployment
 * @param filename Output file path
 * @param include_defaults Include default values in output
 * @return True if file generated successfully
 */
bool generate_param_file(const char* filename, bool include_defaults = false) {
    AP_Filesystem::File file;
    
    if (!file.open(filename, "w")) {
        return false;
    }
    
    // Write header
    file.printf("# ArduPilot Parameter File\n");
    file.printf("# Generated: %s\n", hal.util->get_datetime_string());
    
    // Iterate through all parameters
    AP_Param::ParamToken token;
    AP_Param *param;
    enum ap_var_type ptype;
    
    for (param = AP_Param::first(&token, &ptype); 
         param != nullptr; 
         param = AP_Param::next(&token, &ptype)) {
        
        char name[AP_MAX_NAME_SIZE];
        param->copy_name_token(token, name, sizeof(name));
        
        // Skip internal-only parameters
        if (strstr(name, "_INTERNAL") || 
            param->configured_in_defaults_file(read_only)) {
            continue;
        }
        
        float value = param->cast_to_float(ptype);
        file.printf("%s,%f\n", name, value);
    }
    
    file.close();
    return true;
}
```

---

## Frame Type Configuration

### Vehicle-Specific Parameter Filtering

The AP_Param system provides frame type filtering to show only relevant parameters for specific vehicle configurations, reducing complexity and preventing configuration errors.

#### Frame Type Definitions

```cpp
// Vehicle frame type flags for parameter filtering
#define AP_PARAM_FRAME_TYPE_SHIFT   8

// Supported frame types
#define AP_PARAM_FRAME_COPTER       (1<<0)  // Multirotor platforms
#define AP_PARAM_FRAME_ROVER        (1<<1)  // Ground vehicles
#define AP_PARAM_FRAME_PLANE        (1<<2)  // Fixed-wing aircraft
#define AP_PARAM_FRAME_SUB          (1<<3)  // Underwater vehicles
#define AP_PARAM_FRAME_TRICOPTER    (1<<4)  // Tricopter configurations
#define AP_PARAM_FRAME_HELI         (1<<5)  // Traditional helicopters
#define AP_PARAM_FRAME_BLIMP        (1<<6)  // Lighter-than-air vehicles
```

#### Frame Type API

```cpp
/**
 * @brief Set active frame type flags
 * @details Enables parameters flagged for specific vehicle types
 * @param flags_to_set Bitfield of frame types to enable
 */
static void set_frame_type_flags(uint16_t flags_to_set) {
    invalidate_count();
    _frame_type_flags |= flags_to_set;
}

/**
 * @brief Check if frame type should be included
 * @param flags Frame type flags to check
 * @return True if current frame type matches flags
 */
static bool check_frame_type(uint16_t flags);

/**
 * @brief Enable/disable frame-specific parameter visibility
 * @param value True to hide disabled groups, false to show all
 */
static void set_hide_disabled_groups(bool value) { 
    _hide_disabled_groups = value; 
}
```

#### Frame-Specific Parameter Declaration

```cpp
class MotorControl {
    static const struct AP_Param::GroupInfo var_info[];
    
    AP_Float copter_spin_min;      // Multirotor specific
    AP_Float plane_throttle_min;   // Fixed-wing specific
    AP_Float heli_rsc_mode;        // Helicopter specific
};

const AP_Param::GroupInfo MotorControl::var_info[] = {
    // Parameter visible only for multirotor frames
    AP_GROUPINFO_FRAME("SPIN_MIN", 1, MotorControl, copter_spin_min, 0.15f, 
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_TRICOPTER),
    
    // Fixed-wing only parameter
    AP_GROUPINFO_FRAME("THR_MIN", 2, MotorControl, plane_throttle_min, 0.0f, 
                       AP_PARAM_FRAME_PLANE),
    
    // Helicopter-specific parameter with combined flags and frame filter
    AP_GROUPINFO_FLAGS_FRAME("RSC_MODE", 3, MotorControl, heli_rsc_mode, 1.0f,
                            AP_PARAM_FLAG_ENABLE, // Enable flag for RSC subtree
                            AP_PARAM_FRAME_HELI),  // Helicopter frame only
    
    AP_GROUPEND
};
```

### Frame Type Configuration Examples

#### Vehicle Initialization

```cpp
// ArduCopter initialization
void Copter::init_parameters() {
    // Enable copter-specific parameters
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
    
    // For tricopters, enable both copter and tricopter parameters
    if (get_frame_type() == FRAME_TRI) {
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_TRICOPTER);
    }
    
    // Hide parameters not relevant to current frame
    AP_Param::set_hide_disabled_groups(true);
}

// ArduPlane initialization  
void Plane::init_parameters() {
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_PLANE);
    
    // For VTOL aircraft, also enable copter parameters
    if (quadplane.enabled()) {
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
    }
}
```

#### Dynamic Frame Type Changes

```cpp
/**
 * @brief Handle vehicle configuration changes
 * @param new_frame_type New vehicle frame configuration
 */
void update_frame_configuration(uint8_t new_frame_type) {
    // Clear existing frame flags
    _frame_type_flags = 0;
    
    // Set appropriate flags based on new configuration
    switch (new_frame_type) {
        case FRAME_QUAD:
        case FRAME_HEXA:
        case FRAME_OCTA:
            AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
            break;
            
        case FRAME_TRI:
            AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER | 
                                          AP_PARAM_FRAME_TRICOPTER);
            break;
            
        case FRAME_HELI:
            AP_Param::set_frame_type_flags(AP_PARAM_FRAME_HELI);
            break;
            
        case FRAME_VTOL:
            // VTOL aircraft need both plane and copter parameters
            AP_Param::set_frame_type_flags(AP_PARAM_FRAME_PLANE | 
                                          AP_PARAM_FRAME_COPTER);
            break;
    }
    
    // Invalidate parameter count to force refresh
    AP_Param::invalidate_count();
}
```

#### Parameter Count and Visibility

```cpp
/**
 * @brief Get count of visible parameters for current frame type
 * @return Number of parameters visible to current configuration
 */
uint16_t get_visible_parameter_count() {
    // This will return only parameters matching current frame type flags
    return AP_Param::count_parameters();
}

/**
 * @brief Check if parameter is visible for current frame
 * @param param Parameter to check
 * @return True if parameter should be visible
 */
bool is_parameter_visible(const AP_Param* param) {
    AP_Param::ParamToken token;
    enum ap_var_type ptype;
    
    // Find parameter token
    if (!AP_Param::find_key_by_pointer(param, token.key)) {
        return false;
    }
    
    // Check frame type visibility
    return AP_Param::check_frame_type(token.flags >> AP_PARAM_FRAME_TYPE_SHIFT);
}
```

---

## Storage System Integration

### Parameter Storage Architecture

The AP_Param system integrates with ArduPilot's StorageManager to provide reliable, efficient parameter persistence across diverse hardware platforms.

#### Storage Layout Structure

```cpp
// EEPROM/Flash memory layout for parameter storage
struct EEPROM_header {
    uint8_t magic[2];    // 0x41, 0x50 ('AP') - ArduPilot magic
    uint8_t revision;    // Parameter format version
    uint8_t spare;       // Reserved for future use
};

struct Param_header {
    uint32_t key_low : 8;        // Parameter key (lower 8 bits)
    uint32_t type : 5;           // Parameter type (ap_var_type)
    uint32_t key_high : 1;       // Parameter key (upper 1 bit, 9 bits total)
    uint32_t group_element : 18; // Group nesting information
};
```

#### Storage Configuration

```cpp
class AP_Param {
private:
    // Storage interface from HAL
    static StorageAccess _storage;
    
    // Storage boundaries and management
    static uint16_t sentinal_offset;  // Current end of used storage
    static bool eeprom_full;          // Storage exhaustion flag
    
    // Storage access functions
    static void eeprom_write_check(const void *ptr, uint16_t ofs, uint8_t size);
    static bool scan(const struct Param_header *phdr, uint16_t *pofs);
    static void write_sentinal(uint16_t ofs);
};
```

### Storage Integration API

#### Storage Initialization

```cpp
/**
 * @brief Initialize parameter storage system
 * @details Sets up storage access and validates EEPROM structure
 * @return True if storage initialized successfully
 */
static bool setup() {
    // Initialize storage manager interface
    _storage = StorageManager::StorageArea::get_storage(StorageManager::StorageParam);
    
    // Validate EEPROM header
    struct EEPROM_header hdr;
    _storage.read_block(&hdr, 0, sizeof(hdr));
    
    if (hdr.magic[0] != 0x41 || hdr.magic[1] != 0x50) {
        // Initialize new EEPROM
        erase_all();
        return setup_new_storage();
    }
    
    // Check parameter format version compatibility
    return validate_format_version(hdr.revision);
}
```

#### Storage Health Monitoring

```cpp
/**
 * @brief Check storage system health and capacity
 * @return Storage health information
 */
struct StorageHealth {
    uint16_t used_bytes;      // Currently used storage
    uint16_t total_bytes;     // Total available storage
    uint16_t free_bytes;      // Remaining free space
    bool is_full;             // Storage exhaustion flag
    uint16_t bad_sectors;     // Count of failed storage sectors
};

StorageHealth get_storage_health() {
    StorageHealth health;
    health.used_bytes = sentinal_offset;
    health.total_bytes = _storage.size();
    health.free_bytes = health.total_bytes - health.used_bytes;
    health.is_full = eeprom_full;
    health.bad_sectors = _storage.get_bad_sector_count();
    return health;
}
```

#### Storage Operations

```cpp
/**
 * @brief Synchronous parameter save operation
 * @param force_save Save even if value matches default
 * @param send_to_gcs Notify ground control station of change
 */
void save_sync(bool force_save, bool send_to_gcs) {
    // Calculate storage offset for this parameter
    uint16_t offset = calculate_storage_offset();
    
    // Check if value differs from default (unless forced)
    if (!force_save && !configured()) {
        return;
    }
    
    // Write parameter header
    struct Param_header phdr;
    setup_param_header(&phdr);
    _storage.write_block(offset, &phdr, sizeof(phdr));
    
    // Write parameter value
    uint8_t size = type_size(vtype);
    _storage.write_block(offset + sizeof(phdr), this, size);
    
    // Update storage management
    update_sentinal(offset + sizeof(phdr) + size);
    
    // Notify GCS if requested
    if (send_to_gcs) {
        notify();
    }
}

/**
 * @brief Asynchronous parameter save with queueing
 * @param force_save Save even if value matches default
 */
void save(bool force_save = false) {
    // Queue parameter for background save to avoid blocking main thread
    queue_param_save(this, force_save);
}
```

### Storage Optimization Strategies

#### Wear Leveling Integration

```cpp
/**
 * @brief Storage wear leveling management
 * @details Coordinates with StorageManager for optimal flash usage
 */
class ParameterStorageManager {
private:
    // Wear leveling state tracking
    uint32_t write_count;
    uint16_t last_write_sector;
    
public:
    /**
     * @brief Optimize storage layout for wear distribution
     * @param force_rewrite Force complete parameter table rewrite
     */
    void optimize_storage_layout(bool force_rewrite = false) {
        if (force_rewrite || should_compact_storage()) {
            compact_parameter_storage();
        }
        
        // Update wear leveling statistics
        _storage.update_wear_stats(write_count);
    }
    
    /**
     * @brief Determine if storage compaction is needed
     * @return True if compaction would improve efficiency
     */
    bool should_compact_storage() {
        // Calculate fragmentation ratio
        uint16_t holes = count_storage_holes();
        uint16_t used = sentinal_offset;
        return (holes * 100 / used) > COMPACT_THRESHOLD_PERCENT;
    }
};
```

#### Storage Failure Recovery

```cpp
/**
 * @brief Handle storage failures and corruption
 * @param corruption_type Type of storage corruption detected
 */
void handle_storage_failure(StorageCorruptionType corruption_type) {
    switch (corruption_type) {
        case HEADER_CORRUPTION:
            // Rebuild EEPROM header
            erase_all();
            setup_sketch_defaults();
            break;
            
        case PARAMETER_CORRUPTION:
            // Mark corrupted parameter as invalid
            invalidate_corrupted_param();
            break;
            
        case STORAGE_FULL:
            // Attempt storage compaction
            if (!compact_parameter_storage()) {
                // Critical: Cannot save parameters
                eeprom_full = true;
                report_storage_critical();
            }
            break;
            
        case HARDWARE_FAILURE:
            // Switch to backup storage if available
            if (!switch_to_backup_storage()) {
                // Fatal: No parameter persistence available
                handle_fatal_storage_error();
            }
            break;
    }
}
```

---

## Configuration Examples

### Basic Vehicle Configuration

#### Single Vehicle Type Configuration

```cpp
// Simple copter configuration
class CopterConfig {
public:
    static void configure_parameters() {
        // Enable copter-specific parameters only
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
        
        // Hide irrelevant parameters
        AP_Param::set_hide_disabled_groups(true);
        
        // Load default configuration
        load_copter_defaults();
    }
    
private:
    static void load_copter_defaults() {
        // Load frame-specific defaults from ROMFS
        if (!AP_Param::load_defaults_file("@ROMFS/copter_defaults.parm", true)) {
            // Fallback to compiled defaults
            static const AP_Param::defaults_table_struct copter_defaults[] = {
                {"RC_MAP_THROTTLE", 3},
                {"RC_MAP_YAW", 4},
                {"RC_MAP_PITCH", 2},
                {"RC_MAP_ROLL", 1},
                {"FRAME_CLASS", 1},
                {"FRAME_TYPE", 1},
            };
            AP_Param::set_defaults_from_table(copter_defaults, ARRAY_SIZE(copter_defaults));
        }
    }
};
```

#### Multi-Vehicle Configuration

```cpp
// VTOL aircraft requiring both plane and copter parameters
class VTOLConfig {
private:
    bool vtol_enabled;
    uint8_t current_mode;
    
public:
    void configure_vtol_parameters() {
        // Enable both plane and copter parameter sets
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_PLANE | AP_PARAM_FRAME_COPTER);
        
        // Load VTOL-specific configuration
        load_vtol_defaults();
        
        // Setup mode-dependent parameter visibility
        configure_mode_parameters();
    }
    
private:
    void load_vtol_defaults() {
        // VTOL requires parameters from both domains
        static const AP_Param::defaults_table_struct vtol_defaults[] = {
            // Fixed-wing parameters
            {"ARSPD_TYPE", 1},
            {"ARSPD_USE", 1},
            {"TECS_CRUISE_THR", 0.7f},
            
            // Multirotor parameters  
            {"Q_ENABLE", 1},
            {"Q_FRAME_CLASS", 1},
            {"Q_FRAME_TYPE", 1},
            
            // VTOL transition parameters
            {"Q_TRANSITION_MS", 5000},
            {"Q_ASSIST_SPEED", 15.0f},
        };
        
        AP_Param::set_defaults_from_table(vtol_defaults, ARRAY_SIZE(vtol_defaults));
    }
    
    void configure_mode_parameters() {
        // Dynamic parameter visibility based on flight mode
        if (current_mode == MODE_QHOVER || current_mode == MODE_QLOITER) {
            // Emphasize copter parameters in multirotor modes
            emphasize_parameter_group("Q_");
        } else if (current_mode == MODE_AUTO || current_mode == MODE_CRUISE) {
            // Emphasize plane parameters in fixed-wing modes
            emphasize_parameter_group("ARSPD_");
            emphasize_parameter_group("TECS_");
        }
    }
};
```

### Advanced Configuration Scenarios

#### Production Deployment Configuration

```cpp
// Production vehicle with locked-down parameters
class ProductionConfig {
private:
    static const char* PRODUCTION_DEFAULTS_FILE = "@ROMFS/production.parm";
    static const char* CUSTOMER_DEFAULTS_FILE = "/APM/customer.parm";
    
public:
    static bool configure_production_vehicle() {
        // Load base production configuration
        if (!load_production_config()) {
            return false;
        }
        
        // Apply customer-specific overrides
        load_customer_config();
        
        // Lock critical parameters
        lock_production_parameters();
        
        return true;
    }
    
private:
    static bool load_production_config() {
        // Embedded production defaults (highest priority)
        if (!AP_Param::load_defaults_file(PRODUCTION_DEFAULTS_FILE, false)) {
            return false;
        }
        
        // Load actual values
        return AP_Param::load_defaults_file(PRODUCTION_DEFAULTS_FILE, true);
    }
    
    static void load_customer_config() {
        // Customer overrides (if file exists)
        if (AP_Filesystem::exists(CUSTOMER_DEFAULTS_FILE)) {
            AP_Param::load_defaults_file(CUSTOMER_DEFAULTS_FILE, true);
        }
    }
    
    static void lock_production_parameters() {
        // Mark critical parameters as read-only
        const char* locked_params[] = {
            "SERIAL0_PROTOCOL",
            "SERIAL0_BAUD", 
            "BRD_SAFETYOPTION",
            "BRD_SAFETY_MASK"
        };
        
        for (const char* param_name : locked_params) {
            AP_Param* param = AP_Param::find(param_name, nullptr);
            if (param != nullptr) {
                param->set_readonly(true);
            }
        }
    }
};
```

#### Development and Testing Configuration

```cpp
// Development configuration with debugging enabled
class DevelopmentConfig {
public:
    static void configure_development_environment() {
        // Enable all frame types for comprehensive testing
        AP_Param::set_frame_type_flags(
            AP_PARAM_FRAME_COPTER | 
            AP_PARAM_FRAME_PLANE | 
            AP_PARAM_FRAME_ROVER | 
            AP_PARAM_FRAME_SUB
        );
        
        // Show all parameters including internal ones
        AP_Param::set_hide_disabled_groups(false);
        
        // Enable debugging features
        configure_debug_parameters();
        
        // Load test-specific defaults
        load_test_configuration();
    }
    
private:
    static void configure_debug_parameters() {
        // Enable parameter debugging
        #if AP_PARAM_KEY_DUMP
        static const AP_Param::defaults_table_struct debug_defaults[] = {
            {"LOG_BITMASK", 830463},  // Enable all logging
            {"LOG_DISARMED", 1},      // Log while disarmed
            {"DEBUG", 1},             // Enable debug output
        };
        AP_Param::set_defaults_from_table(debug_defaults, ARRAY_SIZE(debug_defaults));
        #endif
    }
    
    static void load_test_configuration() {
        // Load test-specific parameters
        const char* test_files[] = {
            "/APM/test_defaults.parm",
            "/APM/simulation.parm", 
            "/APM/debug.parm"
        };
        
        for (const char* filename : test_files) {
            if (AP_Filesystem::exists(filename)) {
                AP_Param::load_defaults_file(filename, true);
            }
        }
    }
};
```

#### Custom Hardware Integration

```cpp
// Custom hardware with specialized parameter configuration
class CustomHardwareConfig {
private:
    uint16_t hardware_id;
    uint8_t hardware_revision;
    
public:
    bool configure_custom_hardware(uint16_t hw_id, uint8_t hw_rev) {
        hardware_id = hw_id;
        hardware_revision = hw_rev;
        
        // Load hardware-specific parameters
        if (!load_hardware_config()) {
            return false;
        }
        
        // Configure hardware-specific features
        configure_hardware_features();
        
        // Validate configuration compatibility
        return validate_hardware_compatibility();
    }
    
private:
    bool load_hardware_config() {
        // Generate hardware-specific parameter file name
        char config_file[64];
        snprintf(config_file, sizeof(config_file), 
                "@ROMFS/hw_%04x_v%02x.parm", hardware_id, hardware_revision);
        
        // Load hardware-specific defaults
        if (AP_Param::load_defaults_file(config_file, true)) {
            return true;
        }
        
        // Fallback to generic hardware defaults
        return AP_Param::load_defaults_file("@ROMFS/generic_hw.parm", true);
    }
    
    void configure_hardware_features() {
        // Configure features based on hardware capabilities
        configure_sensor_parameters();
        configure_actuator_parameters();
        configure_communication_parameters();
    }
    
    void configure_sensor_parameters() {
        // Hardware-specific sensor configuration
        static const AP_Param::defaults_table_struct sensor_config[] = {
            {"INS_ACC_BODYFIX", get_imu_mounting()},
            {"COMPASS_EXTERNAL", has_external_compass() ? 1 : 0},
            {"GPS_TYPE", get_gps_type()},
            {"BARO_PROBE_EXT", has_external_baro() ? 1 : 0},
        };
        
        AP_Param::set_defaults_from_table(sensor_config, ARRAY_SIZE(sensor_config));
    }
    
    bool validate_hardware_compatibility() {
        // Verify parameter configuration matches hardware capabilities
        return check_sensor_compatibility() && 
               check_actuator_compatibility() &&
               check_power_compatibility();
    }
};
```

---

## Best Practices

### Configuration Guidelines

#### 1. Parameter Organization

**Group Related Parameters**:
```cpp
// Good: Logical parameter grouping
class MotorController {
    static const struct AP_Param::GroupInfo var_info[];
    
    AP_Float spin_min;      // Minimum motor speed
    AP_Float spin_max;      // Maximum motor speed  
    AP_Float spin_arm;      // Armed motor speed
    AP_Int8  direction;     // Motor rotation direction
};

// Avoid: Scattered parameter definitions across multiple classes
```

**Use Descriptive Parameter Names**:
```cpp
// Good: Clear, descriptive names
AP_GROUPINFO("SPIN_MIN", 1, Motors, spin_minimum, 0.15f),
AP_GROUPINFO("YAW_HEADROOM", 2, Motors, yaw_headroom, 200),

// Avoid: Cryptic abbreviations
AP_GROUPINFO("SM", 1, Motors, spin_minimum, 0.15f),
AP_GROUPINFO("YH", 2, Motors, yaw_headroom, 200),
```

#### 2. Frame Type Usage

**Apply Frame Filtering Consistently**:
```cpp
// Good: Consistent frame type application
AP_GROUPINFO_FRAME("COPTER_PARAM", 1, Class, param, 1.0f, AP_PARAM_FRAME_COPTER),
AP_GROUPINFO_FRAME("PLANE_PARAM", 2, Class, param2, 2.0f, AP_PARAM_FRAME_PLANE),

// Initialize frame types at startup
void Vehicle::init() {
    AP_Param::set_frame_type_flags(get_vehicle_frame_flags());
}
```

**Use Combined Frame Types for Hybrid Vehicles**:
```cpp
// VTOL aircraft needs both plane and copter parameters
AP_GROUPINFO_FRAME("VTOL_PARAM", 3, Class, vtol_param, 5.0f, 
                   AP_PARAM_FRAME_PLANE | AP_PARAM_FRAME_COPTER),
```

#### 3. Default Value Management

**Prioritize Default Loading Sources**:
```cpp
void load_vehicle_defaults() {
    // 1. Embedded defaults (highest priority - always available)
    load_embedded_param_defaults(false);
    
    // 2. ROMFS defaults (medium priority - firmware embedded)
    if (!AP_Param::load_defaults_file("@ROMFS/defaults.parm", false)) {
        // Continue with embedded defaults
    }
    
    // 3. Filesystem defaults (lowest priority - user modifiable)
    AP_Param::load_defaults_file("/APM/defaults.parm", true);
}
```

**Validate Parameter Ranges**:
```cpp
// Use parameter validation in defaults tables
static const AP_Param::defaults_table_struct validated_defaults[] = {
    {"SERVO_RATE", validate_servo_rate(50)},
    {"BATTERY_CAPACITY", validate_battery_capacity(5000)},
};

float validate_servo_rate(float rate) {
    return constrain_float(rate, 50, 400);  // Enforce safe limits
}
```

#### 4. Performance Optimization

**Minimize EEPROM Writes**:
```cpp
// Good: Check if value changed before saving
void set_parameter_value(float new_value) {
    if (!is_equal(current_value, new_value)) {
        current_value = new_value;
        save();  // Only save if value actually changed
    }
}

// Avoid: Unnecessary writes
void bad_set_parameter(float new_value) {
    current_value = new_value;
    save();  // Always saves, causes excessive EEPROM wear
}
```

**Use Appropriate Save Methods**:
```cpp
// For time-critical operations: asynchronous save
critical_param.save(false);  // Queue for background save

// For system shutdown: synchronous save
shutdown_param.save_sync(true, false);  // Immediate save, no GCS notification

// For user changes: notify GCS
user_param.save_sync(false, true);  // Save and notify ground station
```

#### 5. Error Handling and Validation

**Implement Robust Parameter Validation**:
```cpp
class ParameterValidator {
public:
    static bool validate_parameter_change(const char* name, float new_value) {
        // Range validation
        if (!check_parameter_range(name, new_value)) {
            return false;
        }
        
        // Dependency validation
        if (!check_parameter_dependencies(name, new_value)) {
            return false;
        }
        
        // Safety validation
        if (!check_safety_constraints(name, new_value)) {
            return false;
        }
        
        return true;
    }
    
private:
    static bool check_parameter_range(const char* name, float value) {
        // Implement parameter-specific range checking
        if (strcmp(name, "RC_MAP_THROTTLE") == 0) {
            return value >= 1 && value <= 16;
        }
        return true;
    }
};
```

**Handle Storage Failures Gracefully**:
```cpp
void handle_parameter_save_failure(const char* param_name) {
    // Log the failure
    gcs().send_text(MAV_SEVERITY_WARNING, 
                   "Parameter save failed: %s", param_name);
    
    // Attempt recovery
    if (AP_Param::get_eeprom_full()) {
        // Try to compact storage
        if (!compact_parameter_storage()) {
            // Critical: notify user of storage issue
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Parameter storage full - some settings may not persist");
        }
    }
}
```

#### 6. Documentation and Maintenance

**Document Parameter Dependencies**:
```cpp
// Good: Clear documentation of parameter interactions
// @Param: ENABLE
// @DisplayName: Feature Enable
// @Description: Enable this feature subsystem
// @Values: 0:Disabled,1:Enabled
// @User: Standard
// @RebootRequired: True
AP_GROUPINFO_FLAGS("ENABLE", 1, Feature, enabled, 0, AP_PARAM_FLAG_ENABLE),

// @Param: RATE
// @DisplayName: Update Rate  
// @Description: Update rate in Hz. Only used when ENABLE=1
// @Range: 1 100
// @Units: Hz
// @User: Advanced
AP_GROUPINFO("RATE", 2, Feature, update_rate, 10),
```

**Version Parameter Changes Carefully**:
```cpp
// When changing parameter structure, provide conversion
static const AP_Param::ConversionInfo conversion_table[] = {
    { Parameters::k_param_old_param, 0, AP_PARAM_FLOAT, "NEW_PARAM_NAME" },
};

void convert_old_parameters() {
    AP_Param::convert_old_parameters(conversion_table, 
    ARRAY_SIZE(conversion_table));
}
```

These best practices ensure reliable, maintainable, and efficient parameter configuration systems that scale from simple single-vehicle applications to complex multi-vehicle deployments with custom hardware integration.

---

## Summary

The AP_Param configuration system provides a robust, flexible framework for parameter management across diverse ArduPilot applications. Key configuration capabilities include:

- **Compile-time feature gating** for optimal resource utilization
- **Vehicle-specific parameter filtering** reducing configuration complexity
- **Multiple default source priorities** from embedded to filesystem-based
- **HAL abstraction** enabling cross-platform parameter persistence
- **Dynamic parameter support** for scripting and runtime customization

Proper configuration of the AP_Param system is essential for creating reliable, maintainable ArduPilot applications that scale from resource-constrained embedded systems to full-featured autonomous vehicle platforms.

For additional information, see the [AP_Param API Index](index.md) and related ArduPilot documentation.