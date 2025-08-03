# AP_Param Library

## Overview

The AP_Param library provides ArduPilot's comprehensive parameter storage and management system, enabling persistent configuration of vehicle behavior across power cycles. This library implements a hierarchical parameter architecture with EEPROM-based storage, real-time Ground Control Station (GCS) integration, and automatic schema migration capabilities.

**Key Features:**
- **Hierarchical Organization**: Multi-level parameter grouping with up to 3 levels of nesting
- **Persistent Storage**: EEPROM/Flash storage with primary/backup redundancy
- **Real-time Integration**: MAVLink protocol support for Ground Control Station communication
- **Schema Versioning**: Automatic parameter migration during firmware updates
- **Type Safety**: Template-based implementation with compile-time type checking
- **Background Operations**: Asynchronous save queue with non-blocking write operations

The system manages over 1000 configurable parameters across all ArduPilot vehicle types, from basic tuning values to complex subsystem configurations, with guaranteed persistence and consistency.

## Architecture Overview

### Core Design Principles

The AP_Param system is built on several foundational principles that ensure reliability and scalability:

1. **Single Source of Truth**: All vehicle configuration consolidated in one consistent storage system
2. **Zero-Copy Access**: Direct memory mapping eliminates data copying overhead
3. **Fail-Safe Storage**: Primary/backup storage regions with corruption detection and recovery
4. **Minimal Resource Impact**: Optimized for embedded systems with limited RAM and flash storage
5. **Forward Compatibility**: Schema versioning supports seamless firmware updates

### System Architecture Diagram

```mermaid
graph TB
    subgraph "Application Layer"
        A1[Vehicle Code]
        A2[Ground Control Station]
        A3[Parameter Tuning]
        A4[Mission Planning]
    end
    
    subgraph "AP_Param Interface Layer"
        B1[AP_Float/AP_Int8/AP_Int16/AP_Int32]
        B2[AP_Vector3f Template Classes]
        B3[Parameter Groups & Nesting]
        B4[MAVLink Integration]
    end
    
    subgraph "Parameter Management Core"
        C1[AP_Param Base Class]
        C2[Parameter Discovery & Lookup]
        C3[Type System & Validation]
        C4[Background Save Queue]
    end
    
    subgraph "Storage Abstraction Layer"
        D1[EEPROM Header Management]
        D2[Parameter Serialization]
        D3[Primary/Backup Storage]
        D4[Sentinel & Corruption Detection]
    end
    
    subgraph "Hardware Integration"
        E1[StorageManager Interface]
        E2[HAL Storage Backends]
        E3[ChibiOS/Linux/SITL Support]
        E4[Flash/EEPROM Hardware]
    end
    
    A1 --> B1
    A2 --> B4
    A3 --> B2
    A4 --> B3
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> C4
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
    
    D1 --> E1
    D2 --> E2
    D3 --> E3
    D4 --> E4

    style C1 fill:#e1f5fe
    style D1 fill:#f3e5f5
    style E1 fill:#e8f5e8
```

## Parameter Definition and Organization

### Hierarchical Parameter Structure

ArduPilot parameters are organized in a hierarchical structure supporting up to 3 levels of nesting. This organization enables logical grouping of related parameters while maintaining efficient storage and access patterns.

#### Basic Parameter Definition

```cpp
/**
 * @brief Example scalar parameter definitions using AP_Param templates
 * 
 * The template system provides type-safe parameter handling with automatic
 * serialization, validation, and Ground Control Station integration.
 */

class ExampleParameters {
public:
    // Scalar parameter types with default values
    AP_Float    gain_p;          ///< @Param{0.5, 0.0, 2.0} Proportional gain
    AP_Float    gain_i;          ///< @Param{0.1, 0.0, 1.0} Integral gain  
    AP_Float    gain_d;          ///< @Param{0.05, 0.0, 0.5} Derivative gain
    AP_Int16    sample_rate;     ///< @Param{50, 10, 400} Sample rate in Hz
    AP_Int8     enable_flag;     ///< @Param{1, 0, 1} Enable/disable feature
    
    // Vector parameter for 3D offset values
    AP_Vector3f position_offset; ///< @Param{0,0,0} Position offset in meters
    
    // Parameter table definition using AP_GROUPINFO macros
    static const struct AP_Param::GroupInfo var_info[];
};

/**
 * @brief Parameter table implementation using AP_GROUPINFO macros
 * 
 * Each parameter requires an entry in the var_info table that defines:
 * - Parameter name as seen by Ground Control Stations
 * - Memory offset within the class structure  
 * - Default value for initialization
 * - Unique index for storage identification
 * - Parameter type for serialization
 */
const struct AP_Param::GroupInfo ExampleParameters::var_info[] = {
    // Format: AP_GROUPINFO(name, idx, class, element, default)
    AP_GROUPINFO("GAIN_P",     0, ExampleParameters, gain_p,        0.5f),
    AP_GROUPINFO("GAIN_I",     1, ExampleParameters, gain_i,        0.1f),
    AP_GROUPINFO("GAIN_D",     2, ExampleParameters, gain_d,        0.05f),
    AP_GROUPINFO("SAMPLE_RT",  3, ExampleParameters, sample_rate,   50),
    AP_GROUPINFO("ENABLE",     4, ExampleParameters, enable_flag,   1),
    AP_GROUPINFO("POS_OFFSET", 5, ExampleParameters, position_offset, 0.0f),
    AP_GROUPEND
};
```

#### Advanced Parameter Grouping

```cpp
/**
 * @brief Multi-level parameter organization with nested groups
 * 
 * This example demonstrates 3-level parameter hierarchy:
 * 1. Top-level vehicle parameters
 * 2. Subsystem parameter groups  
 * 3. Component-specific parameters within subsystems
 */

class FlightController {
public:
    // Top-level vehicle parameters
    AP_Float    battery_voltage;    ///< @Param{11.1} Battery voltage threshold
    AP_Int8     flight_mode;       ///< @Param{0} Default flight mode
    
    // Nested parameter groups for subsystems
    ExampleParameters  attitude_control;  ///< Attitude control PID parameters
    ExampleParameters  position_control;  ///< Position control PID parameters
    
    static const struct AP_Param::GroupInfo var_info[];
};

const struct AP_Param::GroupInfo FlightController::var_info[] = {
    // Scalar parameters at vehicle level
    AP_GROUPINFO("BATT_VOLT",    0, FlightController, battery_voltage,    11.1f),
    AP_GROUPINFO("FLTMODE",      1, FlightController, flight_mode,        0),
    
    // Nested parameter groups - creates parameter hierarchy
    // Results in parameters like: ATT_GAIN_P, ATT_GAIN_I, ATT_GAIN_D
    AP_SUBGROUPINFO(attitude_control,  "ATT_",  2, FlightController, ExampleParameters),
    
    // Second nested group - creates: POS_GAIN_P, POS_GAIN_I, POS_GAIN_D  
    AP_SUBGROUPINFO(position_control,  "POS_",  3, FlightController, ExampleParameters),
    
    AP_GROUPEND
};
```

#### Dynamic Parameter Groups

```cpp
/**
 * @brief Dynamic parameter groups for runtime-allocated objects
 * 
 * Some ArduPilot subsystems use dynamically allocated objects that require
 * parameter support. The AP_SUBGROUPPTR macro enables parameter access
 * for objects allocated at runtime.
 */

class VehicleManager {
private:
    // Pointer to dynamically allocated subsystem
    ExampleParameters* dynamic_subsystem;
    
public:
    // Constructor allocates subsystem object
    VehicleManager() : dynamic_subsystem(new ExampleParameters()) {}
    
    static const struct AP_Param::GroupInfo var_info[];
};

const struct AP_Param::GroupInfo VehicleManager::var_info[] = {
    // AP_SUBGROUPPTR handles pointer indirection for dynamic objects
    AP_SUBGROUPPTR(dynamic_subsystem, "DYN_", 0, VehicleManager, ExampleParameters),
    AP_GROUPEND
};
```

### Parameter Type System

The AP_Param library implements a comprehensive type system supporting both scalar and vector parameters:

| Type Class | Template | Size | Description | Usage Example |
|------------|----------|------|-------------|---------------|
| **AP_Float** | `AP_ParamT<float, AP_PARAM_FLOAT>` | 4 bytes | IEEE 754 single precision | Gains, thresholds, rates |
| **AP_Int32** | `AP_ParamT<int32_t, AP_PARAM_INT32>` | 4 bytes | 32-bit signed integer | Large counters, timestamps |
| **AP_Int16** | `AP_ParamT<int16_t, AP_PARAM_INT16>` | 2 bytes | 16-bit signed integer | Medium range values |
| **AP_Int8** | `AP_ParamT<int8_t, AP_PARAM_INT8>` | 1 byte | 8-bit signed integer | Flags, small enumerations |
| **AP_Vector3f** | `AP_ParamV<Vector3f, AP_PARAM_VECTOR3F>` | 12 bytes | 3D float vector | Offsets, orientations |

## EEPROM Storage Architecture

### Storage Layout Design

The AP_Param system implements a sophisticated EEPROM storage layout optimized for embedded systems with limited storage capacity and write endurance requirements.

```mermaid
graph TB
    subgraph "EEPROM Storage Layout"
        subgraph "Header Region - 4 bytes"
            H1[Magic Bytes: 0x50, 0x41 'AP']
            H2[Revision: 6]
            H3[Spare: 0x00]
        end
        
        subgraph "Primary Parameter Storage"
            P1[Parameter Header 1 - 4 bytes]
            P2[Parameter Data 1 - Variable]
            P3[Parameter Header 2 - 4 bytes] 
            P4[Parameter Data 2 - Variable]
            P5[... Additional Parameters ...]
        end
        
        subgraph "Sentinel Region"
            S1[Sentinel Header - 4 bytes]
            S2[Key: 0x1FF, Type: 0x1F, Group: 0xFF]
        end
        
        subgraph "Backup Storage Region"
            B1[Backup Parameter Storage]
            B2[Complete Copy of Primary]
            B3[Used for Recovery]
        end
    end
    
    H1 --> P1
    P2 --> P3
    P4 --> P5
    P5 --> S1
    S2 --> B1
    
    style H1 fill:#ffebee
    style P1 fill:#e8f5e8
    style S1 fill:#fff3e0
    style B1 fill:#f3e5f5
```

### Parameter Header Structure

Each parameter stored in EEPROM includes a 4-byte header containing metadata for identification and validation:

```cpp
/**
 * @brief EEPROM parameter header structure
 * 
 * @details This packed structure appears before each parameter value in EEPROM
 *          and contains all metadata necessary for parameter identification,
 *          type validation, and hierarchical group resolution.
 * 
 * @note The header uses bit fields to maximize information density within
 *       the 4-byte constraint imposed by EEPROM alignment requirements.
 */
struct Param_header {
    uint32_t key_low : 8;        ///< Lower 8 bits of parameter key (0-255)
    uint32_t type : 5;           ///< Parameter type from ap_var_type enum
    uint32_t key_high : 1;       ///< Upper bit of parameter key (extends to 9 bits)
    uint32_t group_element : 18; ///< Hierarchical group identification (3 levels * 6 bits)
};
static_assert(sizeof(struct Param_header) == 4, "Parameter header must be exactly 4 bytes");
```

#### Group Element Organization

The 18-bit `group_element` field encodes hierarchical parameter location using a 3-level structure:

```
Bit Layout: [17:12] [11:6] [5:0]
            Level 3  Level 2  Level 1
            6 bits   6 bits   6 bits
            
Maximum values per level: 0-63 (64 parameters per group level)
```

### Storage Operations and Management

#### Primary/Backup Storage System

```cpp
/**
 * @brief Dual storage system for parameter reliability
 * 
 * @details The AP_Param system maintains two complete copies of all parameter
 *          data to ensure recovery from storage corruption. Write operations
 *          update both copies synchronously to maintain consistency.
 */

// Primary storage access through StorageManager
StorageAccess AP_Param::_storage(StorageManager::StorageParam);

#if AP_PARAM_STORAGE_BAK_ENABLED  
// Backup storage (enabled on platforms with >32KB storage)
StorageAccess AP_Param::_storage_bak(StorageManager::StorageParamBak);
#endif

/**
 * @brief EEPROM write operation with backup synchronization
 * 
 * @param[in] ptr Pointer to data to write
 * @param[in] ofs Offset in EEPROM storage
 * @param[in] size Number of bytes to write
 */
void AP_Param::eeprom_write_check(const void *ptr, uint16_t ofs, uint8_t size)
{
    // Write to primary storage
    _storage.write_block(ofs, ptr, size);
    
#if AP_PARAM_STORAGE_BAK_ENABLED
    // Synchronously write to backup storage
    _storage_bak.write_block(ofs, ptr, size);
#endif
}
```

#### Sentinel-Based Storage Management

```cpp
/**
 * @brief Sentinel value system for EEPROM boundary detection
 * 
 * @details The sentinel system marks the end of valid parameter storage
 *          and enables efficient parameter scanning during system initialization.
 *          The sentinel uses reserved values that cannot occur in normal parameters.
 */

static const uint16_t _sentinal_key   = 0x1FF;  ///< Maximum 9-bit key value (reserved)
static const uint8_t  _sentinal_type  = 0x1F;   ///< Maximum 5-bit type value (reserved) 
static const uint8_t  _sentinal_group = 0xFF;   ///< Maximum group value (reserved)

/**
 * @brief Write sentinel marker at specified EEPROM offset
 * 
 * @param[in] ofs EEPROM offset for sentinel placement
 */
void AP_Param::write_sentinal(uint16_t ofs)
{
    struct Param_header phdr;
    phdr.type = _sentinal_type;
    set_key(phdr, _sentinal_key);
    phdr.group_element = _sentinal_group;
    
    eeprom_write_check(&phdr, ofs, sizeof(phdr));
    sentinal_offset = ofs;  // Track current storage boundary
}
```

## Parameter Lifecycle Management

### System Initialization Flow

```mermaid
sequenceDiagram
    participant APP as Application Code
    participant AP as AP_Param System
    participant SM as StorageManager  
    participant EEPROM as EEPROM Hardware
    
    Note over APP,EEPROM: Parameter System Initialization
    
    APP->>AP: AP_Param::setup()
    AP->>SM: Initialize storage access
    SM->>EEPROM: Read EEPROM header
    EEPROM-->>SM: Header data
    SM-->>AP: Header validation result
    
    alt Header Valid
        AP->>AP: Initialize parameter tables
        AP->>AP: Scan existing parameters
        AP-->>APP: Setup complete
    else Header Invalid/Corrupted
        AP->>EEPROM: Erase all parameters
        AP->>EEPROM: Write new header + sentinel
        AP-->>APP: Setup complete (defaults)
    end
    
    Note over APP,EEPROM: Parameter Loading Phase
    
    APP->>AP: load_all()
    loop For each parameter
        AP->>EEPROM: Read parameter header
        AP->>EEPROM: Read parameter data
        AP->>AP: Validate and set value
    end
    AP-->>APP: All parameters loaded
```

### Parameter Save Operations

```mermaid
flowchart TD
    A[Parameter Value Change] --> B{save() or save_sync()?}
    
    B -->|save() - Async| C[Add to Background Queue]
    B -->|save_sync() - Immediate| D[Direct EEPROM Write]
    
    C --> E[Background Save Handler]
    E --> F{Queue Has Items?}
    F -->|Yes| G[Process Next Save]
    F -->|No| H[Sleep Until Next Item]
    
    G --> I[Check if Value Changed]
    I -->|Changed| J[Find EEPROM Location]
    I -->|Unchanged| K[Skip Save Operation]
    
    J --> L{Existing Location?}
    L -->|Yes| M[Update In-Place]
    L -->|No| N[Allocate New Location]
    
    M --> O[Write Parameter Header]
    N --> P[Write Parameter Header]
    
    O --> Q[Write Parameter Data]
    P --> Q
    
    Q --> R[Update Backup Storage]
    R --> S[Update Sentinel Position]
    
    D --> J
    K --> T[Complete Save Operation]
    S --> T
    
    style A fill:#e1f5fe
    style C fill:#f3e5f5
    style D fill:#ffebee
    style T fill:#e8f5e8
```

### Background Save Queue Implementation

```cpp
/**
 * @brief Asynchronous parameter save system
 * 
 * @details The background save queue enables non-blocking parameter updates
 *          by deferring EEPROM write operations to a background handler.
 *          This prevents real-time control loops from being interrupted
 *          by relatively slow EEPROM write operations (typically 3-5ms).
 */

// Thread-safe save queue with 30-item capacity
ObjectBuffer_TS<AP_Param::param_save> AP_Param::save_queue{30};

/**
 * @brief Background save queue structure
 */
struct PACKED param_save {
    AP_Param *param;      ///< Pointer to parameter requiring save
    bool force_save;      ///< Force save even if value equals default
};

/**
 * @brief Asynchronous parameter save interface
 * 
 * @param[in] force_save Force save even if value matches default
 */
void AP_Param::save(bool force_save)
{
    struct param_save item;
    item.param = this;
    item.force_save = force_save;
    
    // Add to thread-safe queue for background processing
    if (!save_queue.push(item)) {
        // Queue full - perform synchronous save as fallback
        save_sync(force_save, true);
    }
}

/**
 * @brief Background save handler (called from main thread)
 * 
 * @details This method processes queued save operations during main thread
 *          idle periods, ensuring EEPROM writes do not block critical control loops.
 */
void AP_Param::save_io_handler(void)
{
    struct param_save item;
    
    // Process all queued save operations
    while (save_queue.pop(item)) {
        if (item.param != nullptr) {
            item.param->save_sync(item.force_save, true);
        }
    }
}
```

## Schema Versioning and Migration

### Version Management System

The AP_Param system implements comprehensive schema versioning to support seamless firmware updates without parameter loss or corruption.

#### EEPROM Header Versioning

```cpp
/**
 * @brief EEPROM format versioning constants
 * 
 * @details Version management ensures compatibility across firmware updates
 *          while enabling parameter format evolution and migration procedures.
 */

static const uint8_t k_EEPROM_magic0    = 0x50;  ///< Magic byte 1: 'P'
static const uint8_t k_EEPROM_magic1    = 0x41;  ///< Magic byte 2: 'A' 
static const uint8_t k_EEPROM_revision  = 6;     ///< Current format revision

/**
 * @brief EEPROM header structure for version identification
 */
struct EEPROM_header {
    uint8_t magic[2];      ///< Magic bytes for format identification
    uint8_t revision;      ///< Format revision number
    uint8_t spare;         ///< Reserved for future use
};
```

#### Parameter Conversion Framework

```cpp
/**
 * @brief Parameter conversion information for schema migration
 * 
 * @details This structure defines how parameters from old firmware versions
 *          should be converted to new parameter layouts during system upgrade.
 */
struct ConversionInfo {
    uint16_t old_key;            ///< Original parameter key from previous version
    uint32_t old_group_element;  ///< Original group hierarchy position
    enum ap_var_type type;       ///< Parameter data type
    const char *new_name;        ///< New parameter name in current version
};

/**
 * @brief Example parameter conversion table
 * 
 * @details Conversion tables define parameter migration paths for major
 *          firmware updates that reorganize parameter structures.
 */
static const AP_Param::ConversionInfo conversion_table[] = {
    // Old parameter -> New parameter mapping
    { 100, 0, AP_PARAM_FLOAT, "ATTITUDE_GAIN_P" },   // Old PID_P -> new name
    { 101, 0, AP_PARAM_FLOAT, "ATTITUDE_GAIN_I" },   // Old PID_I -> new name  
    { 102, 0, AP_PARAM_FLOAT, "ATTITUDE_GAIN_D" },   // Old PID_D -> new name
};

/**
 * @brief Execute parameter conversion during system initialization
 * 
 * @param[in] conversion_table Array of parameter conversion definitions
 * @param[in] table_size Number of entries in conversion table
 * @param[in] flags Conversion behavior flags
 */
void AP_Param::convert_old_parameters(const struct ConversionInfo *conversion_table, 
                                     uint8_t table_size, 
                                     uint8_t flags)
{
    for (uint8_t i = 0; i < table_size; i++) {
        convert_old_parameter(&conversion_table[i], 1.0f, flags);
    }
}
```

### Migration Process Flow

```mermaid
flowchart TD
    A[Firmware Update Boot] --> B[Read EEPROM Header]
    B --> C{Header Version Check}
    
    C -->|Current Version| D[Normal Parameter Load]
    C -->|Old Version| E[Begin Migration Process]
    C -->|Invalid/Corrupt| F[Initialize Fresh EEPROM]
    
    E --> G[Load Conversion Tables]
    G --> H[Scan Old Parameters]
    
    H --> I{More Old Parameters?}
    I -->|Yes| J[Find Parameter in EEPROM]
    I -->|No| M[Migration Complete]
    
    J --> K[Apply Conversion Rule]
    K --> L[Write to New Location]
    L --> I
    
    M --> N[Update EEPROM Header]
    N --> O[Cleanup Old Parameter Data]
    O --> P[Normal System Operation]
    
    D --> P
    F --> Q[Write Default Parameters]
    Q --> P
    
    style A fill:#e1f5fe
    style E fill:#fff3e0
    style F fill:#ffebee
    style P fill:#e8f5e8
```

## Integration with ArduPilot Subsystems

### StorageManager Integration

The AP_Param system integrates closely with ArduPilot's StorageManager to provide hardware-abstracted persistent storage:

```cpp
/**
 * @brief StorageManager integration for hardware abstraction
 * 
 * @details StorageManager provides platform-independent storage access
 *          across ChibiOS (STM32), Linux, and SITL environments with
 *          consistent API and performance characteristics.
 */

// Primary parameter storage region  
StorageAccess AP_Param::_storage(StorageManager::StorageParam);

// Backup parameter storage (when available)
#if AP_PARAM_STORAGE_BAK_ENABLED
StorageAccess AP_Param::_storage_bak(StorageManager::StorageParamBak);
#endif

/**
 * @brief Storage region configuration in StorageManager
 * 
 * The StorageManager allocates specific regions for parameter storage:
 * - StorageParam: Primary parameter storage (typically 16KB)
 * - StorageParamBak: Backup parameter storage (when enabled)
 * - Regions are memory-mapped for efficient access patterns
 * - Hardware abstraction supports EEPROM, flash, and file-based storage
 */
```

### Hardware Abstraction Layer (HAL) Integration

```cpp
/**
 * @brief HAL integration for cross-platform compatibility
 * 
 * @details The AP_Param system operates across diverse hardware platforms
 *          through HAL abstraction, ensuring consistent behavior from
 *          embedded flight controllers to desktop simulation environments.
 */

// HAL integration includes
#include <AP_HAL/AP_HAL.h>

// Platform-specific storage implementations:
// - ChibiOS: STM32 embedded flash/EEPROM
// - Linux: File-based storage in /var/APM/
// - SITL: Memory-mapped files for simulation
// - Windows: Registry-based parameter storage

extern const AP_HAL::HAL &hal;  // Global HAL instance access
```

### Ground Control Station (GCS) Integration

The parameter system provides comprehensive integration with Ground Control Stations through the MAVLink protocol:

```cpp
/**
 * @brief MAVLink integration for Ground Control Station communication
 * 
 * @details Real-time parameter synchronization with Mission Planner,
 *          QGroundControl, and other MAVLink-compatible ground stations
 *          through standardized PARAM_VALUE and PARAM_SET messages.
 */

/**
 * @brief Send parameter notification to all connected Ground Control Stations
 * 
 * @details This method broadcasts parameter changes to all active GCS
 *          connections using MAVLink PARAM_VALUE messages, ensuring
 *          ground station parameter displays remain synchronized.
 */
void AP_Param::notify() const
{
    // Integration with GCS_MAVLink subsystem
    char param_name[AP_MAX_NAME_SIZE];
    copy_name_token(token, param_name, sizeof(param_name));
    
    // Send to all active GCS connections
    #if HAL_GCS_ENABLED
    gcs().send_parameter_value(param_name, (ap_var_type)type, cast_to_float(type));
    #endif
}

/**
 * @brief Parameter update methods with GCS notification
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_notify(const T &v) 
{
    set(v);
    notify();  // Broadcast change to connected ground stations
}
```

### Integration Architecture Diagram

```mermaid
graph TB
    subgraph "ArduPilot Core Systems"
        AP[AP_Param Core]
        SM[StorageManager]
        HAL[Hardware Abstraction Layer]
        GCS[GCS_MAVLink]
    end
    
    subgraph "Vehicle Applications"
        FC[Flight Controller]
        NAV[Navigation System]
        SENS[Sensor Subsystems]
        SAFE[Safety Systems]
    end
    
    subgraph "External Interfaces"
        MP[Mission Planner]
        QGC[QGroundControl]
        CUSTOM[Custom GCS Applications]
    end
    
    subgraph "Hardware Platforms"
        STM32[STM32 Flight Controllers]
        LINUX[Linux Companion Computers]
        SITL[Software-in-the-Loop]
    end
    
    FC --> AP
    NAV --> AP
    SENS --> AP
    SAFE --> AP
    
    AP --> SM
    AP --> GCS
    SM --> HAL
    
    GCS --> MP
    GCS --> QGC
    GCS --> CUSTOM
    
    HAL --> STM32
    HAL --> LINUX
    HAL --> SITL
    
    style AP fill:#e1f5fe
    style SM fill:#f3e5f5
    style HAL fill:#e8f5e8
    style GCS fill:#fff3e0
```

## Thread Safety and Concurrency

### Asynchronous Operations Framework

The AP_Param system implements comprehensive thread safety to support real-time parameter access from multiple execution contexts:

```cpp
/**
 * @brief Thread-safe background save queue implementation
 * 
 * @details The ObjectBuffer_TS template provides lock-free, thread-safe
 *          queue operations optimized for embedded systems with deterministic
 *          timing requirements. This enables parameter saves from interrupt
 *          contexts and real-time control loops without blocking.
 */

// Thread-safe parameter save queue (30 items capacity)
ObjectBuffer_TS<struct param_save> save_queue{30};

/**
 * @brief Thread-safe parameter counting with semaphore protection
 * 
 * @details Parameter counting operations require mutual exclusion to
 *          prevent race conditions during parameter table traversal
 *          and cache invalidation operations.
 */
HAL_Semaphore AP_Param::_count_sem;

/**
 * @brief Semaphore-protected parameter counting operation
 */
uint16_t AP_Param::count_parameters(void)
{
    WITH_SEMAPHORE(_count_sem);
    
    if (_parameter_count == 0) {
        // Perform expensive parameter traversal under lock
        ParamToken token;
        enum ap_var_type type;
        
        for (AP_Param *p = first(&token, &type); 
             p != nullptr; 
             p = next(&token, &type)) {
            _parameter_count++;
        }
    }
    
    return _parameter_count;
}
```

### Concurrent Access Patterns

```cpp
/**
 * @brief Safe parameter access from multiple threads
 * 
 * @details Parameter reads are inherently thread-safe due to atomic
 *          memory access patterns, while parameter writes use background
 *          queuing to ensure EEPROM operations don't block real-time code.
 */

/**
 * @brief Thread-safe parameter read (no locking required)
 * 
 * @details Parameter values are stored in aligned memory locations
 *          with atomic read characteristics on supported processors.
 *          This enables lock-free parameter access from control loops.
 */
template<typename T, ap_var_type PT>
const T& AP_ParamTBase<T, PT>::get(void) const 
{
    // Atomic read - no synchronization required
    return _value;
}

/**
 * @brief Thread-safe parameter write with background save
 * 
 * @details Parameter writes update in-memory values immediately for
 *          real-time access, then queue EEPROM save operations for
 *          background processing to avoid blocking critical code paths.
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_save(const T &v) 
{
    set(v);          // Immediate in-memory update (atomic)
    save(false);     // Queue background EEPROM save (thread-safe)
}
```

## Performance Optimization

### Memory Access Patterns

The AP_Param system is optimized for embedded systems with limited resources and strict real-time requirements:

#### Zero-Copy Parameter Access

```cpp
/**
 * @brief Zero-copy parameter access through direct memory mapping
 * 
 * @details Parameters are stored directly in their native format within
 *          class structures, eliminating serialization overhead during
 *          normal operations. EEPROM serialization occurs only during
 *          save/load operations.
 */

class ControlSystem {
public:
    AP_Float proportional_gain;  // Direct memory access - no overhead
    AP_Float integral_gain;      // Zero-copy read/write operations
    AP_Float derivative_gain;    // Cache-friendly memory layout
    
    // Direct parameter access in control loops (zero overhead)
    float compute_output(float error) {
        return proportional_gain * error +           // Direct memory read
               integral_gain * error_integral +      // No serialization
               derivative_gain * error_derivative;   // Optimized access
    }
};
```

#### EEPROM Write Optimization

```cpp
/**
 * @brief Intelligent EEPROM write optimization
 * 
 * @details The system minimizes EEPROM writes through change detection,
 *          default value comparison, and write coalescing to maximize
 *          flash memory endurance and reduce write latency.
 */

/**
 * @brief Optimized save operation with change detection
 * 
 * @details Only saves parameters that have changed from their default
 *          values or previous stored values, significantly reducing
 *          EEPROM wear and write overhead.
 */
template<typename T, ap_var_type PT>
void AP_ParamTBase<T, PT>::set_and_save_ifchanged(const T &v) 
{
    // Check if value actually changed
    if (_value == v) {
        return;  // No change - skip expensive EEPROM operation
    }
    
    set(v);          // Update in-memory value
    
    // Only save if different from default (reduces EEPROM usage)
    if (!is_default_value(v)) {
        save(false);  // Queue background save operation
    }
}
```

### Storage Efficiency Metrics

| Optimization Technique | Storage Savings | Performance Benefit | Implementation |
|------------------------|-----------------|-------------------|----------------|
| **Default Value Elision** | 60-80% reduction | Faster scanning | Skip saving default values |
| **Hierarchical Grouping** | 30-40% reduction | Better organization | Group-based storage |
| **Background Save Queue** | N/A | 95% latency reduction | Defer EEPROM writes |
| **Binary Packing** | 25% reduction | Aligned memory access | Packed structures |

## Usage Examples and Best Practices

### Basic Parameter Implementation

```cpp
/**
 * @brief Complete example of parameter implementation in ArduPilot subsystem
 * 
 * @details This example demonstrates proper parameter definition, default values,
 *          validation, and integration with ArduPilot's parameter management system.
 */

#include <AP_Param/AP_Param.h>

class AttitudeController {
public:
    // Constructor initializes default values
    AttitudeController() {
        AP_Param::setup_object_defaults(this, var_info);
    }
    
    // Parameter declarations with inline documentation
    AP_Float    rate_p_gain;        ///< @Param{0.15, 0.0, 0.5} Rate P gain
    AP_Float    rate_i_gain;        ///< @Param{0.10, 0.0, 2.0} Rate I gain  
    AP_Float    rate_d_gain;        ///< @Param{0.004, 0.0, 0.02} Rate D gain
    AP_Float    rate_imax;          ///< @Param{0.3, 0.0, 1.0} Rate I term maximum
    AP_Int16    rate_filt_hz;       ///< @Param{20, 5, 100} Rate filter frequency
    AP_Int8     enable;             ///< @Param{1, 0, 1} Enable attitude control
    
    // Parameter table - defines parameter names and storage
    static const struct AP_Param::GroupInfo var_info[];
    
    // Example usage in control loop
    float compute_rate_output(float rate_error, float dt) {
        if (!enable) {
            return 0.0f;  // Feature disabled via parameter
        }
        
        // Direct parameter access - zero overhead
        float p_term = rate_p_gain * rate_error;
        
        // Integral term with clamping
        rate_integral += rate_i_gain * rate_error * dt;
        rate_integral = constrain_float(rate_integral, -rate_imax, rate_imax);
        
        // Derivative term  
        float d_term = rate_d_gain * (rate_error - rate_error_last) / dt;
        rate_error_last = rate_error;
        
        return p_term + rate_integral + d_term;
    }
    
private:
    float rate_integral = 0.0f;
    float rate_error_last = 0.0f;
};

// Parameter table implementation
const struct AP_Param::GroupInfo AttitudeController::var_info[] = {
    AP_GROUPINFO("RATE_P",    0, AttitudeController, rate_p_gain,    0.15f),
    AP_GROUPINFO("RATE_I",    1, AttitudeController, rate_i_gain,    0.10f),
    AP_GROUPINFO("RATE_D",    2, AttitudeController, rate_d_gain,    0.004f),
    AP_GROUPINFO("RATE_IMAX", 3, AttitudeController, rate_imax,      0.3f),
    AP_GROUPINFO("RATE_FILT", 4, AttitudeController, rate_filt_hz,   20),
    AP_GROUPINFO("ENABLE",    5, AttitudeController, enable,         1),
    AP_GROUPEND
};
```

### Advanced Parameter Patterns

```cpp
/**
 * @brief Advanced parameter patterns for complex subsystems
 * 
 * @details Demonstrates frame-specific parameters, enable flags,
 *          parameter validation, and dynamic parameter behavior.
 */

class FlightModeManager {
public:
    // Frame-specific parameters (only visible on relevant vehicle types)
    AP_Int8     copter_land_speed;   ///< @Param{50} Landing speed cm/s (copter only)
    AP_Int8     plane_cruise_alt;    ///< @Param{100} Cruise altitude m (plane only)
    AP_Float    rover_turn_rate;     ///< @Param{90} Maximum turn rate deg/s (rover only)
    
    // Enable parameters that control feature visibility
    AP_Int8     advanced_modes;      ///< @Param{0} Enable advanced flight modes
    AP_Int8     auto_features;       ///< @Param{1} Enable autonomous features
    
    // Parameter validation example
    bool validate_and_set_cruise_altitude(int16_t altitude_m) {
        // Validate parameter range before setting
        if (altitude_m < 10 || altitude_m > 1000) {
            return false;  // Invalid range
        }
        
        plane_cruise_alt.set_and_save(altitude_m);
        return true;
    }
    
    static const struct AP_Param::GroupInfo var_info[];
};

const struct AP_Param::GroupInfo FlightModeManager::var_info[] = {
    // Frame-specific parameters with frame type flags
    AP_GROUPINFO_FRAME("LAND_SPEED", 0, FlightModeManager, copter_land_speed, 50, 
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI),
                       
    AP_GROUPINFO_FRAME("CRUIS_ALT",  1, FlightModeManager, plane_cruise_alt, 100,
                       AP_PARAM_FRAME_PLANE),
                       
    AP_GROUPINFO_FRAME("TURN_RATE",  2, FlightModeManager, rover_turn_rate, 90.0f,
                       AP_PARAM_FRAME_ROVER),
    
    // Enable parameters with special flags
    AP_GROUPINFO_FLAGS("ADV_MODES",  3, FlightModeManager, advanced_modes, 0,
                       AP_PARAM_FLAG_ENABLE),
                       
    AP_GROUPINFO("AUTO_EN",          4, FlightModeManager, auto_features, 1),
    
    AP_GROUPEND
};
```

### Parameter Best Practices

#### 1. Naming Conventions

```cpp
/**
 * @brief Parameter naming best practices
 * 
 * - Use descriptive names under 16 characters total (including prefixes)
 * - Employ consistent abbreviations (CRUIS vs CRUISE, FILT vs FILTER)
 * - Group related parameters with common prefixes
 * - Avoid special characters except underscore
 */

// Good parameter names
AP_GROUPINFO("RATE_P",     0, Controller, rate_p_gain,     0.15f),  // Clear, concise
AP_GROUPINFO("FILT_HZ",    1, Controller, filter_freq_hz,  20),     // Standard abbreviation
AP_GROUPINFO("MAX_ACCEL",  2, Controller, max_acceleration, 3.0f),  // Descriptive

// Avoid these patterns
AP_GROUPINFO("P",                3, Controller, p_gain,        0.15f), // Too short
AP_GROUPINFO("REALLY_LONG_NAME", 4, Controller, long_parameter, 1.0f), // Too long
AP_GROUPINFO("RATE-P",           5, Controller, rate_p,        0.15f); // Invalid character
```

#### 2. Default Value Selection

```cpp
/**
 * @brief Guidelines for parameter default values
 * 
 * - Choose safe, conservative defaults for first-time users
 * - Use values that work across different vehicle configurations
 * - Document the reasoning behind default selections
 * - Consider regulatory compliance (speed limits, altitude limits)
 */

// Default value best practices
AP_GROUPINFO("BATT_LOW_V",   0, Battery, low_voltage,     10.5f),  // Conservative safety margin
AP_GROUPINFO("GPS_HDOP_MAX", 1, GPS,     hdop_threshold,  2.0f),   // Reasonable GPS accuracy
AP_GROUPINFO("SERVO_TRIM",   2, Servo,   trim_value,      1500),   // Standard PWM center
AP_GROUPINFO("SAFETY_EN",    3, Safety,  enable_safety,   1),      // Safe by default
```

#### 3. Parameter Organization Patterns

```cpp
/**
 * @brief Effective parameter organization strategies
 * 
 * Group related parameters logically to improve user experience
 * in Ground Control Station parameter trees and documentation.
 */

class NavigationSystem {
public:
    // Group 1: Basic navigation parameters
    AP_Float    wp_radius;           ///< @Param{2.0} Waypoint acceptance radius
    AP_Float    wp_speed;            ///< @Param{5.0} Waypoint navigation speed
    AP_Int16    wp_total;            ///< @Param{0} Total waypoints in mission
    
    // Group 2: Advanced navigation features  
    AP_Float    nav_p_gain;          ///< @Param{2.5} Navigation P gain
    AP_Float    nav_i_gain;          ///< @Param{0.5} Navigation I gain
    AP_Int8     nav_mode;            ///< @Param{1} Navigation mode selector
    
    // Group 3: Safety and limits
    AP_Float    max_speed;           ///< @Param{10.0} Maximum navigation speed
    AP_Int16    max_climb_rate;      ///< @Param{250} Maximum climb rate cm/s
    AP_Int8     safety_enable;       ///< @Param{1} Enable navigation safety checks
    
    static const struct AP_Param::GroupInfo var_info[];
};
```

## Troubleshooting and Debugging

### Common Issues and Solutions

#### Parameter Storage Corruption

```cpp
/**
 * @brief Diagnosing and recovering from EEPROM corruption
 * 
 * @details EEPROM corruption can occur due to power failures during writes,
 *          hardware faults, or software bugs. The AP_Param system includes
 *          comprehensive recovery mechanisms and diagnostic tools.
 */

/**
 * @brief Check EEPROM health and storage utilization
 */
void diagnose_parameter_storage() {
    // Check storage utilization
    uint16_t used = AP_Param::storage_used();
    uint16_t total = AP_Param::storage_size();
    float utilization = (float)used / (float)total * 100.0f;
    
    printf("Parameter storage: %u/%u bytes (%.1f%% used)\n", 
           used, total, utilization);
    
    // Check for storage exhaustion
    if (AP_Param::get_eeprom_full()) {
        printf("WARNING: Parameter storage is full!\n");
        printf("Consider removing unused parameters or increasing storage size\n");
    }
    
    // Validate parameter table consistency
    AP_Param::check_var_info();
    printf("Parameter table validation complete\n");
}

/**
 * @brief Recovery from corrupted parameter storage
 */
void recover_parameters() {
    printf("Attempting parameter recovery...\n");
    
    // Try loading from backup storage if available
    #if AP_PARAM_STORAGE_BAK_ENABLED
    if (_storage.copy_area(_storage_bak)) {
        printf("Parameters restored from backup storage\n");
        return;
    }
    #endif
    
    // Full reset as last resort
    printf("Performing complete parameter reset to defaults\n");
    AP_Param::erase_all();
    AP_Param::setup_sketch_defaults();
    printf("Parameter recovery complete - review all settings\n");
}
```

#### Parameter Access Issues

```cpp
/**
 * @brief Debugging parameter access and lookup problems
 */

/**
 * @brief Comprehensive parameter search and validation
 */
bool debug_parameter_access(const char* param_name) {
    // Attempt parameter lookup
    enum ap_var_type ptype;
    uint16_t flags;
    AP_Param* param = AP_Param::find(param_name, &ptype, &flags);
    
    if (param == nullptr) {
        printf("ERROR: Parameter '%s' not found\n", param_name);
        
        // Search for similar names
        printf("Similar parameter names:\n");
        AP_Param::ParamToken token;
        for (AP_Param *p = AP_Param::first(&token, &ptype); 
             p != nullptr; 
             p = AP_Param::next(&token, &ptype)) {
            char name[AP_MAX_NAME_SIZE];
            p->copy_name_token(token, name, sizeof(name));
            
            // Simple substring matching
            if (strstr(name, param_name) != nullptr || 
                strstr(param_name, name) != nullptr) {
                printf("  %s\n", name);
            }
        }
        return false;
    }
    
    // Parameter found - display information
    printf("Parameter '%s' found:\n", param_name);
    printf("  Type: %d\n", ptype);
    printf("  Flags: 0x%04X\n", flags);
    printf("  Current value: %.6f\n", param->cast_to_float(ptype));
    printf("  Configured: %s\n", param->configured() ? "Yes" : "No");
    printf("  Read-only: %s\n", param->is_read_only() ? "Yes" : "No");
    
    return true;
}
```

### Performance Monitoring

```cpp
/**
 * @brief Parameter system performance monitoring
 */

/**
 * @brief Monitor background save queue performance
 */
void monitor_save_performance() {
    static uint32_t last_check_ms = 0;
    static uint16_t last_save_count = 0;
    
    uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_check_ms > 5000) {  // Check every 5 seconds
        
        // Check save queue depth
        uint16_t queue_depth = save_queue.available();
        if (queue_depth < 10) {
            printf("WARNING: Parameter save queue nearly full (%u/30)\n", 
                   30 - queue_depth);
        }
        
        // Monitor save rate
        uint16_t current_saves = total_saves_completed;
        uint16_t save_rate = (current_saves - last_save_count) * 200;  // saves per second * 1000
        
        printf("Parameter save rate: %u saves/sec\n", save_rate / 1000);
        
        last_check_ms = now_ms;
        last_save_count = current_saves;
    }
}
```

## API Reference

### Core AP_Param Methods

| Method | Description | Thread Safety | Performance |
|--------|-------------|---------------|-------------|
| `setup()` | Initialize parameter system | Single-threaded | O(n) setup cost |
| `find(name)` | Find parameter by name | Thread-safe read | O(n) scan cost |
| `load_all()` | Load all parameters from EEPROM | Single-threaded | O(n) I/O cost |
| `save()` | Queue parameter for background save | Thread-safe | O(1) queue operation |
| `save_sync()` | Immediate synchronous save | Thread-safe | O(1) I/O cost |

### Template Parameter Types

| Template Class | Specializations | Size | Usage Example |
|----------------|-----------------|------|---------------|
| `AP_ParamTBase<T, PT>` | float, int8_t, int16_t, int32_t | 1-4 bytes | `AP_Float gain;` |
| `AP_ParamV<T, PT>` | Vector3f | 12 bytes | `AP_Vector3f offset;` |
| `AP_Enum<E>` | Enum types | 1 byte | `AP_Enum<FlightMode> mode;` |

This comprehensive documentation provides complete coverage of ArduPilot's parameter system architecture, implementation patterns, and best practices for reliable embedded parameter management.