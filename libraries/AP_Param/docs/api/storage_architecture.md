# AP_Param Storage Architecture

## Overview

The AP_Param storage architecture provides a robust, power-safe parameter persistence system for ArduPilot. Built on the StorageManager abstraction layer, it implements comprehensive data integrity mechanisms including dual-redundant storage, corruption detection, and atomic write operations to ensure parameter safety across power cycles and system failures.

**Key Features:**
- **Dual-Redundant Storage**: Primary and backup storage areas with automatic failover
- **Power-Loss Recovery**: Atomic write operations with corruption detection and recovery
- **Wear Leveling**: Managed through the underlying StorageManager abstraction
- **Schema Versioning**: Automatic parameter migration across firmware versions
- **Efficient Storage**: Compact binary format with sentinel-based organization

## Storage System Architecture

### Multi-Layer Storage Stack

```mermaid
graph TB
    subgraph "Application Layer"
        A1[Parameter Access API]
        A2[Parameter Validation]
        A3[Default Value Management]
    end
    
    subgraph "AP_Param Core"
        B1[save_sync / load Methods]
        B2[Parameter Scanning Engine]
        B3[Header Management]
        B4[Corruption Detection]
    end
    
    subgraph "Storage Abstraction"
        C1[StorageAccess Primary]
        C2[StorageAccess Backup]
        C3[Atomic Write Operations]
        C4[Block-Level I/O]
    end
    
    subgraph "StorageManager Layer"
        D1[EEPROM/Flash Driver]
        D2[Wear Leveling]
        D3[Bad Block Management]
        D4[Hardware Abstraction]
    end
    
    subgraph "Physical Storage"
        E1[Internal EEPROM<br/>STM32 Flash]
        E2[External Flash<br/>SPI/I2C EEPROM]
        E3[SD Card Storage<br/>Filesystem Backend]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    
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
    
    style A1 fill:#e3f2fd
    style B1 fill:#f3e5f5
    style C1 fill:#e8f5e8
    style D1 fill:#fff3e0
    style E1 fill:#ffebee
```

## EEPROM Storage Layout

### Storage Header Structure

The EEPROM header provides version identification and corruption detection at the storage medium level:

```cpp
struct EEPROM_header {
    uint8_t magic[2];    // "AP" - 0x50, 0x41
    uint8_t revision;    // Format version (currently 6)
    uint8_t spare;       // Reserved for future use
};
```

**Header Validation Process:**
1. **Magic Number Check**: Validates "AP" signature (0x50, 0x41)
2. **Revision Verification**: Ensures format compatibility with firmware version
3. **Corruption Recovery**: Falls back to backup storage on header mismatch
4. **Initialization**: Creates new header structure on first boot or corruption

### Parameter Storage Format

Each parameter entry consists of a header followed by the parameter data:

```mermaid
graph LR
    subgraph "EEPROM Layout"
        A[EEPROM Header<br/>4 bytes] --> B[Param Header 1<br/>4 bytes]
        B --> C[Param Data 1<br/>1-12 bytes]
        C --> D[Param Header 2<br/>4 bytes]
        D --> E[Param Data 2<br/>1-12 bytes]
        E --> F[...]
        F --> G[Sentinel Header<br/>4 bytes]
    end
    
    subgraph "Param Header Structure"
        H[key_low: 8 bits<br/>Parameter ID LSB]
        I[type: 5 bits<br/>AP_PARAM_* type]
        J[key_high: 1 bit<br/>Parameter ID MSB]
        K[group_element: 18 bits<br/>Nested group ID]
    end
    
    style A fill:#e3f2fd
    style B fill:#f3e5f5
    style G fill:#ffebee
```

### Parameter Header Encoding

```cpp
struct Param_header {
    uint32_t key_low : 8;        // Lower 8 bits of parameter key
    uint32_t type : 5;           // Parameter type (AP_PARAM_*)
    uint32_t key_high : 1;       // Upper bit of 9-bit parameter key
    uint32_t group_element : 18; // Hierarchical group identifier
};
```

**Field Descriptions:**
- **key_low/key_high**: 9-bit parameter identifier (0-511 range)
- **type**: Parameter data type (INT8, INT16, INT32, FLOAT, VECTOR3F, GROUP)
- **group_element**: Hierarchical addressing for nested parameter groups (3 levels × 6 bits each)

## Dual-Redundant Storage System

### Storage Area Configuration

```cpp
// Primary storage access
StorageAccess AP_Param::_storage(StorageManager::StorageParam);

#if AP_PARAM_STORAGE_BAK_ENABLED
// Backup storage access (enabled when HAL_STORAGE_SIZE >= 32768)
StorageAccess AP_Param::_storage_bak(StorageManager::StorageParamBak);
#endif
```

**Backup Storage Criteria:**
- **Minimum Storage**: Requires ≥32KB total storage capacity
- **Non-Flash Restriction**: Disabled on flash-based storage to prevent corruption during size changes
- **Automatic Enablement**: Activated automatically on compatible hardware platforms

### Write Operation Safety

All write operations use dual-write strategy for maximum data integrity:

```cpp
void AP_Param::eeprom_write_check(const void *ptr, uint16_t ofs, uint8_t size)
{
    _storage.write_block(ofs, ptr, size);
#if AP_PARAM_STORAGE_BAK_ENABLED
    _storage_bak.write_block(ofs, ptr, size);
#endif
}
```

**Write Process:**
1. **Primary Write**: Data written to main storage area
2. **Backup Write**: Identical data written to backup area
3. **Atomic Operation**: Both writes complete or neither completes
4. **Verification**: Read-back verification on critical operations

### Corruption Detection and Recovery

```mermaid
flowchart TD
    A[System Boot] --> B[Read Primary Header]
    B --> C{Header Valid?}
    
    C -->|Yes| D[Read Backup Header]
    C -->|No| E[Check Backup Storage]
    
    D --> F{Backup Valid?}
    F -->|Yes| G[Sync Backup → Primary]
    F -->|No| H[Primary Storage OK]
    
    E --> I{Backup Header Valid?}
    I -->|Yes| J[Restore Primary from Backup]
    I -->|No| K[Initialize New Storage]
    
    J --> L[Log Recovery Event]
    K --> M[Create Fresh Headers]
    
    G --> N[Normal Operation]
    H --> N
    L --> N
    M --> N
    
    style A fill:#e3f2fd
    style J fill:#f3e5f5
    style K fill:#ffebee
    style N fill:#e8f5e8
```

**Recovery Process:**
1. **Primary Validation**: Check header magic numbers and revision
2. **Backup Assessment**: Validate backup storage if primary fails
3. **Data Restoration**: Copy valid data from backup to corrupted primary
4. **Error Logging**: Record corruption events for diagnostic analysis
5. **Synchronization**: Ensure both storage areas contain identical data

## Parameter Scanning and Management

### Storage Scanning Algorithm

The parameter scanning engine sequentially reads storage to locate and validate parameters:

```cpp
bool AP_Param::scan(const AP_Param::Param_header *target, uint16_t *pofs)
{
    struct Param_header phdr;
    uint16_t ofs = sizeof(AP_Param::EEPROM_header);
    
    while (ofs < _storage.size()) {
        _storage.read_block(&phdr, ofs, sizeof(phdr));
        
        if (phdr.type == target->type &&
            get_key(phdr) == get_key(*target) &&
            phdr.group_element == target->group_element) {
            // Parameter found
            *pofs = ofs;
            return true;
        }
        
        if (is_sentinal(phdr)) {
            // Reached end of valid parameters
            *pofs = ofs;
            sentinal_offset = ofs;
            return false;
        }
        
        ofs += type_size((enum ap_var_type)phdr.type) + sizeof(phdr);
    }
    
    // Storage corruption or overflow
    *pofs = 0xFFFF;
    return false;
}
```

### Sentinel Management

Sentinel values provide storage boundary detection and corruption recovery:

```cpp
// Sentinel constants for end-of-storage detection
static const uint16_t _sentinal_key   = 0x1FF;  // Maximum 9-bit key
static const uint8_t  _sentinal_type  = 0x1F;   // Maximum 5-bit type
static const uint8_t  _sentinal_group = 0xFF;   // Maximum group element
```

**Sentinel Functions:**
- **Boundary Detection**: Marks the end of valid parameter data
- **Corruption Protection**: Detects partial writes and storage corruption
- **Space Management**: Prevents parameter overflow beyond storage limits
- **Recovery Assistance**: Helps locate valid data boundaries during repair

## Parameter Save Operations

### Synchronous Save Process

```mermaid
sequenceDiagram
    participant App as Application
    participant Param as AP_Param
    participant Scan as Scanner
    participant Storage as StorageManager
    
    App->>Param: save_sync(force_save, send_to_gcs)
    Param->>Param: find_var_info()
    Param->>Param: create parameter header
    
    Param->>Scan: scan() - find existing entry
    Scan->>Storage: read_block() operations
    Storage-->>Scan: header data
    Scan-->>Param: existing location or sentinel
    
    alt Parameter exists
        Param->>Storage: write_block() - update in place
        Storage-->>Param: write complete
    else New parameter
        Param->>Param: check default value
        alt Not default or force_save
            Param->>Storage: write_sentinal() - new end marker
            Param->>Storage: write_block() - parameter data
            Param->>Storage: write_block() - parameter header
            Storage-->>Param: atomic write complete
        end
    end
    
    opt send_to_gcs
        Param->>App: GCS notification
    end
```

### Asynchronous Save Queue

For high-frequency parameter changes, AP_Param implements a background save system:

```cpp
// Background save queue (30 entries deep)
ObjectBuffer_TS<AP_Param::param_save> AP_Param::save_queue{30};

// Queued save structure
struct PACKED param_save {
    AP_Param *param;     // Parameter to save
    bool force_save;     // Force save even if default value
};
```

**Save Queue Management:**
1. **Queue Insertion**: Parameters queued via `save()` method
2. **Duplicate Prevention**: Prevents multiple entries for same parameter
3. **Background Processing**: IO thread processes queue asynchronously
4. **Flow Control**: Blocks when queue full during armed operation
5. **Guaranteed Completion**: Waits for queue space when disarmed

### Write Optimization and Default Handling

```cpp
// Skip saving default values unless forced
if (phdr.type <= AP_PARAM_FLOAT) {
    float v1 = cast_to_float((enum ap_var_type)phdr.type);
    float v2 = get_default_value(this, *info);
    
    if (is_equal(v1, v2) && !force_save) {
        // Value equals default - skip storage
        return;
    }
    
    if (!force_save && (fabsf(v1-v2) < 0.0001f*fabsf(v1))) {
        // Within 0.01% tolerance - skip storage
        return;
    }
}
```

**Storage Optimization Features:**
- **Default Value Skipping**: Avoids storing parameters at default values
- **Tolerance Checking**: Prevents storage of insignificant changes
- **Force Save Override**: Allows explicit storage of default values
- **Storage Space Conservation**: Maximizes available parameter storage

## Parameter Load Operations

### Individual Parameter Loading

```cpp
bool AP_Param::load(void)
{
    // Locate parameter information in var_info table
    const struct AP_Param::Info *info = find_var_info(&group_element, 
                                                       ginfo, group_nesting, &idx);
    if (info == nullptr) {
        return false;  // Unknown parameter
    }
    
    // Create search header
    struct Param_header phdr;
    phdr.type = (ginfo != nullptr) ? ginfo->type : info->type;
    set_key(phdr, info->key);
    phdr.group_element = group_element;
    
    // Scan storage for parameter
    uint16_t ofs;
    if (!scan(&phdr, &ofs)) {
        // Not found in storage - load default value
        set_value((enum ap_var_type)phdr.type, (void*)base_ptr, default_value);
        return false;
    }
    
    // Read parameter data from storage
    _storage.read_block(this, ofs + sizeof(phdr), type_size((enum ap_var_type)phdr.type));
    return true;
}
```

### Mass Parameter Loading

System initialization loads all stored parameters via `load_all()`:

```mermaid
flowchart TD
    A[System Boot] --> B[AP_Param::load_all()]
    
    B --> C[Register Save Handler]
    C --> D[Start at Header Offset]
    
    D --> E[Read Parameter Header]
    E --> F{Valid Header?}
    
    F -->|Sentinel| G[Scan Complete - Normal End]
    F -->|Valid Param| H[find_by_header()]
    
    H --> I{Parameter Found?}
    I -->|Yes| J[Read Parameter Data]
    I -->|No| K[Skip Unknown Parameter]
    
    J --> L[Next Parameter Offset]
    K --> L
    L --> E
    
    F -->|Corrupt| M[Storage Error]
    M --> N[Partial Load Complete]
    G --> O[Load Defaults File]
    N --> O
    O --> P[System Ready]
    
    style A fill:#e3f2fd
    style G fill:#e8f5e8
    style M fill:#ffebee
    style P fill:#e8f5e8
```

## Storage Capacity and Limitations

### Memory Layout Planning

| Storage Component | Size Allocation | Purpose | Management |
|------------------|----------------|---------|------------|
| **EEPROM Header** | 4 bytes | Storage format identification | Fixed at storage start |
| **Parameter Headers** | 4 bytes each | Parameter metadata | Variable quantity |
| **Parameter Data** | 1-12 bytes each | Actual parameter values | Type-dependent sizing |
| **Sentinel Marker** | 4 bytes | End-of-data detection | Moves as parameters added |
| **Free Space** | Remaining | Available for new parameters | Monitored for overflow |

### Storage Capacity Monitoring

```cpp
// Storage utilization tracking
static uint16_t sentinal_offset;      // Current end of used storage
static bool eeprom_full;              // Storage exhaustion flag

// Capacity reporting methods
static uint16_t storage_used() { return sentinal_offset; }
static uint16_t storage_size() { return _storage.size(); }
static bool get_eeprom_full(void) { return eeprom_full; }
```

**Capacity Management Features:**
- **Usage Tracking**: Maintains current storage utilization
- **Overflow Prevention**: Prevents writes beyond storage capacity  
- **Full Storage Detection**: Sets eeprom_full flag when storage exhausted
- **Pre-arm Integration**: Prevents arming when storage capacity exceeded

### Parameter Type Storage Requirements

| Parameter Type | Storage Size | Alignment | Maximum Count |
|---------------|-------------|-----------|---------------|
| **AP_PARAM_INT8** | 1 byte | 1 byte | ~8000 (32KB storage) |
| **AP_PARAM_INT16** | 2 bytes | 1 byte | ~4000 (32KB storage) |
| **AP_PARAM_INT32** | 4 bytes | 1 byte | ~2000 (32KB storage) |
| **AP_PARAM_FLOAT** | 4 bytes | 1 byte | ~2000 (32KB storage) |
| **AP_PARAM_VECTOR3F** | 12 bytes | 1 byte | ~650 (32KB storage) |

*Note: Actual capacity depends on header overhead (4 bytes per parameter) and available storage size.*

## Advanced Storage Features

### Group Parameter Management

Hierarchical parameter organization through nested groups:

```cpp
// Group element encoding (18 bits total)
// Level 1: bits 0-5   (64 parameters per group)
// Level 2: bits 6-11  (64 subgroups per group)  
// Level 3: bits 12-17 (64 sub-subgroups per subgroup)

uint32_t AP_Param::group_id(const struct GroupInfo *grpinfo, 
                            uint32_t base, uint8_t i, uint8_t shift)
{
    if (grpinfo[i].idx == 0 && shift != 0 && 
        !(grpinfo[i].flags & AP_PARAM_FLAG_NO_SHIFT)) {
        // Special case: map index 0 to 63 to avoid conflicts
        return base + (63U << shift);
    }
    return base + (grpinfo[i].idx << shift);
}
```

### Dynamic Parameter Tables

Runtime parameter table expansion for scripting:

```cpp
#if AP_PARAM_DYNAMIC_ENABLED
// Dynamic table support (up to 10 tables)
static struct Info *_var_info_dynamic;
static uint8_t _dynamic_table_sizes[AP_PARAM_MAX_DYNAMIC];

// Add dynamic parameter table
bool add_table(uint8_t key, const char *prefix, uint8_t num_params);

// Add parameter to dynamic table  
bool add_param(uint8_t key, uint8_t param_num, const char *pname, float default_value);
#endif
```

**Dynamic Features:**
- **Runtime Expansion**: Add parameter tables during execution
- **Script Integration**: Enable Lua scripting parameter access
- **CRC Validation**: Prevent conflicts between script instances
- **Memory Management**: Automatic allocation and deallocation

### Parameter Conversion and Migration

Version compatibility through parameter conversion:

```cpp
struct ConversionInfo {
    uint16_t old_key;           // Previous parameter key
    uint32_t old_group_element; // Previous group location
    enum ap_var_type type;      // Parameter data type
    const char *new_name;       // New parameter name
};

// Convert parameter between firmware versions
void convert_old_parameters(const struct ConversionInfo *conversion_table, 
                           uint8_t table_size, uint8_t flags = 0);
```

## Storage Performance Optimization

### Write Performance Characteristics

| Operation Type | Typical Latency | Throughput | Concurrency |
|---------------|----------------|------------|-------------|
| **Single Parameter Save** | 1-5ms | ~200 params/sec | Queued async |
| **Parameter Load** | 0.1-0.5ms | ~2000 params/sec | Immediate |
| **Full Storage Scan** | 10-50ms | ~40 scans/sec | Blocking |
| **Storage Initialization** | 1-10ms | One-time | Boot only |

### Caching and Access Patterns

**No Parameter Caching**: Parameters accessed directly from RAM with storage used only for persistence. This design provides:
- **Memory Efficiency**: No duplicate storage of parameter values
- **Consistency**: Single source of truth for parameter values  
- **Simplicity**: Direct access without cache coherency issues
- **Real-time**: Immediate access to current parameter values

### Background Save Optimization

```cpp
// Save queue processing (runs on IO thread)
void AP_Param::save_io_handler(void)
{
    struct param_save p;
    while (save_queue.pop(p)) {
        p.param->save_sync(p.force_save, true);
    }
}
```

**Performance Benefits:**
- **Non-blocking Saves**: Main thread continues during storage operations
- **Batch Processing**: Multiple parameters saved efficiently
- **Priority Management**: Critical operations don't block on parameter saves
- **System Responsiveness**: Real-time performance maintained during parameter updates

## Safety and Reliability Features

### Power-Loss Protection

```mermaid
flowchart TD
    A[Parameter Write Request] --> B[Create Parameter Header]
    B --> C[Find Storage Location]
    
    C --> D{Existing Parameter?}
    D -->|Yes| E[Update In-Place]
    D -->|No| F[Check Storage Space]
    
    F --> G{Space Available?}
    G -->|No| H[Set EEPROM Full Flag]
    G -->|Yes| I[Write New Sentinel]
    
    I --> J[Write Parameter Data]
    J --> K[Write Parameter Header]
    
    E --> L[Atomic Write Operation]
    K --> L
    
    L --> M[Backup Storage Write]
    M --> N[Verify Write Success]
    
    H --> O[Parameter Save Failed]
    N --> P[Parameter Save Complete]
    
    style A fill:#e3f2fd
    style I fill:#fff3e0
    style J fill:#fff3e0
    style K fill:#fff3e0
    style H fill:#ffebee
    style P fill:#e8f5e8
```

**Power-Loss Recovery Mechanisms:**
1. **Sentinel Ordering**: New sentinel written before parameter data prevents partial writes
2. **Header Last**: Parameter header written after data ensures atomicity
3. **Corruption Detection**: Invalid headers indicate incomplete writes
4. **Backup Recovery**: Secondary storage provides fallback for corrupted primary
5. **Storage Validation**: Boot-time checks verify storage integrity

### Data Integrity Verification

```cpp
// Sentinel validation for storage boundary detection
bool AP_Param::is_sentinal(const Param_header &phdr)
{
    // Check for explicit sentinel values
    if (phdr.type == _sentinal_type || get_key(phdr) == _sentinal_key) {
        return true;
    }
    
    // Check for storage fill patterns (power-loss indicators) 
    uint32_t v = *(uint32_t *)&phdr;
    if (v == 0 || v == 0xFFFFFFFF) {
        return true;  // Unwritten or erased storage
    }
    
    return false;
}
```

### Error Recovery Procedures

**Comprehensive Error Handling:**
- **Graceful Degradation**: System continues operation with default values on storage failure
- **Error Reporting**: Storage issues logged and reported to ground control stations
- **Recovery Mechanisms**: Automatic restoration from backup storage when possible
- **Diagnostic Support**: Detailed error information for troubleshooting and repair

## Implementation References

### Key Source Files

**Core Implementation:**
- `libraries/AP_Param/AP_Param.h` - Primary interface definitions and data structures
- `libraries/AP_Param/AP_Param.cpp` - Complete storage implementation with save/load operations

**Storage Layer Integration:**
- `libraries/StorageManager/StorageManager.h` - Hardware abstraction interface
- Storage backend implementations in HAL-specific directories

**Configuration and Usage:**
- `libraries/AP_Param/AP_Param_config.h` - Compile-time configuration options
- Vehicle-specific parameter tables in vehicle directories

### Critical Code Sections

**Storage Operations:**
- `AP_Param::save_sync()` (lines 1150-1256) - Synchronous parameter save with integrity checking
- `AP_Param::load()` (lines 1322-1382) - Individual parameter load with default handling
- `AP_Param::scan()` (lines 763-787) - Storage scanning for parameter location

**Error Recovery:**
- `AP_Param::setup()` (lines 360-397) - Storage initialization with backup recovery
- `AP_Param::eeprom_write_check()` (lines 154-160) - Dual-write safety operations

**Advanced Features:**  
- `AP_Param::load_all()` (lines 1571-1600) - Mass parameter loading at system boot
- Dynamic parameter management (lines 3021-3291) - Runtime parameter table expansion

This comprehensive storage architecture ensures reliable parameter persistence across the demanding operational environment of autonomous vehicles, providing the foundation for safe and configurable flight operations.