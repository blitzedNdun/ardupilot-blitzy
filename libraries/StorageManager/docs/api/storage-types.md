# StorageManager Storage Types API Documentation

## Overview

The StorageManager system provides abstracted access to non-volatile storage across diverse ArduPilot hardware platforms. This system enables backwards-compatible mapping of logical storage types to physical storage areas while optimizing memory layout based on available storage capacity and vehicle-specific requirements.

**Source References:**
- `libraries/StorageManager/StorageManager.h` - Primary interface definitions
- `libraries/StorageManager/StorageManager.cpp` - Memory layout implementations and access methods

## Storage Type Enumeration

### Complete StorageType Definitions

The `StorageManager::StorageType` enumeration defines eight distinct storage categories, each optimized for specific operational data requirements:

```cpp
enum StorageType {
    StorageParam   = 0,    ///< Vehicle configuration parameters
    StorageFence   = 1,    ///< Geofence boundary definitions  
    StorageRally   = 2,    ///< Rally point coordinates
    StorageMission = 3,    ///< Mission waypoint sequences
    StorageKeys    = 4,    ///< Cryptographic key material
    StorageBindInfo= 5,    ///< RC receiver bind information
    StorageCANDNA  = 6,    ///< CAN node DNA for identification
    StorageParamBak = 7    ///< Parameter backup storage area
};
```

### Detailed Storage Type Specifications

#### StorageParam (Type 0)
**Purpose**: Persistent storage for vehicle configuration parameters managed by the AP_Param system.

**Characteristics:**
- **Primary Function**: Stores calibration data, PID tuning values, operational settings
- **Access Pattern**: Random access with frequent read/write operations during configuration
- **Data Format**: Binary parameter structures with schema versioning
- **Safety Criticality**: High - incorrect parameters can cause vehicle instability or crashes

**Storage Allocation Patterns:**
- **4k Systems**: Single 1280-1536 byte allocation (vehicle-dependent)
- **8k+ Systems**: Multiple areas totaling 2560-3840 bytes with primary/backup separation
- **32k+ Systems**: Extended allocation up to 7168 bytes for complex configurations

**Vehicle-Specific Optimizations:**
- **Copter/Heli**: 1536 bytes initial allocation (enhanced attitude control parameters)
- **Plane/Rover**: 1280 bytes initial allocation (streamlined for simpler control systems)

**Safety Considerations:**
- Parameter validation prevents out-of-range values that could compromise flight safety
- Backup parameter storage (StorageParamBak) enables recovery from corruption
- Power-loss protection through atomic write operations

#### StorageFence (Type 1)
**Purpose**: Geofence boundary point storage for automated flight boundary enforcement.

**Characteristics:**
- **Primary Function**: Stores polygon vertices and circular boundary definitions
- **Access Pattern**: Sequential read during fence loading, infrequent writes during configuration
- **Data Format**: Coordinate arrays with altitude and boundary type information
- **Safety Criticality**: Critical - prevents vehicle operation outside authorized areas

**Storage Allocation Analysis:**
- **Basic Systems (4k)**: 48-160 bytes (6-20 fence points)
- **Standard Systems (8k+)**: 256-304 bytes (up to 38 fence points)
- **Advanced Systems (16k+)**: Extended capacity for complex boundary definitions

**Capacity Planning:**
- Each fence point requires approximately 8 bytes (latitude, longitude, altitude, flags)
- Polygon fences require minimum 3 points, typical installations use 6-12 points
- Circular fences require single center point plus radius definition

**Integration Points:**
- Links with AP_Fence library for boundary monitoring and enforcement
- Interfaces with GCS software for boundary visualization and editing
- Integrates with failsafe systems for boundary breach response

#### StorageRally (Type 2)
**Purpose**: Rally point coordinate storage for emergency return-to-launch alternatives.

**Characteristics:**
- **Primary Function**: Stores alternative landing/return locations for failsafe scenarios
- **Access Pattern**: Infrequent read access during failsafe activation
- **Data Format**: GPS coordinates with altitude and approach vector information
- **Safety Criticality**: High - provides backup landing options during emergencies

**Allocation Strategy:**
- **Minimal Systems**: 90-150 bytes (6-10 rally points)
- **Standard Systems**: 300 bytes (20 rally points)
- **Point Structure**: ~15 bytes per rally point (coordinates, altitude, flags)

**Operational Considerations:**
- Rally points enable safer emergency landings in complex terrain
- Multiple rally points provide backup options if primary RTL location is unsuitable
- Integration with terrain database enables intelligent rally point selection

#### StorageMission (Type 3)
**Purpose**: Mission waypoint and command sequence storage for autonomous flight operations.

**Characteristics:**
- **Primary Function**: Stores complex mission sequences with waypoints, commands, and conditional logic
- **Access Pattern**: Sequential read during mission execution, batch write during upload
- **Data Format**: MAVLink mission item structures with command parameters
- **Safety Criticality**: Medium-High - mission errors can lead to unsafe flight paths

**Dynamic Allocation Scaling:**

| Storage Capacity | Mission Area Size | Approximate Waypoints | Vehicle Type Optimization |
|------------------|------------------|----------------------|--------------------------|
| 4k Systems | 2422-2506 bytes | 303-309 waypoints | Vehicle-specific allocation |
| 8k Systems | 4548 bytes | ~568 waypoints | Balanced mission capacity |
| 16k Systems | 5204 bytes | ~650 waypoints | Extended mission support |
| 32k+ Systems | 9842 bytes | ~1230 waypoints | Large-scale operations |

**SD Card Extension Support:**
- Mission storage can be extended to SD card for unlimited capacity
- Automatic migration from internal storage to external when available
- Hot-swappable SD card support with mission continuity

#### StorageKeys (Type 4)
**Purpose**: Cryptographic key material storage for secure communications and authentication.

**Characteristics:**
- **Primary Function**: Stores MAVLink signing keys and authentication credentials
- **Access Pattern**: Infrequent read access during communication initialization
- **Data Format**: Binary key material with metadata and expiration information
- **Safety Criticality**: Medium - supports secure communications but not flight-critical

**Security Implementation:**
- **Storage Size**: Fixed 64-byte allocation across all system sizes
- **Key Types**: HMAC-SHA256 keys for MAVLink message signing
- **Access Control**: Read-only access after initialization prevents key extraction
- **Key Rotation**: Support for multiple key slots with version management

#### StorageBindInfo (Type 5)
**Purpose**: RC receiver bind information and configuration data storage.

**Characteristics:**
- **Primary Function**: Stores receiver pairing data and protocol-specific configuration
- **Access Pattern**: Write during initial binding, read during receiver initialization
- **Data Format**: Protocol-specific bind data and receiver identification
- **Safety Criticality**: Medium - affects manual control capability

**Protocol Support:**
- **Storage Size**: 56 bytes across all configurations
- **Supported Protocols**: DSM/DSM2, SBUS, CRSF, FrSky, and others
- **Bind Process**: Automated storage during receiver binding procedures
- **Recovery**: Manual rebind procedures available if bind data corrupted

#### StorageCANDNA (Type 6)
**Purpose**: CAN node DNA storage for DroneCAN network node identification and configuration.

**Characteristics:**
- **Primary Function**: Stores unique node identifiers and network configuration
- **Access Pattern**: Read during CAN initialization, write during node configuration
- **Data Format**: DroneCAN node DNA structures with network parameters
- **Safety Criticality**: Medium - affects CAN network functionality and device discovery

**Network Integration:**
- **Storage Size**: 1024 bytes (available on 12+ area configurations)
- **Node Management**: Automatic DNA allocation and conflict resolution
- **Network Discovery**: Supports automatic node enumeration and configuration
- **Redundancy**: Multiple CAN interface support with independent DNA storage

#### StorageParamBak (Type 7)
**Purpose**: Parameter backup storage for recovery from parameter corruption or unsafe configurations.

**Characteristics:**
- **Primary Function**: Provides parameter recovery capability and configuration rollback
- **Access Pattern**: Periodic backup writes, emergency read during parameter recovery
- **Data Format**: Complete parameter set snapshot with version information
- **Safety Criticality**: Critical - enables recovery from configuration errors

**Backup Strategy:**
- **Storage Size**: 5262 bytes (available only on 32k+ systems)
- **Backup Frequency**: Automatic backup before major parameter changes
- **Recovery Process**: Manual activation through GCS or flight controller interface
- **Validation**: Backup integrity verification before recovery operations

## Memory Layout Architecture

### Storage Capacity Based Layouts

The StorageManager implements sophisticated memory layout strategies that adapt to available hardware storage capacity while maintaining backwards compatibility.

```mermaid
graph TB
    subgraph "Storage Capacity Classification"
        A[Peripheral Systems<br/>1 Area<br/>All parameters only]
        B[Minimal Systems<br/>4k Storage<br/>4 Areas]
        C[Standard Systems<br/>8k Storage<br/>10 Areas]  
        D[Enhanced Systems<br/>15k Storage<br/>11-12 Areas]
        E[Advanced Systems<br/>16k Storage<br/>15 Areas]
        F[Professional Systems<br/>32k+ Storage<br/>18 Areas]
    end
    
    subgraph "Layout Evolution"
        G[Basic Parameter Storage]
        H[Mission + Rally + Fence]
        I[Extended Parameters + Keys]
        J[CAN DNA Support]
        K[Large Mission Storage]
        L[Parameter Backup]
    end
    
    A --> G
    B --> H
    C --> I
    D --> J
    E --> K
    F --> L

    style A fill:#ffebee
    style B fill:#fff3e0
    style C fill:#e8f5e8
    style D fill:#e3f2fd
    style E fill:#f3e5f5
    style F fill:#e1f5fe
```

### Detailed Memory Layout Tables

#### Standard 8k Configuration (10 Areas)
**Storage Layout for HAL_STORAGE_SIZE >= 8192**

| Area | Storage Type | Offset | Length | Purpose |
|------|-------------|--------|--------|---------|
| 1 | StorageParam | 0 | 1280-1536* | Primary parameters |
| 2 | StorageMission | 1280-1536* | 2422-2506* | Core mission storage |
| 3 | StorageRally | 3958-3786* | 90-150* | Rally points |
| 4 | StorageFence | 4048-3936* | 48-160* | Geofence boundaries |
| 5 | StorageParam | 4096 | 1280 | Extended parameters |
| 6 | StorageRally | 5376 | 300 | Additional rally points |
| 7 | StorageFence | 5676 | 256 | Extended fence storage |
| 8 | StorageMission | 5932 | 2132 | Additional mission data |
| 9 | StorageKeys | 8064 | 64 | Cryptographic keys |
| 10 | StorageBindInfo | 8128 | 56 | RC bind information |

*Vehicle-dependent allocation (Copter/Heli vs Plane/Rover)

#### Advanced 32k+ Configuration (18 Areas)
**Storage Layout for HAL_STORAGE_SIZE >= 32768**

| Area | Storage Type | Offset | Length | Cumulative Size |
|------|-------------|--------|--------|----------------|
| 1-10 | (Standard Layout) | 0-8183 | 8184 bytes | 8184 bytes |
| 11 | StorageParam | 8192 | 1280 | 9464 bytes |
| 12 | StorageRally | 9472 | 300 | 9764 bytes |
| 13 | StorageFence | 9772 | 256 | 10020 bytes |
| 14 | StorageMission | 10028 | 5204 | 15232 bytes |
| 15 | StorageCANDNA | 15232 | 1024 | 16256 bytes |
| 16 | StorageParam | 16384 | 1280 | 17664 bytes |
| 17 | StorageMission | 17664 | 9842 | 27506 bytes |
| 18 | StorageParamBak | 27506 | 5262 | 32768 bytes |

### Vehicle-Specific Memory Optimization

```mermaid
graph LR
    subgraph "Copter/Helicopter Layout"
        A1[StorageParam<br/>1536 bytes<br/>Enhanced PID storage]
        A2[StorageMission<br/>2422 bytes<br/>Standard missions]
        A3[StorageRally<br/>90 bytes<br/>6 rally points]
        A4[StorageFence<br/>48 bytes<br/>6 fence points]
    end
    
    subgraph "Plane/Rover Layout"
        B1[StorageParam<br/>1280 bytes<br/>Standard parameters]
        B2[StorageMission<br/>2506 bytes<br/>Extended missions]
        B3[StorageRally<br/>150 bytes<br/>10 rally points]
        B4[StorageFence<br/>160 bytes<br/>20 fence points]
    end
    
    A1 -.->|More parameters<br/>Complex control| A2
    B1 -.->|Fewer parameters<br/>More mission space| B2

    style A1 fill:#e3f2fd
    style B1 fill:#e8f5e8
```

**Vehicle Optimization Rationale:**

**Copter/Helicopter Allocation:**
- **Enhanced Parameter Storage**: Larger parameter allocation accommodates complex attitude control parameters
- **Reduced Mission Storage**: Multirotor missions typically shorter with more precise positioning requirements
- **Minimal Rally/Fence**: Vertical takeoff capability reduces need for multiple rally points

**Plane/Rover Allocation:**
- **Standard Parameter Storage**: Fixed-wing and ground vehicles require fewer control parameters
- **Extended Mission Storage**: Long-range operations benefit from larger mission capacity
- **Enhanced Rally/Fence**: Landing requirements and operational areas demand more boundary points

## Backwards Compatibility Framework

### Layout Evolution Strategy

The StorageManager ensures seamless firmware upgrades through careful backwards compatibility design:

```mermaid
sequenceDiagram
    participant FW as Firmware Upgrade
    participant SM as StorageManager
    participant VAL as Layout Validator
    participant MIG as Migration Engine
    participant ST as Storage Access
    
    FW->>SM: Initialize Storage Layout
    SM->>VAL: Validate Current Layout
    VAL->>VAL: Check STORAGE_NUM_AREAS
    
    alt Layout Expansion
        VAL->>MIG: Trigger Layout Migration
        MIG->>ST: Copy Existing Data
        MIG->>ST: Initialize New Areas
        MIG->>SM: Confirm Migration Success
    else Layout Compatible
        VAL->>SM: Use Existing Layout
    end
    
    SM->>FW: Storage System Ready
```

### Migration Scenarios

#### Area Count Expansion
**Scenario**: Upgrading from 4-area to 10-area layout

| Migration Step | Source Layout | Target Layout | Data Preservation |
|---------------|---------------|---------------|------------------|
| Parameter Copy | Area 1 (1536 bytes) | Area 1 + Area 5 (2816 bytes) | Complete preservation |
| Mission Migration | Area 2 (2422 bytes) | Area 2 + Area 8 (4554 bytes) | Expansion capability |
| Rally/Fence Split | Areas 3-4 | Areas 3,6,7 | Enhanced capacity |
| New Functionality | N/A | Areas 9-10 | Keys + BindInfo |

#### Layout Compatibility Matrix

| Firmware Change | 4k→8k | 8k→15k | 15k→16k | 16k→32k |
|----------------|-------|--------|---------|---------|
| **Parameter Data** | Preserved | Enhanced | Extended | Backup Added |
| **Mission Data** | Preserved | Expanded | Large Format | Massive Capacity |
| **Rally Points** | Compatible | More Points | Enhanced | Full Feature |
| **Fence Data** | Compatible | Extended | Full Support | Advanced |
| **New Features** | Limited | Keys Added | CAN DNA | Param Backup |

### Capacity Planning Guidelines

#### Storage Type Sizing Recommendations

**Parameter Storage Sizing:**
```
Calculation Formula:
Total Parameters = Base Parameters + Vehicle-Specific + Optional Features
Base Parameters: ~800-1000 parameters (1200-1500 bytes)
Vehicle-Specific: 200-400 additional parameters (300-600 bytes)
Optional Features: 100-300 parameters per major feature (150-450 bytes)

Recommended Allocations:
- Minimal Systems: 1280 bytes (supports ~850 parameters)
- Standard Systems: 2560 bytes (supports ~1700 parameters)  
- Advanced Systems: 7168 bytes (supports ~4700 parameters)
```

**Mission Storage Scaling:**
```
Mission Item Size: ~8 bytes per waypoint
Command Overhead: ~2 bytes per conditional command
Safety Margin: 20% for command expansion

Capacity Guidelines:
- Basic Missions: 2400 bytes (~300 waypoints)
- Standard Missions: 4800 bytes (~600 waypoints)
- Extended Missions: 9600 bytes (~1200 waypoints)
- SD Card Missions: Unlimited (hardware dependent)
```

#### Storage Performance Characteristics

| Storage Type | Read Latency | Write Latency | Endurance Cycles | Power Safety |
|-------------|-------------|---------------|------------------|--------------|
| **Internal Flash** | <100μs | <1ms | 100,000+ | Excellent |
| **EEPROM** | <50μs | <5ms | 1,000,000+ | Excellent |
| **SD Card** | <1ms | <10ms | Limited | Good |

## Safety Considerations and Failure Management

### Critical Storage Areas Protection

```mermaid
graph TD
    subgraph "Safety-Critical Storage"
        A[Parameter Storage<br/>Flight Critical Settings]
        B[Parameter Backup<br/>Recovery Capability]
        C[Fence Storage<br/>Boundary Enforcement]
        D[Rally Storage<br/>Emergency Landing]
    end
    
    subgraph "Protection Mechanisms"
        E[Checksum Validation<br/>Data Integrity]
        F[Atomic Writes<br/>Power-Loss Protection]
        G[Redundant Storage<br/>Multiple Copies]
        H[Validation Logic<br/>Range Checking]
    end
    
    subgraph "Recovery Procedures"
        I[Factory Reset<br/>Safe Defaults]
        J[Backup Restoration<br/>Known Good State]
        K[Manual Override<br/>Emergency Recovery]
        L[Degraded Mode<br/>Limited Functionality]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
    
    E --> I
    F --> J
    G --> K
    H --> L

    style A fill:#ffebee
    style B fill:#ffebee
    style C fill:#fff3e0
    style D fill:#fff3e0
```

### Storage Failure Response Matrix

| Failure Type | Detection Method | Immediate Response | Recovery Action |
|--------------|-----------------|-------------------|----------------|
| **Checksum Error** | CRC validation failure | Reject read/write | Use backup area |
| **Write Failure** | Hardware timeout | Retry operation | Mark area bad |
| **Capacity Exceeded** | Size validation | Truncate data | Notify operator |
| **Power Loss** | Incomplete operation | Resume on boot | Validate integrity |

### Safety-Critical Parameter Protection

**Parameter Validation Framework:**
```cpp
/**
 * @brief Validates parameter value against safety constraints
 * @param param_id Parameter identifier for lookup
 * @param value Proposed parameter value
 * @param safety_check Enable additional safety validation
 * @return true if parameter value is safe, false if rejected
 * 
 * @warning Rejecting parameters can prevent vehicle operation
 * @note Safety checks prevent values that could cause instability
 */
bool validate_parameter_safety(uint16_t param_id, float value, bool safety_check);
```

**Critical Parameter Categories:**
- **Flight Control Limits**: Roll/pitch angle limits, throttle boundaries
- **Failsafe Thresholds**: Battery voltage limits, RC timeout values
- **Navigation Bounds**: Speed limits, altitude constraints
- **Motor Configuration**: ESC protocols, motor direction mapping

### Storage Corruption Recovery

**Automatic Recovery Procedures:**
1. **Detection Phase**: Continuous checksum validation during read operations
2. **Assessment Phase**: Determine scope of corruption (single parameter vs. entire area)
3. **Recovery Phase**: Restore from backup storage or revert to factory defaults
4. **Validation Phase**: Verify recovered data integrity and parameter consistency
5. **Notification Phase**: Alert operator through GCS telemetry system

**Manual Recovery Interface:**
```cpp
/**
 * @brief Initiates manual storage area recovery
 * @param storage_type Target storage area for recovery
 * @param recovery_method Method: backup restore, factory reset, or manual input
 * @return Recovery operation status
 * 
 * @warning Manual recovery may result in loss of configuration data
 * @note Should only be performed when automatic recovery fails
 */
StorageManager::RecoveryStatus manual_storage_recovery(
    StorageType storage_type, 
    RecoveryMethod recovery_method
);
```

## Integration with ArduPilot Subsystems

### Parameter System Integration (AP_Param)

The StorageManager provides the persistent storage foundation for ArduPilot's parameter system:

```mermaid
graph LR
    subgraph "AP_Param System"
        A[Parameter Definition<br/>Static Schema]
        B[Runtime Values<br/>Memory Cache]
        C[Parameter Groups<br/>Logical Organization]
    end
    
    subgraph "StorageManager Interface"
        D[StorageAccess<br/>Type Abstraction]
        E[Layout Management<br/>Memory Mapping]
        F[Area Allocation<br/>Capacity Planning]
    end
    
    subgraph "Physical Storage"
        G[Primary Storage<br/>Active Parameters]
        H[Backup Storage<br/>Recovery Data]
        I[Extended Storage<br/>Overflow Capacity]
    end
    
    A --> D
    B --> E
    C --> F
    
    D --> G
    E --> H
    F --> I

    style A fill:#e3f2fd
    style D fill:#e8f5e8
    style G fill:#fff3e0
```

### Mission Planning Integration (AP_Mission)

Mission storage management through StorageManager enables complex autonomous operations:

**Mission Data Flow:**
- **Upload Phase**: GCS transfers mission via MAVLink to StorageMission areas
- **Validation Phase**: Mission commands validated against vehicle capabilities
- **Storage Phase**: Mission items stored across multiple storage areas if needed
- **Execution Phase**: Sequential mission item retrieval during autonomous flight
- **SD Extension**: Large missions automatically overflow to SD card storage

### Fence System Integration (AP_Fence)

Geofence boundary storage ensures flight safety through automated boundary enforcement:

**Fence Storage Strategy:**
- **Point Storage**: Polygon vertices stored as coordinate arrays
- **Metadata Storage**: Fence type, altitude limits, action configurations
- **Runtime Loading**: Fence data loaded once during initialization
- **Dynamic Updates**: Live fence modifications reflected in storage

### Communication Protocol Integration

**MAVLink Protocol Support:**
- **Parameter Protocol**: Storage-backed parameter read/write operations
- **Mission Protocol**: Storage-backed mission upload/download capabilities
- **File Transfer**: Direct storage access through MAVLink FTP protocol

**DroneCAN Integration:**
- **Node DNA Storage**: Unique node identification across network restarts
- **Parameter Distribution**: Multi-node parameter synchronization support
- **Network Configuration**: CAN interface settings and node discovery

## Advanced Features and Extension Points

### SD Card Storage Extension

For mission-critical applications requiring extensive storage capacity:

```cpp
/**
 * @brief Attaches SD card file to storage type for capacity extension
 * @param filename SD card file path for storage extension
 * @param size_kbyte Allocated storage size in kilobytes
 * @return true if attachment successful, false on failure
 * 
 * @details Enables unlimited mission storage on SD card while maintaining
 *          backwards compatibility with internal storage systems
 * 
 * @warning SD card failure can result in mission data loss
 * @note Internal storage serves as fallback if SD card unavailable
 */
bool StorageAccess::attach_file(const char *filename, uint16_t size_kbyte);
```

**SD Card Integration Benefits:**
- **Unlimited Capacity**: Mission storage limited only by SD card size
- **Hot-Swappable**: SD card replacement without firmware restart
- **Backup Capability**: Automatic fallback to internal storage
- **Performance Optimization**: Background write operations minimize real-time impact

### Storage Performance Monitoring

**Real-time Storage Health Monitoring:**
```cpp
/**
 * @brief Reports storage subsystem health status
 * @return true if all storage operations successful, false if failures detected
 * 
 * @details Monitors storage I/O operations for failure detection and provides
 *          early warning of storage system degradation
 */
static bool StorageManager::storage_failed(void);
```

**Performance Metrics:**
- **I/O Latency**: Storage read/write operation timing
- **Error Rates**: Failed operation frequency and patterns  
- **Wear Leveling**: Flash memory usage distribution
- **Capacity Utilization**: Storage area usage monitoring

### Future Extension Architecture

**Planned Storage Type Extensions:**
- **StorageTerrainDB**: Terrain elevation database storage
- **StorageFlightPlan**: Complex flight plan storage with branching logic
- **StorageAIModels**: Machine learning model storage for autonomous behaviors
- **StorageLogConfig**: Flight logging configuration and analysis metadata

**Backwards Compatibility Promise:**
- New storage types will not affect existing type allocations
- Layout expansions will preserve existing data during upgrades
- Storage access APIs will maintain interface stability
- Migration tools will handle layout transitions automatically

---

## Source Code References

**Primary Implementation Files:**
- `libraries/StorageManager/StorageManager.h` - Core interface definitions and storage type enumeration
- `libraries/StorageManager/StorageManager.cpp` - Memory layout tables and access method implementations
- `libraries/AP_Param/AP_Param.cpp` - Parameter system integration with StorageManager
- `libraries/AP_Mission/AP_Mission.cpp` - Mission storage interface and SD card extension

**Related Documentation:**
- `libraries/AP_Param/README.md` - Parameter system architecture documentation
- `libraries/AP_Mission/README.md` - Mission planning system documentation
- Technical Specification Section 6.2 - Database Design and embedded storage architecture

**Testing and Validation:**
- `Tools/autotest/` - Automated storage system testing framework
- `libraries/StorageManager/examples/` - Storage access pattern examples
- Hardware-in-the-loop testing validation across diverse flight controller platforms

This comprehensive documentation ensures that ArduPilot developers and integrators have complete understanding of the StorageManager system's capabilities, limitations, and proper usage patterns for safe and reliable autonomous vehicle operations.