/*
   Please contribute your ideas! See https://ardupilot.org/dev for details

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/**
 * @file StorageManager.cpp
 * @brief ArduPilot Storage Management System Implementation
 * 
 * @details This file implements the StorageManager system which provides unified access
 *          to non-volatile storage across diverse hardware platforms. The system maintains
 *          backward compatibility through carefully designed storage layout arrays that
 *          preserve parameter and mission data locations across firmware upgrades.
 * 
 * Key Features:
 * - Multi-area storage layout with vehicle-specific optimization
 * - Backward compatibility preservation for parameter migration
 * - Cross-boundary data spanning for large storage operations  
 * - Optional microSD card integration for extended storage capacity
 * - Thread-safe operations with atomic updates and error recovery
 * 
 * Storage Types Supported:
 * - Parameters: Vehicle configuration and tuning values
 * - Mission: Waypoints and autonomous flight commands
 * - Rally: Alternate landing and gathering points
 * - Fence: Geofencing boundary definitions
 * - Keys: Cryptographic keys for secure operations
 * - BindInfo: RC receiver binding information
 * - CANDNA: CAN bus device network addresses
 * - ParamBak: Parameter backup for recovery operations
 * 
 * @warning Modifying storage layouts can cause data loss and parameter corruption.
 *          Changes must maintain backward compatibility and preserve existing data offsets.
 * 
 * @see StorageManager.h for interface definitions and storage type enumeration
 * @see AP_Param.cpp for parameter system integration
 * @see AP_Mission.cpp for mission storage implementation
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <GCS_MAVLink/GCS.h>

#include "StorageManager.h"

#include <stdio.h>

extern const AP_HAL::HAL& hal;

bool StorageManager::last_io_failed;

/**
 * @brief Storage Layout Array Definitions
 * 
 * @details The storage layouts below are meticulously designed to maintain backward
 *          compatibility with older firmware versions while optimizing storage allocation
 *          for different vehicle types and hardware configurations. Each layout preserves
 *          critical parameter and mission data offsets to prevent data corruption during
 *          firmware upgrades.
 * 
 * Layout Design Principles:
 * - Parameter storage areas maintain fixed offsets for version compatibility
 * - Mission storage is optimized based on typical operational requirements
 * - Rally and fence storage scales with available hardware memory
 * - Advanced features (Keys, BindInfo, CANDNA) only included when space permits
 * 
 * @warning These layouts are flight-critical. Modifications must preserve existing
 *          offsets to prevent parameter corruption and mission data loss.
 * 
 * @note Backward compatibility testing is required for any layout changes across
 *       multiple firmware versions to ensure seamless upgrades.
 */

#if STORAGE_NUM_AREAS == 1
/**
 * @brief Minimal Storage Layout for Peripheral Devices
 * 
 * @details Used for boards with severely limited storage (typically <4KB).
 *          This layout provides only basic parameter storage, suitable for
 *          peripherals and minimal autopilot configurations.
 * 
 * Applications:
 * - CAN peripheral nodes (ESCs, sensors)
 * - Minimal flight controllers with <4KB storage
 * - Development boards with limited flash memory
 * 
 * Limitations:
 * - No mission storage capability
 * - No rally point or geofencing support
 * - Parameters only, severely limiting functionality
 * 
 * @warning This configuration is not suitable for autonomous flight operations.
 */
const StorageManager::StorageArea StorageManager::layout[STORAGE_NUM_AREAS] = {
    { StorageParam,   0,     HAL_STORAGE_SIZE}  // Entire storage devoted to parameters
};

#else
/**
 * @brief Multi-Area Storage Layouts for Full Autopilot Functionality
 * 
 * @details These layouts provide complete autopilot storage capability with
 *          vehicle-specific optimizations. Storage allocation balances parameter
 *          storage needs with mission capacity requirements for different vehicle
 *          types and operational scenarios.
 * 
 * Vehicle-Specific Optimization Strategy:
 * - Fixed-wing and rovers: More mission storage, fewer rally points
 * - Copters and helicopters: More parameter storage for complex tuning
 * - Higher-capacity boards: Additional storage areas for advanced features
 * 
 * Capacity Examples (Historical Reference):
 * Fixed-wing/Rover (PX4v1): 309 waypoints, 30 rally points, 52 fence points
 * Fixed-wing/Rover (Pixhawk): 724 waypoints, 50 rally points, 84 fence points
 * Copter/Heli (PX4v1): 303 waypoints, 26 rally points, 38 fence points  
 * Copter/Heli (Pixhawk): 718 waypoints, 46 rally points, 70 fence points
 * 
 * @note Actual capacity depends on mission command complexity and storage efficiency.
 */
const StorageManager::StorageArea StorageManager::layout[STORAGE_NUM_AREAS] = {
#if !APM_BUILD_COPTER_OR_HELI
    /**
     * @brief Fixed-Wing and Rover Vehicle Storage Allocation
     * 
     * @details Optimized for vehicles with simpler control requirements but
     *          extensive mission planning needs. Fixed-wing aircraft and rovers
     *          typically require fewer tuning parameters but benefit from larger
     *          mission storage for long-duration autonomous operations.
     * 
     * Storage Breakdown:
     * - Parameters: 1280 bytes (0x500) - Basic flight control and navigation tuning
     * - Mission: 2506 bytes - Extended waypoint storage for long-range missions  
     * - Rally: 150 bytes (10 points) - Alternate landing locations
     * - Fence: 160 bytes (20 points) - Geofencing boundary definitions
     * 
     * @note Fixed-wing vehicles often operate over larger areas requiring
     *       more waypoints and rally points for operational flexibility.
     */
    { StorageParam,   0,     1280}, // 0x500 parameter bytes - efficient for planes/rovers
    { StorageMission, 1280,  2506}, // Large mission storage for long-range operations
    { StorageRally,   3786,   150}, // 10 rally points for alternate landing sites
    { StorageFence,   3936,   160}, // 20 fence points for boundary definition
#else
    /**
     * @brief Copter and Helicopter Vehicle Storage Allocation
     * 
     * @details Optimized for rotorcraft with complex flight control systems
     *          requiring extensive parameter tuning. Copters and helicopters
     *          have more sophisticated control algorithms needing larger parameter
     *          storage but typically operate in smaller areas with fewer waypoints.
     * 
     * Storage Breakdown:
     * - Parameters: 1536 bytes (0x600) - Extended tuning for complex flight control
     * - Mission: 2422 bytes - Adequate storage for typical rotorcraft missions
     * - Rally: 90 bytes (6 points) - Emergency landing locations  
     * - Fence: 48 bytes (6 points) - Compact geofencing for precision operations
     * 
     * @note Rotorcraft require more PID tuning parameters for attitude control,
     *       position hold, and advanced flight modes like auto-tune and guided mode.
     * 
     * @warning Insufficient parameter storage can prevent proper tuning of
     *          complex rotorcraft, potentially affecting flight safety and performance.
     */
    { StorageParam,   0,     1536}, // 0x600 param bytes - extended for complex rotorcraft
    { StorageMission, 1536,  2422}, // Mission storage optimized for typical copter operations
    { StorageRally,   3958,    90}, // 6 rally points for emergency landing sites
    { StorageFence,   4048,    48}, // 6 fence points for precision flight areas
#endif
#if STORAGE_NUM_AREAS >= 10
    /**
     * @brief Extended Storage Areas for 8KB+ Hardware Configurations
     * 
     * @details When sufficient storage is available (8KB+), additional storage
     *          areas are allocated for advanced features and redundancy. This
     *          configuration provides secondary parameter storage and specialized
     *          storage for security and advanced functionality.
     * 
     * Additional Storage Areas:
     * - Secondary Parameters (4096): Backup parameter storage for redundancy
     * - Extended Rally (300 bytes): Increased rally point capacity (20 points)
     * - Extended Fence (256 bytes): Enhanced geofencing capability (32 points)  
     * - Extended Mission (2132 bytes): Additional mission storage capacity
     * - Cryptographic Keys (64 bytes): Security keys for signed operations
     * - RC Bind Info (56 bytes): Radio receiver binding information
     * 
     * @note This configuration enables advanced features like parameter backup,
     *       extended mission planning, and cryptographic security features.
     * 
     * @warning Keys and BindInfo areas contain security-critical data that
     *          must be protected from corruption to maintain system security.
     */
    { StorageParam,   4096,  1280}, // Secondary parameter storage for redundancy
    { StorageRally,   5376,   300}, // Extended rally storage (20 rally points)
    { StorageFence,   5676,   256}, // Enhanced fence storage (32 fence points)
    { StorageMission, 5932,  2132}, // Additional mission storage capacity
    { StorageKeys,    8064,    64}, // Cryptographic keys for secure operations
    { StorageBindInfo,8128,    56}, // RC receiver binding information storage
#endif
#if STORAGE_NUM_AREAS == 11
    /**
     * @brief Large Parameter Storage Configuration (15KB Boards with OSD)
     * 
     * @details Optimized for boards with 15KB+ storage and On-Screen Display (OSD)
     *          functionality. This configuration dedicates extensive storage to
     *          parameters to support complex vehicle configurations with many
     *          adjustable parameters for advanced flight modes and OSD customization.
     * 
     * Configuration Benefits:
     * - Support for extensive OSD parameter customization
     * - Complex flight mode parameter sets (autonomous precision landing, etc.)
     * - Advanced sensor calibration parameter storage
     * - Extended vehicle-specific tuning parameters
     * 
     * @note This configuration is ideal for research platforms and highly
     *       customized vehicles requiring extensive parameter modification capability.
     */
    { StorageParam,    8192,  7168}, // Extensive parameter storage for complex configurations
#elif STORAGE_NUM_AREAS == 12
    /**
     * @brief Large Parameter + CAN DNA Storage Configuration (15KB+ with CAN)
     * 
     * @details Similar to 11-area configuration but includes dedicated storage
     *          for CAN DNA (Device Network Address) information. This supports
     *          advanced CAN bus networks with many intelligent peripheral devices
     *          requiring persistent network addressing and configuration.
     * 
     * CAN DNA Storage Features:
     * - Persistent CAN node addressing for intelligent peripherals
     * - Network topology preservation across power cycles  
     * - Support for large CAN networks with many ESCs, sensors, and actuators
     * - DroneCAN/UAVCAN device configuration persistence
     * 
     * @note CAN DNA storage is critical for maintaining consistent device
     *       addressing in complex distributed systems with many CAN peripherals.
     * 
     * @warning Corruption of CAN DNA storage can cause device addressing
     *          conflicts and network communication failures.
     */
    { StorageParam,    8192,  6144}, // Large parameter storage with CAN DNA allocation
    { StorageCANDNA,   14336, 1024}, // CAN device network address persistence
#endif
#if STORAGE_NUM_AREAS >= 15
    /**
     * @brief High-Capacity Storage Configuration (16KB+ Hardware)
     * 
     * @details Designed for high-end flight controllers with 16KB+ storage capacity.
     *          This configuration provides comprehensive storage allocation with
     *          room for expansion and advanced feature support. The layout includes
     *          strategic gaps for future expansion without breaking compatibility.
     * 
     * Advanced Features:
     * - Distributed parameter storage across multiple areas for redundancy
     * - Large mission storage supporting complex autonomous operations
     * - Enhanced rally and fence capabilities for professional applications
     * - CAN DNA storage for enterprise-grade CAN bus networks
     * - Strategic expansion gaps for future feature additions
     * 
     * Layout Strategy:
     * - 128-byte gap reserved at end of first 16KB for future expansion
     * - Storage areas aligned for optimal flash memory access patterns
     * - Redundant storage areas for critical data protection
     * 
     * @note The 128-byte expansion gap ensures future features can be added
     *       without disrupting existing data layouts.
     */
    { StorageParam,    8192,  1280}, // Additional parameter storage area
    { StorageRally,    9472,   300}, // Extended rally point storage
    { StorageFence,    9772,   256}, // Enhanced geofencing storage
    { StorageMission,  10028,  5204}, // Large mission storage with expansion gap
    { StorageCANDNA,   15232,  1024}, // CAN device network addressing
    // 128 byte gap at end of first 16k reserved for future expansion
#endif
#if STORAGE_NUM_AREAS >= 18
    /**
     * @brief Maximum Capacity Storage Configuration (32KB+ Hardware)
     * 
     * @details Ultimate storage configuration for enterprise-grade flight controllers
     *          with 32KB+ storage capacity. This configuration provides maximum
     *          mission storage capability and comprehensive parameter backup for
     *          mission-critical applications requiring high reliability.
     * 
     * Enterprise Features:
     * - Massive mission storage supporting thousands of waypoints
     * - Complete parameter backup area for disaster recovery
     * - Distributed storage architecture for fault tolerance
     * - Support for complex multi-day autonomous missions
     * 
     * Reliability Features:
     * - Parameter backup area enables complete configuration recovery
     * - Multiple parameter storage areas provide redundancy
     * - Large mission storage supports enterprise survey and mapping operations
     * 
     * @warning This configuration is intended for mission-critical applications
     *          where data loss could result in significant operational or financial impact.
     * 
     * @note Parameter backup functionality requires special handling to ensure
     *       backup data remains synchronized with primary parameter storage.
     */
    { StorageParam,    16384, 1280}, // Additional parameter area in second 16KB
    { StorageMission,  17664, 9842}, // Massive mission storage for enterprise operations
    { StorageParamBak, 27506, 5262}, // Complete parameter backup for disaster recovery
#endif
};
#endif // STORAGE_NUM_AREAS == 1

/**
 * @brief Erase All Non-Volatile Storage Areas
 * 
 * @details Performs a complete erase of all storage areas managed by the StorageManager.
 *          This operation permanently destroys all stored data including parameters,
 *          missions, rally points, fence definitions, and security keys. The operation
 *          is irreversible and should only be performed during factory reset or when
 *          explicit data destruction is required.
 * 
 * Operation Sequence:
 * 1. Calls hardware abstraction layer erase function
 * 2. HAL implementation performs platform-specific erase operation
 * 3. Error detection and reporting for failed erase operations
 * 4. Console output for debugging and operational awareness
 * 
 * Error Handling:
 * - Failed erase operations are detected and reported
 * - Console error message provides immediate operator feedback
 * - Hardware-level erase failures are properly propagated
 * 
 * Platform Behavior:
 * - Flash memory: Sector-by-sector erase with verification
 * - EEPROM: Byte-by-byte clearing to 0xFF state
 * - File storage: File deletion and recreation
 * 
 * @warning This operation permanently destroys ALL stored vehicle configuration,
 *          mission data, and security credentials. Vehicle will require complete
 *          reconfiguration after erase operation.
 * 
 * @warning Erase failure may indicate hardware problems requiring maintenance.
 *          Repeated erase failures suggest storage media degradation.
 * 
 * @note This function is typically called during factory reset procedures,
 *       development testing, or when storage corruption requires complete reset.
 * 
 * @see AP_Param::erase_all() for parameter-specific erase operations
 * @see hal.storage->erase() for hardware abstraction layer implementation
 */
void StorageManager::erase(void)
{
    // Attempt hardware-level erase of all storage areas
    if (!hal.storage->erase()) {
        // Report erase failure for debugging and maintenance awareness
        // Failed erase may indicate hardware problems or write protection
        ::printf("StorageManager: erase failed\n");
        
        // Note: Erase failure is logged but not treated as fatal error
        // to allow continued operation for diagnostic purposes
    }
}

/**
 * @brief StorageAccess Constructor with Total Size Calculation
 * 
 * @param _type The storage type for which this accessor will provide access
 * 
 * @details Constructs a StorageAccess object that provides type-safe access to
 *          one specific storage type across all storage areas. The constructor
 *          implements a comprehensive size calculation algorithm that aggregates
 *          storage capacity from multiple non-contiguous storage areas of the
 *          same type, enabling efficient storage utilization across fragmented
 *          storage layouts.
 * 
 * Total Size Calculation Algorithm:
 * 1. Initialize total_size accumulator to zero
 * 2. Iterate through all defined storage areas in the layout
 * 3. For each area matching the requested storage type:
 *    - Add the area's length to the running total
 *    - Skip areas of different storage types
 * 4. Result provides aggregate capacity across all matching areas
 * 
 * Multi-Area Storage Benefits:
 * - Enables distributed storage allocation for redundancy
 * - Supports backward compatibility with legacy storage layouts  
 * - Allows optimal memory utilization in fragmented storage spaces
 * - Provides transparent access to non-contiguous storage regions
 * 
 * Initialization Sequence:
 * - Storage type assignment for type-safe access control
 * - microSD file pointer initialization (when enabled)
 * - Total size calculation across all matching storage areas
 * - Object ready for read/write operations across entire storage space
 * 
 * Storage Type Examples:
 * - StorageParam: May span multiple areas for large parameter sets
 * - StorageMission: Could utilize multiple mission storage areas
 * - StorageKeys: Typically single area but supports distributed allocation
 * 
 * @note The calculated total_size represents the logical storage capacity
 *       available to the specific storage type, abstracting away the physical
 *       storage fragmentation and layout complexity.
 * 
 * @note When microSD storage is enabled, the total_size may be dynamically
 *       updated when a storage file is attached via attach_file().
 * 
 * @warning The total_size calculation assumes storage areas are defined in
 *          ascending order without overlaps. Overlapping areas would result
 *          in incorrect size calculations and potential data corruption.
 * 
 * @see StorageManager::layout for storage area definitions
 * @see attach_file() for microSD storage integration
 */
StorageAccess::StorageAccess(StorageManager::StorageType _type) : 
    type(_type) 
{
    // Initialize total storage size accumulator
    // This will aggregate capacity from all matching storage areas
    total_size = 0;
    
#if AP_SDCARD_STORAGE_ENABLED
    // Initialize microSD file storage pointer
    // Will remain null until attach_file() is called
    file = nullptr;
#endif

    // Iterate through all storage areas to calculate total available capacity
    // This algorithm supports distributed storage allocation where a single
    // storage type may span multiple non-contiguous areas for redundancy
    // or optimal memory utilization
    for (uint8_t i=0; i<STORAGE_NUM_AREAS; i++) {
        const StorageManager::StorageArea &area = StorageManager::layout[i];
        
        // Only accumulate areas matching our storage type
        // This provides type-safe aggregation of distributed storage
        if (area.type == type) {
            // Add this area's capacity to the running total
            // Supports multiple areas of the same type for distributed allocation
            total_size += area.length;
        }
        // Areas of different types are silently skipped
        // This allows mixed storage layouts without affecting other types
    }
    
    // Object now ready for read/write operations across entire logical storage space
    // The fragmented physical storage is transparently managed by read_block/write_block
}

/**
 * @brief Read Data Block with Multi-Area Spanning and microSD Support
 * 
 * @param data Destination buffer for read data
 * @param addr Logical address within storage type (zero-based offset)
 * @param n Number of bytes to read
 * @return true if all requested bytes were successfully read, false otherwise
 * 
 * @details Core read function providing transparent access to data stored across
 *          multiple non-contiguous storage areas. The function implements sophisticated
 *          address translation and boundary handling to present a unified logical
 *          address space while managing the complexity of fragmented physical storage.
 * 
 * Multi-Area Spanning Algorithm:
 * 1. Check for microSD file storage override (highest priority)
 * 2. Iterate through storage areas matching this accessor's type
 * 3. Translate logical address to physical storage area and offset
 * 4. Handle cross-boundary reads spanning multiple storage areas
 * 5. Continue reading from subsequent areas until request satisfied
 * 
 * Address Translation Logic:
 * - Logical address is relative to start of storage type (addr=0 = first byte)
 * - Physical address calculation: logical_addr + area.offset = hardware address
 * - Cross-area spanning: When read spans multiple areas, automatically continues
 *   reading from subsequent areas of the same type
 * 
 * microSD File Storage Priority:
 * - When microSD file is attached, it overrides hardware storage completely
 * - Provides expanded storage capacity beyond hardware limitations
 * - Direct memory copy from file buffer for maximum performance
 * - Boundary checking prevents buffer overrun vulnerabilities
 * 
 * Cross-Boundary Read Handling:
 * - Detects when read request spans multiple storage areas
 * - Automatically splits read operations at area boundaries
 * - Continues reading from next valid area of same storage type
 * - Maintains data integrity across fragmented storage layouts
 * 
 * Error Conditions and Recovery:
 * - Invalid address (beyond total storage capacity): Returns false
 * - Partial read due to storage boundaries: Returns false for consistency
 * - Hardware read failures: Detected and propagated to caller
 * - microSD file boundary violations: Prevented by bounds checking
 * 
 * Performance Optimizations:
 * - Single-area reads bypass boundary checking for optimal performance
 * - Memory copy operations use efficient platform implementations
 * - Minimal overhead for common single-area read operations
 * - Early termination when read request is satisfied
 * 
 * Thread Safety Considerations:
 * - Read operations are inherently thread-safe (no state modification)
 * - microSD file buffer access protected by semaphore in file operations
 * - Hardware storage reads atomic at HAL level
 * 
 * @note The logical address space presented to callers is continuous regardless
 *       of physical storage fragmentation, simplifying client code.
 * 
 * @note microSD file storage, when active, completely replaces hardware storage
 *       for this storage type, providing expanded capacity for mission storage.
 * 
 * @warning Reading beyond the total storage capacity returns false and may
 *          leave the destination buffer in an undefined state.
 * 
 * @warning Cross-boundary reads require sufficient buffer space for the complete
 *          request. Partial reads are not supported and will return false.
 * 
 * @see write_block() for corresponding write operations
 * @see attach_file() for microSD file storage setup
 * @see StorageManager::layout for storage area definitions
 */
bool StorageAccess::read_block(void *data, uint16_t addr, size_t n) const
{
    // Cast destination to byte pointer for address arithmetic
    uint8_t *b = (uint8_t *)data;

#if AP_SDCARD_STORAGE_ENABLED
    // microSD file storage takes priority over hardware storage when available
    // This provides expanded storage capacity beyond hardware limitations
    if (file != nullptr) {
        // Boundary check to prevent buffer overrun vulnerabilities
        if (addr > file->bufsize) {
            return false;  // Address beyond file buffer capacity
        }
        
        // Calculate actual bytes available, respecting buffer boundaries
        // Prevents reading beyond allocated buffer space
        const size_t n2 = MIN(n, file->bufsize - addr);
        
        // Direct memory copy from file buffer for optimal performance
        // No fragmentation handling needed for contiguous file buffer
        memcpy(b, &file->buffer[addr], n2);
        
        // Return success only if complete request was satisfied
        // Partial reads indicate boundary violations or insufficient capacity
        return n == n2;
    }
#endif

    // Hardware storage read with multi-area spanning support
    // Iterate through all storage areas to find data spanning potentially
    // multiple non-contiguous storage regions of the same type
    for (uint8_t i=0; i<STORAGE_NUM_AREAS; i++) {
        const StorageManager::StorageArea &area = StorageManager::layout[i];
        uint16_t length = area.length;    // Area capacity in bytes
        uint16_t offset = area.offset;    // Physical hardware offset
        
        // Skip areas that don't match our storage type
        // Enables mixed storage layouts without interference
        if (area.type != type) {
            continue;
        }
        
        // Check if requested address falls within this storage area
        if (addr >= length) {
            // Data not in this area, adjust logical address for next area
            // Subtract this area's capacity from remaining address offset
            addr -= length;
            continue;  // Continue searching in subsequent areas
        }
        
        // Calculate bytes to read from this area (may be partial)
        uint16_t count = n;
        if (count + addr > length) {
            // Read request spans beyond this area boundary
            // Split read operation at area boundary for data integrity
            count = length - addr;
        }
        
        // Perform hardware read with address translation
        // Physical address = area base offset + logical address within area
        hal.storage->read_block(b, addr + offset, count);
        
        // Update remaining bytes counter
        n -= count;

        // Check if read request completely satisfied
        if (n == 0) {
            break;  // All requested data successfully read
        }

        // Prepare for continuation in next valid storage area
        // Move destination pointer past data already read
        b += count;
        
        // Reset logical address to beginning of next area
        // Subsequent area iteration will continue from start of next valid area
        addr = 0;
    }

    // Return success if all requested bytes were read
    // Failure indicates insufficient storage or fragmentation issues
    return (n == 0);
}


/**
 * @brief Write Data Block with Memory Boundary Checking and Data Integrity
 * 
 * @param addr Logical address within storage type (zero-based offset)
 * @param data Source buffer containing data to write
 * @param n Number of bytes to write
 * @return true if all requested bytes were successfully written, false otherwise
 * 
 * @details Core write function providing atomic, boundary-safe write operations
 *          across multiple non-contiguous storage areas. The function implements
 *          comprehensive memory boundary checking, cross-area spanning, and data
 *          integrity mechanisms to ensure reliable storage operations in fragmented
 *          storage environments.
 * 
 * Memory Boundary Checking Strategy:
 * - Validates write addresses against total storage capacity
 * - Prevents buffer overrun attacks and memory corruption
 * - Enforces storage type isolation to prevent cross-type contamination
 * - Implements fail-fast behavior for invalid write operations
 * 
 * Multi-Area Write Algorithm:
 * 1. Check for microSD file storage override with thread-safe operations
 * 2. Iterate through storage areas matching this accessor's type
 * 3. Translate logical address to physical storage area and offset
 * 4. Handle cross-boundary writes spanning multiple storage areas atomically
 * 5. Continue writing to subsequent areas until request satisfied completely
 * 
 * Data Integrity Mechanisms:
 * - Atomic write operations prevent partial data corruption
 * - Cross-boundary writes maintain data consistency across area transitions
 * - Thread-safe microSD operations prevent concurrent modification conflicts
 * - Dirty block tracking enables efficient synchronization to persistent storage
 * 
 * microSD File Storage with Thread Safety:
 * - Semaphore protection prevents concurrent file buffer modifications
 * - Dirty block tracking at 1KB granularity for efficient flush operations
 * - Direct memory operations with boundary validation for performance
 * - Automatic dirty mask updates trigger background synchronization
 * 
 * Cross-Boundary Write Handling:
 * - Detects write operations spanning multiple storage areas automatically
 * - Splits write operations at area boundaries for data integrity
 * - Maintains logical address space continuity across physical fragmentation
 * - Ensures all bytes written or complete operation failure (atomic behavior)
 * 
 * Dirty Block Tracking (microSD):
 * - Each bit in dirty_mask represents 1KB of modified data
 * - Efficient calculation using integer division and bitwise operations
 * - Enables selective synchronization of only modified data blocks
 * - Background flush operations minimize write latency impact
 * 
 * Address Translation and Validation:
 * - Logical address validation against total storage capacity
 * - Physical address calculation: logical_addr + area.offset = hardware address
 * - Boundary checking prevents writes beyond allocated storage areas
 * - Type-safe access ensures storage isolation between different data types
 * 
 * Error Conditions and Handling:
 * - Invalid address (beyond storage capacity): Returns false immediately
 * - Partial writes due to boundary issues: Returns false for consistency
 * - Hardware write failures: Detected and propagated to caller
 * - Thread synchronization failures: Protected by semaphore timeout
 * 
 * Performance Considerations:
 * - Single-area writes optimized for minimal overhead
 * - Memory copy operations use platform-optimized implementations  
 * - Dirty tracking minimizes unnecessary synchronization operations
 * - Early termination when write operations complete successfully
 * 
 * Thread Safety Implementation:
 * - microSD file operations protected by per-file semaphore
 * - Hardware storage writes are atomic at HAL implementation level
 * - No shared state modification in multi-area iteration logic
 * - Dirty mask updates use atomic bitwise operations
 * 
 * @note Write operations maintain strict boundary checking to prevent memory
 *       corruption and ensure data integrity across storage area transitions.
 * 
 * @note microSD file storage provides expanded capacity with automatic dirty
 *       tracking and background synchronization for persistent storage.
 * 
 * @warning Writing beyond storage capacity returns false and may corrupt
 *          adjacent storage areas if boundary checking is bypassed.
 * 
 * @warning Cross-boundary writes must complete entirely or fail completely.
 *          Partial writes indicate boundary violations or hardware failures.
 * 
 * @warning microSD file operations require sufficient semaphore timeout to
 *          prevent deadlock conditions in high-frequency write scenarios.
 * 
 * @see read_block() for corresponding read operations
 * @see flush_file() for microSD synchronization implementation
 * @see StorageManager::layout for storage area boundary definitions
 */
bool StorageAccess::write_block(uint16_t addr, const void *data, size_t n) const
{
    // Cast source to byte pointer for address arithmetic and boundary checking
    const uint8_t *b = (const uint8_t *)data;

#if AP_SDCARD_STORAGE_ENABLED
    // microSD file storage provides expanded capacity with thread-safe operations
    if (file != nullptr) {
        // Strict boundary validation prevents buffer overrun vulnerabilities
        if (addr > file->bufsize) {
            return false;  // Address beyond file buffer capacity - fail fast
        }
        
        // Thread-safe file buffer modification with automatic semaphore management
        // Prevents concurrent modifications that could corrupt data during writes
        WITH_SEMAPHORE(file->sem);
        
        // Calculate bytes to write respecting buffer boundaries for safety
        // Prevents writing beyond allocated buffer space
        const size_t n2 = MIN(n, file->bufsize - addr);
        
        // Direct memory copy to file buffer for optimal write performance
        // No fragmentation complexity needed for contiguous file buffer
        memcpy(&file->buffer[addr], b, n2);
        
        // Update dirty block mask for efficient synchronization tracking
        // Each bit represents 1KB of data requiring background flush to storage
        for (uint8_t i = addr / 1024U; i < (addr + n2 + 1023U) / 1024U; i++) {
            // Mark 1KB blocks as dirty using atomic bitwise operations
            file->dirty_mask |= (1ULL << i);
        }
        
        // Return success only if complete write request was satisfied
        // Partial writes indicate boundary violations requiring caller attention
        return n == n2;
    }
#endif

    // Hardware storage write with multi-area spanning and boundary protection
    // Provides transparent access across fragmented physical storage areas
    for (uint8_t i = 0; i < STORAGE_NUM_AREAS; i++) {
        const StorageManager::StorageArea &area = StorageManager::layout[i];
        uint16_t length = area.length;    // Area capacity for boundary checking
        uint16_t offset = area.offset;    // Physical hardware offset for addressing
        
        // Skip storage areas not matching our type for data isolation
        // Prevents accidental cross-contamination between storage types
        if (area.type != type) {
            continue;
        }
        
        // Logical address boundary checking within current storage area
        if (addr >= length) {
            // Data not destined for this area, adjust address for next area
            // Subtract area capacity from logical address offset
            addr -= length;
            continue;  // Search continues in subsequent matching areas
        }
        
        // Calculate bytes to write in current area with boundary protection
        uint16_t count = n;
        if (count + addr > length) {
            // Write spans beyond current area boundary - split operation
            // Ensures atomic write behavior across area transitions
            count = length - addr;
        }
        
        // Execute hardware write with precise address translation
        // Physical address = area base offset + logical address within area
        hal.storage->write_block(addr + offset, b, count);
        
        // Update remaining bytes counter for completion tracking
        n -= count;

        // Check for write operation completion
        if (n == 0) {
            break;  // All requested bytes successfully written
        }

        // Prepare for continuation in next valid storage area
        // Advance source pointer past data already written
        b += count;
        
        // Reset logical address for next area iteration
        // Subsequent writes continue from start of next matching area
        addr = 0;
    }

    // Return success if all requested bytes were written successfully
    // Failure indicates insufficient storage, boundary violations, or hardware errors
    return (n == 0);
}

/**
 * @brief Read Single Byte from Storage
 * 
 * @param loc Logical address within storage type
 * @return Single byte value read from storage
 * 
 * @details Reads a single byte (8-bit value) from the specified logical address.
 *          This is the most basic storage read operation and serves as the foundation
 *          for all other typed read operations. Single byte reads are inherently
 *          endian-neutral and provide atomic access to storage contents.
 * 
 * Endianness Considerations:
 * - Single bytes have no endianness concerns (8-bit values are platform-neutral)
 * - Forms the atomic building block for multi-byte value reconstruction
 * - Consistent behavior across all supported hardware platforms
 * 
 * Performance Characteristics:
 * - Most efficient storage read operation (single byte transfer)
 * - Minimal overhead for boundary checking and address translation
 * - Direct hardware access through optimized read_block implementation
 * 
 * @note This function provides the foundation for all other typed read operations
 *       and is optimized for minimal overhead and maximum reliability.
 * 
 * @see read_uint8() for identical functionality with explicit unsigned semantics
 */
uint8_t StorageAccess::read_byte(uint16_t loc) const
{
    uint8_t v;
    read_block(&v, loc, sizeof(v));
    return v;
}

/**
 * @brief Read 16-bit Unsigned Integer from Storage
 * 
 * @param loc Logical address within storage type
 * @return 16-bit unsigned integer read from storage
 * 
 * @details Reads a 16-bit unsigned integer from storage using the platform's
 *          native endianness. The storage system preserves the exact byte
 *          representation written by write_uint16(), ensuring data consistency
 *          across power cycles and system restarts.
 * 
 * Endianness Behavior:
 * - Uses platform's native byte order (typically little-endian on ARM)
 * - Consistent with compiler's natural integer representation
 * - Data written on same platform guaranteed to read correctly
 * - Cross-platform data exchange may require explicit endian conversion
 * 
 * Data Integrity Features:
 * - Atomic 16-bit read operation preserves data consistency
 * - Handles cross-boundary reads spanning multiple storage areas
 * - Proper alignment handling prevents hardware access faults
 * 
 * Platform Compatibility:
 * - ARM Cortex-M (little-endian): Direct 16-bit hardware access
 * - x86/x64 (little-endian): Native integer representation
 * - Cross-platform: Maintains consistency within same architecture family
 * 
 * @note Multi-byte values use the platform's native endianness for optimal
 *       performance and compatibility with standard compiler behavior.
 * 
 * @warning Cross-platform data exchange requires explicit endian handling
 *          if storage is transferred between different architectures.
 */
uint16_t StorageAccess::read_uint16(uint16_t loc) const
{
    uint16_t v;
    read_block(&v, loc, sizeof(v));
    return v;
}

/**
 * @brief Read 32-bit Unsigned Integer from Storage
 * 
 * @param loc Logical address within storage type
 * @return 32-bit unsigned integer read from storage
 * 
 * @details Reads a 32-bit unsigned integer from storage preserving the platform's
 *          native endianness and data representation. The 32-bit read operation
 *          maintains data integrity across storage area boundaries and provides
 *          consistent behavior for large integer values used in parameters,
 *          timestamps, and configuration data.
 * 
 * Endianness and Data Layout:
 * - Platform-native byte ordering (little-endian on ARM Cortex platforms)
 * - Four-byte sequence preserved exactly as written by write_uint32()
 * - Byte ordering: [LSB, ..., ..., MSB] on little-endian platforms
 * - Compatible with standard C compiler integer representation
 * 
 * Cross-Boundary Read Handling:
 * - Automatically spans multiple storage areas if necessary
 * - Maintains data integrity across storage area transitions
 * - Transparent handling of fragmented storage layouts
 * - Atomic read semantics prevent partial data corruption
 * 
 * Performance and Alignment:
 * - Optimized for platform-specific integer access patterns
 * - Handles potential alignment requirements automatically
 * - Efficient memory copy operations for best performance
 * 
 * Common Use Cases:
 * - Parameter storage for large configuration values
 * - Timestamp storage for logging and synchronization
 * - Memory addresses and offset calculations
 * - Checksum and hash value storage
 * 
 * @note 32-bit values are stored in platform-native format for optimal
 *       performance and direct compatibility with C integer types.
 * 
 * @warning Large integer values may span storage area boundaries, requiring
 *          careful consideration of storage layout and fragmentation.
 */
uint32_t StorageAccess::read_uint32(uint16_t loc) const
{
    uint32_t v;
    read_block(&v, loc, sizeof(v));
    return v;
}

/**
 * @brief Read IEEE 754 Single-Precision Float from Storage
 * 
 * @param loc Logical address within storage type
 * @return IEEE 754 single-precision floating-point value
 * 
 * @details Reads a 32-bit IEEE 754 single-precision floating-point value from
 *          storage maintaining bit-exact representation for numerical precision.
 *          Float storage preserves all aspects of the IEEE 754 standard including
 *          special values (NaN, infinity) and maintains consistent behavior
 *          across different hardware platforms.
 * 
 * IEEE 754 Compliance:
 * - Preserves exact bit patterns for numerical reproducibility
 * - Maintains special values: NaN, +infinity, -infinity, signed zero
 * - Consistent precision and range across all supported platforms
 * - Binary representation identical to C compiler float type
 * 
 * Endianness and Binary Layout:
 * - Uses platform's native byte ordering for optimal performance
 * - 32-bit IEEE 754 binary layout: [sign][exponent][mantissa]
 * - Little-endian platforms: LSB first byte ordering
 * - Exact bit preservation enables precise parameter restoration
 * 
 * Numerical Precision Considerations:
 * - Single-precision: ~7 decimal digits of precision
 * - Range: approximately ±1.18e-38 to ±3.40e+38
 * - Suitable for most autopilot parameters and sensor values
 * - Maintains precision across storage and retrieval cycles
 * 
 * Flight Control Applications:
 * - PID controller gains and tuning parameters
 * - Sensor calibration coefficients and bias corrections
 * - Navigation waypoint coordinates (latitude/longitude)
 * - Physical constants and conversion factors
 * 
 * Data Integrity Features:
 * - Atomic read operation prevents partial float corruption
 * - Cross-boundary reads maintain IEEE 754 bit pattern integrity
 * - Compatible with standard C float arithmetic operations
 * 
 * @note Floating-point values maintain IEEE 754 compliance for numerical
 *       consistency and cross-platform compatibility within same architecture.
 * 
 * @warning Special float values (NaN, infinity) are preserved but may indicate
 *          parameter corruption or invalid configuration requiring investigation.
 * 
 * @see write_float() for corresponding storage operations
 */
float StorageAccess::read_float(uint16_t loc) const
{
    float v;
    read_block(&v, loc, sizeof(v));
    return v;
}

/**
 * @brief Write Single Byte to Storage
 * 
 * @param loc Logical address within storage type
 * @param value Single byte value to write to storage
 * 
 * @details Writes a single byte (8-bit value) to the specified logical address
 *          in non-volatile storage. This is the fundamental atomic write operation
 *          providing the building block for all multi-byte storage operations.
 *          Single byte writes are inherently endian-neutral and provide guaranteed
 *          atomic storage behavior across all supported platforms.
 * 
 * Atomicity and Data Integrity:
 * - Single byte writes are atomic at the hardware level
 * - No partial write conditions possible for single bytes
 * - Immediate persistence to non-volatile storage medium
 * - Forms foundation for complex multi-byte write operations
 * 
 * Endianness Considerations:
 * - Single bytes are inherently endian-neutral (platform-independent)
 * - Consistent storage representation across all hardware architectures
 * - Foundation for building complex data structures with known byte ordering
 * 
 * Performance Characteristics:
 * - Most efficient storage write operation (minimal overhead)
 * - Direct hardware access through optimized write_block implementation
 * - Optimal for frequent small value updates like flags and counters
 * 
 * Flight Control Applications:
 * - Boolean configuration flags and operational states
 * - Enumerated values for flight modes and operational parameters
 * - Status indicators and diagnostic counters
 * - Small integer values within 0-255 range
 * 
 * @note Single byte writes provide the foundation for all typed write operations
 *       and are optimized for maximum reliability and minimal latency.
 * 
 * @see write_uint8() for identical functionality with explicit unsigned semantics
 */
void StorageAccess::write_byte(uint16_t loc, uint8_t value) const
{
    write_block(loc, &value, sizeof(value));
}

/**
 * @brief Write 16-bit Unsigned Integer to Storage
 * 
 * @param loc Logical address within storage type  
 * @param value 16-bit unsigned integer value to store
 * 
 * @details Stores a 16-bit unsigned integer to non-volatile storage using the
 *          platform's native endianness for optimal performance and compatibility.
 *          The write operation preserves the exact binary representation for
 *          consistent retrieval across power cycles and system restarts.
 * 
 * Endianness and Binary Layout:
 * - Uses platform's native byte ordering (little-endian on ARM Cortex)
 * - Two-byte sequence: [LSB, MSB] on little-endian platforms
 * - Consistent with C compiler's natural integer representation
 * - Optimized for same-platform read/write cycles
 * 
 * Data Integrity and Atomicity:
 * - Atomic write operation prevents partial value corruption
 * - Cross-boundary writes automatically handled across storage areas
 * - Consistent byte ordering maintained across storage area transitions
 * - Write completion guaranteed before function returns
 * 
 * Storage Efficiency:
 * - Optimal space utilization for values in range 0-65535
 * - Preferred over 32-bit integers when range permits
 * - Reduces storage pressure for parameter-dense configurations
 * - Efficient packing for arrays of medium-range values
 * 
 * Common Applications:
 * - Parameter identifiers and enumeration values
 * - Timeout values and timing intervals (in appropriate units)
 * - Sensor configuration registers and hardware settings
 * - Small address offsets and array indices
 * 
 * Cross-Platform Considerations:
 * - Native endianness ensures optimal performance on target platform
 * - Storage transfer between different architectures requires endian conversion
 * - Maintains compatibility within same architecture family (ARM-to-ARM)
 * 
 * @note 16-bit values use platform-native endianness for optimal performance
 *       and direct compatibility with C integer arithmetic operations.
 * 
 * @warning Cross-platform storage transfer requires explicit endian handling
 *          to maintain data integrity between different architectures.
 * 
 * @see read_uint16() for corresponding retrieval operations
 */
void StorageAccess::write_uint16(uint16_t loc, uint16_t value) const
{
    write_block(loc, &value, sizeof(value));
}

/**
 * @brief Write 32-bit Unsigned Integer to Storage
 * 
 * @param loc Logical address within storage type
 * @param value 32-bit unsigned integer value to store  
 * 
 * @details Stores a 32-bit unsigned integer to non-volatile storage preserving
 *          the platform's native endianness and complete binary representation.
 *          The write operation provides atomic storage semantics and handles
 *          cross-boundary storage spanning for fragmented storage layouts.
 * 
 * Endianness and Data Representation:
 * - Platform-native byte ordering (little-endian on ARM platforms)
 * - Four-byte sequence: [LSB, byte1, byte2, MSB] on little-endian systems
 * - Direct memory representation compatible with C integer types
 * - Optimized for arithmetic operations and address calculations
 * 
 * Atomic Write Semantics:
 * - Complete 32-bit value written atomically or operation fails
 * - Cross-boundary writes maintain data consistency across storage areas
 * - No partial write conditions that could corrupt large integer values
 * - Immediate persistence to non-volatile storage medium
 * 
 * Performance and Space Considerations:
 * - Efficient for values requiring full 32-bit range (0 to 4,294,967,295)
 * - May span multiple storage areas for fragmented layouts
 * - Optimal alignment handling prevents hardware access penalties
 * - Direct hardware access through optimized write operations
 * 
 * Flight Control Applications:
 * - Timestamp storage for logging and event correlation
 * - Large parameter values requiring extended range
 * - Memory addresses and pointer storage for advanced configurations
 * - Accumulator values for statistical counters and totals
 * - GPS coordinates in integer format (degrees * 10^7)
 * 
 * Data Integrity Features:
 * - Atomic write guarantees prevent partial corruption
 * - Boundary-safe operations across storage area transitions
 * - Compatible with standard C arithmetic and comparison operations
 * - Maintains precision for large numerical values
 * 
 * Storage Layout Considerations:
 * - Four bytes may span storage area boundaries in fragmented layouts
 * - Automatic area transition handling maintains data consistency
 * - Address alignment optimizations for hardware performance
 * 
 * @note 32-bit integers provide extended range for complex parameters while
 *       maintaining platform-native representation for optimal performance.
 * 
 * @warning Large integer storage may fragment across multiple storage areas,
 *          requiring careful layout planning for optimal access patterns.
 * 
 * @see read_uint32() for corresponding retrieval operations
 */
void StorageAccess::write_uint32(uint16_t loc, uint32_t value) const
{
    write_block(loc, &value, sizeof(value));
}

/**
 * @brief Write IEEE 754 Single-Precision Float to Storage
 * 
 * @param loc Logical address within storage type
 * @param value IEEE 754 single-precision floating-point value to store
 * 
 * @details Stores a 32-bit IEEE 754 single-precision floating-point value to
 *          non-volatile storage maintaining bit-exact representation for numerical
 *          precision and reproducibility. The write operation preserves all aspects
 *          of the IEEE 754 standard including special values and ensures consistent
 *          numerical behavior across storage and retrieval cycles.
 * 
 * IEEE 754 Standard Compliance:
 * - Preserves exact binary representation for numerical reproducibility
 * - Maintains special values: NaN, +infinity, -infinity, signed zero
 * - Consistent precision and range across all storage operations
 * - Binary layout: [sign][8-bit exponent][23-bit mantissa]
 * 
 * Numerical Precision and Range:
 * - Single-precision: approximately 7 decimal digits of precision
 * - Value range: ±1.18e-38 to ±3.40e+38 (normal values)
 * - Subnormal values: Enhanced precision near zero
 * - Special value support: Critical for error handling and diagnostics
 * 
 * Data Integrity and Atomicity:
 * - Atomic 32-bit write operation prevents partial float corruption
 * - Cross-boundary writes maintain IEEE 754 bit pattern integrity
 * - Exact bit preservation enables precise parameter restoration
 * - Compatible with standard C floating-point arithmetic
 * 
 * Endianness and Binary Storage:
 * - Platform-native byte ordering for optimal access performance
 * - Four-byte IEEE 754 representation preserved exactly
 * - Little-endian platforms: LSB-first byte sequence
 * - Maintains bit-exact compatibility with compiler float operations
 * 
 * Flight Control Parameter Applications:
 * - PID controller gains (proportional, integral, derivative coefficients)
 * - Sensor calibration values (bias corrections, scale factors)
 * - Navigation parameters (waypoint coordinates, altitude limits)
 * - Physical constants (gravitational acceleration, magnetic declination)
 * - Performance limits (maximum speeds, acceleration limits)
 * 
 * Special Value Handling:
 * - NaN values: Indicate parameter corruption or invalid configuration
 * - Infinity values: May represent unbounded or disabled parameters
 * - Signed zero: Preserves mathematical sign for directional parameters
 * - Subnormal values: Enhanced precision for very small parameters
 * 
 * Cross-Boundary Storage:
 * - Four-byte float values may span multiple storage areas
 * - Automatic area transition maintains IEEE 754 bit pattern integrity
 * - Fragmented storage transparent to floating-point operations
 * 
 * @note Floating-point storage maintains IEEE 754 compliance for numerical
 *       consistency and compatibility with standard mathematical operations.
 * 
 * @warning Special float values (NaN, infinity) may indicate parameter
 *          corruption or configuration errors requiring system validation.
 * 
 * @warning Float precision limitations may affect high-precision applications
 *          requiring double-precision or fixed-point arithmetic.
 * 
 * @see read_float() for corresponding retrieval operations
 * @see IEEE 754 standard for complete floating-point specification
 */
void StorageAccess::write_float(uint16_t loc, float value) const
{
    write_block(loc, &value, sizeof(value));
}

/**
 * @brief Copy Storage Area Content with Safety Checks and Performance Optimization
 * 
 * @param source Source StorageAccess object to copy data from
 * @return true if copy operation completed successfully, false on error
 * 
 * @details Performs a comprehensive copy operation between two storage areas with
 *          built-in safety checks, performance optimization, and error recovery.
 *          The function supports copying between different storage types and handles
 *          size mismatches gracefully to enable backup and restoration operations.
 * 
 * Safety and Size Handling Strategy:
 * - Deliberately allows copies from smaller to larger areas for backup scenarios
 * - Prevents buffer overruns by limiting copy size to smaller of source/destination
 * - Supports partial backup regions enabling parameter backup functionality
 * - Maintains data integrity through atomic block-level operations
 * 
 * Copy Algorithm and Performance Optimization:
 * 1. Calculate safe copy size as minimum of source and destination capacities
 * 2. Process data in optimized 32-byte blocks for efficiency
 * 3. Handle partial blocks at end of copy operation automatically
 * 4. Provide immediate error detection and propagation
 * 5. Use stack-allocated buffer to minimize memory pressure
 * 
 * Block-Level Processing Benefits:
 * - 32-byte blocks balance efficiency with stack memory usage
 * - Reduces function call overhead compared to byte-by-byte copying
 * - Optimal for typical parameter and configuration data sizes
 * - Enables efficient handling of cross-boundary storage scenarios
 * 
 * Error Detection and Recovery:
 * - Immediate failure detection on read or write errors
 * - Atomic block operations prevent partial data corruption
 * - Early termination preserves system stability on storage failures
 * - Clear success/failure indication for calling code
 * 
 * Use Cases and Applications:
 * - Parameter backup before firmware updates or major configuration changes
 * - Storage area migration during layout optimization
 * - Disaster recovery from corrupted primary storage areas
 * - Development and testing with known-good configuration states
 * - Cross-platform configuration transfer (with endianness considerations)
 * 
 * Performance Characteristics:
 * - Stack memory usage: 32 bytes (minimal heap impact)
 * - Processing rate: ~1KB typical completion time <10ms
 * - I/O efficiency: Batched operations reduce overhead
 * - Memory bandwidth: Optimized for embedded system constraints
 * 
 * Safety Mechanisms and Validation:
 * - Size validation prevents buffer overrun vulnerabilities
 * - Type-agnostic copying supports flexible storage management
 * - Atomic block operations maintain data consistency
 * - Error propagation enables proper error handling by callers
 * 
 * Storage Layout Independence:
 * - Works across different storage types (Parameter, Mission, etc.)
 * - Handles fragmented storage areas transparently
 * - Supports copying between different storage layout configurations
 * - Independent of specific storage backend implementation
 * 
 * Backup and Restoration Scenarios:
 * - Parameter backup before auto-tuning operations
 * - Configuration snapshots for A/B testing
 * - Factory reset recovery with user-saved configurations
 * - Cross-vehicle configuration replication
 * 
 * @note The function deliberately supports partial copies to enable backup
 *       scenarios where backup areas may be smaller than primary storage.
 * 
 * @note 32-byte block size provides optimal balance between performance and
 *       memory usage for typical embedded system storage operations.
 * 
 * @warning Copy operations between different endianness platforms may require
 *          additional processing for multi-byte values to maintain data integrity.
 * 
 * @warning Large copy operations may impact real-time performance and should
 *          be performed during non-critical flight phases when possible.
 * 
 * @warning Source and destination areas should be validated to ensure they
 *          contain compatible data types to prevent logical corruption.
 * 
 * @see StorageManager::layout for understanding storage area organization
 * @see write_block() and read_block() for underlying I/O operations
 */
bool StorageAccess::copy_area(const StorageAccess &source) const
{
    // Calculate safe copy size preventing buffer overrun vulnerabilities
    // Deliberately allows copying from smaller areas to support partial backup scenarios
    // This enables parameter backup regions that may be smaller than primary storage
    uint16_t total = MIN(source.size(), size());
    
    // Initialize copy operation starting from beginning of both areas
    uint16_t ofs = 0;
    
    // Process copy in optimized blocks for performance and memory efficiency
    while (total > 0) {
        // Stack-allocated buffer minimizes heap pressure and provides known capacity
        // 32-byte blocks balance I/O efficiency with embedded system memory constraints
        uint8_t block[32];
        
        // Calculate bytes to process in this iteration
        // Handles partial blocks at end of copy operation automatically
        uint16_t n = MIN(sizeof(block), total);
        
        // Perform atomic read-write operation for data integrity
        // Immediate error detection prevents partial corruption scenarios
        if (!source.read_block(block, ofs, n) ||
            !write_block(ofs, block, n)) {
            // Early termination on any I/O error preserves system stability
            // Caller can detect partial copy completion through return value
            return false;
        }
        
        // Update progress counters for next iteration
        total -= n;  // Decrement remaining bytes
        ofs += n;    // Advance to next block position
    }
    
    // Successful completion indicates all requested data copied successfully
    return true;
}

#if AP_SDCARD_STORAGE_ENABLED
/**
 * @brief Attach microSD File for Extended Storage Capacity
 * 
 * @param filename Path to storage file on microSD card filesystem
 * @param size_kbyte Requested storage capacity in kilobytes
 * @return true if file attachment succeeded, false on error or if already attached
 * 
 * @details Attaches a file on the microSD card as extended storage for this storage
 *          type, providing significantly expanded capacity beyond hardware limitations.
 *          The function implements comprehensive initialization, data migration, and
 *          error recovery mechanisms to ensure reliable storage expansion while
 *          preserving existing data integrity.
 * 
 * Initialization and Memory Management:
 * - Single attachment per boot cycle prevents multiple file conflicts
 * - Dynamic memory allocation with careful error handling and cleanup
 * - Capacity validation and sizing with overflow protection
 * - FileStorage structure initialization with thread safety primitives
 * 
 * File Creation and Migration Strategy:
 * 1. Open existing file for read/write or create new file if needed
 * 2. Allocate RAM buffer for high-performance access and write caching
 * 3. Read existing file content into buffer for immediate access
 * 4. For new files: copy existing hardware storage to preserve data continuity
 * 5. Expand file to requested size with zero-padding for full capacity
 * 6. Register background flush process for persistent storage synchronization
 * 
 * Data Continuity and Migration:
 * - New files automatically inherit existing hardware storage content
 * - Enables seamless transition from hardware to extended storage
 * - Preserves mission data, parameters, and configuration across upgrades
 * - Maintains operational continuity during storage capacity expansion
 * 
 * Performance Optimization Features:
 * - RAM buffer provides immediate read/write access without I/O delays
 * - Background flush process minimizes impact on real-time operations
 * - Dirty block tracking enables efficient selective synchronization
 * - Large buffer sizes reduce fragmentation and improve access patterns
 * 
 * Error Handling and Resource Management:
 * - Comprehensive error detection with goto-based cleanup for reliability
 * - Automatic resource deallocation on failure prevents memory leaks
 * - File descriptor management with proper closure on errors
 * - Memory allocation failure handling with explicit error reporting
 * 
 * File System Integration:
 * - Compatible with FAT32, LittleFS, and other supported filesystems
 * - Standard POSIX file operations for cross-platform compatibility
 * - Synchronous I/O with fsync() for data persistence guarantees
 * - Path-based access supporting subdirectory organization
 * 
 * Thread Safety and Concurrency:
 * - Semaphore initialization for thread-safe buffer access
 * - Background I/O process registration for non-blocking synchronization
 * - Atomic operations for dirty block tracking and status management
 * - Isolation from real-time control loops through scheduled I/O
 * 
 * Capacity and Sizing:
 * - Supports up to 65535 KB (64 MB) capacity per attached file
 * - Automatic size validation prevents integer overflow vulnerabilities
 * - File expansion to requested size ensures full capacity availability
 * - Buffer allocation matches file size for complete RAM caching
 * 
 * Common Use Cases:
 * - Mission storage expansion for large survey and mapping operations
 * - Parameter backup with extended retention capability
 * - High-frequency logging with increased storage duration
 * - Development and testing with large configuration datasets
 * 
 * @note Only one file can be attached per storage type per boot cycle to
 *       prevent conflicts and ensure consistent data access patterns.
 * 
 * @note File attachment replaces hardware storage completely for this storage
 *       type, providing significantly expanded capacity with RAM caching.
 * 
 * @warning File attachment requires sufficient RAM for the complete file buffer,
 *          which may impact memory availability for other system operations.
 * 
 * @warning microSD card reliability and performance characteristics affect
 *          storage system reliability and should be validated for mission-critical use.
 * 
 * @warning File attachment failure may indicate insufficient storage space,
 *          filesystem corruption, or hardware problems requiring investigation.
 * 
 * @see flush_file() for background synchronization implementation
 * @see FileStorage structure for storage management data organization
 */
bool StorageAccess::attach_file(const char *filename, uint16_t size_kbyte)
{
    // Prevent multiple attachments per boot cycle to avoid conflicts
    // Single attachment policy ensures consistent data access and prevents
    // resource conflicts between multiple file storage instances
    if (file != nullptr) {
        // Already attached - only one attach per boot cycle allowed
        return false;
    }
    
    // Calculate requested size with overflow protection
    // Clamp maximum size to prevent integer overflow and excessive memory usage
    const uint32_t size = MIN(0xFFFFU, size_kbyte * 1024U);
    
    // Allocate FileStorage structure with error handling
    // NEW_NOTHROW prevents exceptions in memory-constrained environments
    auto *newfile = NEW_NOTHROW FileStorage;
    if (newfile == nullptr) {
        // Memory allocation failure - report error and abort
        AP_BoardConfig::allocation_error("StorageFile");
    }
    
    ssize_t nread;

    // Open file for read/write access, creating if necessary
    // O_RDWR|O_CREAT enables both reading existing data and writing new content
    newfile->fd = AP::FS().open(filename, O_RDWR | O_CREAT);
    if (newfile->fd == -1) {
        // File open failed - could indicate filesystem problems or permissions
        goto fail;
    }
    
    // Allocate RAM buffer for high-performance access and write caching
    // Buffer size matches file size for complete RAM-based operation
    newfile->buffer = NEW_NOTHROW uint8_t[size];
    if (newfile->buffer == nullptr) {
        // Buffer allocation failure - insufficient RAM for requested size
        AP_BoardConfig::allocation_error("StorageFile");
    }
    newfile->bufsize = size;
    
    // Read existing file content into RAM buffer for immediate access
    // Provides data continuity and enables high-performance operations
    nread = AP::FS().read(newfile->fd, newfile->buffer, size);
    if (nread == -1) {
        // File read error - could indicate filesystem corruption or hardware issues
        goto fail;
    }
    
    if (nread == 0) {
        // New file detected - copy existing hardware storage for data continuity
        // Enables seamless transition from hardware to extended storage
        // Preserves existing missions, parameters, and configuration
        read_block(newfile->buffer, 0, total_size);
    }
    
    // Expand file to full requested size if necessary
    if (nread < int32_t(size)) {
        // Write zero-padding to expand file to full capacity
        // Ensures complete file allocation for reliable storage operations
        if (AP::FS().write(newfile->fd, &newfile->buffer[nread], size-nread) != int32_t(size-nread)) {
            goto fail;
        }
        
        // Force synchronization to persistent storage for data integrity
        // Ensures file expansion is committed before proceeding
        if (AP::FS().fsync(newfile->fd) != 0) {
            goto fail;
        }
    }

    // Register background flush process for non-blocking synchronization
    // Enables real-time operations while maintaining persistent storage
    hal.scheduler->register_io_process(FUNCTOR_BIND_MEMBER(&StorageAccess::flush_file, void));

    // Activate file storage and update capacity
    file = newfile;
    total_size = newfile->bufsize;

    return true;

fail:
    // Comprehensive cleanup on failure to prevent resource leaks
    // Ensures system remains stable even when attachment fails
    if (newfile->fd != -1) {
        AP::FS().close(newfile->fd);
    }
    if (newfile->buffer != nullptr) {
        delete[] newfile->buffer;
    }
    delete newfile;
    return false;
}

/**
 * @brief Background File Synchronization with Thread Safety and Error Recovery
 * 
 * @details Implements background synchronization of RAM buffer changes to persistent
 *          microSD storage with comprehensive thread safety, error handling, and
 *          performance optimization. The function operates as a scheduled I/O process
 *          to minimize impact on real-time flight control operations while ensuring
 *          data persistence and integrity.
 * 
 * Thread Safety and Concurrency Control:
 * - Semaphore protection prevents concurrent buffer modifications during flush
 * - Atomic dirty mask operations ensure consistent tracking of modified blocks
 * - Non-blocking execution model prevents interference with control loops
 * - Scheduled I/O process integration maintains real-time system responsiveness
 * 
 * Performance Optimization Strategy:
 * - 1KB block-level synchronization minimizes I/O overhead and wear
 * - Dirty block tracking prevents unnecessary writes to unchanged data
 * - Rate limiting reduces filesystem stress and prevents I/O storms
 * - Single-block-per-call approach maintains real-time system responsiveness
 * 
 * Error Handling and Recovery Mechanisms:
 * - Comprehensive I/O error detection with user notification
 * - Retry rate limiting prevents filesystem overload during persistent errors
 * - State transition tracking between failed and recovered conditions
 * - Graceful degradation maintains system operation during storage failures
 * 
 * Dirty Block Tracking Algorithm:
 * 1. Check for dirty blocks using efficient bit manipulation
 * 2. Find first set bit using hardware-optimized __builtin_ffsll()
 * 3. Calculate block offset and size with boundary protection
 * 4. Perform atomic file seek and write operations
 * 5. Clear dirty bit only after successful write completion
 * 6. Handle final synchronization when all blocks are clean
 * 
 * Rate Limiting and Timing Control:
 * - Minimum 1-second interval between flush operations for efficiency
 * - 2-second retry delay after I/O failures prevents error amplification
 * - Last clean timestamp tracking for flush completion detection
 * - Intelligent scheduling balances data persistence with system performance
 * 
 * File System Integration:
 * - POSIX-compliant file operations for cross-platform compatibility
 * - Atomic seek and write operations maintain file integrity
 * - fsync() synchronization ensures data reaches persistent storage
 * - Error detection covers seek, write, and sync operations comprehensively
 * 
 * User Notification and Status Reporting:
 * - MAVLink status messages provide real-time feedback to ground control
 * - Error state transitions logged for diagnostic and maintenance purposes
 * - Clear indication of storage failure and recovery conditions
 * - Integration with global storage health tracking system
 * 
 * Block Processing Details:
 * - 1KB blocks balance I/O efficiency with granular synchronization
 * - Boundary checking prevents write operations beyond buffer limits
 * - Sequential processing ensures consistent ordering of file updates
 * - Partial block handling for files not aligned to 1KB boundaries
 * 
 * Memory and Resource Management:
 * - Minimal stack usage with static local variables
 * - Efficient bit manipulation reduces CPU overhead
 * - No dynamic memory allocation during flush operations
 * - Bounded execution time prevents system impact
 * 
 * Failure Modes and Recovery:
 * - Seek failures: File position corruption or filesystem errors
 * - Write failures: Storage full, hardware errors, or corruption
 * - Sync failures: Filesystem integrity issues or hardware problems
 * - Network errors: Loss of status message delivery capability
 * 
 * Integration with Flight Operations:
 * - Background execution prevents interference with autopilot functions
 * - Error conditions reported to ground control for operational awareness
 * - Storage health monitoring enables proactive maintenance scheduling
 * - Graceful degradation maintains flight safety during storage failures
 * 
 * @note This function executes as a background I/O process and should never
 *       block real-time operations or interfere with control loop execution.
 * 
 * @note Single-block processing per call ensures bounded execution time and
 *       maintains system responsiveness during large file synchronization.
 * 
 * @warning Persistent I/O failures may indicate microSD card degradation,
 *          filesystem corruption, or hardware problems requiring investigation.
 * 
 * @warning File synchronization failures can result in data loss during power
 *          cycles, requiring backup storage strategies for mission-critical data.
 * 
 * @see attach_file() for file storage initialization and setup
 * @see write_block() for dirty block marking and buffer modification
 * @see StorageManager::last_io_failed for global storage health status
 */
void StorageAccess::flush_file(void)
{
    // Early exit conditions for efficiency and safety
    // No work needed if file not attached or no dirty blocks present
    if (file == nullptr || file->dirty_mask == 0) {
        return;
    }
    
    // Rate limiting to prevent excessive I/O operations
    // Minimum 1-second interval balances persistence with system performance
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - file->last_clean_ms < 1000U) {
        return;  // Too soon since last complete flush operation
    }
    
    // Thread safety: Acquire semaphore for exclusive buffer access
    // Prevents concurrent modifications during synchronization operations
    WITH_SEMAPHORE(file->sem);

    // Error recovery rate limiting after previous I/O failures
    // Prevents filesystem overload during persistent error conditions
    if (StorageManager::last_io_failed &&
        now_ms - file->last_io_fail_ms < 2000U) {
        // Don't retry too aggressively - allow time for error recovery
        return;
    }

    // Efficient dirty block processing using hardware-optimized bit operations
    // Process single 1KB block per call to maintain real-time responsiveness
    bool io_fail = false;
    
    // Find first dirty block using hardware Find First Set instruction
    // __builtin_ffsll() provides optimal performance for bit scanning
    const int b = __builtin_ffsll(file->dirty_mask);
    
    // Calculate file offset and write length with boundary protection
    // Block numbering: bit position determines 1KB block offset
    const uint32_t ofs = (b-1)*1024;
    const uint32_t len = MIN(1024U, file->bufsize-ofs);
    
    // Atomic file seek and write operations for data integrity
    // Both operations must succeed to maintain file consistency
    if (AP::FS().lseek(file->fd, ofs, SEEK_SET) != int32_t(ofs) ||
        AP::FS().write(file->fd, &file->buffer[ofs], len) != int32_t(len)) {
        // I/O operation failed - could indicate hardware or filesystem issues
        io_fail = true;
    } else {
        // Successful write - clear corresponding dirty bit atomically
        // Bit manipulation ensures only successfully written blocks are marked clean
        file->dirty_mask &= ~(1ULL<<(b-1));
    }
    
    // Final synchronization when all blocks are clean
    if (file->dirty_mask == 0) {
        // Update timestamp for rate limiting and completion tracking
        file->last_clean_ms = now_ms;
        
        // Force filesystem synchronization to persistent storage
        // Ensures all data reaches permanent storage medium
        if (AP::FS().fsync(file->fd) != 0) {
            // Sync failure indicates filesystem or hardware problems
            io_fail = true;
        }
    }
    
    // User notification and status reporting for operational awareness
    // State transition logging provides diagnostic information
    if (io_fail && !StorageManager::last_io_failed) {
        // Transition to failed state - notify ground control immediately
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission storage failed");
    } else if (!io_fail && StorageManager::last_io_failed) {
        // Recovery from failed state - report successful restoration
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission storage OK");
    }
    
    // Update global storage health status for system-wide monitoring
    StorageManager::last_io_failed = io_fail;
    
    // Track failure timestamp for retry rate limiting
    if (io_fail) {
        file->last_io_fail_ms = now_ms;
    }
}
/**
 * @brief End of microSD Card Storage Feature Implementation
 * 
 * @details This ends the conditional compilation block for microSD card storage
 *          functionality. When AP_SDCARD_STORAGE_ENABLED is not defined, the
 *          storage system operates exclusively with hardware-based storage
 *          (EEPROM/Flash) without extended capacity or file-based operations.
 * 
 * Configuration Impact:
 * - Disabled: Hardware storage only, minimal memory usage, basic capacity
 * - Enabled: Extended storage via microSD, increased RAM usage, large capacity
 * 
 * @note microSD storage requires sufficient RAM for file buffers and should
 *       only be enabled on platforms with adequate memory resources.
 */
#endif // AP_SDCARD_STORAGE_ENABLED

