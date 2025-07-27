/**
 * @file Storage.h
 * @brief Abstract interface for non-volatile storage operations in ArduPilot Hardware Abstraction Layer
 * 
 * @details This header defines the AP_HAL::Storage abstract interface that provides a unified
 * abstraction for persistent data storage across diverse hardware platforms. The interface
 * enables ArduPilot to store critical vehicle parameters, mission waypoints, calibration data,
 * and configuration settings in non-volatile memory while maintaining consistent behavior across
 * embedded flight controllers, Linux systems, and simulation environments.
 * 
 * The Storage interface abstracts platform-specific storage implementations including:
 * - **EEPROM Storage**: Traditional byte-addressable electrically erasable memory
 * - **Flash Memory**: Sector-based flash storage with wear leveling requirements
 * - **File-based Storage**: Linux/SITL implementations using filesystem persistence
 * - **Emulated Storage**: Memory-backed storage for testing and simulation
 * 
 * Key design principles implemented by this interface:
 * - **Block-based Operations**: All I/O operations use block-based addressing for efficiency
 * - **Atomic Updates**: Write operations provide atomicity guarantees for critical data
 * - **Wear Leveling**: Backend implementations handle media wear management transparently
 * - **Health Monitoring**: Continuous storage health assessment and error detection
 * - **Platform Independence**: Consistent API across all supported hardware targets
 * 
 * @note This interface is critical for vehicle safety as it stores parameters that directly
 *       affect flight behavior, failsafe configurations, and control system tuning
 * @warning Improper storage operations can result in parameter corruption and vehicle instability
 * 
 * Source: libraries/AP_HAL/Storage.h
 */

#pragma once

#include <stdint.h>
#include "AP_HAL_Namespace.h"

/**
 * @brief Abstract interface for non-volatile storage abstraction providing platform-independent persistent data storage
 * 
 * @details The Storage class provides a unified interface for persistent data storage across all
 * ArduPilot-supported hardware platforms. This abstraction enables the AP_Param system, mission
 * storage, and other persistent data subsystems to operate consistently whether running on
 * embedded flight controllers with EEPROM/flash memory, Linux systems with file storage, or
 * simulation environments with memory-backed persistence.
 * 
 * The interface implements block-based I/O operations optimized for the small, frequent parameter
 * updates typical in autopilot systems. All operations are designed to provide data integrity
 * guarantees essential for safety-critical vehicle parameters that control flight behavior,
 * failsafe thresholds, and control system tuning.
 * 
 * **Storage Architecture Considerations:**
 * 
 * - **Block Alignment**: Most operations should align to underlying storage block boundaries for optimal performance
 * - **Write Endurance**: Flash-based storage has limited write cycles (typically 10,000-100,000 per sector)
 * - **Power-loss Safety**: Critical parameters require atomic update mechanisms to prevent corruption
 * - **Size Constraints**: Embedded platforms typically provide 4KB-32KB of persistent storage
 * - **Access Patterns**: Optimized for frequent small reads and infrequent larger writes
 * 
 * **Typical Usage Patterns:**
 * 
 * The Storage interface is primarily used by:
 * - **AP_Param System**: Parameter storage and retrieval with schema versioning
 * - **Mission Storage**: Waypoint and rally point persistence
 * - **Calibration Data**: Sensor calibration coefficients and offsets
 * - **Configuration Backup**: System configuration snapshots for recovery
 * 
 * @note Implementations must provide thread-safe access as storage may be accessed from
 *       multiple tasks including parameter updates, mission planning, and background maintenance
 * @warning All storage operations must be designed to handle unexpected power loss gracefully
 *          to prevent data corruption that could compromise vehicle safety
 * 
 * @see AP_Param for the primary consumer of storage services
 * @see StorageManager for platform-specific memory layout management
 */
class AP_HAL::Storage {
public:
    /**
     * @brief Initialize the storage subsystem and prepare for read/write operations
     * 
     * @details Performs platform-specific initialization of the underlying storage medium
     * including hardware setup, media detection, health checks, and data structure validation.
     * This method must be called before any other storage operations and is typically invoked
     * during the HAL initialization sequence.
     * 
     * The initialization process includes:
     * - **Hardware Detection**: Identify and configure storage hardware (EEPROM, flash chips, filesystem)
     * - **Media Validation**: Verify storage medium integrity and available capacity
     * - **Data Structure Setup**: Initialize internal data structures for wear leveling and bad block management
     * - **Health Assessment**: Perform initial health check and establish baseline metrics
     * - **Recovery Actions**: Detect and recover from previous incomplete operations or corruption
     * 
     * For embedded platforms, initialization may involve:
     * - SPI/I2C bus configuration for external EEPROM/flash access
     * - Internal flash controller setup and protection region configuration
     * - Wear leveling algorithm initialization with block mapping tables
     * - Bad block scanning and remapping for reliable operation
     * 
     * For simulation environments, initialization typically:
     * - Creates backing files in the appropriate filesystem location
     * - Establishes file locking mechanisms for concurrent access protection
     * - Initializes memory-mapped storage for high-performance access
     * 
     * @note This method must be called exactly once during system startup before any other
     *       storage operations are attempted
     * @note Implementation must be idempotent - multiple calls should not cause errors
     * @warning Initialization failure may leave the system in an unusable state where
     *          parameter loading fails and the vehicle cannot start safely
     * @warning On embedded platforms, initialization may take several milliseconds due to
     *          hardware detection and media scanning requirements
     * 
     * Usage example:
     * @code
     * AP_HAL::Storage* storage = hal.storage;
     * storage->init();  // Must be called before read_block() or write_block()
     * @endcode
     */
    virtual void init() = 0;

    /**
     * @brief Erase entire storage medium and restore to factory default state
     * 
     * @details Performs a complete erase of the storage medium, removing all stored data and
     * returning the storage to its initial factory state. This operation is typically used
     * for factory reset procedures, development testing, or recovery from severe data corruption.
     * 
     * The erase operation behavior varies by storage medium type:
     * 
     * **EEPROM Storage:**
     * - Writes 0xFF pattern to all addressable locations
     * - May take several seconds to complete due to byte-by-byte erase requirements
     * - Provides immediate verification of successful erase operation
     * 
     * **Flash Memory Storage:**
     * - Performs sector-by-sector erase operations using hardware erase commands
     * - Significantly faster than EEPROM due to bulk sector operations
     * - May require wear leveling data structure reinitialization
     * 
     * **File-based Storage (Linux/SITL):**
     * - Truncates or deletes backing files and recreates empty storage
     * - Immediate operation with filesystem-level atomicity guarantees
     * 
     * @return true if erase operation completed successfully and storage is ready for use
     * @return false if erase failed due to hardware errors, write protection, or other issues
     * 
     * @note Default implementation returns false, indicating erase is not supported
     * @note Erase operation destroys all stored parameters and requires complete reconfiguration
     * @warning This operation is irreversible and will cause loss of all vehicle configuration
     * @warning System will likely require complete parameter recalibration after erase
     * @warning On some platforms, erase may take 30+ seconds to complete
     * 
     * Usage example:
     * @code
     * if (factory_reset_requested) {
     *     if (hal.storage->erase()) {
     *         hal.console->printf("Storage erased successfully\n");
     *         // Trigger parameter reload or factory defaults
     *     } else {
     *         hal.console->printf("Storage erase failed\n");
     *     }
     * }
     * @endcode
     */
    virtual bool erase();

    /**
     * @brief Read a block of data from non-volatile storage into memory buffer
     * 
     * @details Reads a specified number of bytes from the storage medium starting at the given
     * source offset and copies the data to the provided destination buffer. This is the primary
     * method for retrieving stored parameters, mission data, and configuration information from
     * persistent storage.
     * 
     * The read operation provides the following guarantees:
     * - **Data Integrity**: Returns the most recently written data or initial values for unwritten locations
     * - **Atomic Access**: Read operations are atomic at the byte level and do not interfere with concurrent writes
     * - **Error Handling**: Silently handles read errors by returning reasonable default values (typically 0xFF)
     * - **Performance**: Optimized for small, frequent reads typical of parameter access patterns
     * 
     * **Platform-specific Behavior:**
     * 
     * - **EEPROM**: Direct byte-level access with typical read times of 10-50 microseconds per byte
     * - **Flash Memory**: Block-oriented reads with wear leveling translation and bad block remapping
     * - **File Storage**: Filesystem I/O with kernel buffering and caching for improved performance
     * - **Simulation**: Memory-mapped access providing near-instantaneous read operations
     * 
     * @param[out] dst Destination buffer to receive read data - must be allocated with at least n bytes
     * @param[in] src Starting byte offset in storage medium (0-based addressing)
     * @param[in] n Number of bytes to read from storage into destination buffer
     * 
     * @note Buffer must be valid and large enough to hold requested data to prevent memory corruption
     * @note Reading from uninitialized storage locations typically returns 0xFF pattern
     * @note Implementation must handle read requests beyond storage capacity gracefully
     * @warning Caller is responsible for ensuring destination buffer is properly allocated
     * @warning Reading from invalid offsets may return undefined data but should not crash
     * @warning Large read operations may impact real-time performance on some platforms
     * 
     * Usage example:
     * @code
     * uint8_t param_data[16];
     * hal.storage->read_block(param_data, 0x100, sizeof(param_data));
     * // param_data now contains 16 bytes starting from offset 0x100
     * @endcode
     * 
     * @see write_block() for the corresponding write operation
     * @see get_storage_ptr() for direct memory access where available
     */
    virtual void read_block(void *dst, uint16_t src, size_t n) = 0;

    /**
     * @brief Write a block of data from memory buffer to non-volatile storage
     * 
     * @details Writes a specified number of bytes from the source buffer to the storage medium
     * starting at the given destination offset. This is the primary method for persisting
     * parameters, mission data, and configuration changes to non-volatile storage.
     * 
     * The write operation provides critical data integrity guarantees:
     * - **Atomic Updates**: Write operations are atomic at the implementation-defined block level
     * - **Wear Leveling**: Flash-based implementations automatically distribute writes to minimize wear
     * - **Error Recovery**: Failed writes are detected and may trigger automatic retry or error reporting
     * - **Power-loss Safety**: Critical parameter writes use techniques to minimize corruption risk
     * 
     * **Write Endurance and Wear Management:**
     * 
     * Different storage media have varying write endurance characteristics:
     * - **EEPROM**: Typically 100,000-1,000,000 write cycles per byte with excellent data retention
     * - **Flash Memory**: 10,000-100,000 erase cycles per sector, requiring wear leveling algorithms
     * - **File Storage**: Limited primarily by filesystem and SSD/SD card endurance
     * 
     * **Platform-specific Implementation Notes:**
     * 
     * - **EEPROM**: Byte-level writes with typical write times of 5-10ms per byte
     * - **Flash Memory**: Page or sector-level writes with automatic bad block management
     * - **File Storage**: Buffered filesystem writes with periodic sync for data integrity
     * - **Simulation**: Immediate memory updates with optional persistence to disk files
     * 
     * @param[in] dst Starting byte offset in storage medium where data will be written (0-based addressing)
     * @param[in] src Source buffer containing data to write - must contain at least n valid bytes
     * @param[in] n Number of bytes to write from source buffer to storage medium
     * 
     * @note Write operations may not be immediately visible to concurrent reads on some platforms
     * @note Excessive write frequency can reduce storage medium lifespan, especially for flash memory
     * @note Implementation may optimize by skipping writes when data hasn't changed
     * @warning Writing beyond storage capacity may cause data corruption or system instability
     * @warning Flash-based storage requires careful management to avoid premature wear-out
     * @warning Power loss during write operations may cause data corruption requiring recovery
     * @warning Large write operations may cause temporary system performance degradation
     * 
     * Usage example:
     * @code
     * uint32_t param_value = 12345;
     * hal.storage->write_block(0x200, &param_value, sizeof(param_value));
     * // Parameter value now persisted at storage offset 0x200
     * @endcode
     * 
     * @see read_block() for the corresponding read operation  
     * @see healthy() for storage health monitoring after write operations
     */
    virtual void write_block(uint16_t dst, const void* src, size_t n) = 0;

    /**
     * @brief Periodic maintenance and housekeeping operations for storage health management
     * 
     * @details Performs background maintenance tasks required for optimal storage performance
     * and longevity. This method is called periodically (typically every few milliseconds) by
     * the system scheduler to allow storage implementations to perform deferred operations,
     * health monitoring, and preventive maintenance tasks.
     * 
     * **Typical Maintenance Operations:**
     * 
     * - **Wear Leveling**: Redistribute data across flash sectors to minimize wear concentration
     * - **Bad Block Management**: Detect failing storage locations and remap to spare areas
     * - **Health Monitoring**: Update storage health metrics and error statistics
     * - **Delayed Writes**: Complete deferred write operations that were queued for performance
     * - **Cache Management**: Flush write caches and update metadata structures
     * - **Error Recovery**: Attempt recovery from transient storage errors or corruption
     * 
     * **Implementation Considerations:**
     * 
     * The _timer_tick() method must be designed with the following constraints:
     * - **Minimal Execution Time**: Should complete within 100 microseconds to avoid impacting real-time control loops
     * - **Non-blocking Operation**: Cannot perform blocking I/O or lengthy operations that might stall the system
     * - **Interrupt Safety**: May be called from interrupt context and must be reentrant
     * - **Resource Management**: Should not allocate memory or acquire locks for extended periods
     * 
     * **Platform-specific Behavior:**
     * 
     * - **EEPROM Storage**: Typically performs health checks and error rate monitoring
     * - **Flash Memory**: Implements background wear leveling and garbage collection operations
     * - **File Storage**: May perform periodic sync operations to ensure data persistence
     * - **Simulation**: Usually minimal operations, possibly updating backing files
     * 
     * @note Default implementation provides no-op behavior for simple storage types that don't require maintenance
     * @note This method is called frequently (1-1000Hz) and must be highly optimized for performance
     * @note Implementations should distribute maintenance work across multiple calls to avoid performance spikes
     * @warning Long-running operations in this method can cause control loop timing violations
     * @warning This method may be called from interrupt context - no blocking operations allowed
     * 
     * Usage example:
     * @code
     * // Typically called by system scheduler, not user code
     * void scheduler_maintenance() {
     *     hal.storage->_timer_tick();  // Perform storage maintenance
     * }
     * @endcode
     * 
     * @see healthy() for accessing storage health information updated by this method
     */
    virtual void _timer_tick(void) {};

    /**
     * @brief Query current storage health status and error conditions
     * 
     * @details Returns the current health status of the storage medium based on ongoing monitoring
     * of read/write operations, error rates, and hardware-specific health indicators. This method
     * provides critical information for system diagnostics, preventive maintenance scheduling,
     * and early warning of storage medium degradation.
     * 
     * **Health Assessment Criteria:**
     * 
     * Storage health evaluation typically considers:
     * - **Error Rates**: Frequency of read/write failures, ECC corrections, or retry operations
     * - **Wear Indicators**: Flash erase cycle counts, bad block accumulation, or endurance metrics
     * - **Performance Degradation**: Increased access times indicating aging or wear
     * - **Hardware Status**: Chip-specific health registers, temperature sensors, or voltage monitoring
     * - **Data Integrity**: Checksum failures, corruption detection, or inconsistent reads
     * 
     * **Platform-specific Health Monitoring:**
     * 
     * - **EEPROM Storage**: Monitors write failure rates and data retention characteristics
     * - **Flash Memory**: Tracks erase cycle counts, bad block growth, and wear leveling effectiveness
     * - **File Storage**: Monitors filesystem errors, disk space availability, and I/O performance
     * - **Simulation**: Typically returns healthy status unless specifically configured for testing
     * 
     * **Health Status Implications:**
     * 
     * - **Healthy (true)**: Storage is operating within normal parameters and suitable for continued use
     * - **Unhealthy (false)**: Storage shows signs of degradation, errors, or impending failure requiring attention
     * 
     * When storage becomes unhealthy, the system may need to:
     * - Increase parameter backup frequency to prevent data loss
     * - Alert operators to schedule maintenance or hardware replacement
     * - Implement additional data verification and recovery procedures
     * - Consider migrating to backup storage areas if available
     * 
     * @return true if storage medium is healthy and operating within normal parameters
     * @return false if storage shows signs of degradation, errors, or potential failure
     * 
     * @note Default implementation returns true, indicating healthy status for simple storage types
     * @note Health status may change over time as wear accumulates or environmental conditions vary
     * @note This method should be lightweight and suitable for frequent polling
     * @warning Continuing to use unhealthy storage may result in data loss or system instability
     * @warning False health reports (healthy when actually failing) can lead to unexpected data loss
     * 
     * Usage example:
     * @code
     * if (!hal.storage->healthy()) {
     *     hal.console->printf("WARNING: Storage health degraded\n");
     *     // Consider backup procedures or maintenance scheduling
     * }
     * @endcode
     * 
     * @see _timer_tick() for the maintenance operations that update health status
     */
    virtual bool healthy(void) { return true; }

    /**
     * @brief Attempt to obtain direct memory access pointer to storage medium for high-performance operations
     * 
     * @details Provides direct memory access to the underlying storage medium when supported by the
     * platform implementation. This method enables high-performance, zero-copy access to storage
     * data for applications requiring intensive read operations or memory-mapped access patterns.
     * Direct access bypasses the standard read_block/write_block interface and provides raw
     * pointer access to the storage contents.
     * 
     * **Direct Access Availability:**
     * 
     * Direct storage access is typically available on:
     * - **Memory-mapped Flash**: Internal MCU flash with memory-mapped access
     * - **FRAM/MRAM**: Non-volatile memory with direct addressing capabilities  
     * - **Simulation Storage**: Memory-backed storage in SITL environments
     * - **Cached File Storage**: File-backed storage with memory caching layers
     * 
     * Direct access is typically NOT available on:
     * - **External EEPROM**: Requires I2C/SPI protocol access
     * - **External Flash**: SPI/QSPI flash chips requiring command protocols
     * - **Encrypted Storage**: Storage requiring runtime decryption operations
     * - **Wear-leveled Storage**: Flash with dynamic address translation
     * 
     * **Usage Patterns and Safety:**
     * 
     * When direct access is available, it enables:
     * - Zero-copy parameter searches and validation
     * - High-performance bulk data operations
     * - Memory-mapped file-like access patterns
     * - Reduced CPU overhead for large read operations
     * 
     * However, direct access requires careful handling:
     * - Pointer may become invalid after write operations or storage reorganization
     * - Concurrent access may require synchronization to prevent race conditions
     * - Write operations should still use write_block() to maintain data integrity
     * - Platform may provide read-only access even when pointer is obtained
     * 
     * @param[out] ptr Reference to pointer variable that will receive storage memory address
     * @param[out] size Reference to size variable that will receive total storage size in bytes
     * 
     * @return true if direct access is available and pointer/size have been populated
     * @return false if direct access is not supported and parameters remain unchanged
     * 
     * @note Default implementation returns false, indicating direct access is not available
     * @note Returned pointer may be read-only - use write_block() for modifications
     * @note Pointer validity may be limited in time and may not survive storage reorganization
     * @warning Direct memory access bypasses safety checks and wear leveling mechanisms
     * @warning Pointer may become invalid after write operations, erase, or system reconfiguration
     * @warning Concurrent access to storage through both direct pointer and read_block/write_block may cause race conditions
     * @warning Direct writes to the returned pointer may bypass wear leveling and damage the storage medium
     * 
     * Usage example:
     * @code
     * void* storage_ptr;
     * size_t storage_size;
     * if (hal.storage->get_storage_ptr(storage_ptr, storage_size)) {
     *     // Direct read access available
     *     uint8_t* data = static_cast<uint8_t*>(storage_ptr);
     *     uint32_t param = *(uint32_t*)(data + offset);  // Fast direct read
     *     // Note: Still use write_block() for writes to maintain integrity
     * } else {
     *     // Fall back to standard block-based access
     *     uint32_t param;
     *     hal.storage->read_block(&param, offset, sizeof(param));
     * }
     * @endcode
     * 
     * @see read_block() for standard block-based read operations
     * @see write_block() for safe write operations that should be used even with direct access
     */
    virtual bool get_storage_ptr(void *&ptr, size_t &size) { return false; }
};
