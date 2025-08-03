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
/*
  Management for hal.storage to allow for backwards compatible mapping
  of storage offsets to available storage
 */
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig_config.h>

/**
 * @brief Storage area count configuration based on available hardware storage
 * 
 * @details This macro defines the number of storage areas available based on the 
 *          flight controller's storage capacity (HAL_STORAGE_SIZE). Different hardware
 *          variants provide varying amounts of non-volatile storage, requiring 
 *          adaptive area allocation to optimize storage utilization.
 * 
 *          Storage size calculations:
 *          - 32KB+: 18 areas (full feature set with redundancy)
 *          - 16KB+: 15 areas (standard configuration)
 *          - 15.36KB+ with CAN: 12 areas (CAN interface storage overhead)
 *          - 15.36KB+: 11 areas (reduced feature set)
 *          - 8KB+: 10 areas (basic configuration)
 *          - 4KB+: 4 areas (minimal configuration)
 *          - >0: 1 area (emergency fallback)
 * 
 * @note Each area corresponds to a different storage type (parameters, mission,
 *       fence, rally points, etc.). Smaller storage configurations consolidate
 *       multiple types into shared areas.
 * 
 * @warning Modifying this configuration affects parameter backup compatibility
 *          and may require full parameter reset during firmware updates.
 */
#if HAL_STORAGE_SIZE >= 32768
#define STORAGE_NUM_AREAS 18
#elif HAL_STORAGE_SIZE >= 16384
#define STORAGE_NUM_AREAS 15
#elif HAL_STORAGE_SIZE >= 15360 && defined(HAL_NUM_CAN_IFACES)
#define STORAGE_NUM_AREAS 12
#elif HAL_STORAGE_SIZE >= 15360
#define STORAGE_NUM_AREAS 11
#elif HAL_STORAGE_SIZE >= 8192
#define STORAGE_NUM_AREAS 10
#elif HAL_STORAGE_SIZE >= 4096
#define STORAGE_NUM_AREAS 4
#elif HAL_STORAGE_SIZE > 0
#define STORAGE_NUM_AREAS 1
#else
#error "Unsupported storage size"
#endif

/**
 * @brief Storage Manager for non-volatile memory layout and access control
 * 
 * @details The StorageManager provides centralized management of non-volatile storage
 *          areas across different flight controller hardware platforms. It handles
 *          the mapping of logical storage types to physical storage offsets,
 *          enabling backwards-compatible storage layouts and efficient utilization
 *          of available EEPROM/Flash memory.
 * 
 *          The manager supports hardware abstraction through the AP_HAL layer,
 *          allowing the same firmware to operate across platforms with different
 *          storage capacities and architectures. Storage areas are pre-allocated
 *          based on hardware capabilities to ensure deterministic memory usage.
 * 
 * @note This class uses a singleton pattern through static methods and data.
 *       All storage operations are thread-safe through the underlying HAL
 *       storage implementation.
 * 
 * @warning Storage layout changes between firmware versions may require
 *          parameter reset and mission data re-upload. Always backup
 *          configuration before firmware updates.
 */
class StorageManager {
    friend class StorageAccess;
public:
    /**
     * @brief Storage type enumeration defining logical storage areas
     * 
     * @details Each storage type represents a different subsystem's data storage
     *          requirements. The StorageManager maps these logical types to 
     *          physical storage offsets based on available hardware capacity.
     */
    enum StorageType {
        StorageParam   = 0,  ///< Vehicle parameters (AP_Param system) - primary configuration storage
        StorageFence   = 1,  ///< Geofence definitions (AC_Fence) - boundary and altitude limits
        StorageRally   = 2,  ///< Rally point coordinates (AP_Rally) - alternate landing sites
        StorageMission = 3,  ///< Mission waypoints (AP_Mission) - autonomous flight plans
        StorageKeys    = 4,  ///< Encryption keys (AP_Crypto) - security credential storage
        StorageBindInfo= 5,  ///< RC binding information - radio receiver pairing data
        StorageCANDNA  = 6,  ///< CAN Dynamic Node Allocation - DroneCAN node identity
        StorageParamBak = 7  ///< Parameter backup (AP_Param) - configuration redundancy
    };

    /**
     * @brief Erase the entire non-volatile storage area
     * 
     * @details Performs a complete erasure of all storage areas, resetting all
     *          parameters, mission data, rally points, geofence definitions, and
     *          other persistent data to factory defaults. This operation is 
     *          irreversible and should only be used for factory reset or 
     *          troubleshooting corrupted storage.
     * 
     *          The erase operation is performed through the HAL storage interface,
     *          ensuring proper hardware-specific erasure procedures. After erasure,
     *          the system will load default parameters on next boot.
     * 
     * @note This operation may take several seconds to complete on some hardware
     *       platforms, particularly those using EEPROM storage.
     * 
     * @warning THIS OPERATION IS IRREVERSIBLE. All vehicle configuration,
     *          mission data, and calibration settings will be permanently lost.
     *          Ensure proper backup procedures before calling this function.
     *          Vehicle will require complete reconfiguration after erasure.
     */
    static void erase(void);

    /**
     * @brief Check if the last storage I/O operation failed
     * 
     * @details Returns the status of the most recent storage operation, allowing
     *          callers to detect and respond to storage hardware failures. This
     *          flag is set when any read or write operation fails due to hardware
     *          issues, corruption, or other I/O errors.
     * 
     * @return true if the last storage I/O operation failed
     * @return false if storage operations are functioning normally
     * 
     * @note This flag persists until the next successful storage operation or
     *       system reset. Check this status after critical parameter writes
     *       to ensure data persistence.
     */
    static bool storage_failed(void) {
        return last_io_failed;
    }

private:
    static bool last_io_failed;

    /**
     * @brief Storage area definition structure
     * 
     * @details Defines a contiguous storage area with specific type, offset, and size.
     *          These structures are used to create the static storage layout that
     *          maps logical storage types to physical memory addresses. The layout
     *          is determined at compile time based on available storage capacity.
     */
    struct StorageArea {
        StorageType type;    ///< Logical storage type identifier
        uint16_t    offset;  ///< Physical offset in storage (bytes from base address)
        uint16_t    length;  ///< Size of storage area in bytes
    };

    // available layouts
    static const StorageArea layout[STORAGE_NUM_AREAS];
};

/**
 * @brief Storage access interface for type-specific storage operations
 * 
 * @details A StorageAccess object provides safe, typed access to a specific storage
 *          area managed by the StorageManager. Each accessor is bound to a single
 *          storage type and provides both block-level and typed read/write operations.
 *          
 *          The accessor handles address translation from logical offsets to physical
 *          storage locations, ensuring operations remain within allocated boundaries.
 *          It supports both direct EEPROM/Flash access and file-based storage on
 *          microSD cards when AP_SDCARD_STORAGE_ENABLED is active.
 * 
 * @note This object may be declared on the stack and does not guarantee zero
 *       initialization. Always call size() to verify successful initialization
 *       before performing storage operations.
 * 
 * @warning Storage operations are not atomic across multiple calls. Use
 *          read_block() and write_block() for multi-byte operations requiring
 *          consistency. Individual byte operations may be interrupted by
 *          real-time control loops.
 */
class StorageAccess {
public:
    /**
     * @brief Construct a storage accessor for the specified storage type
     * 
     * @details Initializes a storage accessor bound to a specific storage type.
     *          The constructor calculates the total available storage for the
     *          specified type by examining the StorageManager layout and summing
     *          all areas matching the requested type.
     * 
     * @param[in] _type Storage type to access (parameters, mission, fence, etc.)
     * 
     * @note Constructor does not validate storage integrity. Check size() > 0
     *       to verify successful initialization before performing operations.
     */
    StorageAccess(StorageManager::StorageType _type);

    /**
     * @brief Get the total storage size available for this storage type
     * 
     * @details Returns the cumulative size of all storage areas allocated to
     *          this storage type. The size is calculated during construction
     *          by summing all matching areas in the StorageManager layout.
     * 
     * @return Total available storage size in bytes
     * @return 0 if storage type is not available on this hardware platform
     * 
     * @note A return value of 0 indicates either invalid storage type or
     *       insufficient storage capacity on the current hardware platform.
     */
    uint16_t size(void) const { return total_size; }

    /**
     * @brief Read a block of data from storage
     * 
     * @details Reads a contiguous block of data from the storage area into the
     *          specified destination buffer. The operation handles address 
     *          translation and boundary checking automatically. For file-based
     *          storage, data is read from the cached buffer or loaded from disk.
     * 
     * @param[out] dst Destination buffer for read data (must be at least n bytes)
     * @param[in] src Logical offset within this storage type (0-based indexing)
     * @param[in] n Number of bytes to read
     * 
     * @return true if read operation completed successfully
     * @return false if read failed due to boundary violation or I/O error
     * 
     * @note This is the preferred method for reading multi-byte data structures
     *       as it provides atomicity guarantees where supported by hardware.
     */
    bool read_block(void *dst, uint16_t src, size_t n) const;

    /**
     * @brief Write a block of data to storage
     * 
     * @details Writes a contiguous block of data from source buffer to storage.
     *          The operation includes boundary validation and may trigger immediate
     *          hardware write or deferred write depending on storage backend.
     *          File-based storage buffers writes and flushes periodically.
     * 
     * @param[in] dst Logical offset within this storage type for write destination
     * @param[in] src Source buffer containing data to write
     * @param[in] n Number of bytes to write
     * 
     * @return true if write operation completed successfully
     * @return false if write failed due to boundary violation or I/O error
     * 
     * @warning Write operations may not be immediately persistent. For critical
     *          data, verify completion by checking StorageManager::storage_failed()
     *          after the operation completes.
     */
    bool write_block(uint16_t dst, const void* src, size_t n) const;    

    /**
     * @brief Read a single byte from storage
     * 
     * @details Convenience function for reading individual bytes from storage.
     *          Provides boundary checking and error handling for single-byte operations.
     * 
     * @param[in] loc Logical offset within this storage type
     * 
     * @return Byte value at the specified location
     * @return 0 if read fails or location is out of bounds
     */
    uint8_t  read_byte(uint16_t loc) const;

    /**
     * @brief Read an unsigned 8-bit integer from storage
     * 
     * @details Alias for read_byte() providing type-specific naming for clarity.
     * 
     * @param[in] loc Logical offset within this storage type
     * 
     * @return 8-bit unsigned integer value at the specified location
     * @return 0 if read fails or location is out of bounds
     */
    uint8_t  read_uint8(uint16_t loc) const { return read_byte(loc); }

    /**
     * @brief Read an unsigned 16-bit integer from storage
     * 
     * @details Reads a 16-bit value using little-endian byte ordering for
     *          cross-platform compatibility. Performs boundary checking to
     *          ensure both bytes are within allocated storage.
     * 
     * @param[in] loc Logical offset within this storage type (must allow 2 bytes)
     * 
     * @return 16-bit unsigned integer value at the specified location
     * @return 0 if read fails or location extends beyond storage boundary
     */
    uint16_t read_uint16(uint16_t loc) const;

    /**
     * @brief Read an unsigned 32-bit integer from storage
     * 
     * @details Reads a 32-bit value using little-endian byte ordering for
     *          cross-platform compatibility. Performs boundary checking to
     *          ensure all four bytes are within allocated storage.
     * 
     * @param[in] loc Logical offset within this storage type (must allow 4 bytes)
     * 
     * @return 32-bit unsigned integer value at the specified location
     * @return 0 if read fails or location extends beyond storage boundary
     */
    uint32_t read_uint32(uint16_t loc) const;

    /**
     * @brief Read a floating-point value from storage
     * 
     * @details Reads a 32-bit IEEE 754 floating-point value from storage using
     *          little-endian byte ordering. Performs boundary checking and
     *          handles potential floating-point format variations across platforms.
     * 
     * @param[in] loc Logical offset within this storage type (must allow 4 bytes)
     * 
     * @return IEEE 754 floating-point value at the specified location
     * @return 0.0 if read fails or location extends beyond storage boundary
     * 
     * @note Returned value may be NaN or infinity if storage contains invalid
     *       floating-point representation. Validate returned values in
     *       safety-critical applications.
     */
    float read_float(uint16_t loc) const;

    /**
     * @brief Write a single byte to storage
     * 
     * @details Convenience function for writing individual bytes to storage.
     *          Provides boundary checking and error handling for single-byte operations.
     * 
     * @param[in] loc Logical offset within this storage type
     * @param[in] value Byte value to write
     * 
     * @note Write may not be immediately persistent on all storage backends.
     *       Check StorageManager::storage_failed() for operation status.
     */
    void write_byte(uint16_t loc, uint8_t value) const;

    /**
     * @brief Write an unsigned 8-bit integer to storage
     * 
     * @details Alias for write_byte() providing type-specific naming for clarity.
     * 
     * @param[in] loc Logical offset within this storage type
     * @param[in] value 8-bit unsigned integer value to write
     */
    void write_uint8(uint16_t loc, uint8_t value) const { return write_byte(loc, value); }

    /**
     * @brief Write an unsigned 16-bit integer to storage
     * 
     * @details Writes a 16-bit value using little-endian byte ordering for
     *          cross-platform compatibility. Performs boundary checking to
     *          ensure both bytes fit within allocated storage.
     * 
     * @param[in] loc Logical offset within this storage type (must allow 2 bytes)
     * @param[in] value 16-bit unsigned integer value to write
     * 
     * @warning Ensure sufficient storage space exists at the target location.
     *          Writing beyond allocated boundaries may corrupt other storage areas.
     */
    void write_uint16(uint16_t loc, uint16_t value) const;

    /**
     * @brief Write an unsigned 32-bit integer to storage
     * 
     * @details Writes a 32-bit value using little-endian byte ordering for
     *          cross-platform compatibility. Performs boundary checking to
     *          ensure all four bytes fit within allocated storage.
     * 
     * @param[in] loc Logical offset within this storage type (must allow 4 bytes)
     * @param[in] value 32-bit unsigned integer value to write
     * 
     * @warning Ensure sufficient storage space exists at the target location.
     *          Writing beyond allocated boundaries may corrupt other storage areas.
     */
    void write_uint32(uint16_t loc, uint32_t value) const;

    /**
     * @brief Write a floating-point value to storage
     * 
     * @details Writes a 32-bit IEEE 754 floating-point value to storage using
     *          little-endian byte ordering. Performs boundary checking and
     *          handles floating-point format conversion across platforms.
     * 
     * @param[in] loc Logical offset within this storage type (must allow 4 bytes)
     * @param[in] value IEEE 754 floating-point value to write
     * 
     * @warning NaN and infinity values will be stored as-is and may cause
     *          unexpected behavior when read back. Validate input values in
     *          safety-critical applications before writing.
     */
    void write_float(uint16_t loc, float value) const;

    /**
     * @brief Copy data from another storage area to this one
     * 
     * @details Performs a complete data copy from the source storage area to this
     *          storage area. The copy operation transfers the minimum of source
     *          and destination sizes to prevent buffer overruns. This operation
     *          is commonly used for parameter backup and restoration procedures.
     * 
     * @param[in] source Source StorageAccess object to copy data from
     * 
     * @return true if copy operation completed successfully
     * @return false if copy failed due to I/O error or storage corruption
     * 
     * @note If source size exceeds destination size, only destination-sized
     *       data will be copied. If destination exceeds source size, remaining
     *       destination bytes are left unchanged.
     * 
     * @warning This operation overwrites all existing data in the destination
     *          storage area. Ensure proper backup procedures before copying.
     */
    bool copy_area(const StorageAccess &source) const;

    /**
     * @brief Attach a file-based storage backend on microSD card
     * 
     * @details Creates a file-based storage backend using a file on the microSD
     *          card filesystem. This enables extended storage capacity beyond
     *          onboard EEPROM/Flash limitations, particularly useful for mission
     *          storage and large parameter sets.
     * 
     *          File-based storage provides buffered I/O with periodic flushing
     *          to optimize write performance and minimize SD card wear. The
     *          implementation includes dirty page tracking and lazy write policies.
     * 
     * @param[in] fname Filename on microSD card for storage backend
     * @param[in] size_kbyte Storage file size in kilobytes
     * 
     * @return true if file attachment succeeded and storage is available
     * @return false if file creation failed or AP_SDCARD_STORAGE_ENABLED disabled
     * 
     * @note Only available when AP_SDCARD_STORAGE_ENABLED is compiled in.
     *       Primarily used for StorageMission type to extend mission capacity.
     * 
     * @warning File-based storage introduces latency and potential data loss
     *          during power failures. Use only for non-critical data or ensure
     *          proper power loss protection procedures.
     */
    bool attach_file(const char *fname, uint16_t size_kbyte);

private:
    const StorageManager::StorageType type;
    uint16_t total_size;

#if AP_SDCARD_STORAGE_ENABLED
    /**
     * @brief File-based storage backend for extended storage capacity
     * 
     * @details Provides buffered file I/O support for storage types requiring
     *          capacity beyond onboard EEPROM/Flash limitations. Currently
     *          implemented for StorageMission to support large mission files.
     *          
     *          The implementation uses a write-back cache with dirty page tracking
     *          to optimize I/O performance and minimize SD card wear. Data is
     *          buffered in RAM and periodically flushed to the underlying file.
     * 
     * @note Thread safety is provided through HAL_Semaphore for concurrent
     *       access protection. All file operations are serialized to prevent
     *       corruption during simultaneous read/write operations.
     * 
     * @warning File storage introduces potential data loss during power failures.
     *          Dirty data in the buffer may not be written to persistent storage
     *          if power is lost before the next flush operation.
     */
    struct FileStorage {
        HAL_Semaphore sem;          ///< Thread synchronization for concurrent access protection
        int fd;                     ///< File descriptor for open storage file
        uint8_t *buffer;            ///< RAM buffer for cached file data (write-back cache)
        uint32_t bufsize;           ///< Size of allocated buffer in bytes
        uint32_t last_clean_ms;     ///< Timestamp of last successful buffer flush operation
        uint32_t last_io_fail_ms;   ///< Timestamp of most recent I/O failure for health monitoring
        uint64_t dirty_mask;        ///< Dirty page bitmap - each bit represents 1KB of modified data
    } *file;

    /**
     * @brief Flush buffered file data to persistent storage
     * 
     * @details Forces immediate write of all dirty pages in the file buffer to
     *          the underlying SD card storage. This operation ensures data
     *          persistence but may introduce I/O latency.
     * 
     * @note Called automatically during periodic maintenance and before
     *       system shutdown. May be called manually to ensure critical
     *       data persistence.
     */
    void flush_file(void);
#endif
};
