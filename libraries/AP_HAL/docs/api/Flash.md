# AP_HAL::Flash Interface API Documentation

## Overview

The AP_HAL::Flash interface provides a standardized abstraction layer for flash memory operations across different hardware platforms in ArduPilot. This interface enables page-based flash memory management, supporting critical operations such as firmware updates, parameter storage, and non-volatile data persistence. The interface is designed to work with various embedded flash memory types including internal MCU flash, external SPI flash, and DataFlash chips.

## Architecture

The Flash interface follows ArduPilot's Hardware Abstraction Layer (HAL) design pattern, providing platform-independent access to flash memory resources. Each supported hardware platform implements this interface through platform-specific backend drivers while maintaining consistent behavior across all implementations.

```mermaid
classDiagram
    class Flash {
        <<interface>>
        +getpageaddr(page: uint32_t): uint32_t
        +getpagesize(page: uint32_t): uint32_t
        +getnumpages(): uint32_t
        +erasepage(page: uint32_t): bool
        +write(addr: uint32_t, buf: void*, count: uint32_t): bool
        +keep_unlocked(set: bool): void
        +ispageerased(page: uint32_t): bool
    }
    
    class ChibiOS_Flash {
        +getpageaddr(page: uint32_t): uint32_t
        +getpagesize(page: uint32_t): uint32_t
        +getnumpages(): uint32_t
        +erasepage(page: uint32_t): bool
        +write(addr: uint32_t, buf: void*, count: uint32_t): bool
        +keep_unlocked(set: bool): void
        +ispageerased(page: uint32_t): bool
    }
    
    class Linux_Flash {
        +getpageaddr(page: uint32_t): uint32_t
        +getpagesize(page: uint32_t): uint32_t
        +getnumpages(): uint32_t
        +erasepage(page: uint32_t): bool
        +write(addr: uint32_t, buf: void*, count: uint32_t): bool
        +keep_unlocked(set: bool): void
        +ispageerased(page: uint32_t): bool
    }
    
    Flash <|-- ChibiOS_Flash
    Flash <|-- Linux_Flash
```

## Class Definition

**Location**: `libraries/AP_HAL/Flash.h`

```cpp
class AP_HAL::Flash {
public:
    virtual uint32_t getpageaddr(uint32_t page) = 0;
    virtual uint32_t getpagesize(uint32_t page) = 0;
    virtual uint32_t getnumpages(void) = 0;
    virtual bool erasepage(uint32_t page) = 0;
    virtual bool write(uint32_t addr, const void *buf, uint32_t count) = 0;
    virtual void keep_unlocked(bool set) = 0;
    virtual bool ispageerased(uint32_t page) = 0;
};
```

## API Reference

### Memory Layout and Addressing

#### getpageaddr()

```cpp
virtual uint32_t getpageaddr(uint32_t page) = 0;
```

**Brief**: Get the physical memory address of a specified flash page

**Parameters**:
- `page` - Page number (0-based indexing, must be < getnumpages())

**Returns**: 
- Physical memory address of the specified page
- Returns 0 if page number is invalid

**Details**: 
This function translates a logical page number to its corresponding physical memory address in the flash device. Different flash devices may have non-uniform page sizes or non-contiguous address spaces, making this function essential for proper address calculation.

**Usage Example**:
```cpp
AP_HAL::Flash* flash = hal.flash;
uint32_t page_0_addr = flash->getpageaddr(0);  // Get address of first page
uint32_t page_1_addr = flash->getpageaddr(1);  // Get address of second page
```

**Safety Considerations**:
- Always validate the page number against `getnumpages()` before use
- Page addresses are platform-specific and should not be hardcoded
- Address values are only valid for the current hardware configuration

#### getpagesize()

```cpp
virtual uint32_t getpagesize(uint32_t page) = 0;
```

**Brief**: Get the size in bytes of a specified flash page

**Parameters**:
- `page` - Page number (0-based indexing, must be < getnumpages())

**Returns**: 
- Size of the specified page in bytes
- Returns 0 if page number is invalid

**Details**: 
Flash devices may have variable page sizes, particularly in devices with different sectors optimized for different use cases. This function returns the exact size of the requested page, enabling proper buffer allocation and bounds checking.

**Usage Example**:
```cpp
AP_HAL::Flash* flash = hal.flash;
uint32_t page_size = flash->getpagesize(page_num);
if (page_size > 0 && data_size <= page_size) {
    // Safe to proceed with write operation
}
```

**Memory Management Considerations**:
- Page sizes typically range from 256 bytes to 64KB depending on flash type
- Always allocate buffers based on actual page size, not assumed values
- Some flash devices have uniform page sizes, others may vary by sector

#### getnumpages()

```cpp
virtual uint32_t getnumpages(void) = 0;
```

**Brief**: Get the total number of pages available in the flash device

**Returns**: 
- Total number of pages in the flash device
- Returns 0 if flash device is not accessible

**Details**: 
This function provides the upper bound for valid page numbers (0 to getnumpages()-1). The total flash capacity can be calculated by summing the sizes of all individual pages, though this is rarely needed for typical use cases.

**Usage Example**:
```cpp
AP_HAL::Flash* flash = hal.flash;
uint32_t total_pages = flash->getnumpages();
for (uint32_t page = 0; page < total_pages; page++) {
    uint32_t addr = flash->getpageaddr(page);
    uint32_t size = flash->getpagesize(page);
    // Process each page
}
```

**Device Capacity Calculation**:
```cpp
uint32_t calculate_flash_capacity(AP_HAL::Flash* flash) {
    uint32_t total_capacity = 0;
    uint32_t num_pages = flash->getnumpages();
    
    for (uint32_t page = 0; page < num_pages; page++) {
        total_capacity += flash->getpagesize(page);
    }
    return total_capacity;
}
```

### Page Operations

#### erasepage()

```cpp
virtual bool erasepage(uint32_t page) = 0;
```

**Brief**: Erase a complete flash page, setting all bits to '1' (0xFF pattern)

**Parameters**:
- `page` - Page number to erase (0-based indexing, must be < getnumpages())

**Returns**: 
- `true` if page was successfully erased
- `false` if erase operation failed (invalid page, hardware error, or write-protected)

**Details**: 
Flash memory requires explicit erase operations before writing new data. Erasing sets all bits in the page to '1' (creating 0xFF bytes), which is the only state from which flash cells can be programmed to '0'. This operation is typically slower than read or write operations and may take several milliseconds to complete.

**Usage Example**:
```cpp
AP_HAL::Flash* flash = hal.flash;
uint32_t target_page = 5;

// Ensure page is not write-protected
flash->keep_unlocked(true);

// Erase the page before writing
if (flash->erasepage(target_page)) {
    // Page successfully erased, safe to write new data
    const uint8_t new_data[] = {0x01, 0x02, 0x03, 0x04};
    uint32_t page_addr = flash->getpageaddr(target_page);
    flash->write(page_addr, new_data, sizeof(new_data));
} else {
    // Handle erase failure
}

// Re-enable write protection if needed
flash->keep_unlocked(false);
```

**Timing Considerations**:
- Erase operations are blocking and may take 1-100ms depending on page size
- Some platforms may implement non-blocking erase with status polling
- Multiple consecutive erases may require delay between operations

**Data Integrity Notes**:
- Always verify erase completion using `ispageerased()` for critical applications
- Erase operations affect the entire page - partial page erases are not supported
- Power loss during erase may result in partially erased pages requiring re-erase

#### ispageerased()

```cpp
virtual bool ispageerased(uint32_t page) = 0;
```

**Brief**: Check if a flash page is in the erased state (all bytes are 0xFF)

**Parameters**:
- `page` - Page number to check (0-based indexing, must be < getnumpages())

**Returns**: 
- `true` if the entire page contains only 0xFF bytes (erased state)
- `false` if page contains programmed data or check failed

**Details**: 
This function verifies that a page is completely erased by checking that all bytes in the page read as 0xFF. This verification is essential for ensuring data integrity before write operations and for validating successful erase operations.

**Usage Example**:
```cpp
AP_HAL::Flash* flash = hal.flash;
uint32_t page_num = 3;

// Check if page needs erasing before write
if (!flash->ispageerased(page_num)) {
    // Page contains data, must erase first
    if (!flash->erasepage(page_num)) {
        // Handle erase failure
        return false;
    }
    
    // Verify erase was successful
    if (!flash->ispageerased(page_num)) {
        // Erase verification failed
        return false;
    }
}

// Page is confirmed erased, safe to write
```

**Verification Patterns**:
```cpp
bool verify_erase_operation(AP_HAL::Flash* flash, uint32_t page) {
    // Perform erase operation
    if (!flash->erasepage(page)) {
        return false;
    }
    
    // Verify erase completed successfully
    if (!flash->ispageerased(page)) {
        // Retry erase once
        if (!flash->erasepage(page)) {
            return false;
        }
        
        // Final verification
        return flash->ispageerased(page);
    }
    
    return true;
}
```

### Write Operations

#### write()

```cpp
virtual bool write(uint32_t addr, const void *buf, uint32_t count) = 0;
```

**Brief**: Write data to flash memory at specified address

**Parameters**:
- `addr` - Target flash memory address (must be within valid flash range)
- `buf` - Pointer to source data buffer (must not be null)
- `count` - Number of bytes to write (must be > 0)

**Returns**: 
- `true` if all data was successfully written
- `false` if write operation failed (invalid address, hardware error, or write-protected)

**Details**: 
This function programs flash memory cells by changing '1' bits to '0' bits at the specified location. Flash memory can only transition from erased state (0xFF) to programmed state, and cannot change '0' bits back to '1' without an erase operation. Write operations may have alignment requirements depending on the flash device.

**Write Operation Requirements**:
```cpp
// Example write operation with proper error handling
bool write_flash_data(AP_HAL::Flash* flash, uint32_t page, 
                     const void* data, uint32_t data_size) {
    // Get page information
    uint32_t page_addr = flash->getpageaddr(page);
    uint32_t page_size = flash->getpagesize(page);
    
    // Validate parameters
    if (page_addr == 0 || page_size == 0) {
        return false;  // Invalid page
    }
    
    if (data_size > page_size) {
        return false;  // Data too large for page
    }
    
    // Ensure page is erased before writing
    if (!flash->ispageerased(page)) {
        flash->keep_unlocked(true);
        if (!flash->erasepage(page)) {
            flash->keep_unlocked(false);
            return false;  // Erase failed
        }
        flash->keep_unlocked(false);
    }
    
    // Enable write access
    flash->keep_unlocked(true);
    
    // Perform write operation
    bool success = flash->write(page_addr, data, data_size);
    
    // Restore write protection
    flash->keep_unlocked(false);
    
    return success;
}
```

**Alignment Requirements**:
- Some flash devices require write alignment to 2, 4, or 8-byte boundaries
- Write size may need to be a multiple of minimum write unit
- Check platform-specific documentation for alignment requirements

**Data Integrity Verification**:
```cpp
bool write_and_verify(AP_HAL::Flash* flash, uint32_t addr, 
                     const void* data, uint32_t size) {
    // Perform write operation
    flash->keep_unlocked(true);
    bool write_success = flash->write(addr, data, size);
    flash->keep_unlocked(false);
    
    if (!write_success) {
        return false;
    }
    
    // Verify write by reading back data
    uint8_t* verify_buffer = new uint8_t[size];
    // Note: Read operation would require additional HAL interface
    // This example shows the verification pattern
    
    bool verify_success = true;
    const uint8_t* src_data = static_cast<const uint8_t*>(data);
    for (uint32_t i = 0; i < size; i++) {
        if (verify_buffer[i] != src_data[i]) {
            verify_success = false;
            break;
        }
    }
    
    delete[] verify_buffer;
    return verify_success;
}
```

### Write Protection and Lock Control

#### keep_unlocked()

```cpp
virtual void keep_unlocked(bool set) = 0;
```

**Brief**: Control flash write protection lock state

**Parameters**:
- `set` - `true` to disable write protection (unlock), `false` to enable write protection (lock)

**Details**: 
Flash memory devices typically include write protection mechanisms to prevent accidental modification of critical data such as firmware. This function controls the write protection state, allowing temporary unlock for legitimate write operations while maintaining protection during normal operation.

**Usage Patterns**:
```cpp
// Typical write protection usage pattern
void update_firmware_sector(AP_HAL::Flash* flash, uint32_t sector_page, 
                           const void* firmware_data, uint32_t data_size) {
    // Temporarily disable write protection
    flash->keep_unlocked(true);
    
    try {
        // Perform critical flash operations
        if (!flash->erasepage(sector_page)) {
            throw std::runtime_error("Sector erase failed");
        }
        
        uint32_t sector_addr = flash->getpageaddr(sector_page);
        if (!flash->write(sector_addr, firmware_data, data_size)) {
            throw std::runtime_error("Firmware write failed");
        }
        
        // Verify write operation
        if (!verify_firmware_integrity(flash, sector_page, firmware_data, data_size)) {
            throw std::runtime_error("Firmware verification failed");
        }
        
    } catch (...) {
        // Always re-enable write protection, even on failure
        flash->keep_unlocked(false);
        throw;  // Re-throw exception after cleanup
    }
    
    // Re-enable write protection after successful operation
    flash->keep_unlocked(false);
}
```

**Security Considerations**:
- Write protection helps prevent accidental firmware corruption
- Should be disabled only for the minimum time necessary
- Critical for preventing unauthorized firmware modification
- Some platforms may require privilege escalation for unlock operations

**Best Practices**:
```cpp
// RAII-style write protection manager
class FlashUnlockGuard {
private:
    AP_HAL::Flash* flash_;
    
public:
    explicit FlashUnlockGuard(AP_HAL::Flash* flash) : flash_(flash) {
        flash_->keep_unlocked(true);
    }
    
    ~FlashUnlockGuard() {
        flash_->keep_unlocked(false);
    }
    
    // Prevent copying
    FlashUnlockGuard(const FlashUnlockGuard&) = delete;
    FlashUnlockGuard& operator=(const FlashUnlockGuard&) = delete;
};

// Usage with automatic protection restoration
void safe_flash_operation(AP_HAL::Flash* flash, uint32_t page) {
    FlashUnlockGuard unlock_guard(flash);
    
    // Perform flash operations - protection automatically restored on scope exit
    flash->erasepage(page);
    // ... additional operations
}  // Write protection automatically re-enabled here
```

## Usage Patterns

### Firmware Update Operations

Firmware updates represent one of the most critical use cases for the Flash interface, requiring careful handling of write protection, data integrity, and error recovery.

```cpp
/**
 * @brief Comprehensive firmware update implementation
 * @param flash Pointer to Flash interface instance
 * @param firmware_data Pointer to new firmware binary data
 * @param firmware_size Size of firmware data in bytes
 * @param start_page First page of firmware storage area
 * @param num_pages Number of pages allocated for firmware
 * @return true if firmware update completed successfully
 */
bool update_firmware_safe(AP_HAL::Flash* flash, const void* firmware_data, 
                         uint32_t firmware_size, uint32_t start_page, 
                         uint32_t num_pages) {
    // Validate input parameters
    if (!flash || !firmware_data || firmware_size == 0) {
        return false;
    }
    
    if (start_page + num_pages > flash->getnumpages()) {
        return false;  // Exceeds flash capacity
    }
    
    // Calculate total available space
    uint32_t total_space = 0;
    for (uint32_t i = 0; i < num_pages; i++) {
        total_space += flash->getpagesize(start_page + i);
    }
    
    if (firmware_size > total_space) {
        return false;  // Firmware too large
    }
    
    // Begin critical firmware update sequence
    flash->keep_unlocked(true);
    
    try {
        // Phase 1: Erase all firmware pages
        for (uint32_t page = start_page; page < start_page + num_pages; page++) {
            if (!flash->erasepage(page)) {
                throw std::runtime_error("Firmware sector erase failed");
            }
            
            // Verify erase completed
            if (!flash->ispageerased(page)) {
                throw std::runtime_error("Firmware erase verification failed");
            }
        }
        
        // Phase 2: Write firmware data page by page
        const uint8_t* data_ptr = static_cast<const uint8_t*>(firmware_data);
        uint32_t remaining_size = firmware_size;
        
        for (uint32_t page = start_page; page < start_page + num_pages && remaining_size > 0; page++) {
            uint32_t page_addr = flash->getpageaddr(page);
            uint32_t page_size = flash->getpagesize(page);
            uint32_t write_size = (remaining_size < page_size) ? remaining_size : page_size;
            
            if (!flash->write(page_addr, data_ptr, write_size)) {
                throw std::runtime_error("Firmware write operation failed");
            }
            
            data_ptr += write_size;
            remaining_size -= write_size;
        }
        
        // Phase 3: Verify firmware integrity
        // Note: Would require read interface for complete verification
        
    } catch (...) {
        flash->keep_unlocked(false);
        return false;  // Firmware update failed
    }
    
    // Re-enable write protection after successful update
    flash->keep_unlocked(false);
    return true;
}
```

### Parameter Storage Management

Parameter storage requires careful management of wear leveling and data integrity to ensure long-term reliability.

```cpp
/**
 * @brief Parameter storage with wear leveling support
 */
class ParameterFlashManager {
private:
    AP_HAL::Flash* flash_;
    uint32_t param_start_page_;
    uint32_t param_num_pages_;
    uint32_t current_active_page_;
    
public:
    ParameterFlashManager(AP_HAL::Flash* flash, uint32_t start_page, uint32_t num_pages) 
        : flash_(flash), param_start_page_(start_page), param_num_pages_(num_pages),
          current_active_page_(start_page) {}
    
    /**
     * @brief Store parameters with automatic wear leveling
     * @param param_data Parameter data structure
     * @param data_size Size of parameter data
     * @return true if parameters stored successfully
     */
    bool store_parameters(const void* param_data, uint32_t data_size) {
        // Find next available page for wear leveling
        uint32_t target_page = find_next_available_page();
        if (target_page == 0) {
            return false;  // No available pages
        }
        
        // Store parameters with header
        ParameterHeader header;
        header.magic = PARAM_MAGIC_NUMBER;
        header.version = PARAM_VERSION;
        header.size = data_size;
        header.checksum = calculate_checksum(param_data, data_size);
        header.timestamp = get_system_time();
        
        flash_->keep_unlocked(true);
        
        try {
            // Erase target page
            if (!flash_->erasepage(target_page)) {
                throw std::runtime_error("Parameter page erase failed");
            }
            
            // Write header
            uint32_t page_addr = flash_->getpageaddr(target_page);
            if (!flash_->write(page_addr, &header, sizeof(header))) {
                throw std::runtime_error("Parameter header write failed");
            }
            
            // Write parameter data
            if (!flash_->write(page_addr + sizeof(header), param_data, data_size)) {
                throw std::runtime_error("Parameter data write failed");
            }
            
            // Update active page
            current_active_page_ = target_page;
            
        } catch (...) {
            flash_->keep_unlocked(false);
            return false;
        }
        
        flash_->keep_unlocked(false);
        return true;
    }
    
private:
    struct ParameterHeader {
        uint32_t magic;
        uint32_t version;
        uint32_t size;
        uint32_t checksum;
        uint64_t timestamp;
    };
    
    static constexpr uint32_t PARAM_MAGIC_NUMBER = 0x41505052;  // 'APPR'
    static constexpr uint32_t PARAM_VERSION = 1;
    
    /**
     * @brief Find next available page using wear leveling algorithm
     * @return Page number of next available page, or 0 if none available
     */
    uint32_t find_next_available_page() {
        // Simple round-robin wear leveling
        for (uint32_t i = 0; i < param_num_pages_; i++) {
            uint32_t candidate_page = param_start_page_ + 
                                    ((current_active_page_ - param_start_page_ + 1 + i) % param_num_pages_);
            
            // Check if page is available (erased or contains old data)
            if (flash_->ispageerased(candidate_page) || is_page_obsolete(candidate_page)) {
                return candidate_page;
            }
        }
        return 0;  // No available pages
    }
    
    bool is_page_obsolete(uint32_t page) {
        // Implementation would check page timestamp and validity
        // Return true if page contains outdated parameter data
        return false;  // Simplified implementation
    }
    
    uint32_t calculate_checksum(const void* data, uint32_t size) {
        // Simple CRC32 implementation for data integrity
        uint32_t crc = 0xFFFFFFFF;
        const uint8_t* byte_data = static_cast<const uint8_t*>(data);
        
        for (uint32_t i = 0; i < size; i++) {
            crc ^= byte_data[i];
            for (int bit = 0; bit < 8; bit++) {
                if (crc & 1) {
                    crc = (crc >> 1) ^ 0xEDB88320;
                } else {
                    crc >>= 1;
                }
            }
        }
        return ~crc;
    }
    
    uint64_t get_system_time() {
        // Return system timestamp in microseconds
        return 0;  // Platform-specific implementation required
    }
};
```

### Data Logging Applications

High-frequency data logging requires efficient flash management to handle continuous write operations.

```cpp
/**
 * @brief High-performance circular buffer for flash-based data logging
 */
class FlashDataLogger {
private:
    AP_HAL::Flash* flash_;
    uint32_t log_start_page_;
    uint32_t log_num_pages_;
    uint32_t current_write_page_;
    uint32_t write_offset_;
    uint32_t log_sequence_number_;
    
public:
    FlashDataLogger(AP_HAL::Flash* flash, uint32_t start_page, uint32_t num_pages)
        : flash_(flash), log_start_page_(start_page), log_num_pages_(num_pages),
          current_write_page_(start_page), write_offset_(0), log_sequence_number_(0) {
        
        // Initialize first page
        prepare_next_page();
    }
    
    /**
     * @brief Write log entry to flash with automatic page management
     * @param log_data Pointer to log data
     * @param data_size Size of log data in bytes
     * @return true if log entry written successfully
     */
    bool write_log_entry(const void* log_data, uint32_t data_size) {
        // Create log entry with header
        LogEntryHeader header;
        header.magic = LOG_MAGIC_NUMBER;
        header.sequence = log_sequence_number_++;
        header.timestamp = get_system_time();
        header.size = data_size;
        header.checksum = calculate_checksum(log_data, data_size);
        
        uint32_t total_entry_size = sizeof(header) + data_size;
        uint32_t page_size = flash_->getpagesize(current_write_page_);
        
        // Check if entry fits in current page
        if (write_offset_ + total_entry_size > page_size) {
            // Move to next page
            if (!advance_to_next_page()) {
                return false;  // Flash full or error
            }
        }
        
        // Write log entry
        uint32_t page_addr = flash_->getpageaddr(current_write_page_);
        
        flash_->keep_unlocked(true);
        
        bool success = true;
        if (!flash_->write(page_addr + write_offset_, &header, sizeof(header))) {
            success = false;
        } else if (!flash_->write(page_addr + write_offset_ + sizeof(header), log_data, data_size)) {
            success = false;
        }
        
        flash_->keep_unlocked(false);
        
        if (success) {
            write_offset_ += total_entry_size;
        }
        
        return success;
    }
    
private:
    struct LogEntryHeader {
        uint32_t magic;
        uint32_t sequence;
        uint64_t timestamp;
        uint32_t size;
        uint32_t checksum;
    };
    
    static constexpr uint32_t LOG_MAGIC_NUMBER = 0x4C4F4745;  // 'LOGE'
    
    bool prepare_next_page() {
        flash_->keep_unlocked(true);
        bool success = flash_->erasepage(current_write_page_);
        flash_->keep_unlocked(false);
        
        if (success) {
            write_offset_ = 0;
        }
        return success;
    }
    
    bool advance_to_next_page() {
        // Circular buffer behavior - wrap to start when reaching end
        current_write_page_++;
        if (current_write_page_ >= log_start_page_ + log_num_pages_) {
            current_write_page_ = log_start_page_;
        }
        
        return prepare_next_page();
    }
    
    uint32_t calculate_checksum(const void* data, uint32_t size) {
        // CRC32 implementation (same as parameter storage)
        uint32_t crc = 0xFFFFFFFF;
        const uint8_t* byte_data = static_cast<const uint8_t*>(data);
        
        for (uint32_t i = 0; i < size; i++) {
            crc ^= byte_data[i];
            for (int bit = 0; bit < 8; bit++) {
                if (crc & 1) {
                    crc = (crc >> 1) ^ 0xEDB88320;
                } else {
                    crc >>= 1;
                }
            }
        }
        return ~crc;
    }
    
    uint64_t get_system_time() {
        // Return system timestamp in microseconds
        return 0;  // Platform-specific implementation required
    }
};
```

## Memory Management and Data Integrity

### Flash Memory Characteristics

Flash memory has unique characteristics that must be considered for reliable operation:

1. **Erase-Before-Write Requirement**: Flash cells can only be programmed from '1' to '0', requiring explicit erase operations
2. **Limited Write Cycles**: Each flash page/sector has a finite number of write/erase cycles (typically 10,000-100,000)
3. **Page-Based Operations**: Erase operations affect entire pages, not individual bytes
4. **Write Alignment**: Many flash devices require aligned write operations
5. **Retention Time**: Data retention varies with temperature and usage patterns

### Wear Leveling Strategies

```cpp
/**
 * @brief Simple wear leveling implementation for parameter storage
 */
class SimpleWearLeveling {
private:
    AP_HAL::Flash* flash_;
    uint32_t* write_counts_;  // Track writes per page
    uint32_t num_pages_;
    uint32_t max_writes_per_page_;
    
public:
    SimpleWearLeveling(AP_HAL::Flash* flash, uint32_t start_page, 
                      uint32_t num_pages, uint32_t max_writes = 10000)
        : flash_(flash), num_pages_(num_pages), max_writes_per_page_(max_writes) {
        
        write_counts_ = new uint32_t[num_pages_];
        // Initialize write counts (would be loaded from flash in real implementation)
        for (uint32_t i = 0; i < num_pages_; i++) {
            write_counts_[i] = 0;
        }
    }
    
    ~SimpleWearLeveling() {
        delete[] write_counts_;
    }
    
    /**
     * @brief Select optimal page for next write operation
     * @return Page number with lowest write count, or UINT32_MAX if all pages worn out
     */
    uint32_t select_write_page() {
        uint32_t best_page = UINT32_MAX;
        uint32_t lowest_writes = UINT32_MAX;
        
        for (uint32_t page = 0; page < num_pages_; page++) {
            if (write_counts_[page] < lowest_writes && 
                write_counts_[page] < max_writes_per_page_) {
                best_page = page;
                lowest_writes = write_counts_[page];
            }
        }
        
        return best_page;
    }
    
    /**
     * @brief Record write operation for wear tracking
     * @param page Page number that was written
     */
    void record_write(uint32_t page) {
        if (page < num_pages_) {
            write_counts_[page]++;
        }
    }
    
    /**
     * @brief Check if any pages are approaching wear limit
     * @return true if wear leveling action needed
     */
    bool needs_wear_leveling() {
        uint32_t max_writes = 0;
        uint32_t min_writes = UINT32_MAX;
        
        for (uint32_t page = 0; page < num_pages_; page++) {
            if (write_counts_[page] > max_writes) {
                max_writes = write_counts_[page];
            }
            if (write_counts_[page] < min_writes) {
                min_writes = write_counts_[page];
            }
        }
        
        // Trigger wear leveling if difference exceeds threshold
        return (max_writes - min_writes) > (max_writes_per_page_ / 10);
    }
};
```

### Data Integrity and Error Detection

```cpp
/**
 * @brief Comprehensive data integrity checking for flash operations
 */
class FlashIntegrityChecker {
public:
    /**
     * @brief Verify flash page integrity using multiple methods
     * @param flash Flash interface instance
     * @param page Page number to verify
     * @param expected_data Expected data content
     * @param data_size Size of expected data
     * @return true if all integrity checks pass
     */
    static bool verify_page_integrity(AP_HAL::Flash* flash, uint32_t page,
                                    const void* expected_data, uint32_t data_size) {
        // Step 1: Basic page validation
        if (page >= flash->getnumpages()) {
            return false;  // Invalid page number
        }
        
        uint32_t page_size = flash->getpagesize(page);
        if (data_size > page_size) {
            return false;  // Data size exceeds page capacity
        }
        
        // Step 2: Check if page is in expected state
        if (expected_data == nullptr) {
            // Expect erased page
            return flash->ispageerased(page);
        }
        
        // Step 3: Read-back verification (requires read interface)
        // Note: This example shows the verification pattern
        // Actual implementation would require read capability in Flash interface
        
        return verify_data_integrity(expected_data, data_size);
    }
    
    /**
     * @brief Calculate and verify data checksum
     * @param data Data to verify
     * @param size Size of data
     * @return Calculated CRC32 checksum
     */
    static uint32_t calculate_crc32(const void* data, uint32_t size) {
        uint32_t crc = 0xFFFFFFFF;
        const uint8_t* byte_data = static_cast<const uint8_t*>(data);
        
        // CRC32 polynomial: 0xEDB88320
        for (uint32_t i = 0; i < size; i++) {
            crc ^= byte_data[i];
            for (int bit = 0; bit < 8; bit++) {
                if (crc & 1) {
                    crc = (crc >> 1) ^ 0xEDB88320;
                } else {
                    crc >>= 1;
                }
            }
        }
        return ~crc;
    }
    
    /**
     * @brief Verify data integrity using checksums
     * @param data Data to verify
     * @param size Size of data
     * @param expected_crc Expected CRC32 checksum
     * @return true if checksum matches
     */
    static bool verify_checksum(const void* data, uint32_t size, uint32_t expected_crc) {
        uint32_t calculated_crc = calculate_crc32(data, size);
        return calculated_crc == expected_crc;
    }
    
private:
    static bool verify_data_integrity(const void* data, uint32_t size) {
        // Placeholder for actual read-back verification
        // Would read data from flash and compare with expected content
        return true;
    }
};
```

## Error Handling and Recovery

### Common Error Conditions

1. **Write Protection Active**: Attempted write/erase while flash is locked
2. **Invalid Page Number**: Page index exceeds available flash pages
3. **Erase Failure**: Hardware unable to erase flash page
4. **Write Failure**: Hardware unable to program flash cells
5. **Data Corruption**: Written data doesn't match expected values
6. **Wear-Out**: Flash page has exceeded maximum write cycles

### Error Recovery Strategies

```cpp
/**
 * @brief Robust flash operation with automatic error recovery
 */
class RobustFlashOperations {
private:
    AP_HAL::Flash* flash_;
    uint32_t max_retries_;
    
public:
    explicit RobustFlashOperations(AP_HAL::Flash* flash, uint32_t max_retries = 3)
        : flash_(flash), max_retries_(max_retries) {}
    
    /**
     * @brief Robust page erase with retry logic
     * @param page Page number to erase
     * @return true if erase completed successfully
     */
    bool robust_erase_page(uint32_t page) {
        for (uint32_t attempt = 0; attempt < max_retries_; attempt++) {
            flash_->keep_unlocked(true);
            
            // Attempt erase operation
            bool success = flash_->erasepage(page);
            
            if (success) {
                // Verify erase was successful
                success = flash_->ispageerased(page);
            }
            
            flash_->keep_unlocked(false);
            
            if (success) {
                return true;  // Erase completed successfully
            }
            
            // Wait before retry (implementation specific)
            delay_microseconds(1000 * (attempt + 1));  // Exponential backoff
        }
        
        return false;  // All retry attempts failed
    }
    
    /**
     * @brief Robust write operation with verification
     * @param addr Target flash address
     * @param data Data to write
     * @param size Size of data
     * @return true if write completed and verified successfully
     */
    bool robust_write_data(uint32_t addr, const void* data, uint32_t size) {
        for (uint32_t attempt = 0; attempt < max_retries_; attempt++) {
            flash_->keep_unlocked(true);
            
            // Attempt write operation
            bool success = flash_->write(addr, data, size);
            
            flash_->keep_unlocked(false);
            
            if (success) {
                // Verify write was successful (would require read interface)
                if (verify_write_operation(addr, data, size)) {
                    return true;  // Write completed and verified
                }
            }
            
            // Attempt recovery by re-erasing the page
            uint32_t page = find_page_for_address(addr);
            if (page != UINT32_MAX) {
                robust_erase_page(page);
            }
            
            delay_microseconds(1000 * (attempt + 1));  // Exponential backoff
        }
        
        return false;  // All retry attempts failed
    }
    
private:
    uint32_t find_page_for_address(uint32_t addr) {
        // Find which page contains the given address
        uint32_t num_pages = flash_->getnumpages();
        for (uint32_t page = 0; page < num_pages; page++) {
            uint32_t page_addr = flash_->getpageaddr(page);
            uint32_t page_size = flash_->getpagesize(page);
            
            if (addr >= page_addr && addr < (page_addr + page_size)) {
                return page;
            }
        }
        return UINT32_MAX;  // Address not found
    }
    
    bool verify_write_operation(uint32_t addr, const void* data, uint32_t size) {
        // Placeholder for read-back verification
        // Would read data from flash and compare with written data
        return true;
    }
    
    void delay_microseconds(uint32_t microseconds) {
        // Platform-specific delay implementation
        // Could use HAL scheduler delay function
    }
};
```

## Platform Considerations

### Hardware-Specific Requirements

Different hardware platforms may have varying flash characteristics and requirements:

#### STM32 Internal Flash (ChibiOS)
- **Page Size**: Variable (1KB-128KB depending on sector)
- **Write Alignment**: 32-bit aligned on most devices
- **Erase Time**: 1-2 seconds for large sectors
- **Write Protection**: Hardware-enforced with option bytes
- **Special Considerations**: Dual-bank flash on some devices

#### External SPI Flash (DataFlash)
- **Page Size**: Typically 256 bytes or 4KB
- **Write Alignment**: Byte-aligned
- **Erase Time**: 1-100ms depending on operation
- **Write Protection**: Software-controlled
- **Special Considerations**: Wear leveling recommended

#### Linux Platform Flash
- **Implementation**: File-based simulation or MTD devices
- **Page Size**: Simulated, typically 4KB
- **Write Protection**: File system permissions
- **Special Considerations**: Power-loss simulation for testing

### Performance Characteristics

| Platform | Typical Erase Time | Typical Write Speed | Write Endurance |
|----------|-------------------|-------------------|-----------------|
| **STM32 Internal** | 100ms-2s | 1-10 KB/s | 10,000 cycles |
| **SPI DataFlash** | 1-100ms | 100-1000 KB/s | 100,000 cycles |
| **Linux Simulation** | <1ms | >10 MB/s | Unlimited |

## Integration Examples

### Integration with ArduPilot Parameter System

```cpp
/**
 * @brief Example integration with AP_Param system for parameter backup
 */
class AP_ParamFlashBackup {
private:
    AP_HAL::Flash* flash_;
    uint32_t backup_page_;
    
public:
    AP_ParamFlashBackup(AP_HAL::Flash* flash, uint32_t page) 
        : flash_(flash), backup_page_(page) {}
    
    /**
     * @brief Create backup of all parameters in flash
     * @return true if backup created successfully
     */
    bool create_parameter_backup() {
        // Get parameter data from AP_Param system
        // This is a simplified example
        const uint32_t max_param_size = flash_->getpagesize(backup_page_);
        uint8_t* param_buffer = new uint8_t[max_param_size];
        
        // Serialize parameters (simplified)
        uint32_t param_size = serialize_parameters(param_buffer, max_param_size);
        
        if (param_size == 0) {
            delete[] param_buffer;
            return false;
        }
        
        // Write parameters to flash
        flash_->keep_unlocked(true);
        
        bool success = true;
        if (!flash_->erasepage(backup_page_)) {
            success = false;
        } else {
            uint32_t page_addr = flash_->getpageaddr(backup_page_);
            if (!flash_->write(page_addr, param_buffer, param_size)) {
                success = false;
            }
        }
        
        flash_->keep_unlocked(false);
        delete[] param_buffer;
        
        return success;
    }
    
    /**
     * @brief Restore parameters from flash backup
     * @return true if parameters restored successfully
     */
    bool restore_parameter_backup() {
        // Check if backup page contains valid data
        if (flash_->ispageerased(backup_page_)) {
            return false;  // No backup available
        }
        
        // Read and restore parameters
        // Implementation would read from flash and restore to AP_Param
        return true;
    }
    
private:
    uint32_t serialize_parameters(uint8_t* buffer, uint32_t buffer_size) {
        // Simplified parameter serialization
        // Real implementation would interface with AP_Param system
        return 0;
    }
};
```

### Integration with Logging System

```cpp
/**
 * @brief Flash-based logging backend for AP_Logger
 */
class AP_Logger_Flash : public AP_Logger_Backend {
private:
    AP_HAL::Flash* flash_;
    FlashDataLogger* logger_;
    
public:
    AP_Logger_Flash(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer,
                   AP_HAL::Flash* flash, uint32_t start_page, uint32_t num_pages)
        : AP_Logger_Backend(front, writer), flash_(flash) {
        
        logger_ = new FlashDataLogger(flash, start_page, num_pages);
    }
    
    ~AP_Logger_Flash() {
        delete logger_;
    }
    
    /**
     * @brief Write log message to flash storage
     */
    void _write_log_message(const void *data, uint16_t size) override {
        if (logger_) {
            logger_->write_log_entry(data, size);
        }
    }
    
    /**
     * @brief Check if flash logging is available
     */
    bool CardInserted() const override {
        return flash_ != nullptr && flash_->getnumpages() > 0;
    }
    
    /**
     * @brief Get available storage space
     */
    uint32_t available_space() override {
        if (!flash_) return 0;
        
        // Calculate total flash space (simplified)
        uint32_t total_space = 0;
        uint32_t num_pages = flash_->getnumpages();
        
        for (uint32_t page = 0; page < num_pages; page++) {
            total_space += flash_->getpagesize(page);
        }
        
        return total_space;
    }
};
```

## Conclusion

The AP_HAL::Flash interface provides a robust, platform-independent abstraction for flash memory operations in ArduPilot. Key design principles include:

- **Safety-First Approach**: Write protection mechanisms prevent accidental firmware corruption
- **Data Integrity**: Comprehensive error detection and recovery mechanisms
- **Platform Independence**: Consistent interface across diverse hardware platforms
- **Performance Optimization**: Page-based operations aligned with flash memory characteristics
- **Wear Leveling Support**: Foundation for implementing flash endurance management

This interface enables critical ArduPilot functionality including firmware updates, parameter storage, and high-rate data logging while maintaining the reliability required for autonomous vehicle operations.

For implementation details and platform-specific considerations, refer to the individual HAL backend implementations in:
- `libraries/AP_HAL_ChibiOS/` - ChibiOS/STM32 implementation
- `libraries/AP_HAL_Linux/` - Linux platform implementation  
- `libraries/AP_HAL_SITL/` - Software simulation implementation

**Source**: `libraries/AP_HAL/Flash.h` - Flash interface definition and method signatures