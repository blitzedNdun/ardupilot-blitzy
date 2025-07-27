/**
 * @file Flash.h
 * @brief Hardware Abstraction Layer interface for flash memory operations
 * 
 * This file defines the abstract interface for flash memory access in ArduPilot's
 * Hardware Abstraction Layer (HAL). The interface provides page-based flash memory
 * operations for embedded systems with various flash memory controllers.
 */
#pragma once

#include <stdint.h>
#include "AP_HAL_Namespace.h"

/**
 * @brief Abstract interface for flash memory operations
 * 
 * @details The AP_HAL::Flash class provides a standardized interface for flash memory
 *          operations across different hardware platforms. This abstraction enables
 *          ArduPilot to perform consistent flash memory operations regardless of the
 *          underlying hardware implementation.
 * 
 *          The interface is designed around a page-based addressing model where flash
 *          memory is organized into discrete pages that can be individually erased
 *          and written. Each page has a specific size and starting address that may
 *          vary depending on the flash memory controller and device characteristics.
 * 
 *          Flash memory operations typically follow this sequence:
 *          1. Query page information (address, size, count)
 *          2. Erase target pages (required before writing)
 *          3. Write data to erased pages
 *          4. Verify operations completed successfully
 * 
 * @note    All flash memory operations are platform-specific and timing-sensitive.
 *          Different flash controllers may have varying erase/write timing requirements,
 *          page sizes, and addressing schemes.
 * 
 * @note    This interface supports both uniform and non-uniform page size flash devices.
 *          Some flash memories have different page sizes for different regions
 *          (e.g., STM32 dual-bank flash with mixed page sizes).
 * 
 * @warning Flash memory has limited write/erase cycle endurance. Implementations
 *          should include wear leveling considerations for frequently updated data.
 * 
 * @warning Flash operations may take significant time (milliseconds to seconds for
 *          erase operations). Calling code must account for timing constraints
 *          in real-time systems.
 */
class AP_HAL::Flash {
public:
    /**
     * @brief Get the starting address of a flash memory page
     * 
     * @details This method returns the absolute memory address where the specified
     *          page begins. The address is typically used for direct memory access
     *          or calculating offsets within the flash memory space.
     * 
     *          Page addresses are sequential but not necessarily contiguous due to
     *          potential gaps in the memory map or varying page sizes. Always use
     *          this method rather than calculating addresses manually.
     * 
     * @param[in] page Zero-based page number to query
     * 
     * @return Absolute memory address of the page start
     * @return 0 if the page number is invalid or out of range
     * 
     * @note    Page numbering starts from 0 and continues to getnumpages()-1
     * @note    Addresses are typically aligned to flash controller requirements
     *          (e.g., word or double-word boundaries)
     * 
     * @warning Invalid page numbers may return 0 or undefined values.
     *          Always validate page numbers against getnumpages() before use.
     */
    virtual uint32_t getpageaddr(uint32_t page) = 0;

    /**
     * @brief Get the size in bytes of a specific flash memory page
     * 
     * @details Returns the total size of the specified page in bytes. This is
     *          critical for determining how much data can be written to a page
     *          and for proper buffer allocation.
     * 
     *          Some flash memory devices have non-uniform page sizes, particularly
     *          in mixed-density regions or dual-bank configurations. This method
     *          handles such variations by returning the actual size of each page.
     * 
     * @param[in] page Zero-based page number to query
     * 
     * @return Size of the specified page in bytes
     * @return 0 if the page number is invalid or out of range
     * 
     * @note    Common page sizes range from 128 bytes to 256KB depending on
     *          the flash controller and device type
     * @note    Page size information is essential for write operation buffer
     *          management and preventing buffer overruns
     * 
     * @warning Writing beyond page boundaries may corrupt adjacent pages or
     *          cause undefined behavior. Always respect page size limits.
     */
    virtual uint32_t getpagesize(uint32_t page) = 0;

    /**
     * @brief Get the total number of available flash memory pages
     * 
     * @details Returns the count of addressable pages in the flash memory device.
     *          This defines the valid range for page-based operations (0 to count-1).
     * 
     *          The page count is determined by the flash controller configuration
     *          and may represent only the user-accessible portion of flash memory,
     *          excluding bootloader, system, or reserved regions.
     * 
     * @return Total number of available pages
     * @return 0 if flash memory is not accessible or initialized
     * 
     * @note    Page count is typically fixed at initialization but may change
     *          if flash memory regions are dynamically configured
     * @note    Use this value to validate page numbers in other operations
     */
    virtual uint32_t getnumpages(void) = 0;

    /**
     * @brief Erase a complete flash memory page
     * 
     * @details Erases all data in the specified page, setting all bits to '1'
     *          (0xFF for most flash types). This operation is required before
     *          writing new data to flash memory, as flash memory can only
     *          change bits from '1' to '0' during writes.
     * 
     *          Page erase operations are typically the most time-consuming flash
     *          operations, ranging from milliseconds to seconds depending on
     *          page size and flash technology.
     * 
     * @param[in] page Zero-based page number to erase
     * 
     * @return true if the erase operation completed successfully
     * @return false if the erase failed, page is invalid, or flash is locked
     * 
     * @note    Erase granularity is always a complete page - partial page
     *          erase is not supported by most flash memory controllers
     * @note    Some flash controllers support erase suspend/resume for
     *          real-time applications, but this is implementation-specific
     * 
     * @warning Erase operations can take 10ms to several seconds. Real-time
     *          systems must account for this delay or use non-blocking implementations.
     * @warning Erasing frequently used pages will reduce flash memory lifespan.
     *          Consider wear leveling for applications with high erase frequency.
     * @warning Flash memory must be unlocked before erase operations can succeed.
     *          Use keep_unlocked() to manage flash lock state.
     */
    virtual bool erasepage(uint32_t page) = 0;

    /**
     * @brief Write data to flash memory at the specified address
     * 
     * @details Writes the provided data buffer to flash memory starting at the
     *          specified address. The target memory must be in an erased state
     *          (all bits '1') before writing, as flash memory can only transition
     *          bits from '1' to '0' during write operations.
     * 
     *          Write operations must respect alignment requirements imposed by
     *          the flash controller (typically word or double-word alignment).
     *          The write size may also have minimum granularity requirements.
     * 
     * @param[in] addr    Absolute memory address to begin writing
     * @param[in] buf     Pointer to data buffer to write
     * @param[in] count   Number of bytes to write from the buffer
     * 
     * @return true if the write operation completed successfully
     * @return false if the write failed, address is invalid, or flash is locked
     * 
     * @note    Write operations are typically faster than erase but still may
     *          take several milliseconds for large data blocks
     * @note    Some implementations support programming multiple bytes in parallel
     *          for improved performance
     * 
     * @warning The target address must be within a previously erased page.
     *          Writing to non-erased memory may result in corrupted data.
     * @warning Address and size must meet controller alignment requirements
     *          (typically 4 or 8-byte alignment). Misaligned writes may fail silently.
     * @warning Buffer pointer must remain valid for the entire write duration.
     *          Avoid using stack buffers that may go out of scope.
     * @warning Write operations may fail if flash memory is in a locked state.
     *          Ensure proper lock management using keep_unlocked().
     */
    virtual bool write(uint32_t addr, const void *buf, uint32_t count) = 0;

    /**
     * @brief Control flash memory lock state for write and erase operations
     * 
     * @details Flash memory controllers typically implement write protection
     *          mechanisms to prevent accidental modification of critical code
     *          or data. This method controls the lock state to enable or disable
     *          write and erase operations.
     * 
     *          When set to true, the flash remains unlocked for subsequent
     *          operations until explicitly locked or reset. When set to false,
     *          the flash is locked and write/erase operations will fail.
     * 
     * @param[in] set true to keep flash unlocked, false to lock flash
     * 
     * @note    Flash lock state may be reset on system reset or power cycle
     *          depending on the controller implementation
     * @note    Some flash controllers have multiple lock levels (sectors,
     *          pages, or global) - this interface abstracts the implementation
     * 
     * @warning Keeping flash unlocked increases the risk of accidental
     *          corruption due to software bugs or system faults
     * @warning Lock state changes may not be immediate - some controllers
     *          require delays or specific unlock sequences
     * @warning In safety-critical applications, flash should remain locked
     *          except during deliberate programming operations
     */
    virtual void keep_unlocked(bool set) = 0;

    /**
     * @brief Verify that a flash memory page is completely erased
     * 
     * @details Checks whether all bytes in the specified page are in the erased
     *          state (typically 0xFF). This verification is essential for
     *          confirming successful erase operations and ensuring data integrity
     *          before write operations.
     * 
     *          The verification process reads the entire page and compares each
     *          byte against the expected erased value. Some implementations may
     *          use hardware acceleration for faster verification.
     * 
     * @param[in] page Zero-based page number to verify
     * 
     * @return true if the page is completely erased (all bytes 0xFF)
     * @return false if the page contains programmed data or verification failed
     * 
     * @note    This operation requires reading the entire page, which may take
     *          significant time for large pages
     * @note    Some flash controllers provide hardware-assisted blank check
     *          functionality for improved performance
     * 
     * @warning This method only verifies the erased state - it does not
     *          perform the erase operation. Use erasepage() to erase pages.
     * @warning False negatives may occur if flash memory has developed
     *          weak cells that don't fully erase. Consider error handling
     *          for repeated erase failures.
     */
    virtual bool ispageerased(uint32_t page) = 0;
};
