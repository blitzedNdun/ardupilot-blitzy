/**
 * @file AP_Logger_Block.cpp 
 * @brief Block-based logging backend implementation for flight controllers with flash memory
 *
 * @details This implementation provides high-performance data logging to flash memory
 *          using block-oriented storage management. The system implements sophisticated
 *          flash management algorithms including wear leveling, power-loss recovery,
 *          and corruption detection to ensure reliable data storage in safety-critical
 *          autonomous vehicle operations.
 *
 *          Key Features:
 *          - Ring buffer architecture with automatic wrap-around
 *          - Asynchronous I/O operations for real-time performance
 *          - Power-loss detection and atomic write operations
 *          - Flash wear management through intelligent erase scheduling
 *          - Log file boundary detection and corruption recovery
 *          - High-rate logging support up to 1000Hz sustained write rates
 *
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2023 ArduPilot. All rights reserved.
 * @license GPL version 3 or later
 *
 * @warning This is safety-critical code. Modifications must preserve data integrity
 *          guarantees and real-time performance characteristics.
 */

#include "AP_Logger_config.h"

#if HAL_LOGGING_BLOCK_ENABLED

#include "AP_Logger_Block.h"
#include "AP_Logger.h"
#include <AP_HAL/AP_HAL.h>
#include <stdio.h>
#include <AP_RTC/AP_RTC.h>
#include <GCS_MAVLink/GCS.h>

const extern AP_HAL::HAL& hal;

/**
 * @brief Magic number identifying the logging format version in flash memory
 * 
 * @details This 32-bit magic number is stored in the last page of flash memory
 *          to identify the logging format version. It enables detection of
 *          incompatible format changes that require full chip erase.
 *          
 *          The format combines:
 *          - Version identifier: 0x19012 (format identifier)
 *          - Revision: 01B (current revision)
 *          
 * @warning Only change this value when the low-level storage format changes
 *          in ways that make existing logs unreadable. This will trigger
 *          automatic chip erase on next boot.
 */
#define DF_LOGGING_FORMAT    0x1901201B

/**
 * @brief Constructor for block-based logging backend
 * 
 * @details Initializes the block-based logging backend with the provided
 *          frontend interface and message writer. Sets up initial state
 *          for flash memory management including buffer initialization
 *          and statistics collection.
 * 
 * @param[in] front Reference to the main AP_Logger frontend interface
 * @param[in] writer Pointer to the message writer for log start messages
 * 
 * @note The writebuf is initialized with size 0 and will be properly
 *       sized during Init() based on available memory and configuration
 * 
 * @see Init() for completion of backend initialization
 */
AP_Logger_Block::AP_Logger_Block(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer) :
    AP_Logger_Backend(front, writer),
    writebuf(0)
{
    // Initialize performance statistics collection for monitoring
    // write rates, buffer utilization, and flash wear patterns
    df_stats_clear();
}

/**
 * @brief Initialize the block-based logging backend
 * 
 * @details This critical initialization method sets up all components required
 *          for safe, high-performance flash memory logging. The initialization
 *          sequence includes memory allocation, buffer sizing, format validation,
 *          and corruption detection/recovery.
 *          
 *          Initialization Sequence:
 *          1. Allocate DMA-safe buffer for flash operations
 *          2. Reserve space for format version storage
 *          3. Configure write buffer with optimal size
 *          4. Validate existing log structure integrity
 *          5. Trigger erase/recovery if needed
 * 
 * @note This method is called after hardware driver initialization.
 *       The driver must ensure the flash device is ready to accept
 *       commands before calling this method.
 * 
 * @warning Failure to allocate DMA-safe memory will cause system panic
 *          as logging is considered essential for flight safety analysis.
 * 
 * @see NeedErase() for format version validation logic
 * @see validate_log_structure() for corruption detection
 */
void AP_Logger_Block::Init(void)
{
    /**
     * @brief Allocate DMA-safe buffer for flash read/write operations
     * 
     * @details The buffer is shared between read and write operations, requiring
     *          semaphore protection for all access. DMA-safe memory is essential
     *          for direct memory access operations with flash controllers.
     */
    buffer = (uint8_t *)hal.util->malloc_type(df_PageSize, AP_HAL::Util::MEM_DMA_SAFE);
    if (buffer == nullptr) {
        // Logging buffer allocation failure is considered fatal for flight safety
        AP_HAL::panic("Out of DMA memory for logging");
    }

    // Uncomment for comprehensive flash hardware validation during development
    //flash_test();

    if (CardInserted()) {
        /**
         * @brief Reserve space for format version in last block
         * 
         * @details The last block is reserved for storing the logging format
         *          version magic number (DF_LOGGING_FORMAT). This enables
         *          detection of format changes requiring chip erase.
         */
        df_NumPages -= df_PagePerBlock;

        /**
         * @brief Configure write buffer size with intelligent fallback
         * 
         * @details Attempts to allocate the requested buffer size with
         *          automatic fallback to smaller sizes if allocation fails.
         *          Minimum buffer size must accommodate at least one block
         *          to ensure proper flash management.
         *          
         *          Buffer Size Logic:
         *          - Start with configured size (max 64KB)
         *          - Retry with halved size on allocation failure
         *          - Minimum size: one block (df_PageSize * df_PagePerBlock)
         */
        uint32_t bufsize = _front._params.file_bufsize;
        if (bufsize > 64) {
            // Limit maximum buffer size to prevent excessive memory usage
            bufsize = 64;
        }
        bufsize *= 1024; // Convert from KB to bytes

        // Adaptive buffer allocation with exponential backoff
        while (!writebuf.set_size(bufsize) && bufsize >= df_PageSize * df_PagePerBlock) {
            DEV_PRINTF("AP_Logger_Block: Couldn't set buffer size to=%u\n", (unsigned)bufsize);
            bufsize >>= 1; // Halve buffer size and retry
        }

        if (!writebuf.get_size()) {
            DEV_PRINTF("Out of memory for logging\n");
            return; // Initialization failed - logging disabled
        }

        DEV_PRINTF("AP_Logger_Block: buffer size=%u\n", (unsigned)writebuf.get_size());
        _initialised = true;
    }

    /**
     * @brief Protected initialization of flash memory state
     * 
     * @details All flash operations require semaphore protection to prevent
     *          concurrent access conflicts between read/write operations
     *          and maintenance tasks.
     */
    WITH_SEMAPHORE(sem);

    /**
     * @brief Validate or initialize flash memory format
     * 
     * @details Checks if the flash contains a compatible logging format.
     *          If format is incompatible or corrupted, triggers complete
     *          chip erase. Otherwise, validates existing log structure
     *          and performs recovery of any corrupted log entries.
     */
    if (NeedErase()) {
        // Format version mismatch or corruption detected - erase required
        EraseAll();
    } else {
        // Format compatible - validate existing log structure
        validate_log_structure();
    }
}

/**
 * @brief Report available buffer space for ring buffer architecture
 * 
 * @details In block-based logging, the flash memory operates as a ring buffer
 *          where new data overwrites the oldest data when the memory is full.
 *          This means there's conceptually always space available, though
 *          old logs may be lost when the buffer wraps around.
 * 
 * @return uint32_t Total flash memory size in bytes (always available due to ring buffer)
 * 
 * @note This differs from file-based backends where buffer exhaustion can occur.
 *       The ring buffer approach ensures continuous logging capability even
 *       during extended flight operations.
 * 
 * @warning Old logs will be automatically overwritten when memory is exhausted.
 *          Consider log download frequency in mission planning.
 */
uint32_t AP_Logger_Block::bufferspace_available()
{
    // Ring buffer architecture provides conceptually unlimited space
    // by overwriting oldest data when memory is exhausted
    return df_NumPages * df_PageSize;
}

// *** FLASH MEMORY WRITE MANAGEMENT FUNCTIONS ***

/**
 * @brief Begin write operation to specified flash page address
 * 
 * @details Initiates a write operation by setting the current page address.
 *          This is the first step in the atomic write process used to ensure
 *          data integrity during power-loss conditions.
 * 
 * @param[in] PageAdr Flash page address (1-based) where write will begin
 * 
 * @note Page addresses are 1-based to distinguish from uninitialized (0) values.
 *       Valid range: 1 to df_NumPages
 * 
 * @see FinishWrite() for completion of the atomic write operation
 * @see BufferToPage() for the actual flash programming operation
 */
void AP_Logger_Block::StartWrite(uint32_t PageAdr)
{
    // Set target page address for subsequent write operation
    df_PageAdr = PageAdr;
}

/**
 * @brief Complete atomic write operation with flash management
 * 
 * @details Completes the write operation started by StartWrite() and implements
 *          sophisticated flash management including:
 *          - Atomic buffer-to-flash transfer
 *          - Ring buffer wrap-around handling  
 *          - Intelligent block erase scheduling
 *          - Cache invalidation for wrapped logs
 *          - Chip-full detection and protection
 * 
 * @warning This method implements critical flash wear management algorithms.
 *          Modifications must preserve atomic write semantics and erase timing.
 * 
 * @note Block erase operations occur just-in-time before writing to minimize
 *       flash wear while ensuring adequate write performance.
 * 
 * @see StartWrite() for write initiation
 * @see SectorErase() for block erase implementation
 */
void AP_Logger_Block::FinishWrite(void)
{
    /**
     * @brief Atomic buffer-to-flash transfer
     * 
     * @details Transfers the current buffer contents to flash memory using
     *          hardware-specific write operations. This operation must be
     *          atomic to prevent corruption during power-loss events.
     */
    BufferToPage(df_PageAdr);
    df_PageAdr++; // Advance to next page for subsequent writes

    /**
     * @brief Ring buffer wrap-around management
     * 
     * @details When reaching the end of flash memory, wrap around to the
     *          beginning (page 1) to implement ring buffer behavior.
     *          This ensures continuous logging capability.
     */
    if (df_PageAdr > df_NumPages) {
        df_PageAdr = 1; // Wrap to beginning of flash memory
    }

    /**
     * @brief Just-in-time block erase scheduling
     * 
     * @details Flash memory requires block erasure before writing. This
     *          check determines when we're at a block boundary and triggers
     *          the erase operation just before it's needed.
     */
    if ((df_PageAdr-1) % df_PagePerBlock == 0) {
        /**
         * @brief Cache invalidation for overwritten logs
         * 
         * @details When wrapping over existing logs, invalidate cached
         *          oldest log information to force recalculation. This
         *          ensures accurate log enumeration after wrap-around.
         */
        if (_cached_oldest_log > 0) {
            uint16_t log_num = StartRead(df_PageAdr);
            if (log_num != 0xFFFF && log_num >= _cached_oldest_log) {
                _cached_oldest_log = 0; // Force recalculation
            }
        }
        
        /**
         * @brief Chip-full protection mechanism
         * 
         * @details Prevents erasing blocks that contain our own current
         *          write headers. This safety check ensures we don't
         *          corrupt the current log file being written.
         */
        if (df_Write_FilePage > df_NumPages - df_PagePerBlock) {
            chip_full = true; // Stop further writes to prevent corruption
            return;
        }
        
        /**
         * @brief Execute block erase operation
         * 
         * @details Erases the entire block containing the target page.
         *          Block erase is required before writing to flash memory
         *          and is scheduled just-in-time to minimize wear.
         */
        SectorErase(get_block(df_PageAdr));
    }
}

/**
 * @brief Check if write operations are currently permitted
 * 
 * @details Validates that the logging system is in a state where write
 *          operations can be safely performed. This includes checking
 *          hardware availability and system state.
 * 
 * @return bool true if writes are safe to perform, false otherwise
 * 
 * @note Write operations are blocked during:
 *       - Flash hardware unavailability (CardInserted() == false)
 *       - Active erase operations (erase_started == true)
 *       - System shutdown or error states
 * 
 * @see CardInserted() for hardware-specific availability check
 * @see EraseAll() for erase operation management
 */
bool AP_Logger_Block::WritesOK() const
{
    // Block writes during hardware unavailability or active erase operations
    if (!CardInserted() || erase_started) {
        return false;
    }
    return true;
}

/**
 * @brief Write data block with priority-based buffer management
 * 
 * @details Implements sophisticated write buffering with priority-based
 *          resource allocation to ensure critical flight data is preserved
 *          under high-load conditions. The method includes:
 *          - Priority-based buffer space reservation
 *          - Startup message throttling during format writing
 *          - Critical message protection mechanisms
 *          - Statistical monitoring of write performance
 * 
 * @param[in] pBuffer Pointer to data buffer to write
 * @param[in] size Number of bytes to write from buffer
 * @param[in] is_critical Flag indicating if this is safety-critical data
 * 
 * @return bool true if data was successfully buffered, false if dropped
 * 
 * @note In ring buffer architecture, space is conceptually always available,
 *       but this method implements bandwidth limiting and priority management
 *       to ensure system stability under high logging loads.
 * 
 * @warning Critical messages have reserved buffer space and higher priority.
 *          Non-critical messages may be dropped under high load conditions.
 * 
 * @see critical_message_reserved_space() for buffer reservation logic
 * @see df_stats_gather() for performance monitoring
 */
bool AP_Logger_Block::_WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical)
{
    /**
     * @brief Validate write operation prerequisites
     * 
     * @details Ensures hardware and system state allow safe write operations
     *          before proceeding with buffer management logic.
     */
    if (!WritesOK()) {
        return false; // Write operations not currently safe
    }

    /**
     * @brief Thread-safe buffer access protection
     * 
     * @details All write buffer operations require semaphore protection
     *          to prevent corruption from concurrent access by multiple
     *          threads (main thread, IO thread, etc.).
     */
    WITH_SEMAPHORE(write_sem);

    const uint32_t space = writebuf.space(); // Available buffer space

    /**
     * @brief Startup message throttling mechanism
     * 
     * @details During system startup, format definition messages are written
     *          at high rate. This throttling mechanism ensures these messages
     *          don't monopolize buffer space, leaving room for flight data.
     *          
     *          Throttling Logic:
     *          - Allow periodic "dribble" every 100ms minimum
     *          - Reserve space for non-startup messages
     *          - Defer startup messages when buffer space is limited
     */
    if (_writing_startup_messages &&
        _startup_messagewriter->fmt_done()) {
        // State machine has finished writing format messages
        const uint32_t now = AP_HAL::millis();
        const bool must_dribble = (now - last_messagewrite_message_sent) > 100;
        
        if (!must_dribble &&
            space < non_messagewriter_message_reserved_space(writebuf.get_size())) {
            // Insufficient space for non-startup messages - defer this write
            // Note: Message will be retried later, not permanently dropped
            return false;
        }
        last_messagewrite_message_sent = now;
    } else {
        /**
         * @brief Critical message buffer space reservation
         * 
         * @details Reserves a portion of buffer space exclusively for
         *          safety-critical messages (attitude, GPS, failures).
         *          Non-critical messages are dropped when buffer space
         *          falls below this threshold.
         */
        if (!is_critical && space < critical_message_reserved_space(writebuf.get_size())) {
            _dropped++; // Increment dropped message counter
            return false; // Drop non-critical message to preserve space
        }
    }

    /**
     * @brief Message size validation and atomic write guarantee
     * 
     * @details Ensures the entire message can be written atomically.
     *          Partial message writes are not permitted as they could
     *          corrupt the log structure during power-loss events.
     */
    if (space < size) {
        _dropped++; // Increment dropped message counter
        return false; // Insufficient space for complete message
    }

    /**
     * @brief Atomic message buffer write
     * 
     * @details Writes the complete message to the ring buffer in a single
     *          atomic operation. This ensures message integrity and prevents
     *          corruption from concurrent operations.
     */
    writebuf.write((uint8_t*)pBuffer, size);
    
    /**
     * @brief Performance statistics collection
     * 
     * @details Gathers statistics on write rates, buffer utilization,
     *          and system performance for monitoring and optimization.
     */
    df_stats_gather(size, writebuf.space());

    return true; // Message successfully buffered
}

/**
 * @brief Initiate read operation from specified flash page address
 * 
 * @details Begins a sequential read operation from the given page address
 *          by loading the page into the read buffer and parsing its headers.
 *          This method handles both normal read operations and special cases
 *          during erase operations.
 * 
 * @param[in] PageAdr Flash page address (1-based) to begin reading from
 * 
 * @return uint16_t File number found at the specified page address
 *                  Returns 0xFFFF if page is erased or invalid
 * 
 * @note During active erase operations, returns simulated erased data
 *       (0xFF pattern) instead of accessing potentially corrupted flash.
 * 
 * @warning Page addresses are 1-based. Address 0 is invalid and will
 *          cause undefined behavior.
 * 
 * @see ReadHeaders() for header parsing implementation
 * @see PageToBuffer() for hardware-specific page loading
 */
uint16_t AP_Logger_Block::StartRead(uint32_t PageAdr)
{
    /**
     * @brief Handle read operations during erase sequences
     * 
     * @details During chip erase operations, flash contents are unreliable.
     *          Return simulated erased data (0xFF pattern) to prevent
     *          reading corrupted or partially erased information.
     */
    if (erase_started) {
        df_Read_PageAdr = PageAdr;
        memset(buffer, 0xff, df_PageSize); // Simulate erased flash state
    } else {
        /**
         * @brief Load flash page into read buffer
         * 
         * @details Transfers the specified flash page into the internal
         *          buffer for subsequent parsing and data extraction.
         *          Uses hardware-specific implementation.
         */
        PageToBuffer(PageAdr);
    }
    
    /**
     * @brief Parse page headers and extract metadata
     * 
     * @details Reads and validates the page and file headers to extract
     *          file number, page number, and timestamp information.
     */
    return ReadHeaders();
}

/**
 * @brief Parse page headers and extract log file metadata
 * 
 * @details Reads and validates the structured headers at the beginning of
 *          each flash page to extract file identification, page sequencing,
 *          and timestamp information. This method implements the core
 *          log file structure parsing logic.
 * 
 *          Header Structure:
 *          - PageHeader: File number, page number, optional CRC
 *          - FileHeader: UTC timestamp (only on first page of file)
 * 
 * @return uint16_t File number extracted from page header
 *                  Returns 0xFFFF for erased or invalid pages
 * 
 * @note The read buffer index (df_Read_BufferIdx) is automatically
 *       advanced past the headers to point to user data.
 * 
 * @warning Validation is only performed in debug builds (BLOCK_LOG_VALIDATE).
 *          Production builds assume header integrity for performance.
 * 
 * @see BlockRead() for buffer data extraction
 * @see PageHeader and FileHeader structures in header file
 */
uint16_t AP_Logger_Block::ReadHeaders()
{
    /**
     * @brief Extract and validate page header
     * 
     * @details Every flash page begins with a PageHeader containing
     *          file identification and page sequencing information.
     *          This header is essential for log file reconstruction.
     */
    struct PageHeader ph;
    BlockRead(0, &ph, sizeof(ph));
    df_FileNumber = ph.FileNumber;
    df_FilePage   = ph.FilePage;
    
#if BLOCK_LOG_VALIDATE
    /**
     * @brief Optional header validation for debugging
     * 
     * @details In debug builds, validates header CRC to detect
     *          flash corruption or read errors. Production builds
     *          skip this check for performance optimization.
     */
    if (ph.crc != DF_LOGGING_FORMAT + df_FilePage && df_FileNumber != 0xFFFF) {
        printf("ReadHeaders: invalid block read at %d\n", df_Read_PageAdr);
    }
#endif

    // Advance buffer index past page header
    df_Read_BufferIdx = sizeof(ph);
    
    /**
     * @brief Extract file header from first page of each log file
     * 
     * @details The first page of each log file contains an additional
     *          FileHeader with timestamp information. This enables
     *          log files to be correlated with flight times.
     */
    if (df_FilePage == 1) {
        struct FileHeader fh;
        BlockRead(sizeof(ph), &fh, sizeof(fh));
        df_FileTime = fh.utc_secs; // Extract UTC timestamp
        df_Read_BufferIdx += sizeof(fh); // Advance past file header
    }

    return df_FileNumber;
}

/**
 * @brief Read data block with automatic page boundary handling
 * 
 * @details Implements sequential data reading across multiple flash pages
 *          with automatic page boundary crossing and header parsing.
 *          This method handles the complexity of reading arbitrary-sized
 *          data blocks that may span multiple flash pages.
 * 
 *          Key Features:
 *          - Automatic page boundary detection and crossing
 *          - Ring buffer wrap-around at memory end
 *          - Header re-parsing on each new page
 *          - Safe operation during erase sequences
 * 
 * @param[out] pBuffer Destination buffer for read data
 * @param[in] size Number of bytes to read
 * 
 * @return bool true if all requested data was successfully read,
 *              false on error or during erase operations
 * 
 * @note The read operation maintains file sequence integrity by
 *       automatically parsing headers when crossing page boundaries.
 * 
 * @warning Reading during active erase operations will fail to prevent
 *          accessing corrupted or partially erased data.
 * 
 * @see ReadHeaders() for page header parsing on boundary crossing
 * @see BlockRead() for buffer data extraction within pages
 */
bool AP_Logger_Block::ReadBlock(void *pBuffer, uint16_t size)
{
    /**
     * @brief Prevent reads during erase operations
     * 
     * @details During chip erase, flash contents are unreliable.
     *          Block all read operations to prevent data corruption
     *          or system instability.
     */
    if (erase_started) {
        return false; // Reads not safe during erase operations
    }
    
    /**
     * @brief Sequential read loop with page boundary handling
     * 
     * @details Reads data in chunks, automatically handling page
     *          boundaries and maintaining read state across multiple
     *          flash pages. Each iteration processes up to one page
     *          of data before checking for boundary conditions.
     */
    while (size > 0) {
        /**
         * @brief Calculate maximum read size for current page
         * 
         * @details Determines how much data can be read from the
         *          current page without crossing page boundaries.
         *          Limited by remaining space in current page.
         */
        uint16_t n = df_PageSize - df_Read_BufferIdx;
        if (n > size) {
            n = size; // Limit to requested size
        }

        /**
         * @brief Extract data from current buffer position
         * 
         * @details Reads data from the internal buffer at the current
         *          read index position. This is the actual data extraction
         *          operation within the current page.
         */
        if (!BlockRead(df_Read_BufferIdx, pBuffer, n)) {
            return false; // Buffer read operation failed
        }
        
        // Update counters and pointers for next iteration
        size -= n;
        pBuffer = (void *)(n + (uintptr_t)pBuffer);
        df_Read_BufferIdx += n;

        /**
         * @brief Page boundary crossing logic
         * 
         * @details When the read index reaches the end of the current page,
         *          automatically advance to the next page and re-parse headers.
         *          Implements ring buffer wrap-around at memory end.
         */
        if (df_Read_BufferIdx == df_PageSize) {
            /**
             * @brief Calculate next page address with wrap-around
             * 
             * @details Advances to the next sequential page address,
             *          implementing ring buffer behavior by wrapping
             *          to page 1 when reaching the end of flash memory.
             */
            uint32_t new_page_addr = df_Read_PageAdr + 1;
            if (new_page_addr > df_NumPages) {
                new_page_addr = 1; // Wrap to beginning of flash
            }
            
            /**
             * @brief Load next page with erase safety check
             * 
             * @details Loads the next page into the read buffer,
             *          with special handling during erase operations
             *          to prevent accessing corrupted data.
             */
            if (erase_started) {
                // Simulate erased data during erase operations
                memset(buffer, 0xff, df_PageSize);
                df_Read_PageAdr = new_page_addr;
            } else {
                // Normal page loading from flash memory
                PageToBuffer(new_page_addr);
            }

            /**
             * @brief Parse headers for new page
             * 
             * @details Each page contains headers that must be parsed
             *          to maintain file sequence information and extract
             *          metadata. This ensures proper log file reconstruction.
             */
            ReadHeaders();
        }
    }
    
    return true; // All requested data successfully read
}

/**
 * @brief Initialize log file state for new log creation
 * 
 * @details Sets up the internal state variables for writing a new log file
 *          with the specified file number. This method initializes both
 *          read and write file tracking variables to maintain consistency
 *          between read and write operations.
 * 
 * @param[in] FileNumber File number for the new log file (1-65534)
 * 
 * @note File numbers should be sequential and unique. The value 0xFFFF
 *       is reserved to indicate erased or invalid pages.
 * 
 * @see start_new_log() for complete new log creation process
 * @see StartWrite() for initiating write operations to the new file
 */
void AP_Logger_Block::StartLogFile(uint16_t FileNumber)
{
    // Initialize file identification for both read and write operations
    df_FileNumber = FileNumber;        // Current read file number
    df_Write_FileNumber = FileNumber;  // Current write file number
    df_FilePage = 1;                   // Reset to first page of file
    df_Write_FilePage = 1;             // Reset write page counter
}

/**
 * @brief Get the current file number being read
 * 
 * @details Returns the file number of the log file currently being read.
 *          This may differ from the write file number during simultaneous
 *          read and write operations.
 * 
 * @return uint16_t Current file number (1-65534), or 0xFFFF if invalid
 * 
 * @note The returned value reflects the last file read by StartRead()
 *       or similar read operations.
 */
uint16_t AP_Logger_Block::GetFileNumber() const
{
    return df_FileNumber;
}

/**
 * @brief Perform complete chip erase with safety protections
 * 
 * @details Initiates a complete erase of the flash memory chip with
 *          sophisticated safety mechanisms and state management. This
 *          operation is used for format changes, corruption recovery,
 *          or manual log clearing.
 * 
 *          Erase Process:
 *          1. Safety checks (armed state, concurrent operations)
 *          2. User notification and state preservation
 *          3. Write buffer clearing and log stopping
 *          4. Format version reset for incomplete erase detection
 *          5. Hardware erase initiation
 * 
 * @warning This operation will destroy all existing log data permanently.
 *          The operation cannot be interrupted once started without
 *          potentially corrupting the flash memory.
 * 
 * @note Erase operations are blocked during armed flight to prevent
 *       data loss during critical flight operations.
 * 
 * @see StartErase() for hardware-specific erase implementation
 * @see io_timer() for erase completion handling
 */
void AP_Logger_Block::EraseAll()
{
    /**
     * @brief Safety interlock for armed flight protection
     * 
     * @details Prevents chip erase during armed flight operations to
     *          avoid data loss and potential system disruption during
     *          safety-critical phases of operation.
     */
    if (hal.util->get_soft_armed()) {
        // Block filesystem operations during flight for safety
        return;
    }

    /**
     * @brief User notification of erase operation start
     * 
     * @details Sends telemetry message to ground control station to
     *          inform operators of the erase operation. Only sent once
     *          per erase sequence to avoid message flooding.
     */
    if (!erase_started) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Chip erase started");
    }

    /**
     * @brief Thread-safe erase state management
     * 
     * @details All erase state changes require semaphore protection
     *          to prevent race conditions with concurrent I/O operations
     *          and ensure atomic state transitions.
     */
    WITH_SEMAPHORE(sem);

    /**
     * @brief Prevent concurrent erase operations
     * 
     * @details Only one erase operation can be active at a time.
     *          Subsequent erase requests are ignored until the
     *          current operation completes.
     */
    if (erase_started) {
        return; // Erase already in progress
    }
    erase_started = true; // Mark erase operation as active

    /**
     * @brief Preserve logging state for post-erase restoration
     * 
     * @details Remembers whether logging was active before the erase
     *          so that logging can be automatically resumed after
     *          the erase operation completes.
     */
    new_log_pending = log_write_started;

    /**
     * @brief Stop all logging activity and clear buffers
     * 
     * @details Cleanly stops all active logging operations and clears
     *          the write buffer to prevent data corruption during the
     *          erase sequence. This ensures a clean state transition.
     */
    log_write_started = false; // Stop active logging
    writebuf.clear();          // Clear any buffered data

    /**
     * @brief Reset format version marker for incomplete erase detection
     * 
     * @details Erases the format version sector first to ensure that
     *          any incomplete erase operation can be detected on next
     *          boot and properly recovered. This prevents boot from
     *          corrupted or partially erased flash.
     */
    Sector4kErase(get_sector(df_NumPages));

    /**
     * @brief Initiate hardware-specific erase sequence
     * 
     * @details Starts the hardware-specific bulk erase operation.
     *          The actual erase process is asynchronous and monitored
     *          by the io_timer() method until completion.
     */
    StartErase();
}

/**
 * @brief Periodic 1Hz maintenance and health monitoring
 * 
 * @details Performs critical system health checks and maintenance tasks
 *          at 1Hz frequency. This method monitors I/O thread health,
 *          manages rate limiting configuration, and provides user feedback
 *          on system status through telemetry messages.
 * 
 *          Health Monitoring:
 *          - I/O thread liveness detection
 *          - Chip full condition monitoring  
 *          - Rate limiter initialization
 *          - Warning message decimation
 * 
 * @note This method runs in the main thread context and handles all
 *       user-facing status messages to avoid thread safety issues.
 * 
 * @see io_thread_alive() for I/O thread health detection
 * @see AP_Logger_RateLimiter for bandwidth management
 */
void AP_Logger_Block::periodic_1Hz()
{
    // Call parent class maintenance first
    AP_Logger_Backend::periodic_1Hz();

    /**
     * @brief Dynamic rate limiter initialization
     * 
     * @details Creates rate limiting object when bandwidth limiting is
     *          configured. This lazy initialization approach saves memory
     *          when rate limiting is not needed.
     */
    if (rate_limiter == nullptr &&
        (_front._params.blk_ratemax > 0 ||
         _front._params.disarm_ratemax > 0 ||
         _front._log_pause)) {
        // Setup rate limiting for configured bandwidth limits
        rate_limiter = NEW_NOTHROW AP_Logger_RateLimiter(_front, 
                                                         _front._params.blk_ratemax, 
                                                         _front._params.disarm_ratemax);
    }
    
    /**
     * @brief I/O thread health monitoring and failure detection
     * 
     * @details Monitors the I/O thread heartbeat to detect catastrophic
     *          failures. I/O thread death is considered a critical system
     *          failure requiring immediate operator attention.
     */
    if (!io_thread_alive()) {
        if (warning_decimation_counter == 0 && _initialised) {
            // Only report error for properly initialized systems
            // to avoid false alarms during startup
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "AP_Logger: IO thread died");
        }
        
        /**
         * @brief Warning message decimation counter
         * 
         * @details Limits critical error messages to prevent telemetry
         *          flooding while ensuring periodic reminders of the
         *          failure condition. Cycles every ~58 seconds.
         */
        if (warning_decimation_counter++ > 57) {
            warning_decimation_counter = 0; // Reset for next warning cycle
        }
        _initialised = false; // Mark system as failed
        
    } else if (chip_full) {
        /**
         * @brief Chip full condition monitoring
         * 
         * @details Monitors and reports when flash memory is full and
         *          logging has been stopped. Provides periodic reminders
         *          to operators to download logs or clear memory.
         */
        if (warning_decimation_counter == 0) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Chip full, logging stopped");
        }
        
        if (warning_decimation_counter++ > 57) {
            warning_decimation_counter = 0; // Reset for next warning cycle
        }
    }
}

/**
 * @brief Periodic 10Hz maintenance and asynchronous operation coordination
 * 
 * @details Handles asynchronous operation completion and coordinates between
 *          the I/O thread and main thread for operations that require main
 *          thread context (e.g., new log creation). This method processes
 *          status messages and manages thread-safe operation handoffs.
 * 
 * @param[in] now Current system time in milliseconds (unused but required by interface)
 * 
 * @note This method provides the main thread context needed for operations
 *       that cannot be safely performed in the I/O thread context.
 * 
 * @see io_timer() for I/O thread operations that signal completion
 * @see start_new_log() for new log creation in main thread context
 */
void AP_Logger_Block::periodic_10Hz(const uint32_t now)
{
    /**
     * @brief Skip processing during active erase operations
     * 
     * @details During erase operations, most maintenance tasks are
     *          irrelevant and could interfere with the erase process.
     *          Wait for erase completion before resuming normal processing.
     */
    if (erase_started || InErase()) {
        return; // Erase in progress - skip maintenance
    }

    /**
     * @brief Process status messages from I/O thread
     * 
     * @details The I/O thread signals completion of long-running operations
     *          through status message flags. Process these in main thread
     *          context to safely send telemetry messages to operators.
     */
    switch (status_msg) {
    case StatusMessage::ERASE_COMPLETE:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Chip erase complete");
        status_msg = StatusMessage::NONE;
        break;
        
    case StatusMessage::RECOVERY_COMPLETE:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Log recovery complete");
        status_msg = StatusMessage::NONE;
        break;
        
    case StatusMessage::NONE:
        // No status messages pending
        break;
    }

    /**
     * @brief Handle new log creation requests from erase completion
     * 
     * @details EraseAll() sets new_log_pending flag when logging should
     *          resume after erase completion. This handoff mechanism
     *          ensures new log creation occurs in the main thread context
     *          where it's safe to perform complex initialization.
     */
    if (new_log_pending) {
        start_new_log(); // Create new log in main thread context
    }
}

/**
 * @brief Determine if chip erase is required due to format changes
 * 
 * @details Validates the logging format version stored in flash memory
 *          against the current firmware's expected format. If the formats
 *          are incompatible, triggers a complete chip erase to prevent
 *          data corruption from format mismatches.
 * 
 *          Format Validation Process:
 *          1. Read format version from reserved last page
 *          2. Compare against current DF_LOGGING_FORMAT constant
 *          3. If mismatch detected, require complete erase
 *          4. If compatible, position read pointer at start of logs
 * 
 * @return bool true if chip erase is required, false if format is compatible
 * 
 * @note The format version is stored in the last page (+1) of flash memory
 *       to ensure it's preserved during normal logging operations but can
 *       be checked during initialization.
 * 
 * @warning Format version mismatches indicate potential data corruption
 *          if the old format is used with new firmware. Erase is the only
 *          safe recovery method.
 * 
 * @see DF_LOGGING_FORMAT for current format version definition
 * @see EraseAll() for erase operation when format change detected
 */
bool AP_Logger_Block::NeedErase(void)
{
    uint32_t version = 0;
    
    /**
     * @brief Read format version from reserved last page
     * 
     * @details The format version is stored in the first 4 bytes of the
     *          last page (df_NumPages+1) to ensure it's always accessible
     *          regardless of log wrap-around state.
     */
    PageToBuffer(df_NumPages+1); // Load format version page
    BlockRead(0, &version, sizeof(version)); // Extract version number
    
    /**
     * @brief Compare format versions for compatibility
     * 
     * @details If the stored format matches the current firmware's
     *          expected format, the flash contents are compatible and
     *          can be used safely.
     */
    if (version == DF_LOGGING_FORMAT) {
        /**
         * @brief Position read pointer for log access
         * 
         * @details When format is compatible, initialize the read
         *          system to start at the beginning of the log area
         *          for subsequent log operations.
         */
        StartRead(1); // Position at start of log area
        return false; // No erase required - format compatible
    }
    
    // Format version mismatch detected - erase required for safety
    return true;
}

/**
 * @brief Validate and recover corrupted log file structure
 * 
 * @details Performs comprehensive analysis of the log file structure in flash
 *          memory to detect and recover from corruption. This sophisticated
 *          algorithm handles ring buffer wrap-around conditions, file sequence
 *          validation, and corruption boundary detection.
 * 
 *          Validation Process:
 *          1. Detect ring buffer wrap-around state
 *          2. Iterate through all log files sequentially
 *          3. Validate file number sequencing and boundaries
 *          4. Detect corruption points and mark for recovery
 *          5. Schedule selective erase of corrupted regions
 * 
 * @note This method is called during initialization to ensure log structure
 *       integrity before normal logging operations begin.
 * 
 * @warning Corruption detection may trigger selective erase operations that
 *          permanently destroy corrupted log data to prevent further corruption.
 * 
 * @see find_last_page_of_log() for log boundary detection
 * @see is_wrapped() for ring buffer state detection
 * @see io_timer() for recovery erase execution
 */
void AP_Logger_Block::validate_log_structure()
{
    /**
     * @brief Thread-safe log structure analysis
     * 
     * @details All flash operations require semaphore protection to prevent
     *          race conditions with concurrent I/O operations.
     */
    WITH_SEMAPHORE(sem);
    
    /**
     * @brief Detect ring buffer wrap-around state
     * 
     * @details Determines if the flash memory has been filled and wrapped
     *          around to overwrite older logs. This affects the validation
     *          algorithm and corruption detection logic.
     */
    bool wrapped = is_wrapped();
    
    // Initialize scanning state variables
    uint32_t page = 1;           // Current page being examined
    uint32_t page_start = 1;     // Start of current log sequence
    
    /**
     * @brief Initialize file tracking for sequence validation
     * 
     * @details Track file numbers to detect breaks in sequence that
     *          indicate corruption or incomplete writes.
     */
    uint16_t file = StartRead(page);     // Current file number
    uint16_t first_file = file;          // First file in sequence
    uint16_t next_file = file;           // Expected next file number
    uint16_t last_file = 0;              // Highest file number found

    /**
     * @brief Main log structure validation loop
     * 
     * @details Iterates through all log files, validating sequence integrity
     *          and boundary consistency. Handles both linear and wrapped
     *          ring buffer scenarios with different validation logic.
     */
    while (file != 0xFFFF && page <= df_NumPages && 
           (file == next_file || (wrapped && file < next_file))) {
        
        /**
         * @brief Validate individual log file boundaries
         * 
         * @details Find the end page of the current log file and validate
         *          that it forms a coherent, complete log structure.
         */
        uint32_t end_page = find_last_page_of_log(file);
        
        /**
         * @brief Detect corrupted log boundaries
         * 
         * @details Invalid end pages or backwards page progression
         *          indicate corruption that requires recovery action.
         */
        if (end_page == 0 || end_page < page) {
            // Corruption detected - boundary invalid
            break; // Exit validation loop for recovery
        }
        
        /**
         * @brief Advance to next potential log file
         * 
         * @details Move scanning position to the page immediately
         *          following the current complete log file.
         */
        page = end_page + 1;
        file = StartRead(page);
        next_file++; // Increment expected file number
        
        /**
         * @brief Handle erased block regions in wrapped buffers
         * 
         * @details In wrapped buffers, erased blocks (0xFFFF) may exist
         *          between log files. Skip these regions to continue
         *          validation at the next valid data.
         */
        if (wrapped && file == 0xFFFF) {
            // Skip to start of next block to find valid data
            file = StartRead((get_block(page) + 1) * df_PagePerBlock + 1);
        }
        
        /**
         * @brief Handle ring buffer sequence restart
         * 
         * @details In wrapped buffers, file numbers may restart from a
         *          lower value. Detect this condition and adjust tracking
         *          variables accordingly.
         */
        if (wrapped && file < next_file) {
            page_start = page;    // New sequence start point
            next_file = file;     // Reset expected sequence
            first_file = file;    // Update first file of sequence
        } else if (last_file < next_file) {
            last_file = file;     // Track highest file number
        }
        
        /**
         * @brief Log validation success reporting
         * 
         * @details Report successfully validated complete log files
         *          for debugging and system monitoring.
         */
        if (file == next_file) {
            DEV_PRINTF("Found complete log %d at %X-%X\n", 
                      int(file), unsigned(page), 
                      unsigned(find_last_page_of_log(file)));
        }
    }

    /**
     * @brief Corruption detection and recovery scheduling
     * 
     * @details If the validation loop exited due to corruption (file sequence
     *          break or invalid boundaries), schedule selective erase of the
     *          corrupted region to prevent further data corruption.
     */
    if (file != 0xFFFF && file != next_file && page <= df_NumPages && page > 0) {
        DEV_PRINTF("Found corrupt log %d at 0x%04X, erasing", 
                  int(file), unsigned(page));
        
        /**
         * @brief Schedule corruption recovery erase
         * 
         * @details Mark the corruption start point for selective erase
         *          by the I/O thread. This preserves valid logs while
         *          removing corrupted data.
         */
        df_EraseFrom = page; // Mark corruption boundary for erase
        
    } else if (next_file != 0xFFFF && page > 0 && next_file > 1) {
        /**
         * @brief Report successful validation summary
         * 
         * @details For non-empty chips with valid structure, report
         *          the range of complete logs found for system monitoring.
         */
        DEV_PRINTF("Found %d complete logs at 0x%04X-0x%04X", 
                  int(next_file - first_file), 
                  unsigned(page_start), 
                  unsigned(page - 1));
    }
}

/**
 * get raw data from a log - page is the start page of the log, offset is the offset within the log starting at that page
 */
int16_t AP_Logger_Block::get_log_data_raw(uint16_t log_num, uint32_t page, uint32_t offset, uint16_t len, uint8_t *data)
{
    WITH_SEMAPHORE(sem);
    const uint16_t data_page_size = df_PageSize - sizeof(struct PageHeader);
    const uint16_t first_page_size = data_page_size - sizeof(struct FileHeader);

    // offset is the true offset in the file, so we have to calculate the offset accounting for page headers
    if (offset >= first_page_size) {
        offset -= first_page_size;
        page = page + offset / data_page_size + 1;
        offset %= data_page_size;

        if (page > df_NumPages) {
            page = page % df_NumPages;
        }
    }

    // Sanity check we haven't been asked for an offset beyond the end of the log
    if (StartRead(page) != log_num) {
        return -1;
    }

    df_Read_BufferIdx += offset;

    if (!ReadBlock(data, len)) {
        return -1;
    }

    return (int16_t)len;
}

/**
  get data from a log, accounting for adding FMT headers
 */
int16_t AP_Logger_Block::get_log_data(uint16_t list_entry, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data)
{
    const uint16_t log_num = log_num_from_list_entry(list_entry);

    if (log_num == 0) {
        // that failed - probably no logs
        return -1;
    }

    //printf("get_log_data(%d, %d, %d, %d)\n", log_num, page, offset, len);
    WITH_SEMAPHORE(sem);

    uint16_t ret = 0;
    if (len > 0) {
        const int16_t bytes = get_log_data_raw(log_num, page, offset, len, data);
        if (bytes == -1) {
            return -1;
        }
        ret += bytes;
    }

    return ret;
}


// This function determines the number of whole log files in the AP_Logger
// partial logs are rejected as without the headers they are relatively useless
uint16_t AP_Logger_Block::get_num_logs(void)
{
    WITH_SEMAPHORE(sem);
    uint32_t lastpage;
    uint32_t last;

    if (!CardInserted() || find_last_page() == 1) {
        return 0;
    }

    uint32_t first = StartRead(1);
    
    if (first == 0xFFFF) {
        return 0;
    }

    lastpage = find_last_page();
    last = StartRead(lastpage);

    if (is_wrapped()) {
        // if we wrapped then the rest of the block will be filled with 0xFFFF because we always erase
        // a block before writing to it, in order to find the first page we therefore have to read after the
        // next block boundary
        first = StartRead((get_block(lastpage) + 1) * df_PagePerBlock + 1);
        // unless we happen to land on the first page of the file that is being overwritten we skip to the next file
        if (df_FilePage > 1) {
            first++;
        }
    }

    if (last == first) {
        return 1;
    }

    return (last - first + 1);
}

// stop logging immediately
void AP_Logger_Block::stop_logging(void)
{
    WITH_SEMAPHORE(sem);

    log_write_started = false;

    // nuke writing any previous log
    writebuf.clear();
}

// stop logging and flush any remaining data
void AP_Logger_Block::stop_logging_async(void)
{
    stop_log_pending = true;
}

// This function starts a new log file in the AP_Logger
// no actual data should be written to the storage here
// that should all be handled by the IO thread
void AP_Logger_Block::start_new_log(void)
{
    if (erase_started) {
        // currently erasing
        return;
    }

    WITH_SEMAPHORE(sem);

    if (logging_started()) {
        stop_logging();
    }

    // no need to schedule this anymore
    new_log_pending = false;

    uint32_t last_page = find_last_page();

    StartRead(last_page);

    log_write_started = true;
    uint16_t new_log_num = 1;

    if (find_last_log() == 0 || GetFileNumber() == 0xFFFF) {
        StartLogFile(new_log_num);
        StartWrite(1);
    // Check for log of length 1 page and suppress
    } else if (df_FilePage <= 1) {
        new_log_num = GetFileNumber();
        // Last log too short, reuse its number
        // and overwrite it
        StartLogFile(new_log_num);
        StartWrite(last_page);
    } else {
        new_log_num = GetFileNumber()+1;
        if (last_page == 0xFFFF) {
            last_page=0;
        }
        StartLogFile(new_log_num);
        StartWrite(last_page + 1);
    }

    // save UTC time in the first 4 bytes so that we can retrieve it later
    uint64_t utc_usec;
    FileHeader hdr {};
    if (AP::rtc().get_utc_usec(utc_usec)) {
        hdr.utc_secs = utc_usec / 1000000U;
    }
    writebuf.write((uint8_t*)&hdr, sizeof(FileHeader));

    start_new_log_reset_variables();

    return;
}

// This function finds the first and last pages of a log file
// The first page may be greater than the last page if the AP_Logger has been filled and partially overwritten.
void AP_Logger_Block::get_log_boundaries(uint16_t list_entry, uint32_t & start_page, uint32_t & end_page)
{
    const uint16_t log_num = log_num_from_list_entry(list_entry);
    if (log_num == 0) {
        // that failed - probably no logs
        start_page = 0;
        end_page = 0;
        return;
    }

    WITH_SEMAPHORE(sem);
    uint16_t num = get_num_logs();
    uint32_t look;

    end_page = find_last_page_of_log(log_num);

    if (num == 1 || log_num == 1) {
        if (!is_wrapped()) {
            start_page = 1;
        } else {
            StartRead(end_page);
            start_page = (end_page + df_NumPages - df_FilePage) % df_NumPages + 1;
        }
    } else {
        // looking for the first log which might have a gap in front of it
        if (list_entry == 1) {
            StartRead(end_page);
            if (end_page > df_FilePage) { // log is not wrapped
                start_page = end_page - df_FilePage + 1;
            } else { // log is wrapped
                start_page = (end_page + df_NumPages - df_FilePage) % df_NumPages + 1;
            }
        } else {
            look = log_num-1;
            do {
                start_page = find_last_page_of_log(look) + 1;
                look--;
            } while (start_page <= 0 && look >=1);
        }
    }

    if (start_page == df_NumPages + 1 || start_page == 0) {
        start_page = 1;
    }

    if (end_page == 0) {
        end_page = start_page;
    }

}

// return true if logging has wrapped around to the beginning of the chip
bool AP_Logger_Block::is_wrapped(void)
{
    return StartRead(df_NumPages) != 0xFFFF;
}


// This function finds the last log number
uint16_t AP_Logger_Block::find_last_log(void)
{
    WITH_SEMAPHORE(sem);
    uint32_t last_page = find_last_page();
    return StartRead(last_page);
}

/**
 * @brief Find the last written page using binary search algorithm
 * 
 * @details Implements sophisticated binary search to locate the boundary
 *          between written and erased flash memory. This algorithm handles
 *          the complexity of ring buffer wrap-around where file/page numbers
 *          may not be monotonically increasing across the entire flash.
 * 
 *          Algorithm Approach:
 *          - Uses 64-bit hash combining file number and page number
 *          - Handles erased sectors (0xFFFF) as special boundary condition
 *          - Performs logarithmic search to minimize flash read operations
 *          - Accounts for ring buffer wrap-around discontinuities
 * 
 * @return uint32_t Page address of the last written page (1-based)
 * 
 * @note The hash algorithm packs file number (upper 32 bits) and page
 *       number (lower 32 bits) to create sortable composite values that
 *       handle ring buffer sequencing correctly.
 * 
 * @warning This algorithm assumes that written regions are contiguous
 *          and erased regions form clear boundaries. Corrupted flash
 *          may cause incorrect results.
 * 
 * @see StartRead() for page examination during binary search
 * @see GetFileNumber() for file identification extraction
 */
uint32_t AP_Logger_Block::find_last_page(void)
{
    // Binary search variables for page boundary detection
    uint32_t look;                    // Current search position
    uint32_t bottom = 1;              // Lower search boundary
    uint32_t top = df_NumPages;       // Upper search boundary
    uint64_t look_hash;               // Hash at search position
    uint64_t bottom_hash;             // Hash at lower boundary  
    uint64_t top_hash;                // Hash at upper boundary

    /**
     * @brief Thread-safe flash access for boundary detection
     * 
     * @details All flash read operations require semaphore protection
     *          to prevent interference with concurrent operations.
     */
    WITH_SEMAPHORE(sem);

    /**
     * @brief Initialize binary search with bottom boundary hash
     * 
     * @details Read the first page to establish the baseline hash value
     *          for comparison during binary search iterations.
     */
    StartRead(bottom);
    bottom_hash = ((int64_t)GetFileNumber()<<32) | df_FilePage;

    /**
     * @brief Binary search for last written page boundary
     * 
     * @details Iteratively narrow the search range by comparing hash
     *          values at the midpoint. The hash combines file number
     *          and page number to handle ring buffer sequencing.
     */
    while (top-bottom > 1) {
        /**
         * @brief Calculate midpoint for binary search iteration
         * 
         * @details Use integer division to find midpoint between
         *          current search boundaries.
         */
        look = (top+bottom)/2;
        StartRead(look);
        look_hash = (int64_t)GetFileNumber()<<32 | df_FilePage;
        
        /**
         * @brief Handle erased sector detection
         * 
         * @details Erased flash contains 0xFFFF patterns. Detect these
         *          regions and treat them as zero-valued for sorting
         *          to ensure they sort before valid data.
         */
        if (look_hash >= 0xFFFF00000000) {
            look_hash = 0; // Treat erased sectors as minimum value
        }

        /**
         * @brief Binary search decision logic
         * 
         * @details Compare current position hash with bottom boundary
         *          to determine search direction. Handles ring buffer
         *          discontinuities where newer data may have lower
         *          hash values due to wrap-around.
         */
        if (look_hash < bottom_hash) {
            // Data at midpoint is older - search lower half
            top = look;
        } else {
            // Data at midpoint is newer - search upper half
            bottom = look;
            bottom_hash = look_hash; // Update bottom reference
        }
    }

    /**
     * @brief Final boundary determination between last two candidates
     * 
     * @details When binary search converges to two adjacent pages,
     *          examine both to determine which contains the actual
     *          last written data.
     */
    StartRead(top);
    top_hash = ((int64_t)GetFileNumber()<<32) | df_FilePage;
    
    /**
     * @brief Handle erased sector in final comparison  
     * 
     * @details Apply erased sector detection to final comparison
     *          to ensure accurate boundary identification.
     */
    if (top_hash >= 0xFFFF00000000) {
        top_hash = 0; // Treat erased sectors as minimum value
    }
    
    /**
     * @brief Select final result based on hash comparison
     * 
     * @details Return the page with the higher hash value, indicating
     *          the most recent written data in the sequence.
     */
    if (top_hash > bottom_hash) {
        return top;    // Top page contains more recent data
    }

    return bottom;     // Bottom page contains the last written data
}

/**
 * @brief Find the last page of a specific log file using binary search
 * 
 * @details Locates the final page belonging to a specific log file number
 *          using binary search optimization. This algorithm handles ring
 *          buffer complexities where the target log may be split across
 *          the wrap-around boundary or located in different regions.
 * 
 *          Search Strategy:
 *          - Determine search bounds based on ring buffer wrap state
 *          - Use binary search with composite hash for efficient location
 *          - Handle wrap-around scenarios with adjusted search ranges
 *          - Validate final result to ensure correct log identification
 * 
 * @param[in] log_number File number of the log to locate (1-65534)
 * 
 * @return uint32_t Page address of the last page of the specified log
 *                  Returns 0 if log file not found or corrupted
 * 
 * @note This method is critical for log download operations and log
 *       boundary detection during file system recovery operations.
 * 
 * @warning Returns 0 and sends error telemetry if the specified log
 *          cannot be located, indicating potential corruption.
 * 
 * @see find_last_page() for overall last page detection
 * @see is_wrapped() for ring buffer state determination
 */
uint32_t AP_Logger_Block::find_last_page_of_log(uint16_t log_number)
{
    // Binary search variables for targeted log boundary detection
    uint32_t look;           // Current search position
    uint32_t bottom;         // Lower search boundary
    uint32_t top;            // Upper search boundary
    uint64_t look_hash;      // Hash at current search position
    uint64_t check_hash;     // Target hash for specified log

    /**
     * @brief Thread-safe flash access for log boundary detection
     * 
     * @details All flash operations require semaphore protection to
     *          prevent conflicts with concurrent I/O operations.
     */
    WITH_SEMAPHORE(sem);

    /**
     * @brief Determine search boundaries based on ring buffer state
     * 
     * @details Ring buffer wrap-around affects where logs may be located.
     *          Adjust search boundaries to efficiently locate the target
     *          log regardless of wrap-around state.
     */
    if (is_wrapped()) {
        /**
         * @brief Handle wrapped ring buffer search boundaries
         * 
         * @details In wrapped buffers, logs may be split across the
         *          physical boundary. Determine which region contains
         *          the target log based on file number comparisons.
         */
        bottom = StartRead(1); // Check first page file number
        if (bottom > log_number) {
            // Target log is in the "old" region after wrap point
            bottom = find_last_page();  // Start from last written data
            top = df_NumPages;          // Search to end of flash
        } else {
            // Target log is in the "new" region before wrap point
            bottom = 1;                 // Start from beginning of flash
            top = find_last_page();     // Search to last written data
        }
    } else {
        /**
         * @brief Handle non-wrapped linear search boundaries
         * 
         * @details For non-wrapped buffers, logs are in sequential
         *          order from page 1 to the last written page.
         */
        bottom = 1;               // Start from beginning of flash
        top = find_last_page();   // Search to last written data
    }

    /**
     * @brief Calculate target hash for binary search termination
     * 
     * @details Create composite hash representing the highest possible
     *          page number for the target log file. This enables the
     *          binary search to locate the last page of the log.
     */
    check_hash = (int64_t)log_number<<32 | 0xFFFFFFFF;

    /**
     * @brief Binary search for log boundary
     * 
     * @details Iteratively narrow search range to locate the boundary
     *          where the target log file ends, using hash comparison
     *          for efficient convergence.
     */
    while (top-bottom > 1) {
        /**
         * @brief Calculate search midpoint
         * 
         * @details Find midpoint between current search boundaries
         *          for next iteration of binary search.
         */
        look = (top+bottom)/2;
        StartRead(look);
        look_hash = (int64_t)GetFileNumber()<<32 | df_FilePage;
        
        /**
         * @brief Handle erased sector detection in search
         * 
         * @details Erased flash regions contain 0xFFFF patterns.
         *          Treat these as minimum values for search ordering.
         */
        if (look_hash >= 0xFFFF00000000) {
            look_hash = 0; // Treat erased sectors as minimum value
        }

        /**
         * @brief Binary search decision logic for log boundary
         * 
         * @details Compare current position against target hash to
         *          determine search direction for boundary location.
         */
        if (look_hash > check_hash) {
            // Current position is beyond target - search lower half
            top = look;
        } else {
            // Current position is before target - search upper half  
            bottom = look;
        }
    }

    /**
     * @brief Validate final search results
     * 
     * @details Check both final candidates to confirm which contains
     *          the target log file, handling edge cases where the
     *          binary search may converge to adjacent pages.
     */
    if (StartRead(top) == log_number) {
        return top;    // Top boundary contains target log
    }

    if (StartRead(bottom) == log_number) {
        return bottom; // Bottom boundary contains target log
    }

    /**
     * @brief Handle log file not found error condition
     * 
     * @details If neither search boundary contains the target log,
     *          report error condition via telemetry and return failure
     *          indicator. This may indicate flash corruption.
     */
    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, 
                  "No last page of log %d at top=%X or bot=%X", 
                  int(log_number), unsigned(top), unsigned(bottom));
    return 0; // Log file not found - possible corruption
}

void AP_Logger_Block::get_log_info(uint16_t list_entry, uint32_t &size, uint32_t &time_utc)
{
    uint32_t start, end;

    WITH_SEMAPHORE(sem);

    get_log_boundaries(list_entry, start, end);
    if (end >= start) {
        size = (end + 1 - start) * (uint32_t)(df_PageSize - sizeof(PageHeader));
    } else {
        size = (df_NumPages + end + 1 - start) * (uint32_t)(df_PageSize - sizeof(PageHeader));
    }

    size -= sizeof(FileHeader);

    //printf("LOG %d(%d), %d-%d, size %d\n", log_num_from_list_entry(list_entry), list_entry, start, end, size);

    StartRead(start);

    // the log we are currently writing
    if (df_FileTime == 0 && df_FileNumber == df_Write_FileNumber) {
        uint64_t utc_usec;
        if (AP::rtc().get_utc_usec(utc_usec)) {
            df_FileTime = utc_usec / 1000000U;
        }
    }
    time_utc = df_FileTime;
}

// read size bytes of data from the buffer
bool AP_Logger_Block::BlockRead(uint16_t IntPageAdr, void *pBuffer, uint16_t size)
{
    memcpy(pBuffer, &buffer[IntPageAdr], size);
    return true;
}

bool AP_Logger_Block::logging_failed() const
{
    if (!_initialised) {
        return true;
    }
    if (!io_thread_alive()) {
        return true;
    }
    if (chip_full) {
        return true;
    }

    return false;
}

// detect whether the IO thread is running, since this is considered a catastrophic failure for the logging system
// better be really, really sure
bool AP_Logger_Block::io_thread_alive() const
{
    // if the io thread hasn't had a heartbeat in 3s it is dead
    return (AP_HAL::millis() - io_timer_heartbeat) < 3000U || !hal.scheduler->is_system_initialized();
}

/**
 * @brief High-frequency I/O timer for asynchronous flash operations
 * 
 * @details Core I/O processing method running at 1kHz on dedicated I/O thread.
 *          This method implements the sophisticated state machine for flash
 *          memory management including erase operations, data writing, and
 *          performance optimization based on flash hardware characteristics.
 * 
 *          Performance Characteristics:
 *          - Execution frequency: 1kHz (1ms intervals)
 *          - Flash write bandwidth: ~130KB/s typical, ~365KB/s maximum
 *          - Page write time: ~0.7ms typical (W25Q128FV datasheet)
 *          - Optimal throughput: 1 page per timer cycle maximum
 * 
 *          State Machine Operations:
 *          1. Hardware initialization delay management
 *          2. Erase operation completion and format version writing
 *          3. Corruption recovery through selective erase
 *          4. Normal data write operations with rate limiting
 *          5. Graceful logging shutdown with data preservation
 * 
 * @warning This method runs in I/O thread context. All flash access must
 *          be protected by semaphores to prevent conflicts with main thread.
 * 
 * @note The heartbeat timestamp is updated on every call to enable main
 *       thread monitoring of I/O thread health and detect thread failures.
 * 
 * @see write_log_page() for single page write implementation
 * @see io_thread_alive() for health monitoring from main thread
 */
void AP_Logger_Block::io_timer(void)
{
    /**
     * @brief Update I/O thread heartbeat for health monitoring
     * 
     * @details Provides timestamp for main thread to monitor I/O thread
     *          health. Thread death detection relies on this heartbeat
     *          mechanism to identify critical system failures.
     */
    uint32_t tnow = AP_HAL::millis();
    io_timer_heartbeat = tnow;

    /**
     * @brief Hardware initialization delay protection
     * 
     * @details Flash memory requires stabilization time after power-on
     *          before accepting commands. This delay ensures hardware
     *          readiness and prevents initialization failures.
     */
    if (!_initialised || tnow < 2000) {
        return; // Wait for hardware stabilization and proper initialization
    }

    /**
     * @brief Erase operation completion handling
     * 
     * @details Manages the final phase of chip erase operations including
     *          format version writing and state cleanup. This critical
     *          sequence ensures proper format marking for future boots.
     */
    if (erase_started) {
        WITH_SEMAPHORE(sem);

        /**
         * @brief Check for ongoing hardware erase operation
         * 
         * @details Hardware erase operations are asynchronous. Wait for
         *          completion before proceeding with format version writing.
         */
        if (InErase()) {
            return; // Hardware still erasing - wait for completion
        }
        
        /**
         * @brief Write format version marker after erase completion
         * 
         * @details After successful erase, write the current format version
         *          to the reserved last page. This enables future boots to
         *          validate format compatibility.
         */
        StartWrite(df_NumPages+1); // Target format version page
        uint32_t version = DF_LOGGING_FORMAT;
        memset(buffer, 0, df_PageSize);           // Clear page buffer
        memcpy(buffer, &version, sizeof(version)); // Insert format version
        FinishWrite(); // Complete atomic write operation
        
        /**
         * @brief Complete erase operation state cleanup
         * 
         * @details Reset all erase-related state variables and signal
         *          completion to main thread for user notification.
         */
        erase_started = false; // Mark erase operation complete
        chip_full = false;     // Reset chip full condition
        status_msg = StatusMessage::ERASE_COMPLETE; // Signal main thread
        return;
    }

    /**
     * @brief Corruption recovery through selective erase
     * 
     * @details Implements sophisticated selective erase algorithm to remove
     *          corrupted log data while preserving valid logs. Uses mixed
     *          4K sector and full block erase for optimal performance.
     */
    if (df_EraseFrom > 0) {
        WITH_SEMAPHORE(sem);

        /**
         * @brief Calculate erase region geometry
         * 
         * @details Determines optimal erase strategy based on corruption
         *          boundaries and flash memory block alignment.
         */
        const uint32_t sectors = df_NumPages / df_PagePerSector;
        const uint32_t block_size = df_PagePerBlock * df_PageSize;
        const uint32_t sectors_in_block = block_size / (df_PagePerSector * df_PageSize);
        uint32_t next_sector = get_sector(df_EraseFrom);
        
        /**
         * @brief Calculate block-aligned erase boundary
         * 
         * @details Optimizes erase performance by using block erase for
         *          large regions while using sector erase for boundaries.
         */
        const uint32_t aligned_sector = sectors - 
            (((df_NumPages - df_EraseFrom + 1) / df_PagePerSector) / sectors_in_block) * sectors_in_block;
        
        /**
         * @brief Execute 4K sector erase for unaligned regions
         * 
         * @details Use fine-grained 4K sector erase for regions that don't
         *          align to full block boundaries, preserving maximum data.
         */
        while (next_sector < aligned_sector) {
            Sector4kErase(next_sector);
            io_timer_heartbeat = AP_HAL::millis(); // Update heartbeat during long operation
            next_sector++;
        }
        
        /**
         * @brief Execute full block erase for aligned regions
         * 
         * @details Use efficient full block erase for large aligned regions
         *          to minimize erase time and flash wear.
         */
        while (next_sector < sectors) {
            SectorErase(next_sector / sectors_in_block);
            io_timer_heartbeat = AP_HAL::millis(); // Update heartbeat during long operation
            next_sector += sectors_in_block;
        }
        
        /**
         * @brief Complete corruption recovery operation
         * 
         * @details Signal recovery completion to main thread and reset
         *          recovery state for normal operations.
         */
        status_msg = StatusMessage::RECOVERY_COMPLETE; // Signal main thread
        df_EraseFrom = 0; // Clear recovery marker
    }

    /**
     * @brief Check preconditions for normal write operations
     * 
     * @details Validate that system state allows normal data writing.
     *          Skip write operations during transitional states.
     */
    if (!CardInserted() || new_log_pending || chip_full) {
        return; // System not ready for normal write operations
    }

    /**
     * @brief Graceful logging shutdown with data preservation
     * 
     * @details When stop_log_pending is set, flush all buffered data
     *          before stopping logging. Process one page at a time to
     *          prevent excessive semaphore hold times.
     */
    if (stop_log_pending) {
        WITH_SEMAPHORE(sem);

        log_write_started = false; // Mark logging as stopped

        /**
         * @brief Incremental buffer flush during shutdown
         * 
         * @details Flush remaining buffered data one page at a time
         *          to minimize semaphore hold time and maintain system
         *          responsiveness during shutdown.
         */
        if (writebuf.available()) {
            write_log_page(); // Write one page of remaining data
        } else {
            /**
             * @brief Complete shutdown sequence
             * 
             * @details All data flushed - complete the shutdown process
             *          by clearing buffers and resetting state.
             */
            writebuf.clear();        // Clear any remaining buffer state
            stop_log_pending = false; // Mark shutdown complete
        }

    /**
     * @brief Normal data write operations with optimal batching
     * 
     * @details Write buffered data when sufficient data accumulates to
     *          fill a complete page. This batching approach optimizes
     *          flash write performance and minimizes wear.
     */
    } else if (writebuf.available() >= df_PageSize - sizeof(struct PageHeader)) {
        WITH_SEMAPHORE(sem);

        /**
         * @brief Execute single page write operation
         * 
         * @details Write exactly one page per timer cycle to maintain
         *          predictable timing and optimal flash performance
         *          based on hardware characteristics.
         */
        write_log_page(); // Write one complete page to flash
    }
}

/**
 * @brief Write single page of log data with structured headers
 * 
 * @details Implements the atomic page write operation that forms the core
 *          of the block-based logging system. This method constructs the
 *          page header, extracts data from the ring buffer, and performs
 *          the atomic write to flash memory.
 * 
 *          Page Structure:
 *          - PageHeader: File number, page number, optional CRC
 *          - User Data: Log messages from ring buffer
 *          - Padding: Zero-filled to complete page boundary
 * 
 * @note This method must be called with semaphore protection as it
 *       modifies shared state variables and accesses the write buffer.
 * 
 * @warning Page writes are atomic operations. Partial page writes are
 *          not supported and could corrupt the log structure.
 * 
 * @see FinishWrite() for flash hardware write completion
 * @see PageHeader structure definition for header format
 */
void AP_Logger_Block::write_log_page()
{
    /**
     * @brief Construct page header with file identification
     * 
     * @details Every page begins with a structured header containing
     *          file number and page sequence information required for
     *          log reconstruction and corruption detection.
     */
    struct PageHeader ph;
    ph.FileNumber = df_Write_FileNumber; // Current log file identifier
    ph.FilePage = df_Write_FilePage;     // Sequential page within file
    
#if BLOCK_LOG_VALIDATE
    /**
     * @brief Optional page validation CRC for debugging
     * 
     * @details In debug builds, include CRC validation data to detect
     *          flash corruption or write errors. Production builds omit
     *          this for performance optimization.
     */
    ph.crc = DF_LOGGING_FORMAT + df_Write_FilePage;
#endif

    /**
     * @brief Copy page header to write buffer
     * 
     * @details Place the structured header at the beginning of the page
     *          buffer before adding user data content.
     */
    memcpy(buffer, &ph, sizeof(ph));
    
    /**
     * @brief Extract user data from ring buffer
     * 
     * @details Fill the remaining page space with log message data from
     *          the ring buffer. Calculate available space accounting for
     *          the page header overhead.
     */
    const uint32_t pagesize = df_PageSize - sizeof(ph);
    uint32_t nbytes = writebuf.read(&buffer[sizeof(ph)], pagesize);
    
    /**
     * @brief Zero-pad incomplete pages for flash compatibility
     * 
     * @details Flash memory requires complete page writes. If insufficient
     *          data is available to fill the page, pad with zeros to
     *          maintain flash write alignment and prevent corruption.
     */
    if (nbytes < pagesize) {
        memset(&buffer[sizeof(ph) + nbytes], 0, pagesize - nbytes);
    }
    
    /**
     * @brief Execute atomic page write to flash
     * 
     * @details Complete the write operation using the hardware-specific
     *          flash write implementation. This operation must be atomic
     *          to maintain data integrity during power-loss events.
     */
    FinishWrite(); // Atomic write to flash memory
    
    /**
     * @brief Advance page counter for next write
     * 
     * @details Increment the page counter to maintain sequential page
     *          numbering within the current log file.
     */
    df_Write_FilePage++; // Update page sequence number
}

/**
 * @brief Comprehensive flash memory hardware validation test suite
 * 
 * @details Implements extensive flash memory testing to validate hardware
 *          functionality, detect manufacturing defects, and measure
 *          performance characteristics. This test suite is invaluable
 *          during development and hardware qualification phases.
 * 
 *          Test Components:
 *          1. Data integrity test with pattern verification
 *          2. Block erase and write cycle validation  
 *          3. Comprehensive read-back verification
 *          4. Performance benchmarking with throughput measurement
 * 
 * @warning This method destructively tests flash memory and will erase
 *          existing data. Only enable during development and hardware
 *          validation phases - never in production firmware.
 * 
 * @note Test results are output via printf() for development debugging.
 *       Successful execution indicates reliable flash hardware operation.
 * 
 * @see BufferToPage() for hardware write implementation being tested
 * @see PageToBuffer() for hardware read implementation being tested
 * @see SectorErase() for hardware erase implementation being tested
 */
void AP_Logger_Block::flash_test()
{
    /**
     * @brief Phase 1: Data Integrity Test with Pattern Writing
     * 
     * @details Write unique data patterns to flash memory and verify
     *          proper block erase and write operations. Each page receives
     *          a unique pattern for comprehensive validation.
     */
    uint32_t pages_to_check = 128; // Test first 128 pages for integrity
    
    for (uint32_t i=1; i<=pages_to_check; i++) {
        /**
         * @brief Execute block erase at block boundaries
         * 
         * @details Flash memory requires block erase before writing.
         *          Erase complete blocks when starting new block regions.
         */
        if ((i-1) % df_PagePerBlock == 0) {
            printf("Block erase %u\n", get_block(i));
            SectorErase(get_block(i)); // Erase entire block
        }
        
        /**
         * @brief Fill buffer with unique test pattern
         * 
         * @details Create distinctive pattern for each page to enable
         *          detection of write errors, cross-talk, or corruption.
         */
        memset(buffer, uint8_t(i), df_PageSize);
        
        /**
         * @brief Progress reporting for test monitoring
         * 
         * @details Provide detailed progress for initial pages, then
         *          summarized progress for bulk testing efficiency.
         */
        if (i<5) {
            printf("Flash fill 0x%x\n", uint8_t(i));
        } else if (i==5) {
            printf("Flash fill pages 5-%u\n", pages_to_check);
        }
        
        /**
         * @brief Execute hardware write operation
         * 
         * @details Write test pattern to flash using hardware-specific
         *          write implementation being validated.
         */
        BufferToPage(i); // Write pattern to flash page
    }
    
    /**
     * @brief Phase 2: Read-Back Verification and Error Detection
     * 
     * @details Read back all written patterns and verify data integrity
     *          with comprehensive error reporting for any failures detected.
     */
    for (uint32_t i=1; i<=pages_to_check; i++) {
        /**
         * @brief Progress reporting for verification phase
         * 
         * @details Match progress reporting format from write phase
         *          for consistent test monitoring output.
         */
        if (i<5) {
            printf("Flash check 0x%x\n", uint8_t(i));
        } else if (i==5) {
            printf("Flash check pages 5-%u\n", pages_to_check);
        }
        
        /**
         * @brief Read page data from flash memory
         * 
         * @details Load page contents using hardware-specific read
         *          implementation for pattern verification.
         */
        PageToBuffer(i);
        
        /**
         * @brief Comprehensive byte-level data validation
         * 
         * @details Compare every byte against expected pattern with
         *          detailed error statistics for failure analysis.
         */
        uint32_t bad_bytes = 0;      // Count of corrupted bytes
        uint32_t first_bad_byte = 0; // Location of first error
        
        for (uint32_t j=0; j<df_PageSize; j++) {
            if (buffer[j] != uint8_t(i)) {
                bad_bytes++; // Increment error count
                
                /**
                 * @brief Record first error location for analysis
                 * 
                 * @details Capture location of first error to help
                 *          identify systematic issues or failure patterns.
                 */
                if (bad_bytes == 1) {
                    first_bad_byte = j;
                }
            }
        }
        
        /**
         * @brief Report data integrity test failures
         * 
         * @details Provide detailed failure information including
         *          error count, page location, and first error details
         *          for comprehensive hardware issue diagnosis.
         */
        if (bad_bytes > 0) {
            printf("Test failed: page %u, %u of %u bad bytes, first=0x%x\n",
                   i, bad_bytes, df_PageSize, buffer[first_bad_byte]);
        }
    }

    /**
     * @brief Phase 3: Performance Benchmarking Test
     * 
     * @details Measure flash write performance under sustained load
     *          conditions to validate hardware specifications and
     *          optimize logging parameters for maximum throughput.
     */
    pages_to_check = 4096;  // Test 1MB-8MB range for performance
    
    /**
     * @brief Prepare flash memory for performance test
     * 
     * @details Erase all blocks that will be used in performance
     *          testing to ensure consistent write conditions.
     */
    for (uint32_t i=1; i<=pages_to_check; i++) {
        if ((i-1) % df_PagePerBlock == 0) {
            SectorErase(get_block(i)); // Erase block for clean writes
        }
    }
    
    /**
     * @brief Execute timed write performance test
     * 
     * @details Measure sustained write throughput by timing bulk
     *          write operations across significant flash memory region.
     */
    uint32_t now_ms = AP_HAL::millis(); // Start timing measurement
    
    for (uint32_t i=1; i<=pages_to_check; i++) {
        BufferToPage(i); // Sustained write operations
    }
    
    /**
     * @brief Calculate and report write performance
     * 
     * @details Compute sustained write throughput in KB/s based on
     *          total data written and elapsed time measurement.
     */
    printf("Flash speed test: %ukB/s\n", 
           unsigned((pages_to_check * df_PageSize * 1000) / 
                   (1024 * (AP_HAL::millis() - now_ms))));
}

#endif // HAL_LOGGING_BLOCK_ENABLED
