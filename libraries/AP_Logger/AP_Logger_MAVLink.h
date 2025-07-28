/**
 * @file AP_Logger_MAVLink.h
 * @brief MAVLink streaming backend for ArduPilot high-rate data logging system
 * 
 * @details This file implements the MAVLink streaming backend for the AP_Logger system,
 *          providing real-time log data transmission to ground control stations and
 *          companion computers. The backend implements flow control, acknowledgment
 *          handling, and retry mechanisms to ensure reliable data delivery over
 *          potentially unreliable network connections.
 * 
 * @author ArduPilot Team
 * @version 1.0
 * @date 2024
 * 
 * @warning Network reliability: MAVLink streaming depends on network stability.
 *          Poor network conditions may result in data loss or increased latency.
 * @warning Real-time performance: High logging rates may impact flight control
 *          loop timing on resource-constrained hardware platforms.
 */
#pragma once

#include "AP_Logger_Backend.h"

#if HAL_LOGGING_MAVLINK_ENABLED

#include <AP_HAL/Semaphores.h>

/** @brief Disable interrupt handling during critical MAVLink operations */
#define DF_MAVLINK_DISABLE_INTERRUPTS 0

/**
 * @brief MAVLink streaming backend for high-rate flight data logging
 * 
 * @details The AP_Logger_MAVLink class implements real-time streaming of flight
 *          data logs over MAVLink protocol to ground control stations and companion
 *          computers. It provides reliable data delivery through acknowledgment-based
 *          flow control, automatic retry mechanisms, and comprehensive buffer management.
 * 
 *          Key features:
 *          - Real-time log data streaming via MAVLink REMOTE_LOG_DATA_BLOCK messages
 *          - Acknowledgment-based flow control with configurable timeouts
 *          - Automatic retry mechanism for lost packets with exponential backoff
 *          - Multi-queue buffer management (free, pending, sent, retry queues)
 *          - Thread-safe operations using HAL semaphores
 *          - Comprehensive statistics collection and reporting
 *          - Configurable transmission rates to balance throughput and system load
 * 
 * @note This backend operates in "streaming mode" - data is transmitted in real-time
 *       as it's generated, rather than stored for later retrieval.
 * 
 * @warning Thread safety: All public methods must be called with appropriate
 *          synchronization to prevent data corruption during concurrent access.
 * @warning Network dependency: Requires stable MAVLink connection. Poor network
 *          conditions will impact data delivery reliability and system performance.
 * @warning Resource impact: High-rate streaming may consume significant CPU and
 *          network bandwidth, potentially affecting flight control performance.
 */
class AP_Logger_MAVLink : public AP_Logger_Backend
{
public:
    /**
     * @brief Construct MAVLink streaming logger backend
     * 
     * @details Initializes the MAVLink streaming backend with buffer management,
     *          queue systems, and communication parameters. Sets up internal
     *          data structures for reliable packet transmission and acknowledgment
     *          handling.
     * 
     * @param[in] front Reference to the main AP_Logger frontend instance
     * @param[in] writer Pointer to DFLogStart message writer for log initialization
     * 
     * @note Constructor performs basic initialization only. Call Init() method
     *       to complete backend initialization and begin streaming capability.
     * @note Memory allocation for buffers occurs during construction and cannot
     *       be changed during runtime.
     */
    AP_Logger_MAVLink(class AP_Logger &front, LoggerMessageWriter_DFLogStart *writer);

    /**
     * @brief Factory method to create MAVLink backend instance
     * 
     * @details Creates and returns a new AP_Logger_MAVLink backend instance.
     *          Used by the AP_Logger frontend during backend discovery and
     *          initialization process.
     * 
     * @param[in] front Reference to the main AP_Logger frontend
     * @param[in] ls Pointer to DFLogStart message writer
     * 
     * @return Pointer to new AP_Logger_MAVLink instance, or nullptr on allocation failure
     * 
     * @note Uses NEW_NOTHROW for safe allocation on memory-constrained systems
     * @note Backend registration and initialization handled by frontend after creation
     */
    static AP_Logger_Backend  *probe(AP_Logger &front,
                                     LoggerMessageWriter_DFLogStart *ls) {
        return NEW_NOTHROW AP_Logger_MAVLink(front, ls);
    }

    /**
     * @brief Initialize MAVLink streaming backend
     * 
     * @details Completes backend initialization by setting up buffer queues,
     *          initializing statistics tracking, and preparing for client
     *          connections. Must be called before any logging operations.
     * 
     * @note Called automatically by AP_Logger frontend during system startup
     * @note Thread-safe initialization - uses internal semaphore protection
     * @warning Must be called on main thread during system initialization
     */
    void Init() override;

    /**
     * @brief Check if logging has been started and client is connected
     * 
     * @details Returns true when a MAVLink client has connected and requested
     *          log streaming. Until a client connects, all log data is discarded
     *          to prevent buffer overflow and memory exhaustion.
     * 
     * @return true if client connected and logging active, false otherwise
     * 
     * @note This differs from other backends - logging only starts when client requests it
     * @note Used by vehicle code to determine whether to generate log messages
     */
    bool logging_started() const override { return _initialised; }

    /**
     * @brief Stop log streaming and disconnect client
     * 
     * @details Stops all log streaming operations, frees pending buffers,
     *          and disconnects the current client. Can be restarted when
     *          a new client connects and requests streaming.
     * 
     * @note Thread-safe operation using internal semaphore
     * @note Does not prevent immediate restart if client reconnects
     * @warning All pending log data will be lost when stopping
     */
    void stop_logging() override;

    /**
     * @brief Write prioritized data block to MAVLink streaming buffer
     * 
     * @details Core write method that accepts log data and queues it for
     *          transmission to connected MAVLink clients. Implements priority
     *          handling where critical messages receive preferential treatment
     *          during buffer management and transmission scheduling.
     * 
     * @param[in] pBuffer Pointer to data buffer to be transmitted
     * @param[in] size Size of data buffer in bytes (max 200 bytes per MAVLink packet)
     * @param[in] is_critical Priority flag - critical data gets preferential handling
     * 
     * @return true if data successfully queued for transmission, false on error
     * 
     * @note Thread-safe operation using internal semaphore protection
     * @note Data is copied to internal buffers - caller can reuse source buffer immediately
     * @note Critical data bypasses normal flow control limits during buffer exhaustion
     * 
     * @warning Buffer overflow: If transmission rate exceeds network capacity,
     *          non-critical data may be dropped to prevent memory exhaustion.
     * @warning Real-time impact: High-rate writes may impact system performance
     *          on resource-constrained platforms.
     */
    bool _WritePrioritisedBlock(const void *pBuffer, uint16_t size,
                               bool is_critical) override;

    /**
     * @brief Check if storage medium is available (always true for MAVLink)
     * 
     * @return true - MAVLink backend is always considered "inserted"
     * 
     * @note MAVLink backend doesn't require physical storage media
     * @note Used by frontend to determine backend availability
     */
    bool CardInserted(void) const override { return true; }

    /**
     * @brief Erase all stored logs (no-op for streaming backend)
     * 
     * @details MAVLink backend streams data in real-time without persistent
     *          storage, so erase operations are not applicable and safely ignored.
     * 
     * @note Required override from base class but performs no operation
     * @note Streaming backends don't maintain historical log storage
     */
    void EraseAll() override {}

    /**
     * @brief Prepare backend for vehicle arming (no-op for MAVLink)
     * 
     * @note MAVLink backend doesn't require special arming preparation
     * @note Streaming continues regardless of vehicle arm/disarm state
     */
    void PrepForArming() override {}

    /**
     * @brief Find most recent log number (not applicable for streaming)
     * 
     * @return 0 - streaming backend doesn't maintain historical log records
     * 
     * @note MAVLink backend streams data in real-time without log numbering
     * @note Historical log retrieval not supported by streaming backends
     */
    uint16_t find_last_log(void) override { return 0; }

    /**
     * @brief Get log boundaries (not applicable for streaming backend)
     * 
     * @param[in] log_num Log number (ignored)
     * @param[out] start_page Start page (unused)
     * @param[out] end_page End page (unused)
     * 
     * @note Streaming backend doesn't support historical log retrieval
     * @note Parameters left unchanged as operation is not supported
     */
    void get_log_boundaries(uint16_t log_num, uint32_t & start_page, uint32_t & end_page) override {}

    /**
     * @brief Get log information (not applicable for streaming backend)
     * 
     * @param[in] log_num Log number (ignored)
     * @param[out] size Log size (unused)
     * @param[out] time_utc Log timestamp (unused)
     * 
     * @note Streaming backend doesn't maintain historical log metadata
     * @note Parameters left unchanged as operation is not supported
     */
    void get_log_info(uint16_t log_num, uint32_t &size, uint32_t &time_utc) override {}

    /**
     * @brief Retrieve historical log data (not supported by streaming backend)
     * 
     * @param[in] log_num Log number (ignored)
     * @param[in] page Page number (ignored)
     * @param[in] offset Byte offset (ignored)
     * @param[in] len Data length requested (ignored)
     * @param[out] data Output buffer (unused)
     * 
     * @return 0 - no data available from streaming backend
     * 
     * @note MAVLink backend streams data in real-time only
     * @note Historical log retrieval requires file-based backends
     */
    int16_t get_log_data(uint16_t log_num, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) override { return 0; }

    /**
     * @brief End log transfer session (no-op for streaming backend)
     * 
     * @note Streaming backend maintains continuous connection
     * @note No explicit transfer session management required
     */
    void end_log_transfer() override { };

    /**
     * @brief Get number of available logs (always 0 for streaming)
     * 
     * @return 0 - streaming backend doesn't maintain historical logs
     * 
     * @note Real-time streaming backend doesn't store historical data
     * @note Use file-based backends for log storage and retrieval
     */
    uint16_t get_num_logs(void) override { return 0; }

    /**
     * @brief Handle MAVLink remote log block status messages from clients
     * 
     * @details Processes acknowledgment and status messages from MAVLink clients
     *          to implement flow control and retry mechanisms. Handles packet
     *          acknowledgments, retry requests, and error recovery.
     * 
     * @param[in] link Reference to GCS MAVLink connection
     * @param[in] msg MAVLink message containing status information
     * 
     * @note Called by MAVLink message routing system when status messages received
     * @note Implements acknowledgment-based flow control for reliable delivery
     * @note Thread-safe operation using internal semaphore protection
     * 
     * @warning Protocol compliance: Clients must send proper acknowledgments
     *          or data transmission will stall due to flow control limits.
     */
    void remote_log_block_status_msg(const GCS_MAVLINK &link, const mavlink_message_t& msg) override;

    /**
     * @brief Handle vehicle disarm event (no-op for MAVLink backend)
     * 
     * @note MAVLink streaming continues regardless of arm/disarm state
     * @note Vehicle state changes don't affect streaming operations
     */
    void vehicle_was_disarmed() override {}

protected:

    /**
     * @brief Push queued log blocks to MAVLink clients
     * 
     * @details Core transmission method that processes pending log blocks from
     *          internal queues and transmits them via MAVLink REMOTE_LOG_DATA_BLOCK
     *          messages. Implements rate limiting to prevent overwhelming the
     *          network or consuming excessive CPU resources.
     * 
     * @note Called periodically by the scheduler system (typically at 10Hz)
     * @note Processes at most _max_blocks_per_send_blocks per call for load balancing
     * @note Handles retry queue processing and timeout management
     * @note Thread-safe operation using internal semaphore protection
     * 
     * @warning Rate limiting: Transmission rate is limited to prevent system
     *          overload. High logging rates may exceed transmission capacity.
     */
    void push_log_blocks() override;

    /**
     * @brief Check if write operations are functioning correctly
     * 
     * @details Evaluates the health of the MAVLink streaming system by checking
     *          queue states, connection status, and acknowledgment reception.
     *          Used by the frontend to determine overall logging system health.
     * 
     * @return true if writes are operating normally, false if problems detected
     * 
     * @note Considers connection state, queue overflow, and acknowledgment timeouts
     * @note Used for system health monitoring and failsafe decisions
     * @note Thread-safe operation - uses atomic state checks where possible
     */
    bool WritesOK() const override;

private:

    /**
     * @brief Data structure for individual log data blocks
     * 
     * @details Each dm_block represents a single MAVLink REMOTE_LOG_DATA_BLOCK
     *          message containing up to 200 bytes of log data. Blocks are managed
     *          in linked lists forming various queues (free, pending, sent, retry).
     * 
     * @note Block size constrained by MAVLink message field length limits
     * @note Sequence numbers provide ordering and acknowledgment tracking
     * @note Timestamp tracking enables timeout detection and retry logic
     */
    struct dm_block {
        uint32_t seqno;                                                 ///< Unique sequence number for acknowledgment tracking
        uint8_t buf[MAVLINK_MSG_REMOTE_LOG_DATA_BLOCK_FIELD_DATA_LEN]; ///< Log data payload (200 bytes max)
        uint32_t last_sent;                                            ///< Timestamp of last transmission attempt (milliseconds)
        struct dm_block *next;                                         ///< Pointer to next block in linked list
    };

    /**
     * @brief Transmit a single log block via MAVLink
     * 
     * @details Sends a dm_block structure as a MAVLink REMOTE_LOG_DATA_BLOCK
     *          message to the connected client. Updates transmission timestamps
     *          and manages retry counters for flow control.
     * 
     * @param[in,out] block Reference to block to be transmitted
     * 
     * @return true if message sent successfully, false on transmission error
     * 
     * @note Updates block.last_sent timestamp for timeout tracking
     * @note May fail if MAVLink connection is unavailable or buffer full
     * @warning Network dependency: Failure indicates network connectivity issues
     */
    bool send_log_block(struct dm_block &block);

    /**
     * @brief Process acknowledgment message from MAVLink client
     * 
     * @details Handles REMOTE_LOG_BLOCK_STATUS messages containing acknowledgments
     *          for successfully received blocks. Moves acknowledged blocks from
     *          sent queue back to free queue and updates flow control state.
     * 
     * @param[in] link MAVLink connection that sent the acknowledgment
     * @param[in] msg MAVLink message containing acknowledgment data
     * @param[in] seqno Sequence number being acknowledged
     * 
     * @note Thread-safe operation using internal semaphore
     * @note Invalid sequence numbers are logged but ignored
     * @warning Protocol compliance: Malformed acks may disrupt flow control
     */
    void handle_ack(const GCS_MAVLINK &link, const mavlink_message_t &msg, uint32_t seqno);

    /**
     * @brief Handle retry request for specific block number
     * 
     * @details Processes retry requests from clients by moving the specified
     *          block from sent queue to retry queue for retransmission.
     *          Implements selective retry mechanism for lost packets.
     * 
     * @param[in] block_num Sequence number of block to retry
     * 
     * @note Block must exist in sent queue to be retried
     * @note Invalid block numbers are logged and ignored
     * @warning Excessive retries may indicate network reliability issues
     */
    void handle_retry(uint32_t block_num);

    /**
     * @brief Process retry queue and handle timeout-based retransmissions
     * 
     * @details Scans sent queue for blocks that have exceeded timeout thresholds
     *          and moves them to retry queue. Implements timeout-based automatic
     *          retry mechanism to handle lost acknowledgments.
     * 
     * @param[in] now Current system time in milliseconds
     * 
     * @note Called periodically by scheduler (typically 10Hz)
     * @note Timeout values configurable based on network characteristics
     * @note Statistics tracking for retry analysis and tuning
     * @warning High retry rates indicate network reliability problems
     */
    void do_resends(uint32_t now);

    /**
     * @brief Free all allocated blocks and reset queue system
     * 
     * @details Emergency cleanup function that returns all blocks from all
     *          queues to the free stack. Used during shutdown, error recovery,
     *          and client disconnection.
     * 
     * @note Thread-safe operation using internal semaphore
     * @note All pending log data will be lost
     * @warning Data loss: Pending and sent blocks are discarded without delivery
     */
    void free_all_blocks();

    /**
     * @brief Queue data structure for managing dm_block linked lists
     * 
     * @details Implements FIFO (First-In-First-Out) queue behavior using
     *          linked list of dm_block structures. Provides efficient
     *          insertion at tail and removal from head operations.
     * 
     * @note Queue maintains pointers to oldest (head) and youngest (tail) blocks
     * @note sent_count tracks total number of blocks that have passed through
     * @note Empty queue indicated by oldest == nullptr
     */
    struct dm_block_queue {
        uint32_t sent_count;        ///< Total count of blocks processed through this queue
        struct dm_block *oldest;    ///< Head of queue - next block to be processed
        struct dm_block *youngest;  ///< Tail of queue - most recently added block
    };
    typedef struct dm_block_queue dm_block_queue_t;

    /**
     * @brief Add block to tail of specified queue
     * 
     * @details Thread-safe operation to append a block to the end of the
     *          specified queue. Updates queue pointers and maintains
     *          proper linked list structure.
     * 
     * @param[in,out] queue Reference to queue for block insertion
     * @param[in] block Pointer to block to be added
     * 
     * @note Caller must ensure block is not already in any queue
     * @note Thread safety provided by caller's semaphore management
     */
    void enqueue_block(dm_block_queue_t &queue, struct dm_block *block);

    /**
     * @brief Check if specific block exists in queue
     * 
     * @details Linear search through queue to determine if specified
     *          block is currently queued. Used for debugging and
     *          consistency checking.
     * 
     * @param[in] queue Queue to search
     * @param[in] block Block to search for
     * 
     * @return true if block found in queue, false otherwise
     * 
     * @note O(n) operation - use sparingly for performance reasons
     * @note Primarily used for debugging and validation
     */
    bool queue_has_block(dm_block_queue_t &queue, struct dm_block *block);

    /**
     * @brief Remove and return block with specific sequence number
     * 
     * @details Searches queue for block with matching sequence number,
     *          removes it from the queue, and returns pointer to the block.
     *          Used for processing acknowledgments and retry requests.
     * 
     * @param[in,out] queue Queue to search and modify
     * @param[in] seqno Sequence number to locate
     * 
     * @return Pointer to removed block, or nullptr if not found
     * 
     * @note O(n) operation with queue restructuring
     * @note Caller responsible for proper handling of returned block
     */
    struct dm_block *dequeue_seqno(dm_block_queue_t &queue, uint32_t seqno);

    /**
     * @brief Free block with specific sequence number from queue
     * 
     * @details Locates block with matching sequence number, removes it
     *          from the queue, and returns it to the free stack.
     *          Convenience function combining dequeue and free operations.
     * 
     * @param[in] seqno Sequence number to locate and free
     * @param[in,out] queue Queue to search and modify
     * 
     * @return true if block found and freed, false if not found
     * 
     * @note Thread-safe operation using internal semaphore
     * @note Used primarily for acknowledgment processing
     */
    bool free_seqno_from_queue(uint32_t seqno, dm_block_queue_t &queue);

    /**
     * @brief Transmit all blocks from specified queue
     * 
     * @details Iterates through queue and attempts to transmit each block
     *          via MAVLink. Respects rate limiting constraints to prevent
     *          system overload. Used for processing retry and pending queues.
     * 
     * @param[in,out] queue Queue containing blocks to transmit
     * 
     * @return true if all blocks sent successfully, false if rate limited or errors
     * 
     * @note Rate limiting may prevent all blocks from being sent in single call
     * @note Failed transmissions leave blocks in queue for next attempt
     * @warning Network dependency: Transmission failures indicate connectivity issues
     */
    bool send_log_blocks_from_queue(dm_block_queue_t &queue);

    /**
     * @brief Count blocks in free stack
     * 
     * @details Traverses the free stack linked list to count available
     *          blocks. Used for buffer management and statistics reporting.
     * 
     * @param[in] stack Pointer to head of free stack
     * 
     * @return Number of free blocks available
     * 
     * @note O(n) operation - cached results where possible
     * @note Used for memory management and performance monitoring
     */
    uint8_t stack_size(struct dm_block *stack);

    /**
     * @brief Count blocks in specified queue
     * 
     * @details Traverses queue linked list to count contained blocks.
     *          Used for statistics reporting and queue health monitoring.
     * 
     * @param[in] queue Queue to count
     * 
     * @return Number of blocks in queue
     * 
     * @note O(n) operation - use cached values for frequent access
     * @note Used for performance monitoring and debugging
     */
    uint8_t queue_size(dm_block_queue_t queue);
    
    /**
     * @brief Multi-Queue Buffer Management System
     * 
     * @details The MAVLink backend uses a four-queue system to manage log data
     *          blocks through their lifecycle from creation to acknowledgment:
     * 
     *          Flow: FREE → PENDING → SENT → ACK'd → FREE
     *                        ↓         ↓
     *                      DROP    RETRY ← TIMEOUT
     * 
     * @note Thread safety ensured by semaphore protection around all queue operations
     * @note Buffer pool size fixed at compile time - no dynamic allocation
     */
    struct dm_block *_blocks_free;     ///< Stack of available blocks for new log data
    dm_block_queue_t _blocks_sent;     ///< Queue of blocks transmitted, awaiting acknowledgment
    dm_block_queue_t _blocks_pending;  ///< Queue of blocks ready for transmission
    dm_block_queue_t _blocks_retry;    ///< Queue of blocks requiring retransmission

    /**
     * @brief Comprehensive statistics collection for MAVLink streaming performance
     * 
     * @details Tracks detailed performance metrics for the MAVLink streaming
     *          system including retry rates, queue utilization, and buffer
     *          management efficiency. Statistics are collected periodically
     *          and logged for analysis and system tuning.
     * 
     * @note Statistics reset after each logging cycle for periodic reporting
     * @note Used for performance analysis, network tuning, and debugging
     * @note All counters use appropriate data types to prevent overflow
     */
    struct _stats {
        /**
         * @brief Retry and Error Tracking
         */
        uint32_t resends;              ///< Total number of block retransmissions during collection period
        uint8_t collection_count;      ///< Number of statistics collection cycles completed

        /**
         * @brief Free Queue Statistics
         * @details Tracks availability of free blocks for new log data
         */
        uint16_t state_free;           ///< Cumulative free block count across collection period
        uint8_t state_free_min;        ///< Minimum free blocks observed during period
        uint8_t state_free_max;        ///< Maximum free blocks observed during period

        /**
         * @brief Pending Queue Statistics  
         * @details Monitors blocks waiting for transmission
         */
        uint16_t state_pending;        ///< Cumulative pending block count across collection period
        uint8_t state_pending_min;     ///< Minimum pending blocks observed during period
        uint8_t state_pending_max;     ///< Maximum pending blocks observed during period

        /**
         * @brief Retry Queue Statistics
         * @details Tracks blocks requiring retransmission due to timeouts or explicit requests
         */
        uint16_t state_retry;          ///< Cumulative retry block count across collection period
        uint8_t state_retry_min;       ///< Minimum retry blocks observed during period
        uint8_t state_retry_max;       ///< Maximum retry blocks observed during period

        /**
         * @brief Sent Queue Statistics
         * @details Monitors blocks transmitted but not yet acknowledged
         */
        uint16_t state_sent;           ///< Cumulative sent block count across collection period
        uint8_t state_sent_min;        ///< Minimum sent blocks observed during period
        uint8_t state_sent_max;        ///< Maximum sent blocks observed during period
    } stats;

    /**
     * @brief Check if logging capability is enabled (always true for MAVLink)
     * 
     * @details Used by system status reporting to indicate backend availability.
     *          MAVLink backend is always considered enabled when compiled in.
     * 
     * @return true - MAVLink logging always available when HAL_LOGGING_MAVLINK_ENABLED
     * 
     * @note Part of system health monitoring framework
     * @note Used in telemetry status messages to ground control stations
     */
    bool logging_enabled() const override { return true; }

    /**
     * @brief Check if logging operations are currently failing
     * 
     * @details Evaluates overall health of MAVLink streaming operations
     *          by checking connection status, acknowledgment reception,
     *          and queue overflow conditions.
     * 
     * @return true if logging failures detected, false if operating normally
     * 
     * @note Used for system health monitoring and failsafe decisions
     * @note Considers network connectivity, client responsiveness, and buffer states
     * @warning Persistent failures may indicate network or client problems
     */
    bool logging_failed() const override;

    /**
     * @brief Connection Management and Client Identification
     */
    const GCS_MAVLINK *_link;          ///< Pointer to active MAVLink connection for log streaming
    uint8_t _target_system_id;         ///< MAVLink system ID of connected client
    uint8_t _target_component_id;      ///< MAVLink component ID of connected client

    /**
     * @brief Transmission Rate Limiting Configuration
     * 
     * @details Controls maximum number of blocks transmitted per scheduler cycle
     *          to balance throughput with system load. Critical for preventing
     *          excessive CPU usage and maintaining real-time performance.
     * 
     *          Example calculation for ArduPlane at 50Hz scheduler rate:
     *          - _max_blocks_per_send_blocks = 2
     *          - Maximum throughput = 2 × 50Hz × 200 bytes = 20KB/second
     * 
     * @note Must be tuned based on:
     *       - Vehicle platform computational capacity
     *       - Network bandwidth and latency characteristics  
     *       - Log data generation rate from sensors and control systems
     *       - Scheduler frequency and timing constraints
     * 
     * @warning Too high: May cause real-time performance degradation
     * @warning Too low: May cause buffer overflow and data loss
     */
    const uint8_t _max_blocks_per_send_blocks;
    
    /**
     * @brief Protocol State Management
     */
    uint32_t _next_seq_num;              ///< Next sequence number for new blocks (monotonic counter)
    uint16_t _latest_block_len;          ///< Length of most recently created block in bytes
    uint32_t _last_response_time;        ///< Timestamp of last acknowledgment received (milliseconds)
    uint32_t _last_send_time;            ///< Timestamp of last block transmission (milliseconds)
    uint8_t _next_block_number_to_resend; ///< Sequence number for next retry attempt
    bool _sending_to_client;             ///< Flag indicating active client connection and streaming

    /**
     * @brief Write statistics to log for performance analysis
     * 
     * @details Generates DMS (Data Management Statistics) log messages containing
     *          detailed queue utilization, retry rates, and performance metrics.
     *          Used for system tuning and network performance analysis.
     * 
     * @param[in,out] logger Reference to logger instance for message writing
     * 
     * @note Called periodically (typically 1Hz) for continuous monitoring
     * @note Statistics are reset after each logging cycle
     * @note Critical for performance analysis and network optimization
     */
    void Write_DMS(AP_Logger_MAVLink &logger);

    /**
     * @brief Calculate available buffer space for new log data
     * 
     * @details Computes total available buffer space by counting free blocks
     *          and remaining space in current block. Used by frontend for
     *          flow control and buffer management decisions.
     * 
     * @return Available buffer space in bytes
     * 
     * @note Thread-safe operation using internal semaphore
     * @note Used for preventing buffer overflow and managing write rates
     * @warning Low values indicate potential data loss if logging rate exceeds transmission
     */
    uint32_t bufferspace_available() override;

    /**
     * @brief Calculate remaining space in current write block
     * 
     * @details Determines how many more bytes can be written to the current
     *          block before requiring a new block allocation.
     * 
     * @return Remaining bytes available in current block
     * 
     * @note Used for optimizing block utilization and preventing fragmentation
     * @note Helps determine when to allocate new blocks from free stack
     */
    uint8_t remaining_space_in_current_block() const;

    /**
     * @brief Buffer Pool Management
     */
    uint8_t _blockcount_free;            ///< Current number of blocks in free stack
    uint8_t _blockcount;                 ///< Total number of blocks in buffer pool (fixed)
    struct dm_block *_blocks;            ///< Pointer to allocated block array
    struct dm_block *_current_block;     ///< Pointer to block currently being written

    /**
     * @brief Allocate next available block for writing
     * 
     * @details Retrieves a block from the free stack and prepares it for
     *          new log data. Initializes sequence number and resets buffer
     *          pointers for optimal writing performance.
     * 
     * @return Pointer to allocated block, or nullptr if none available
     * 
     * @note Thread-safe operation using internal semaphore
     * @note Returns nullptr when buffer pool exhausted
     * @warning Buffer exhaustion will cause data loss - monitor free block count
     */
    struct dm_block *next_block();

    /**
     * @brief High-frequency periodic maintenance tasks (10Hz)
     * 
     * @details Performs time-critical maintenance including retry processing,
     *          timeout detection, and queue management. Called by the scheduler
     *          system at 10Hz for responsive error recovery and flow control.
     * 
     * @param[in] now Current system time in milliseconds
     * 
     * @note Critical for reliable data delivery and timeout handling
     * @note Processes retry queues and detects unresponsive clients
     * @note Updates transmission statistics and connection state
     * @warning High-frequency operation - must complete quickly to avoid scheduler overrun
     */
    void periodic_10Hz(uint32_t now) override;

    /**
     * @brief Low-frequency periodic maintenance tasks (1Hz)
     * 
     * @details Performs less time-critical operations including statistics
     *          logging, connection health monitoring, and performance analysis.
     *          Called by scheduler system at 1Hz for system health tracking.
     * 
     * @note Used for statistics collection and system health reporting
     * @note Logs performance metrics for analysis and tuning
     * @note Monitors long-term connection stability and throughput
     */
    void periodic_1Hz() override;
    
    /**
     * @brief Initialize statistics collection system
     * 
     * @details Sets up initial state for statistics tracking including
     *          timestamp initialization and counter reset. Called during
     *          backend initialization.
     * 
     * @note Called once during system startup
     * @note Prepares statistics system for data collection
     */
    void stats_init();

    /**
     * @brief Reset statistics counters for new collection period
     * 
     * @details Clears all statistics counters to begin a new collection
     *          cycle. Called after statistics are logged to prevent
     *          accumulation across reporting periods.
     * 
     * @note Maintains min/max values until explicitly reset
     * @note Used for periodic statistics reporting cycles
     */
    void stats_reset();

    /**
     * @brief Collect current statistics snapshot
     * 
     * @details Samples current queue states and performance counters
     *          for statistics calculation. Updates min/max values and
     *          accumulates data for trend analysis.
     * 
     * @note Called periodically to maintain accurate statistics
     * @note Updates cumulative and extrema values
     * @note Thread-safe operation using internal semaphore
     */
    void stats_collect();

    /**
     * @brief Write collected statistics to log
     * 
     * @details Generates comprehensive statistics log message containing
     *          queue utilization, retry rates, and performance metrics.
     *          Used for system analysis and performance optimization.
     * 
     * @note Calls stats_reset() after logging to start new collection period
     * @note Critical for performance monitoring and network tuning
     * @note Provides data for system optimization and debugging
     */
    void stats_log();

    /**
     * @brief Statistics Timing Management
     */
    uint32_t _stats_last_collected_time;    ///< Timestamp of last statistics collection (milliseconds)
    uint32_t _stats_last_logged_time;       ///< Timestamp of last statistics logging (milliseconds)
    uint8_t mavlink_seq;                    ///< MAVLink sequence number for message ordering

    /**
     * @brief Handle new log start requests (no-op for streaming backend)
     * 
     * @details MAVLink streaming backend operates continuously and doesn't
     *          support discrete log sessions. New log requests are ignored
     *          to maintain continuous streaming operation.
     * 
     * @note Streaming backends don't have discrete log sessions
     * @note Client reconnection automatically restarts streaming
     * @note Used to maintain interface compatibility with base class
     */
    void start_new_log(void) override {
        return;
    }

    /**
     * @brief Thread synchronization primitive for multi-threaded safety
     * 
     * @details HAL semaphore providing mutual exclusion for all queue operations,
     *          statistics collection, and client communication. Essential for
     *          data integrity in multi-threaded environment.
     * 
     * @note Protects all shared data structures from concurrent access
     * @note Used with WITH_SEMAPHORE macro for automatic lock management
     * @note Critical for preventing data corruption and maintaining consistency
     * 
     * @warning Deadlock prevention: Always acquire semaphore in consistent order
     * @warning Performance impact: Excessive locking may impact real-time performance
     */
    HAL_Semaphore semaphore;
};

#endif // HAL_LOGGING_MAVLINK_ENABLED
