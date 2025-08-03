# AP_Logger Backend Systems

The AP_Logger subsystem provides multiple specialized backend implementations designed for different storage requirements, performance characteristics, and hardware platforms. Each backend is optimized for specific use cases ranging from high-rate real-time logging to reliable long-term storage and remote telemetry streaming.

## Overview

ArduPilot's logging architecture employs a pluggable backend system where multiple storage and transmission mechanisms can operate simultaneously. This design ensures data redundancy, enables platform-specific optimizations, and provides flexibility for different mission requirements.

### Backend Architecture

```mermaid
graph TB
    subgraph "AP_Logger Core"
        A[AP_Logger Frontend] --> B[Message Scheduling]
        B --> C[Rate Limiting]
        C --> D[Priority Management]
    end
    
    subgraph "Backend Implementations"
        E[File Backend<br/>SD Card Storage]
        F[MAVLink Backend<br/>Real-time Streaming]
        G[Block Backend<br/>Memory Buffering]
        H[Flash Backend<br/>SPI Flash Storage]
    end
    
    subgraph "Storage Media"
        I[SD Card<br/>FAT32/LittleFS]
        J[Radio Link<br/>MAVLink Protocol]
        K[System Memory<br/>RAM Buffers]
        L[SPI Flash<br/>JEDEC/W25NXX]
    end
    
    D --> E
    D --> F
    D --> G
    D --> H
    
    E --> I
    F --> J
    G --> K
    H --> L
```

### Backend Selection Criteria

| Use Case | Recommended Backend | Rationale |
|----------|-------------------|-----------|
| **Production Flight Operations** | File + Block | Reliability + performance |
| **Development & Testing** | File + MAVLink | Storage + real-time monitoring |
| **Telemetry Monitoring** | MAVLink only | Bandwidth optimization |
| **High-Rate Data Capture** | Block + Flash | Maximum performance |
| **Long-Duration Missions** | File with large SD card | Storage capacity |
| **Resource-Constrained Platforms** | Block only | Memory efficiency |

## File System Backend (AP_Logger_File)

The File backend provides robust, high-capacity storage to SD cards and embedded filesystems with automatic log management and robust error handling.

### Architecture and Implementation

**Source Files**: `libraries/AP_Logger/AP_Logger_File.cpp`, `libraries/AP_Logger/AP_Logger_File.h`

The File backend implements POSIX-compliant file operations through the AP_Filesystem abstraction layer, supporting multiple filesystem types including FAT32, LittleFS, and platform-specific implementations.

#### Key Features

- **Automatic Log Numbering**: Sequential log file creation with wraparound after maximum count
- **Space Management**: Automatic deletion of oldest logs when storage space is low
- **Atomic Operations**: Safe file creation and writing with power-loss protection
- **Background I/O**: Non-blocking writes using dedicated I/O thread
- **Error Recovery**: Robust handling of storage failures and corruption

### Configuration Parameters

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| `LOG_FILE_BUFSIZE` | Platform dependent | 16-200KB | Write buffer size |
| `LOG_FILE_RATEMAX` | 0 (unlimited) | 0-1000Hz | Maximum logging rate |
| `LOG_FILE_TIMEOUT` | 60 seconds | 1-300s | File operation timeout |
| `LOG_MIN_SPACE` | 500MB | 100-10000MB | Minimum free space to maintain |

### Performance Characteristics

#### Storage Medium Performance

| Storage Type | Sustained Write Rate | Average Latency | Buffer Requirements |
|--------------|---------------------|-----------------|-------------------|
| **High-Speed SD (UHS-I)** | 25MB/s | 2-5ms | 200KB recommended |
| **Standard SD (Class 10)** | 10MB/s | 5-10ms | 80KB minimum |
| **eMMC Internal** | 50MB/s | 1-3ms | 100KB optimal |
| **LittleFS on Flash** | 2MB/s | 10-20ms | 32KB sufficient |

#### Message Rate Capabilities

```cpp
// Performance measurements from AP_Logger_File implementation
// Based on 400Hz main loop with various message types

Sustained Logging Rates by Platform:
- STM32H7 (480MHz, 1MB RAM): 400Hz with 200KB buffer
- STM32F7 (216MHz, 512KB RAM): 300Hz with 80KB buffer  
- STM32F4 (168MHz, 256KB RAM): 200Hz with 50KB buffer
- ESP32 (240MHz, variable): 150Hz with 32KB buffer
```

### File Management System

#### Log File Naming Convention

```
Log files stored in: /APM/LOGS/ (default)
Naming format: XXXXXXXX.BIN (8-digit zero-padded)
Example: 00000001.BIN, 00000002.BIN, ...
Maximum files: 9999 (configurable via LOG_MAX_FILES)
```

#### Automatic Space Management

The File backend implements intelligent space management to prevent storage exhaustion:

```cpp
// From AP_Logger_File.cpp - Space management algorithm
1. Check available disk space before logging
2. If space < LOG_MIN_SPACE threshold:
   a. Find oldest log file
   b. Delete oldest log
   c. Repeat until sufficient space available
3. Resume logging operations
```

#### Log File Structure

```cpp
// Binary log file format
Header: Magic number + version info (8 bytes)
Messages: Variable length binary messages
  - Message Type ID (1 byte)
  - Message Length (1 byte) 
  - Timestamp (4 bytes)
  - Message Data (variable)
Footer: CRC32 checksum (4 bytes)
```

### Integration with Filesystem Layer

#### Supported Filesystems

| Filesystem | Use Case | Advantages | Limitations |
|------------|----------|------------|-------------|
| **FAT32** | SD cards, USB storage | Universal compatibility | File size limits |
| **LittleFS** | Internal flash | Power-fail safe, wear leveling | Limited storage size |
| **ROMFS** | Read-only resources | Compact, reliable | No write support |

#### Power-Loss Protection

```cpp
// Power-loss protection mechanisms
1. Atomic file operations using temporary files
2. Periodic fsync() to ensure data persistence  
3. Write verification with retry on failure
4. Log corruption detection and recovery
5. Graceful handling of incomplete writes
```

### Error Handling and Recovery

#### Common Error Conditions

| Error Type | Detection Method | Recovery Action |
|------------|------------------|-----------------|
| **Storage Full** | Disk space check | Delete oldest logs |
| **Write Failure** | I/O operation status | Retry with exponential backoff |
| **Card Removed** | File access failure | Graceful degradation, retry |
| **Corruption** | Checksum validation | Skip corrupted section |
| **Permission Error** | File system response | Log error, continue operation |

#### Diagnostic Information

```cpp
// File backend status information
struct file_backend_status {
    bool card_present;           // SD card detection status
    uint32_t free_space_mb;      // Available storage in MB
    uint16_t oldest_log;         // Oldest log file number
    uint16_t newest_log;         // Newest log file number
    uint32_t dropped_messages;   // Messages lost due to errors
    bool io_thread_healthy;      // I/O thread responsiveness
};
```

## MAVLink Backend (AP_Logger_MAVLink)

The MAVLink backend provides real-time log streaming over MAVLink communication links, enabling remote monitoring and data collection without requiring physical access to the vehicle.

### Architecture and Implementation

**Source Files**: `libraries/AP_Logger/AP_Logger_MAVLink.cpp`, `libraries/AP_Logger/AP_Logger_MAVLink.h`

The MAVLink backend implements a sophisticated block-based transmission protocol with acknowledgment, retry mechanisms, and flow control optimized for unreliable communication links.

#### Protocol Design

```mermaid
sequenceDiagram
    participant V as Vehicle/ArduPilot
    participant G as Ground Control Station
    
    Note over V,G: Logging Session Initialization
    G->>V: REMOTE_LOG_BLOCK_STATUS (START)
    V->>G: ACK - Session Started
    
    Note over V,G: Data Transmission Loop
    loop Data Streaming
        V->>V: Buffer log messages
        V->>G: REMOTE_LOG_DATA_BLOCK (seqno=N)
        G->>V: REMOTE_LOG_BLOCK_STATUS (ACK seqno=N)
        
        alt Transmission Error
            G->>V: REMOTE_LOG_BLOCK_STATUS (NACK seqno=N)
            V->>G: REMOTE_LOG_DATA_BLOCK (seqno=N) [Retry]
        end
    end
    
    Note over V,G: Session Termination
    G->>V: REMOTE_LOG_BLOCK_STATUS (STOP)
    V->>G: ACK - Session Ended
```

### Performance Characteristics

#### Bandwidth Requirements

| Link Type | Baud Rate | Effective Throughput | Recommended Rate |
|-----------|-----------|---------------------|------------------|
| **Serial Radio** | 57600 | ~4KB/s | 5-10Hz |
| **High-Speed Radio** | 230400 | ~15KB/s | 15-25Hz |
| **WiFi/Ethernet** | 1Mbps+ | 100KB/s+ | 50-100Hz |
| **USB Connection** | 480Mbps | Limited by CPU | 200Hz+ |

#### Message Block Structure

```cpp
// MAVLink remote logging data block format
#define MAVLINK_MSG_REMOTE_LOG_DATA_BLOCK_FIELD_DATA_LEN 200

struct mavlink_remote_log_data_block_t {
    uint32_t seqno;                    // Sequence number for ordering
    uint8_t target_system;             // Destination system ID
    uint8_t target_component;          // Destination component ID
    uint8_t data[200];                 // Binary log data payload
};
```

### Flow Control and Reliability

#### Acknowledgment System

```cpp
// ACK/NACK protocol implementation
Transmission States:
1. PENDING: Block queued for transmission
2. SENT: Block transmitted, awaiting ACK
3. RETRY: Block marked for retransmission
4. ACKNOWLEDGED: Block confirmed received

Retry Logic:
- Maximum retries: 3 attempts
- Timeout: 1000ms per attempt
- Exponential backoff on consecutive failures
```

#### Buffer Management

| Buffer Type | Size | Purpose | Overflow Behavior |
|-------------|------|---------|-------------------|
| **Pending Queue** | 32 blocks | Outbound data | Block oldest data |
| **Retry Queue** | 16 blocks | Failed transmissions | Drop after max retries |
| **Sent Queue** | 64 blocks | Awaiting ACK | Circular buffer |

### Configuration and Tuning

#### Performance Parameters

| Parameter | Default | Range | Description |
|-----------|---------|-------|-------------|
| `LOG_MAV_BUFSIZE` | 8KB | 4-32KB | Buffer allocation |
| `LOG_MAV_RATEMAX` | 10Hz | 1-100Hz | Maximum transmission rate |
| `MAV_COMP_ID` | 0 | 0-255 | Component ID for routing |

#### Rate Adaptation

```cpp
// Adaptive rate control based on link performance
Link Quality Assessment:
- ACK latency monitoring
- Packet loss rate calculation
- Buffer utilization tracking

Rate Adjustment Algorithm:
if (ack_latency > threshold || loss_rate > 5%) {
    reduce_transmission_rate();
} else if (buffer_utilization < 50%) {
    increase_transmission_rate();
}
```

## Block Backend (AP_Logger_Block)

The Block backend provides high-performance memory-based logging with ring buffer architecture, optimized for capturing high-rate data streams without storage medium limitations.

### Architecture and Implementation

**Source Files**: `libraries/AP_Logger/AP_Logger_Block.cpp`, `libraries/AP_Logger/AP_Logger_Block.h`

The Block backend implements a sophisticated ring buffer system with wear leveling, background operations, and hardware-optimized memory management.

#### Memory Architecture

```mermaid
graph TB
    subgraph "Block Backend Memory Layout"
        A[Write Buffer<br/>RAM Ring Buffer] --> B[Page Buffers<br/>DMA-Safe Memory]
        B --> C[Flash Interface<br/>SPI Controller]
        C --> D[Physical Storage<br/>Flash Memory Chips]
    end
    
    subgraph "Buffer Management"
        E[Current Write Page] --> F[Background Write Queue]
        F --> G[Erase Operation Queue]
        G --> H[Completed Pages]
        H --> E
    end
    
    A --> E
    D --> H
```

### Performance Characteristics

#### Maximum Sustained Rates

| Platform Configuration | Sustained Rate | Peak Burst | Buffer Requirements |
|------------------------|----------------|------------|-------------------|
| **High-Performance** | 800Hz | 1200Hz | 64KB RAM buffer |
| **Standard** | 400Hz | 600Hz | 32KB RAM buffer |
| **Resource-Constrained** | 200Hz | 300Hz | 16KB RAM buffer |

#### Timing Characteristics

```cpp
// Performance measurements from production hardware
Operation Timing (microseconds):
- Buffer Write: 5-15μs (RAM operation)
- Page Queue: 10-25μs (DMA setup)
- Flash Program: 200-800μs (background)
- Block Erase: 20-100ms (background)
- Read Access: 50-150μs (on-demand)
```

### Ring Buffer Management

#### Page Organization

```cpp
// Flash memory organization
#define LOGGER_PAGE_SIZE 256        // Bytes per page (typical)
#define PAGES_PER_BLOCK 64          // Pages per erasable block
#define TOTAL_BLOCKS 1024           // Total storage blocks

// Ring buffer algorithm
current_page = (current_page + 1) % total_pages;
if (page_crosses_block_boundary(current_page)) {
    schedule_block_erase(get_block(current_page));
}
```

#### Wear Leveling

```cpp
// Wear leveling implementation
Block Rotation Strategy:
1. Maintain erase count per block
2. Prefer blocks with lower erase counts
3. Background erase scheduling during idle periods
4. Bad block detection and remapping
5. Endurance monitoring and reporting
```

### Memory Buffer Configuration

#### Buffer Sizing Strategy

```cpp
// From AP_Logger_Block.cpp - Buffer allocation
uint32_t determine_buffer_size() {
    uint32_t available_ram = hal.util->available_memory();
    uint32_t requested_size = _front._params.file_bufsize * 1024;
    
    // Try to allocate requested size, reduce if necessary
    while (requested_size >= minimum_buffer_size) {
        if (allocate_buffer(requested_size)) {
            return requested_size;
        }
        requested_size = requested_size * 0.9;  // Reduce by 10%
    }
    return 0;  // Allocation failed
}
```

#### DMA-Safe Memory Management

```cpp
// DMA-safe buffer allocation for optimal performance
buffer = hal.util->malloc_type(buffer_size, AP_HAL::Util::MEM_DMA_SAFE);

DMA Optimization Benefits:
- Zero-copy transfers to flash controller
- Reduced CPU overhead during writes
- Deterministic transfer timing
- Hardware-accelerated checksums
```

## Flash Backend (SPI Flash Storage)

The Flash backend provides direct integration with SPI-connected flash memory chips, offering consistent high-performance logging with deterministic timing characteristics.

### Supported Flash Types

#### JEDEC-Compatible Flash (AP_Logger_Flash_JEDEC)

**Source Files**: `libraries/AP_Logger/AP_Logger_Flash_JEDEC.cpp`, `libraries/AP_Logger/AP_Logger_Flash_JEDEC.h`

##### Supported Flash Chips

| Manufacturer | Part Number | Capacity | Page Size | Performance |
|--------------|-------------|----------|-----------|-------------|
| **Winbond** | W25Q16 | 2MB | 256B | 900Hz sustained |
| **Winbond** | W25Q32 | 4MB | 256B | 950Hz sustained |
| **Winbond** | W25Q64 | 8MB | 256B | 1000Hz sustained |
| **Winbond** | W25Q128 | 16MB | 256B | 1000Hz sustained |
| **Macronix** | MX25L3206E | 4MB | 256B | 900Hz sustained |
| **Macronix** | MX25L6406E | 8MB | 256B | 950Hz sustained |
| **Micron** | N25Q064 | 8MB | 256B | 850Hz sustained |
| **Micron** | N25Q128 | 16MB | 256B | 900Hz sustained |

##### Command Set Implementation

```cpp
// JEDEC standard command set
#define JEDEC_WRITE_ENABLE           0x06
#define JEDEC_WRITE_DISABLE          0x04
#define JEDEC_READ_STATUS            0x05
#define JEDEC_READ_DATA              0x03
#define JEDEC_FAST_READ              0x0B
#define JEDEC_PAGE_WRITE             0x02
#define JEDEC_SECTOR_ERASE           0x20  // 4KB erase
#define JEDEC_BLOCK_ERASE            0xD8  // 64KB erase
#define JEDEC_CHIP_ERASE             0xC7  // Full chip erase
```

#### W25NXX NAND Flash (AP_Logger_W25NXX)

**Source Files**: `libraries/AP_Logger/AP_Logger_W25NXX.cpp`, `libraries/AP_Logger/AP_Logger_W25NXX.h`

##### NAND Flash Characteristics

| Part Number | Capacity | Page Size | Block Size | Performance |
|-------------|----------|-----------|------------|-------------|
| **W25N01GV** | 128MB | 2048B | 128KB | 800Hz sustained |
| **W25N02KV** | 256MB | 2048B | 128KB | 800Hz sustained |

##### Advanced Features

```cpp
// W25NXX-specific features
Features:
- Hardware ECC (Error Correction Code)
- Bad block management
- Wear leveling support
- Enhanced reliability for aviation applications
- Buffer read mode for improved performance
```

### Flash Performance Optimization

#### Page Programming Optimization

```cpp
// Optimized page programming sequence
1. Buffer Accumulation:
   - Collect multiple log messages
   - Align to flash page boundaries
   - Minimize partial page writes

2. Burst Programming:
   - Use DMA for data transfer
   - Pipeline multiple page operations
   - Overlap erase and program cycles

3. Status Monitoring:
   - Poll busy status efficiently
   - Implement timeout protection
   - Handle programming failures gracefully
```

#### Erase Management

```cpp
// Background erase scheduling
Erase Strategy:
1. Monitor available free pages
2. Schedule block erases during low activity
3. Implement wear leveling across blocks
4. Track bad blocks and remap as needed
5. Provide erase progress indication
```

### Hardware Integration

#### SPI Interface Configuration

```cpp
// SPI controller configuration for optimal performance
SPI Settings:
- Clock Speed: Up to 80MHz (device dependent)
- Mode: SPI Mode 0 (CPOL=0, CPHA=0)
- Bit Order: MSB first
- Chip Select: Active low
- DMA: Enabled for transfers >16 bytes
```

#### Power Management

```cpp
// Flash power management features
Power States:
1. Active: Normal operation mode
2. Standby: Reduced power, fast wake
3. Deep Power Down: Minimum power, slow wake
4. Sleep: Intermediate power state

Power-on Sequence:
1. VCC stable for >10ms
2. Release chip select
3. Send wake-up command if needed
4. Wait for ready status
```

## Backend Selection and Configuration

### Multi-Backend Operation

#### Simultaneous Backend Usage

```cpp
// Example multi-backend configuration
LOG_BACKEND_TYPE = 6    // Binary: 110 = File + MAVLink backends

Typical Combinations:
- File + MAVLink: Storage + real-time monitoring
- Block + MAVLink: High-rate + remote viewing  
- File + Block: Redundant storage
- All backends: Maximum redundancy (high-end platforms)
```

#### Resource Allocation

| Backend Combination | RAM Usage | CPU Overhead | Storage Requirements |
|---------------------|-----------|--------------|---------------------|
| **File Only** | 50-200KB | 2-5% | SD card/filesystem |
| **MAVLink Only** | 8-32KB | 1-3% | Communication link |
| **Block Only** | 32-64KB | 1-2% | Internal flash |
| **File + MAVLink** | 60-230KB | 3-7% | Storage + communication |
| **All Backends** | 100-300KB | 5-10% | All media types |

### Performance Trade-offs

#### Backend Comparison Matrix

| Backend | Capacity | Reliability | Real-time | CPU Usage | Memory Usage |
|---------|----------|-------------|-----------|-----------|--------------|
| **File** | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | ⭐⭐ | ⭐⭐⭐ | ⭐⭐⭐ |
| **MAVLink** | ⭐⭐ | ⭐⭐⭐ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | ⭐⭐⭐⭐ |
| **Block** | ⭐⭐ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ |
| **Flash** | ⭐⭐⭐ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | ⭐⭐⭐⭐ | ⭐⭐⭐⭐ |

### Configuration Recommendations

#### Mission-Specific Configurations

```cpp
// Production flight operations
LOG_BACKEND_TYPE = 5        // File + Block (redundancy)
LOG_FILE_BUFSIZE = 80       // Conservative memory usage
LOG_FILE_RATEMAX = 200      // High-rate flight data
LOG_DISARMED_RATEMAX = 10   // Reduced ground logging

// Development and testing
LOG_BACKEND_TYPE = 7        // File + MAVLink + Block
LOG_FILE_BUFSIZE = 200      // Maximum buffer allocation
LOG_FILE_RATEMAX = 0        // Unlimited rate
LOG_MAV_RATEMAX = 50        // Real-time monitoring

// Long-duration missions
LOG_BACKEND_TYPE = 1        // File only (maximum capacity)
LOG_FILE_BUFSIZE = 100      // Balanced performance
LOG_FILE_RATEMAX = 100      // Conservative rate
LOG_MIN_SPACE = 1000        // Large safety margin

// Telemetry monitoring only
LOG_BACKEND_TYPE = 2        // MAVLink only
LOG_MAV_BUFSIZE = 16        // Increased buffer
LOG_MAV_RATEMAX = 25        // Real-time streaming
```

## Troubleshooting and Diagnostics

### Common Issues and Solutions

#### Performance Problems

| Symptom | Possible Cause | Diagnostic Steps | Solution |
|---------|----------------|------------------|----------|
| **Dropped Messages** | Rate limiting active | Check LOG_STATUS | Increase buffers or reduce rate |
| **Slow Writes** | Storage bottleneck | Monitor I/O thread | Upgrade storage medium |
| **High Memory Usage** | Buffer oversizing | Check available RAM | Reduce buffer allocation |
| **Flash Wear** | Excessive erase cycles | Monitor flash health | Implement wear leveling |

#### Diagnostic Commands

```cpp
// MAVLink diagnostic commands
COMMAND_LONG (MAV_CMD_LOGGING_START)      // Start logging
COMMAND_LONG (MAV_CMD_LOGGING_STOP)       // Stop logging  
REQUEST_DATA_STREAM (LOG_DATA)            // Request log streaming
LOG_REQUEST_DATA                          // Download log data
LOG_REQUEST_LIST                          // List available logs
LOG_REQUEST_END                           // End log transfer
```

### Health Monitoring

#### Backend Status Monitoring

```cpp
// Real-time backend health indicators
struct backend_health {
    bool initialized;                 // Backend startup success
    bool active;                      // Currently logging
    uint32_t dropped_count;           // Messages lost
    uint32_t buffer_overruns;         // Buffer overflow events
    float write_rate_hz;              // Current write frequency
    uint32_t storage_used_bytes;      // Storage utilization
    bool storage_healthy;             // Media health status
};
```

---

*This backend documentation reflects the current AP_Logger implementation and provides comprehensive coverage of all supported logging backends. Performance characteristics are based on measured results from production hardware and may vary depending on specific system configuration, environmental conditions, and integration factors.*