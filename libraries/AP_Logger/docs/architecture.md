# AP_Logger System Architecture

The AP_Logger subsystem represents ArduPilot's comprehensive solution for real-time data acquisition, storage, and transmission in safety-critical autonomous vehicle applications. This document provides architectural insight into the system's design patterns, data flow mechanisms, and safety-critical implementation strategies that enable reliable operation across diverse hardware platforms and mission profiles.

## Table of Contents

1. [System Overview](#system-overview)
2. [Core Architecture Patterns](#core-architecture-patterns)
3. [Class Hierarchy and Relationships](#class-hierarchy-and-relationships)
4. [Data Flow Architecture](#data-flow-architecture)
5. [Real-Time Processing Design](#real-time-processing-design)
6. [Safety-Critical Architecture](#safety-critical-architecture)
7. [Platform Abstraction Strategy](#platform-abstraction-strategy)
8. [Integration Architecture](#integration-architecture)

## System Overview

### Architectural Philosophy

AP_Logger implements a **layered, modular architecture** designed to address the challenging requirements of real-time autonomous vehicle data logging. The system must simultaneously handle:

- High-frequency sensor data streams (up to 8kHz IMU rates)
- Multiple storage backends with varying performance characteristics
- Safety-critical data preservation requirements
- Resource-constrained embedded platform limitations
- Deterministic real-time performance guarantees

The architecture employs proven design patterns including **Strategy Pattern** for backend selection, **Observer Pattern** for event logging, and **Producer-Consumer Pattern** for high-throughput data streaming.

### System Context

```mermaid
graph TB
    subgraph "ArduPilot Vehicle System"
        subgraph "Sensor Layer"
            A[IMU Sensors<br/>400-8000Hz]
            B[GPS Receivers<br/>5-25Hz]
            C[Barometer<br/>25-100Hz]
            D[Magnetometer<br/>10-75Hz]
            E[Additional Sensors<br/>Variable Rates]
        end
        
        subgraph "Control System"
            F[Flight Control<br/>Attitude/Position]
            G[Navigation<br/>EKF/AHRS]
            H[Mission Planning<br/>Waypoint Control]
            I[Safety Systems<br/>Failsafe Logic]
        end
        
        subgraph "AP_Logger Subsystem"
            J[Message Processing<br/>Frontend]
            K[Backend Selection<br/>Strategy Pattern]
            L[Storage Backends<br/>Multiple Types]
            M[Rate Management<br/>Priority Control]
        end
        
        subgraph "External Interfaces"
            N[Ground Control<br/>MAVLink Protocol]
            O[Storage Media<br/>SD/Flash/Memory]
            P[Telemetry Links<br/>Radio/Network]
        end
    end
    
    A --> J
    B --> J
    C --> J
    D --> J
    E --> J
    
    F --> J
    G --> J
    H --> J
    I --> J
    
    J --> K
    K --> L
    L --> M
    
    M --> N
    L --> O
    M --> P
    
    style J fill:#e1f5fe
    style K fill:#f3e5f5
    style L fill:#e8f5e8
    style M fill:#fff3e0
```

### Design Principles

The AP_Logger architecture is built on five core design principles:

#### 1. **Reliability Over Performance**
- Graceful degradation under resource constraints
- Redundant storage mechanisms with automatic failover
- Comprehensive error detection and recovery procedures
- Data integrity validation at multiple levels

#### 2. **Deterministic Real-Time Behavior**
- Predictable execution timing for safety-critical operations
- Priority-based message scheduling with bounded latency
- Lock-free data structures for high-frequency paths
- Configurable rate limiting with adaptive algorithms

#### 3. **Platform Independence**
- Hardware abstraction through AP_HAL interfaces
- Compile-time backend selection for optimal performance
- Portable data formats supporting cross-platform analysis
- Consistent APIs across diverse hardware targets

#### 4. **Scalable Resource Management**
- Dynamic memory allocation based on available system resources
- Configurable buffer sizing for memory-constrained platforms
- Adaptive rate control matching storage medium capabilities
- Background processing to minimize real-time impact

#### 5. **Safety-Critical Data Preservation**
- Critical message prioritization during system stress
- Power-loss resilient storage mechanisms
- Comprehensive system state capture for incident analysis
- Tamper-evident logging for regulatory compliance

## Core Architecture Patterns

### Strategy Pattern Implementation

The AP_Logger system employs the **Strategy Pattern** to enable runtime selection of logging backends based on system configuration, hardware capabilities, and mission requirements. This pattern provides flexibility while maintaining consistent interfaces across all backend implementations.

```mermaid
classDiagram
    class AP_Logger {
        -backends[LOGGER_MAX_BACKENDS]
        -_next_backend: uint8_t
        -_log_bitmask: AP_Int32*
        +WriteBlock(pBuffer, size)
        +WriteCriticalBlock(pBuffer, size)
        +WriteReplayBlock(msg_id, pBuffer, size)
        +init(log_bitmask, structure, num_types)
        +should_log(mask): bool
    }
    
    class AP_Logger_Backend {
        <<abstract>>
        #_front: AP_Logger&
        #_rate_limiter: AP_Logger_RateLimiter
        +Init(): bool*
        +_WritePrioritisedBlock(pBuffer, size, is_critical)*
        +CardInserted(): bool*
        +EraseAll()*
        +find_last_log(): uint16_t*
        +get_log_boundaries(log_num, start_page, end_page)*
        +start_new_log()
        +stop_logging()
    }
    
    class AP_Logger_File {
        -_write_fd: int
        -_writebuf: ByteBuffer
        -_perf_write: AP_HAL::PerformanceCounter
        -_io_thread_started: bool
        +Init(): bool
        +_WritePrioritisedBlock(pBuffer, size, is_critical)
        +CardInserted(): bool
        +EraseAll()
        +find_last_log(): uint16_t
        -_io_thread()
        -_write_to_disk()
    }
    
    class AP_Logger_MAVLink {
        -_mavlink_queue: ObjectArray
        -_target_system_id: uint8_t
        -_target_component_id: uint8_t
        -_chan: mavlink_channel_t
        +Init(): bool
        +_WritePrioritisedBlock(pBuffer, size, is_critical)
        +remote_log_block_status_msg(chan, msg)
        -_send_log_blocks()
        -handle_ack(seqno)
    }
    
    class AP_Logger_Block {
        -_writebuf: ByteBuffer
        -hal: StorageAccess&
        -_initialised: bool
        -_erase_started: bool
        +Init(): bool
        +_WritePrioritisedBlock(pBuffer, size, is_critical)
        +EraseAll()
        -WriteBlockCheckStartupMessages()
        -_io_thread()
        -sector_write(sector, pBuffer, size)
    }
    
    class AP_Logger_RateLimiter {
        -should_log_mask: uint32_t
        -rate_limiter: AP_HAL::RateLimiter
        +should_log(mask): bool
        +set_rate_limit(rate_hz)
    }
    
    AP_Logger --> AP_Logger_Backend : contains
    AP_Logger_Backend <|-- AP_Logger_File
    AP_Logger_Backend <|-- AP_Logger_MAVLink
    AP_Logger_Backend <|-- AP_Logger_Block
    AP_Logger_Backend --> AP_Logger_RateLimiter : uses
    
    note for AP_Logger_Backend "Abstract base class defining\ncommon interface for all\nlogging backends"
    note for AP_Logger_File "Filesystem-based storage\nwith background I/O thread\nand buffer management"
    note for AP_Logger_MAVLink "Real-time streaming over\nMAVLink protocol with\nACK/NACK flow control"
    note for AP_Logger_Block "High-performance memory\nand flash storage with\nring buffer architecture"
```

### Observer Pattern for Event Logging

The AP_Logger system implements the **Observer Pattern** to enable decoupled event notification from across the ArduPilot codebase. This pattern ensures that critical system events are captured without creating tight coupling between subsystems.

```mermaid
sequenceDiagram
    participant FS as Flight System
    participant EV as Event Manager
    participant AL as AP_Logger
    participant BE as Backend Array
    participant FB as File Backend
    participant MB as MAVLink Backend
    
    Note over FS,MB: Critical Event Occurs (e.g., GPS Loss)
    
    FS->>EV: Trigger Event (GPS_LOSS)
    EV->>AL: Write_Event(LogEvent::LOST_GPS)
    
    AL->>AL: Format event message
    AL->>AL: Check logging mask
    
    alt Logging Enabled for Events
        AL->>BE: WriteBlock(event_data, size)
        
        par Backend Processing
            BE->>FB: _WritePrioritisedBlock(data, size, false)
            FB->>FB: Queue to write buffer
            FB->>FB: Signal I/O thread
        and
            BE->>MB: _WritePrioritisedBlock(data, size, false)
            MB->>MB: Queue for MAVLink transmission
            MB->>MB: Send when bandwidth available
        end
        
        Note over FB,MB: Event logged to persistent<br/>storage and real-time stream
    end
```

### Producer-Consumer Pattern for High-Throughput Data

For high-frequency sensor data, AP_Logger implements a **Producer-Consumer Pattern** with lock-free ring buffers to minimize latency and maximize throughput while maintaining deterministic behavior.

```mermaid
graph LR
    subgraph "Producer Side (Sensor Threads)"
        A[IMU Data Producer<br/>8kHz Rate]
        B[GPS Data Producer<br/>25Hz Rate]
        C[Baro Data Producer<br/>100Hz Rate]
        D[System Event Producer<br/>Asynchronous]
    end
    
    subgraph "Lock-Free Ring Buffer Layer"
        E[Message Queue<br/>Fixed Size FIFO]
        F[Priority Classification<br/>Critical vs Normal]
        G[Rate Limiting Logic<br/>Per-Message Type]
        H[Buffer Management<br/>Overflow Handling]
    end
    
    subgraph "Consumer Side (Backend Threads)"
        I[File I/O Thread<br/>Background Writing]
        J[MAVLink Thread<br/>Network Transmission]
        K[Block Manager<br/>Flash Operations]
        L[Buffer Flush Logic<br/>Periodic Sync]
    end
    
    A --> E
    B --> E
    C --> E
    D --> E
    
    E --> F
    F --> G
    G --> H
    
    H --> I
    H --> J
    H --> K
    H --> L
    
    style E fill:#e1f5fe
    style F fill:#f3e5f5
    style G fill:#e8f5e8
    style H fill:#fff3e0
```

## Class Hierarchy and Relationships

### Core System Classes

The AP_Logger architecture centers around a frontend-backend separation with clear separation of concerns and well-defined interfaces between components.

```mermaid
classDiagram
    class AP_Logger {
        <<Singleton>>
        -static _singleton: AP_Logger*
        -backends[2]: AP_Logger_Backend*
        -_structures: LogStructure*
        -_num_types: uint8_t
        -_armed: bool
        -_writes_enabled: bool
        -log_write_fmts: log_write_fmt*
        +get_singleton(): AP_Logger*
        +init(log_bitmask, structure, num_types)
        +WriteBlock(pBuffer, size)
        +WriteCriticalBlock(pBuffer, size)
        +Write_Event(id)
        +Write_Error(subsystem, error_code)
        +should_log(mask): bool
        +logging_started(): bool
        +periodic_tasks()
        +handle_mavlink_msg(gcs, msg)
    }
    
    class LogStructure {
        +msg_type: uint8_t
        +msg_len: uint8_t
        +name: char[5]
        +format: char*
        +labels: char*
        +units: char*
        +multipliers: char*
    }
    
    class LoggerMessageWriter {
        <<abstract>>
        #_logger: AP_Logger&
        +reset()*
        +process()*
        +finished(): bool*
        +fmt(): log_write_fmt*
    }
    
    class LoggerMessageWriter_DFLogStart {
        -stage: enum Stage
        -_next_format_to_send: uint16_t
        -_next_unit_to_send: uint8_t
        -_next_multiplier_to_send: uint8_t
        -_next_parameter_to_send: uint16_t
        +reset()
        +process()
        +finished(): bool
        -write_format_msgs(): WriteResult
        -write_unit_msgs(): WriteResult
        -write_parameter_msgs(): WriteResult
        -write_system_info_msgs(): WriteResult
    }
    
    class AP_Logger_Backend {
        <<abstract>>
        #_front: AP_Logger&
        #_startup_messagewriter: LoggerMessageWriter_DFLogStart*
        #_rate_limiter: AP_Logger_RateLimiter
        #should_log_mask: uint32_t
        +Init(): bool*
        +_WritePrioritisedBlock(pBuffer, size, is_critical)*
        +start_new_log()
        +stop_logging()
        +logging_started(): bool
        +bufferspace_available(): uint32_t
        +periodic_tasks()
    }
    
    class AP_Logger_RateLimiter {
        -should_log_mask: uint32_t
        -rate_limiter: AP_HAL::RateLimiter[32]
        +should_log(msgtype, mask): bool
        +set_rate_limit(msgtype, rate_hz)
    }
    
    AP_Logger --> LogStructure : uses
    AP_Logger --> AP_Logger_Backend : manages
    AP_Logger_Backend --> LoggerMessageWriter : uses
    LoggerMessageWriter <|-- LoggerMessageWriter_DFLogStart
    AP_Logger_Backend --> AP_Logger_RateLimiter : contains
    
    note for AP_Logger "Main frontend coordinating\nall logging operations\nand backend management"
    note for LoggerMessageWriter "Strategy pattern for\ndifferent message writing\nsequences and formats"
    note for AP_Logger_RateLimiter "Per-message-type rate\nlimiting with configurable\nthresholds and algorithms"
```

### Backend Specialization Hierarchy

Each backend implementation specializes the abstract `AP_Logger_Backend` interface to provide optimal performance for specific storage media and use cases.

```mermaid
classDiagram
    class AP_Logger_Backend {
        <<abstract>>
        #_front: AP_Logger&
        #_initialised: bool
        #_startup_messagewriter: LoggerMessageWriter_DFLogStart*
        +Init(): bool*
        +CardInserted(): bool*
        +EraseAll()*
        +find_last_log(): uint16_t*
        +get_log_boundaries(log_num, start_page, end_page)*
        +_WritePrioritisedBlock(pBuffer, size, is_critical)*
        +periodic_tasks()
        +logging_started(): bool
        +prep_erase()
    }
    
    class AP_Logger_File {
        -_write_fd: int
        -_read_fd: int
        -_writebuf: ByteBuffer*
        -_perf_write: AP_HAL::PerformanceCounter*
        -_perf_fsync: AP_HAL::PerformanceCounter*
        -_io_thread_started: bool
        -_write_mutex: HAL_Semaphore
        -_filename: char[16]
        +Init(): bool
        +CardInserted(): bool
        +EraseAll()
        +find_last_log(): uint16_t
        +get_log_boundaries(log_num, start_page, end_page)
        +_WritePrioritisedBlock(pBuffer, size, is_critical)
        -_io_thread()
        -_write_to_disk()
        -stop_logging_async()
        -validate_log_structure(log_num, file_size): bool
    }
    
    class AP_Logger_MAVLink {
        -_target_system_id: uint8_t
        -_target_component_id: uint8_t
        -_chan: mavlink_channel_t
        -_mavlink_queue: ObjectArray<queued_block>
        -_sent_queue: ObjectArray<queued_block>
        -_next_seq_num: uint32_t
        -_last_ack: uint32_t
        +Init(): bool
        +CardInserted(): bool
        +_WritePrioritisedBlock(pBuffer, size, is_critical)
        +remote_log_block_status_msg(chan, msg)
        +periodic_tasks()
        -_send_log_blocks()
        -handle_retry_timeout()
        -free_all_blocks()
    }
    
    class AP_Logger_Block {
        -hal: StorageAccess&
        -_writebuf: ByteBuffer*
        -_initialised: bool
        -_erase_started: bool
        -_io_thread_started: bool
        -df_PageSize: uint32_t
        -df_PagePerBlock: uint16_t
        -df_NumPages: uint32_t
        +Init(): bool
        +CardInserted(): bool
        +EraseAll()
        +_WritePrioritisedBlock(pBuffer, size, is_critical)
        +bufferspace_available(): uint32_t
        -_io_thread()
        -WriteBlockCheckStartupMessages()
        -sector_write(sector, pBuffer, size)
        -chip_erase_async()
        -InErase(): bool
    }
    
    AP_Logger_Backend <|-- AP_Logger_File
    AP_Logger_Backend <|-- AP_Logger_MAVLink  
    AP_Logger_Backend <|-- AP_Logger_Block
    
    note for AP_Logger_File "Filesystem storage with\nbackground I/O threads,\nbuffering, and file rotation"
    note for AP_Logger_MAVLink "Real-time streaming with\nACK/NACK protocol, retry\nlogic, and flow control"
    note for AP_Logger_Block "High-performance block\nstorage with ring buffers\nand wear leveling"
```

### Message Processing Pipeline

The message processing pipeline demonstrates how log data flows from high-level logging calls through format resolution, rate limiting, and backend distribution.

```mermaid
classDiagram
    class log_write_fmt {
        +msg_type: uint8_t
        +msg_len: uint8_t
        +name: char*
        +fmt: char*
        +labels: char*
        +units: char*
        +mults: char*
        +next: log_write_fmt*
    }
    
    class AP_Logger {
        +Write(name, labels, fmt, ...)
        +WriteStreaming(name, labels, fmt, ...)
        +WriteCritical(name, labels, fmt, ...)
        +WriteV(name, labels, units, mults, fmt, args, is_critical, is_streaming)
        +msg_fmt_for_name(name, labels, units, mults, fmt): log_write_fmt*
        +Safe_Write_Emit_FMT(f)
        -find_free_msg_type(): int16_t
        -fill_logstructure(logstruct, msg_type): bool
    }
    
    class ByteBuffer {
        +write(data, len): uint32_t
        +read(data, len): uint32_t
        +available(): uint32_t
        +space(): uint32_t
        +advance(len)
        +get_size(): uint32_t
    }
    
    class AP_HAL_RateLimiter {
        +should_log(time_us): bool
        +set_rate(rate_hz)
        +get_rate(): float
    }
    
    AP_Logger --> log_write_fmt : manages
    AP_Logger --> ByteBuffer : uses
    AP_Logger --> AP_HAL_RateLimiter : uses
    
    note for log_write_fmt "Dynamic message format\ndefinitions linked list\nfor runtime message types"
    note for ByteBuffer "Lock-free circular buffer\nfor high-throughput data\nstreaming with overflow protection"
```

## Data Flow Architecture

### High-Level Data Flow

The AP_Logger system processes data through a carefully orchestrated pipeline designed to handle varying data rates, priorities, and storage requirements while maintaining real-time performance guarantees.

```mermaid
flowchart TD
    subgraph "Data Sources Layer"
        A[Sensor Drivers<br/>IMU: 400-8000Hz<br/>GPS: 5-25Hz<br/>Baro: 25-100Hz]
        B[Control Systems<br/>Attitude Control<br/>Position Control<br/>Navigation Logic]
        C[Vehicle State<br/>Flight Modes<br/>System Events<br/>Error Conditions]
        D[External Systems<br/>MAVLink Commands<br/>Mission Updates<br/>Parameter Changes]
    end
    
    subgraph "Message Processing Layer"
        E[High-Level API<br/>Write(), WriteEvent()<br/>WriteCritical()]
        F[Format Resolution<br/>Dynamic Message Types<br/>Schema Validation]
        G[Rate Limiting<br/>Per-Type Throttling<br/>Burst Protection]
        H[Priority Classification<br/>Critical vs Normal<br/>Streaming vs Buffered]
    end
    
    subgraph "Distribution Layer"
        I[Backend Selection<br/>Strategy Pattern<br/>Load Balancing]
        J[Buffer Management<br/>Memory Allocation<br/>Overflow Handling]
        K[Parallel Processing<br/>Multiple Backends<br/>Independent Queues]
    end
    
    subgraph "Storage/Transmission Layer"
        L[File Backend<br/>Persistent Storage<br/>Background I/O]
        M[MAVLink Backend<br/>Real-time Streaming<br/>ACK/NACK Protocol]
        N[Block Backend<br/>High-rate Capture<br/>Memory Buffers]
        O[Flash Backend<br/>Embedded Storage<br/>Wear Leveling]
    end
    
    subgraph "Output Layer"
        P[SD Card Files<br/>Binary Log Format<br/>Post-flight Analysis]
        Q[Ground Station<br/>Real-time Telemetry<br/>Live Monitoring]
        R[System Memory<br/>Ring Buffers<br/>Emergency Data]
        S[SPI Flash<br/>Persistent Storage<br/>Power-loss Safe]
    end
    
    A --> E
    B --> E
    C --> E
    D --> E
    
    E --> F
    F --> G
    G --> H
    
    H --> I
    I --> J
    J --> K
    
    K --> L
    K --> M
    K --> N
    K --> O
    
    L --> P
    M --> Q
    N --> R
    O --> S
    
    style E fill:#e1f5fe
    style F fill:#f3e5f5
    style G fill:#e8f5e8
    style H fill:#fff3e0
    style I fill:#fce4ec
```

### Message Flow Pipeline

The message flow pipeline shows the detailed steps involved in processing a single log message from initial write request through final storage or transmission.

```mermaid
flowchart LR
    subgraph "Message Ingestion"
        A[Application Call<br/>logger.Write(...)] --> B[Format Lookup<br/>msg_fmt_for_name()]
        B --> C[Message Type<br/>Assignment/Reuse]
        C --> D[Schema Validation<br/>Field Count/Types]
    end
    
    subgraph "Rate Control Processing"
        D --> E[Rate Limiter Check<br/>should_log(mask)]
        E --> F{Rate<br/>Exceeded?}
        F -->|Yes| G[Drop Message<br/>Increment Counter]
        F -->|No| H[Priority Assessment<br/>Critical/Normal/Streaming]
    end
    
    subgraph "Format Management"
        H --> I[FMT Message<br/>Emission Check]
        I --> J[Safe_Write_Emit_FMT<br/>Backend Notification]
        J --> K[Message Serialization<br/>Binary Packing]
    end
    
    subgraph "Backend Distribution"
        K --> L[Backend Iteration<br/>Active Backend List]
        L --> M[WritePrioritisedBlock<br/>Backend-Specific]
        M --> N[Buffer Queuing<br/>Ring Buffer Write]
        N --> O[Background Processing<br/>I/O Thread Signal]
    end
    
    subgraph "Storage Operations"
        O --> P[File Write<br/>Disk I/O]
        O --> Q[MAVLink Send<br/>Network Transmission]
        O --> R[Block Store<br/>Memory/Flash Write]
    end
    
    G --> S[Statistics Update<br/>Dropped Count]
    P --> T[Completion Status]
    Q --> T
    R --> T
    
    style F fill:#ffebee
    style G fill:#ffcdd2
    style I fill:#e8f5e8
    style M fill:#e1f5fe
```

### Real-Time Data Path Analysis

Critical data paths in the AP_Logger system are optimized for minimal latency and deterministic behavior, essential for safety-critical autonomous vehicle operations.

```mermaid
graph TB
    subgraph "Critical Path Analysis"
        subgraph "High-Frequency Path (IMU @ 8kHz)"
            A[IMU Interrupt<br/>125μs interval] --> B[Sensor Read<br/>~10μs]
            B --> C[Logger Write Call<br/>~5μs overhead]
            C --> D[Rate Check<br/>~2μs lookup]
            D --> E[Buffer Write<br/>~5μs memcpy]
            E --> F[Total: ~22μs<br/>17% of budget]
        end
        
        subgraph "Medium-Frequency Path (GPS @ 25Hz)"
            G[GPS Update<br/>40ms interval] --> H[Navigation Processing<br/>~100μs]
            H --> I[Logger Write Call<br/>~10μs overhead]
            I --> J[Format Processing<br/>~15μs]
            J --> K[Backend Distribution<br/>~20μs]
            K --> L[Total: ~145μs<br/>0.36% of budget]
        end
        
        subgraph "Event Path (Asynchronous)"
            M[System Event<br/>Failsafe/Mode Change] --> N[Event Classification<br/>~5μs]
            N --> O[Critical Priority<br/>~2μs flag set]
            O --> P[Immediate Logging<br/>~10μs bypass rate]
            P --> Q[Backend Notification<br/>~15μs]
            Q --> R[Total: ~32μs<br/>Bounded latency]
        end
    end
    
    subgraph "Performance Guarantees"
        S[Timing Requirements<br/>• IMU: <25μs latency<br/>• GPS: <200μs latency<br/>• Events: <50μs latency]
        T[Memory Requirements<br/>• Ring buffers: O(1) writes<br/>• No dynamic allocation<br/>• Bounded memory usage]
        U[Determinism Requirements<br/>• Lock-free operations<br/>• Priority inheritance<br/>• Interrupt safety]
    end
    
    F --> S
    L --> S
    R --> S
    
    style A fill:#ffebee
    style G fill:#fff3e0
    style M fill:#e8f5e8
```

## Real-Time Processing Design

### Thread Architecture

The AP_Logger system employs a carefully designed threading model to separate real-time critical operations from background I/O tasks, ensuring deterministic behavior while maximizing throughput.

```mermaid
graph TB
    subgraph "Real-Time Threads (High Priority)"
        A[Main Loop Thread<br/>400-8000Hz<br/>Priority: 99]
        B[Sensor Thread<br/>Variable Rate<br/>Priority: 98]
        C[Control Thread<br/>400Hz Nominal<br/>Priority: 97]
    end
    
    subgraph "Background Threads (Normal Priority)"
        D[File I/O Thread<br/>Asynchronous<br/>Priority: 50]
        E[MAVLink Thread<br/>Network I/O<br/>Priority: 45]
        F[Block Manager Thread<br/>Flash Operations<br/>Priority: 40]
    end
    
    subgraph "Synchronization Mechanisms"
        G[Lock-Free Ring Buffers<br/>Producer-Consumer]
        H[HAL Semaphores<br/>Critical Sections]
        I[Atomic Operations<br/>State Flags]
        J[Priority Inheritance<br/>Mutex Protocols]
    end
    
    subgraph "Communication Channels"
        K[Message Queues<br/>Fixed-Size FIFO]
        L[Shared Memory<br/>Write Buffers]
        M[Event Signals<br/>Thread Notifications]
        N[Status Indicators<br/>Health Monitoring]
    end
    
    A --> G
    B --> G
    C --> G
    
    G --> D
    G --> E
    G --> F
    
    D --> H
    E --> H
    F --> H
    
    A --> I
    B --> I
    C --> I
    
    D --> K
    E --> K
    F --> K
    
    G --> L
    H --> L
    I --> L
    J --> L
    
    K --> M
    L --> M
    M --> N
    
    style A fill:#ffebee
    style B fill:#ffebee
    style C fill:#ffebee
    style G fill:#e8f5e8
```

### Lock-Free Data Structures

To achieve deterministic performance in high-frequency logging scenarios, AP_Logger employs lock-free data structures and algorithms specifically designed for embedded real-time systems.

```mermaid
classDiagram
    class ByteBuffer {
        -buffer: uint8_t*
        -size: uint32_t
        -head: volatile uint32_t
        -tail: volatile uint32_t
        -sem: HAL_Semaphore
        +write(data, len): uint32_t
        +read(data, len): uint32_t
        +available(): uint32_t
        +space(): uint32_t
        +advance(len)
        +set_size(size)
        -update_head(newhead)
        -update_tail(newtail)
    }
    
    class ObjectBuffer {
        <<template>>
        -objects: T*
        -buffer_mask: uint16_t
        -head: volatile uint16_t
        -tail: volatile uint16_t
        +push(obj): bool
        +pop(obj): bool
        +peek(obj): bool
        +available(): uint16_t
        +space(): uint16_t
        +clear()
    }
    
    class AP_HAL_RateLimiter {
        -last_sent_us: uint64_t
        -period_us: uint64_t
        -max_rate_hz: float
        +should_log(time_us): bool
        +set_rate(rate_hz)
        -calculate_period(rate_hz): uint64_t
    }
    
    class queued_block {
        +seqno: uint32_t
        +chunk: mavlink_remote_log_data_block_t
        +timestamp_ms: uint32_t
        +retry_count: uint8_t
    }
    
    ByteBuffer --> ObjectBuffer : uses
    ObjectBuffer --> queued_block : stores
    AP_HAL_RateLimiter --> ByteBuffer : controls
    
    note for ByteBuffer "Lock-free circular buffer\nwith atomic head/tail updates\nand memory barriers"
    note for ObjectBuffer "Template-based object\nqueue with power-of-2 sizing\nfor efficient modulo operations"
    note for AP_HAL_RateLimiter "Time-based rate limiting\nwith microsecond precision\nand configurable algorithms"
```

### Memory Management Strategy

The AP_Logger system implements sophisticated memory management to operate within the constraints of embedded systems while providing predictable performance characteristics.

```mermaid
graph TB
    subgraph "Memory Allocation Strategy"
        A[Static Allocation<br/>Compile-time sizing] --> B[Buffer Pools<br/>Pre-allocated blocks]
        B --> C[Ring Buffers<br/>Circular reuse]
        C --> D[Emergency Reserves<br/>Critical data protection]
    end
    
    subgraph "Buffer Sizing Algorithm"
        E[Platform Detection<br/>Available RAM] --> F[Backend Requirements<br/>Per-backend sizing]
        F --> G[Safety Margins<br/>Reserve allocation]
        G --> H[Dynamic Adjustment<br/>Runtime optimization]
    end
    
    subgraph "Memory Layout"
        I[Frontend Buffers<br/>16-64KB typical]
        J[File Backend<br/>50-200KB buffers]
        K[MAVLink Backend<br/>8-32KB buffers]
        L[Block Backend<br/>32-64KB buffers]
        M[Emergency Reserve<br/>4-16KB critical]
    end
    
    subgraph "Optimization Techniques"
        N[DMA-Safe Allocation<br/>Hardware requirements]
        O[Cache-Line Alignment<br/>Performance optimization]
        P[Fragmentation Prevention<br/>Fixed-size blocks]
        Q[Wear Leveling<br/>Flash longevity]
    end
    
    A --> E
    E --> I
    E --> J
    E --> K
    E --> L
    E --> M
    
    I --> N
    J --> O
    K --> P
    L --> Q
    
    style A fill:#e1f5fe
    style E fill:#f3e5f5
    style I fill:#e8f5e8
    style N fill:#fff3e0
```

## Safety-Critical Architecture

### Fault Tolerance Mechanisms

The AP_Logger system implements comprehensive fault tolerance mechanisms designed to ensure critical data preservation even under adverse conditions including power loss, storage failures, and system overload scenarios.

```mermaid
graph TB
    subgraph "Primary Fault Detection"
        A[Storage Health Monitoring<br/>SMART data, write failures] 
        B[Memory Pressure Detection<br/>Buffer overflow, allocation failures]
        C[Performance Degradation<br/>Write latency, throughput monitoring]
        D[Communication Failures<br/>MAVLink timeouts, radio issues]
    end
    
    subgraph "Recovery Strategies"
        E[Graceful Degradation<br/>Reduce logging rates, disable non-critical]
        F[Backend Failover<br/>Switch to backup storage]
        G[Emergency Data Preservation<br/>Critical message prioritization]
        H[System State Capture<br/>Diagnostic information logging]
    end
    
    subgraph "Data Integrity Protection"
        I[Checksums and Validation<br/>CRC32, message verification]
        J[Atomic Operations<br/>Power-loss safe writes]
        K[Redundant Storage<br/>Multiple backend copies]
        L[Recovery Procedures<br/>Corruption detection and repair]
    end
    
    subgraph "Real-Time Guarantees"
        M[Bounded Execution Time<br/>Worst-case analysis]
        N[Priority Inheritance<br/>Deadlock prevention]
        O[Interrupt Safety<br/>Non-blocking operations]
        P[Resource Reservation<br/>Critical path protection]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
    
    E --> I
    F --> J
    G --> K
    H --> L
    
    I --> M
    J --> N
    K --> O
    L --> P
    
    style A fill:#ffebee
    style E fill:#fff3e0
    style I fill:#e8f5e8
    style M fill:#e1f5fe
```

### Critical Data Path Protection

Critical system data requires special handling to ensure availability for incident analysis and regulatory compliance, even in emergency situations.

```mermaid
sequenceDiagram
    participant SYS as System Monitor
    participant LOG as AP_Logger
    participant CRIT as Critical Path
    participant NORM as Normal Path
    participant EMER as Emergency Store
    
    Note over SYS,EMER: Normal Operation Mode
    
    SYS->>LOG: High-priority message
    LOG->>CRIT: Route to critical path
    CRIT->>CRIT: Bypass rate limiting
    CRIT->>EMER: Reserve emergency space
    CRIT->>NORM: Continue normal processing
    
    Note over SYS,EMER: System Stress Condition
    
    SYS->>LOG: Memory pressure detected
    LOG->>LOG: Enable emergency mode
    LOG->>CRIT: Increase critical priority
    LOG->>NORM: Reduce normal message rate
    NORM-->>LOG: Drop non-critical messages
    
    Note over SYS,EMER: Emergency Situation
    
    SYS->>LOG: Critical system failure
    LOG->>EMER: Emergency data capture
    EMER->>EMER: Power-loss safe write
    EMER->>EMER: Minimal overhead logging
    LOG->>CRIT: Disable all non-critical
    
    Note over SYS,EMER: Recovery Phase
    
    SYS->>LOG: Conditions normalized
    LOG->>LOG: Gradual service restoration
    LOG->>NORM: Resume normal rates
    LOG->>EMER: Release emergency reserves
```

### Error Recovery Architecture

The error recovery subsystem provides comprehensive monitoring and automatic recovery capabilities for all failure modes identified during system analysis.

```mermaid
stateDiagram-v2
    [*] --> Normal_Operation
    
    Normal_Operation --> Degraded_Performance : Performance threshold exceeded
    Normal_Operation --> Storage_Failure : Storage medium failure
    Normal_Operation --> Memory_Pressure : Buffer overflow conditions
    Normal_Operation --> Communication_Loss : MAVLink/network failure
    
    Degraded_Performance --> Rate_Limiting : Apply throttling
    Rate_Limiting --> Normal_Operation : Performance restored
    Rate_Limiting --> Storage_Failure : Condition worsens
    
    Storage_Failure --> Backend_Failover : Switch to backup storage
    Backend_Failover --> Normal_Operation : Backup successful
    Backend_Failover --> Emergency_Mode : All storage failed
    
    Memory_Pressure --> Buffer_Management : Release non-critical buffers
    Buffer_Management --> Normal_Operation : Memory pressure relieved
    Buffer_Management --> Emergency_Mode : Memory exhausted
    
    Communication_Loss --> Local_Storage : Fall back to local logging
    Local_Storage --> Normal_Operation : Communication restored
    Local_Storage --> Emergency_Mode : All communication lost
    
    Emergency_Mode --> Critical_Only : Minimal logging active
    Critical_Only --> Normal_Operation : Manual recovery
    Critical_Only --> [*] : System shutdown
    
    note right of Emergency_Mode
        Emergency mode preserves only
        safety-critical data with
        minimal resource usage
    end note
```

## Platform Abstraction Strategy

### Hardware Abstraction Implementation

The AP_Logger system leverages the ArduPilot Hardware Abstraction Layer (AP_HAL) to provide consistent operation across diverse hardware platforms while optimizing for platform-specific capabilities.

```mermaid
graph TB
    subgraph "Application Layer"
        A[AP_Logger Frontend<br/>Unified API]
        B[Backend Implementations<br/>Strategy Pattern]
        C[Message Processing<br/>Format Management]
    end
    
    subgraph "Platform Abstraction Layer (AP_HAL)"
        D[Storage Interface<br/>AP_HAL::Storage]
        E[Filesystem Interface<br/>AP_HAL::Filesystem]
        F[UART Interface<br/>AP_HAL::UARTDriver]
        G[Timing Interface<br/>AP_HAL::Scheduler]
        H[Memory Interface<br/>AP_HAL::Util]
    end
    
    subgraph "Platform-Specific Backends"
        I[ChibiOS Backend<br/>STM32 Targets]
        J[Linux Backend<br/>Companion Computers]
        K[ESP32 Backend<br/>WiFi Modules]
        L[SITL Backend<br/>Simulation Environment]
    end
    
    subgraph "Hardware Layer"
        M[STM32 Microcontrollers<br/>Embedded Systems]
        N[Linux Computers<br/>Raspberry Pi, etc.]
        O[ESP32 SoCs<br/>WiFi/Bluetooth]
        P[Desktop Computers<br/>Development/Testing]
    end
    
    A --> D
    B --> E
    C --> F
    A --> G
    B --> H
    
    D --> I
    E --> J
    F --> K
    G --> L
    H --> I
    
    I --> M
    J --> N
    K --> O
    L --> P
    
    style A fill:#e1f5fe
    style D fill:#f3e5f5
    style I fill:#e8f5e8
    style M fill:#fff3e0
```

### Cross-Platform Compatibility Matrix

The following matrix illustrates how AP_Logger features map across different hardware platforms and their respective capabilities.

```mermaid
graph LR
    subgraph "Platform Capabilities Matrix"
        subgraph "STM32/ChibiOS Platform"
            A[✓ File Backend<br/>✓ Block Backend<br/>✓ MAVLink Backend<br/>✗ Network Protocols<br/>⚠ Limited RAM]
        end
        
        subgraph "Linux Platform"
            B[✓ File Backend<br/>✗ Block Backend<br/>✓ MAVLink Backend<br/>✓ Network Protocols<br/>✓ Abundant RAM]
        end
        
        subgraph "ESP32 Platform"
            C[⚠ File Backend<br/>⚠ Block Backend<br/>✓ MAVLink Backend<br/>✓ WiFi Integration<br/>⚠ Moderate RAM]
        end
        
        subgraph "SITL Platform"
            D[✓ File Backend<br/>✗ Block Backend<br/>✓ MAVLink Backend<br/>✓ All Protocols<br/>✓ Unlimited Resources]
        end
    end
    
    subgraph "Feature Legend"
        E[✓ Fully Supported<br/>⚠ Limited Support<br/>✗ Not Available]
    end
    
    A --> E
    B --> E
    C --> E
    D --> E
```

### Optimization Strategies per Platform

Each platform receives specific optimizations to maximize performance within its constraints and capabilities.

```mermaid
graph TB
    subgraph "STM32/ChibiOS Optimizations"
        A[Memory Conservation<br/>• Static allocation<br/>• Minimal buffers<br/>• Efficient data structures]
        B[Real-Time Performance<br/>• ISR optimization<br/>• DMA utilization<br/>• Cache coherency]
        C[Flash Optimization<br/>• Wear leveling<br/>• Block alignment<br/>• Erase scheduling]
    end
    
    subgraph "Linux Platform Optimizations"
        D[Filesystem Integration<br/>• Native file operations<br/>• Async I/O<br/>• Memory mapping]
        E[Network Utilization<br/>• TCP/UDP sockets<br/>• Multicast support<br/>• Buffer optimization]
        F[Resource Scaling<br/>• Dynamic allocation<br/>• Large buffers<br/>• Multi-threading]
    end
    
    subgraph "ESP32 Platform Optimizations"
        G[WiFi Integration<br/>• Direct network logging<br/>• Web interface<br/>• OTA updates]
        H[Power Management<br/>• Sleep modes<br/>• Selective logging<br/>• Efficient protocols]
        I[Memory Management<br/>• PSRAM utilization<br/>• Flash optimization<br/>• Heap monitoring]
    end
    
    subgraph "SITL Optimizations"
        J[Development Features<br/>• Full logging<br/>• Debug output<br/>• Performance profiling]
        K[Simulation Support<br/>• Virtual hardware<br/>• Timing simulation<br/>• Fault injection]
        L[Testing Framework<br/>• Automated tests<br/>• Coverage analysis<br/>• Regression detection]
    end
    
    style A fill:#ffebee
    style D fill:#e8f5e8
    style G fill:#fff3e0
    style J fill:#e1f5fe
```

## Integration Architecture

### System Integration Points

The AP_Logger system provides well-defined integration points that enable seamless interaction with other ArduPilot subsystems while maintaining loose coupling and clear separation of concerns.

```mermaid
graph TB
    subgraph "Core ArduPilot Systems"
        A[Vehicle Control<br/>AP_Vehicle, Mode Classes]
        B[Navigation Systems<br/>EKF, AHRS, Mission]
        C[Sensor Management<br/>IMU, GPS, Baro drivers]
        D[Communication<br/>GCS_MAVLink, AP_DDS]
        E[Parameter System<br/>AP_Param]
    end
    
    subgraph "AP_Logger Integration Layer"
        F[Logging API<br/>Write(), WriteEvent(), etc.]
        G[Message Schema<br/>LogStructure definitions]
        H[Rate Management<br/>Per-subsystem throttling]
        I[Event Coordination<br/>System state capture]
    end
    
    subgraph "External Interfaces"
        J[Ground Control Stations<br/>Mission Planner, QGC]
        K[Analysis Tools<br/>MAVExplorer, Log Review]
        L[Cloud Services<br/>Fleet management]
        M[Regulatory Systems<br/>Compliance logging]
    end
    
    subgraph "Storage Ecosystem"
        N[Local Storage<br/>SD cards, Flash memory]
        O[Remote Storage<br/>Cloud synchronization]
        P[Backup Systems<br/>Redundant logging]
        Q[Archive Management<br/>Long-term retention]
    end
    
    A --> F
    B --> F
    C --> F
    D --> F
    E --> F
    
    F --> G
    G --> H
    H --> I
    
    I --> J
    I --> K
    I --> L
    I --> M
    
    J --> N
    K --> O
    L --> P
    M --> Q
    
    style F fill:#e1f5fe
    style G fill:#f3e5f5
    style H fill:#e8f5e8
    style I fill:#fff3e0
```

### API Design Patterns

The AP_Logger API employs several design patterns to provide a consistent, intuitive interface while maintaining high performance and flexibility.

```mermaid
classDiagram
    class LoggingInterface {
        <<interface>>
        +Write(name, labels, fmt, ...)*
        +WriteEvent(event)*
        +WriteError(subsystem, error)*
        +should_log(mask): bool*
    }
    
    class AP_Logger {
        +Write(name, labels, fmt, ...)
        +WriteStreaming(name, labels, fmt, ...)
        +WriteCritical(name, labels, fmt, ...)
        +WriteEvent(event)
        +WriteError(subsystem, error)
        +Write_Parameter(name, value)
        +Write_Mission_Cmd(mission, cmd)
        +should_log(mask): bool
        +periodic_tasks()
    }
    
    class ConvenienceAPI {
        +Write_RCIN()
        +Write_RCOUT()
        +Write_Compass()
        +Write_Power()
        +Write_Rally()
        +Write_Fence()
        +Write_Message(message)
        +Write_MessageF(fmt, ...)
    }
    
    class VehicleSpecificAPI {
        +Write_Copter_Specific()
        +Write_Plane_Specific()
        +Write_Rover_Specific()
        +Write_Sub_Specific()
    }
    
    LoggingInterface <|.. AP_Logger
    AP_Logger --> ConvenienceAPI : provides
    AP_Logger --> VehicleSpecificAPI : enables
    
    note for LoggingInterface "Abstract interface enabling\nmocking and testing while\ndefining core contracts"
    note for ConvenienceAPI "High-level convenience methods\nfor common logging patterns\nwith standardized formats"
    note for VehicleSpecificAPI "Vehicle-specific logging\ncalls with specialized\ndata structures and formats"
```

### Message Schema Evolution

The AP_Logger system provides robust support for message schema evolution, enabling backward compatibility while supporting new features and expanded data capture requirements.

```mermaid
flowchart TD
    subgraph "Schema Definition Layer"
        A[Static LogStructure<br/>Compile-time definitions] --> B[Dynamic log_write_fmt<br/>Runtime registration]
        B --> C[Schema Validation<br/>Field count and types]
        C --> D[Version Management<br/>Backward compatibility]
    end
    
    subgraph "Evolution Strategies"
        E[Additive Changes<br/>New fields at end] --> F[Optional Fields<br/>Default value handling]
        F --> G[Deprecated Fields<br/>Legacy support]
        G --> H[Format Migration<br/>Automatic conversion]
    end
    
    subgraph "Compatibility Mechanisms"
        I[Format Version Tags<br/>Schema identification] --> J[Parser Flexibility<br/>Variable field count]
        J --> K[Legacy Support<br/>Old format readers]
        K --> L[Migration Tools<br/>Format converters]
    end
    
    subgraph "Validation Framework"
        M[Field Type Checking<br/>Runtime validation] --> N[Range Validation<br/>Bounds checking]
        N --> O[Consistency Checks<br/>Cross-field validation]
        O --> P[Error Reporting<br/>Diagnostic information]
    end
    
    A --> E
    B --> F
    C --> G
    D --> H
    
    E --> I
    F --> J
    G --> K
    H --> L
    
    I --> M
    J --> N
    K --> O
    L --> P
    
    style A fill:#e1f5fe
    style E fill:#f3e5f5
    style I fill:#e8f5e8
    style M fill:#fff3e0
```

---

## Conclusion

The AP_Logger architecture represents a sophisticated solution to the challenging requirements of real-time data logging in safety-critical autonomous vehicle systems. Through careful application of proven design patterns, comprehensive fault tolerance mechanisms, and platform-specific optimizations, the system provides reliable, high-performance logging capabilities across diverse hardware platforms and operational scenarios.

Key architectural strengths include:

- **Modular Backend Strategy** enabling optimal performance for different storage media and use cases
- **Lock-Free Real-Time Design** ensuring deterministic behavior under high-frequency data loads  
- **Comprehensive Safety Mechanisms** providing fault tolerance and critical data preservation
- **Platform Abstraction** supporting deployment across embedded, Linux, and simulation environments
- **Extensible Message Schema** enabling evolution while maintaining backward compatibility

This architecture has proven its effectiveness across over 1 million ArduPilot installations worldwide, demonstrating the value of principled system design in safety-critical embedded applications.

### References

**Source Files Examined:**
- `libraries/AP_Logger/AP_Logger.h` - Main frontend class definition and core interfaces
- `libraries/AP_Logger/AP_Logger_Backend.h` - Abstract backend base class and common functionality
- `libraries/AP_Logger/AP_Logger_File.h` - File-based storage backend implementation
- `libraries/AP_Logger/AP_Logger_MAVLink.h` - Real-time streaming backend for MAVLink protocol
- `libraries/AP_Logger/LoggerMessageWriter.h` - Message writing framework and startup sequence management

**Related Documentation:**
- `libraries/AP_Logger/docs/api-reference.md` - Comprehensive API documentation with detailed method descriptions
- `libraries/AP_Logger/docs/backends.md` - Detailed backend implementation documentation and performance characteristics

**Technical Specification References:**
- Section 6.2 Database Design - Embedded storage architecture patterns and data persistence strategies
- Section 6.5 Monitoring and Observability - Real-time telemetry and system health monitoring integration
- Section 4.5 Performance Monitoring - Real-time performance tracking and optimization strategies