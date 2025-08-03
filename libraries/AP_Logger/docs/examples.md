# AP_Logger Examples and Tutorials

## Table of Contents

1. [Introduction](#introduction)
2. [Getting Started](#getting-started)
3. [Basic Logging Example](#basic-logging-example)
4. [Comprehensive Data Types Example](#comprehensive-data-types-example)
5. [Performance Testing and Benchmarking](#performance-testing-and-benchmarking)
6. [Platform-Specific Considerations](#platform-specific-considerations)
7. [Common Usage Patterns](#common-usage-patterns)
8. [Advanced Logging Scenarios](#advanced-logging-scenarios)
9. [Troubleshooting](#troubleshooting)
10. [Reference](#reference)

## Introduction

The AP_Logger system provides high-performance, type-safe binary logging for ArduPilot. This document provides comprehensive examples and tutorials for using the AP_Logger system, from basic setup to advanced logging scenarios.

The examples included in the `libraries/AP_Logger/examples/` directory demonstrate:
- **AP_Logger_test**: Basic setup, performance measurement, and Write API usage
- **AP_Logger_AllTypes**: Comprehensive demonstration of all supported data types

## Getting Started

### Prerequisites

Before working with AP_Logger examples, ensure you have:

1. **Development Environment**: ArduPilot development environment setup
2. **Hardware Platform**: Supported flight controller or SITL simulation
3. **Storage Backend**: Configured storage (SD card, DataFlash, or filesystem)

### Core Components

Every AP_Logger implementation requires these core components:

```cpp
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

class MyLogger : public AP_HAL::HAL::Callbacks {
public:
    void setup() override;
    void loop() override;
    
private:
    AP_Int32 log_bitmask;
    AP_Logger logger;
    AP_Scheduler scheduler;
};
```

## Basic Logging Example

### Simple Message Logging

Start with the most basic logging operations using the `AP_Logger_test` example as a foundation:

```cpp
// Define a custom log message structure
#define LOG_TEST_MSG 1
struct PACKED log_Test {
    LOG_PACKET_HEADER;
    uint16_t v1, v2, v3, v4;
    int32_t  l1, l2;
};

// Register the message structure
static const struct LogStructure log_structure[] = {
    LOG_COMMON_STRUCTURES,
    { LOG_TEST_MSG, sizeof(log_Test),       
      "TEST",
      "HHHHii",
      "V1,V2,V3,V4,L1,L2",
      "------",
      "------"
    }
};
```

### Format String Reference

The format string uses single-character codes to specify data types:

| Code | C Type | Description |
|------|--------|-------------|
| `H` | `uint16_t` | 16-bit unsigned integer |
| `h` | `int16_t` | 16-bit signed integer |
| `I` | `uint32_t` | 32-bit unsigned integer |
| `i` | `int32_t` | 32-bit signed integer |
| `f` | `float` | 32-bit floating point |
| `d` | `double` | 64-bit floating point |
| `Q` | `uint64_t` | 64-bit unsigned integer |
| `q` | `int64_t` | 64-bit signed integer |

### Basic Setup and Initialization

```cpp
void MyLogger::setup(void)
{
    hal.console->printf("Logger Test 1.0\n");
    
    // Enable all logging
    log_bitmask.set((uint32_t)-1);
    
    // Initialize logger with message structures
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
    
    // Set vehicle armed state to enable logging
    logger.set_vehicle_armed(true);
    
    // Write initial message
    logger.Write_Message("Logger Test Started");
}
```

### Writing Log Data

```cpp
void write_test_data() {
    // Method 1: Using structured WriteBlock
    struct log_Test pkt = {
        LOG_PACKET_HEADER_INIT(LOG_TEST_MSG),
        v1    : 2000,
        v2    : 2001,
        v3    : 2002,
        v4    : 2003,
        l1    : 5000,
        l2    : 16268
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
    
    // Method 2: Using Write API with format string
    logger.Write("TEST",
                 "TimeUS,V1,V2,V3,V4,L1,L2",
                 "QHHHHii",
                 AP_HAL::micros64(),
                 2000, 2001, 2002, 2003, 5000, 16268);
}
```

## Comprehensive Data Types Example

The `AP_Logger_AllTypes` example demonstrates logging all supported data types. This section breaks down the comprehensive data type support.

### All Supported Data Types

```cpp
struct PACKED log_TYP1 {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    int16_t    a[32];    // Array of 32 16-bit integers
    int8_t     b;        // 8-bit signed integer
    uint8_t    B;        // 8-bit unsigned integer
    int16_t    h;        // 16-bit signed integer
    uint16_t   H;        // 16-bit unsigned integer
    int32_t    i;        // 32-bit signed integer
    uint32_t   I;        // 32-bit unsigned integer
    float      f;        // 32-bit floating point
    double     d;        // 64-bit floating point
    char       n[4];     // Fixed-length char array
    char       N[16];    // 16-character string
    char       Z[64];    // 64-character string
};
```

### Format String for Complex Types

```cpp
#define TYP1_FMT "QabBhHiIfdnNZ"
#define TYP1_LBL "TimeUS,a,b,B,h,H,i,I,f,d,n,N,Z"

static const struct LogStructure log_structure[] = {
    { LOG_TYP1_MSG,
      sizeof(log_TYP1),
      "TYP1",
      TYP1_FMT,
      TYP1_LBL,
      "s------------",  // Units
      "F------------"   // Multipliers
    }
};
```

### Advanced Data Types

```cpp
struct PACKED log_TYP2 {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    int16_t   c;   // int16_t * 100 (scaled value)
    uint16_t  C;   // uint16_t * 100 (scaled value)
    int32_t   e;   // int32_t * 100 (scaled value)
    uint32_t  E;   // uint32_t * 100 (scaled value)
    int32_t   L;   // latitude/longitude (special encoding)
    uint8_t   M;   // flight mode
    int64_t   q;   // 64-bit signed integer
    uint64_t  Q;   // 64-bit unsigned integer
    Float16_t g;   // 16-bit floating point
};
```

### Writing Complex Data

```cpp
void Log_Write_TypeMessages() {
    // Initialize array data
    const int16_t a[32] = { -32768, 32767, 1, -1, 0, 19 };
    
    // Create Float16_t value
    Float16_t f16;
    f16.set(13.54f);
    
    // Write using structured approach
    struct log_TYP1 typ1{
        LOG_PACKET_HEADER_INIT(LOG_TYP1_MSG),
        time_us : AP_HAL::micros64(),
        a : { -32768, 32767, 1, -1, 0, 19 },
        b : -17,
        B : 42,
        h : -12372,
        H : 19812,
        i : -98234729,
        I : 74627293,
        f : 35.87654,
        d : 67.7393274658293,
        n : { 'A', 'B', 'C', 'D' },
        N : { 'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P' },
        Z : { /* 64-character array */ }
    };
    
    if (!logger.WriteBlock_first_succeed(&typ1, sizeof(typ1))) {
        hal.console->printf("Failed to write TYP1 message\n");
    }
    
    // Write using Write API
    logger.Write("TYP3",
                 TYP1_LBL,
                 TYP1_FMT,
                 AP_HAL::micros64(),
                 a,                    // Array
                 -17,                  // int8_t
                 42,                   // uint8_t
                 -12372,              // int16_t
                 19812,               // uint16_t
                 -98234729,           // int32_t
                 74627293,            // uint32_t
                 35.87654f,           // float
                 67.7393274658293,    // double
                 "ABCD",              // char[4]
                 "ABCDEFGHIJKLMNOP",  // char[16]
                 "ABCDEFGHIJKLMNOPABCDEFGHIJKLMNOPABCDEFGHIJKLMNOPABCDEFGHIJKLMNOP" // char[64]
    );
}
```

### Handling Special Values

```cpp
void write_special_values() {
    // Write NaN values for invalid data
    logger.Write("NANS", 
                 "f,d,bf,bd", 
                 "fdfd",  
                 logger.quiet_nanf(),  // NaN float
                 logger.quiet_nan(),   // NaN double
                 NAN,                  // Standard NaN
                 NAN);
}
```

## Performance Testing and Benchmarking

The `AP_Logger_test` example includes performance measurement techniques essential for optimizing logging performance.

### Performance Measurement Setup

```cpp
#define NUM_PACKETS 500

void performance_test() {
    uint32_t total_micros = 0;
    uint16_t i;
    
    hal.console->printf("Writing %d packets for performance test...\n", NUM_PACKETS);
    
    for (i = 0; i < NUM_PACKETS; i++) {
        uint32_t start = AP_HAL::micros();
        
        struct log_Test pkt = {
            LOG_PACKET_HEADER_INIT(LOG_TEST_MSG),
            v1    : (uint16_t)(2000 + i),
            v2    : (uint16_t)(2001 + i),
            v3    : (uint16_t)(2002 + i),
            v4    : (uint16_t)(2003 + i),
            l1    : (int32_t)(i * 5000),
            l2    : (int32_t)(i * 16268)
        };
        
        logger.WriteBlock(&pkt, sizeof(pkt));
        
        total_micros += AP_HAL::micros() - start;
        hal.scheduler->delay(20);  // Controlled spacing
    }
    
    hal.console->printf("Average write time %.1f usec/byte\n", 
                       (double)total_micros/((double)i*sizeof(struct log_Test)));
}
```

### Rate Analysis Output

Enable debug output to analyze data rates for different logging frequencies:

```cpp
#ifdef DEBUG_RATES
void analyze_data_rates() {
    hal.console->printf("| Type | Size | 10Hz(bs) | 25Hz(bs) | 400Hz(Kbs) |\n");
    for (uint16_t i = 0; i < ARRAY_SIZE(log_structure); i++) {
        LogStructure log = log_structure[i];
        hal.console->printf("| %-6s | %3d | %4d | %4d | %2dk |\n", 
                           log.name, 
                           log.msg_len,
                           log.msg_len * 10,      // Bytes/sec at 10Hz
                           log.msg_len * 25,      // Bytes/sec at 25Hz
                           log.msg_len * 400 / 1000); // Kbytes/sec at 400Hz
    }
}
#endif
```

### Critical vs Normal Priority

```cpp
void test_priority_logging() {
    uint64_t now = AP_HAL::micros64();
    
    // Normal priority logging
    logger.Write("NORM",
                 "TimeUS,Value",
                 "sm",
                 "F0",
                 "Qf",
                 now,
                 -1.5673);
    
    // Critical priority logging (higher priority, may preempt other writes)
    logger.WriteCritical("CRIT",
                        "TimeUS,CriticalValue",
                        "sm",
                        "F0",
                        "Qf",
                        now,
                        17.3);
}
```

### Performance Monitoring

```cpp
void monitor_logger_performance() {
    // Check buffer space availability
    if (logger.bufferspace_available() < 1024) {
        hal.console->printf("Warning: Low logger buffer space\n");
    }
    
    // Check if logging is keeping up
    if (logger.logging_failed()) {
        hal.console->printf("Warning: Logging backend failed\n");
    }
    
    // Verify logging is active
    if (!logger.logging_started()) {
        hal.console->printf("Warning: Logging not started\n");
    }
}
```

## Platform-Specific Considerations

Different platforms require different handling for optimal performance and compatibility.

### Flush Behavior by Platform

```cpp
void platform_specific_flush(AP_Logger &_logger) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    // SITL and Linux: Direct flush available
    _logger.flush();
#else
    // Embedded platforms: flush not available, use timed delay
    // On embedded systems, flush() would be dangerous as it could block
    // the control loops. Instead, we wait for the background I/O to complete
    hal.scheduler->delay(3000);  // Wait for background I/O (typically 2s)
#endif
}
```

### Platform-Specific Buffer Sizing

```cpp
void configure_platform_buffers() {
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_192
    // High-memory platforms: larger buffers
    logger.set_file_bufsize(32768);    // 32KB buffer
#elif HAL_MEM_CLASS >= HAL_MEM_CLASS_64
    // Medium-memory platforms: moderate buffers
    logger.set_file_bufsize(16384);    // 16KB buffer
#else
    // Low-memory platforms: minimal buffers
    logger.set_file_bufsize(8192);     // 8KB buffer
#endif
}
```

### Storage Backend Detection

```cpp
void detect_storage_backend() {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    hal.console->printf("Platform: SITL - Using filesystem backend\n");
#elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    hal.console->printf("Platform: Linux - Using filesystem backend\n");
#elif defined(HAL_LOGGING_DATAFLASH_ENABLED)
    hal.console->printf("Platform: Embedded - Using DataFlash backend\n");
#else
    hal.console->printf("Platform: Embedded - Using filesystem backend\n");
#endif
}
```

### Memory Management by Platform

```cpp
void platform_memory_management() {
#if AP_FILESYSTEM_LITTLEFS_ENABLED
    // LittleFS: Special chunk size considerations
    #define LOGGER_PAGE_SIZE 2048
#else
    // Standard filesystem: Standard page size
    #define LOGGER_PAGE_SIZE 4096
#endif

#ifdef HAL_BUILD_AP_PERIPH
    // Peripheral builds: Minimal logging
    logger.set_max_num_logs(5);
#else
    // Full autopilot: Standard logging
    logger.set_max_num_logs(100);
#endif
}
```

## Common Usage Patterns

### Pattern 1: Sensor Data Logging

```cpp
void log_sensor_data() {
    // Define sensor data structure
    struct PACKED log_SensorData {
        LOG_PACKET_HEADER;
        uint64_t time_us;
        float temperature;
        float pressure;
        float humidity;
        uint8_t status;
    };
    
    // Log current sensor readings
    struct log_SensorData pkt = {
        LOG_PACKET_HEADER_INIT(LOG_SENSOR_MSG),
        time_us : AP_HAL::micros64(),
        temperature : read_temperature(),
        pressure : read_pressure(),
        humidity : read_humidity(),
        status : get_sensor_status()
    };
    
    logger.WriteBlock(&pkt, sizeof(pkt));
}
```

### Pattern 2: Event-Based Logging

```cpp
void log_system_events() {
    // Log mode changes
    logger.Write("MODE", 
                 "TimeUS,Mode,Reason",
                 "QBB",
                 AP_HAL::micros64(),
                 current_mode,
                 mode_change_reason);
    
    // Log error conditions
    if (system_error_detected()) {
        logger.Write("ERROR",
                     "TimeUS,ErrorCode,Subsystem,Info",
                     "QBBB",
                     AP_HAL::micros64(),
                     error_code,
                     subsystem_id,
                     error_info);
    }
}
```

### Pattern 3: High-Rate Control Loop Logging

```cpp
void log_control_data() {
    // Called from 400Hz control loop
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        logger.Write("ATT",
                     "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw",
                     "Qffffff",
                     AP_HAL::micros64(),
                     desired_roll,
                     actual_roll,
                     desired_pitch,
                     actual_pitch,
                     desired_yaw,
                     actual_yaw);
    }
}
```

### Pattern 4: Mission Data Logging

```cpp
void log_mission_events() {
    // Log waypoint changes
    logger.Write("WAYPOINT",
                 "TimeUS,WP,Lat,Lng,Alt,Command",
                 "QBLLfH",
                 AP_HAL::micros64(),
                 mission_state.current_wp,
                 target_location.lat,
                 target_location.lng,
                 target_location.alt,
                 current_command.id);
}
```

### Pattern 5: Parameter Change Logging

```cpp
void log_parameter_change(const char* name, float old_value, float new_value) {
    logger.Write("PARM",
                 "TimeUS,Name,OldValue,NewValue",
                 "QNff",
                 AP_HAL::micros64(),
                 name,
                 old_value,
                 new_value);
}
```

## Advanced Logging Scenarios

### Conditional Logging Based on Flight Phase

```cpp
class FlightPhaseLogger {
private:
    enum class FlightPhase {
        PREFLIGHT,
        TAKEOFF,
        CRUISE,
        LANDING,
        EMERGENCY
    };
    
    FlightPhase current_phase;
    
public:
    void update_logging_rates() {
        switch (current_phase) {
        case FlightPhase::TAKEOFF:
        case FlightPhase::LANDING:
            // High-rate logging during critical phases
            logger.set_rate_multiplier(4.0f);
            break;
            
        case FlightPhase::EMERGENCY:
            // Maximum logging during emergencies
            logger.set_rate_multiplier(8.0f);
            break;
            
        case FlightPhase::CRUISE:
            // Normal rate during cruise
            logger.set_rate_multiplier(1.0f);
            break;
            
        case FlightPhase::PREFLIGHT:
            // Minimal logging on ground
            logger.set_rate_multiplier(0.1f);
            break;
        }
    }
};
```

### Custom Message Factories

```cpp
class CustomMessageFactory {
public:
    static void write_navigation_data(const NavData& nav) {
        logger.Write("NAV",
                     "TimeUS,PosX,PosY,PosZ,VelX,VelY,VelZ,AccX,AccY,AccZ",
                     "Qfffffffff",
                     AP_HAL::micros64(),
                     nav.position.x, nav.position.y, nav.position.z,
                     nav.velocity.x, nav.velocity.y, nav.velocity.z,
                     nav.acceleration.x, nav.acceleration.y, nav.acceleration.z);
    }
    
    static void write_pid_debug(uint8_t axis, const PID_Info& pid) {
        logger.Write("PIDD",
                     "TimeUS,Axis,Target,Actual,Error,P,I,D,Output",
                     "QBffffffff",
                     AP_HAL::micros64(),
                     axis,
                     pid.target,
                     pid.actual,
                     pid.error,
                     pid.P,
                     pid.I,
                     pid.D,
                     pid.output);
    }
};
```

### Burst Logging for Debug

```cpp
class BurstLogger {
private:
    bool burst_active;
    uint32_t burst_start_ms;
    uint32_t burst_duration_ms;
    
public:
    void start_burst_logging(uint32_t duration_ms) {
        burst_active = true;
        burst_start_ms = AP_HAL::millis();
        burst_duration_ms = duration_ms;
        
        // Enable all debug logging
        logger.set_vehicle_armed(true);
        logger.start_new_log();
        
        hal.console->printf("Started burst logging for %u ms\n", duration_ms);
    }
    
    void update() {
        if (burst_active) {
            if (AP_HAL::millis() - burst_start_ms > burst_duration_ms) {
                stop_burst_logging();
            } else {
                // High-rate debug logging
                log_detailed_state();
            }
        }
    }
    
private:
    void stop_burst_logging() {
        burst_active = false;
        logger.stop_logging();
        hal.console->printf("Burst logging completed\n");
    }
    
    void log_detailed_state() {
        // Log everything at high rate during burst
        logger.Write("DEBUG",
                     "TimeUS,State1,State2,State3,State4",
                     "Qffff",
                     AP_HAL::micros64(),
                     get_debug_state(0),
                     get_debug_state(1),
                     get_debug_state(2),
                     get_debug_state(3));
    }
};
```

### Multi-Backend Logging

```cpp
void setup_multi_backend_logging() {
    // Enable multiple backends simultaneously
    log_bitmask.set(
        (1 << LOG_BACKEND_FILE) |      // File logging to SD card
        (1 << LOG_BACKEND_MAVLINK) |   // MAVLink streaming
        (1 << LOG_BACKEND_BLOCK)       // DataFlash logging
    );
    
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
}
```

## Troubleshooting

### Common Issues and Solutions

#### Issue 1: Logging Not Starting

```cpp
void debug_logging_startup() {
    if (!logger.logging_started()) {
        hal.console->printf("Logging not started. Checking reasons:\n");
        
        if (!logger.WritesEnabled()) {
            hal.console->printf("- Writes not enabled\n");
        }
        
        if (logger.log_pause()) {
            hal.console->printf("- Logging paused\n");
        }
        
        if (!logger.vehicle_is_armed()) {
            hal.console->printf("- Vehicle not armed\n");
            logger.set_vehicle_armed(true);  // Force for testing
        }
    }
}
```

#### Issue 2: Buffer Overruns

```cpp
void monitor_buffer_health() {
    static uint32_t last_check_ms = 0;
    uint32_t now = AP_HAL::millis();
    
    if (now - last_check_ms > 1000) {  // Check every second
        last_check_ms = now;
        
        uint32_t space = logger.bufferspace_available();
        if (space < 1024) {
            hal.console->printf("Warning: Low buffer space: %u bytes\n", space);
            
            // Temporarily reduce logging rate
            logger.set_rate_multiplier(0.5f);
        } else if (space > 4096) {
            // Restore normal rate
            logger.set_rate_multiplier(1.0f);
        }
    }
}
```

#### Issue 3: Storage Issues

```cpp
void check_storage_health() {
    // Check available storage space
    if (logger.card_inserted()) {
        hal.console->printf("Storage card detected\n");
        
        // For file-based logging, check disk space
        uint64_t free_space = logger.disk_space_avail();
        if (free_space < 10485760) {  // Less than 10MB
            hal.console->printf("Warning: Low disk space: %llu bytes\n", 
                               (unsigned long long)free_space);
        }
    } else {
        hal.console->printf("No storage card detected\n");
    }
}
```

### Debug Output Enable

```cpp
#define LOGGER_DEBUG 1

#if LOGGER_DEBUG
    #define LOGGER_PRINTF(fmt, ...) hal.console->printf(fmt, ##__VA_ARGS__)
#else
    #define LOGGER_PRINTF(fmt, ...)
#endif

void debug_write_operation() {
    LOGGER_PRINTF("Writing log message at %llu us\n", 
                  (unsigned long long)AP_HAL::micros64());
    
    // Your logging code here
    
    LOGGER_PRINTF("Write completed, buffer space: %u\n", 
                  logger.bufferspace_available());
}
```

## Reference

### Complete Example Integration

Here's a complete example integrating all the concepts covered:

```cpp
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// Message definitions
#define LOG_SENSOR_MSG 1
#define LOG_CONTROL_MSG 2

struct PACKED log_Sensor {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float temperature;
    float pressure;
    uint8_t status;
};

struct PACKED log_Control {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float desired;
    float actual;
    float output;
};

static const struct LogStructure log_structure[] = {
    LOG_COMMON_STRUCTURES,
    { LOG_SENSOR_MSG, sizeof(log_Sensor),
      "SENS", "Qffb", "TimeUS,Temp,Press,Status", "s??-", "F??-" },
    { LOG_CONTROL_MSG, sizeof(log_Control),
      "CTRL", "Qfff", "TimeUS,Desired,Actual,Output", "s???", "F???" }
};

class ComprehensiveLoggerExample : public AP_HAL::HAL::Callbacks {
public:
    void setup() override;
    void loop() override;

private:
    AP_Int32 log_bitmask;
    AP_Logger logger;
    AP_Scheduler scheduler;
    
    uint32_t last_sensor_log_ms = 0;
    uint32_t last_control_log_ms = 0;
    
    void log_sensor_data();
    void log_control_data();
    void performance_check();
};

void ComprehensiveLoggerExample::setup() {
    hal.console->printf("Comprehensive Logger Example 1.0\n");
    
    // Configure logging
    log_bitmask.set((uint32_t)-1);
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
    logger.set_vehicle_armed(true);
    
    // Log startup
    logger.Write_Message("Comprehensive Logger Started");
    
    hal.console->printf("Setup complete\n");
}

void ComprehensiveLoggerExample::loop() {
    uint32_t now = AP_HAL::millis();
    
    // Log sensor data at 10Hz
    if (now - last_sensor_log_ms > 100) {
        last_sensor_log_ms = now;
        log_sensor_data();
    }
    
    // Log control data at 50Hz
    if (now - last_control_log_ms > 20) {
        last_control_log_ms = now;
        log_control_data();
    }
    
    // Performance monitoring at 1Hz
    static uint32_t last_perf_ms = 0;
    if (now - last_perf_ms > 1000) {
        last_perf_ms = now;
        performance_check();
    }
    
    hal.scheduler->delay(1);
}

void ComprehensiveLoggerExample::log_sensor_data() {
    struct log_Sensor pkt = {
        LOG_PACKET_HEADER_INIT(LOG_SENSOR_MSG),
        time_us : AP_HAL::micros64(),
        temperature : 25.5f + (float)(rand() % 100) / 10.0f,
        pressure : 1013.25f + (float)(rand() % 100) / 100.0f,
        status : 1
    };
    
    logger.WriteBlock(&pkt, sizeof(pkt));
}

void ComprehensiveLoggerExample::log_control_data() {
    float desired = 50.0f;
    float actual = desired + (float)(rand() % 20 - 10) / 10.0f;
    float output = (desired - actual) * 0.5f;
    
    logger.Write("CTRL",
                 "TimeUS,Desired,Actual,Output",
                 "Qfff",
                 AP_HAL::micros64(),
                 desired,
                 actual,
                 output);
}

void ComprehensiveLoggerExample::performance_check() {
    uint32_t space = logger.bufferspace_available();
    hal.console->printf("Buffer space: %u bytes, Logging: %s\n",
                       space,
                       logger.logging_started() ? "Active" : "Inactive");
}

// Required globals
GCS_Dummy _gcs;
static ComprehensiveLoggerExample example;

AP_HAL_MAIN_CALLBACKS(&example);
```

### Key Takeaways

1. **Start Simple**: Begin with basic WriteBlock operations before moving to complex data types
2. **Performance Matters**: Always measure and monitor logging performance impact
3. **Platform Awareness**: Consider platform-specific limitations and optimizations
4. **Buffer Management**: Monitor buffer space and adjust logging rates dynamically
5. **Structured Approach**: Use consistent message structures and naming conventions
6. **Error Handling**: Always check return values and monitor logging health
7. **Testing**: Use the provided examples as templates for your own logging implementations

For additional information, refer to the [API Reference](api-reference.md) and [Integration Guide](integration-guide.md).