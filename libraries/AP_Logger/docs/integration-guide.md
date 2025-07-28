# AP_Logger Integration Guide

## Table of Contents

1. [Introduction](#introduction)
2. [Integration Overview](#integration-overview)
3. [Step-by-Step Integration](#step-by-step-integration)
4. [Vehicle System Integration](#vehicle-system-integration)
5. [Custom Message Integration](#custom-message-integration)
6. [Real-Time Control System Integration](#real-time-control-system-integration)
7. [Backend Configuration](#backend-configuration)
8. [Performance Optimization](#performance-optimization)
9. [Testing and Validation](#testing-and-validation)
10. [Troubleshooting Integration Issues](#troubleshooting-integration-issues)
11. [Advanced Integration Patterns](#advanced-integration-patterns)
12. [Reference Implementation](#reference-implementation)

## Introduction

The AP_Logger system is ArduPilot's high-performance binary logging framework designed for real-time autonomous vehicle control systems. This guide provides comprehensive integration instructions for developers implementing AP_Logger in vehicle systems, custom applications, and sensor subsystems.

### Integration Philosophy

AP_Logger follows these core integration principles:

- **Real-Time Performance**: Zero-copy operations with deterministic timing
- **Type Safety**: Compile-time message validation and structured data logging
- **Platform Independence**: Hardware abstraction enabling cross-platform deployment
- **Scalable Architecture**: Multiple backend support for different storage requirements
- **Safety Critical**: Designed for 99.9% uptime reliability in autonomous vehicle operations

### When to Use This Guide

This integration guide is essential for:

- Vehicle system developers integrating logging into autopilot systems
- Sensor subsystem developers adding custom logging capabilities
- Application developers creating logging-enabled ArduPilot applications
- System integrators optimizing logging performance for specific platforms

## Integration Overview

### System Architecture

AP_Logger implements a layered architecture optimized for embedded real-time systems:

```mermaid
graph TB
    subgraph "Application Layer"
        A1[Vehicle Control Code]
        A2[Sensor Drivers]
        A3[Navigation Systems]
        A4[Mission Planning]
    end
    
    subgraph "AP_Logger Frontend"
        B1[Logger Instance]
        B2[Message Definition]
        B3[Write APIs]
        B4[Rate Control]
    end
    
    subgraph "AP_Logger Backend"
        C1[File Backend]
        C2[DataFlash Backend]
        C3[MAVLink Backend]
        C4[Block Backend]
    end
    
    subgraph "Storage Layer"
        D1[SD Card/LittleFS]
        D2[SPI Flash Memory]
        D3[Network Streaming]
        D4[RAM Buffers]
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> B3
    A4 --> B4
    
    B1 --> C1
    B2 --> C2
    B3 --> C3
    B4 --> C4
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
```

### Integration Dependencies

Core dependencies required for AP_Logger integration:

| Component | Purpose | Include Path |
|-----------|---------|--------------|
| **AP_HAL** | Hardware abstraction layer | `#include <AP_HAL/AP_HAL.h>` |
| **AP_Logger** | Core logging framework | `#include <AP_Logger/AP_Logger.h>` |
| **AP_Param** | Parameter management | `#include <AP_Param/AP_Param.h>` |
| **AP_Scheduler** | Real-time task scheduling | `#include <AP_Scheduler/AP_Scheduler.h>` |
| **LogStructure** | Message format definitions | `#include <AP_Logger/LogStructure.h>` |

### Integration Checklist

Before beginning integration, ensure:

- [ ] ArduPilot development environment setup completed
- [ ] Target platform hardware abstraction layer (HAL) available
- [ ] Storage backend requirements identified (SD card, DataFlash, etc.)
- [ ] Message rate and bandwidth requirements defined
- [ ] Real-time performance constraints documented

## Step-by-Step Integration

### Step 1: Basic Class Integration

Start with the fundamental class structure for AP_Logger integration:

```cpp
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

class MyVehicleSystem : public AP_HAL::HAL::Callbacks {
public:
    void setup() override;
    void loop() override;

private:
    AP_Int32 log_bitmask;          // Logging enable mask
    AP_Logger logger;              // Logger instance
    AP_Scheduler scheduler;        // Real-time scheduler
    
    // Custom logging methods
    void init_logging();
    void periodic_logging();
};
```

### Step 2: Message Structure Definition

Define custom log message structures following ArduPilot conventions:

```cpp
// Message ID enumeration - must be unique within your application
enum CustomLogMessages {
    LOG_VEHICLE_STATE_MSG = 1,     // Vehicle state information
    LOG_SENSOR_DATA_MSG = 2,       // Sensor readings
    LOG_CONTROL_CMD_MSG = 3,       // Control commands
    LOG_NAVIGATION_MSG = 4,        // Navigation data
    LOG_PERFORMANCE_MSG = 5,       // Performance metrics
};

// Vehicle state message structure
struct PACKED log_VehicleState {
    LOG_PACKET_HEADER;             // Required header (3 bytes)
    uint64_t time_us;              // Timestamp in microseconds
    uint8_t  mode;                 // Current flight mode
    uint8_t  armed;                // Armed status (0/1)
    float    battery_voltage;      // Battery voltage (V)
    float    battery_current;      // Battery current (A)
    int32_t  latitude;             // Latitude (degrees * 1E7)
    int32_t  longitude;            // Longitude (degrees * 1E7) 
    float    altitude;             // Altitude above sea level (m)
    uint8_t  gps_status;           // GPS fix status
};

// Sensor data message structure  
struct PACKED log_SensorData {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float    accel_x, accel_y, accel_z;    // Accelerometer (m/s²)
    float    gyro_x, gyro_y, gyro_z;       // Gyroscope (rad/s)
    float    mag_x, mag_y, mag_z;          // Magnetometer (Gauss)
    float    pressure;                      // Barometric pressure (Pa)
    float    temperature;                   // Temperature (°C)
};
```

### Step 3: LogStructure Configuration

Define the message format metadata using the LogStructure format:

```cpp
static const struct LogStructure log_structure[] = {
    // Include standard ArduPilot log structures
    LOG_COMMON_STRUCTURES,
    
    // Vehicle state message definition
    { LOG_VEHICLE_STATE_MSG,
      sizeof(log_VehicleState),
      "VSTA",                       // 4-character message name
      "QBBffLLfB",                 // Format string (see format reference)
      "TimeUS,Mode,Armed,BatV,BatA,Lat,Lng,Alt,GPS",  // Field labels
      "s---vv??m-",                // Units (s=seconds, v=volts, m=meters, etc.)
      "F---000?0"                  // Multipliers (F=1e-6, 0=1e0, etc.)
    },
    
    // Sensor data message definition  
    { LOG_SENSOR_DATA_MSG,
      sizeof(log_SensorData),
      "SENS",                       // 4-character message name  
      "Qfffffffff",                // Format: Q=uint64, f=float
      "TimeUS,AccX,AccY,AccZ,GyrX,GyrY,GyrZ,MagX,MagY,MagZ,Press,Temp",
      "soooEEEGGGPO",              // Units: s=seconds, o=m/s², E=rad/s, G=Gauss, P=Pascal, O=°C
      "F----------0"               // Multipliers: F=1e-6, 0=1e0
    }
};
```

### Step 4: Logger Initialization

Initialize the logger with proper configuration:

```cpp
void MyVehicleSystem::init_logging() {
    hal.console->printf("Initializing AP_Logger integration\n");
    
    // Configure logging bitmask - enable all logging for development
    log_bitmask.set((uint32_t)-1);
    
    // Initialize logger with message structures
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
    
    // Configure vehicle armed state for logging enablement
    logger.set_vehicle_armed(true);
    
    // Write initial startup message
    logger.Write_Message("Vehicle System Started");
    
    // Log system configuration
    logger.Write("INIT",
                 "TimeUS,Version,Platform,Backend",
                 "QnBB", 
                 AP_HAL::micros64(),
                 "V1.0",
                 CONFIG_HAL_BOARD,
                 logger.backend_count());
}

void MyVehicleSystem::setup() {
    hal.console->printf("Vehicle System Setup\n");
    
    // Initialize core systems
    scheduler.init();
    
    // Initialize logging subsystem
    init_logging();
    
    // Register periodic tasks
    scheduler.register_timer_process(FUNCTOR_BIND_MEMBER(&MyVehicleSystem::periodic_logging, void));
    
    hal.console->printf("Setup complete\n");
}
```

### Step 5: Periodic Logging Implementation

Implement regular logging operations with proper timing:

```cpp
void MyVehicleSystem::periodic_logging() {
    static uint32_t last_vehicle_state_ms = 0;
    static uint32_t last_sensor_data_ms = 0;
    
    uint32_t now = AP_HAL::millis();
    
    // Log vehicle state at 10Hz
    if (now - last_vehicle_state_ms >= 100) {
        last_vehicle_state_ms = now;
        log_vehicle_state();
    }
    
    // Log sensor data at 100Hz  
    if (now - last_sensor_data_ms >= 10) {
        last_sensor_data_ms = now;
        log_sensor_data();
    }
}

void MyVehicleSystem::log_vehicle_state() {
    struct log_VehicleState pkt = {
        LOG_PACKET_HEADER_INIT(LOG_VEHICLE_STATE_MSG),
        time_us        : AP_HAL::micros64(),
        mode           : get_flight_mode(),
        armed          : is_armed() ? 1 : 0,
        battery_voltage: get_battery_voltage(),
        battery_current: get_battery_current(),
        latitude       : get_gps_lat() * 1E7,      // Convert to integer degrees
        longitude      : get_gps_lng() * 1E7,      // Convert to integer degrees  
        altitude       : get_altitude_msl(),
        gps_status     : get_gps_status()
    };
    
    // Write structured message block
    if (!logger.WriteBlock(&pkt, sizeof(pkt))) {
        // Handle write failure - may indicate buffer full
        hal.console->printf("Failed to write vehicle state log\n");
    }
}

void MyVehicleSystem::log_sensor_data() {
    // Alternative: Use Write API for dynamic logging
    logger.Write("SENS",
                 "TimeUS,AccX,AccY,AccZ,GyrX,GyrY,GyrZ,MagX,MagY,MagZ,Press,Temp",
                 "Qfffffffff",
                 AP_HAL::micros64(),
                 get_accel_x(), get_accel_y(), get_accel_z(),
                 get_gyro_x(), get_gyro_y(), get_gyro_z(),
                 get_mag_x(), get_mag_y(), get_mag_z(),
                 get_pressure(), get_temperature());
}
```

## Vehicle System Integration

### ArduCopter Integration Pattern

For multirotor vehicle integration, follow this proven pattern:

```cpp
class Copter_Logger_Integration {
private:
    // Logging rate control flags - match vehicle capabilities
    struct {
        uint32_t attitude_fast          : 1;    // 400Hz attitude logging
        uint32_t attitude_med           : 1;    // 50Hz attitude logging  
        uint32_t gps                    : 1;    // GPS position logging
        uint32_t pm                     : 1;    // Performance monitoring
        uint32_t ctrl_tuning           : 1;    // Control loop tuning
        uint32_t navigation_tuning      : 1;    // Navigation tuning
        uint32_t motor_output           : 1;    // Motor output logging
    } log_bitmask_copter;
    
public:
    void copter_logging_init() {
        // Configure copter-specific log message rates
        logger.set_vehicle_armed(copter.motors->armed());
        
        // Enable high-rate logging for critical control data
        if (log_bitmask_copter.attitude_fast) {
            scheduler.register_timer_process(400, 
                FUNCTOR_BIND_MEMBER(&Copter_Logger_Integration::log_attitude_fast, void));
        }
        
        // Medium-rate navigation logging
        if (log_bitmask_copter.gps) {
            scheduler.register_timer_process(5,
                FUNCTOR_BIND_MEMBER(&Copter_Logger_Integration::log_navigation, void));
        }
    }
    
    void log_attitude_fast() {
        // Called at 400Hz from control loop
        if (logger.should_log(MASK_LOG_ATTITUDE_FAST)) {
            const Vector3f &rate_targets = attitude_control->rate_bf_targets();
            const Vector3f &rates_body = ahrs.get_gyro();
            
            logger.Write("RATE",
                         "TimeUS,RDes,R,PDes,P,YDes,Y",
                         "Qffffff",
                         AP_HAL::micros64(),
                         degrees(rate_targets.x), degrees(rates_body.x),
                         degrees(rate_targets.y), degrees(rates_body.y),
                         degrees(rate_targets.z), degrees(rates_body.z));
        }
    }
    
    void log_navigation() {
        // Navigation data at GPS update rate (5Hz typical)
        if (logger.should_log(MASK_LOG_GPS)) {
            const Location &loc = current_loc;
            logger.Write("POS",
                         "TimeUS,Lat,Lng,Alt,RelHome,AltAGL,VelN,VelE,VelD",
                         "QLLfffffffff",
                         AP_HAL::micros64(),
                         loc.lat, loc.lng, loc.alt * 0.01f,
                         current_loc.alt * 0.01f - home.alt * 0.01f,
                         rangefinder_alt_cm * 0.01f,
                         velocity.x, velocity.y, velocity.z);
        }
    }
};
```

### ArduPlane Integration Pattern

Fixed-wing aircraft require different logging priorities:

```cpp
class Plane_Logger_Integration {
public:
    void plane_logging_init() {
        // Plane-specific logging setup
        logger.set_vehicle_armed(arming.is_armed());
        
        // Enable airspeed and navigation logging critical for planes
        scheduler.register_timer_process(25, 
            FUNCTOR_BIND_MEMBER(&Plane_Logger_Integration::log_flight_control, void));
            
        // Log TECS (Total Energy Control System) data
        scheduler.register_timer_process(10,
            FUNCTOR_BIND_MEMBER(&Plane_Logger_Integration::log_tecs, void));
    }
    
    void log_flight_control() {
        // Fixed-wing control surface and airspeed data
        if (logger.should_log(MASK_LOG_ATTITUDE_MED)) {
            logger.Write("CTRL",
                         "TimeUS,NavRoll,Roll,NavPitch,Pitch,ThrOut,RudOut,ThrottleCmd",
                         "Qffffffff",
                         AP_HAL::micros64(),
                         nav_roll_cd * 0.01f,
                         ahrs.roll_sensor * 0.01f, 
                         nav_pitch_cd * 0.01f,
                         ahrs.pitch_sensor * 0.01f,
                         channel_throttle->norm_output(),
                         channel_rudder->norm_output(),
                         throttle_cmd);
        }
    }
    
    void log_tecs() {
        // Total Energy Control System logging for altitude/speed control
        if (logger.should_log(MASK_LOG_TECS)) {
            logger.Write("TECS",
                         "TimeUS,Alt,AltDem,AltErr,ClimbRate,SpdDem,Spd,SpdErr",
                         "Qffffffdf",
                         AP_HAL::micros64(),
                         barometer.get_altitude(),
                         tecs_target_altitude,
                         tecs_altitude_error,
                         tecs_climb_rate,
                         tecs_target_airspeed,
                         airspeed.get_airspeed(),
                         tecs_airspeed_error);
        }
    }
};
```

### Rover Integration Pattern

Ground vehicle logging focuses on path following and obstacle avoidance:

```cpp
class Rover_Logger_Integration {
public:
    void rover_logging_init() {
        // Rover-specific logging initialization
        logger.set_vehicle_armed(arming.is_armed());
        
        // Ground vehicle navigation logging
        scheduler.register_timer_process(20,
            FUNCTOR_BIND_MEMBER(&Rover_Logger_Integration::log_steering, void));
            
        // Obstacle avoidance logging    
        scheduler.register_timer_process(5,
            FUNCTOR_BIND_MEMBER(&Rover_Logger_Integration::log_proximity, void));
    }
    
    void log_steering() {
        // Steering and throttle control data
        if (logger.should_log(MASK_LOG_ATTITUDE_MED)) {
            logger.Write("STEER",
                         "TimeUS,SteerCmd,Steer,ThrCmd,Thr,Lat,Lng,SpeedCmd,Speed",
                         "Qffffffdf",
                         AP_HAL::micros64(),
                         g2.motors.get_steering() * 100.0f,
                         degrees(ahrs.yaw_sensor) * 0.01f,
                         g2.motors.get_throttle() * 100.0f,
                         channel_throttle->norm_output() * 100.0f,
                         current_loc.lat * 1e-7f,
                         current_loc.lng * 1e-7f,
                         control_mode->get_desired_speed(),
                         ground_speed);
        }
    }
    
    void log_proximity() {
        // Obstacle proximity sensor data
        if (logger.should_log(MASK_LOG_PROXIMITY) && g2.proximity.enabled()) {
            logger.Write("PROX",
                         "TimeUS,Health,Dist0,Dist45,Dist90,Dist135,Dist180,Dist225,Dist270,Dist315",
                         "QBffffffff",
                         AP_HAL::micros64(),
                         g2.proximity.get_status(),
                         g2.proximity.distance_to_boundary_in_direction(0),
                         g2.proximity.distance_to_boundary_in_direction(45),
                         g2.proximity.distance_to_boundary_in_direction(90),
                         g2.proximity.distance_to_boundary_in_direction(135),
                         g2.proximity.distance_to_boundary_in_direction(180),
                         g2.proximity.distance_to_boundary_in_direction(225),
                         g2.proximity.distance_to_boundary_in_direction(270),
                         g2.proximity.distance_to_boundary_in_direction(315));
        }
    }
};
```

## Custom Message Integration

### Advanced Message Types

Define sophisticated message structures for complex data logging:

```cpp
// Multi-dimensional array message for sensor arrays
#define LOG_SENSOR_ARRAY_MSG 10
struct PACKED log_SensorArray {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    int16_t  sensor_readings[16];      // Array of 16 sensor readings
    uint8_t  sensor_status[16];        // Status for each sensor
    float    calibration_matrix[9];    // 3x3 calibration matrix
    uint8_t  array_health;             // Overall array health
};

// Variable-length message for text data  
#define LOG_TEXT_MESSAGE_MSG 11
struct PACKED log_TextMessage {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t  severity;                 // Message severity level
    uint8_t  source;                   // Message source ID
    char     message[100];             // Text message content
};

// Complex nested structure for navigation data
#define LOG_NAV_SOLUTION_MSG 12  
struct PACKED log_NavSolution {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    double   position[3];              // Position (lat, lng, alt)
    float    velocity[3];              // Velocity vector (N, E, D)
    float    acceleration[3];          // Acceleration vector
    float    attitude_q[4];            // Attitude quaternion
    float    angular_rate[3];          // Angular rates
    float    covariance_pos[9];        // Position covariance matrix
    float    covariance_vel[9];        // Velocity covariance matrix
    uint8_t  solution_status;          // Navigation solution status
};
```

### Format String Construction

Build complex format strings for advanced message types:

```cpp
static const struct LogStructure advanced_log_structure[] = {
    // Sensor array message with array format 'a'
    { LOG_SENSOR_ARRAY_MSG,
      sizeof(log_SensorArray),
      "SARR",                          // Sensor ARRay
      "QaaafffffffffB",               // Q=time, a=int16[16], a=uint8[16], 9xf=float[9], B=uint8
      "TimeUS,Readings,Status,Cal00,Cal01,Cal02,Cal10,Cal11,Cal12,Cal20,Cal21,Cal22,Health",
      "s----------------",            // Units: s=seconds, others dimensionless  
      "F----------------"             // Multipliers: F=1e-6 for time, others 1e0
    },
    
    // Text message with large string format 'Z'
    { LOG_TEXT_MESSAGE_MSG,
      sizeof(log_TextMessage), 
      "TMSG",                          // Text MeSsaGe
      "QBBZ",                         // Q=time, B=severity, B=source, Z=string[100]
      "TimeUS,Severity,Source,Message",
      "s---",                         // Units: s=seconds, others dimensionless
      "F---"                          // Multipliers: F=1e-6 for time, others 1e0
    },
    
    // Navigation solution with double format 'd' and float arrays
    { LOG_NAV_SOLUTION_MSG,
      sizeof(log_NavSolution),
      "NSOL",                          // Navigation SOLution  
      "QdddfffffffffffffffffffffffffffB", // Complex format string
      "TimeUS,Lat,Lng,Alt,VelN,VelE,VelD,AccX,AccY,AccZ,Q0,Q1,Q2,Q3,GyrX,GyrY,GyrZ,CovPos,CovVel,Status",
      "sddmnnnoookkkkEEE??-",         // Mixed units
      "F?????????00000000000"         // Mixed multipliers  
    }
};
```

### Dynamic Message Generation

Implement dynamic message creation for runtime-defined logging:

```cpp
class DynamicMessageLogger {
private:
    static const uint8_t MAX_DYNAMIC_MESSAGES = 10;
    uint8_t next_message_id = 100;  // Start dynamic IDs at 100
    
public:
    // Register a new message type at runtime
    bool register_dynamic_message(const char* name, 
                                  const char* format,
                                  const char* labels,
                                  const char* units = nullptr,
                                  const char* multipliers = nullptr) {
        if (next_message_id >= 200) {
            hal.console->printf("Too many dynamic messages registered\n");
            return false;
        }
        
        // Create format entry (would need dynamic allocation in real implementation)
        LogStructure dynamic_entry = {
            next_message_id++,
            calculate_message_size(format),
            name,
            format, 
            labels,
            units ? units : "-------",
            multipliers ? multipliers : "-------",
            false  // Not streaming by default
        };
        
        // Register with logger (implementation dependent)
        return logger.add_dynamic_structure(dynamic_entry);
    }
    
    // Write dynamic message
    void write_dynamic_message(const char* name, const char* format, ...) {
        va_list args;
        va_start(args, format);
        
        // Use WriteV for variable argument list
        logger.WriteV(name, "", "", "", format, args);
        
        va_end(args);
    }
    
private:
    uint8_t calculate_message_size(const char* format) {
        uint8_t size = LOG_PACKET_HEADER_LEN;  // Header always 3 bytes
        
        for (const char* p = format; *p; p++) {
            switch (*p) {
                case 'b': case 'B': case 'M': size += 1; break;
                case 'h': case 'H': case 'c': case 'C': size += 2; break;
                case 'i': case 'I': case 'e': case 'E': case 'L': case 'f': size += 4; break;
                case 'q': case 'Q': case 'd': size += 8; break;
                case 'n': size += 4; break;  // char[4]
                case 'N': size += 16; break; // char[16]  
                case 'Z': size += 64; break; // char[64]
                case 'a': size += 64; break; // int16[32] = 64 bytes
                default: 
                    hal.console->printf("Unknown format character: %c\n", *p);
                    break;
            }
        }
        return size;
    }
};
```

### Message Factory Pattern

Implement a factory pattern for consistent message creation:

```cpp
class VehicleLogMessageFactory {
public:
    // Standard vehicle state logging
    static void log_vehicle_state(AP_Logger& logger, 
                                  uint8_t mode, bool armed,
                                  const Location& location,
                                  float battery_voltage, float battery_current) {
        logger.Write("VSTA",
                     "TimeUS,Mode,Armed,Lat,Lng,Alt,BatV,BatA",
                     "QBBLLfff",
                     AP_HAL::micros64(),
                     mode, armed ? 1 : 0,
                     location.lat, location.lng, location.alt * 0.01f,
                     battery_voltage, battery_current);
    }
    
    // Control system logging 
    static void log_control_output(AP_Logger& logger,
                                   const Vector3f& rate_targets,
                                   const Vector3f& rate_actual,
                                   const Vector3f& angle_targets,
                                   const Vector3f& angle_actual) {
        logger.Write("CTRL",
                     "TimeUS,RTarX,RTarY,RTarZ,RActX,RActY,RActZ,ATarX,ATarY,ATarZ,AActX,AActY,AActZ",
                     "Qffffffffffff",
                     AP_HAL::micros64(),
                     rate_targets.x, rate_targets.y, rate_targets.z,
                     rate_actual.x, rate_actual.y, rate_actual.z,
                     angle_targets.x, angle_targets.y, angle_targets.z,
                     angle_actual.x, angle_actual.y, angle_actual.z);
    }
    
    // Sensor health monitoring
    static void log_sensor_health(AP_Logger& logger,
                                  uint8_t sensor_id,
                                  bool healthy,
                                  float error_magnitude,
                                  uint32_t error_count,
                                  const char* error_description) {
        logger.Write("HLTH",
                     "TimeUS,SensorID,Healthy,ErrorMag,ErrorCount,Description",
                     "QBBfLn",
                     AP_HAL::micros64(),
                     sensor_id, healthy ? 1 : 0,
                     error_magnitude, error_count,
                     error_description);
    }
    
    // Performance metrics logging
    static void log_performance_metrics(AP_Logger& logger,
                                        uint32_t main_loop_count,
                                        uint32_t max_loop_time_us,
                                        uint32_t min_loop_time_us,
                                        float cpu_load_percent,
                                        uint32_t free_memory_bytes) {
        logger.Write("PERF",
                     "TimeUS,LoopCount,MaxTime,MinTime,CPULoad,FreeMem",
                     "QLLLfL",
                     AP_HAL::micros64(),
                     main_loop_count, max_loop_time_us, min_loop_time_us,
                     cpu_load_percent, free_memory_bytes);
    }
};
```

## Real-Time Control System Integration

### Timing-Critical Integration

For real-time control systems, careful integration is essential to maintain deterministic performance:

```cpp
class RealTimeLoggerIntegration {
private:
    // Logging rate control to prevent overload
    uint32_t attitude_log_counter = 0;
    uint32_t navigation_log_counter = 0;
    
    // Performance monitoring
    uint32_t max_log_time_us = 0;
    uint32_t total_log_time_us = 0;
    uint32_t log_call_count = 0;
    
public:
    // High-frequency control loop integration (400Hz)
    void fast_loop_logging() {
        // Only log every Nth iteration to control bandwidth
        if ((attitude_log_counter++ % 4) == 0) {  // Log at 100Hz instead of 400Hz
            uint32_t start_time = AP_HAL::micros();
            
            // Critical attitude data logging
            log_attitude_fast();
            
            // Measure logging performance impact
            uint32_t log_time = AP_HAL::micros() - start_time;
            update_performance_metrics(log_time);
            
            // Adaptive rate control based on performance
            if (log_time > 100) {  // If logging takes >100us
                // Reduce logging frequency under high load
                attitude_log_counter += 3;  // Skip next 3 iterations
            }
        }
    }
    
    // Medium-frequency integration (50Hz)
    void medium_loop_logging() {
        if ((navigation_log_counter++ % 10) == 0) {  // Log at 5Hz
            log_navigation_data();
            log_sensor_health();
        }
    }
    
    // Low-frequency integration (1Hz)
    void slow_loop_logging() {
        static uint32_t last_performance_log = 0;
        uint32_t now = AP_HAL::millis();
        
        if (now - last_performance_log > 1000) {
            last_performance_log = now;
            log_performance_summary();
            reset_performance_metrics();
        }
    }
    
private:
    void update_performance_metrics(uint32_t log_time_us) {
        total_log_time_us += log_time_us;
        log_call_count++;
        
        if (log_time_us > max_log_time_us) {
            max_log_time_us = log_time_us;
        }
    }
    
    void log_performance_summary() {
        if (log_call_count > 0) {
            uint32_t average_time = total_log_time_us / log_call_count;
            
            logger.Write("LPERF",
                         "TimeUS,AvgTime,MaxTime,Calls,TotalTime",
                         "QLLLLL",
                         AP_HAL::micros64(),
                         average_time, max_log_time_us, 
                         log_call_count, total_log_time_us);
                         
            // Alert if logging performance is degraded
            if (average_time > 50) {  // Alert if average >50us
                hal.console->printf("Warning: High logging latency %u us\n", average_time);
            }
        }
    }
    
    void reset_performance_metrics() {
        max_log_time_us = 0;
        total_log_time_us = 0;
        log_call_count = 0;
    }
};
```

### Interrupt-Safe Logging

For interrupt service routine integration:

```cpp
class InterruptSafeLogger {
private:
    // Lock-free ring buffer for ISR logging
    struct LogEntry {
        uint8_t msg_id;
        uint64_t timestamp;
        uint32_t data[4];  // Generic data payload
    };
    
    static const uint8_t RING_BUFFER_SIZE = 32;
    volatile LogEntry ring_buffer[RING_BUFFER_SIZE];
    volatile uint8_t write_index = 0;
    volatile uint8_t read_index = 0;
    
public:
    // ISR-safe logging (called from interrupt context)
    void isr_log_event(uint8_t event_id, uint32_t data0, uint32_t data1 = 0, 
                       uint32_t data2 = 0, uint32_t data3 = 0) {
        // Atomic write to ring buffer
        uint8_t next_write = (write_index + 1) % RING_BUFFER_SIZE;
        
        if (next_write != read_index) {  // Buffer not full
            ring_buffer[write_index] = {
                event_id,
                AP_HAL::micros64(),
                {data0, data1, data2, data3}
            };
            write_index = next_write;  // Atomic update
        }
        // Note: If buffer full, silently drop (ISR cannot block)
    }
    
    // Main thread processing of ISR logs
    void process_isr_logs() {
        while (read_index != write_index) {
            const LogEntry& entry = ring_buffer[read_index];
            
            // Write to main logger from non-ISR context
            logger.Write("ISR",
                         "TimeUS,EventID,Data0,Data1,Data2,Data3",
                         "QBLLLL",
                         entry.timestamp,
                         entry.msg_id,
                         entry.data[0], entry.data[1], 
                         entry.data[2], entry.data[3]);
            
            read_index = (read_index + 1) % RING_BUFFER_SIZE;
        }
    }
};
```

### Resource Management

Implement resource-aware logging for memory-constrained systems:

```cpp
class ResourceAwareLogger {
private:
    uint32_t available_memory_threshold = 1024;  // Minimum 1KB free memory
    uint32_t storage_space_threshold = 1048576;   // Minimum 1MB storage space
    
public:
    void adaptive_logging_control() {
        // Check system resources
        uint32_t free_memory = hal.util->available_memory();
        uint32_t free_storage = logger.disk_space_avail();
        
        // Adjust logging behavior based on available resources
        if (free_memory < available_memory_threshold) {
            // Reduce logging rate to preserve memory
            logger.set_rate_multiplier(0.5f);
            hal.console->printf("Low memory: reducing log rate\n");
        } else if (free_storage < storage_space_threshold) {
            // Switch to critical-only logging
            logger.set_critical_only(true);
            hal.console->printf("Low storage: critical logging only\n");
        } else {
            // Normal logging operation
            logger.set_rate_multiplier(1.0f);
            logger.set_critical_only(false);
        }
    }
    
    // Emergency logging mode for critical system states
    void emergency_logging_mode() {
        // Force immediate flush of all buffers
        logger.flush();
        
        // Enable maximum logging rate for emergency data capture
        logger.set_rate_multiplier(4.0f);
        
        // Log emergency system state
        logger.WriteCritical("EMRG",
                            "TimeUS,FreeRAM,FreeStorage,CPULoad,LoopTime",
                            "QLLLL",
                            AP_HAL::micros64(),
                            hal.util->available_memory(),
                            logger.disk_space_avail(),
                            hal.util->get_cpu_load_percent(),
                            scheduler.get_last_loop_time_us());
    }
};
```

## Backend Configuration

### Multi-Backend Setup

Configure multiple logging backends for different use cases:

```cpp
class MultiBackendLogger {
public:
    void configure_backends() {
        // Configure different backends based on platform and requirements
        
        #if HAL_LOGGING_FILESYSTEM_ENABLED
        // File backend for high-capacity logging
        logger.set_file_bufsize(32768);        // 32KB buffer for file backend
        logger.set_file_disarm_rot(true);      // Rotate logs on disarm
        logger.set_file_timeout(60);           // 60-second write timeout
        logger.set_min_MB_free(100);           // Keep 100MB free space
        #endif
        
        #if HAL_LOGGING_DATAFLASH_ENABLED  
        // DataFlash backend for embedded systems
        logger.set_dataflash_bufsize(8192);    // 8KB buffer for DataFlash
        logger.set_dataflash_page_size(4096);  // 4KB page size
        #endif
        
        #if HAL_LOGGING_MAVLINK_ENABLED
        // MAVLink backend for real-time streaming
        logger.set_mav_bufsize(16384);         // 16KB MAVLink buffer
        logger.set_mav_ratemax(50.0f);         // Maximum 50Hz MAVLink stream rate
        #endif
        
        // Configure backend selection mask
        uint8_t backend_mask = 0;
        #if HAL_LOGGING_FILESYSTEM_ENABLED
        backend_mask |= (1 << LOG_BACKEND_FILE);
        #endif
        #if HAL_LOGGING_DATAFLASH_ENABLED
        backend_mask |= (1 << LOG_BACKEND_DATAFLASH);  
        #endif
        #if HAL_LOGGING_MAVLINK_ENABLED
        backend_mask |= (1 << LOG_BACKEND_MAVLINK);
        #endif
        
        logger.set_backend_types(backend_mask);
    }
    
    // Platform-specific optimization
    void optimize_for_platform() {
        #if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        // SITL: Maximum logging capability
        logger.set_file_bufsize(65536);        // 64KB buffer
        logger.set_rate_multiplier(4.0f);      // 4x logging rate
        
        #elif CONFIG_HAL_BOARD == HAL_BOARD_LINUX  
        // Linux: High-performance logging
        logger.set_file_bufsize(32768);        // 32KB buffer
        logger.set_rate_multiplier(2.0f);      // 2x logging rate
        
        #elif HAL_MEM_CLASS >= HAL_MEM_CLASS_192
        // High-memory embedded: Standard logging
        logger.set_file_bufsize(16384);        // 16KB buffer
        logger.set_rate_multiplier(1.0f);      // Normal rate
        
        #else
        // Low-memory embedded: Conservative logging  
        logger.set_file_bufsize(8192);         // 8KB buffer
        logger.set_rate_multiplier(0.5f);      // Half rate
        #endif
    }
};
```

### Storage Backend Selection

Choose appropriate storage backends based on system requirements:

```cpp
void select_storage_backend() {
    // Backend selection logic based on platform capabilities
    
    if (hal.util->get_storage_capacity() > 32 * 1024 * 1024) {
        // High-capacity storage: Use filesystem backend
        hal.console->printf("Using filesystem backend for high-capacity storage\n");
        
        // Configure for long-duration logging
        logger.set_max_num_logs(1000);
        logger.set_file_bufsize(32768);
        
    } else if (hal.util->get_storage_capacity() > 8 * 1024 * 1024) {
        // Medium-capacity storage: Use DataFlash backend
        hal.console->printf("Using DataFlash backend for medium-capacity storage\n");
        
        // Configure for circular logging
        logger.set_max_num_logs(50);
        logger.set_file_bufsize(16384);
        
    } else {
        // Low-capacity storage: Use block backend with streaming
        hal.console->printf("Using block backend with MAVLink streaming\n");
        
        // Configure for minimal local storage with real-time streaming
        logger.set_max_num_logs(5);
        logger.set_mav_ratemax(25.0f);    // Stream at 25Hz to ground station
    }
}
```

## Performance Optimization

### Buffer Management Optimization

Optimize buffer usage for different logging scenarios:

```cpp
class LoggerBufferOptimization {
private:
    // Dynamic buffer sizing based on logging intensity
    uint32_t base_buffer_size = 16384;     // 16KB base buffer
    uint32_t current_buffer_size;
    uint32_t buffer_high_watermark = 0;
    
public:
    void optimize_buffer_size() {
        // Monitor buffer utilization
        uint32_t used_space = logger.bufferspace_used();
        uint32_t total_space = logger.bufferspace_total();
        
        if (used_space > buffer_high_watermark) {
            buffer_high_watermark = used_space;
        }
        
        // Calculate optimal buffer size based on usage patterns
        float utilization = (float)buffer_high_watermark / total_space;
        
        if (utilization > 0.8f && current_buffer_size < 65536) {
            // High utilization: increase buffer size
            current_buffer_size = MIN(current_buffer_size * 2, 65536);
            logger.set_file_bufsize(current_buffer_size);
            hal.console->printf("Increased buffer size to %u bytes\n", current_buffer_size);
            
        } else if (utilization < 0.3f && current_buffer_size > 8192) {
            // Low utilization: decrease buffer size  
            current_buffer_size = MAX(current_buffer_size / 2, 8192);
            logger.set_file_bufsize(current_buffer_size);
            hal.console->printf("Decreased buffer size to %u bytes\n", current_buffer_size);
        }
        
        // Reset watermark periodically
        static uint32_t last_reset = 0;
        if (AP_HAL::millis() - last_reset > 30000) {  // Reset every 30 seconds
            buffer_high_watermark = 0;
            last_reset = AP_HAL::millis();
        }
    }
    
    // Pre-allocate buffers for critical phases
    void prepare_for_critical_phase() {
        // Increase buffer size before high-logging phases (takeoff, landing)
        uint32_t critical_buffer_size = MIN(current_buffer_size * 2, 65536);
        logger.set_file_bufsize(critical_buffer_size);
        
        // Pre-flush buffers to ensure maximum space available
        logger.flush();
        
        hal.console->printf("Prepared for critical phase with %u byte buffer\n", 
                           critical_buffer_size);
    }
};
```

### Rate Limiting Strategies

Implement intelligent rate limiting to balance data capture with system performance:

```cpp
class AdaptiveRateLimiter {
private:
    struct LogChannelState {
        uint32_t target_rate_hz;
        uint32_t current_rate_hz;
        uint32_t last_log_time_ms;
        uint32_t skip_counter;
        float priority_weight;          // Higher values = higher priority
    };
    
    LogChannelState channels[10];       // Support up to 10 different log types
    uint8_t num_channels = 0;
    
public:
    // Register a logging channel with initial rate and priority
    uint8_t register_channel(uint32_t target_hz, float priority = 1.0f) {
        if (num_channels >= 10) return 255;  // Error: too many channels
        
        channels[num_channels] = {
            target_hz,                  // target_rate_hz
            target_hz,                  // current_rate_hz (start at target)
            0,                          // last_log_time_ms
            0,                          // skip_counter
            priority                    // priority_weight
        };
        
        return num_channels++;
    }
    
    // Check if logging is allowed for a channel
    bool should_log(uint8_t channel_id) {
        if (channel_id >= num_channels) return false;
        
        LogChannelState& channel = channels[channel_id];
        uint32_t now = AP_HAL::millis();
        
        // Calculate required interval for current rate
        uint32_t interval_ms = (channel.current_rate_hz > 0) ? 
                              (1000 / channel.current_rate_hz) : 1000;
        
        if (now - channel.last_log_time_ms >= interval_ms) {
            channel.last_log_time_ms = now;
            return true;
        }
        
        return false;
    }
    
    // Adaptive rate adjustment based on system load
    void adjust_rates_for_load(float cpu_load_percent) {
        float rate_multiplier = 1.0f;
        
        if (cpu_load_percent > 80.0f) {
            // High CPU load: reduce all rates
            rate_multiplier = 0.5f;
        } else if (cpu_load_percent > 60.0f) {
            // Medium CPU load: slightly reduce rates
            rate_multiplier = 0.75f;
        } else if (cpu_load_percent < 30.0f) {
            // Low CPU load: can increase rates for high-priority channels
            rate_multiplier = 1.25f;
        }
        
        // Apply rate adjustments with priority weighting
        for (uint8_t i = 0; i < num_channels; i++) {
            LogChannelState& channel = channels[i];
            
            // Higher priority channels get less reduction under load
            float priority_factor = 1.0f - (1.0f - rate_multiplier) / channel.priority_weight;
            uint32_t new_rate = channel.target_rate_hz * priority_factor;
            
            // Ensure minimum rate of 1Hz for critical channels
            if (channel.priority_weight > 2.0f && new_rate < 1) {
                new_rate = 1;
            }
            
            channel.current_rate_hz = new_rate;
        }
    }
    
    // Get current rate statistics
    void print_rate_statistics() {
        hal.console->printf("Channel Rate Statistics:\n");
        for (uint8_t i = 0; i < num_channels; i++) {
            const LogChannelState& channel = channels[i];
            hal.console->printf("  Channel %u: Target=%u Hz, Current=%u Hz, Priority=%.1f\n",
                               i, channel.target_rate_hz, channel.current_rate_hz, 
                               channel.priority_weight);
        }
    }
};
```

### Memory Pool Management

Implement memory pool management for zero-allocation logging:

```cpp
class LoggerMemoryPool {
private:
    static const uint8_t POOL_SIZE = 32;
    static const uint16_t BLOCK_SIZE = 512;
    
    struct MemoryBlock {
        uint8_t data[BLOCK_SIZE];
        bool in_use;
        uint32_t allocation_time;
    };
    
    MemoryBlock pool[POOL_SIZE];
    uint8_t next_free_block = 0;
    
public:
    // Initialize memory pool
    void init() {
        for (uint8_t i = 0; i < POOL_SIZE; i++) {
            pool[i].in_use = false;
            pool[i].allocation_time = 0;
        }
    }
    
    // Allocate a memory block for logging
    void* allocate_block() {
        // Find next free block
        for (uint8_t i = 0; i < POOL_SIZE; i++) {
            uint8_t block_idx = (next_free_block + i) % POOL_SIZE;
            if (!pool[block_idx].in_use) {
                pool[block_idx].in_use = true;
                pool[block_idx].allocation_time = AP_HAL::millis();
                next_free_block = (block_idx + 1) % POOL_SIZE;
                return pool[block_idx].data;
            }
        }
        
        // No free blocks available
        hal.console->printf("Warning: Logger memory pool exhausted\n");
        return nullptr;
    }
    
    // Free a memory block
    void free_block(void* ptr) {
        // Find the block corresponding to this pointer
        for (uint8_t i = 0; i < POOL_SIZE; i++) {
            if (pool[i].data == ptr && pool[i].in_use) {
                pool[i].in_use = false;
                pool[i].allocation_time = 0;
                return;
            }
        }
        
        hal.console->printf("Warning: Attempted to free invalid block\n");
    }
    
    // Garbage collection for stuck allocations
    void garbage_collect() {
        uint32_t now = AP_HAL::millis();
        uint8_t freed_count = 0;
        
        for (uint8_t i = 0; i < POOL_SIZE; i++) {
            if (pool[i].in_use && (now - pool[i].allocation_time > 10000)) {
                // Block allocated for >10 seconds, likely stuck
                pool[i].in_use = false;
                pool[i].allocation_time = 0;
                freed_count++;
            }
        }
        
        if (freed_count > 0) {
            hal.console->printf("Garbage collected %u memory blocks\n", freed_count);
        }
    }
    
    // Memory pool statistics
    void print_statistics() {
        uint8_t used_blocks = 0;
        for (uint8_t i = 0; i < POOL_SIZE; i++) {
            if (pool[i].in_use) used_blocks++;
        }
        
        hal.console->printf("Memory pool: %u/%u blocks used\n", used_blocks, POOL_SIZE);
    }
};
```

## Testing and Validation

### Comprehensive Testing Framework

Implement thorough testing for logger integration:

```cpp
class LoggerIntegrationTester {
private:
    uint32_t test_start_time;
    uint32_t messages_written = 0;
    uint32_t write_failures = 0;
    uint32_t max_write_time_us = 0;
    
public:
    // Test basic logging functionality
    bool test_basic_functionality() {
        hal.console->printf("Testing basic logger functionality...\n");
        
        // Test message writing
        uint64_t start_time = AP_HAL::micros64();
        bool write_success = logger.Write("TEST",
                                          "TimeUS,Value1,Value2",
                                          "Qff",
                                          start_time,
                                          1.23f, 4.56f);
        
        if (!write_success) {
            hal.console->printf("FAIL: Basic write test failed\n");
            return false;
        }
        
        // Test structured write
        struct PACKED test_msg {
            LOG_PACKET_HEADER;
            uint64_t time_us;
            float value;
        } test_pkt = {
            LOG_PACKET_HEADER_INIT(1),
            AP_HAL::micros64(),
            7.89f
        };
        
        if (!logger.WriteBlock(&test_pkt, sizeof(test_pkt))) {
            hal.console->printf("FAIL: WriteBlock test failed\n");
            return false;
        }
        
        hal.console->printf("PASS: Basic functionality test\n");
        return true;
    }
    
    // Test performance under load
    bool test_performance() {
        hal.console->printf("Testing logger performance...\n");
        
        const uint16_t TEST_MESSAGES = 1000;
        uint32_t total_time_us = 0;
        uint32_t failures = 0;
        
        for (uint16_t i = 0; i < TEST_MESSAGES; i++) {
            uint32_t start = AP_HAL::micros();
            
            bool success = logger.Write("PERF",
                                       "TimeUS,Iteration,Data1,Data2,Data3",
                                       "QHfff",
                                       AP_HAL::micros64(),
                                       i,
                                       (float)i * 1.1f,
                                       (float)i * 2.2f,
                                       (float)i * 3.3f);
            
            uint32_t write_time = AP_HAL::micros() - start;
            total_time_us += write_time;
            
            if (!success) failures++;
            if (write_time > max_write_time_us) {
                max_write_time_us = write_time;
            }
            
            // Small delay to prevent overwhelming the system
            hal.scheduler->delay_microseconds(100);
        }
        
        uint32_t avg_time_us = total_time_us / TEST_MESSAGES;
        float failure_rate = (float)failures / TEST_MESSAGES * 100.0f;
        
        hal.console->printf("Performance Results:\n");
        hal.console->printf("  Average write time: %u us\n", avg_time_us);
        hal.console->printf("  Maximum write time: %u us\n", max_write_time_us);
        hal.console->printf("  Failure rate: %.2f%%\n", failure_rate);
        
        // Performance criteria
        bool performance_ok = (avg_time_us < 100) && (max_write_time_us < 1000) && (failure_rate < 1.0f);
        
        if (performance_ok) {
            hal.console->printf("PASS: Performance test\n");
        } else {
            hal.console->printf("FAIL: Performance test\n");
        }
        
        return performance_ok;
    }
    
    // Test buffer overflow handling
    bool test_buffer_overflow() {
        hal.console->printf("Testing buffer overflow handling...\n");
        
        // Flood the logger with messages to test overflow behavior
        const uint16_t FLOOD_MESSAGES = 10000;
        uint32_t successful_writes = 0;
        
        for (uint16_t i = 0; i < FLOOD_MESSAGES; i++) {
            if (logger.Write("FLOD",
                           "TimeUS,Index,Data",
                           "QHf",
                           AP_HAL::micros64(),
                           i,
                           (float)i)) {
                successful_writes++;
            }
        }
        
        float success_rate = (float)successful_writes / FLOOD_MESSAGES * 100.0f;
        hal.console->printf("Buffer overflow test: %.1f%% success rate\n", success_rate);
        
        // Should handle overflow gracefully (not crash)
        bool overflow_ok = (success_rate > 50.0f);  // At least 50% should succeed
        
        if (overflow_ok) {
            hal.console->printf("PASS: Buffer overflow test\n");
        } else {
            hal.console->printf("FAIL: Buffer overflow test\n");
        }
        
        return overflow_ok;
    }
    
    // Test data integrity
    bool test_data_integrity() {
        hal.console->printf("Testing data integrity...\n");
        
        // Write known test pattern
        const uint32_t TEST_PATTERN = 0xDEADBEEF;
        const float TEST_FLOAT = 3.14159f;
        
        bool write_ok = logger.Write("INTG",
                                    "TimeUS,Pattern,TestFloat,Counter",
                                    "QLfH",
                                    AP_HAL::micros64(),
                                    TEST_PATTERN,
                                    TEST_FLOAT,
                                    (uint16_t)12345);
        
        if (!write_ok) {
            hal.console->printf("FAIL: Data integrity write failed\n");
            return false;
        }
        
        // Force data to storage and verify (would need read capability)
        logger.flush();
        
        hal.console->printf("PASS: Data integrity test (write)\n");
        return true;
    }
    
    // Run complete test suite
    bool run_all_tests() {
        hal.console->printf("Starting Logger Integration Tests\n");
        hal.console->printf("=================================\n");
        
        test_start_time = AP_HAL::millis();
        
        bool all_passed = true;
        all_passed &= test_basic_functionality();
        all_passed &= test_performance();
        all_passed &= test_buffer_overflow();
        all_passed &= test_data_integrity();
        
        uint32_t test_duration = AP_HAL::millis() - test_start_time;
        
        hal.console->printf("=================================\n");
        hal.console->printf("Test Results: %s\n", all_passed ? "ALL PASSED" : "SOME FAILED");
        hal.console->printf("Test Duration: %u ms\n", test_duration);
        
        return all_passed;
    }
};
```

### Validation Procedures

Implement validation procedures for production deployment:

```cpp
class LoggerValidator {
public:
    // Validate message structure definitions
    bool validate_message_structures() {
        hal.console->printf("Validating message structures...\n");
        
        // Check structure size constraints
        for (uint8_t i = 0; i < ARRAY_SIZE(log_structure); i++) {
            const LogStructure& msg = log_structure[i];
            
            // Validate message size
            if (msg.msg_len > 255) {
                hal.console->printf("ERROR: Message %s too large (%u bytes)\n", 
                                   msg.name, msg.msg_len);
                return false;
            }
            
            // Validate format string length
            if (strlen(msg.format) > LS_FORMAT_SIZE - 1) {
                hal.console->printf("ERROR: Format string too long for %s\n", msg.name);
                return false;
            }
            
            // Validate labels string length
            if (strlen(msg.labels) > LS_LABELS_SIZE - 1) {
                hal.console->printf("ERROR: Labels string too long for %s\n", msg.name);
                return false;
            }
            
            // Count format characters vs structure size
            uint8_t calculated_size = calculate_structure_size(msg.format);
            if (calculated_size != msg.msg_len) {
                hal.console->printf("WARNING: Size mismatch for %s: calculated=%u, declared=%u\n",
                                   msg.name, calculated_size, msg.msg_len);
            }
        }
        
        hal.console->printf("Message structure validation complete\n");
        return true;
    }
    
    // Validate backend configuration
    bool validate_backend_config() {
        hal.console->printf("Validating backend configuration...\n");
        
        // Check if at least one backend is available
        if (logger.backend_count() == 0) {
            hal.console->printf("ERROR: No logging backends available\n");
            return false;
        }
        
        // Validate storage capacity
        uint64_t available_space = logger.disk_space_avail();
        if (available_space < 1048576) {  // Less than 1MB
            hal.console->printf("WARNING: Low storage space: %llu bytes\n", 
                               (unsigned long long)available_space);
        }
        
        // Validate buffer sizes
        uint32_t buffer_space = logger.bufferspace_total();
        if (buffer_space < 4096) {  // Less than 4KB
            hal.console->printf("WARNING: Small buffer size: %u bytes\n", buffer_space);
        }
        
        hal.console->printf("Backend configuration validation complete\n");
        return true;
    }
    
    // Validate real-time performance
    bool validate_realtime_performance() {
        hal.console->printf("Validating real-time performance...\n");
        
        // Measure write latency under different loads
        const uint8_t LOAD_TESTS = 5;
        uint32_t test_rates[LOAD_TESTS] = {1, 10, 50, 100, 200};  // Hz
        
        for (uint8_t i = 0; i < LOAD_TESTS; i++) {
            uint32_t rate_hz = test_rates[i];
            uint32_t interval_us = 1000000 / rate_hz;
            
            hal.console->printf("Testing at %u Hz...", rate_hz);
            
            uint32_t max_latency = 0;
            uint32_t total_latency = 0;
            uint8_t samples = 50;
            
            for (uint8_t j = 0; j < samples; j++) {
                uint32_t start = AP_HAL::micros();
                
                logger.Write("RTST",
                            "TimeUS,Rate,Sample",
                            "QHB",
                            AP_HAL::micros64(),
                            (uint16_t)rate_hz,
                            j);
                
                uint32_t latency = AP_HAL::micros() - start;
                total_latency += latency;
                if (latency > max_latency) max_latency = latency;
                
                hal.scheduler->delay_microseconds(interval_us);
            }
            
            uint32_t avg_latency = total_latency / samples;
            hal.console->printf(" Avg: %u us, Max: %u us\n", avg_latency, max_latency);
            
            // Validate performance criteria
            if (avg_latency > 100 || max_latency > 1000) {
                hal.console->printf("WARNING: High latency at %u Hz\n", rate_hz);
            }
        }
        
        hal.console->printf("Real-time performance validation complete\n");
        return true;
    }
    
private:
    uint8_t calculate_structure_size(const char* format) {
        uint8_t size = LOG_PACKET_HEADER_LEN;  // Always 3 bytes for header
        
        for (const char* p = format; *p; p++) {
            switch (*p) {
                case 'b': case 'B': case 'M': size += 1; break;
                case 'h': case 'H': case 'c': case 'C': size += 2; break;
                case 'i': case 'I': case 'e': case 'E': case 'L': case 'f': size += 4; break;
                case 'q': case 'Q': case 'd': size += 8; break;
                case 'n': size += 4; break;
                case 'N': size += 16; break;
                case 'Z': size += 64; break;
                case 'a': size += 64; break;  // int16[32] = 64 bytes
                default: break;
            }
        }
        return size;
    }
};
```

## Troubleshooting Integration Issues

### Common Integration Problems

#### Issue 1: Logger Not Starting

```cpp
void debug_logger_startup() {
    hal.console->printf("Debugging logger startup issues...\n");
    
    // Check initialization state
    if (!logger.logging_started()) {
        hal.console->printf("Logger not started. Checking reasons:\n");
        
        // Check if writes are enabled
        if (!logger.WritesEnabled()) {
            hal.console->printf("- Writes not enabled\n");
            logger.EnableWrites(true);
        }
        
        // Check vehicle armed state
        if (!logger.vehicle_is_armed()) {
            hal.console->printf("- Vehicle not armed for logging\n");
            // For testing: logger.set_vehicle_armed(true);
        }
        
        // Check if logging is paused
        if (logger.log_pause()) {
            hal.console->printf("- Logging is paused\n");
            logger.log_pause(false);
        }
        
        // Check backend availability
        if (logger.backend_count() == 0) {
            hal.console->printf("- No backends available\n");
        }
        
        // Check storage space
        if (logger.disk_space_avail() < 1024) {
            hal.console->printf("- Insufficient storage space\n");
        }
    }
}
```

#### Issue 2: Message Format Errors

```cpp
void debug_message_format_errors() {
    hal.console->printf("Debugging message format errors...\n");
    
    // Validate format strings against actual data
    for (uint8_t i = 0; i < ARRAY_SIZE(log_structure); i++) {
        const LogStructure& msg = log_structure[i];
        
        // Check format string syntax
        for (const char* p = msg.format; *p; p++) {
            if (!is_valid_format_char(*p)) {
                hal.console->printf("ERROR: Invalid format character '%c' in %s\n", 
                                   *p, msg.name);
            }
        }
        
        // Check field count consistency
        uint8_t format_fields = count_format_fields(msg.format);
        uint8_t label_fields = count_label_fields(msg.labels);
        
        if (format_fields != label_fields) {
            hal.console->printf("ERROR: Field count mismatch in %s: format=%u, labels=%u\n",
                               msg.name, format_fields, label_fields);
        }
    }
}

bool is_valid_format_char(char c) {
    const char valid_chars[] = "bBhHiIfeEcCLMqQdnNZa";
    for (uint8_t i = 0; i < sizeof(valid_chars); i++) {
        if (c == valid_chars[i]) return true;
    }
    return false;
}

uint8_t count_format_fields(const char* format) {
    uint8_t count = 0;
    for (const char* p = format; *p; p++) {
        if (*p != 'Q') count++;  // Q is timestamp, not counted as field
    }
    return count;
}

uint8_t count_label_fields(const char* labels) {
    uint8_t count = 1;  // At least one field
    for (const char* p = labels; *p; p++) {
        if (*p == ',') count++;
    }
    return count;
}
```

#### Issue 3: Performance Problems

```cpp
void debug_performance_issues() {
    hal.console->printf("Debugging performance issues...\n");
    
    // Monitor write performance
    static uint32_t total_write_time = 0;
    static uint32_t write_count = 0;
    static uint32_t max_write_time = 0;
    
    uint32_t start_time = AP_HAL::micros();
    
    // Test write operation
    logger.Write("PDBG",
                 "TimeUS,TestData",
                 "Qf",
                 AP_HAL::micros64(),
                 123.456f);
    
    uint32_t write_time = AP_HAL::micros() - start_time;
    
    total_write_time += write_time;
    write_count++;
    if (write_time > max_write_time) max_write_time = write_time;
    
    // Report statistics every 100 writes
    if (write_count % 100 == 0) {
        uint32_t avg_time = total_write_time / write_count;
        hal.console->printf("Write performance: Avg=%u us, Max=%u us\n", 
                           avg_time, max_write_time);
        
        if (avg_time > 100) {
            hal.console->printf("WARNING: High average write latency\n");
            
            // Check buffer usage
            uint32_t buffer_used = logger.bufferspace_used();
            uint32_t buffer_total = logger.bufferspace_total();
            float buffer_utilization = (float)buffer_used / buffer_total;
            
            hal.console->printf("Buffer utilization: %.1f%%\n", buffer_utilization * 100);
            
            if (buffer_utilization > 0.8f) {
                hal.console->printf("High buffer utilization may be causing latency\n");
            }
        }
    }
}
```

#### Issue 4: Storage Problems

```cpp
void debug_storage_issues() {
    hal.console->printf("Debugging storage issues...\n");
    
    // Check storage backend status
    if (!logger.CardInserted()) {
        hal.console->printf("ERROR: No storage card detected\n");
        return;
    }
    
    // Check available space
    uint64_t free_space = logger.disk_space_avail();
    uint64_t total_space = logger.disk_space_total();
    
    if (free_space < 1048576) {  // Less than 1MB
        hal.console->printf("WARNING: Low free space: %llu bytes\n", 
                           (unsigned long long)free_space);
    }
    
    float space_usage = 1.0f - ((float)free_space / total_space);
    hal.console->printf("Storage usage: %.1f%%\n", space_usage * 100);
    
    // Check write performance to storage
    uint32_t start_time = AP_HAL::millis();
    for (uint8_t i = 0; i < 10; i++) {
        logger.Write("STOR",
                     "TimeUS,TestData,Index",
                     "QfB",
                     AP_HAL::micros64(),
                     (float)i * 1.23f,
                     i);
    }
    logger.flush();  // Force write to storage
    uint32_t write_time = AP_HAL::millis() - start_time;
    
    hal.console->printf("10 message flush time: %u ms\n", write_time);
    
    if (write_time > 1000) {  // More than 1 second
        hal.console->printf("WARNING: Slow storage write performance\n");
    }
}
```

### Integration Debug Tools

#### Logger State Monitor

```cpp
class LoggerStateMonitor {
private:
    uint32_t last_status_check = 0;
    uint32_t status_check_interval = 5000;  // Check every 5 seconds
    
public:
    void periodic_status_check() {
        uint32_t now = AP_HAL::millis();
        if (now - last_status_check > status_check_interval) {
            last_status_check = now;
            print_logger_status();
        }
    }
    
    void print_logger_status() {
        hal.console->printf("\n=== Logger Status ===\n");
        
        // Basic status
        hal.console->printf("Logging Active: %s\n", 
                           logger.logging_started() ? "YES" : "NO");
        hal.console->printf("Writes Enabled: %s\n", 
                           logger.WritesEnabled() ? "YES" : "NO");
        hal.console->printf("Vehicle Armed: %s\n", 
                           logger.vehicle_is_armed() ? "YES" : "NO");
        
        // Backend information
        hal.console->printf("Active Backends: %u\n", logger.backend_count());
        
        // Buffer status
        uint32_t buffer_used = logger.bufferspace_used();
        uint32_t buffer_total = logger.bufferspace_total();
        float buffer_percent = (float)buffer_used / buffer_total * 100.0f;
        hal.console->printf("Buffer Usage: %u/%u bytes (%.1f%%)\n", 
                           buffer_used, buffer_total, buffer_percent);
        
        // Storage status
        if (logger.CardInserted()) {
            uint64_t free_space = logger.disk_space_avail();
            uint64_t total_space = logger.disk_space_total();
            float storage_percent = (1.0f - (float)free_space / total_space) * 100.0f;
            hal.console->printf("Storage Usage: %.1f%% (%llu MB free)\n", 
                               storage_percent, (unsigned long long)(free_space / 1048576));
        } else {
            hal.console->printf("Storage: No card inserted\n");
        }
        
        // Performance metrics
        hal.console->printf("Log Number: %u\n", logger.find_last_log());
        hal.console->printf("Dropped Messages: %u\n", logger.num_dropped());
        
        hal.console->printf("====================\n\n");
    }
    
    void print_message_statistics() {
        hal.console->printf("Message Structure Information:\n");
        for (uint8_t i = 0; i < ARRAY_SIZE(log_structure); i++) {
            const LogStructure& msg = log_structure[i];
            hal.console->printf("  %s: %u bytes, Format: %s\n", 
                               msg.name, msg.msg_len, msg.format);
        }
    }
    
    void enable_debug_output(bool enable) {
        if (enable) {
            status_check_interval = 1000;  // Check every second when debugging
        } else {
            status_check_interval = 5000;  // Normal 5-second interval
        }
    }
};
```

## Advanced Integration Patterns

### Plugin Architecture

Implement a plugin-based logging architecture for modular systems:

```cpp
class LoggerPlugin {
public:
    virtual ~LoggerPlugin() {}
    virtual void init(AP_Logger& logger) = 0;
    virtual void update() = 0;
    virtual const char* get_name() const = 0;
    virtual uint8_t get_priority() const { return 100; }  // Default priority
};

class SensorLoggerPlugin : public LoggerPlugin {
private:
    AP_Logger* logger_ptr;
    uint32_t last_log_time = 0;
    
public:
    void init(AP_Logger& logger) override {
        logger_ptr = &logger;
        hal.console->printf("Sensor Logger Plugin initialized\n");
    }
    
    void update() override {
        uint32_t now = AP_HAL::millis();
        if (now - last_log_time > 100) {  // 10Hz logging
            last_log_time = now;
            
            logger_ptr->Write("SENS",
                             "TimeUS,Temp,Pressure,Humidity",
                             "Qfff",
                             AP_HAL::micros64(),
                             read_temperature(),
                             read_pressure(),
                             read_humidity());
        }
    }
    
    const char* get_name() const override { return "SensorLogger"; }
    uint8_t get_priority() const override { return 50; }  // High priority
    
private:
    float read_temperature() { return 25.0f; }  // Stub implementation
    float read_pressure() { return 1013.25f; }
    float read_humidity() { return 60.0f; }
};

class PluginManager {
private:
    static const uint8_t MAX_PLUGINS = 10;
    LoggerPlugin* plugins[MAX_PLUGINS];
    uint8_t plugin_count = 0;
    
public:
    void register_plugin(LoggerPlugin* plugin) {
        if (plugin_count < MAX_PLUGINS) {
            plugins[plugin_count++] = plugin;
            
            // Sort by priority
            for (uint8_t i = plugin_count - 1; i > 0; i--) {
                if (plugins[i]->get_priority() < plugins[i-1]->get_priority()) {
                    LoggerPlugin* temp = plugins[i];
                    plugins[i] = plugins[i-1];
                    plugins[i-1] = temp;
                }
            }
            
            hal.console->printf("Registered plugin: %s (priority %u)\n",
                               plugin->get_name(), plugin->get_priority());
        }
    }
    
    void init_all_plugins(AP_Logger& logger) {
        for (uint8_t i = 0; i < plugin_count; i++) {
            plugins[i]->init(logger);
        }
    }
    
    void update_all_plugins() {
        for (uint8_t i = 0; i < plugin_count; i++) {
            plugins[i]->update();
        }
    }
};
```

### Message Aggregation Pattern

Implement message aggregation for bandwidth optimization:

```cpp
class MessageAggregator {
private:
    struct AggregatedMessage {
        uint64_t timestamp;
        float values[16];
        uint8_t value_count;
        bool ready_to_send;
    };
    
    AggregatedMessage pending_message;
    uint32_t aggregation_interval_ms = 100;  // Aggregate over 100ms
    uint32_t last_send_time = 0;
    
public:
    void add_value(float value) {
        if (pending_message.value_count < 16) {
            pending_message.values[pending_message.value_count++] = value;
            
            if (pending_message.value_count == 1) {
                // First value - set timestamp
                pending_message.timestamp = AP_HAL::micros64();
            }
        }
    }
    
    void update(AP_Logger& logger) {
        uint32_t now = AP_HAL::millis();
        
        if ((now - last_send_time > aggregation_interval_ms) && 
            (pending_message.value_count > 0)) {
            
            // Send aggregated message
            logger.Write("AGGR",
                         "TimeUS,Count,V0,V1,V2,V3,V4,V5,V6,V7,V8,V9,V10,V11,V12,V13,V14,V15",
                         "QBffffffffffffffff",
                         pending_message.timestamp,
                         pending_message.value_count,
                         get_value_safe(0), get_value_safe(1), get_value_safe(2), get_value_safe(3),
                         get_value_safe(4), get_value_safe(5), get_value_safe(6), get_value_safe(7),
                         get_value_safe(8), get_value_safe(9), get_value_safe(10), get_value_safe(11),
                         get_value_safe(12), get_value_safe(13), get_value_safe(14), get_value_safe(15));
            
            // Reset for next aggregation
            pending_message.value_count = 0;
            last_send_time = now;
        }
    }
    
private:
    float get_value_safe(uint8_t index) {
        return (index < pending_message.value_count) ? pending_message.values[index] : 0.0f;
    }
};
```

### Conditional Logging Framework

Implement sophisticated conditional logging:

```cpp
class ConditionalLogger {
public:
    enum ConditionType {
        ALWAYS,
        ON_ERROR,
        VALUE_THRESHOLD,
        RATE_CHANGE,
        TIME_INTERVAL,
        SYSTEM_STATE
    };
    
    struct LogCondition {
        ConditionType type;
        union {
            struct {
                float threshold;
                bool above;  // true = log when above, false = log when below
            } value_threshold;
            
            struct {
                float max_rate;  // Maximum rate of change per second
            } rate_change;
            
            struct {
                uint32_t interval_ms;
                uint32_t last_log_time;
            } time_interval;
            
            struct {
                uint8_t required_state;
            } system_state;
        };
    };
    
private:
    struct ConditionalMessage {
        const char* name;
        const char* format;
        LogCondition condition;
        float last_value;
        uint32_t last_log_time;
    };
    
    static const uint8_t MAX_CONDITIONAL_MESSAGES = 20;
    ConditionalMessage messages[MAX_CONDITIONAL_MESSAGES];
    uint8_t message_count = 0;
    
public:
    void add_conditional_message(const char* name, const char* format, LogCondition condition) {
        if (message_count < MAX_CONDITIONAL_MESSAGES) {
            messages[message_count] = {
                name, format, condition, 0.0f, 0
            };
            message_count++;
        }
    }
    
    void log_if_condition_met(const char* name, float value, uint8_t system_state = 0) {
        // Find the message
        for (uint8_t i = 0; i < message_count; i++) {
            ConditionalMessage& msg = messages[i];
            if (strcmp(msg.name, name) == 0) {
                
                if (should_log(msg, value, system_state)) {
                    logger.Write(msg.name,
                                "TimeUS,Value,State",
                                "QfB",
                                AP_HAL::micros64(),
                                value,
                                system_state);
                    
                    msg.last_log_time = AP_HAL::millis();
                    msg.last_value = value;
                }
                break;
            }
        }
    }
    
private:
    bool should_log(ConditionalMessage& msg, float value, uint8_t system_state) {
        uint32_t now = AP_HAL::millis();
        
        switch (msg.condition.type) {
            case ALWAYS:
                return true;
                
            case VALUE_THRESHOLD:
                if (msg.condition.value_threshold.above) {
                    return value > msg.condition.value_threshold.threshold;
                } else {
                    return value < msg.condition.value_threshold.threshold;
                }
                
            case RATE_CHANGE: {
                if (msg.last_log_time == 0) return true;  // First time
                
                float dt = (now - msg.last_log_time) / 1000.0f;  // seconds
                if (dt > 0) {
                    float rate = fabs(value - msg.last_value) / dt;
                    return rate > msg.condition.rate_change.max_rate;
                }
                return false;
            }
            
            case TIME_INTERVAL:
                return (now - msg.last_log_time) >= msg.condition.time_interval.interval_ms;
                
            case SYSTEM_STATE:
                return system_state == msg.condition.system_state.required_state;
                
            case ON_ERROR:
                return system_state != 0;  // Any non-zero state is error
                
            default:
                return false;
        }
    }
};
```

## Reference Implementation

### Complete Integration Example

Here's a comprehensive example integrating all the concepts covered in this guide:

```cpp
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// Message definitions
enum MyLogMessages {
    LOG_SYSTEM_STATE_MSG = 1,
    LOG_SENSOR_DATA_MSG = 2,
    LOG_PERFORMANCE_MSG = 3,
    LOG_ERROR_MSG = 4
};

struct PACKED log_SystemState {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint8_t  mode;
    bool     armed;
    float    battery_voltage;
    float    cpu_load;
    uint32_t free_memory;
};

struct PACKED log_SensorData {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float    accel[3];
    float    gyro[3];
    float    pressure;
    float    temperature;
};

struct PACKED log_Performance {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    uint32_t loop_count;
    uint32_t max_loop_time;
    uint32_t avg_loop_time;
    uint32_t log_write_time;
};

// Message structure definitions
static const struct LogStructure log_structure[] = {
    LOG_COMMON_STRUCTURES,
    
    { LOG_SYSTEM_STATE_MSG, sizeof(log_SystemState),
      "SYST", "QBBffL",
      "TimeUS,Mode,Armed,BatV,CPU,FreeMem",
      "s--v%-", "F--000" },
      
    { LOG_SENSOR_DATA_MSG, sizeof(log_SensorData),
      "SENS", "QfffffffPO",
      "TimeUS,AccX,AccY,AccZ,GyrX,GyrY,GyrZ,Press,Temp",
      "soooEEEPO", "F--------" },
      
    { LOG_PERFORMANCE_MSG, sizeof(log_Performance),
      "PERF", "QLLLL",
      "TimeUS,LoopCnt,MaxLoop,AvgLoop,LogTime",
      "s----", "F0000" }
};

class ComprehensiveLoggerExample : public AP_HAL::HAL::Callbacks {
public:
    void setup() override;
    void loop() override;

private:
    // Core components
    AP_Int32 log_bitmask;
    AP_Logger logger;
    AP_Scheduler scheduler;
    
    // Integration components
    LoggerIntegrationTester tester;
    LoggerStateMonitor monitor;
    AdaptiveRateLimiter rate_limiter;
    
    // Timing variables
    uint32_t last_system_log = 0;
    uint32_t last_sensor_log = 0;
    uint32_t last_performance_log = 0;
    
    // Performance tracking
    uint32_t loop_count = 0;
    uint32_t max_loop_time = 0;
    uint32_t total_loop_time = 0;
    
    // Logging channels
    uint8_t system_channel;
    uint8_t sensor_channel;
    uint8_t performance_channel;
    
    // Methods
    void init_logging();
    void log_system_state();
    void log_sensor_data();
    void log_performance_data();
    void update_performance_metrics();
    void setup_rate_limiting();
};

void ComprehensiveLoggerExample::setup() {
    hal.console->printf("Comprehensive Logger Integration Example\n");
    hal.console->printf("=========================================\n");
    
    // Initialize core systems
    scheduler.init();
    
    // Initialize logging
    init_logging();
    
    // Setup rate limiting
    setup_rate_limiting();
    
    // Run integration tests
    if (tester.run_all_tests()) {
        hal.console->printf("All integration tests PASSED\n");
    } else {
        hal.console->printf("Some integration tests FAILED\n");
    }
    
    // Register scheduler tasks
    scheduler.register_timer_process(FUNCTOR_BIND_MEMBER(&ComprehensiveLoggerExample::log_system_state, void));
    scheduler.register_timer_process(FUNCTOR_BIND_MEMBER(&ComprehensiveLoggerExample::log_sensor_data, void));
    scheduler.register_timer_process(FUNCTOR_BIND_MEMBER(&ComprehensiveLoggerExample::log_performance_data, void));
    
    // Enable debug monitoring
    monitor.enable_debug_output(true);
    
    hal.console->printf("Setup complete - starting logging\n");
}

void ComprehensiveLoggerExample::init_logging() {
    hal.console->printf("Initializing comprehensive logging system...\n");
    
    // Configure logging bitmask
    log_bitmask.set((uint32_t)-1);
    
    // Initialize logger
    logger.init(log_bitmask, log_structure, ARRAY_SIZE(log_structure));
    logger.set_vehicle_armed(true);
    
    // Configure backends for optimal performance
    #if HAL_LOGGING_FILESYSTEM_ENABLED
    logger.set_file_bufsize(32768);    // 32KB buffer
    logger.set_min_MB_free(50);        // Keep 50MB free
    #endif
    
    #if HAL_LOGGING_MAVLINK_ENABLED
    logger.set_mav_bufsize(16384);     // 16KB MAVLink buffer
    logger.set_mav_ratemax(25.0f);     // 25Hz max rate
    #endif
    
    // Write startup message
    logger.Write_Message("Comprehensive Logger Example Started");
    
    // Log initial system configuration
    logger.Write("INIT",
                 "TimeUS,Version,Platform,Backends,BufferSize",
                 "QnBBL",
                 AP_HAL::micros64(),
                 "V1.0",
                 CONFIG_HAL_BOARD,
                 logger.backend_count(),
                 logger.bufferspace_total());
}

void ComprehensiveLoggerExample::setup_rate_limiting() {
    // Register different logging channels with priorities
    system_channel = rate_limiter.register_channel(10, 3.0f);      // 10Hz, high priority
    sensor_channel = rate_limiter.register_channel(100, 2.0f);     // 100Hz, medium priority  
    performance_channel = rate_limiter.register_channel(1, 1.0f);  // 1Hz, low priority
}

void ComprehensiveLoggerExample::loop() {
    uint32_t loop_start = AP_HAL::micros();
    
    // Update performance metrics
    update_performance_metrics();
    
    // Periodic logging based on rate limiter
    if (rate_limiter.should_log(system_channel)) {
        log_system_state();
    }
    
    if (rate_limiter.should_log(sensor_channel)) {
        log_sensor_data();
    }
    
    if (rate_limiter.should_log(performance_channel)) {
        log_performance_data();
    }
    
    // Monitor logger status
    monitor.periodic_status_check();
    
    // Adaptive rate control based on system load
    float cpu_load = hal.util->get_cpu_load_percent();
    rate_limiter.adjust_rates_for_load(cpu_load);
    
    // Update loop performance tracking
    uint32_t loop_time = AP_HAL::micros() - loop_start;
    total_loop_time += loop_time;
    if (loop_time > max_loop_time) {
        max_loop_time = loop_time;
    }
    loop_count++;
    
    // Small delay to prevent overwhelming
    hal.scheduler->delay(1);
}

void ComprehensiveLoggerExample::log_system_state() {
    struct log_SystemState pkt = {
        LOG_PACKET_HEADER_INIT(LOG_SYSTEM_STATE_MSG),
        time_us        : AP_HAL::micros64(),
        mode           : 1,  // Example mode
        armed          : true,
        battery_voltage: 12.6f,  // Example voltage
        cpu_load       : hal.util->get_cpu_load_percent(),
        free_memory    : hal.util->available_memory()
    };
    
    if (!logger.WriteBlock(&pkt, sizeof(pkt))) {
        hal.console->printf("Failed to write system state\n");
    }
}

void ComprehensiveLoggerExample::log_sensor_data() {
    // Using Write API for sensor data
    logger.Write("SENS",
                 "TimeUS,AccX,AccY,AccZ,GyrX,GyrY,GyrZ,Press,Temp",
                 "Qffffffff",
                 AP_HAL::micros64(),
                 0.1f, 0.2f, 9.8f,     // Accelerometer (m/s²)
                 0.01f, 0.02f, 0.05f,  // Gyroscope (rad/s)
                 101325.0f,            // Pressure (Pa)
                 25.5f);               // Temperature (°C)
}

void ComprehensiveLoggerExample::log_performance_data() {
    uint32_t avg_loop_time = (loop_count > 0) ? (total_loop_time / loop_count) : 0;
    
    struct log_Performance pkt = {
        LOG_PACKET_HEADER_INIT(LOG_PERFORMANCE_MSG),
        time_us        : AP_HAL::micros64(),
        loop_count     : loop_count,
        max_loop_time  : max_loop_time,
        avg_loop_time  : avg_loop_time,
        log_write_time : 0  // Would need to measure this
    };
    
    logger.WriteBlock(&pkt, sizeof(pkt));
    
    // Reset counters
    max_loop_time = 0;
    total_loop_time = 0;
    loop_count = 0;
}

void ComprehensiveLoggerExample::update_performance_metrics() {
    // Monitor logger performance
    if (logger.num_dropped() > 0) {
        static uint32_t last_dropped_count = 0;
        if (logger.num_dropped() > last_dropped_count) {
            hal.console->printf("WARNING: %u messages dropped\n", 
                               logger.num_dropped() - last_dropped_count);
            last_dropped_count = logger.num_dropped();
        }
    }
    
    // Check buffer health
    uint32_t buffer_used = logger.bufferspace_used();
    uint32_t buffer_total = logger.bufferspace_total();
    if (buffer_used > (buffer_total * 8 / 10)) {  // >80% used
        hal.console->printf("WARNING: Logger buffer %u%% full\n", 
                           (buffer_used * 100) / buffer_total);
    }
}

// Required globals
GCS_Dummy _gcs;
static ComprehensiveLoggerExample example;

AP_HAL_MAIN_CALLBACKS(&example);
```

### Key Integration Takeaways

1. **Start with Basic Structure**: Begin with simple message definitions and basic WriteBlock operations
2. **Performance First**: Always measure and optimize logging performance impact
3. **Backend Awareness**: Configure backends appropriately for your platform and storage requirements
4. **Rate Management**: Implement intelligent rate limiting to balance data capture with system performance
5. **Error Handling**: Always check return values and monitor logging health
6. **Testing**: Use comprehensive testing to validate integration before deployment
7. **Monitoring**: Implement continuous monitoring of logger status and performance
8. **Platform Optimization**: Optimize configuration for specific hardware platforms and memory constraints

This integration guide provides the foundation for successfully implementing AP_Logger in any ArduPilot-based vehicle system or custom application requiring high-performance embedded logging capabilities.

For additional information, see the [API Reference](api-reference.md) and [Examples](examples.md) documentation.