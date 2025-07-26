# ArduPlane Logging System API Documentation

## Overview

The ArduPlane logging system provides comprehensive flight data recording, real-time telemetry streaming, and post-flight analysis capabilities. This high-performance, embedded logging framework captures critical flight parameters at configurable rates up to 1000Hz, enabling detailed analysis of aircraft performance, system health, and safety events.

The logging system is implemented through the AP_Logger framework with ArduPlane-specific message formats and data collection methods. It supports multiple storage backends including SD card storage, SPI DataFlash memory, and real-time MAVLink streaming to ground control stations.

**Key Features:**
- **High-Rate Data Logging**: Up to 1000Hz sustained logging rates for critical flight data
- **Multiple Storage Backends**: SD card, DataFlash, and streaming telemetry support
- **Structured Binary Format**: Efficient message packing with type-safe definitions
- **Real-Time Analysis**: Live telemetry streaming and post-flight log analysis support
- **Safety Integration**: Critical event logging and failure mode documentation

## Architecture Overview

```mermaid
graph TB
    subgraph "ArduPlane Logging Architecture"
        subgraph "Data Sources"
            DS1[Flight Control Systems<br/>Attitude, Navigation, Control]
            DS2[Sensor Systems<br/>IMU, GPS, Airspeed, Barometer]
            DS3[Vehicle Status<br/>Battery, RC, Safety Systems]
            DS4[Actuator Systems<br/>Servo Outputs, Motor Commands]
        end
        
        subgraph "Logging API Layer"
            API1[Log_Write_Attitude<br/>Attitude and PID data]
            API2[Log_Write_Control_Tuning<br/>Control performance]
            API3[Log_Write_Nav_Tuning<br/>Navigation state]
            API4[Log_Write_Status<br/>Vehicle status]
            API5[Log_Write_RC<br/>RC input/output]
        end
        
        subgraph "AP_Logger Framework"
            FW1[Message Queue<br/>Rate-limited buffering]
            FW2[Format Registry<br/>Message definitions]
            FW3[Backend Router<br/>Multi-output support]
        end
        
        subgraph "Storage Backends"
            SB1[File Backend<br/>SD Card ~400Hz]
            SB2[DataFlash Backend<br/>SPI Flash ~1000Hz]
            SB3[MAVLink Backend<br/>Telemetry ~50Hz]
            SB4[Block Backend<br/>Emergency buffer]
        end
        
        subgraph "Analysis Tools"
            AT1[Mission Planner<br/>Log Review & Graphs]
            AT2[MAVExplorer<br/>Python Analysis]
            AT3[Ground Control Station<br/>Real-time monitoring]
        end
    end
    
    DS1 --> API1
    DS2 --> API2
    DS3 --> API3
    DS4 --> API4
    DS1 --> API5
    
    API1 --> FW1
    API2 --> FW2
    API3 --> FW3
    API4 --> FW1
    API5 --> FW2
    
    FW1 --> SB1
    FW2 --> SB2
    FW3 --> SB3
    FW1 --> SB4
    
    SB1 --> AT1
    SB2 --> AT2
    SB3 --> AT3
    SB4 --> AT1
```

## Core Logging API Methods

### Attitude and Control Logging

#### `Log_Write_Attitude()`

**@brief** Records aircraft attitude, control targets, and PID controller performance data

**@details** This method captures comprehensive attitude control information including desired vs. achieved attitude values, PID controller states for roll/pitch/yaw channels, and quadplane-specific control data when available. Data is logged at rates up to 400Hz for detailed control loop analysis.

**Source:** `ArduPlane/Log.cpp:6-58`

```cpp
/**
 * @brief Write attitude and PID controller data to flight log
 * 
 * @details Records current aircraft attitude, navigation targets, and PID
 *          controller performance for all control axes. For quadplane aircraft,
 *          logs both fixed-wing and multirotor control data when active.
 * 
 * @note Called at main loop rate (typically 400Hz) when MASK_LOG_ATTITUDE_FULLRATE enabled
 * @warning Critical for flight performance analysis - ensure sufficient storage space
 * 
 * @see Log_Write_FullRate() for scheduling details
 * @see should_log() for rate control configuration
 */
void Plane::Log_Write_Attitude(void);
```

**Data Fields Captured:**
- **Navigation Targets**: nav_roll_cd, nav_pitch_cd (commanded attitude in centidegrees)
- **Achieved Attitude**: Current roll/pitch from AHRS system
- **PID Controllers**: Roll (PIDR), Pitch (PIDP), Yaw (PIDY), Steering (PIDS)
- **Quadplane PIDs**: Rate controllers (PIQR, PIQP, PIQY), position control (PIQA, PIDN, PIDE)
- **Tailsitter Data**: Speed scaling and control surface compensation

**Performance Characteristics:**
- **Logging Rate**: 400Hz (MASK_LOG_ATTITUDE_FULLRATE), 25Hz (MASK_LOG_ATTITUDE_FAST), 10Hz (MASK_LOG_ATTITUDE_MED)
- **Data Size**: Variable based on vehicle configuration and active control modes
- **Critical Priority**: High - essential for flight control analysis

#### `Log_Write_Control_Tuning()`

**@brief** Records control system performance metrics and actuator outputs

**@details** Captures detailed control system state including throttle demands, airspeed estimates, control surface deflections, and energy management data from the TECS controller. Essential for performance tuning and troubleshooting control issues.

**Source:** `ArduPlane/Log.cpp:94-128`

```cpp
/**
 * @brief Write control tuning information for performance analysis
 * 
 * @details Logs comprehensive control system state including:
 *          - Navigation commands vs. achieved attitude
 *          - Throttle and control surface outputs
 *          - Airspeed estimation and energy management
 *          - TECS controller demands and performance
 * 
 * @param None
 * @return void
 * 
 * @note Packet size: 22 bytes (LOG_CTUN_MSG)
 * @warning Throttle and airspeed data critical for energy management analysis
 * 
 * @see TECS_controller.get_throttle_demand() for energy management
 * @see ahrs.airspeed_estimate() for airspeed source information
 */
void Plane::Log_Write_Control_Tuning();
```

**Message Structure:**
```cpp
struct PACKED log_Control_Tuning {
    LOG_PACKET_HEADER;
    uint64_t time_us;           // Timestamp in microseconds
    int16_t nav_roll_cd;        // Desired roll in centidegrees
    int16_t roll;               // Achieved roll in centidegrees
    int16_t nav_pitch_cd;       // Desired pitch in centidegrees
    int16_t pitch;              // Achieved pitch in centidegrees
    float throttle_out;         // Scaled throttle output (-100 to 100)
    float rudder_out;           // Scaled rudder output (-4500 to 4500)
    float throttle_dem;         // TECS throttle demand
    float airspeed_estimate;    // Current airspeed estimate (m/s)
    uint8_t airspeed_estimate_status; // Estimate type/quality
    float synthetic_airspeed;   // DCM synthetic airspeed estimate
    float EAS2TAS;             // Equivalent to true airspeed ratio
    int32_t groundspeed_undershoot; // Minimum groundspeed undershoot
};
```

**Safety Considerations:**
- **@warning** Monitor throttle_dem vs throttle_out for energy management issues
- **@warning** Airspeed_estimate_status indicates reliability of airspeed data
- **@warning** Large nav vs achieved attitude differences indicate control problems

### Navigation Logging

#### `Log_Write_Nav_Tuning()`

**@brief** Records navigation system performance and waypoint tracking data

**@details** Captures comprehensive navigation state including distance to waypoints, bearing errors, altitude control performance, and cross-track error information. Critical for analyzing navigation accuracy and waypoint following performance.

**Source:** `ArduPlane/Log.cpp:181-200`

```cpp
/**
 * @brief Write navigation tuning data for waypoint tracking analysis
 * 
 * @details Records navigation controller performance including:
 *          - Waypoint distance and bearing information
 *          - Cross-track error and integral compensation
 *          - Altitude control errors and targets
 *          - Airspeed control performance
 * 
 * @param None
 * @return void
 * 
 * @note Essential for analyzing navigation accuracy and controller tuning
 * @warning Large cross-track errors may indicate navigation controller issues
 * 
 * @see nav_controller->target_bearing_cd() for bearing calculations
 * @see calc_altitude_error_cm() for altitude control analysis
 */
void Plane::Log_Write_Nav_Tuning();
```

**Message Structure:**
```cpp
struct PACKED log_Nav_Tuning {
    LOG_PACKET_HEADER;
    uint64_t time_us;           // Timestamp in microseconds
    float wp_distance;          // Distance to current waypoint (m)
    int16_t target_bearing_cd;  // Bearing to waypoint (centidegrees)
    int16_t nav_bearing_cd;     // Desired vehicle heading (centidegrees)
    int16_t altitude_error_cm;  // Altitude error (cm)
    float xtrack_error;         // Cross-track error (m)
    float xtrack_error_i;       // Cross-track error integral
    float airspeed_error;       // Airspeed error (m/s)
    int32_t target_lat;         // Target latitude (1e7 degrees)
    int32_t target_lng;         // Target longitude (1e7 degrees)
    int32_t target_alt_wp;      // Waypoint altitude (cm)
    int32_t target_alt_tecs;    // TECS target altitude (cm)
    int32_t target_airspeed;    // Target airspeed (cm/s)
};
```

**Analysis Applications:**
- **Navigation Accuracy**: Monitor wp_distance and xtrack_error for path following performance
- **Altitude Control**: Compare target_alt_wp vs target_alt_tecs for energy management
- **Bearing Control**: Analyze target_bearing_cd vs nav_bearing_cd for heading accuracy

### System Status Logging

#### `Log_Write_Status()`

**@brief** Records critical vehicle state and safety system status

**@details** Captures comprehensive vehicle status including flight state detection, arming status, safety switch state, crash detection, and impact monitoring. Essential for safety analysis and troubleshooting system behaviors.

**Source:** `ArduPlane/Log.cpp:216-233`

```cpp
/**
 * @brief Write vehicle status information for safety and state analysis
 * 
 * @details Records comprehensive vehicle state including:
 *          - Flight state detection and probability
 *          - Arming and safety system status
 *          - Crash and impact detection state
 *          - Flight stage and throttle suppression
 * 
 * @param None
 * @return void
 * 
 * @note Critical for safety analysis and incident investigation
 * @warning is_crashed and impact flags indicate potential safety events
 * 
 * @see is_flying() for flight state detection algorithm
 * @see crash_state for crash detection details
 */
void Plane::Log_Write_Status();
```

**Message Structure:**
```cpp
struct PACKED log_Status {
    LOG_PACKET_HEADER;
    uint64_t time_us;           // Timestamp in microseconds
    uint8_t is_flying;          // Flight state (0=ground, 1=flying)
    float is_flying_probability; // Flight detection confidence
    uint8_t armed;              // Vehicle armed state
    uint8_t safety;             // Safety switch state
    bool is_crashed;            // Crash detection flag
    bool is_still;              // Vehicle motion detection
    uint8_t stage;              // Current flight stage
    bool impact;                // Impact detection flag
    bool throttle_supressed;    // Throttle suppression state
};
```

**Safety Analysis:**
- **@warning** is_crashed flag indicates crash detection algorithm activation
- **@warning** impact flag shows potential collision or hard landing
- **@warning** throttle_supressed indicates safety intervention

### Actuator Output Logging

#### `Log_Write_AETR()`

**@brief** Records normalized control surface and actuator outputs

**@details** Captures pre-mixer control surface outputs including aileron, elevator, throttle, rudder, flap, and steering commands. Includes speed scaling information for control effectiveness analysis.

**Source:** `ArduPlane/Log.cpp:247-262`

```cpp
/**
 * @brief Write actuator output data for control surface analysis
 * 
 * @details Records normalized control surface outputs before mixing:
 *          - Primary control surfaces (aileron, elevator, rudder)
 *          - Throttle and secondary controls (flaps, steering)
 *          - Speed scaling factor for control effectiveness
 * 
 * @param None
 * @return void
 * 
 * @note Values represent pre-mixer outputs in standard ranges
 * @warning Speed scaler affects control surface authority at different airspeeds
 * 
 * @see SRV_Channels::get_output_scaled() for output scaling details
 * @see get_speed_scaler() for airspeed-based control scaling
 */
void Plane::Log_Write_AETR();
```

**Message Structure:**
```cpp
struct PACKED log_AETR {
    LOG_PACKET_HEADER;
    uint64_t time_us;           // Timestamp in microseconds
    float aileron;              // Pre-mixer aileron output (-4500 to 4500)
    float elevator;             // Pre-mixer elevator output (-4500 to 4500)
    float throttle;             // Pre-mixer throttle output (-100 to 100)
    float rudder;               // Pre-mixer rudder output (-4500 to 4500)
    float flap;                 // Pre-mixer flap output (0 to 100)
    float steering;             // Pre-mixer steering output (-4500 to 4500)
    float speed_scaler;         // Surface movement/airspeed scaling
};
```

#### `Log_Write_RC()`

**@brief** Records RC input and output channel data with signal quality

**@details** Comprehensive logging of RC system state including input channels, output channels, RSSI data, and actuator outputs. Essential for analyzing pilot input and system response.

**Source:** `ArduPlane/Log.cpp:264-274`

```cpp
/**
 * @brief Write RC input/output data for pilot interface analysis
 * 
 * @details Records complete RC system state including:
 *          - RC input channels (RCIN message)
 *          - Servo output channels (RCOUT message)
 *          - Signal strength information (RSSI message)
 *          - Actuator output data (AETR message)
 * 
 * @param None
 * @return void
 * 
 * @note Combines multiple message types for comprehensive RC analysis
 * @warning Monitor RSSI data for signal quality and failsafe conditions
 * 
 * @see logger.Write_RCIN() for input channel details
 * @see logger.Write_RCOUT() for servo output details
 */
void Plane::Log_Write_RC(void);
```

## High-Rate Logging Framework

### `Log_Write_FullRate()`

**@brief** Manages high-frequency logging operations with priority-based scheduling

**@details** Controls the highest rate logging operations in ArduPlane, implementing hierarchical rate selection where higher rates override lower ones. Manages both attitude data and harmonic notch filter logging at rates up to 8000Hz.

**Source:** `ArduPlane/Log.cpp:61-73`

```cpp
/**
 * @brief Execute full-rate logging operations for critical flight data
 * 
 * @details Implements hierarchical logging rate selection:
 *          - MASK_LOG_ATTITUDE_FULLRATE: 400-8000Hz attitude logging
 *          - MASK_LOG_ATTITUDE_FAST: 25Hz attitude logging
 *          - MASK_LOG_ATTITUDE_MED: 10Hz attitude logging
 *          - MASK_LOG_NOTCH_FULLRATE: High-rate notch filter logging
 * 
 * @param None
 * @return void
 * 
 * @note Called from main control loop at configured rate
 * @warning High-rate logging requires sufficient storage and CPU bandwidth
 * 
 * @see should_log() for logging mask configuration
 * @see AP::ins().write_notch_log_messages() for IMU harmonic notch data
 */
void Plane::Log_Write_FullRate(void);
```

**Logging Rate Hierarchy:**
```cpp
// Rate priorities (highest rate selected wins)
MASK_LOG_ATTITUDE_FULLRATE  // 400-8000Hz - Critical control analysis
MASK_LOG_ATTITUDE_FAST      // 25Hz - Standard flight monitoring  
MASK_LOG_ATTITUDE_MED       // 10Hz - Basic flight logging
```

## Data Flow Architecture

```mermaid
flowchart TD
    subgraph "Real-Time Data Pipeline"
        A[Sensor Data<br/>8kHz IMU, 10Hz GPS] --> B[State Estimation<br/>EKF Processing]
        B --> C[Control Loops<br/>Attitude & Navigation]
        C --> D[Logging API<br/>Message Generation]
        D --> E[AP_Logger Queue<br/>Rate-Limited Buffer]
        E --> F[Storage Backend<br/>Async Write Operations]
    end
    
    subgraph "Message Priority System"
        G[Critical Messages<br/>Safety Events, Failsafes]
        H[High Priority<br/>Attitude, Navigation State]
        I[Normal Priority<br/>Sensor Health, Battery]
        J[Low Priority<br/>Statistics, Debug Info]
    end
    
    subgraph "Storage Performance"
        K[SD Card Backend<br/>~400Hz Sustained]
        L[DataFlash Backend<br/>~1000Hz Burst]
        M[MAVLink Streaming<br/>~50Hz Real-time]
        N[Emergency Buffer<br/>RAM-based backup]
    end
    
    subgraph "Analysis Integration"
        O[Mission Planner<br/>Graphical Analysis]
        P[MAVExplorer<br/>Python Scripts]
        Q[Ground Station<br/>Real-time Display]
        R[Custom Tools<br/>pymavlink API]
    end
    
    D --> G
    D --> H
    D --> I
    D --> J
    
    E --> K
    E --> L
    E --> M
    E --> N
    
    F --> O
    K --> P
    M --> Q
    L --> R
```

## Advanced Logging Features

### Quadplane-Specific Logging

#### VTOL Transition Logging

```cpp
/**
 * @brief Quadplane control tuning message structure
 * 
 * @details Records VTOL-specific control data including:
 *          - Throttle inputs and hover throttle estimation
 *          - Altitude control performance in vertical modes
 *          - Transition state and throttle mixing values
 *          - Assistance flags for control analysis
 * 
 * @note Message type: QTUN, logged during quadplane operations
 * @warning Monitor transition state for mode switching analysis
 */
struct log_QControl_Tuning {
    uint64_t time_us;           // Timestamp
    float throttle_in;          // Pilot throttle input
    float angle_boost;          // Angle-based throttle boost
    float throttle_out;         // Motor throttle output
    float throttle_hover;       // Calculated hover throttle
    float desired_alt;          // Desired altitude (m)
    float inav_alt;             // Inertial navigation altitude
    float baro_alt;             // Barometric altitude
    float desired_climb_rate;   // Desired climb rate (m/s)
    float climb_rate;           // Actual climb rate (m/s)
    float throttle_mix;         // Transition throttle mix (0-1)
    uint8_t transition_state;   // Transition state machine
    uint8_t assistance_flags;   // Control assistance bitmask
};
```

#### Tailsitter Logging

```cpp
/**
 * @brief Tailsitter-specific control data logging
 * 
 * @details Records tailsitter aircraft control parameters:
 *          - Throttle scaling for tilt motors
 *          - Speed scaling for control surfaces
 *          - Minimum throttle from disk theory
 * 
 * @note Message type: TSIT, specific to tailsitter configurations
 * @see quadplane.tailsitter.write_log() for implementation
 */
void log_tailsitter_data();
```

### Guided Mode Logging

#### External Control Interface

```cpp
/**
 * @brief Log guided mode control commands from external systems
 * 
 * @details Records offboard guidance commands when in guided mode:
 *          - Airspeed targets and acceleration limits
 *          - Altitude targets and climb rates
 *          - Heading targets and turn rate limits
 * 
 * @param None
 * @return void
 * 
 * @note Only logs when control_mode == &mode_guided
 * @warning Monitor heading PID for external heading control performance
 * 
 * @see Log_Write_OFG_Guided() for offboard guidance details
 */
void Plane::Log_Write_Guided(void);
```

## Message Format Specifications

### Binary Message Structure

All ArduPlane log messages follow the standardized AP_Logger binary format:

```cpp
/**
 * @brief Standard log message header format
 * 
 * @details Every log message begins with a 3-byte header:
 *          - head1: 0xA3 (decimal 163) - Start marker
 *          - head2: 0x95 (decimal 149) - Format identifier  
 *          - msgid: Message type identifier
 * 
 * @note Header provides message synchronization and type identification
 * @warning Corrupted headers indicate storage medium issues
 */
#define LOG_PACKET_HEADER uint8_t head1, head2, msgid;
#define HEAD_BYTE1  0xA3    // Decimal 163
#define HEAD_BYTE2  0x95    // Decimal 149
```

### Format String Definitions

ArduPlane uses standardized format characters for efficient binary packing:

| Format | C Type | Description | Range/Usage |
|--------|--------|-------------|-------------|
| `Q` | uint64_t | Timestamp in microseconds | System uptime |
| `f` | float | 32-bit floating point | Sensor values, control outputs |
| `c` | int16_t * 100 | Centidegrees | Attitude angles |
| `e` | int32_t * 100 | Scaled integers | Large values with precision |
| `B` | uint8_t | Unsigned byte | Flags, status indicators |
| `L` | int32_t | Latitude/longitude | GPS coordinates (1e7 degrees) |

### Log Structure Definitions

```cpp
/**
 * @brief ArduPlane log message structure table
 * 
 * @details Defines all message formats with:
 *          - Message type identifiers
 *          - Binary format specifications  
 *          - Field labels and units
 *          - Streaming capabilities
 * 
 * @note Located in Plane::log_structure[] array
 * @see LogStructure.h for format character definitions
 */
const struct LogStructure Plane::log_structure[] = {
    // Control Tuning Message
    { LOG_CTUN_MSG, sizeof(log_Control_Tuning),     
      "CTUN", "QccccffffBffi",
      "TimeUS,NavRoll,Roll,NavPitch,Pitch,ThO,RdO,ThD,As,AsT,SAs,E2T,GU",
      "sdddd---n-n-n", "FBBBB---000-B", true },
    
    // Navigation Tuning Message  
    { LOG_NTUN_MSG, sizeof(log_Nav_Tuning),         
      "NTUN", "QfcccfffLLeee",
      "TimeUS,Dist,TBrg,NavBrg,AltE,XT,XTi,AsE,TLat,TLng,TAW,TAT,TAsp",
      "smddmmmnDUmmn", "F0BBB0B0GG000", true },
    
    // Vehicle Status Message
    { LOG_STATUS_MSG, sizeof(log_Status),
      "STAT", "QBfBBBBBBB",
      "TimeUS,isFlying,isFlyProb,Armed,Safety,Crash,Still,Stage,Hit,Sup",
      "s---------", "F---------", true }
};
```

## Telemetry Streaming API

### Real-Time Data Access

The logging system integrates with ArduPlane's telemetry streaming for real-time ground station monitoring:

```cpp
/**
 * @brief MAVLink telemetry integration for real-time logging
 * 
 * @details Provides real-time streaming of log data through:
 *          - MAVLink logging backend for live data streaming
 *          - Configurable message rates and priorities
 *          - Bandwidth adaptation based on link quality
 * 
 * @note Supports simultaneous local storage and streaming
 * @warning High streaming rates may overwhelm low-bandwidth links
 * 
 * @see GCS_MAVLink integration in gcs_interface.md
 * @see Telemetry rate configuration in parameters.md
 */
```

### Ground Station Integration

```mermaid
sequenceDiagram
    participant FC as Flight Controller
    participant Logger as AP_Logger
    participant MAVLink as MAVLink Backend  
    participant GCS as Ground Control Station
    
    Note over FC,GCS: Real-time Logging Flow
    
    FC->>Logger: Log_Write_Attitude()
    Logger->>Logger: Queue Message
    Logger->>MAVLink: Stream Message
    MAVLink->>GCS: MAVLink Telemetry
    
    Note over FC,GCS: Simultaneous Storage
    
    Logger->>Logger: File Backend Write
    Logger->>Logger: DataFlash Backend Write
    
    Note over FC,GCS: Log Download
    
    GCS->>MAVLink: Request Log List
    MAVLink->>Logger: Get Available Logs
    Logger-->>MAVLink: Log Metadata
    MAVLink-->>GCS: Available Logs
    
    GCS->>MAVLink: Download Request
    MAVLink->>Logger: Read Log Data
    Logger-->>MAVLink: Log Blocks
    MAVLink-->>GCS: Log Data Stream
```

## Post-Flight Analysis API

### Log Analysis Methods

```cpp
/**
 * @brief Log analysis API for post-flight performance evaluation
 * 
 * @details Provides access to logged flight data for analysis:
 *          - Binary log parsing and message extraction
 *          - Time-series data analysis and filtering
 *          - Performance metric calculation
 *          - Safety event identification and analysis
 * 
 * @note Uses pymavlink library for Python-based analysis
 * @see Mission Planner log review functionality
 * @see MAVExplorer for advanced analysis capabilities
 */
```

### Performance Analysis Tools

| Tool | Capability | Data Access | Use Case |
|------|------------|-------------|----------|
| **Mission Planner** | Graphical log review | Direct .bin file | General flight analysis |
| **MAVExplorer** | Python scripting | pymavlink API | Advanced analysis |
| **UAV Log Viewer** | Web-based analysis | Online upload | Quick review |
| **Custom Scripts** | Automated analysis | pymavlink/pandas | Batch processing |

### Critical Event Detection

```cpp
/**
 * @brief Safety event detection in flight logs
 * 
 * @details Automated detection of critical flight events:
 *          - Failsafe activations and recovery sequences
 *          - Control system saturation and instability
 *          - Navigation errors and GPS issues
 *          - Battery and power system anomalies
 * 
 * @param log_data Flight log data structure
 * @param event_criteria Detection threshold parameters
 * @return Array of detected safety events with timestamps
 * 
 * @warning Critical events require immediate analysis and corrective action
 * @note Supports automated fleet safety monitoring
 */
std::vector<SafetyEvent> detect_critical_events(const LogData& log_data);
```

## Storage Backend Configuration

### Backend Selection and Performance

```cpp
/**
 * @brief Storage backend configuration and performance characteristics
 * 
 * @details ArduPlane supports multiple logging backends:
 *          - File Backend: SD card storage with filesystem support
 *          - DataFlash Backend: High-speed SPI flash for critical data
 *          - MAVLink Backend: Real-time streaming to ground stations
 *          - Block Backend: Emergency RAM buffer for fault tolerance
 * 
 * @note Backend selection based on hardware configuration and requirements
 * @warning Monitor storage space and write performance for reliable logging
 */
```

### Performance Characteristics

| Backend | Max Rate | Capacity | Latency | Use Case |
|---------|----------|----------|---------|----------|
| **File (SD Card)** | ~400Hz | 32GB+ | 1-10ms | Long duration flights |
| **DataFlash** | ~1000Hz | 8-32MB | <1ms | High-rate critical data |
| **MAVLink Stream** | ~50Hz | Limited by link | 10-100ms | Real-time monitoring |
| **Block (RAM)** | ~800Hz | 1-2MB | <1ms | Emergency backup |

## Safety-Critical Logging Requirements

### Mandatory Log Messages

**@warning** The following messages are considered safety-critical and must be logged for incident analysis:

1. **Vehicle Status (STAT)**: Flight state, arming status, crash detection
2. **Safety Events**: All failsafe activations and recovery actions  
3. **Control Performance (CTUN)**: Control system health and performance
4. **Navigation State (NTUN)**: Position accuracy and waypoint tracking
5. **Battery Status**: Power system health and remaining capacity

### Failure Mode Logging

```cpp
/**
 * @brief Critical failure mode documentation requirements
 * 
 * @details Safety-critical systems must log:
 *          - Failsafe trigger conditions and timestamps
 *          - Recovery action sequences and outcomes
 *          - System state before, during, and after failures
 *          - Pilot intervention and override actions
 * 
 * @warning Incomplete failure logging may prevent root cause analysis
 * @note Required for accident investigation and system improvement
 * 
 * @see failsafe.cpp for failsafe implementation details
 * @see safety_systems.md for comprehensive safety documentation
 */
```

### Regulatory Compliance

For commercial operations, logging must meet regulatory requirements:

- **Minimum Logging Duration**: Retain logs for required investigation period
- **Data Integrity**: Ensure log data cannot be tampered with or corrupted
- **Event Logging**: Record all safety-critical events with precise timestamps
- **Access Control**: Secure log data access for authorized personnel only

## Integration Examples

### Basic Logging Setup

```cpp
// Enable comprehensive logging for flight analysis
void setup_flight_logging() {
    // Enable attitude logging at 25Hz
    g.log_bitmask |= MASK_LOG_ATTITUDE_FAST;
    
    // Enable control and navigation logging
    g.log_bitmask |= MASK_LOG_CTUN;
    g.log_bitmask |= MASK_LOG_NTUN;
    
    // Enable safety-critical status logging
    g.log_bitmask |= MASK_LOG_STATUS;
    
    // Enable RC input/output logging
    g.log_bitmask |= MASK_LOG_RC;
}
```

### Custom Message Logging

```cpp
/**
 * @brief Example custom message logging implementation
 * 
 * @details Demonstrates adding custom logging messages:
 *          - Define message structure with PACKED attribute
 *          - Add message definition to log_structure array
 *          - Implement logging method in vehicle code
 * 
 * @note Follow existing message format conventions
 * @warning Test message format compatibility with analysis tools
 */
struct PACKED log_Custom_Data {
    LOG_PACKET_HEADER;
    uint64_t time_us;
    float custom_value1;
    float custom_value2;
    uint8_t custom_status;
};

void Plane::Log_Write_Custom_Data() {
    struct log_Custom_Data pkt = {
        LOG_PACKET_HEADER_INIT(LOG_CUSTOM_MSG),
        time_us : AP_HAL::micros64(),
        custom_value1 : my_custom_sensor.get_value1(),
        custom_value2 : my_custom_sensor.get_value2(),
        custom_status : my_custom_sensor.get_status()
    };
    logger.WriteBlock(&pkt, sizeof(pkt));
}
```

## Troubleshooting and Diagnostics

### Common Logging Issues

1. **Storage Full**: Monitor available storage space and implement log rotation
2. **High CPU Usage**: Reduce logging rates or disable non-critical messages
3. **Missing Messages**: Check logging mask configuration and storage backend health
4. **Corrupted Logs**: Verify storage medium integrity and power system stability

### Diagnostic Commands

```cpp
/**
 * @brief Logging system diagnostic methods
 * 
 * @details Provides diagnostic capabilities for logging system health:
 *          - Storage space monitoring and alerts
 *          - Write performance measurement and optimization
 *          - Message queue status and overflow detection
 *          - Backend health monitoring and failover
 * 
 * @note Accessible through MAVLink commands and parameter interface
 * @see LOG_BACKEND_TYPE parameters for backend configuration
 */
```

### Performance Monitoring

```cpp
// Monitor logging performance metrics
void check_logging_performance() {
    // Check for message queue overflows
    if (logger.get_num_dropped() > 0) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Logging: %u messages dropped", 
                       logger.get_num_dropped());
    }
    
    // Monitor storage space remaining
    uint32_t space_remaining = logger.get_storage_free_space();
    if (space_remaining < STORAGE_WARNING_THRESHOLD) {
        gcs().send_text(MAV_SEVERITY_CRITICAL,
                       "Logging: Low storage space (%u bytes)",
                       space_remaining);
    }
}
```

## References

### Source Code Files
- **ArduPlane/Log.cpp**: Main logging implementation and message definitions
- **libraries/AP_Logger/**: Core logging framework and backend implementations  
- **libraries/AP_Logger/LogStructure.h**: Message format definitions and type system

### Related API Documentation
- **[Plane.md](Plane.md)**: Core Plane class interface and system integration
- **[sensors.md](sensors.md)**: Sensor data sources and integration methods
- **[gcs_interface.md](gcs_interface.md)**: MAVLink integration and telemetry streaming

### External Tools and Libraries
- **pymavlink**: Python library for log analysis and processing
- **Mission Planner**: Windows-based log review and analysis tool
- **MAVExplorer**: Advanced Python-based log analysis framework
- **UAV Log Viewer**: Web-based log analysis and visualization tool

### Technical Standards
- **MAVLink Protocol**: Telemetry streaming and log download protocols
- **AP_Logger Framework**: ArduPilot standardized logging infrastructure
- **Binary Log Format**: Efficient embedded data storage specifications

---

**Note**: This documentation covers the ArduPlane-specific logging implementation. For general AP_Logger framework details, refer to the libraries/AP_Logger documentation. For vehicle-agnostic logging concepts, see the main ArduPilot logging documentation.

**Safety Warning**: Proper logging configuration is essential for flight safety analysis. Always ensure adequate storage capacity and verify critical message logging before flight operations.