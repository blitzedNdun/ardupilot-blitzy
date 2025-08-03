# AP_Vehicle Library

## Overview

The AP_Vehicle library serves as the foundational orchestrator and central abstraction layer for all ArduPilot autonomous vehicle implementations. As the cornerstone of the ArduPilot architecture, this library provides a unified interface and shared functionality across all vehicle types including planes, multirotors, helicopters, rovers, boats, submarines, and hybrid configurations.

**Key Capabilities:**
- **Central Vehicle Orchestration**: Singleton-based architecture managing complete vehicle lifecycle from initialization through operational control to safe shutdown
- **Multi-Vehicle Platform Support**: Single codebase supporting diverse vehicle types through polymorphic interfaces and vehicle-specific specialization
- **Real-Time Control Foundation**: Integration with AP_Scheduler for deterministic task execution at frequencies up to 8kHz
- **Safety System Coordination**: Comprehensive failsafe management and pre-arm validation across all vehicle types
- **Parameter Management Integration**: Seamless coordination with AP_Param system for persistent configuration storage and vehicle-specific defaults

The AP_Vehicle class implements a singleton pattern that ensures only one vehicle instance exists per system, providing system-wide consistency and serving as the central coordination point for all autopilot operations. This design enables over 1 million deployed vehicles worldwide to operate safely with consistent behavior across diverse hardware platforms and operational environments.

## Architecture

```mermaid
classDiagram
    class AP_Vehicle {
        <<singleton>>
        -static AP_Vehicle* _singleton
        -bool likely_flying
        -uint32_t _last_flying_ms
        -ModeReason control_mode_reason
        -float G_Dt
        +AP_Vehicle()
        +static get_singleton() AP_Vehicle*
        +setup() void
        +loop() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +get_control_mode_reason() ModeReason
        +reboot(hold_in_bootloader) void
        +init_ardupilot()* void
        +load_parameters()* void
        +get_scheduler_tasks()* void
    }
    
    class Copter {
        +init_ardupilot() void
        +load_parameters() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +get_scheduler_tasks() void
    }
    
    class Plane {
        +init_ardupilot() void
        +load_parameters() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +get_scheduler_tasks() void
    }
    
    class Rover {
        +init_ardupilot() void
        +load_parameters() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +get_scheduler_tasks() void
    }
    
    class Sub {
        +init_ardupilot() void
        +load_parameters() void
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +get_scheduler_tasks() void
    }
    
    AP_Vehicle <|-- Copter
    AP_Vehicle <|-- Plane
    AP_Vehicle <|-- Rover
    AP_Vehicle <|-- Sub
    
    AP_Vehicle --> AP_Scheduler : manages
    AP_Vehicle --> AP_Param : coordinates
    AP_Vehicle --> AP_HAL : abstracts
    AP_Vehicle --> AP_AHRS : integrates
    AP_Vehicle --> AP_Logger : logs
    
    note for AP_Vehicle "Central singleton orchestrator\nManages complete vehicle lifecycle\nProvides unified interface"
    note for Copter "Multi-rotor implementation\nHover and precision flight"
    note for Plane "Fixed-wing implementation\nLong-range and energy efficient"
    note for Rover "Ground vehicle implementation\nWaypoint navigation on land"
    note for Sub "Underwater implementation\nDepth control and buoyancy"
```

### Core Components

| Component | Purpose | Key Responsibilities |
|-----------|---------|---------------------|
| **AP_Vehicle Base Class** | Central orchestrator and lifecycle manager | Singleton management, initialization sequencing, shared functionality |
| **Vehicle-Specific Implementations** | Specialized control algorithms | Flight/drive modes, control mixing, navigation strategies |
| **Parameter Integration** | Persistent configuration management | Vehicle-specific defaults, parameter validation, storage coordination |
| **Scheduler Integration** | Real-time task coordination | Multi-rate execution, deterministic timing, load balancing |
| **Safety System Coordination** | Comprehensive failsafe management | Pre-arm checks, multi-layer failsafes, emergency procedures |
| **Communication Protocol Integration** | External system interfaces | MAVLink, DroneCAN, DDS-XRCE protocols |

## Key Components

### Singleton Pattern Implementation

The AP_Vehicle class enforces a strict singleton pattern critical for real-time vehicle control:

**Source: `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 349-355`**

```cpp
AP_Vehicle() {
    if (_singleton) {
        AP_HAL::panic("Too many Vehicles");
    }
    AP_Param::setup_object_defaults(this, var_info);
    _singleton = this;
}

static AP_Vehicle *get_singleton();
```

**Key Features:**
- **Panic on Multiple Instances**: System immediately halts if multiple vehicle instances are attempted, preventing race conditions in real-time control loops
- **Global Access Point**: `AP::vehicle()` provides system-wide access to the singleton instance
- **Parameter System Integration**: Automatic parameter metadata initialization during construction

### Lifecycle Management

The AP_Vehicle class manages four distinct lifecycle phases:

```mermaid
stateDiagram-v2
    [*] --> Construction: Global Object Creation
    Construction --> Setup: setup() called by HAL
    Setup --> Operational: loop() continuous execution
    Operational --> Shutdown: reboot() or system halt
    Shutdown --> [*]: System restart
    
    state Setup {
        [*] --> ParameterLoad
        ParameterLoad --> HardwareInit
        HardwareInit --> SensorInit
        SensorInit --> VehicleSpecificInit
        VehicleSpecificInit --> SafetyChecks
        SafetyChecks --> [*]
    }
    
    state Operational {
        [*] --> FastTasks
        FastTasks --> MediumTasks
        MediumTasks --> SlowTasks
        SlowTasks --> FastTasks
        FastTasks --> FailsafeCheck
        FailsafeCheck --> FastTasks
    }
```

**Source: `/libraries/AP_Vehicle/AP_Vehicle.cpp:Lines 314-700`**

### Real-Time Scheduler Integration

The AP_Vehicle class coordinates with AP_Scheduler to provide deterministic multi-rate execution:

**Task Frequency Hierarchy:**
- **Fast Loop (400-8000Hz)**: Attitude control, motor mixing, critical safety monitoring
- **Medium Loop (50-400Hz)**: Position control, navigation, sensor processing
- **Slow Loop (10-50Hz)**: Communication, logging, mission processing
- **Very Slow Loop (1-10Hz)**: System health, diagnostics, maintenance

**Source: `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 1322-1424`**

### Multi-Vehicle Type Support

The library supports diverse vehicle types through compile-time configuration:

**Source: `/libraries/AP_Vehicle/AP_Vehicle_Type.h:Lines 67-202`**

| Vehicle Type | Build Constant | Primary Use Cases |
|--------------|----------------|------------------|
| **ArduCopter** | `APM_BUILD_ArduCopter` | Multi-rotor helicopters, precision flight, hover operations |
| **ArduPlane** | `APM_BUILD_ArduPlane` | Fixed-wing aircraft, VTOL, long-range missions |
| **Rover** | `APM_BUILD_Rover` | Ground vehicles, rovers, boats, autonomous navigation |
| **ArduSub** | `APM_BUILD_ArduSub` | Underwater vehicles, depth control, marine operations |
| **AntennaTracker** | `APM_BUILD_AntennaTracker` | Ground-based tracking systems |
| **Blimp** | `APM_BUILD_Blimp` | Lighter-than-air vehicles, airships |

## Integration Guide

### Adding AP_Vehicle to Your Project

1. **Include the Header**:
   ```cpp
   #include <AP_Vehicle/AP_Vehicle.h>
   ```

2. **Create Vehicle-Specific Instance**:
   ```cpp
   // In your main vehicle file (e.g., Copter.cpp)
   Copter copter;  // Creates singleton instance
   ```

3. **Access Singleton from Any Subsystem**:
   ```cpp
   AP_Vehicle *vehicle = AP::vehicle();
   if (vehicle != nullptr) {
       // Safe vehicle operations
       bool flying = vehicle->get_likely_flying();
   }
   ```

### Implementing a New Vehicle Type

To create a new vehicle type, implement these pure virtual methods:

**Source: `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 2495-2543`**

```cpp
class MyCustomVehicle : public AP_Vehicle {
protected:
    // Required implementations
    void init_ardupilot() override;
    void load_parameters() override;
    
public:
    // Required implementations
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    uint8_t get_mode() const override;
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, 
                           uint8_t &task_count, uint32_t &log_bit) override;
};
```

### Parameter Integration

Vehicle-specific parameter integration follows this pattern:

**Source: `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 3406-3456`**

```cpp
// Define parameter metadata array
const AP_Param::GroupInfo MyVehicle::var_info[] = {
    // Vehicle-specific parameters
    AP_GROUPINFO("MY_PARAM", 0, MyVehicle, my_parameter, DEFAULT_VALUE),
    
    // Subsystem integration
    AP_SUBGROUPINFO(motors, "MOT_", 1, MyVehicle, AP_Motors),
    AP_SUBGROUPINFO(attitude_control, "ATC_", 2, MyVehicle, AC_AttitudeControl),
    
    AP_GROUPEND
};
```

### Safety System Integration

Integrate with ArduPilot's comprehensive safety systems:

```cpp
// Pre-arm check integration
bool MyVehicle::pre_arm_checks() {
    // Vehicle-specific safety validation
    if (!check_vehicle_specific_safety()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "PreArm: Vehicle check failed");
        return false;
    }
    return true;
}

// Failsafe response coordination
void MyVehicle::failsafe_handler(FailsafeType type) {
    switch (type) {
        case FailsafeType::RADIO:
            set_mode(RTL_MODE, ModeReason::RADIO_FAILSAFE);
            break;
        case FailsafeType::BATTERY:
            set_mode(LAND_MODE, ModeReason::BATTERY_FAILSAFE);
            break;
    }
}
```

### Communication Protocol Integration

The AP_Vehicle integrates with multiple communication protocols:

**MAVLink Integration Example:**
```cpp
// Mode change via ground control station
void handle_set_mode_command(mavlink_set_mode_t* packet) {
    uint8_t requested_mode = packet->custom_mode;
    if (vehicle->set_mode(requested_mode, ModeReason::GCS_COMMAND)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Mode changed successfully");
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed");
    }
}
```

**Real-Time Telemetry Streaming:**
```cpp
// Continuous vehicle state reporting
void send_vehicle_telemetry() {
    bool flying = vehicle->get_likely_flying();
    uint32_t flight_time = vehicle->get_time_flying_ms();
    uint8_t current_mode = vehicle->get_mode();
    ModeReason mode_reason = vehicle->get_control_mode_reason();
    
    // Stream via MAVLink to ground control stations
    mavlink_msg_sys_status_pack(flying, flight_time, current_mode, mode_reason);
}
```

## Configuration Parameters

The AP_Vehicle base class provides fundamental parameters shared across all vehicle types:

**Source: `/libraries/AP_Vehicle/AP_Vehicle.cpp:Lines 37-288`**

### Core Parameter Groups

| Parameter Group | Prefix | Purpose | Example Parameters |
|----------------|--------|---------|-------------------|
| **Flight Mode Control** | `FLTMODE_` | Mode selection and restrictions | `FLTMODE_GCSBLOCK` (GCS mode blocking) |
| **Logging System** | `LOG_` | Data recording configuration | `LOG_BACKEND_TYPE`, `LOG_FILE_DSRMROT` |
| **Scripting System** | `SCR_` | Lua scripting configuration | `SCR_ENABLE`, `SCR_HEAP_SIZE` |
| **Network Communication** | `NET_` | Ethernet/WiFi settings | `NET_ENABLE`, `NET_IPADDR` |
| **Statistics Collection** | `STAT_` | Performance monitoring | `STAT_BOOTCNT`, `STAT_RUNTIME` |

### Vehicle-Specific Parameter Integration

Each vehicle type extends the base parameter set:

```cpp
// Example: Copter-specific parameter extensions
const AP_Param::GroupInfo Copter::var_info[] = {
    // Inherit base vehicle parameters
    AP_NESTEDGROUPINFO(AP_Vehicle, 0),
    
    // Copter-specific additions
    AP_GROUPINFO("ANGLE_MAX", 1, Copter, angle_max, 4500),
    AP_GROUPINFO("PILOT_SPEED_UP", 2, Copter, pilot_speed_up, 250),
    
    // Subsystem integration
    AP_SUBGROUPINFO(motors, "MOT_", 3, Copter, AP_MotorsMulticopter),
    
    AP_GROUPEND
};
```

### Safety-Critical Parameters

Critical parameters affecting vehicle safety:

| Parameter | Default | Purpose | Safety Impact |
|-----------|---------|---------|---------------|
| **FLTMODE_GCSBLOCK** | 0 | Bitmask of modes blocked from GCS | Prevents unauthorized mode changes |
| **LOG_BACKEND_TYPE** | 1 | Logging storage type | Critical for incident investigation |
| **SCR_ENABLE** | 0 | Enable Lua scripting | Controls autonomous behavior extension |

## Testing

### Unit Testing Framework

The AP_Vehicle library includes comprehensive unit tests:

**Test Structure:**
```
libraries/AP_Vehicle/tests/
├── test_ap_vehicle_singleton.cpp     # Singleton pattern validation
├── test_mode_transitions.cpp         # Flight mode change testing
├── test_parameter_integration.cpp    # Parameter system validation
├── test_lifecycle_management.cpp     # Setup/loop/shutdown testing
└── test_safety_systems.cpp          # Failsafe and pre-arm testing
```

**Running Unit Tests:**
```bash
# Build and run all AP_Vehicle tests
./waf configure --board sitl
./waf tests --test-filter="AP_Vehicle*"

# Run specific test categories
./waf tests --test-filter="test_mode_transitions"
```

### Integration Testing

**Software-in-the-Loop (SITL) Testing:**
```bash
# Test vehicle initialization and basic operation
cd ArduCopter
sim_vehicle.py --console --map

# Automated test suite execution
cd Tools/autotest
python autotest.py --vehicle=copter test.VehicleLifecycle
python autotest.py --vehicle=plane test.ParameterIntegration
```

### Hardware-in-the-Loop (HIL) Testing

**Real Hardware Validation:**
```bash
# Connect flight controller and run HIL tests
cd Tools/autotest
python autotest.py --vehicle=copter --board=CubeOrange test.SafetySystems
```

### Performance Testing

**Real-Time Performance Validation:**
```cpp
// Monitor control loop timing
void test_loop_performance() {
    uint32_t start_time = AP_HAL::micros();
    vehicle->loop();  // Execute one loop iteration
    uint32_t loop_time = AP_HAL::micros() - start_time;
    
    // Validate timing constraints
    assert(loop_time < 2500);  // Must complete within 2.5ms
}
```

**Memory Usage Testing:**
```cpp
// Validate memory consumption
void test_memory_usage() {
    size_t available_before = hal.util->available_memory();
    AP_Vehicle *vehicle = AP::vehicle();
    size_t available_after = hal.util->available_memory();
    
    size_t vehicle_memory = available_before - available_after;
    // Ensure vehicle uses less than 50% of available memory
    assert(vehicle_memory < (available_before / 2));
}
```

### Safety System Testing

**Failsafe Response Validation:**
```cpp
// Test radio failsafe response
void test_radio_failsafe() {
    // Simulate radio signal loss
    simulate_radio_loss();
    
    // Verify failsafe activation
    assert(vehicle->get_control_mode_reason() == ModeReason::RADIO_FAILSAFE);
    
    // Verify safe mode activation
    uint8_t current_mode = vehicle->get_mode();
    assert(current_mode == RTL_MODE || current_mode == LAND_MODE);
}
```

**Pre-Arm Check Testing:**
```cpp
// Validate pre-arm safety checks
void test_prearm_checks() {
    // Test with missing GPS
    disable_gps();
    assert(!vehicle->pre_arm_checks_pass());
    
    // Test with valid configuration
    enable_all_sensors();
    calibrate_all_sensors();
    assert(vehicle->pre_arm_checks_pass());
}
```

## Safety Considerations

### Critical Safety Systems

The AP_Vehicle library coordinates multiple safety-critical subsystems:

**Source: `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 1919-2192`**

#### Multi-Layer Failsafe Architecture

```mermaid
graph TD
    A[Normal Operation] --> B{Sensor Health Check}
    B -->|Failure| C[Sensor Failsafe]
    B -->|Healthy| D{Communication Check}
    D -->|Loss| E[Radio/GCS Failsafe]
    D -->|Healthy| F{Battery Check}
    F -->|Critical| G[Battery Failsafe]
    F -->|Healthy| H{GPS Check}
    H -->|Lost| I[GPS Failsafe]
    H -->|Healthy| J{System Health}
    J -->|Critical Error| K[Emergency Landing]
    J -->|Healthy| A
    
    C --> L[Automatic Sensor Switching]
    E --> M[Return to Launch/Land]
    G --> N[Immediate Emergency Landing]
    I --> O[Position Hold/Land]
    K --> P[Motor Cutoff/Parachute]
    
    L --> Q[Continue Mission if Safe]
    M --> R[Safe Landing Complete]
    N --> R
    O --> R
    P --> R
```

#### Pre-Arm Safety Validation

**Source: `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 1322-1424`**

The pre-arm system performs comprehensive validation before allowing vehicle operation:

| Safety Check Category | Validation Criteria | Failure Response |
|----------------------|-------------------|------------------|
| **Hardware Validation** | Safety switch, IOMCU, servo outputs, power system | Block arming, display errors |
| **Sensor Health** | IMU calibration, compass, GPS lock, barometer | Require recalibration or sensor replacement |
| **Configuration Validation** | Parameter integrity, mission validity, RC calibration | Parameter reset or mission upload required |
| **System State** | Battery voltage, failsafe config, EKF health, logging | Address specific system issues |

#### Emergency Response Procedures

**Crash Detection and Response:**
```cpp
// Automatic crash detection with immediate safety response
bool AP_Vehicle::is_crashed() const {
    // Multi-sensor crash detection
    if (detect_high_g_impact() || detect_attitude_anomaly() || detect_motor_failure()) {
        // Immediate safety actions
        emergency_motor_shutdown();
        activate_emergency_beacon();
        preserve_crash_data();
        return true;
    }
    return false;
}
```

**Battery Emergency Management:**
```cpp
// Multi-stage battery failsafe with escalating responses
void handle_battery_failsafe() {
    float battery_voltage = get_battery_voltage();
    
    if (battery_voltage < BATTERY_CRITICAL_VOLTAGE) {
        // Stage 3: Immediate emergency landing
        vehicle->set_mode(LAND_MODE, ModeReason::BATTERY_FAILSAFE);
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Battery critical - landing now");
    } else if (battery_voltage < BATTERY_LOW_VOLTAGE) {
        // Stage 2: Return to launch
        vehicle->set_mode(RTL_MODE, ModeReason::BATTERY_FAILSAFE);
        gcs().send_text(MAV_SEVERITY_WARNING, "WARNING: Battery low - returning to launch");
    } else if (battery_voltage < BATTERY_WARNING_VOLTAGE) {
        // Stage 1: Warning notification
        gcs().send_text(MAV_SEVERITY_WARNING, "CAUTION: Battery voltage low");
    }
}
```

#### Safety Design Principles

**Fail-Safe Default Behavior:**
- All safety systems default to the safest possible state
- Communication loss results in autonomous return-to-launch or landing
- Sensor failures trigger automatic backup sensor activation
- Critical system failures immediately activate emergency procedures

**Defense in Depth:**
- Multiple independent safety monitoring systems
- Redundant sensor configurations with automatic failover
- Hierarchical failsafe responses with escalating safety measures
- Hardware-independent safety systems (watchdog timers, backup processors)

**Operator Override Authority:**
- Manual pilot control maintains ultimate authority in most situations
- Hardware safety switches provide immediate emergency stops
- Ground control station retains command authority with proper authentication
- Emergency procedures can be overridden only with explicit acknowledgment

### Safety-Critical Code Paths

**Real-Time Control Loop Safety:**
```cpp
// Safety-critical main control loop with timing validation
void AP_Vehicle::loop() {
    uint32_t loop_start = AP_HAL::micros();
    
    // Execute time-critical control functions
    scheduler.run_fast_tasks();    // Attitude control, motor mixing
    
    // Validate timing constraints
    uint32_t loop_time = AP_HAL::micros() - loop_start;
    if (loop_time > CRITICAL_LOOP_TIME_US) {
        // Log timing violation and adjust system load
        logger.Write("PERF", "LoopOverrun: %u us", loop_time);
        scheduler.reduce_non_critical_tasks();
    }
    
    // Continue with lower-priority tasks
    scheduler.run_medium_tasks();  // Navigation, sensor processing
    scheduler.run_slow_tasks();    // Communication, logging
}
```

**Parameter Validation and Safety:**
```cpp
// Comprehensive parameter validation with safety bounds
bool validate_critical_parameter(const char* param_name, float value) {
    // Check safety-critical parameter bounds
    if (strcmp(param_name, "ANGLE_MAX") == 0) {
        // Limit maximum angle to prevent dangerous maneuvers
        return (value >= 1000 && value <= 8000);  // 10-80 degrees
    } else if (strcmp(param_name, "PILOT_SPEED_UP") == 0) {
        // Limit climb rate to safe values
        return (value >= 50 && value <= 500);     // 0.5-5 m/s
    }
    
    // Default validation for non-critical parameters
    return true;
}
```

**Mode Transition Safety:**
```cpp
// Safe mode transitions with comprehensive validation
bool AP_Vehicle::set_mode(const uint8_t new_mode, const ModeReason reason) {
    // Always document mode change reason for safety analysis
    control_mode_reason = reason;
    
    // Validate mode transition is safe for current vehicle state
    if (new_mode == AUTO_MODE && !mission_loaded()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: No mission loaded");
        return false;
    }
    
    if (new_mode == GUIDED_MODE && !gps_healthy()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: GPS required for GUIDED");
        return false;
    }
    
    // Execute safe mode transition with proper cleanup
    if (exit_current_mode() && enter_new_mode(new_mode)) {
        notify_mode_change_success();
        return true;
    }
    
    // Mode change failed - maintain current safe state
    gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: Unable to enter mode %u", new_mode);
    return false;
}
```

**System Health Monitoring:**
```cpp
// Continuous system health validation with automatic responses
void monitor_system_health() {
    // Monitor critical subsystem health
    if (!ins.healthy()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "CRITICAL: IMU failure detected");
        trigger_emergency_landing();
    }
    
    if (!gps.healthy() && mode_requires_gps()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "WARNING: GPS failure - switching to non-GPS mode");
        vehicle->set_mode(STABILIZE_MODE, ModeReason::GPS_GLITCH);
    }
    
    if (battery.get_voltage() < CRITICAL_BATTERY_VOLTAGE) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "EMERGENCY: Battery critical");
        vehicle->set_mode(LAND_MODE, ModeReason::BATTERY_FAILSAFE);
    }
}
```

These safety systems work together to provide multiple layers of protection, ensuring that vehicles can handle a wide range of failure scenarios while maintaining safe operation. The comprehensive approach to safety has enabled ArduPilot to achieve reliable operation across over 1 million deployed vehicles worldwide.

---

**Source References:**
- `/libraries/AP_Vehicle/AP_Vehicle.h` - Core class definition and interfaces
- `/libraries/AP_Vehicle/AP_Vehicle.cpp` - Implementation and initialization sequences  
- `/libraries/AP_Vehicle/AP_Vehicle_Type.h` - Vehicle type definitions and build system integration
- `/libraries/AP_Vehicle/ModeReason.h` - Mode change reason enumeration for safety analysis
- Vehicle-specific implementations in `ArduCopter/`, `ArduPlane/`, `Rover/`, `ArduSub/` directories
- Real-time scheduler integration in `/libraries/AP_Scheduler/`
- Parameter system integration in `/libraries/AP_Param/`
- Safety system implementations across multiple ArduPilot libraries