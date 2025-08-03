# AP_Vehicle Library

## Overview

The AP_Vehicle library serves as the foundational orchestrator for all ArduPilot autonomous vehicle implementations, providing a unified singleton-based architecture that manages the complete vehicle lifecycle from initialization through operational control to safe shutdown. This library abstracts common functionality shared across all vehicle types (planes, multirotors, helicopters, rovers, boats, submarines, and hybrid configurations) while enabling vehicle-specific specialization through polymorphic interfaces.

**Source:** `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 88-585`

As the central architectural component of ArduPilot, AP_Vehicle has been successfully deployed in over 1 million vehicles worldwide, demonstrating the effectiveness of its unified codebase approach for diverse autonomous vehicle applications.

### Key Capabilities

- **Multi-Vehicle Platform Support**: Single codebase supporting diverse vehicle types through vehicle-specific implementations built on shared libraries
- **Singleton Architecture**: Enforced singleton pattern ensuring system-wide consistency and preventing race conditions in real-time control loops
- **Real-Time Lifecycle Management**: Comprehensive setup() and loop() execution framework with deterministic timing guarantees
- **Safety-Critical State Management**: Unified mode transitions, arming procedures, and failsafe coordination across all vehicle types
- **Parameter Integration**: Complete parameter management system with persistent storage, validation, and cross-platform compatibility

## Architecture

### Class Hierarchy and Polymorphic Design

The AP_Vehicle library implements a sophisticated polymorphic architecture that enables a single codebase to support diverse vehicle types while maintaining type-specific control algorithms and operational characteristics.

```mermaid
classDiagram
    class AP_Vehicle {
        +setup() void
        +loop() void
        +set_mode(mode, reason) bool*
        +get_mode() uint8_t*
        +get_control_mode_reason() ModeReason
        +init_ardupilot()* void
        +load_parameters()* void
        +get_scheduler_tasks()* void
        -likely_flying bool
        -control_mode_reason ModeReason
        -G_Dt float
    }
    
    class Copter {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +load_parameters() void
        +get_scheduler_tasks() void
        +update_flight_mode() void
        +motors AP_Motors*
        +attitude_control AC_AttitudeControl*
    }
    
    class Plane {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +load_parameters() void
        +get_scheduler_tasks() void
        +update_flight_mode() void
        +SpdHgt_Controller AP_TECS*
        +L1_controller AP_L1_Control*
    }
    
    class Rover {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +load_parameters() void
        +get_scheduler_tasks() void
        +update_navigation() void
        +motors AP_MotorsUGV*
        +g2 ParametersG2
    }
    
    class Sub {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +load_parameters() void
        +get_scheduler_tasks() void
        +update_flight_mode() void
        +motors AP_Motors6DOF*
        +pos_control AC_PosControl*
    }
    
    class AntennaTracker {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +load_parameters() void
        +get_scheduler_tasks() void
        +update_tracking() void
        +nav Nav
        +servo_channels SRV_Channels*
    }
    
    class Blimp {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +load_parameters() void
        +get_scheduler_tasks() void
        +update_flight_mode() void
        +loiter Loiter*
        +motors AP_MotorsBlimp*
    }

    AP_Vehicle <|-- Copter
    AP_Vehicle <|-- Plane
    AP_Vehicle <|-- Rover
    AP_Vehicle <|-- Sub
    AP_Vehicle <|-- AntennaTracker
    AP_Vehicle <|-- Blimp
    
    note for AP_Vehicle "Pure virtual methods must be\nimplemented by all vehicle types"
    note for Copter "Multi-rotor helicopters\nVertical flight capability"
    note for Plane "Fixed-wing aircraft\nVTOL configurations"
    note for Rover "Ground vehicles\nBoats and wheeled platforms"
```

**Source:** Vehicle-specific implementations in `ArduCopter/`, `ArduPlane/`, `Rover/`, `ArduSub/`, `AntennaTracker/`, `Blimp/`

### System Integration Architecture

```mermaid
graph TB
    subgraph "AP_Vehicle Core Architecture"
        subgraph "Vehicle Abstraction Layer"
            VEHICLE[AP_Vehicle Singleton]
            LIFECYCLE[Lifecycle Management]
            MODE_MGR[Mode Management]
            SAFETY[Safety Coordination]
        end
        
        subgraph "Core System Services"
            SCHEDULER[AP_Scheduler<br/>Real-time Tasks]
            PARAM[AP_Param<br/>Configuration]
            LOGGER[AP_Logger<br/>Data Recording]
            HAL[AP_HAL<br/>Hardware Abstraction]
        end
        
        subgraph "Sensor Integration"
            IMU[AP_InertialSensor<br/>Motion Sensing]
            GPS[AP_GPS<br/>Position]
            COMPASS[Compass<br/>Heading]
            BARO[AP_Baro<br/>Altitude]
            RANGE[RangeFinder<br/>Distance]
        end
        
        subgraph "Control Systems"
            AHRS[AP_AHRS<br/>State Estimation]
            CONTROL[Vehicle-Specific<br/>Control Laws]
            MOTORS[Motor/Actuator<br/>Output]
            SERVO[Servo Control<br/>Output]
        end
        
        subgraph "Communication"
            MAVLINK[GCS_MAVLink<br/>Ground Control]
            DRONECAN[DroneCAN<br/>Vehicle Network]
            DDS[AP_DDS<br/>ROS2 Integration]
            TELEM[Telemetry<br/>Radio Systems]
        end
        
        subgraph "Mission & Navigation"
            MISSION[AP_Mission<br/>Waypoint Execution]
            FENCE[AC_Fence<br/>Boundary Enforcement]
            AVOID[Obstacle<br/>Avoidance]
            NAV[Navigation<br/>Algorithms]
        end
    end
    
    VEHICLE --> LIFECYCLE
    VEHICLE --> MODE_MGR
    VEHICLE --> SAFETY
    
    LIFECYCLE --> SCHEDULER
    LIFECYCLE --> PARAM
    LIFECYCLE --> LOGGER
    LIFECYCLE --> HAL
    
    SCHEDULER --> IMU
    SCHEDULER --> GPS
    SCHEDULER --> COMPASS
    SCHEDULER --> BARO
    
    IMU --> AHRS
    GPS --> AHRS
    COMPASS --> AHRS
    BARO --> AHRS
    
    AHRS --> CONTROL
    CONTROL --> MOTORS
    CONTROL --> SERVO
    
    MODE_MGR --> MISSION
    MODE_MGR --> NAV
    SAFETY --> FENCE
    SAFETY --> AVOID
    
    PARAM --> MAVLINK
    LOGGER --> MAVLINK
    MISSION --> MAVLINK
    
    MAVLINK --> DRONECAN
    MAVLINK --> DDS
    MAVLINK --> TELEM
    
    style VEHICLE fill:#e1f5fe
    style LIFECYCLE fill:#f3e5f5
    style SCHEDULER fill:#e8f5e8
    style AHRS fill:#fff3e0
```

## Key Components

### 1. AP_Vehicle Base Class

The AP_Vehicle class serves as the foundational orchestrator implementing the singleton design pattern with strict enforcement to prevent multiple vehicle instances, which could lead to undefined behavior in real-time control environments.

**Core Responsibilities:**
- **Singleton Management**: Enforces single vehicle instance across system lifecycle
- **Lifecycle Coordination**: Manages setup(), loop(), and reboot() sequences
- **Mode Transitions**: Provides unified interface for flight mode changes with safety validation
- **Parameter Integration**: Coordinates with AP_Param system for configuration management
- **Real-Time Scheduling**: Integrates with AP_Scheduler for deterministic execution

**Critical Safety Features:**
- **Pre-arm Validation**: Comprehensive system health checks before vehicle arming
- **Failsafe Coordination**: Central coordination point for all safety system responses
- **Emergency Procedures**: Standardized emergency landing and termination protocols

### 2. Vehicle Lifecycle Management

The vehicle lifecycle is managed through carefully orchestrated phases ensuring proper initialization and safe operation:

```mermaid
sequenceDiagram
    participant BOOT as System Boot
    participant VEHICLE as AP_Vehicle
    participant HAL as AP_HAL
    participant VEHICLE_IMPL as Vehicle Implementation
    participant SCHEDULER as AP_Scheduler
    participant SYSTEMS as Subsystems
    
    BOOT->>VEHICLE: Constructor Called
    VEHICLE->>VEHICLE: Validate Singleton
    VEHICLE->>VEHICLE: Setup AP_Param
    VEHICLE->>VEHICLE: Register Global Instance
    
    HAL->>VEHICLE: setup() Called
    VEHICLE->>HAL: Initialize HAL
    VEHICLE->>VEHICLE: Load Parameters
    VEHICLE->>VEHICLE_IMPL: init_ardupilot()
    VEHICLE_IMPL->>SYSTEMS: Initialize Subsystems
    VEHICLE_IMPL->>SCHEDULER: Configure Tasks
    VEHICLE->>VEHICLE: Setup Complete
    
    loop Main Control Loop
        HAL->>VEHICLE: loop() Called
        VEHICLE->>SCHEDULER: Execute Fast Tasks (400-8000Hz)
        VEHICLE->>SCHEDULER: Execute Medium Tasks (50-400Hz)
        VEHICLE->>SCHEDULER: Execute Slow Tasks (10-50Hz)
        VEHICLE->>SCHEDULER: Execute Background Tasks (1-10Hz)
    end
    
    note over VEHICLE,SYSTEMS: Real-time execution with deterministic timing
```

**Source:** `/libraries/AP_Vehicle/AP_Vehicle.h:Lines 570-705`

### 3. Mode Management and Safety Systems

The mode management system provides unified flight mode transitions with comprehensive safety validation:

```mermaid
stateDiagram-v2
    [*] --> Initialization: System Startup
    
    Initialization --> PreArmChecks: Hardware Ready
    PreArmChecks --> Disarmed: Checks Passed
    PreArmChecks --> Error_State: Checks Failed
    
    Disarmed --> Armed: Pilot/GCS Arm Command
    Armed --> FlightMode: Mode Selection
    
    state FlightMode {
        [*] --> Manual_Modes
        [*] --> Auto_Modes
        [*] --> Emergency_Modes
        
        Manual_Modes --> Auto_Modes: Mode Switch
        Auto_Modes --> Manual_Modes: Pilot Override
        Manual_Modes --> Emergency_Modes: Failsafe Trigger
        Auto_Modes --> Emergency_Modes: Failsafe Trigger
        Emergency_Modes --> Manual_Modes: Recovery Complete
    }
    
    FlightMode --> Disarmed: Landing Detection
    FlightMode --> Emergency_State: Critical Failure
    
    Emergency_State --> [*]: System Shutdown
    Error_State --> PreArmChecks: Issue Resolved
    
    note right of Emergency_Modes
        RTL, Land, Emergency Stop
        Parachute Deployment
        Motor Cutoff
    end note
```

**Source:** Mode transition implementation in vehicle-specific `set_mode()` methods

### 4. Parameter Management Integration

The AP_Vehicle class coordinates with the AP_Param system to provide comprehensive parameter management across all vehicle subsystems:

```mermaid
graph LR
    subgraph "Parameter Architecture"
        subgraph "Vehicle Parameters"
            VAR_INFO[vehicle_var_info[]]
            BASE_PARAMS[AP_Vehicle Parameters]
            VEHICLE_PARAMS[Vehicle-Specific Parameters]
        end
        
        subgraph "Subsystem Parameters"
            SCHEDULER_P[Scheduler Parameters]
            LOGGER_P[Logger Parameters]
            SENSOR_P[Sensor Parameters]
            CONTROL_P[Control Parameters]
        end
        
        subgraph "Storage & Access"
            EEPROM[EEPROM/Flash Storage]
            VALIDATION[Parameter Validation]
            MIGRATION[Version Migration]
            GCS_ACCESS[Ground Station Access]
        end
    end
    
    VAR_INFO --> BASE_PARAMS
    VAR_INFO --> VEHICLE_PARAMS
    
    BASE_PARAMS --> SCHEDULER_P
    BASE_PARAMS --> LOGGER_P
    VEHICLE_PARAMS --> SENSOR_P
    VEHICLE_PARAMS --> CONTROL_P
    
    SCHEDULER_P --> EEPROM
    LOGGER_P --> EEPROM
    SENSOR_P --> VALIDATION
    CONTROL_P --> VALIDATION
    
    VALIDATION --> MIGRATION
    MIGRATION --> GCS_ACCESS
    EEPROM --> GCS_ACCESS
    
    style VAR_INFO fill:#e1f5fe
    style EEPROM fill:#f3e5f5
    style VALIDATION fill:#e8f5e8
```

**Source:** `/libraries/AP_Vehicle/AP_Vehicle.cpp:Lines 37-288` (Parameter metadata array)

## Integration Guide

### Adding a New Vehicle Type

To integrate a new vehicle type with the AP_Vehicle framework:

1. **Create Vehicle Class**:
```cpp
class NewVehicle : public AP_Vehicle {
public:
    NewVehicle() : AP_Vehicle() {
        // Vehicle-specific initialization
    }
    
    // Implement required pure virtual methods
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    uint8_t get_mode() const override;
    void init_ardupilot() override;
    void load_parameters() override;
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, 
                            uint8_t &task_count, uint32_t &log_bit) override;
};
```

2. **Implement Mode Management**:
```cpp
bool NewVehicle::set_mode(const uint8_t new_mode, const ModeReason reason) {
    // Validate mode availability and prerequisites
    if (!mode_available(new_mode)) {
        control_mode_reason = reason;  // Always set reason
        return false;
    }
    
    // Perform safe mode transition
    if (exit_current_mode() && enter_new_mode(new_mode)) {
        current_mode = new_mode;
        control_mode_reason = reason;  // Document successful change
        notify_mode_change();
        return true;
    }
    
    control_mode_reason = reason;  // Document failed attempt
    return false;
}
```

3. **Configure Real-Time Tasks**:
```cpp
const AP_Scheduler::Task NewVehicle::scheduler_tasks[] = {
    SCHED_TASK(read_radio,           50,    50,   0),  // RC input processing
    SCHED_TASK(update_control,      100,   100,   1),  // Control system update
    SCHED_TASK(update_navigation,    25,   200,   2),  // Navigation algorithms
    SCHED_TASK(update_sensors,       10,   100,   3),  // Sensor processing
    SCHED_TASK(log_data,             10,   300,   4),  // Data logging
};
```

### Safety-Critical State Management

Vehicle state management requires careful attention to safety-critical transitions:

```cpp
// Example: Battery failsafe coordination
void handle_battery_failsafe() {
    if (battery.is_critical()) {
        // Record the failsafe reason
        ModeReason failsafe_reason = ModeReason::BATTERY_FAILSAFE;
        
        // Attempt RTL mode first
        if (set_mode(get_rtl_mode(), failsafe_reason)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Battery critical: RTL mode activated");
        } else {
            // Fallback to emergency landing if RTL unavailable
            set_mode(get_land_mode(), failsafe_reason);
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Battery critical: Emergency landing");
        }
        
        // Activate additional safety measures
        enable_emergency_battery_protection();
        notify_emergency_beacon();
    }
}
```

### Parameter Configuration Examples

Vehicle-specific parameter configuration with validation:

```cpp
// Parameter group definition
const AP_Param::GroupInfo NewVehicle::var_info[] = {
    // Basic vehicle parameters
    AP_GROUPINFO("ANGLE_MAX", 1, NewVehicle, angle_max, 4500),
    AP_GROUPINFO("VELOCITY_MAX", 2, NewVehicle, velocity_max, 500),
    
    // Control system parameters
    AP_SUBGROUPINFO(attitude_control, "ATC_", 3, NewVehicle, AC_AttitudeControl),
    AP_SUBGROUPINFO(pos_control, "PSC_", 4, NewVehicle, AC_PosControl),
    
    // Safety parameters
    AP_GROUPINFO("FS_BATTERY_ENABLE", 5, NewVehicle, fs_battery_enable, 1),
    AP_GROUPINFO("FS_BATTERY_VOLTAGE", 6, NewVehicle, fs_battery_voltage, 10.5f),
    
    AP_GROUPEND
};

// Parameter validation during loading
void NewVehicle::load_parameters() {
    // Load base vehicle parameters
    AP_Vehicle::load_parameters();
    
    // Validate vehicle-specific parameters
    if (angle_max < 1000 || angle_max > 8000) {
        angle_max.set_default(4500);
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "ANGLE_MAX reset to default: invalid value");
    }
    
    // Initialize control systems with parameters
    attitude_control.set_angle_max(angle_max * 0.01f);  // Convert centidegrees
    pos_control.set_velocity_max(velocity_max * 0.01f);
}
```

## Configuration Parameters

The AP_Vehicle base class provides essential parameters shared across all vehicle types:

| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| `FLTMODE_GCSBLOCK` | Bitmask of flight modes to disable for GCS selection | 0 | 0-2147483647 |
| `LOG_*` | Data logging configuration parameters | Varies | See AP_Logger |
| `SERIAL*` | Serial port configuration for communication | Varies | See AP_SerialManager |
| `SCR_*` | Lua scripting system parameters | Varies | See AP_Scripting |

**Source:** `/libraries/AP_Vehicle/AP_Vehicle.cpp:Lines 149-267`

### Vehicle-Specific Parameter Extensions

Each vehicle type extends the base parameter set with specialized parameters:

- **Multi-rotor vehicles**: Attitude limits, motor mixing, precision landing
- **Fixed-wing aircraft**: Airspeed control, energy management, takeoff/landing
- **Ground vehicles**: Steering control, obstacle avoidance, navigation
- **Underwater vehicles**: Depth control, buoyancy management, pressure sensors

## Testing

### Unit Testing Framework

The AP_Vehicle library includes comprehensive unit tests covering:

```cpp
// Example unit test structure
class TestAP_Vehicle : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test vehicle instance
        test_vehicle = new TestVehicle();
    }
    
    void TearDown() override {
        delete test_vehicle;
    }
    
    TestVehicle* test_vehicle;
};

TEST_F(TestAP_Vehicle, SingletonEnforcement) {
    // Verify singleton pattern enforcement
    EXPECT_DEATH({
        TestVehicle second_vehicle;
    }, "Too many Vehicles");
}

TEST_F(TestAP_Vehicle, ModeTransitions) {
    // Test safe mode transitions
    EXPECT_TRUE(test_vehicle->set_mode(TEST_MODE_MANUAL, ModeReason::RC_COMMAND));
    EXPECT_EQ(test_vehicle->get_mode(), TEST_MODE_MANUAL);
    EXPECT_EQ(test_vehicle->get_control_mode_reason(), ModeReason::RC_COMMAND);
}
```

### Software-in-the-Loop (SITL) Testing

Vehicle integration testing through SITL simulation:

```bash
# Run vehicle-specific SITL tests
cd ArduPilot
./Tools/autotest/autotest.py build.Copter test.Copter
./Tools/autotest/autotest.py build.Plane test.Plane
./Tools/autotest/autotest.py build.Rover test.Rover
```

## Cross-References

### Related ArduPilot Libraries

- **[AP_HAL](../AP_HAL/)** - Hardware abstraction layer providing platform independence
- **[AP_Scheduler](../AP_Scheduler/)** - Real-time task scheduling system
- **[AP_Param](../AP_Param/)** - Parameter management and persistent storage
- **[AP_Logger](../AP_Logger/)** - High-rate data logging and flight analysis
- **[AP_AHRS](../AP_AHRS/)** - Attitude and heading reference system
- **[GCS_MAVLink](../GCS_MAVLink/)** - Ground control station communication
- **[AC_AttitudeControl](../AC_AttitudeControl/)** - Multi-rotor attitude control algorithms
- **[AP_Navigation](../AP_Navigation/)** - Waypoint navigation and path planning
- **[AP_Mission](../AP_Mission/)** - Mission planning and execution system
- **[AC_Fence](../AC_Fence/)** - Geofencing and boundary enforcement

### Vehicle Implementation References

- **[ArduCopter](../../ArduCopter/)** - Multi-rotor helicopter implementation
- **[ArduPlane](../../ArduPlane/)** - Fixed-wing aircraft and VTOL implementation  
- **[Rover](../../Rover/)** - Ground vehicle and boat implementation
- **[ArduSub](../../ArduSub/)** - Underwater vehicle implementation
- **[AntennaTracker](../../AntennaTracker/)** - Antenna tracking system
- **[Blimp](../../Blimp/)** - Lighter-than-air vehicle implementation

### External Documentation

- **[ArduPilot Development Guide](https://ardupilot.org/dev/)** - Comprehensive development documentation
- **[Parameter Reference](https://ardupilot.org/copter/docs/parameters.html)** - Complete parameter documentation
- **[MAVLink Protocol](https://mavlink.io/en/)** - Communication protocol specification
- **[Mission Planning Guide](https://ardupilot.org/planner/)** - Ground control station documentation

---

**Note:** This documentation reflects the current ArduPilot master branch implementation. Vehicle-specific features and parameters may vary between different ArduPilot releases and hardware configurations. Always consult the official ArduPilot documentation for the most current information regarding your specific vehicle type and firmware version.

**Safety Warning:** The AP_Vehicle library contains safety-critical code that directly affects vehicle flight behavior. Any modifications to this library should be thoroughly tested in simulation before deployment on actual vehicles. Improper implementation can result in loss of control, crashes, or injury.