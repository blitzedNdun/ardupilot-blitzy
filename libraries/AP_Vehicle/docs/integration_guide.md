# AP_Vehicle Library Integration Guide

## Overview

The AP_Vehicle library provides a unified interface for all ArduPilot vehicle types, serving as the foundational orchestrator for autonomous vehicle implementations across planes, multirotors, helicopters, rovers, boats, submarines, and hybrid configurations. This comprehensive integration guide provides step-by-step instructions for working with the AP_Vehicle library, including vehicle type implementation, parameter system integration, and common development patterns.

## Architecture

### System Design

The AP_Vehicle class implements a **singleton-based architecture** with polymorphic interfaces enabling a single codebase to support diverse vehicle types while maintaining vehicle-specific control algorithms and operational characteristics.

```mermaid
classDiagram
    class AP_Vehicle {
        <<abstract>>
        +setup() final
        +loop() final
        +set_mode(mode, reason)* 
        +get_mode()*
        +init_ardupilot()*
        +load_parameters()*
        +get_scheduler_tasks()*
        +get_singleton()$ static
        #BoardConfig : AP_BoardConfig
        #scheduler : AP_Scheduler
        #gps : AP_GPS
        #ins : AP_InertialSensor
        #ahrs : AP_AHRS
    }
    
    class Copter {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +get_scheduler_tasks() void
    }
    
    class Plane {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t  
        +init_ardupilot() void
        +get_scheduler_tasks() void
    }
    
    class Rover {
        +set_mode(mode, reason) bool
        +get_mode() uint8_t
        +init_ardupilot() void
        +get_scheduler_tasks() void
    }
    
    AP_Vehicle <|-- Copter
    AP_Vehicle <|-- Plane
    AP_Vehicle <|-- Rover
    
    AP_Vehicle --> AP_Scheduler : uses
    AP_Vehicle --> AP_GPS : contains
    AP_Vehicle --> AP_AHRS : contains
    AP_Vehicle --> AP_Param : integrates
```

Source: /libraries/AP_Vehicle/AP_Vehicle.h:Lines 88-585

### Key Components

| Component | Purpose | Integration Points |
|-----------|---------|-------------------|
| **AP_Vehicle Base Class** | Central orchestrator and lifecycle manager | All subsystems via singleton pattern |
| **Vehicle-Specific Classes** | Implement vehicle-specific behavior | Inherit from AP_Vehicle, override pure virtuals |
| **AP_Scheduler** | Real-time task scheduling (400-8000Hz) | Vehicle task arrays and common tasks |
| **AP_Param System** | Persistent parameter management | var_info[] arrays and parameter loading |
| **Hardware Abstraction** | Cross-platform hardware independence | HAL backends for different platforms |

## Integration Guide

### Adding a New Vehicle Type

#### 1. Define Vehicle Type Constant

First, add your vehicle type to the build system constants in `libraries/AP_Vehicle/AP_Vehicle_Type.h`:

```cpp
// Add after existing vehicle types
#define APM_BUILD_MyVehicle    14

// Update the logger enumeration
// @LoggerEnum: APM_BUILD
/** @brief Custom vehicle autopilot for specialized applications */
#define APM_BUILD_MyVehicle    14
// @LoggerEnumEnd
```

Source: /libraries/AP_Vehicle/AP_Vehicle_Type.h:Lines 67-203

#### 2. Create Vehicle Directory Structure

Create the vehicle-specific directory structure:

```
MyVehicle/
├── wscript                    # Build configuration
├── MyVehicle.cpp             # Main vehicle implementation
├── MyVehicle.h               # Vehicle class definition
├── Parameters.cpp            # Parameter definitions
├── Parameters.h              # Parameter declarations  
├── mode.h                    # Flight mode definitions
├── mode_*.cpp                # Individual mode implementations
└── system.cpp                # System-level functions
```

#### 3. Implement Vehicle Class

Create the main vehicle class inheriting from AP_Vehicle:

```cpp
// MyVehicle.h
#pragma once

#include "AP_Vehicle/AP_Vehicle.h"
#include "mode.h"

class MyVehicle : public AP_Vehicle
{
public:
    friend class Mode;
    
    MyVehicle();
    
    // Pure virtual method implementations
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    uint8_t get_mode() const override { return (uint8_t)control_mode; }
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, 
                           uint8_t &task_count, uint32_t &log_bit) override;

protected:
    void init_ardupilot() override;
    void load_parameters() override;

private:
    // Vehicle-specific modes
    enum class Mode_Number : uint8_t {
        MANUAL = 0,
        ASSISTED = 1, 
        AUTO = 2,
        RTL = 3,
    };
    
    Mode_Number control_mode = Mode_Number::MANUAL;
    
    // Mode objects
    ModeManual mode_manual;
    ModeAssisted mode_assisted;
    ModeAuto mode_auto;
    ModeRTL mode_rtl;
    
    Mode *mode_from_number(const Mode_Number mode) const;
    
    // Vehicle-specific functions
    void update_control_mode();
    void check_vehicle_state();
    
    // Scheduler tasks
    void update_navigation();
    void read_control_inputs();
    void update_vehicle_systems();
    
    static const AP_Scheduler::Task scheduler_tasks[];
};

extern MyVehicle myvehicle;
```

#### 4. Implement Core Methods

```cpp
// MyVehicle.cpp
#include "MyVehicle.h"

// Global vehicle instance - creates singleton
MyVehicle myvehicle;

MyVehicle::MyVehicle()
{
    // Constructor automatically calls AP_Vehicle::AP_Vehicle()
    // which sets up parameter system and singleton
}

bool MyVehicle::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    // Always update the reason for audit trail
    control_mode_reason = reason;
    
    const Mode_Number new_mode_number = Mode_Number(new_mode);
    
    // Validate mode number
    if (new_mode >= (uint8_t)Mode_Number::RTL + 1) {
        notify_no_such_mode(new_mode);
        return false;
    }
    
    // Get mode object
    Mode *new_mode_obj = mode_from_number(new_mode_number);
    if (new_mode_obj == nullptr) {
        return false;
    }
    
    // Check if mode change is allowed
    if (!new_mode_obj->init(false)) {
        return false;
    }
    
    // Successful mode change
    control_mode = new_mode_number;
    return true;
}

void MyVehicle::init_ardupilot()
{
    // Initialize vehicle-specific systems
    
    // 1. Initialize control systems
    init_control_systems();
    
    // 2. Configure sensors specific to vehicle type
    setup_vehicle_sensors();
    
    // 3. Initialize flight modes
    mode_manual.init(false);
    mode_assisted.init(false);
    mode_auto.init(false);
    mode_rtl.init(false);
    
    // 4. Setup vehicle-specific parameters
    setup_vehicle_defaults();
    
    // 5. Initialize safety systems
    init_vehicle_safety_systems();
    
    // 6. Setup mission capabilities
    init_mission_system();
    
    AP_Param::show_all(hal.console, true);
}

void MyVehicle::get_scheduler_tasks(const AP_Scheduler::Task *&tasks, 
                                  uint8_t &task_count, uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];
    task_count = ARRAY_SIZE(scheduler_tasks);
    log_bit = MASK_LOG_PM; // Enable performance monitoring
}

// Vehicle-specific scheduler tasks
const AP_Scheduler::Task MyVehicle::scheduler_tasks[] = {
    SCHED_TASK(read_control_inputs,    100, 75,  0), // 10Hz - Read pilot inputs
    SCHED_TASK(update_navigation,       50, 200, 1), // 20Hz - Navigation updates
    SCHED_TASK(update_control_mode,     50, 100, 2), // 20Hz - Mode-specific control
    SCHED_TASK(update_vehicle_systems,  10, 150, 3), // 1Hz  - System health checks
    SCHED_TASK(check_vehicle_state,     10, 50,  4), // 1Hz  - Vehicle state monitoring
};
```

Source: Core implementation pattern from /libraries/AP_Vehicle/AP_Vehicle.h:Lines 349-355

#### 5. Parameter System Integration

Create vehicle-specific parameter definitions:

```cpp
// Parameters.h
#pragma once

#include <AP_Param/AP_Param.h>

class Parameters {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Vehicle-specific parameters
    AP_Int8  manual_speed_max;
    AP_Int16 navigation_speed;
    AP_Float turn_rate_max;
    AP_Int8  safety_mode;
    
    // Parameter indexes for storage
    enum {
        k_param_manual_speed_max = 150,
        k_param_navigation_speed,
        k_param_turn_rate_max,
        k_param_safety_mode,
    };
    
    Parameters() {}
};

// Parameters.cpp
#include "Parameters.h"
#include "MyVehicle.h"

const AP_Param::GroupInfo Parameters::var_info[] = {
    // @Param: MAN_SPEED_MAX
    // @DisplayName: Manual Speed Maximum
    // @Description: Maximum speed in manual mode
    // @Units: m/s
    // @Range: 0.1 50
    // @User: Standard
    AP_GROUPINFO("MAN_SPEED_MAX", 0, Parameters, manual_speed_max, 10),
    
    // @Param: NAV_SPEED
    // @DisplayName: Navigation Speed
    // @Description: Default speed for autonomous navigation
    // @Units: m/s  
    // @Range: 0.1 30
    // @User: Standard
    AP_GROUPINFO("NAV_SPEED", 1, Parameters, navigation_speed, 5),
    
    // @Param: TURN_RATE_MAX
    // @DisplayName: Maximum Turn Rate
    // @Description: Maximum turning rate in degrees per second
    // @Units: deg/s
    // @Range: 5 180
    // @User: Advanced
    AP_GROUPINFO("TURN_RATE_MAX", 2, Parameters, turn_rate_max, 45.0f),
    
    // @Param: SAFETY_MODE
    // @DisplayName: Safety Mode Enable  
    // @Description: Enable additional safety checks and limits
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("SAFETY_MODE", 3, Parameters, safety_mode, 1),
    
    AP_GROUPEND
};

void MyVehicle::load_parameters()
{
    // Load vehicle-specific parameter format version
    static constexpr uint16_t EXPECTED_FORMAT_VERSION = 100;
    AP_Int16 format_version{k_param_format_version, 0};
    
    // This will erase EEPROM if format version doesn't match
    AP_Vehicle::load_parameters(format_version, EXPECTED_FORMAT_VERSION);
    
    // Load vehicle-specific parameter defaults
    AP_Param::setup_object_defaults(this, var_info);
}
```

Source: Parameter system integration based on /libraries/AP_Vehicle/Parameters.cpp:Lines 47-166

### Parameter System Integration

#### Parameter Loading Sequence

The AP_Vehicle parameter system uses a sophisticated versioning mechanism to handle firmware updates safely:

```cpp
void AP_Vehicle::load_parameters(AP_Int16 &format_version, const uint16_t expected_format_version)
{
    // 1. Check if format version matches current firmware
    if (!format_version.load() || format_version != expected_format_version) {
        
        // 2. DESTRUCTIVE: Erase all parameters on version mismatch
        hal.console->printf("Firmware change: erasing EEPROM...\n");
        StorageManager::erase();
        AP_Param::erase_all();
        
        // 3. Set new format version  
        format_version.set_and_save(expected_format_version);
        hal.console->printf("done.\n");
    }
    
    // 4. Ensure correct default value
    format_version.set_default(expected_format_version);
    
    // 5. Load all parameters from storage
    AP_Param::load_all();
}
```

Source: /libraries/AP_Vehicle/Parameters.cpp:Lines 47-166

#### Parameter Definition Best Practices

```cpp
// Use consistent parameter naming conventions
AP_GROUPINFO("SPEED_MAX",     0, Parameters, speed_max, 10),     // Vehicle prefix optional
AP_GROUPINFO("NAV_SPEED",     1, Parameters, nav_speed, 5),      // Clear functionality  
AP_GROUPINFO("TURN_RATE_MAX", 2, Parameters, turn_rate_max, 45), // Descriptive names

// Include comprehensive parameter documentation
// @Param: SPEED_MAX
// @DisplayName: Maximum Vehicle Speed
// @Description: Maximum speed limit for all vehicle modes. This limit applies to both manual and autonomous operation.
// @Units: m/s
// @Range: 0.1 50.0
// @Increment: 0.1
// @User: Standard
// @RebootRequired: False
// @Values: 5:Conservative, 10:Normal, 20:Aggressive
```

### Real-Time Scheduling Integration

#### Scheduler Task Configuration

Each vehicle type defines its real-time execution schedule through the scheduler task array:

```cpp
const AP_Scheduler::Task MyVehicle::scheduler_tasks[] = {
    // Task Function Name    Rate_hz  Ave_us  Priority
    SCHED_TASK(fast_control,    400,    75,     0),   // Critical control
    SCHED_TASK(navigation,       50,   200,     1),   // Navigation updates  
    SCHED_TASK(sensor_read,     100,   100,     2),   // Sensor processing
    SCHED_TASK(telemetry,        10,    50,     3),   // Communication
    SCHED_TASK(health_check,      1,   150,     4),   // System monitoring
};

void MyVehicle::get_scheduler_tasks(const AP_Scheduler::Task *&tasks, 
                                  uint8_t &task_count, uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];              // Static task array
    task_count = ARRAY_SIZE(scheduler_tasks); // Number of tasks
    log_bit = MASK_LOG_PM;                    // Performance logging
}
```

#### Task Implementation Guidelines

```cpp
void MyVehicle::fast_control()
{
    // CRITICAL: This runs at 400Hz - keep execution time minimal
    
    // 1. Read high-rate sensors (IMU, gyros)
    ins.update();
    
    // 2. Update attitude estimation  
    ahrs.update();
    
    // 3. Run attitude control loops
    update_attitude_control();
    
    // 4. Generate motor/actuator outputs
    motors_output();
    
    // Total execution time should be < 200 microseconds
}

void MyVehicle::navigation()
{
    // MEDIUM RATE: 50Hz navigation updates
    
    // 1. Update GPS and position estimation
    gps.update();
    update_position_estimate();
    
    // 2. Run navigation algorithms
    switch (control_mode) {
        case Mode_Number::AUTO:
            mode_auto.update_navigation();
            break;
        case Mode_Number::RTL:
            mode_rtl.update_navigation();
            break;
    }
    
    // 3. Update waypoint tracking
    update_waypoint_navigation();
}
```

Source: Scheduler integration patterns from /libraries/AP_Vehicle/AP_Vehicle.h:Lines 1295-1423

### Safety System Integration

#### Comprehensive Failsafe Implementation

```cpp
class MyVehicleFailsafe {
public:
    void check_all_failsafes() {
        // 1. Radio/RC failsafe
        check_radio_failsafe();
        
        // 2. Battery level monitoring  
        check_battery_failsafe();
        
        // 3. GPS signal monitoring
        check_gps_failsafe();
        
        // 4. Ground control station communication
        check_gcs_failsafe();
        
        // 5. Geofence monitoring
        check_geofence_failsafe();
    }

private:
    void check_radio_failsafe() {
        if (millis() - last_radio_update > 3000) { // 3 second timeout
            if (!failsafe.radio) {
                // First time entering radio failsafe
                failsafe.radio = true;
                
                // Execute failsafe action based on configuration
                switch (g.failsafe_radio_action) {
                    case FAILSAFE_ACTION_RTL:
                        set_mode(Mode_Number::RTL, ModeReason::RADIO_FAILSAFE);
                        break;
                    case FAILSAFE_ACTION_LAND:
                        initiate_emergency_landing();
                        break;
                    case FAILSAFE_ACTION_CONTINUE:
                        // Continue current mission with caution
                        enable_conservative_mode();
                        break;
                }
                
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Radio Failsafe: %s", 
                               failsafe_action_name(g.failsafe_radio_action));
            }
        } else if (failsafe.radio) {
            // Recovering from radio failsafe
            failsafe.radio = false;
            gcs().send_text(MAV_SEVERITY_INFO, "Radio Failsafe Cleared");
        }
    }
    
    void check_battery_failsafe() {
        float voltage = battery.voltage();
        float capacity_remaining = battery.capacity_remaining_pct();
        
        // Two-stage battery failsafe
        if (voltage < g.failsafe_battery_voltage || capacity_remaining < 20.0f) {
            if (!failsafe.battery_low) {
                failsafe.battery_low = true;
                gcs().send_text(MAV_SEVERITY_WARNING, "Battery Low: RTL");
                set_mode(Mode_Number::RTL, ModeReason::BATTERY_FAILSAFE);
            }
        }
        
        // Critical battery level - immediate landing
        if (voltage < g.failsafe_battery_critical || capacity_remaining < 10.0f) {
            if (!failsafe.battery_critical) {
                failsafe.battery_critical = true;
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Battery Critical: Landing");
                initiate_emergency_landing();
            }
        }
    }
};
```

### Flight Mode Implementation

#### Mode Base Class Pattern

```cpp
// mode.h - Base class for all flight modes
class Mode {
public:
    // Constructor
    Mode(MyVehicle &vehicle_ref) : vehicle(vehicle_ref) {}
    
    // Pure virtual methods that must be implemented
    virtual bool init(bool ignore_checks) = 0;
    virtual void update() = 0;
    virtual const char *name() const = 0;
    virtual const char *name4() const = 0;
    
    // Common mode functionality
    virtual bool requires_GPS() const { return false; }
    virtual bool has_manual_throttle() const = 0;
    virtual bool allows_arming() const { return true; }
    
protected:
    MyVehicle &vehicle;
    
    // Common mode helper functions
    void make_safe_spool_down();
    bool takeoff_triggered(float target_climb_rate);
    void zero_throttle_and_relax_ac();
    void land_run_horizontal_control();
};

// mode_manual.cpp - Example mode implementation
class ModeManual : public Mode {
public:
    ModeManual(MyVehicle &vehicle_ref) : Mode(vehicle_ref) {}
    
    bool init(bool ignore_checks) override {
        // Initialize manual mode - always succeeds
        return true;
    }
    
    void update() override {
        // Direct pilot control - no computer assistance
        
        // 1. Read pilot control inputs
        float pilot_throttle = channel_throttle->get_control_in();
        float pilot_steering = channel_steering->get_control_in();
        
        // 2. Apply control limits and scaling
        throttle_output = constrain_float(pilot_throttle, -100, 100);
        steering_output = constrain_float(pilot_steering, -100, 100);
        
        // 3. Send outputs to motors/servos
        motors.set_throttle(throttle_output);
        motors.set_steering(steering_output);
    }
    
    const char *name() const override { return "MANUAL"; }
    const char *name4() const override { return "MANU"; }
    bool has_manual_throttle() const override { return true; }
};
```

### Common Development Patterns

#### Singleton Access Pattern

```cpp
// Accessing the vehicle singleton from anywhere in the system
void sensor_update_function() {
    AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle != nullptr) {
        // Safe to use vehicle instance
        if (vehicle->get_likely_flying()) {
            // Execute flying-specific sensor processing
            process_flight_sensors();
        } else {
            // Ground-based sensor processing
            process_ground_sensors();
        }
    }
}

// Vehicle-specific functionality
void check_vehicle_capabilities() {
    MyVehicle *my_vehicle = static_cast<MyVehicle*>(AP::vehicle());
    if (my_vehicle != nullptr) {
        // Access vehicle-specific methods
        my_vehicle->update_navigation();
        my_vehicle->check_vehicle_state();
    }
}
```

Source: Singleton pattern from /libraries/AP_Vehicle/AP_Vehicle.h:Lines 349-442

#### Mode Transition Safety

```cpp
bool MyVehicle::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    // CRITICAL: Always update reason for audit trail
    control_mode_reason = reason;
    
    // 1. Validate mode number range
    if (new_mode >= (uint8_t)Mode_Number::RTL + 1) {
        notify_no_such_mode(new_mode);
        return false;
    }
    
    const Mode_Number new_mode_number = Mode_Number(new_mode);
    Mode *new_mode_obj = mode_from_number(new_mode_number);
    
    // 2. Pre-flight safety checks for autonomous modes
    if (new_mode_obj->requires_GPS() && !gps.status() >= GPS_OK) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode requires GPS");
        return false;
    }
    
    // 3. Battery level check for autonomous modes
    if (!new_mode_obj->has_manual_throttle() && battery.capacity_remaining_pct() < 20) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Battery too low for auto mode");
        return false;
    }
    
    // 4. Mission validity check for mission-dependent modes
    if (new_mode_number == Mode_Number::AUTO && !mission.num_commands()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "No mission loaded");
        return false;
    }
    
    // 5. Attempt mode initialization
    if (!new_mode_obj->init(false)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode init failed");
        return false;
    }
    
    // 6. Successful mode change
    control_mode = new_mode_number;
    gcs().send_text(MAV_SEVERITY_INFO, "Mode: %s", new_mode_obj->name());
    
    return true;
}
```

Source: Mode transition safety from /libraries/AP_Vehicle/AP_Vehicle.h:Lines 707-823

### Troubleshooting Guide

#### Common Integration Issues

| Issue | Symptoms | Solution |
|-------|----------|----------|
| **Build Errors** | "use of undeclared identifier @Invalid_use_of_APM_BUILD_TYPE" | Ensure APM_BUILD_DIRECTORY is set in build system |
| **Parameter Not Saving** | Parameters reset after reboot | Check parameter index conflicts and EEPROM space |
| **Mode Change Failures** | set_mode() returns false | Verify mode initialization and safety checks |
| **Scheduler Issues** | Task execution timing violations | Review task execution time and priority assignments |
| **Singleton Access** | Null pointer crashes | Always check AP::vehicle() != nullptr before use |

#### Debug Information Collection

```cpp
void MyVehicle::debug_vehicle_state() {
    // 1. Print current vehicle state
    hal.console->printf("Vehicle State Debug:\n");
    hal.console->printf("  Mode: %s (reason: %d)\n", 
                       mode_from_number(control_mode)->name(), 
                       (int)control_mode_reason);
    hal.console->printf("  Flying: %s\n", likely_flying ? "YES" : "NO");
    hal.console->printf("  Armed: %s\n", motors.armed() ? "YES" : "NO");
    
    // 2. Print sensor health
    hal.console->printf("Sensor Health:\n");
    hal.console->printf("  GPS: %d sats, status %d\n", gps.num_sats(), gps.status());
    hal.console->printf("  IMU: healthy=%s\n", ins.healthy() ? "YES" : "NO");
    hal.console->printf("  Compass: healthy=%s\n", compass.healthy() ? "YES" : "NO");
    
    // 3. Print performance metrics
    hal.console->printf("Performance:\n");
    hal.console->printf("  Main loop: %.1f Hz\n", scheduler.get_loop_rate_hz());
    hal.console->printf("  CPU load: %.1f%%\n", hal.util->get_cpu_usage_percent());
}
```

#### Memory and Performance Analysis

```cpp
void MyVehicle::check_system_resources() {
    // 1. Memory usage analysis
    uint32_t free_memory = hal.util->available_memory();
    if (free_memory < 1024) { // Less than 1KB free
        gcs().send_text(MAV_SEVERITY_WARNING, "Low memory: %u bytes", free_memory);
    }
    
    // 2. CPU utilization monitoring
    float cpu_load = hal.util->get_cpu_usage_percent();
    if (cpu_load > 80.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High CPU load: %.1f%%", cpu_load);
    }
    
    // 3. Scheduler performance
    const AP_Scheduler::PerfInfo *perf = scheduler.get_perf_info();
    for (uint8_t i = 0; i < scheduler.num_tasks(); i++) {
        if (perf[i].max_time > perf[i].avg_time * 3) {
            hal.console->printf("Task %u timing variance high\n", i);
        }
    }
}
```

## Configuration Parameters

### Essential Vehicle Parameters

```cpp
// Essential parameters every vehicle implementation should define:

// @Group: 
// @Path: Parameters.cpp
GOBJECT(parameters, "", Parameters),

// Core vehicle behavior parameters
AP_GROUPINFO("MODE_MANUAL",     0, Parameters, mode_manual_enabled, 1),
AP_GROUPINFO("MODE_AUTO",       1, Parameters, mode_auto_enabled, 1), 
AP_GROUPINFO("SPEED_DEFAULT",   2, Parameters, speed_default, 5.0f),
AP_GROUPINFO("TURN_RATE_MAX",   3, Parameters, turn_rate_max, 45.0f),

// Safety and failsafe parameters  
AP_GROUPINFO("FS_RADIO_ENABLE", 10, Parameters, failsafe_radio_enable, 1),
AP_GROUPINFO("FS_RADIO_ACTION", 11, Parameters, failsafe_radio_action, 1),
AP_GROUPINFO("FS_BATT_VOLTAGE", 12, Parameters, failsafe_battery_voltage, 10.5f),
AP_GROUPINFO("FS_BATT_MAH",     13, Parameters, failsafe_battery_mah, 0),

// Navigation parameters
AP_GROUPINFO("WP_RADIUS",       20, Parameters, waypoint_radius, 2.0f),
AP_GROUPINFO("WP_SPEED",        21, Parameters, waypoint_speed, 3.0f),
AP_GROUPINFO("RTL_ALT",         22, Parameters, rtl_altitude, 15.0f),
```

### Parameter Migration Handling

```cpp
void MyVehicle::migrate_parameters() {
    // Handle parameter changes between firmware versions
    
    // Example: Parameter renamed from OLD_PARAM to NEW_PARAM
    AP_Param::migrate_object_params(this, old_var_info, 
                                   old_param_base, new_param_base);
    
    // Example: Convert units (degrees to radians)
    AP_Float old_angle_deg;
    if (old_angle_deg.load()) {
        new_angle_rad.set_and_save(radians(old_angle_deg.get()));
        old_angle_deg.set_and_save(0); // Clear old parameter
    }
}
```

## Testing Procedures

### Unit Testing Integration

```cpp
// test_myvehicle.cpp - Example unit test
#include <AP_gtest/AP_gtest.h>
#include "MyVehicle.h"

class TestMyVehicle : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test environment
        test_vehicle = new MyVehicle();
    }
    
    void TearDown() override {
        delete test_vehicle;
    }
    
    MyVehicle *test_vehicle;
};

TEST_F(TestMyVehicle, ModeTransitions) {
    // Test valid mode transitions
    EXPECT_TRUE(test_vehicle->set_mode(0, ModeReason::GCS_COMMAND)); // MANUAL
    EXPECT_EQ(test_vehicle->get_mode(), 0);
    
    // Test invalid mode number
    EXPECT_FALSE(test_vehicle->set_mode(99, ModeReason::GCS_COMMAND));
    
    // Test mode transition requirements
    // (GPS required for AUTO mode)
    EXPECT_FALSE(test_vehicle->set_mode(2, ModeReason::GCS_COMMAND)); // AUTO without GPS
}

TEST_F(TestMyVehicle, ParameterSystem) {
    // Test parameter loading and saving
    test_vehicle->g.speed_default.set(10.0f);
    EXPECT_FLOAT_EQ(test_vehicle->g.speed_default.get(), 10.0f);
    
    // Test parameter bounds
    test_vehicle->g.turn_rate_max.set(200.0f); // Above maximum
    EXPECT_LE(test_vehicle->g.turn_rate_max.get(), 180.0f); // Should be clamped
}
```

### Hardware-in-Loop Testing

```cpp
void MyVehicle::run_hardware_tests() {
    // 1. Sensor validation tests
    if (!test_sensor_health()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Sensor test failed");
        return;
    }
    
    // 2. Actuator response tests  
    if (!test_actuator_response()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Actuator test failed");
        return;
    }
    
    // 3. Communication link tests
    if (!test_communication_links()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Communication test failed");
        return;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Hardware tests passed");
}

bool MyVehicle::test_sensor_health() {
    // Test each critical sensor
    if (!ins.healthy()) {
        hal.console->printf("IMU health check failed\n");
        return false;
    }
    
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        hal.console->printf("GPS health check failed\n");
        return false;
    }
    
    if (!compass.healthy()) {
        hal.console->printf("Compass health check failed\n");
        return false;
    }
    
    return true;
}
```

### SITL Testing Integration

```cpp
// Use SITL for automated testing
#if AP_SIM_ENABLED
void MyVehicle::setup_sitl_testing() {
    // Configure SITL for automated testing
    sitl.set_vehicle_model(SITL::SIM_MYVEHICLE);
    sitl.set_simulation_rate_hz(400); // Match main loop rate
    
    // Setup virtual sensors
    sitl.gps_enabled = true;
    sitl.compass_enabled = true;
    sitl.barometer_enabled = true;
    
    // Configure test environment
    sitl.wind_speed = 5.0f; // 5 m/s wind for testing
    sitl.wind_direction = 270.0f; // West wind
    
    hal.console->printf("SITL configured for testing\n");
}
#endif
```

Source: Hardware-in-the-loop testing framework based on /Tools/autotest/ directory structure

## Best Practices

### Code Organization

1. **Separation of Concerns**: Keep mode logic separate from vehicle control logic
2. **Consistent Naming**: Use vehicle-specific prefixes for parameters and functions  
3. **Error Handling**: Always check return values and provide meaningful error messages
4. **Documentation**: Include comprehensive parameter documentation with @Param tags
5. **Thread Safety**: Use appropriate locking for shared data structures

### Performance Optimization

1. **Fast Loop Efficiency**: Keep critical control code under 200 microseconds
2. **Memory Management**: Use static allocation where possible, avoid dynamic memory
3. **Sensor Polling**: Match sensor update rates to task execution frequencies
4. **Parameter Access**: Cache frequently accessed parameters to avoid EEPROM reads

### Safety Considerations

1. **Failsafe Redundancy**: Implement multiple independent safety systems
2. **Mode Validation**: Thoroughly validate all mode transitions and prerequisites
3. **Parameter Bounds**: Enforce safe parameter ranges and validation
4. **Error Recovery**: Provide graceful degradation for component failures

This integration guide provides a comprehensive foundation for working with the AP_Vehicle library. For additional details, refer to the source code documentation and existing vehicle implementations in the ArduPilot codebase.

## Cross-References

- [AP_Vehicle Class Documentation](/libraries/AP_Vehicle/AP_Vehicle.h) - Complete API reference
- [Parameter System Guide](/libraries/AP_Param/README.md) - Parameter management details  
- [Scheduler Framework](/libraries/AP_Scheduler/README.md) - Real-time task scheduling
- [Vehicle Implementations](/ArduCopter/, /ArduPlane/, /Rover/) - Reference implementations
- [Build System Documentation](/BUILD.md) - Compilation and build configuration
- [Testing Framework](/Tools/autotest/) - Automated testing procedures

Source: Integration patterns and examples derived from comprehensive analysis of /libraries/AP_Vehicle/ implementation and cross-references to related ArduPilot subsystems.