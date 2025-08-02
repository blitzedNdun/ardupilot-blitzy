# AP_Arming Integration Guide

The AP_Arming library provides a comprehensive safety framework for vehicle arming and pre-flight checks across all ArduPilot vehicle types. This guide documents how to integrate AP_Arming with different vehicle implementations and extend it for custom applications.

## Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
- [Vehicle-Specific Implementations](#vehicle-specific-implementations)
- [Integration Patterns](#integration-patterns)
- [Parameter System](#parameter-system)
- [Configuration Options](#configuration-options)
- [Custom Extensions](#custom-extensions)
- [Testing Procedures](#testing-procedures)
- [Troubleshooting](#troubleshooting)

## Overview

### Purpose and Responsibilities

The AP_Arming system serves as the central authority for vehicle safety validation, ensuring that all critical systems are operational before allowing motor arming. It implements a comprehensive framework of safety checks that prevent dangerous vehicle operation and protect both equipment and personnel.

**Core Responsibilities:**
- **Pre-flight Safety Validation**: Comprehensive system health checks before arming
- **Sensor Health Monitoring**: Validation of IMU, GPS, compass, barometer, and other critical sensors
- **System Configuration Verification**: Parameter validation and configuration consistency checks
- **Hardware Integrity Testing**: Motor, servo, and actuator functionality verification
- **Emergency Disarming**: Safe disarming with configurable emergency actions

### Safety-Critical Nature

AP_Arming is a **safety-critical subsystem** that directly impacts vehicle and personnel safety. All implementations must prioritize safety over convenience and follow strict validation procedures.

```cpp
/**
 * @warning Safety-Critical Component
 * 
 * The AP_Arming system is responsible for preventing unsafe vehicle operation.
 * Any modifications to this system must be thoroughly tested and validated
 * under all operational conditions. Bypassing safety checks can result in
 * vehicle loss, property damage, or personal injury.
 */
```

## Architecture

### Class Hierarchy

The AP_Arming system follows a hierarchical architecture that enables vehicle-specific customization while maintaining consistent safety standards.

```mermaid
classDiagram
    class AP_Arming {
        +pre_arm_checks(bool report) bool
        +arm_checks(Method method) bool
        +arm(Method method, bool do_checks) bool
        +disarm(Method method, bool do_checks) bool
        +mandatory_checks(bool report) bool
        #barometer_checks(bool report) bool
        #ins_checks(bool report) bool
        #gps_checks(bool report) bool
        #compass_checks(bool report) bool
        #battery_checks(bool report) bool
        #rc_calibration_checks(bool report) bool
    }
    
    class AP_Arming_Copter {
        +pre_arm_checks(bool report) bool
        +arm_checks(Method method) bool
        +mandatory_checks(bool report) bool
        #proximity_checks(bool report) bool
        -parameter_checks(bool report) bool
        -oa_checks(bool report) bool
        -winch_checks(bool report) bool
    }
    
    class AP_Arming_Plane {
        +pre_arm_checks(bool report) bool
        +arm_checks(Method method) bool
        +mandatory_checks(bool report) bool
        #terrain_database_required() bool
        -quadplane_checks(bool report) bool
        -mission_checks(bool report) bool
    }
    
    class AP_Arming_Rover {
        +pre_arm_checks(bool report) bool
        +arm_checks(Method method) bool
        +mandatory_checks(bool report) bool
        -steering_checks(bool report) bool
        -mode_checks(bool report) bool
    }
    
    AP_Arming <|-- AP_Arming_Copter
    AP_Arming <|-- AP_Arming_Plane
    AP_Arming <|-- AP_Arming_Rover
```

### Core Interface

The AP_Arming base class provides a standardized interface for all vehicle types:

```cpp
class AP_Arming {
public:
    // Main arming interface
    virtual bool arm(AP_Arming::Method method, bool do_arming_checks = true);
    virtual bool disarm(AP_Arming::Method method, bool do_disarm_checks = true);
    
    // Check framework
    virtual bool pre_arm_checks(bool report);
    virtual bool arm_checks(AP_Arming::Method method);
    virtual bool mandatory_checks(bool report);
    
    // State queries
    bool is_armed() const;
    bool arming_required() const;
    bool get_last_prearm_checks_result() const;
    
    // Configuration
    uint32_t get_enabled_checks() const;
    bool check_enabled(const AP_Arming::Check check) const;
};
```

### Check Categories

The arming system organizes safety checks into logical categories that can be individually enabled or disabled:

| Check Category | Bitmask Value | Description | Vehicle Applicability |
|---------------|---------------|-------------|----------------------|
| `ALL` | `(1U << 0)` | Enables all available checks | All vehicles |
| `BARO` | `(1U << 1)` | Barometer functionality and calibration | All vehicles |
| `COMPASS` | `(1U << 2)` | Magnetometer health and calibration | All vehicles |
| `GPS` | `(1U << 3)` | GPS lock and accuracy verification | Position-enabled vehicles |
| `INS` | `(1U << 4)` | IMU health and calibration | All vehicles |
| `PARAMETERS` | `(1U << 5)` | Parameter validation and consistency | All vehicles |
| `RC` | `(1U << 6)` | RC input validation and calibration | Manual control vehicles |
| `VOLTAGE` | `(1U << 7)` | Board voltage monitoring | All vehicles |
| `BATTERY` | `(1U << 8)` | Battery level and health | All vehicles |
| `AIRSPEED` | `(1U << 9)` | Airspeed sensor validation | Fixed-wing aircraft |
| `LOGGING` | `(1U << 10)` | SD card and logging availability | All vehicles |
| `SWITCH` | `(1U << 11)` | Hardware safety switch status | All vehicles |
| `GPS_CONFIG` | `(1U << 12)` | GPS configuration validation | Position-enabled vehicles |
| `SYSTEM` | `(1U << 13)` | General system health | All vehicles |
| `MISSION` | `(1U << 14)` | Mission validity and consistency | Autonomous vehicles |
| `RANGEFINDER` | `(1U << 15)` | Range sensor functionality | Vehicles with rangefinders |

## Vehicle-Specific Implementations

### ArduCopter Integration

ArduCopter extends the base arming system with multirotor-specific safety requirements:

#### Key Features
- **Motor Interlock Validation**: Ensures motor interlock switch is in safe position
- **Frame-Specific Checks**: Different validation for multirotor vs helicopter configurations
- **Proximity Sensor Integration**: Object avoidance system validation
- **Altitude Checks**: Ground/air state validation for safe arming

#### Implementation Example

```cpp
// ArduCopter/AP_Arming_Copter.h
class AP_Arming_Copter : public AP_Arming
{
public:
    AP_Arming_Copter() : AP_Arming()
    {
        // Default to requiring arming for multirotors
        require.set_default((uint8_t)Required::YES_MIN_PWM);
    }

    bool pre_arm_checks(bool display_failure) override;
    bool arm_checks(AP_Arming::Method method) override;
    bool mandatory_checks(bool display_failure) override;

#if HAL_PROXIMITY_ENABLED
    bool proximity_checks(bool display_failure) const override;
#endif

private:
    bool parameter_checks(bool display_failure);
    bool oa_checks(bool display_failure);
    bool winch_checks(bool display_failure) const;
    bool alt_checks(bool display_failure);
};
```

#### Copter-Specific Safety Checks

```cpp
bool AP_Arming_Copter::run_pre_arm_checks(bool display_failure)
{
    // Motor interlock safety check
    if (copter.ap.using_interlock && copter.ap.motor_interlock_switch) {
        check_failed(display_failure, "Motor Interlock Enabled");
        return false;
    }
    
    // Motors health check
    char failure_msg[100] {};
    if (!copter.motors->arming_checks(ARRAY_SIZE(failure_msg), failure_msg)) {
        check_failed(display_failure, "Motors: %s", failure_msg);
        return false;
    }
    
    // Proximity sensor validation
    if (!proximity_checks(display_failure)) {
        return false;
    }
    
    // Chain to parent implementation
    return AP_Arming::pre_arm_checks(display_failure);
}
```

### ArduPlane Integration

ArduPlane implements fixed-wing specific safety requirements with support for both traditional aircraft and quadplane VTOL configurations:

#### Key Features
- **Airspeed Sensor Validation**: Critical for fixed-wing flight safety
- **Quadplane Support**: Additional checks for VTOL configurations
- **Mission Validation**: Ensures proper takeoff and landing sequences
- **Terrain Database Requirements**: Validates terrain data availability

#### Implementation Example

```cpp
// ArduPlane/AP_Arming_Plane.h
class AP_Arming_Plane : public AP_Arming
{
public:
    AP_Arming_Plane() : AP_Arming()
    {
        AP_Param::setup_object_defaults(this, var_info);
    }

    bool pre_arm_checks(bool report) override;
    bool arm_checks(AP_Arming::Method method) override;
    bool mandatory_checks(bool display_failure) override;

    // Plane-specific parameter table
    static const struct AP_Param::GroupInfo var_info[];

protected:
    bool terrain_database_required() const override;
    bool quadplane_checks(bool display_failure);
    bool mission_checks(bool report) override;

private:
    bool delay_arming;  // Quadplane delayed arming support
};
```

### ArduRover Integration

ArduRover focuses on ground vehicle safety requirements:

#### Key Features
- **Steering System Validation**: Ensures steering actuators are functional
- **Mode-Specific Checks**: Different requirements for manual vs autonomous modes
- **Speed Limiting**: Validates safe speed parameters for ground operation
- **Obstacle Avoidance**: Integration with proximity sensors for safe navigation

## Integration Patterns

### Standard Integration Steps

Follow these steps to integrate AP_Arming with a new vehicle type:

#### 1. Create Vehicle-Specific Class

```cpp
// AP_Arming_YourVehicle.h
#pragma once

#include <AP_Arming/AP_Arming.h>

class AP_Arming_YourVehicle : public AP_Arming
{
public:
    AP_Arming_YourVehicle() : AP_Arming()
    {
        // Set vehicle-specific defaults
        require.set_default((uint8_t)Required::YES_MIN_PWM);
    }

    CLASS_NO_COPY(AP_Arming_YourVehicle);

    // Override core methods
    bool pre_arm_checks(bool display_failure) override;
    bool arm_checks(AP_Arming::Method method) override;
    bool mandatory_checks(bool display_failure) override;

private:
    // Vehicle-specific check methods
    bool vehicle_specific_checks(bool display_failure);
};
```

#### 2. Implement Check Methods

```cpp
// AP_Arming_YourVehicle.cpp
#include "AP_Arming_YourVehicle.h"
#include "YourVehicle.h"

bool AP_Arming_YourVehicle::pre_arm_checks(bool display_failure)
{
    bool result = true;
    
    // Perform vehicle-specific checks first
    if (!vehicle_specific_checks(display_failure)) {
        result = false;
    }
    
    // Chain to parent implementation
    if (!AP_Arming::pre_arm_checks(display_failure)) {
        result = false;
    }
    
    return result;
}

bool AP_Arming_YourVehicle::vehicle_specific_checks(bool display_failure)
{
    // Example: Check critical vehicle subsystems
    if (!your_vehicle.actuators->health_check()) {
        check_failed(display_failure, "Actuator health check failed");
        return false;
    }
    
    if (!your_vehicle.control_system->is_ready()) {
        check_failed(display_failure, "Control system not ready");
        return false;
    }
    
    return true;
}
```

#### 3. Integration with Vehicle Class

```cpp
// YourVehicle.h
#include "AP_Arming_YourVehicle.h"

class YourVehicle : public AP_Vehicle {
private:
    AP_Arming_YourVehicle arming;

public:
    bool init_ardupilot() override;
    void update() override;
    
    // Arming interface
    bool arm_motors(AP_Arming::Method method) {
        return arming.arm(method);
    }
    
    bool disarm_motors(AP_Arming::Method method) {
        return arming.disarm(method);
    }
};
```

#### 4. Parameter Integration

Define vehicle-specific parameters if needed:

```cpp
// AP_Arming_YourVehicle.cpp
const AP_Param::GroupInfo AP_Arming_YourVehicle::var_info[] = {
    // Vehicle-specific arming parameters
    AP_GROUPINFO("CUSTOM_CHECK", 0, AP_Arming_YourVehicle, custom_check_enabled, 1),
    AP_GROUPINFO("TIMEOUT", 1, AP_Arming_YourVehicle, custom_timeout, 5.0f),
    
    AP_GROUPEND
};
```

### Check Implementation Patterns

#### Boolean Logic Pattern

Use bitwise AND (&) to ensure all checks are executed even if some fail:

```cpp
bool AP_Arming_YourVehicle::pre_arm_checks(bool display_failure)
{
    // Use bitwise & to execute all checks
    return actuator_checks(display_failure)
        & sensor_checks(display_failure)
        & configuration_checks(display_failure)
        & AP_Arming::pre_arm_checks(display_failure);
}
```

#### Conditional Checks Pattern

Implement checks that depend on vehicle configuration:

```cpp
bool AP_Arming_YourVehicle::conditional_checks(bool display_failure)
{
    bool result = true;
    
    // Check only if feature is enabled
    if (feature_enabled()) {
        if (!feature_health_check()) {
            check_failed(display_failure, "Feature health check failed");
            result = false;
        }
    }
    
    // Mode-specific checks
    switch (get_control_mode()) {
        case Mode::MANUAL:
            result &= manual_mode_checks(display_failure);
            break;
        case Mode::AUTO:
            result &= auto_mode_checks(display_failure);
            break;
        default:
            break;
    }
    
    return result;
}
```

#### Error Reporting Pattern

Use the standardized error reporting system:

```cpp
bool AP_Arming_YourVehicle::sensor_checks(bool display_failure)
{
    // Check with specific check category
    if (!sensor_ready()) {
        check_failed(Check::SYSTEM, display_failure, "Primary sensor not ready");
        return false;
    }
    
    // Check with custom message formatting
    if (sensor_error_count() > threshold) {
        check_failed(display_failure, "Sensor errors: %u > %u", 
                    sensor_error_count(), threshold);
        return false;
    }
    
    return true;
}
```

## Parameter System

### Core Parameters

The AP_Arming system provides several configurable parameters:

| Parameter | Type | Description | Default Value |
|-----------|------|-------------|---------------|
| `ARMING_REQUIRE` | AP_Enum | Arming requirement level | Vehicle-dependent |
| `ARMING_CHECK` | AP_Int32 | Enabled check bitmask | All checks enabled |
| `ARMING_ACCTHRESH` | AP_Float | Accelerometer error threshold | 0.75 m/s² |
| `ARMING_RUDDER` | AP_Enum | Rudder arming configuration | Vehicle-dependent |
| `ARMING_MIS_ITEMS` | AP_Int32 | Required mission items | 0 (none required) |
| `ARMING_OPTIONS` | AP_Int32 | Arming option flags | 0 (default behavior) |

### Parameter Configuration

#### Standard Parameter Setup

```cpp
const AP_Param::GroupInfo AP_Arming::var_info[] = {
    // @Param: REQUIRE
    // @DisplayName: Require Arming Motors
    // @Description: Arming disabled until requirements met
    // @Values: 0:Disabled,1:Yes(minimum PWM),2:Yes(0 PWM)
    // @User: Advanced
    AP_GROUPINFO("REQUIRE", 0, AP_Arming, require, 
                 (float)Required::YES_MIN_PWM),

    // @Param: CHECK
    // @DisplayName: Arm Checks to Perform (bitmask)
    // @Description: Checks prior to arming motor
    // @Bitmask: 0:All,1:Barometer,2:Compass,3:GPS lock,4:INS
    // @User: Standard
    AP_GROUPINFO("CHECK", 8, AP_Arming, checks_to_perform, 
                 (float)Check::ALL),

    AP_GROUPEND
};
```

#### Vehicle-Specific Parameters

Vehicles can extend the parameter set with their own requirements:

```cpp
// ArduPlane/AP_Arming_Plane.cpp
const AP_Param::GroupInfo AP_Arming_Plane::var_info[] = {
#if AP_PLANE_BLACKBOX_LOGGING
    // @Param: BLACKBOX_SPD
    // @DisplayName: Blackbox logging speed threshold
    // @Description: Minimum 3D speed for blackbox logging
    // @Units: m/s
    // @Range: 0 20
    // @User: Advanced
    AP_GROUPINFO("BLACKBOX_SPD", 0, AP_Arming_Plane, blackbox_speed, 2.0f),
#endif

    AP_GROUPEND
};
```

### Configuration Guidelines

#### Safe Parameter Ranges

Ensure parameter validation prevents unsafe configurations:

```cpp
bool AP_Arming_YourVehicle::parameter_checks(bool display_failure)
{
    // Validate critical thresholds
    if (critical_threshold.get() < MIN_SAFE_VALUE) {
        check_failed(Check::PARAMETERS, display_failure, 
                    "Critical threshold too low: %.2f < %.2f",
                    critical_threshold.get(), MIN_SAFE_VALUE);
        return false;
    }
    
    // Check parameter consistency
    if (param_a.get() > param_b.get()) {
        check_failed(Check::PARAMETERS, display_failure,
                    "Parameter A must be <= Parameter B");
        return false;
    }
    
    return true;
}
```

## Configuration Options

### Compile-Time Configuration

Control AP_Arming features through compile-time definitions:

```cpp
// AP_Arming_config.h
#ifndef AP_ARMING_ENABLED
#define AP_ARMING_ENABLED 1
#endif

#ifndef AP_ARMING_AUX_AUTH_ENABLED
#define AP_ARMING_AUX_AUTH_ENABLED AP_SCRIPTING_ENABLED
#endif

#ifndef AP_ARMING_CRASHDUMP_ACK_ENABLED
#define AP_ARMING_CRASHDUMP_ACK_ENABLED AP_CRASHDUMP_ENABLED
#endif
```

### Runtime Configuration

Configure arming behavior through parameters:

```cpp
// Enable specific checks
arming.set_parameter("ARMING_CHECK", (1 << Check::GPS) | (1 << Check::COMPASS));

// Set arming requirements
arming.set_parameter("ARMING_REQUIRE", (int)Required::YES_MIN_PWM);

// Configure rudder arming
arming.set_parameter("ARMING_RUDDER", (int)RudderArming::ARMDISARM);
```

### Vehicle-Specific Configuration

#### ArduCopter Configuration Example

```cpp
void configure_copter_arming()
{
    // Copter requires all standard checks plus proximity
    uint32_t copter_checks = (1 << Check::ALL) | (1 << Check::PROXIMITY);
    copter.arming.set_parameter("ARMING_CHECK", copter_checks);
    
    // Require arming for safety
    copter.arming.set_parameter("ARMING_REQUIRE", (int)Required::YES_MIN_PWM);
    
    // Enable rudder arming for convenience
    copter.arming.set_parameter("ARMING_RUDDER", (int)RudderArming::ARMDISARM);
}
```

#### ArduPlane Configuration Example

```cpp
void configure_plane_arming()
{
    // Plane requires airspeed validation
    uint32_t plane_checks = (1 << Check::ALL) | (1 << Check::AIRSPEED);
    plane.arming.set_parameter("ARMING_CHECK", plane_checks);
    
    // Different rudder arming default for planes
    plane.arming.set_parameter("ARMING_RUDDER", (int)RudderArming::ARMONLY);
    
    // Require mission items for autonomous operation
    plane.arming.set_parameter("ARMING_MIS_ITEMS", 
                               (1 << MIS_ITEM_CHECK_TAKEOFF) | 
                               (1 << MIS_ITEM_CHECK_LAND));
}
```

## Custom Extensions

### Adding New Check Categories

Extend the check system with custom validation:

#### 1. Define New Check Type

```cpp
// In your vehicle's arming header
class AP_Arming_YourVehicle : public AP_Arming
{
public:
    // Custom check categories (use values > standard checks)
    enum class CustomCheck : uint32_t {
        ACTUATOR_HEALTH = (1U << 25),
        SENSOR_FUSION   = (1U << 26),
        CUSTOM_SAFETY   = (1U << 27),
    };

private:
    bool actuator_health_checks(bool display_failure);
    bool sensor_fusion_checks(bool display_failure);
    bool custom_safety_checks(bool display_failure);
};
```

#### 2. Implement Check Logic

```cpp
bool AP_Arming_YourVehicle::actuator_health_checks(bool display_failure)
{
    if (!check_enabled((Check)CustomCheck::ACTUATOR_HEALTH)) {
        return true;  // Check disabled
    }
    
    bool result = true;
    
    // Check each actuator
    for (uint8_t i = 0; i < num_actuators; i++) {
        if (!actuators[i].health_check()) {
            check_failed(display_failure, "Actuator %u health check failed", i);
            result = false;
        }
    }
    
    return result;
}
```

#### 3. Integrate with Pre-arm Checks

```cpp
bool AP_Arming_YourVehicle::pre_arm_checks(bool display_failure)
{
    return actuator_health_checks(display_failure)
        & sensor_fusion_checks(display_failure)
        & custom_safety_checks(display_failure)
        & AP_Arming::pre_arm_checks(display_failure);
}
```

### Custom Arming Methods

Implement vehicle-specific arming methods:

```cpp
class AP_Arming_YourVehicle : public AP_Arming
{
public:
    // Custom arming methods
    enum class CustomMethod : uint8_t {
        VOICE_COMMAND = 100,
        GESTURE_ARM   = 101,
        BIOMETRIC     = 102,
    };
    
    bool custom_arm(CustomMethod method, bool do_checks = true);

private:
    bool voice_command_arm(bool do_checks);
    bool gesture_arm(bool do_checks);
    bool biometric_arm(bool do_checks);
};

bool AP_Arming_YourVehicle::custom_arm(CustomMethod method, bool do_checks)
{
    switch (method) {
        case CustomMethod::VOICE_COMMAND:
            return voice_command_arm(do_checks);
        case CustomMethod::GESTURE_ARM:
            return gesture_arm(do_checks);
        case CustomMethod::BIOMETRIC:
            return biometric_arm(do_checks);
        default:
            return false;
    }
}
```

### Advanced Safety Features

#### Progressive Arming

Implement multi-stage arming for complex vehicles:

```cpp
class AP_Arming_YourVehicle : public AP_Arming
{
public:
    enum class ArmingStage : uint8_t {
        DISARMED = 0,
        STAGE_1_SENSORS = 1,
        STAGE_2_ACTUATORS = 2,
        STAGE_3_FULL_ARM = 3,
    };
    
    bool advance_arming_stage();
    ArmingStage get_arming_stage() const { return arming_stage; }

private:
    ArmingStage arming_stage{ArmingStage::DISARMED};
    uint32_t stage_start_time_ms;
    
    bool stage_1_checks();
    bool stage_2_checks();
    bool stage_3_checks();
};

bool AP_Arming_YourVehicle::advance_arming_stage()
{
    uint32_t now_ms = AP_HAL::millis();
    
    switch (arming_stage) {
        case ArmingStage::DISARMED:
            if (stage_1_checks()) {
                arming_stage = ArmingStage::STAGE_1_SENSORS;
                stage_start_time_ms = now_ms;
                return true;
            }
            break;
            
        case ArmingStage::STAGE_1_SENSORS:
            // Require minimum time in stage 1
            if ((now_ms - stage_start_time_ms) > STAGE_1_MIN_TIME_MS) {
                if (stage_2_checks()) {
                    arming_stage = ArmingStage::STAGE_2_ACTUATORS;
                    stage_start_time_ms = now_ms;
                    return true;
                }
            }
            break;
            
        case ArmingStage::STAGE_2_ACTUATORS:
            if ((now_ms - stage_start_time_ms) > STAGE_2_MIN_TIME_MS) {
                if (stage_3_checks()) {
                    arming_stage = ArmingStage::STAGE_3_FULL_ARM;
                    arm_time_us = AP_HAL::micros64();
                    return true;
                }
            }
            break;
            
        default:
            break;
    }
    
    return false;
}
```

## Testing Procedures

### Unit Testing Framework

Implement comprehensive unit tests for arming functionality:

```cpp
// tests/test_ap_arming_yourvehicle.cpp
#include <AP_gtest.h>
#include "AP_Arming_YourVehicle.h"

class TestAPArmingYourVehicle : public ::testing::Test {
protected:
    void SetUp() override {
        arming = new AP_Arming_YourVehicle();
        // Initialize test environment
    }
    
    void TearDown() override {
        delete arming;
    }
    
    AP_Arming_YourVehicle* arming;
};

TEST_F(TestAPArmingYourVehicle, TestPreArmChecks)
{
    // Test pre-arm checks under normal conditions
    EXPECT_TRUE(arming->pre_arm_checks(false));
    
    // Test with simulated failures
    simulate_sensor_failure();
    EXPECT_FALSE(arming->pre_arm_checks(false));
}

TEST_F(TestAPArmingYourVehicle, TestArmingMethods)
{
    // Test different arming methods
    EXPECT_TRUE(arming->arm(AP_Arming::Method::MAVLINK, true));
    EXPECT_TRUE(arming->is_armed());
    
    EXPECT_TRUE(arming->disarm(AP_Arming::Method::MAVLINK, true));
    EXPECT_FALSE(arming->is_armed());
}

TEST_F(TestAPArmingYourVehicle, TestParameterValidation)
{
    // Test parameter validation
    arming->set_parameter("CUSTOM_PARAM", invalid_value);
    EXPECT_FALSE(arming->pre_arm_checks(false));
    
    arming->set_parameter("CUSTOM_PARAM", valid_value);
    EXPECT_TRUE(arming->pre_arm_checks(false));
}
```

### Integration Testing

Test arming integration with vehicle systems:

```cpp
// tests/test_vehicle_arming_integration.cpp
class TestVehicleArmingIntegration : public ::testing::Test {
protected:
    void SetUp() override {
        vehicle = new YourVehicle();
        vehicle->init_ardupilot();
    }
    
    YourVehicle* vehicle;
};

TEST_F(TestVehicleArmingIntegration, TestArmingSequence)
{
    // Verify initial state
    EXPECT_FALSE(vehicle->arming.is_armed());
    
    // Simulate pre-arm checks
    EXPECT_TRUE(vehicle->arming.pre_arm_checks(false));
    
    // Test arming
    EXPECT_TRUE(vehicle->arm_motors(AP_Arming::Method::MAVLINK));
    EXPECT_TRUE(vehicle->arming.is_armed());
    
    // Test disarming
    EXPECT_TRUE(vehicle->disarm_motors(AP_Arming::Method::MAVLINK));
    EXPECT_FALSE(vehicle->arming.is_armed());
}
```

### Hardware-in-the-Loop Testing

Validate arming behavior with real hardware:

```cpp
void test_hardware_arming_sequence()
{
    // Initialize hardware
    hal.init();
    vehicle.init_ardupilot();
    
    // Wait for system initialization
    hal.scheduler->delay(5000);
    
    // Test sensor availability
    AP_GTEST_ASSERT_TRUE(vehicle.arming.check_enabled(AP_Arming::Check::GPS));
    AP_GTEST_ASSERT_TRUE(vehicle.arming.check_enabled(AP_Arming::Check::INS));
    
    // Attempt arming
    bool arm_result = vehicle.arming.arm(AP_Arming::Method::MAVLINK, true);
    
    if (!arm_result) {
        // Log failure reasons
        uint32_t failed_checks = vehicle.arming.get_failed_checks();
        printf("Arming failed, checks: 0x%08x\n", failed_checks);
    }
    
    AP_GTEST_ASSERT_TRUE(arm_result);
    AP_GTEST_ASSERT_TRUE(vehicle.arming.is_armed());
}
```

### Simulation Testing

Use SITL for comprehensive scenario testing:

```python
#!/usr/bin/env python3
"""
AP_Arming SITL Test Suite
"""

import time
from pymavlink import mavutil

def test_arming_scenarios():
    """Test various arming scenarios in SITL"""
    
    # Connect to SITL
    master = mavutil.mavlink_connection('tcp:127.0.0.1:5760')
    master.wait_heartbeat()
    
    # Test normal arming
    test_normal_arming(master)
    
    # Test arming with failures
    test_sensor_failure_scenarios(master)
    
    # Test parameter changes
    test_parameter_scenarios(master)

def test_normal_arming(master):
    """Test normal arming sequence"""
    
    # Request arming
    master.arducopter_arm()
    
    # Wait for response
    msg = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
    assert msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
    
    # Verify armed status
    msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=5)
    assert msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED

def test_sensor_failure_scenarios(master):
    """Test arming behavior with sensor failures"""
    
    # Simulate GPS failure
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_SET_SENSOR_OFFSETS,
        0, 0, 0, 0, 0, 0, 0, 0
    )
    
    # Attempt arming (should fail)
    master.arducopter_arm()
    msg = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
    assert msg.result != mavutil.mavlink.MAV_RESULT_ACCEPTED

if __name__ == "__main__":
    test_arming_scenarios()
    print("All arming tests passed!")
```

### Automated Testing Integration

Integrate arming tests into CI/CD pipeline:

```bash
#!/bin/bash
# automated_arming_tests.sh

set -e

echo "Starting AP_Arming automated test suite..."

# Build test binaries
./waf configure --board sitl
./waf build --target bin/test_ap_arming

# Run unit tests
echo "Running unit tests..."
./build/sitl/bin/test_ap_arming

# Start SITL for integration tests
echo "Starting SITL..."
./Tools/autotest/sim_vehicle.py -v ArduCopter --no-mavproxy --daemon

# Wait for SITL startup
sleep 10

# Run integration tests
echo "Running integration tests..."
python3 ./tests/test_arming_integration.py

# Run hardware-specific tests if hardware available
if [ -f "/dev/ttyACM0" ]; then
    echo "Running hardware tests..."
    python3 ./tests/test_arming_hardware.py
fi

echo "All tests completed successfully!"
```

## Troubleshooting

### Common Integration Issues

#### Check Ordering Problems

**Problem**: Custom checks not executing in the correct order.

**Solution**: Ensure proper check chaining and boolean logic:

```cpp
// INCORRECT: Short-circuit evaluation may skip checks
bool result = check1() && check2() && check3();

// CORRECT: Bitwise AND ensures all checks execute
bool result = check1() & check2() & check3();
```

#### Parameter Initialization Failures

**Problem**: Vehicle-specific parameters not loading correctly.

**Solution**: Verify parameter table registration:

```cpp
// In vehicle constructor
AP_Arming_YourVehicle() : AP_Arming()
{
    // Must call this for custom parameters
    AP_Param::setup_object_defaults(this, var_info);
}
```

#### Memory Issues

**Problem**: Insufficient memory for arming checks on resource-constrained hardware.

**Solution**: Use conditional compilation for optional features:

```cpp
bool AP_Arming_YourVehicle::pre_arm_checks(bool display_failure)
{
    bool result = mandatory_checks(display_failure);
    
#if ADVANCED_FEATURES_ENABLED
    result &= advanced_checks(display_failure);
#endif
    
#if HAL_HAVE_EXPENSIVE_SENSORS
    result &= expensive_sensor_checks(display_failure);
#endif
    
    return result;
}
```

### Debug Tools

#### Verbose Arming Diagnostics

Enable detailed arming diagnostics:

```cpp
void debug_arming_state(AP_Arming& arming)
{
    printf("Arming State Debug:\n");
    printf("  Armed: %s\n", arming.is_armed() ? "YES" : "NO");
    printf("  Last pre-arm result: %s\n", 
           arming.get_last_prearm_checks_result() ? "PASS" : "FAIL");
    
    uint32_t enabled_checks = arming.get_enabled_checks();
    printf("  Enabled checks: 0x%08x\n", enabled_checks);
    
    // Check each category
    const char* check_names[] = {
        "ALL", "BARO", "COMPASS", "GPS", "INS", "PARAMETERS",
        "RC", "VOLTAGE", "BATTERY", "AIRSPEED", "LOGGING",
        "SWITCH", "GPS_CONFIG", "SYSTEM", "MISSION", "RANGEFINDER"
    };
    
    for (int i = 0; i < ARRAY_SIZE(check_names); i++) {
        bool enabled = enabled_checks & (1U << i);
        printf("    %s: %s\n", check_names[i], enabled ? "ENABLED" : "disabled");
    }
}
```

#### Real-time Check Monitoring

Monitor check results in real-time:

```cpp
class ArmingMonitor {
public:
    void update(AP_Arming& arming) {
        uint32_t now_ms = AP_HAL::millis();
        
        if (now_ms - last_check_ms > CHECK_INTERVAL_MS) {
            bool current_result = arming.pre_arm_checks(false);
            
            if (current_result != last_result) {
                printf("Arming status changed: %s -> %s\n",
                       last_result ? "PASS" : "FAIL",
                       current_result ? "PASS" : "FAIL");
                
                if (!current_result) {
                    log_failed_checks(arming);
                }
            }
            
            last_result = current_result;
            last_check_ms = now_ms;
        }
    }

private:
    static const uint32_t CHECK_INTERVAL_MS = 1000;
    uint32_t last_check_ms = 0;
    bool last_result = false;
    
    void log_failed_checks(AP_Arming& arming) {
        // Implementation depends on vehicle-specific error reporting
        printf("Failed checks detected - see vehicle logs\n");
    }
};
```

### Performance Optimization

#### Check Scheduling

Optimize check execution for performance:

```cpp
class OptimizedArming : public AP_Arming_YourVehicle {
public:
    void update() {
        uint32_t now_ms = AP_HAL::millis();
        
        // Fast checks every loop
        fast_checks();
        
        // Medium checks at 10Hz
        if (now_ms - last_medium_check_ms > 100) {
            medium_checks();
            last_medium_check_ms = now_ms;
        }
        
        // Slow checks at 1Hz
        if (now_ms - last_slow_check_ms > 1000) {
            slow_checks();
            last_slow_check_ms = now_ms;
        }
    }

private:
    uint32_t last_medium_check_ms = 0;
    uint32_t last_slow_check_ms = 0;
    
    void fast_checks() {
        // Critical safety checks (e.g., emergency stop)
    }
    
    void medium_checks() {
        // Sensor health monitoring
    }
    
    void slow_checks() {
        // Configuration validation
    }
};
```

This comprehensive integration guide provides the foundation for successfully implementing and extending the AP_Arming system across different vehicle types while maintaining the highest safety standards. Remember that safety is paramount in all arming system implementations, and any modifications should be thoroughly tested and validated.