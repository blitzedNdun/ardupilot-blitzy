# ArduCopter API Reference

## Overview

ArduCopter is a comprehensive multicopter autopilot system providing real-time flight control, autonomous navigation, and safety-critical operations for rotorcraft vehicles. This API reference provides complete documentation for all public interfaces, enabling developers to integrate with ArduCopter's control systems, extend functionality, and develop external applications.

**Target Audience:** System integrators, companion computer developers, ground control station developers, and embedded systems engineers working with ArduCopter-based autopilots.

**Safety Notice:** ArduCopter operates safety-critical flight control systems. Improper API usage can result in vehicle crashes, property damage, or injury. Always follow safety protocols and validate integration in controlled environments.

## Architecture Overview

ArduCopter implements a modular, safety-first architecture with clearly defined API boundaries:

```
┌─────────────────────────────────────────────────────────────┐
│                    ArduCopter Core API                     │
├─────────────────────────────────────────────────────────────┤
│  Vehicle Control  │  Flight Modes  │  Safety Systems        │
│  Navigation       │  Communication │  Parameter Management  │
└─────────────────────────────────────────────────────────────┘
┌─────────────────────────────────────────────────────────────┐
│              Shared Library APIs (AP_*)                    │
├─────────────────────────────────────────────────────────────┤
│  AP_HAL          │  AP_AHRS       │  AP_Motors             │
│  AP_Mission      │  GCS_MAVLink   │  AC_AttitudeControl    │
└─────────────────────────────────────────────────────────────┘
```

## Quick Start Guide

### Development Environment Setup

1. **Build System Requirements**
   - Python 3.6+ with waf build system
   - ARM GCC toolchain for embedded targets
   - Linux/Windows/macOS development environment

2. **API Integration Patterns**
   ```cpp
   // External control via scripting interface
   #include "Copter.h"
   
   // Access vehicle instance
   extern Copter copter;
   
   // Basic API usage pattern
   if (copter.set_mode(Mode::Number::GUIDED, ModeReason::SCRIPTING)) {
       // Mode change successful
   }
   ```

3. **Safety-Critical Guidelines**
   - Always validate return values from API calls
   - Implement proper error handling and recovery
   - Respect arming/disarming state requirements
   - Monitor failsafe conditions continuously

### Communication Protocols

| Protocol | Use Case | API Access |
|----------|----------|------------|
| **MAVLink 2.0** | Ground Control Station integration | `GCS_Copter` class |
| **Scripting** | Lua-based behavior extensions | `AP_Scripting` hooks |
| **External Control** | Companion computer integration | `AP_ExternalControl_Copter` |
| **Parameter System** | Configuration management | `AP_Param` interface |

## Core API Categories

### 1. Vehicle Control APIs

**Primary Interface:** `Copter` class (Source: `ArduCopter/Copter.h`)

The main vehicle control interface providing comprehensive access to multicopter operations:

#### Core Vehicle Methods
- **`set_mode(Mode::Number mode, ModeReason reason)`** - Flight mode transitions with safety validation
- **`set_target_location(const Location& target_loc)`** - Position control for autonomous navigation
- **`start_takeoff(const float alt)`** - Automated takeoff sequence initiation
- **`get_wp_distance_m(float &distance)`** - Waypoint navigation status
- **`is_landing()`** / **`is_taking_off()`** - Flight phase detection

#### Position Control
- **`set_target_pos_NED(const Vector3f& target_pos, ...)`** - North-East-Down position control
- **`set_target_velocity_NED(const Vector3f& vel_ned)`** - Velocity vector control
- **`set_target_posvelaccel_NED(...)`** - Full kinematic state control

#### Attitude Control
- **`set_target_angle_and_climbrate(float roll_deg, float pitch_deg, ...)`** - Direct attitude commands
- **`set_target_rate_and_throttle(float roll_rate_dps, ...)`** - Angular rate control

**Safety Constraints:**
- Vehicle must be armed for control commands
- GPS lock required for position control modes
- Altitude limits enforced automatically
- Failsafe systems can override external commands

---

### 2. Flight Mode System

**Primary Interface:** `Mode` class hierarchy (Source: `ArduCopter/mode.h`)

ArduCopter supports 25+ flight modes with distinct control behaviors:

#### Flight Mode Categories

**Manual Control Modes:**
- **`STABILIZE`** - Manual airframe angle with manual throttle
- **`ACRO`** - Manual body-frame angular rate with manual throttle  
- **`ALT_HOLD`** - Manual airframe angle with automatic throttle
- **`SPORT`** - Manual earth-frame angular rate control

**Autonomous Modes:**
- **`AUTO`** - Fully automatic waypoint control using mission commands
- **`GUIDED`** - Fly to coordinate or velocity using GCS commands
- **`LOITER`** - Automatic horizontal acceleration with automatic throttle
- **`RTL`** - Automatic return to launching point
- **`LAND`** - Automatic landing with horizontal position control

**Specialized Modes:**
- **`CIRCLE`** - Automatic circular flight
- **`BRAKE`** - Full-brake using inertial/GPS system
- **`THROW`** - Throw to launch mode using inertial systems
- **`SMART_RTL`** - Return home by retracing flight path
- **`ZIGZAG`** - Predefined zigzag pattern flight

#### Mode Interface Methods
```cpp
class Mode {
    virtual Number mode_number() const = 0;
    virtual bool init(bool ignore_checks) = 0;
    virtual void run() = 0;
    virtual bool requires_GPS() const = 0;
    virtual bool has_manual_throttle() const = 0;
    virtual bool allows_arming(AP_Arming::Method method) const = 0;
};
```

#### Mode Transition Safety
- Pre-flight checks must pass before autonomous modes
- GPS requirements validated automatically
- Altitude and position constraints enforced
- Emergency modes always available (LAND, RTL)

---

### 3. Safety Systems API

**Primary Interfaces:** `AP_Arming_Copter`, failsafe subsystems

ArduCopter implements comprehensive safety systems with multiple protection layers:

#### Pre-Arm Safety Checks
```cpp
// Pre-arm validation categories
enum class PreArmChecks {
    BAROMETER,      // Barometric altitude sensor
    COMPASS,        // Magnetic compass calibration
    GPS,           // GPS lock and accuracy
    BATTERY,       // Battery voltage and capacity
    AIRSPEED,      // Airspeed sensor (if equipped)
    LOGGING,       // Data logging system ready
    SWITCH,        // Safety switch state
    PARAMS,        // Parameter validation
    RC,            // RC transmitter connection
    BOARD_VOLTAGE, // Board power supply
    MISSION        // Mission validity (for AUTO mode)
};
```

#### Failsafe System Types

**Radio Failsafe:**
- Triggers on RC signal loss (configurable timeout 0.5-3.0 seconds)
- Configurable actions: RTL, LAND, CONTINUE, SMART_RTL
- Optional pilot recovery capabilities

**Battery Failsafe:**
- Low battery warning and critical thresholds
- Progressive actions: warning → RTL → emergency land
- Current consumption monitoring and capacity estimation

**GPS Failsafe:**
- GPS signal quality monitoring
- Automatic fallback to optical flow or dead reckoning
- Position accuracy requirements for navigation modes

**EKF Failsafe:**
- Extended Kalman Filter health monitoring
- Navigation accuracy variance checking
- Automatic sensor switching and degraded mode operation

**Geofence Integration:**
- Circular and polygon boundary enforcement
- Altitude ceiling and floor limits
- Configurable breach actions and recovery procedures

#### Safety API Methods
- **`arming.pre_arm_checks()`** - Comprehensive pre-flight validation
- **`any_failsafe_triggered()`** - System-wide failsafe status
- **`battery.has_failsafed()`** - Battery protection status
- **`failsafe_option(FailsafeOption opt)`** - Failsafe behavior configuration

---

### 4. Communication Systems

**Primary Interface:** `GCS_Copter` class (Source: `ArduCopter/GCS_Copter.h`)

#### MAVLink Protocol Integration
ArduCopter implements MAVLink 2.0 for ground control station communication:

```cpp
class GCS_Copter : public GCS {
    // Vehicle status reporting
    void update_vehicle_sensor_status_flags(void) override;
    uint32_t custom_mode() const override;
    MAV_TYPE frame_type() const override;
    bool vehicle_initialised() const override;
    
    // Flight mode status
    bool simple_input_active() const override;
    bool supersimple_input_active() const override;
};
```

#### Communication Features
- **Bidirectional telemetry** at configurable rates (1-50Hz)
- **Command and control** with cryptographic message signing
- **Parameter management** with atomic updates and validation
- **Mission upload/download** with integrity verification
- **Log file transfer** for post-flight analysis

#### Message Categories
- **High Priority:** Heartbeat, attitude, position, safety alerts
- **Normal Priority:** Battery status, RC inputs, sensor health
- **Low Priority:** System statistics, debug information, parameter updates

#### External Control Integration
- **Companion Computer Interface** via MAVLink or DDS
- **ROS 2 Integration** through Micro-XRCE-DDS client
- **Scripting Interface** for Lua-based behavior extensions

---

### 5. Navigation and Guidance

**Primary Interfaces:** `AC_WPNav`, `AC_PosControl`, `AC_AttitudeControl`

#### Waypoint Navigation
```cpp
class AC_WPNav {
    // Set destination waypoint with constraints
    void set_wp_destination(const Vector3f& destination_NED);
    void set_wp_destination(const Location& destination);
    
    // Speed and acceleration limits
    void set_speed_xy(float speed_cms);
    void set_speed_up(float speed_cms);
    void set_speed_down(float speed_cms);
    
    // Navigation status
    bool reached_wp_destination() const;
    float get_wp_distance_to_destination() const;
    float get_wp_bearing_to_destination() const;
};
```

#### Position Control Modes
- **Loiter Navigation** - GPS position hold with pilot input
- **Circle Navigation** - Automated circular patterns
- **Spline Waypoints** - Smooth curved flight paths
- **Terrain Following** - Ground-relative altitude control

#### Guidance Algorithms
- **L1 Navigation** - Proven aircraft guidance for waypoint following
- **S-Curve Trajectories** - Jerk-limited motion for smooth flight
- **Obstacle Avoidance** - Real-time path modification for safety

---

### 6. Parameter Management

**Primary Interface:** `AP_Param` system (Source: `ArduCopter/Parameters.h`)

ArduCopter provides 1000+ configurable parameters organized in hierarchical groups:

#### Parameter Categories

**Flight Behavior Parameters:**
- `ANGLE_MAX` - Maximum attitude angle limits (degrees)
- `PILOT_SPEED_UP` - Maximum climb rate from pilot input (cm/s)
- `PILOT_ACCEL_Z` - Vertical acceleration limits (cm/s²)
- `WPNAV_SPEED` - Autonomous navigation speed (cm/s)
- `RTL_ALT` - Return-to-launch altitude (cm)

**Safety Parameters:**
- `FS_THR_ENABLE` - Radio failsafe enable/disable
- `BATT_LOW_VOLT` - Low battery warning threshold (V)
- `FENCE_ENABLE` - Geofence system enable
- `ARMING_CHECK` - Pre-arm validation requirements

**Hardware Configuration:**
- `FRAME_CLASS` - Vehicle frame type configuration
- `MOT_SPIN_MIN` - Motor minimum throttle (0-1)
- `RC1_MAX/MIN` - RC channel calibration values
- `COMPASS_OFS_X/Y/Z` - Compass offset calibration

#### Parameter API Methods
```cpp
// Parameter access patterns
AP_Float angle_max;           // Floating-point parameter
AP_Int16 throttle_min;        // Integer parameter  
AP_Vector3f compass_offset;   // Vector parameter

// Runtime parameter modification
bool set_and_save_param(const char* name, float value);
float get_param_value(const char* name);
```

#### Parameter Storage
- **EEPROM persistence** with wear leveling
- **Schema versioning** for firmware upgrade compatibility
- **Parameter validation** with range checking
- **Backup and restore** capabilities via ground control station

---

## Advanced Integration Topics

### Real-Time Constraints

ArduCopter operates under strict timing requirements:

| Task Category | Update Rate | Latency Requirement |
|---------------|------------|-------------------|
| **Attitude Control** | 400-8000Hz | <2.5ms sensor-to-output |
| **Position Control** | 50-400Hz | <25ms navigation update |
| **Mode Processing** | 50Hz | <20ms mode transition |
| **Telemetry** | 1-50Hz | <50ms message transmission |

### Memory and Resource Management

**Static Allocation:** ArduCopter uses compile-time memory allocation for deterministic performance.

**Resource Constraints:**
- RAM: 256KB-2MB depending on hardware platform
- Flash: 1-8MB for firmware and parameters
- CPU: 168-480MHz ARM Cortex processors

### Safety-Critical API Usage

**Critical Success Factors:**
1. **Return Value Validation** - Always check API return values
2. **State Machine Awareness** - Respect arming/disarming states
3. **Timeout Implementation** - Handle communication timeouts gracefully
4. **Failsafe Integration** - Design for graceful degradation

**Example Safe API Usage:**
```cpp
// Safe mode transition pattern
if (copter.flightmode->allows_arming(AP_Arming::Method::EXTERNAL) &&
    copter.arming.is_armed() &&
    copter.position_ok()) {
    
    if (copter.set_mode(Mode::Number::GUIDED, ModeReason::EXTERNAL_CONTROL)) {
        // Proceed with guided mode commands
        Vector3f target_pos = {100.0f, 0.0f, -50.0f}; // NED coordinates
        copter.set_target_pos_NED(target_pos, true, 0.0f, false, 0.0f, false, false);
    } else {
        // Handle mode change failure
        copter.gcs().send_text(MAV_SEVERITY_ERROR, "Failed to enter GUIDED mode");
    }
} else {
    // Vehicle not ready for autonomous control
    copter.gcs().send_text(MAV_SEVERITY_WARNING, "Vehicle not ready for external control");
}
```

### Error Handling Patterns

**Defensive Programming Requirements:**
- Validate all input parameters before use
- Implement timeouts for all blocking operations  
- Provide graceful degradation paths
- Log all error conditions for debugging

**Common Error Scenarios:**
- GPS loss during autonomous flight
- Battery voltage drop during mission
- RC transmitter signal loss
- Sensor calibration failures
- Parameter validation errors

## API Reference Links

### Core Class Documentation
- [Copter Main Class](copter-class.md) - Primary vehicle control interface
- [Mode System](flight-modes.md) - Flight mode implementations and transitions
- [Safety Systems](safety-systems.md) - Arming, failsafes, and protection mechanisms
- [Communication](communication.md) - MAVLink, GCS, and external interfaces

### Subsystem APIs
- [Navigation Control](navigation.md) - Waypoint, position, and attitude control
- [Parameter Management](parameters.md) - Configuration and tuning parameters
- [Sensor Integration](sensors.md) - IMU, GPS, compass, and rangefinder APIs
- [Motor Control](motors.md) - Motor mixing and output generation

### Advanced Topics
- [Real-Time Performance](performance.md) - Timing constraints and optimization
- [Hardware Abstraction](hal.md) - Cross-platform hardware interfaces
- [External Control](external-control.md) - Companion computer integration
- [Scripting Interface](scripting.md) - Lua-based behavior extensions

### Development Resources
- [Build System](build-system.md) - Compilation and deployment procedures
- [Testing Framework](testing.md) - SITL simulation and validation tools
- [Debugging Guide](debugging.md) - Troubleshooting and diagnostic procedures
- [Safety Guidelines](safety.md) - Best practices for safety-critical development

## Support and Community

### Documentation Resources
- **ArduPilot Wiki:** https://ardupilot.org/copter/
- **Developer Portal:** https://ardupilot.org/dev/
- **Parameter Reference:** https://ardupilot.org/copter/docs/parameters.html

### Community Support
- **Discussion Forum:** https://discuss.ardupilot.org/
- **Discord Chat:** https://ardupilot.org/discord
- **GitHub Issues:** https://github.com/ArduPilot/ardupilot/issues

### Commercial Support
- **Partner Network:** https://ardupilot.org/ardupilot/docs/common-commercial-support.html
- **Training Programs:** Professional development and certification courses
- **Custom Development:** Hardware integration and feature development services

---

**Note:** This API reference covers ArduCopter version 4.5+ running on ChibiOS RT with MAVLink 2.0 protocol support. Always refer to the specific firmware version documentation for compatibility information.

**Last Updated:** 2024 - ArduPilot Development Team