# ArduSub Code Examples Directory

## Overview

This directory contains comprehensive code examples for ArduSub, the underwater vehicle autopilot system within the ArduPilot ecosystem. These examples demonstrate the unique aspects of underwater vehicle control, including 6-degree-of-freedom motion, depth control, pressure sensing, leak detection, and emergency surface procedures.

ArduSub is specifically designed for submarines, ROVs (Remotely Operated Vehicles), and AUVs (Autonomous Underwater Vehicles), providing sophisticated control capabilities for underwater operations that differentiate it from aerial and terrestrial vehicle implementations.

## ArduSub System Architecture

### Core Architecture Overview

ArduSub follows ArduPilot's proven modular architecture, with specialized adaptations for underwater vehicle control:

```mermaid
graph TB
    subgraph "ArduSub Core Architecture"
        subgraph "Application Layer"
            A1[Underwater Flight Modes<br/>Manual, Stabilize, AltHold, Auto]
            A2[Mission Planning<br/>3D Waypoint Navigation]
            A3[Depth Control<br/>Pressure-based Altitude]
            A4[Surface Detection<br/>Emergency Procedures]
        end
        
        subgraph "Control Layer"
            B1[6DOF Attitude Control<br/>Roll, Pitch, Yaw, Surge, Sway, Heave]
            B2[Depth Controller<br/>Pressure Sensor Integration]
            B3[Thruster Mixing<br/>Multi-directional Control]
            B4[Motor Output<br/>Vectored Thrust Control]
        end
        
        subgraph "Estimation Layer"
            C1[Extended Kalman Filter<br/>Underwater Navigation]
            C2[Pressure Sensor Fusion<br/>Depth Estimation]
            C3[State Estimation<br/>Position & Velocity]
            C4[Leak Detection<br/>Safety Monitoring]
        end
        
        subgraph "Sensor Layer"
            D1[IMU Drivers<br/>Motion Sensing]
            D2[Pressure Sensors<br/>Depth Measurement]
            D3[Leak Detectors<br/>Water Ingress]
            D4[Rangefinder<br/>Terrain Following]
        end
        
        subgraph "Hardware Abstraction Layer"
            E1[Underwater HAL<br/>Marine Environment]
            E2[Thruster Drivers<br/>Motor Control]
            E3[Pressure Interface<br/>Depth Sensing]
            E4[Communication<br/>Tether/Wireless]
        end
    end
    
    A1 --> B1
    A2 --> B2
    A3 --> C1
    A4 --> B4
    
    B1 --> C1
    B2 --> C2
    B3 --> E2
    B4 --> E1
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
    
    D1 --> E1
    D2 --> E3
    D3 --> E1
    D4 --> E2
```

### Subsystem Relationships

The ArduSub architecture integrates multiple specialized subsystems for underwater vehicle control:

```mermaid
graph LR
    subgraph "Core Control Systems"
        A[Sub Class<br/>Main Vehicle Controller]
        B[AC_AttitudeControl_Sub<br/>6DOF Attitude Control]
        C[AC_PosControl<br/>Position Control]
        D[AP_Motors6DOF<br/>Thruster Management]
    end
    
    subgraph "Navigation Systems"
        E[AP_InertialNav<br/>Position Estimation]
        F[AC_WPNav<br/>Waypoint Navigation]
        G[AC_Loiter<br/>Station Keeping]
        H[AC_Circle<br/>Circular Navigation]
    end
    
    subgraph "Safety Systems"
        I[AP_Arming_Sub<br/>Pre-dive Checks]
        J[Failsafe System<br/>Emergency Procedures]
        K[AP_LeakDetector<br/>Water Ingress Monitor]
        L[Surface Detection<br/>Emergency Ascent]
    end
    
    subgraph "Sensor Integration"
        M[Pressure Sensors<br/>Depth Measurement]
        N[IMU Processing<br/>Motion Sensing]
        O[Rangefinder<br/>Obstacle Avoidance]
        P[GPS Integration<br/>Surface Navigation]
    end
    
    A --> B
    A --> C
    A --> D
    A --> I
    
    B --> E
    C --> F
    E --> G
    F --> H
    
    I --> J
    J --> K
    K --> L
    
    A --> M
    B --> N
    F --> O
    E --> P
```

### Key Underwater-Specific Components

ArduSub includes several components specifically designed for underwater operations:

| Component | Purpose | Key Features |
|-----------|---------|--------------|
| **AP_Motors6DOF** | 6-degree-of-freedom thruster control | Vectored thrust, surge/sway/heave control |
| **AC_AttitudeControl_Sub** | Underwater attitude control | Buoyancy compensation, stability augmentation |
| **AP_LeakDetector** | Water ingress monitoring | Multi-probe support, emergency surface trigger |
| **Surface/Bottom Detection** | Environmental awareness | Depth limits, terrain following, emergency procedures |
| **Pressure Sensor Integration** | Depth measurement | Barometric compensation, water density correction |

## Code Example Categories

The examples are organized into progressive learning categories, from basic concepts to advanced underwater vehicle programming:

### 1. Foundation Examples (Basic Level)

**Purpose**: Learn fundamental ArduSub concepts and basic underwater vehicle programming patterns.

- **`vehicle_initialization_example.cpp`**: Complete vehicle startup sequence including HAL initialization, parameter loading, and subsystem setup
- **`parameter_management_example.cpp`**: Configuration storage, validation, and runtime access patterns
- **`sensor_integration_example.cpp`**: Basic sensor reading patterns and health monitoring

**Learning Objectives**:
- Understand ArduSub initialization sequence
- Learn parameter system usage and validation
- Master basic sensor integration patterns
- Implement proper error handling and logging

### 2. Control System Examples (Intermediate Level)

**Purpose**: Implement underwater vehicle control algorithms and understand 6DOF motion control.

- **`attitude_control_example.cpp`**: Stabilize mode implementation with quaternion attitude control
- **`depth_control_example.cpp`**: Pressure-based altitude control and depth holding algorithms
- **`motor_control_example.cpp`**: Thruster management and motor mixing for underwater vehicles

**Learning Objectives**:
- Implement attitude control for underwater vehicles
- Understand depth control using pressure sensors
- Master thruster control and motor mixing
- Learn underwater vehicle dynamics compensation

### 3. Navigation Examples (Advanced Level)

**Purpose**: Develop autonomous underwater navigation and mission execution capabilities.

- **`waypoint_navigation_example.cpp`**: 3D mission planning and autonomous navigation
- **`failsafe_handling_example.cpp`**: Comprehensive safety system implementation

**Learning Objectives**:
- Implement autonomous underwater navigation
- Develop robust failsafe and safety systems
- Master emergency surface procedures
- Create complex mission execution logic

## Compilation Instructions

### Prerequisites

Before compiling ArduSub examples, ensure you have the required development environment:

```bash
# Clone ArduPilot repository
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot

# Initialize and update submodules
git submodule update --init --recursive

# Install required tools and dependencies
Tools/environment_install/install-prereqs-ubuntu.sh -y
```

### Compilation Process

#### 1. Building ArduSub Firmware

```bash
# Configure for ArduSub compilation
./waf configure --board=<your_board_type>

# Example board configurations:
./waf configure --board=Pixhawk1      # Pixhawk 1 autopilot
./waf configure --board=CubeOrange    # CubeOrange flight controller
./waf configure --board=linux         # Software-in-the-Loop (SITL)

# Build ArduSub firmware
./waf sub

# Build specific example (if structured as separate program)
./waf configure --board=linux --debug
./waf sub --upload
```

#### 2. Software-in-the-Loop (SITL) Testing

SITL provides a complete simulation environment for testing examples:

```bash
# Start ArduSub SITL simulation
cd ArduSub
../Tools/autotest/sim_vehicle.py -v ArduSub --console --map

# Alternative with custom parameters
../Tools/autotest/sim_vehicle.py -v ArduSub -f gazebo-bluerov2 --console --map
```

#### 3. Hardware-in-the-Loop (HIL) Testing

For testing with actual flight controller hardware:

```bash
# Upload firmware to flight controller
./waf sub --upload

# Monitor via MAVLink (Mission Planner, QGroundControl, etc.)
# Connect ground control station to flight controller
```

### Build Configuration Options

#### Enabling/Disabling Features

ArduSub supports various compile-time options for customizing builds:

```bash
# Configure with specific features
./waf configure --board=Pixhawk1 \
    --enable-feature=OPTICALFLOW \
    --enable-feature=RANGEFINDER \
    --disable-feature=CAMERA

# Debug build for development
./waf configure --board=linux --debug

# Optimized build for production
./waf configure --board=Pixhawk1 --optimize=speed
```

#### Common Configuration Parameters

| Parameter | Description | Default |
|-----------|-------------|---------|
| `--board` | Target hardware platform | Required |
| `--debug` | Enable debug symbols and logging | False |
| `--optimize` | Optimization level (none/debug/speed/size) | debug |
| `--enable-feature` | Enable optional features | None |
| `--disable-feature` | Disable default features | None |

## Integration Guidelines

### Integrating Examples into Custom Applications

#### 1. Standalone Application Development

Create custom applications using ArduSub examples as reference:

```cpp
// Custom underwater vehicle application
#include "Sub.h"
#include "examples/sensor_integration_example.cpp"

class CustomSubApp : public Sub {
public:
    void setup() override {
        // Initialize base Sub functionality
        Sub::setup();
        
        // Add custom initialization
        init_custom_sensors();
        init_custom_behaviors();
    }
    
    void loop() override {
        // Execute base control loop
        Sub::loop();
        
        // Add custom processing
        process_custom_mission();
        update_custom_telemetry();
    }
    
private:
    void init_custom_sensors();
    void process_custom_mission();
    void update_custom_telemetry();
};
```

#### 2. Plugin Architecture

Extend ArduSub functionality using the plugin pattern:

```cpp
// Custom underwater behavior plugin
class UnderwaterBehaviorPlugin {
public:
    void init(Sub* vehicle) {
        sub_vehicle = vehicle;
        load_behavior_parameters();
    }
    
    void update() {
        // Custom behavior logic
        if (sub_vehicle->get_depth() > max_depth) {
            trigger_emergency_surface();
        }
    }
    
private:
    Sub* sub_vehicle;
    float max_depth;
    
    void load_behavior_parameters();
    void trigger_emergency_surface();
};
```

#### 3. Mission Command Extensions

Add custom mission commands for specialized underwater operations:

```cpp
// Custom mission command implementation
bool Sub::do_nav_custom_search(const AP_Mission::Mission_Command& cmd) {
    // Parse command parameters
    float search_radius = cmd.content.location.alt;  // Using alt field for radius
    Vector3f search_center = cmd.content.location.get_vector_from_origin_NEU();
    
    // Implement search pattern
    return setup_search_pattern(search_center, search_radius);
}

bool Sub::verify_nav_custom_search(const AP_Mission::Mission_Command& cmd) {
    // Check if search pattern is complete
    return search_pattern_complete();
}
```

### Integration Best Practices

#### 1. Parameter Management

Always use the ArduPilot parameter system for configuration:

```cpp
// Define parameters using AP_PARAM macros
class CustomBehavior {
    AP_Float custom_depth_limit;
    AP_Int16 custom_behavior_mode;
    
    static const struct AP_Param::GroupInfo var_info[];
};

// Initialize parameters in constructor
CustomBehavior::CustomBehavior() {
    AP_Param::setup_object_defaults(this, var_info);
}
```

#### 2. Safety Integration

Integrate custom functionality with ArduSub's safety systems:

```cpp
void CustomBehavior::check_safety_conditions() {
    // Check custom safety conditions
    if (custom_fault_detected()) {
        // Trigger appropriate failsafe response
        sub_vehicle->set_mode(Mode::Number::SURFACE, ModeReason::CUSTOM_FAILSAFE);
        
        // Log safety event
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Custom safety fault detected");
    }
}
```

#### 3. Performance Considerations

Follow ArduPilot's real-time performance guidelines:

```cpp
// Use appropriate scheduler priorities
void register_custom_tasks() {
    scheduler.register_task(
        FUNCTOR_BIND_MEMBER(&CustomBehavior::fast_update, void),
        400,  // 400Hz for time-critical tasks
        50,   // 50 microseconds max execution time
        5     // High priority
    );
    
    scheduler.register_task(
        FUNCTOR_BIND_MEMBER(&CustomBehavior::slow_update, void),
        10,   // 10Hz for non-critical tasks
        200,  // 200 microseconds max execution time
        50    // Lower priority
    );
}
```

## Development Environment Setup

### Recommended Development Tools

#### 1. Code Editors and IDEs

**Visual Studio Code** (Recommended)
```bash
# Install VS Code extensions for ArduPilot development
code --install-extension ms-vscode.cpptools
code --install-extension ms-python.python
code --install-extension twxs.cmake
```

**Eclipse CDT**
```bash
# Import ArduPilot project
# File > Import > Existing Projects into Workspace
# Select ardupilot directory
```

#### 2. Debugging Tools

**GDB with SITL**
```bash
# Start SITL with debugging
gdb --args build/sitl/bin/ardusub -S --model quad --speedup 1 --defaults Tools/autotest/default_params/sub.parm

# Set breakpoints and debug
(gdb) break Sub::setup
(gdb) run
```

**Mission Planner Integration**
- Real-time parameter monitoring
- Flight data analysis and logging
- Mission planning and testing

#### 3. Version Control Integration

```bash
# Set up development branch
git checkout -b feature/custom-underwater-behavior

# Configure git for ArduPilot development
git config user.name "Your Name"
git config user.email "your.email@example.com"

# Follow ArduPilot commit message conventions
git commit -m "Sub: add custom search pattern implementation

- Implement spiral search pattern for underwater operations
- Add parameter validation and safety checks
- Include comprehensive unit tests
"
```

### Testing Framework Integration

#### 1. Unit Testing

```cpp
// Unit test example for custom functionality
#include <gtest/gtest.h>
#include "Sub.h"

class CustomBehaviorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize test environment
        sub = new Sub();
        custom_behavior = new CustomBehavior();
    }
    
    void TearDown() override {
        delete custom_behavior;
        delete sub;
    }
    
    Sub* sub;
    CustomBehavior* custom_behavior;
};

TEST_F(CustomBehaviorTest, DepthLimitValidation) {
    // Test depth limit validation
    EXPECT_TRUE(custom_behavior->set_depth_limit(10.0f));
    EXPECT_FALSE(custom_behavior->set_depth_limit(-5.0f));
    EXPECT_FALSE(custom_behavior->set_depth_limit(1000.0f));
}
```

#### 2. Integration Testing

```python
# Python integration test using autotest framework
from common import AutoTest
from sub import AutoTestSub

class CustomBehaviorTest(AutoTestSub):
    def test_custom_search_pattern(self):
        """Test custom search pattern implementation"""
        self.set_parameter('CUSTOM_SEARCH_ENABLE', 1)
        self.arm_vehicle()
        
        # Upload mission with custom search command
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_CUSTOM_SEARCH, 0, 0, 10),  # 10m radius
        ])
        
        self.change_mode('AUTO')
        self.wait_mission_complete()
        self.disarm_vehicle()
```

## Troubleshooting Guide

### Common Development Issues

#### 1. Compilation Errors

**Issue**: Missing dependencies or incorrect board configuration
```bash
# Error: board configuration not found
./waf configure --board=invalid_board

# Solution: List available boards
./waf list_boards

# Configure with valid board
./waf configure --board=Pixhawk1
```

**Issue**: Submodule initialization problems
```bash
# Error: missing submodule files
fatal: not a git repository (or any parent up to mount point)

# Solution: Initialize submodules
git submodule update --init --recursive
```

#### 2. Runtime Issues

**Issue**: Parameter loading failures
```cpp
// Problem: Parameters not loading correctly
AP_Param::load_all();  // May fail if EEPROM corrupted

// Solution: Add error checking and fallback
if (!AP_Param::load_all()) {
    gcs().send_text(MAV_SEVERITY_ERROR, "Parameter load failed, using defaults");
    AP_Param::setup_sketch_defaults();
}
```

**Issue**: Sensor initialization failures
```cpp
// Problem: Sensor not responding
if (!depth_sensor.init()) {
    // Sensor failed to initialize
}

// Solution: Implement retry logic and fallback
uint8_t retry_count = 0;
while (!depth_sensor.init() && retry_count < 3) {
    hal.scheduler->delay(100);
    retry_count++;
}

if (retry_count >= 3) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Depth sensor initialization failed");
    // Implement fallback behavior or disable depth-dependent features
}
```

#### 3. Performance Issues

**Issue**: Control loop timing violations
```cpp
// Problem: Task taking too long
void expensive_task() {
    // Long-running computation causing timing issues
    complex_calculation();  // Takes >10ms, violating real-time constraints
}

// Solution: Break into smaller chunks or move to lower priority
void optimized_task() {
    static uint8_t state = 0;
    
    switch (state) {
        case 0:
            // Partial computation
            partial_calculation_1();
            state = 1;
            break;
        case 1:
            partial_calculation_2();
            state = 2;
            break;
        case 2:
            partial_calculation_3();
            state = 0;  // Reset for next cycle
            break;
    }
}
```

### Debugging Strategies

#### 1. Logging and Diagnostics

```cpp
// Add comprehensive logging for debugging
void debug_custom_behavior() {
    if (should_log(MASK_LOG_ATTITUDE)) {
        logger.Write("CSTM", "TimeUS,Depth,Target,Error,Mode", "QfffB",
                    AP_HAL::micros64(),
                    current_depth,
                    target_depth,
                    depth_error,
                    custom_mode);
    }
}

// Use conditional compilation for debug code
#if DEBUG_CUSTOM_BEHAVIOR
    gcs().send_text(MAV_SEVERITY_INFO, "Custom behavior: depth=%.2f target=%.2f", 
                   current_depth, target_depth);
#endif
```

#### 2. Parameter Monitoring

```cpp
// Monitor parameter changes for debugging
void check_parameter_changes() {
    static float last_custom_param = -1.0f;
    
    if (!is_equal(g.custom_parameter, last_custom_param)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Custom parameter changed: %.2f -> %.2f",
                       last_custom_param, g.custom_parameter.get());
        last_custom_param = g.custom_parameter;
        
        // Trigger reconfiguration if needed
        reconfigure_custom_behavior();
    }
}
```

#### 3. State Machine Debugging

```cpp
// Add state transition logging
void set_custom_state(CustomState new_state) {
    if (new_state != current_custom_state) {
        gcs().send_text(MAV_SEVERITY_INFO, "Custom state: %s -> %s",
                       state_name(current_custom_state),
                       state_name(new_state));
        
        // Log state transition
        Log_Write_Event(DATA_CUSTOM_STATE_CHANGE, new_state);
        
        current_custom_state = new_state;
    }
}
```

### Common Underwater Vehicle Development Patterns

#### 1. Depth Control Implementation

```cpp
/**
 * @brief Implement depth control using pressure sensor feedback
 * 
 * @details This function demonstrates the standard pattern for underwater
 *          depth control, including pressure sensor validation, depth
 *          calculation, and control output generation.
 * 
 * @param target_depth_cm Target depth in centimeters below surface
 * @return true if depth control is active and stable
 * 
 * @note Called at 50Hz from attitude control loop
 * @warning Pressure sensor failure will disable depth control
 */
bool implement_depth_control(float target_depth_cm) {
    // Validate pressure sensor health
    if (!barometer.healthy()) {
        // Disable depth control if pressure sensor fails
        return false;
    }
    
    // Calculate current depth from pressure
    float current_depth_cm = get_depth_from_pressure();
    
    // Compute depth error and rate
    float depth_error_cm = target_depth_cm - current_depth_cm;
    float depth_rate_cms = inertial_nav.get_velocity_z();
    
    // Apply depth controller (PID)
    float throttle_output = depth_controller.update_all(target_depth_cm, 
                                                       current_depth_cm, 
                                                       depth_rate_cms);
    
    // Apply output limits and safety checks
    throttle_output = constrain_float(throttle_output, -1.0f, 1.0f);
    
    // Send to motor mixing
    motors.set_throttle(throttle_output);
    
    return true;
}
```

#### 2. Emergency Surface Procedure

```cpp
/**
 * @brief Emergency surface procedure for critical failures
 * 
 * @details Implements controlled emergency ascent with decompression
 *          safety considerations and multiple abort conditions.
 * 
 * @param surface_reason Reason code for emergency surface
 * @return true if surface procedure initiated successfully
 * 
 * @warning This procedure overrides normal flight mode control
 */
bool emergency_surface_procedure(SurfaceReason surface_reason) {
    // Log emergency surface event
    Log_Write_Event(DATA_EMERGENCY_SURFACE, (int8_t)surface_reason);
    
    // Send notification to ground control
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Emergency surface: %s", 
                   surface_reason_name(surface_reason));
    
    // Calculate safe ascent rate (max 1 m/s)
    float max_ascent_rate_cms = 100.0f;  // 1 m/s in cm/s
    
    // Set emergency surface mode
    set_mode(Mode::Number::SURFACE, ModeReason::EMERGENCY);
    
    // Configure emergency ascent parameters
    mode_surface.set_ascent_rate(max_ascent_rate_cms);
    mode_surface.set_emergency_mode(true);
    
    // Disable non-essential systems to conserve power
    disable_non_essential_systems();
    
    return true;
}
```

#### 3. Leak Detection Integration

```cpp
/**
 * @brief Integrate leak detection with failsafe system
 * 
 * @details Monitors multiple leak detection probes and triggers
 *          appropriate emergency responses based on leak severity.
 * 
 * @note Called at 10Hz from main scheduler
 * @warning Leak detection failure triggers immediate surface
 */
void monitor_leak_detection() {
    static uint32_t last_leak_check_ms = 0;
    uint32_t now_ms = AP_HAL::millis();
    
    // Check leak detectors every 100ms
    if (now_ms - last_leak_check_ms > 100) {
        last_leak_check_ms = now_ms;
        
        // Check all configured leak detectors
        for (uint8_t i = 0; i < leak_detector.get_detector_count(); i++) {
            if (leak_detector.get_status(i)) {
                // Leak detected on probe i
                handle_leak_detection(i);
                break;  // Process one leak at a time
            }
        }
    }
}

void handle_leak_detection(uint8_t probe_id) {
    // Log leak detection event
    Log_Write_Event(DATA_LEAK_DETECTED, probe_id);
    
    // Trigger leak failsafe
    failsafe.leak = true;
    
    // Determine appropriate response based on configuration
    switch (g.fs_leak_action) {
        case FS_LEAK_WARN:
            gcs().send_text(MAV_SEVERITY_WARNING, "Leak detected on probe %d", probe_id);
            break;
            
        case FS_LEAK_SURFACE:
            emergency_surface_procedure(SURFACE_LEAK_DETECTED);
            break;
            
        case FS_LEAK_DISARM:
            init_disarm_motors();
            break;
    }
}
```

## Additional Resources

### Official Documentation

- **ArduPilot Developer Documentation**: https://ardupilot.org/dev/
- **ArduSub User Manual**: https://ardupilot.org/sub/
- **MAVLink Protocol Reference**: https://mavlink.io/en/
- **Hardware Integration Guide**: https://ardupilot.org/sub/docs/hardware.html

### Community Resources

- **ArduPilot Discourse Forum**: https://discuss.ardupilot.org/
- **ArduSub GitHub Repository**: https://github.com/ArduPilot/ardupilot/tree/master/ArduSub
- **ArduPilot Wiki**: https://ardupilot.org/copter/docs/common-wiki_editing_guide.html
- **Developer Chat**: https://ardupilot.org/dev/docs/introduction.html#getting-help

### Example Applications

- **BlueROV2 Integration**: Reference implementation for popular ROV platform
- **Commercial ROV Examples**: Industry-standard integration patterns
- **Research Vehicle Applications**: Academic and research use cases
- **Custom Frame Configurations**: Specialized underwater vehicle designs

---

**Note**: This documentation is maintained by the ArduPilot development community. Please contribute improvements and corrections through the standard GitHub pull request process. For questions specific to underwater vehicle development, visit the ArduSub section of the ArduPilot Discourse forum.

**Safety Notice**: Underwater vehicle operations involve inherent risks. Always follow proper safety procedures, conduct thorough testing in controlled environments, and ensure proper training before operating ArduSub-powered vehicles in open water. Emergency surface procedures and leak detection systems are critical safety features that must be properly configured and tested.