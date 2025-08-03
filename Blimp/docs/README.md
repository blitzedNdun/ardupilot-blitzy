# ArduPilot Blimp Library

## Overview

The ArduPilot Blimp library provides a comprehensive autonomous flight control system specifically designed for lighter-than-air vehicles using oscillating fin control mechanisms. This module implements a unique control approach that differs significantly from traditional multi-rotor or fixed-wing aircraft, utilizing biomimetic oscillating fins to achieve directional control and stabilization.

**Source: Blimp/Blimp.h, Blimp/Blimp.cpp**

The Blimp class inherits from AP_Vehicle, providing full integration with the ArduPilot ecosystem while implementing specialized control algorithms optimized for lighter-than-air vehicle dynamics. The system supports autonomous navigation, position holding, and manual control modes tailored for the unique flight characteristics of airship and blimp platforms.

### Key Features

- **Oscillating Fin Control System**: Advanced biomimetic control using up to 4 independently controlled oscillating fins
- **Lighter-than-Air Dynamics**: Specialized control algorithms accounting for buoyancy and low-inertia characteristics  
- **Autonomous Flight Modes**: Full autonomous navigation capabilities including waypoint following and return-to-launch
- **Position Control**: Precise 3D position holding using EKF-based state estimation
- **MAVLink Integration**: Complete ground control station compatibility with telemetry and command interfaces
- **Safety Systems**: Comprehensive failsafe mechanisms including radio loss, GPS loss, and battery failsafe protection

## Architecture

The Blimp module follows ArduPilot's modular architecture pattern while implementing unique control strategies specific to lighter-than-air vehicles. The system integrates seamlessly with shared ArduPilot libraries while providing specialized implementations for fin-based control.

### System Architecture Diagram

```mermaid
classDiagram
    class AP_Vehicle {
        +setup()
        +loop()
        +set_mode()
        +get_mode()
    }
    
    class Blimp {
        +Fins* motors
        +Loiter* loiter
        +Parameters g
        +Vector3f pos_ned
        +Vector3f vel_ned
        +AC_PID_2D pid_vel_xy
        +AC_PID_Basic pid_vel_z
        +AC_PID_Basic pid_vel_yaw
        +AC_PID_2D pid_pos_xy
        +AC_PID_Basic pid_pos_z
        +AC_PID pid_pos_yaw
        +update_flight_mode()
        +motors_output()
        +read_inertia()
        +failsafe_check()
    }
    
    class Fins {
        +float right_out
        +float front_out
        +float yaw_out  
        +float down_out
        +float _amp[4]
        +float _off[4]
        +float _freq[4]
        +output()
        +add_fin()
        +setup_fins()
    }
    
    class Loiter {
        +Vector3f target_pos
        +Vector3f target_vel
        +update()
        +get_pilot_input()
    }
    
    class Mode {
        <<abstract>>
        +init()
        +run()
        +requires_GPS()
        +allows_arming()
    }
    
    class ModeManual {
        +run()
        +requires_GPS(): false
        +allows_arming(): true
    }
    
    class ModeVelocity {
        +run()
        +requires_GPS(): false  
        +allows_arming(): true
    }
    
    class ModeLoiter {
        +run()
        +requires_GPS(): true
        +allows_arming(): true
    }
    
    class ModeRTL {
        +run()
        +requires_GPS(): true
        +allows_arming(): false
    }
    
    class ModeLand {
        +run()
        +requires_GPS(): false
        +allows_arming(): false
        +is_landing(): true
    }
    
    AP_Vehicle <|-- Blimp
    Blimp --> Fins : controls
    Blimp --> Loiter : uses
    Mode <|-- ModeManual
    Mode <|-- ModeVelocity  
    Mode <|-- ModeLoiter
    Mode <|-- ModeRTL
    Mode <|-- ModeLand
    Blimp --> Mode : implements
```

### Control System Architecture

The Blimp control system implements a cascaded control architecture optimized for lighter-than-air vehicle characteristics:

```mermaid
flowchart TD
    A[Pilot Input / Navigation Commands] --> B[Position Controller]
    B --> C[Velocity Controller]
    C --> D[Fin Control Mixer]
    D --> E[Oscillating Fin Output]
    
    F[EKF State Estimator] --> G[Position Feedback]
    F --> H[Velocity Feedback]
    F --> I[Attitude Feedback]
    
    G --> B
    H --> C
    I --> D
    
    J[IMU Sensors] --> F
    K[GPS Receiver] --> F
    L[Barometer] --> F
    M[Compass] --> F
    
    E --> N[Right Fin<br/>Amplitude & Frequency]
    E --> O[Front Fin<br/>Amplitude & Frequency]
    E --> P[Yaw Fin<br/>Amplitude & Frequency]
    E --> Q[Down Fin<br/>Amplitude & Frequency]
    
    style B fill:#e1f5fe
    style C fill:#f3e5f5
    style D fill:#e8f5e8
    style F fill:#fff3e0
```

## Key Components

### Fins Control System

**Source: Blimp/Fins.h, Blimp/Fins.cpp**

The Fins class implements the core innovation of the Blimp system - oscillating fin control for directional movement. This biomimetic approach provides efficient control for lighter-than-air vehicles.

#### Key Features:
- **Multi-Fin Support**: Up to 4 independently controlled oscillating fins (NUM_FINS = 4)
- **Amplitude Control**: Variable fin oscillation amplitude for precise control authority
- **Frequency Modulation**: Configurable oscillation frequency (default via freq_hz parameter)
- **Directional Mixing**: Independent control mixing for right/left, forward/backward, up/down, and yaw movements
- **Turbo Mode**: Enhanced control authority for aggressive maneuvering (turbo_mode parameter)

#### Control Outputs:
```cpp
float right_out;    // Right movement control, -1 to +1
float front_out;    // Forward movement control, -1 to +1  
float yaw_out;      // Yaw rotation control, -1 to +1
float down_out;     // Vertical movement control, -1 to +1
```

### Flight Mode System

**Source: Blimp/mode.h, Blimp/mode_*.cpp**

The Blimp implements five specialized flight modes optimized for lighter-than-air vehicle operations:

#### Available Flight Modes:

| Mode | GPS Required | Manual Control | Autonomous | Description |
|------|-------------|---------------|------------|-------------|
| **MANUAL (1)** | No | Full | No | Direct pilot control of fin outputs |
| **VELOCITY (2)** | No | Assisted | No | Velocity-controlled flight with stabilization |
| **LOITER (3)** | Yes | Override | Yes | GPS position hold with manual override capability |
| **RTL (4)** | Yes | Limited | Yes | Autonomous return to launch location |
| **LAND (0)** | No | Limited | Yes | Autonomous landing/descent mode |

### Position and Velocity Control

**Source: Blimp/Blimp.h lines 228-235**

The system implements cascaded PID controllers specifically tuned for lighter-than-air vehicle dynamics:

#### Controller Architecture:
- **Position Controllers**: 2D horizontal (pid_pos_xy) and 1D vertical (pid_pos_z, pid_pos_yaw)
- **Velocity Controllers**: 2D horizontal (pid_vel_xy) and 1D vertical (pid_vel_z, pid_vel_yaw)  
- **Filtering**: Notch filters for velocity feedback to handle oscillatory dynamics
- **Feed-forward**: Velocity feed-forward for improved response characteristics

### State Estimation Integration

**Source: Blimp/Blimp.h lines 225-236**

The Blimp integrates with ArduPilot's Extended Kalman Filter (EKF) system for accurate state estimation:

#### Key State Variables:
- **Position**: 3D NED position relative to home (pos_ned)
- **Velocity**: 3D NED velocity with filtering (vel_ned, vel_ned_filtd)
- **Attitude**: Full attitude estimation via AP_AHRS integration
- **Yaw Rate**: Filtered yaw rate for coordinated turns (vel_yaw, vel_yaw_filtd)

## Integration Guide

### Setting Up a Blimp Vehicle

#### 1. Hardware Configuration

Configure your flight controller for blimp operation by setting the frame type:

```cpp
// Set frame type to AIRFISH (default blimp configuration)
FRAME_TYPE = 1  // Fins::MOTOR_FRAME_TYPE_AIRFISH
```

#### 2. Fin Configuration

Configure oscillating fins using the fin setup functions:

```cpp
// Example fin configuration for 4-fin setup
// add_fin(fin_num, right_amp, front_amp, yaw_amp, down_amp, 
//         right_off, front_off, yaw_off, down_off)

motors->add_fin(0, 1.0, 0.0, 0.0, 0.0,    // Right fin - affects right movement only
                0.0, 0.0, 0.0, 0.0);

motors->add_fin(1, 0.0, 1.0, 0.0, 0.0,    // Front fin - affects forward movement  
                0.0, 0.0, 0.0, 0.0);

motors->add_fin(2, 0.0, 0.0, 1.0, 0.0,    // Yaw fin - affects rotation
                0.0, 0.0, 0.0, 0.0);
                
motors->add_fin(3, 0.0, 0.0, 0.0, 1.0,    // Down fin - affects vertical movement
                0.0, 0.0, 0.0, 0.0);
```

#### 3. Control Tuning

The blimp requires specialized PID tuning for optimal performance:

```cpp
// Position control tuning (typically lower gains due to low inertia)
pid_pos_xy.kP(1.0);     // Proportional gain for horizontal position
pid_pos_xy.kI(0.05);    // Integral gain for steady-state accuracy
pid_pos_z.kP(0.7);      // Vertical position proportional gain

// Velocity control tuning  
pid_vel_xy.kP(3.0);     // Horizontal velocity proportional gain
pid_vel_xy.kI(0.2);     // Horizontal velocity integral gain
pid_vel_z.kP(7.0);      // Vertical velocity proportional gain  
pid_vel_z.kI(1.5);      // Vertical velocity integral gain
```

#### 4. Safety Configuration

Configure failsafe parameters appropriate for lighter-than-air vehicles:

```cpp
FS_THR_ENABLE = 1       // Enable throttle failsafe
FS_THR_VALUE = 975      // Failsafe trigger threshold
FS_GCS_ENABLE = 1       // Enable GCS failsafe  
FS_EKF_ACTION = 1       // Land on EKF failsafe
FS_EKF_THRESH = 0.8     // EKF variance threshold
```

### Mission Planning Considerations

#### Waypoint Navigation
- **Altitude Control**: Use relative altitude for consistent height above ground
- **Speed Limits**: Set conservative speeds due to limited control authority
- **Turn Radius**: Allow generous turn radii for smooth trajectory following
- **Wind Considerations**: Account for significant wind sensitivity in mission planning

#### Example Mission Setup:
```cpp
// Conservative speed and altitude settings for blimp missions
WPNAV_SPEED = 200       // Horizontal speed limit (cm/s)
PILOT_SPEED_UP = 100    // Vertical ascent speed (cm/s)  
PILOT_SPEED_DN = 50     // Vertical descent speed (cm/s)
WPNAV_RADIUS = 500      // Waypoint acceptance radius (cm)
```

## Configuration Parameters

### Core Blimp Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **FRAME_TYPE** | AP_Int8 | 1 | 1 | Vehicle frame type (1=AIRFISH) |
| **ARMING_DELAY** | Float | 2.0 | 0-10 | Delay between arming and motor start (seconds) |

### Fin Control Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **FINS_FREQ_HZ** | AP_Float | Variable | 0.1-10.0 | Base oscillation frequency for fins (Hz) |
| **FINS_TURBO_MODE** | AP_Int8 | 0 | 0-1 | Enable turbo mode for increased control authority |

### Position Control Parameters  

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **PSC_POSXY_P** | Float | 1.0 | 0.1-5.0 | Horizontal position controller P gain |
| **PSC_POSZ_P** | Float | 0.7 | 0.1-3.0 | Vertical position controller P gain |
| **PSC_VELXY_P** | Float | 3.0 | 0.1-10.0 | Horizontal velocity controller P gain |
| **PSC_VELXY_I** | Float | 0.2 | 0.0-5.0 | Horizontal velocity controller I gain |
| **PSC_VELZ_P** | Float | 7.0 | 1.0-20.0 | Vertical velocity controller P gain |
| **PSC_VELZ_I** | Float | 1.5 | 0.0-10.0 | Vertical velocity controller I gain |

### Flight Mode Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **FLTMODE1-6** | AP_Int8 | MANUAL | 0-4 | Flight mode for each switch position |
| **MODE_CH** | AP_Int8 | 5 | 1-8 | RC channel for flight mode selection |

### Failsafe Parameters

| Parameter | Type | Default | Range | Description |
|-----------|------|---------|-------|-------------|
| **FS_THR_ENABLE** | AP_Int8 | 1 | 0-1 | Throttle failsafe enable |
| **FS_THR_VALUE** | AP_Int16 | 975 | 925-1100 | Throttle failsafe trigger value |
| **FS_GCS_ENABLE** | AP_Int8 | 1 | 0-5 | GCS failsafe enable and action |
| **FS_EKF_ACTION** | AP_Int8 | 1 | 1-3 | Action on EKF failsafe |
| **FS_EKF_THRESH** | AP_Float | 0.8 | 0.1-2.0 | EKF variance threshold for failsafe |

### Logging Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| **LOG_BITMASK** | AP_Int32 | Standard | Data logging selection bitmask |

**Default logging includes**: Attitude, GPS, Power Management, Control Tuning, Navigation Tuning, RC Input/Output, IMU, Commands, Current, Optical Flow, Compass, Camera, Motor Battery

## Flight Mode State Machine

The Blimp flight mode system implements state transitions with safety checks and GPS requirements:

```mermaid
stateDiagram-v2
    [*] --> MANUAL: Power On / Default
    
    MANUAL --> VELOCITY: Mode Switch
    MANUAL --> LOITER: Mode Switch (GPS Required)
    MANUAL --> LAND: Manual Land Command
    
    VELOCITY --> MANUAL: Mode Switch
    VELOCITY --> LOITER: Mode Switch (GPS Required)  
    VELOCITY --> LAND: Manual Land Command
    
    LOITER --> MANUAL: Mode Switch
    LOITER --> VELOCITY: Mode Switch
    LOITER --> RTL: RTL Command
    LOITER --> LAND: Manual Land Command
    
    RTL --> LOITER: RTL Complete
    RTL --> LAND: Low Battery / Failsafe
    
    LAND --> MANUAL: Manual Override (if not failsafe)
    LAND --> [*]: Landing Complete / Disarm
    
    state GPS_Check <<decision>>
    MANUAL --> GPS_Check: GPS Mode Request
    VELOCITY --> GPS_Check: GPS Mode Request  
    GPS_Check --> LOITER: GPS OK
    GPS_Check --> MANUAL: GPS Fail
    
    state Failsafe_Trigger <<decision>>
    note right of Failsafe_Trigger
        Failsafe conditions:
        - Radio signal loss
        - GCS communication loss  
        - Battery critical low
        - EKF navigation failure
    end note
    
    MANUAL --> Failsafe_Trigger: Monitor
    VELOCITY --> Failsafe_Trigger: Monitor
    LOITER --> Failsafe_Trigger: Monitor
    Failsafe_Trigger --> RTL: GPS Available
    Failsafe_Trigger --> LAND: No GPS
```

## Testing

### Hardware-in-the-Loop (HIL) Testing

#### SITL Configuration for Blimp
```bash
# Start SITL simulation with Blimp vehicle type
sim_vehicle.py -v Blimp --map --console
```

#### Key Test Scenarios:
1. **Manual Control Verification**: Test direct fin control in MANUAL mode
2. **Position Hold Testing**: Verify LOITER mode maintains position in varying wind
3. **Velocity Control Testing**: Validate smooth velocity response in VELOCITY mode  
4. **Autonomous Navigation**: Test waypoint following and RTL functionality
5. **Failsafe Response**: Verify proper failsafe behavior for radio/GPS/battery loss

### Unit Testing

**Source: tests/test_blimp_fins.cpp (example)**

```cpp
#include <AP_gtest.h>
#include "../Fins.h"

class BlimpFinsTest : public ::testing::Test {
protected:
    void SetUp() override {
        fins = new Fins(400); // 400Hz update rate
        fins->setup_fins();
    }
    
    void TearDown() override {
        delete fins;
    }
    
    Fins* fins;
};

TEST_F(BlimpFinsTest, BasicFinOutput) {
    // Test basic fin output calculation
    fins->right_out = 0.5f;
    fins->front_out = 0.0f;
    fins->yaw_out = 0.0f;
    fins->down_out = 0.0f;
    
    fins->output();
    
    // Verify fin amplitudes are correctly calculated
    EXPECT_GT(fins->_amp[0], 0.0f); // Right fin should have positive amplitude
    EXPECT_NEAR(fins->_amp[1], 0.0f, 0.01f); // Other fins should be near zero
}

TEST_F(BlimpFinsTest, FinMixing) {
    // Test multi-axis fin mixing
    fins->right_out = 0.3f;
    fins->front_out = 0.4f;
    fins->yaw_out = 0.2f;
    fins->down_out = 0.1f;
    
    fins->output();
    
    // Verify proper mixing occurs
    EXPECT_GT(fins->get_throttle(), 0.0f);
    EXPECT_LT(fins->get_throttle(), 1.0f);
}
```

### Performance Testing

#### Key Performance Metrics:
- **Control Loop Timing**: Verify 400Hz main loop execution
- **Fin Output Update Rate**: Confirm stable fin oscillation frequency  
- **Position Hold Accuracy**: <1m RMS error in calm conditions
- **Response Time**: <500ms for mode transitions
- **Failsafe Response**: <1s from trigger to action

## Troubleshooting

### Common Issues and Solutions

#### 1. Poor Position Hold Performance
**Symptoms**: Vehicle drifts significantly in LOITER mode
**Causes**: 
- Incorrect PID tuning for vehicle mass/buoyancy
- Insufficient fin control authority
- GPS accuracy issues

**Solutions**:
```cpp
// Reduce position controller gains for lighter vehicles
PSC_POSXY_P = 0.5   // Reduce from default 1.0
PSC_POSZ_P = 0.3    // Reduce from default 0.7

// Increase velocity controller gains if needed
PSC_VELXY_P = 4.0   // Increase from default 3.0
PSC_VELZ_P = 10.0   // Increase from default 7.0
```

#### 2. Oscillating Fin Control Issues
**Symptoms**: Erratic movement, visible oscillations
**Causes**:
- Incorrect fin frequency settings
- Mechanical resonance
- Control feedback instability

**Solutions**:
```cpp
// Adjust fin frequency to avoid resonance
FINS_FREQ_HZ = 2.0  // Try different frequencies (1.0-5.0 Hz)

// Enable turbo mode for better control authority
FINS_TURBO_MODE = 1

// Add velocity filtering
vel_xy_filter.set_cutoff_frequency(3.0); // Reduce cutoff frequency
```

#### 3. EKF Navigation Failures
**Symptoms**: Frequent EKF failsafes, navigation errors
**Causes**:
- Poor GPS reception
- Compass interference  
- Inadequate sensor calibration

**Solutions**:
```cpp
// Increase EKF threshold for lighter vehicles
FS_EKF_THRESH = 1.2  // Increase from default 0.8

// Improve GPS configuration
GPS_TYPE = 1         // Ensure GPS is enabled
EK3_GPS_TYPE = 0     // Use 3D GPS velocity when available
```

#### 4. Radio Control Issues
**Symptoms**: Poor manual control response, failsafe triggers
**Causes**:
- Incorrect RC channel mapping
- Radio range limitations
- Interference

**Solutions**:
```cpp
// Verify channel assignments
RCMAP_ROLL = 1      // Right movement
RCMAP_PITCH = 2     // Front movement  
RCMAP_THROTTLE = 3  // Vertical movement
RCMAP_YAW = 4       // Yaw rotation

// Adjust failsafe timing for blimp operations
FS_THR_VALUE = 950  // Lower threshold if needed
```

#### 5. Battery and Power Issues
**Symptoms**: Premature failsafes, inconsistent control
**Causes**:
- Incorrect battery parameters
- Voltage sag under load
- Current sensor calibration

**Solutions**:
```cpp
// Configure battery monitoring
BATT_MONITOR = 4    // Voltage and current monitoring
BATT_CAPACITY = 5000 // Battery capacity in mAh
BATT_LOW_VOLT = 10.5 // Low voltage threshold
BATT_CRT_VOLT = 10.0 // Critical voltage threshold
```

### Debug Logging

Enable detailed logging for troubleshooting:

```cpp
// Enable comprehensive logging
LOG_BITMASK = 65535  // Enable all logging (use selectively in production)

// Key log messages for blimp debugging:
// FINI - Fin input commands (right, front, down, yaw)
// FINO - Fin output (amplitude, offset per fin)
// PIDD - Position PID controller performance
// PIVN - Velocity PID controller (North)  
// PIVE - Velocity PID controller (East)
// PIVD - Velocity PID controller (Down)
// PIVY - Velocity PID controller (Yaw)
```

### Ground Control Station Diagnostics

Use Mission Planner or QGroundControl to monitor:

1. **Real-time Telemetry**: Position accuracy, velocity tracking, mode status
2. **Parameter Verification**: Confirm all parameters loaded correctly
3. **Sensor Health**: GPS status, EKF health, compass calibration
4. **Control Performance**: PID tuning graphs, fin output monitoring
5. **Failsafe Testing**: Simulate failsafe conditions safely

---

**Note**: The ArduPilot Blimp library represents cutting-edge research in biomimetic flight control. As an experimental vehicle type, it requires careful tuning and testing. Always conduct initial testing in controlled environments with appropriate safety measures.

For additional support and community discussion, visit the ArduPilot forum's Blimp section and contribute to the ongoing development of lighter-than-air autonomous systems.