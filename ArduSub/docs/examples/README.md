# ArduSub Examples Directory

## Overview

Welcome to the ArduSub examples directory, your comprehensive resource for learning and implementing autonomous underwater vehicle (AUV) and remotely operated vehicle (ROV) operations using the ArduPilot ArduSub firmware. This documentation provides practical examples, configuration templates, and educational resources for submarine autopilot development and deployment.

### About ArduSub

ArduSub is the underwater vehicle implementation within the ArduPilot autopilot suite, specifically designed for autonomous and remotely operated underwater vehicles. It provides advanced 6-degree-of-freedom (6DOF) control capabilities optimized for underwater operations including depth control, buoyancy management, leak detection, and specialized underwater navigation systems.

**Key ArduSub Capabilities:**
- **6DOF Motor Control**: Full control over roll, pitch, yaw, throttle, forward/backward, and lateral movement
- **Underwater Navigation**: GPS surface positioning with dead reckoning underwater capabilities
- **Depth Control**: Precision depth management using pressure sensors and buoyancy control
- **Safety Systems**: Comprehensive leak detection, pressure monitoring, and emergency surfacing
- **Multiple Frame Types**: Support for various ROV configurations from simple 4-thruster to complex 8-thruster vectored designs
- **Advanced Failsafes**: Battery monitoring, communication loss recovery, and emergency surface protocols

### Directory Structure

```
ArduSub/docs/examples/
├── README.md                    # This overview document
├── missions/                    # Example mission files and waypoint sequences
├── parameters/                  # Configuration presets for different ROV types
├── scripts/                     # Lua scripting examples for custom behavior
├── safety/                      # Safety procedures and emergency protocols
└── integration/                 # External system integration examples
```

## Quick Start Guide

### Prerequisites

Before using these examples, ensure you have:

1. **Hardware Requirements:**
   - Compatible flight controller (Pixhawk, CubeOrange, Navigator, etc.)
   - Pressure/depth sensor (MS5837 or equivalent)
   - Leak detection sensors (recommended)
   - 6DOF thruster configuration (minimum 4 thrusters)
   - Tether or wireless communication system

2. **Software Requirements:**
   - ArduSub firmware 4.7+ installed on flight controller
   - Ground Control Station (QGroundControl, Mission Planner, or equivalent)
   - Basic understanding of MAVLink protocol

3. **Safety Prerequisites:**
   - Controlled testing environment (pool or shallow water)
   - Emergency recovery procedures established
   - Backup communication methods available
   - Experienced operator supervision

### Basic Configuration Workflow

```mermaid
graph TB
    A[Hardware Setup] --> B[Firmware Installation]
    B --> C[Parameter Configuration]
    C --> D[Sensor Calibration]
    D --> E[Motor Configuration]
    E --> F[Safety Testing]
    F --> G[Mission Planning]
    G --> H[Deployment]
    
    subgraph "Safety Validation"
        F --> F1[Pool Testing]
        F --> F2[Leak Detection Test]
        F --> F3[Emergency Surfacing]
    end
    
    subgraph "Mission Types"
        G --> G1[Survey Missions]
        G --> G2[Inspection Operations]
        G --> G3[Scientific Data Collection]
    end
```

## Example Categories

### 1. Mission Planning Examples

**Location:** `examples/missions/`

**Available Examples:**
- **Basic Navigation:** Simple waypoint missions with depth changes
- **Survey Patterns:** Grid surveys for underwater mapping and inspection
- **Inspection Missions:** Complex 3D missions for infrastructure inspection
- **Scientific Sampling:** Precision positioning for data collection operations
- **Search Patterns:** Systematic search missions with coverage optimization

**Example Mission Structure:**
```
Survey Mission Components:
├── Descent Phase (Surface → Operating Depth)
├── Navigation Phase (Waypoint-to-waypoint underwater)
├── Data Collection (Loiter with sensor operations)
├── Pattern Execution (Grid, spiral, or custom patterns)
└── Recovery Phase (Return to launch point and surface)
```

### 2. Parameter Configuration Examples

**Location:** `examples/parameters/`

**Available Configurations:**
- **BlueROV2 Standard:** Basic 6-thruster configuration for BlueROV2
- **BlueROV2 Heavy:** 8-thruster vectored configuration with enhanced maneuverability
- **Custom ROV:** Template for custom frame configurations
- **Scientific ROV:** Precision control parameters for scientific operations
- **Industrial Inspection:** Robust parameters for industrial underwater operations

**Key Parameter Groups:**
```cpp
// Thruster Configuration (SERVO1_FUNCTION to SERVO8_FUNCTION)
// Frame Type Selection (FRAME_CONFIG)
// Depth Control (PSC_ACCZ_*, PSC_VELZ_*)
// Leak Detection (LEAK1_*, LEAK2_*, LEAK3_*)
// Safety Limits (PILOT_SPEED_UP, PILOT_SPEED_DN, FS_PILOT_INPUT)
// Navigation (WPNAV_*, PSC_POS*)
```

### 3. Code Examples and API Usage

**Location:** `examples/scripts/`

**Programming Interfaces:**
- **Lua Scripting:** Custom behavior scripts for specialized operations
- **MAVLink Integration:** External control system integration examples
- **DroneCAN/UAVCAN:** CAN bus sensor and actuator integration
- **ROS2 Integration:** Robotics Operating System integration via DDS-XRCE

**Example Lua Script Categories:**
```lua
-- Automated Survey Patterns
-- Adaptive Depth Control
-- Custom Failsafe Behaviors  
-- Sensor Data Processing
-- Environmental Response Algorithms
```

### 4. Safety Procedures and Protocols

**Location:** `examples/safety/`

**Critical Safety Systems:**
- **Emergency Surfacing Procedures:** Immediate ascent protocols for various failure modes
- **Leak Detection Response:** Automated and manual leak response procedures
- **Communication Loss Recovery:** Tether break and wireless communication failure protocols
- **Battery Management:** Power monitoring and emergency power conservation
- **Depth Limit Enforcement:** Pressure safety limits and automatic depth limiting

**Safety Checklist Template:**
```
Pre-Deployment Safety Verification:
□ Leak detection sensors tested and functioning
□ Emergency surfacing capability verified
□ Depth limits configured and tested
□ Communication systems functional with backup methods
□ Battery levels sufficient with safety margins
□ Recovery procedures established and communicated
□ Emergency contact information available
□ Local safety regulations compliance verified
```

## Vehicle Configuration Examples

### BlueROV2 Standard Configuration

The BlueROV2 represents a common 6-thruster ROV configuration used worldwide for research, inspection, and recreational diving operations.

**Thruster Configuration:**
```cpp
/**
 * @brief BlueROV2 Standard 6-Thruster Configuration
 * 
 * @details This configuration provides 6 degrees of freedom control using
 *          4 horizontal thrusters (vectored) and 2 vertical thrusters.
 *          Optimized for general-purpose underwater operations.
 * 
 * Frame Type: Vectored 6DOF
 * Motor Count: 6 thrusters
 * Control: Full 6DOF with coupled roll/pitch/yaw
 * 
 * Thruster Layout:
 * - Motors 1-4: Horizontal thrusters in X configuration
 * - Motors 5-6: Vertical thrusters for depth control
 * 
 * Source: ArduSub/examples/parameters/bluerov2_standard.param
 */

// Frame configuration for 6DOF vectored control
FRAME_CONFIG = 1                    // BlueROV2/Vectored 6DOF frame type
MOT_1_DIRECTION = 1                 // Front-right thruster direction
MOT_2_DIRECTION = -1                // Front-left thruster direction  
MOT_3_DIRECTION = -1                // Rear-left thruster direction
MOT_4_DIRECTION = 1                 // Rear-right thruster direction
MOT_5_DIRECTION = 1                 // Vertical thruster 1 direction
MOT_6_DIRECTION = -1                // Vertical thruster 2 direction

// Servo output assignments for 6-thruster configuration
SERVO1_FUNCTION = 33                // Motor 1 - Front Right
SERVO2_FUNCTION = 34                // Motor 2 - Front Left  
SERVO3_FUNCTION = 35                // Motor 3 - Rear Left
SERVO4_FUNCTION = 36                // Motor 4 - Rear Right
SERVO5_FUNCTION = 37                // Motor 5 - Vertical 1
SERVO6_FUNCTION = 38                // Motor 6 - Vertical 2
```

### Scientific ROV Configuration

Specialized configuration for high-precision scientific operations requiring stable positioning and precise maneuvering capabilities.

**Enhanced Control Parameters:**
```cpp
/**
 * @brief Scientific ROV Precision Control Configuration
 * 
 * @details Optimized parameters for scientific underwater operations requiring
 *          high positioning accuracy, stable hovering, and precise maneuvering.
 *          Includes conservative control gains and enhanced stability margins.
 * 
 * Applications:
 * - Biological sampling operations
 * - Geological survey and sampling
 * - Archaeological documentation
 * - Environmental monitoring stations
 * 
 * Source: ArduSub/examples/parameters/scientific_rov.param
 */

// Position Control - High precision tuning
PSC_POSXY_P = 0.5                   // Horizontal position control P gain (reduced for stability)
PSC_POSZ_P = 1.0                    // Vertical position control P gain  
PSC_VELXY_P = 0.8                   // Horizontal velocity control P gain
PSC_VELZ_P = 5.0                    // Vertical velocity control P gain

// Attitude Control - Smooth, stable response
ATC_ANG_RLL_P = 8.0                 // Roll angle control P gain (reduced for smoothness)
ATC_ANG_PIT_P = 8.0                 // Pitch angle control P gain
ATC_ANG_YAW_P = 8.0                 // Yaw angle control P gain

// Rate Control - Conservative gains for precision
ATC_RAT_RLL_P = 0.15                // Roll rate control P gain
ATC_RAT_RLL_I = 0.15                // Roll rate control I gain
ATC_RAT_RLL_D = 0.002               // Roll rate control D gain

// Navigation - High accuracy waypoint navigation
WPNAV_SPEED = 50                    // Reduced navigation speed (cm/s) for precision
WPNAV_RADIUS = 25                   // Tight waypoint radius (cm) for accuracy
WPNAV_ACCEL = 50                    // Conservative acceleration for smooth movement

// Safety margins for scientific operations
PILOT_SPEED_UP = 25                 // Conservative ascent rate (cm/s)
PILOT_SPEED_DN = 50                 // Controlled descent rate (cm/s)
```

## Flight Mode Usage Examples

### STABILIZE Mode - Basic Manual Control

**Purpose:** Manual control with attitude stabilization, ideal for learning and manual positioning operations.

```cpp
/**
 * @brief STABILIZE Mode Usage Example
 * 
 * @details STABILIZE mode provides manual control with automatic attitude stabilization.
 *          The pilot controls desired roll, pitch, yaw angles and throttle directly.
 *          The autopilot maintains stable attitude and provides feedback control.
 * 
 * Control Inputs:
 * - Roll/Pitch: Direct angle control (±45 degrees typical)
 * - Yaw: Manual heading control with rate limiting
 * - Throttle: Direct thrust control for vertical movement
 * - Forward/Lateral: Horizontal movement control
 * 
 * Typical Use Cases:
 * - Initial pilot training and familiarization
 * - Manual positioning for close inspection work
 * - Recovery operations requiring direct control
 * - Precise maneuvering in confined spaces
 * 
 * Source: ArduSub/mode.h:180
 */

// Example parameter configuration for STABILIZE mode
ANGLE_MAX = 4500                    // Maximum lean angle (45 degrees in centidegrees)
PILOT_ACCEL_Z = 250                 // Vertical acceleration limit (cm/s²)
PILOT_SPEED_UP = 50                 // Maximum ascent rate (cm/s)
PILOT_SPEED_DN = 100                // Maximum descent rate (cm/s)

// Pilot input scaling for smooth control response
PILOT_Y_RATE = 90                   // Yaw rate limit (degrees/second)  
PILOT_Y_EXPO = 0.2                  // Yaw input exponential curve (0-1)
```

### AUTO Mode - Autonomous Mission Execution

**Purpose:** Fully autonomous waypoint navigation using pre-programmed mission sequences.

```cpp
/**
 * @brief AUTO Mode Mission Example
 * 
 * @details AUTO mode executes pre-programmed missions with full autonomous control.
 *          Missions are uploaded via ground control stations and stored in flight
 *          controller memory. Supports complex 3D waypoint navigation with various
 *          command types for specialized underwater operations.
 * 
 * Mission Command Types:
 * - MAV_CMD_NAV_WAYPOINT: 3D position targets with depth control
 * - MAV_CMD_NAV_LOITER_UNLIM: Unlimited loitering at position
 * - MAV_CMD_NAV_LOITER_TIME: Timed loitering for data collection
 * - MAV_CMD_CONDITION_DELAY: Timing control between mission items
 * - MAV_CMD_DO_SET_ROI: Region of interest for camera pointing
 * 
 * Example Mission Sequence:
 * 1. Descent to operating depth (10 meters)
 * 2. Navigate to survey start point
 * 3. Execute grid pattern survey
 * 4. Loiter for data collection (60 seconds)
 * 5. Return to launch point and surface
 * 
 * Source: ArduSub/commands_logic.cpp
 */

// Mission execution parameters
WPNAV_SPEED = 100                   // Mission navigation speed (cm/s)
WPNAV_ACCEL = 100                   // Navigation acceleration (cm/s²)
WPNAV_RADIUS = 50                   // Waypoint acceptance radius (cm)

// Mission safety parameters  
FS_GCS_ENABLE = 1                   // Ground control station failsafe enable
RTL_ALT = -100                      // Return to launch depth (-1m, negative for underwater)
RTL_SPEED = 50                      // Return to launch speed (cm/s)
```

### GUIDED Mode - External Computer Control

**Purpose:** External control via MAVLink commands from companion computers or ground control stations.

```cpp
/**
 * @brief GUIDED Mode External Control Example
 * 
 * @details GUIDED mode enables external systems to control the submarine through
 *          MAVLink position, velocity, and attitude commands. Commonly used for
 *          integration with computer vision systems, scientific equipment control,
 *          or advanced autonomous behaviors implemented on companion computers.
 * 
 * Command Types Supported:
 * - SET_POSITION_TARGET_LOCAL_NED: Position and velocity targets
 * - SET_ATTITUDE_TARGET: Direct attitude and thrust control
 * - SET_POSITION_TARGET_GLOBAL_INT: GPS-based position targets
 * - MISSION_ITEM_INT: Single waypoint guidance commands
 * 
 * Integration Examples:
 * - ROS2 navigation stack integration
 * - Computer vision-based autonomous docking
 * - Scientific equipment positioning control
 * - Real-time path planning and obstacle avoidance
 * 
 * Source: ArduSub/mode.h:184
 */

// External control responsiveness parameters
GUID_TIMEOUT = 3.0                  // Guided mode timeout (seconds)
PILOT_THR_BHV = 0                   // Throttle behavior (0=feedback from mid-stick)
PILOT_THR_FILT = 0                  // Throttle filter cutoff frequency

// Position/velocity control limits for external commands
PSC_ACCZ_P = 0.5                    // Vertical acceleration controller P gain
PSC_ACCZ_I = 1.0                    // Vertical acceleration controller I gain  
PSC_ACCZ_D = 0.0                    // Vertical acceleration controller D gain
```

## Safety Systems and Emergency Procedures

### Leak Detection System

ArduSub includes comprehensive leak detection capabilities critical for underwater vehicle safety.

```cpp
/**
 * @brief Leak Detection Configuration and Response
 * 
 * @details The leak detection system monitors up to 3 independent leak sensors
 *          and provides configurable responses including warnings, automatic surfacing,
 *          or immediate disarming depending on the severity and location of the leak.
 * 
 * Leak Detection Features:
 * - Multiple sensor support (digital and analog)
 * - Configurable detection thresholds
 * - Automatic failsafe responses
 * - Ground control station alerting
 * - Integration with emergency surface mode
 * 
 * Response Actions:
 * - LEAK_FAILSAFE_WARN: Warning only, continue operation
 * - LEAK_FAILSAFE_SURFACE: Automatic emergency surfacing
 * - LEAK_FAILSAFE_DISARM: Immediate motor shutdown
 * 
 * Source: ArduSub/Sub.h:154, ArduSub/failsafe.cpp
 */

// Leak sensor configuration
LEAK1_PIN = 27                      // Leak sensor 1 analog pin assignment
LEAK1_LOGIC = 1                     // Leak detection logic (1=normally high)
LEAK2_PIN = 25                      // Leak sensor 2 analog pin assignment  
LEAK2_LOGIC = 1                     // Leak detection logic
LEAK3_PIN = 26                      // Leak sensor 3 analog pin assignment
LEAK3_LOGIC = 1                     // Leak detection logic

// Leak detection thresholds and responses
LEAK_FAILSAFE = 2                   // Leak failsafe action (2=surface)
LEAK_WARN_TIME = 2000               // Warning message interval (milliseconds)

// Emergency surface parameters for leak response
SURFACE_DEPTH = -10                 // Target surface depth (cm, negative=above surface)
```

### Battery Failsafe System

Critical power monitoring and emergency procedures for underwater operations.

```cpp
/**
 * @brief Battery Monitoring and Failsafe Configuration
 * 
 * @details Battery failsafe system provides multi-level power monitoring with
 *          configurable responses to ensure safe vehicle recovery before power loss.
 *          Underwater operations require careful power management due to limited
 *          surface access and potential for vehicle loss.
 * 
 * Battery Monitoring Features:
 * - Voltage and current monitoring
 * - Remaining capacity estimation
 * - Multiple warning levels (low battery, critical battery)
 * - Configurable failsafe actions
 * - Integration with mission abort procedures
 * 
 * Power Management Strategy:
 * - Conservative margins for emergency surfacing
 * - Automatic mission abort at low battery
 * - Reduced power mode for extended operation
 * - Critical battery immediate surface command
 * 
 * Source: ArduSub/Sub.h:292-294
 */

// Battery monitoring configuration
BATT_MONITOR = 4                    // Battery monitor type (4=voltage and current)
BATT_VOLT_PIN = 2                   // Voltage sense pin
BATT_CURR_PIN = 3                   // Current sense pin
BATT_VOLT_MULT = 10.1               // Voltage multiplier calibration
BATT_AMP_PERVOLT = 17.0             // Current sensor scale factor

// Battery failsafe thresholds and actions
BATT_LOW_VOLT = 14.0                // Low battery voltage threshold (V)
BATT_CRT_VOLT = 13.0                // Critical battery voltage threshold (V)
BATT_LOW_MAH = 500                  // Low battery capacity threshold (mAh)
BATT_CRT_MAH = 200                  // Critical battery capacity threshold (mAh)

// Failsafe responses for power management
BATT_FS_LOW_ACT = 2                 // Low battery action (2=RTL)
BATT_FS_CRT_ACT = 3                 // Critical battery action (3=surface)
```

### Emergency Surfacing Protocol

```cpp
/**
 * @brief Emergency Surfacing System Implementation
 * 
 * @details Emergency surfacing provides immediate ascent capability for critical
 *          failure conditions including leaks, power loss, communication failure,
 *          or manual emergency activation. The system overrides normal control
 *          modes and provides maximum available upward thrust.
 * 
 * Emergency Surface Triggers:
 * - Leak detection sensor activation
 * - Critical battery voltage/capacity
 * - Pilot emergency surface command
 * - Ground control station emergency command
 * - Internal pressure/temperature limits
 * - EKF navigation failure in certain conditions
 * 
 * Surface Mode Behavior:
 * - Maximum upward thrust until surface detection
 * - Manual horizontal control maintained
 * - Automatic surface detection via pressure sensor
 * - Surface position hold once reached
 * 
 * Source: ArduSub/mode.h:186, ArduSub/mode_surface.cpp
 */

// Emergency surface configuration
SURFACE_DEPTH = -10                 // Surface target depth (cm, negative=above surface)
PILOT_SPEED_UP = 100                // Emergency ascent rate (cm/s) - increased for emergencies
FS_LEAK_ENABLE = 1                  // Enable leak detection failsafe
FS_TEMP_ENABLE = 1                  // Enable temperature failsafe
FS_PRESS_ENABLE = 1                 // Enable pressure failsafe

// Surface detection parameters
RANGEFINDER_LANDING = 1             // Enable rangefinder for surface detection
RNGFND1_TYPE = 8                    // Rangefinder type (sonar/lidar for surface detection)
RNGFND1_MIN_CM = 5                  // Minimum range (cm)
RNGFND1_MAX_CM = 500                // Maximum range (cm)
```

## Advanced Configuration Examples

### Multi-Vehicle Operations

Configuration for coordinated multi-submarine operations and fleet management.

```cpp
/**
 * @brief Multi-Vehicle Coordination Configuration
 * 
 * @details Configuration for operating multiple ArduSub vehicles in coordinated
 *          missions including collision avoidance, formation flying, and distributed
 *          survey operations. Requires careful system ID management and coordination
 *          protocols to ensure safe multi-vehicle operations.
 * 
 * Multi-Vehicle Requirements:
 * - Unique system IDs for each vehicle (1-255)
 * - Coordinated mission planning with separation zones
 * - Inter-vehicle communication protocols
 * - Distributed sensor coverage planning
 * - Emergency collision avoidance systems
 * 
 * Applications:
 * - Large area survey operations
 * - Distributed environmental monitoring
 * - Coordinated inspection missions
 * - Search and rescue operations
 * - Scientific research with multiple platforms
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.h
 */

// Vehicle identification for multi-vehicle operations
SYSID_THISMAV = 1                   // Unique system ID (1-255, must be unique per vehicle)
SYSID_MYGCS = 255                   // Ground control station system ID

// Communication configuration for fleet operations
SERIAL0_BAUD = 57600                // Primary telemetry baud rate
SERIAL0_PROTOCOL = 2                // MAVLink 2 protocol
SERIAL1_BAUD = 57600                // Secondary telemetry link
SERIAL1_PROTOCOL = 2                // MAVLink 2 protocol for redundancy

// Formation flying and collision avoidance parameters
AVOID_ENABLE = 3                    // Enable collision avoidance (3=proximity+fence)
AVOID_MARGIN = 200                  // Avoidance margin (cm)
AVOID_BEHAVE = 0                    // Avoidance behavior (0=slide around obstacles)
PRX_TYPE = 2                        // Proximity sensor type for collision avoidance
```

### Scientific Sensor Integration

Integration examples for specialized scientific sensors and equipment.

```cpp
/**
 * @brief Scientific Sensor Integration Configuration
 * 
 * @details Configuration templates for integrating specialized scientific equipment
 *          including water quality sensors, imaging systems, sampling equipment,
 *          and data logging systems. Provides standardized interfaces for common
 *          scientific instrumentation used in underwater research.
 * 
 * Supported Scientific Equipment:
 * - CTD sensors (Conductivity, Temperature, Depth)
 * - Water quality multiparameters
 * - High-resolution cameras and imaging systems
 * - Acoustic sensors and hydrophones
 * - Current meters and flow sensors
 * - Sampling equipment control systems
 * 
 * Integration Methods:
 * - Serial communication (UART/RS485)
 * - Analog sensor interfaces (ADC)
 * - Digital I/O for equipment control
 * - PWM servo control for mechanical systems
 * - CAN bus for advanced instrumentation
 * 
 * Source: ArduSub/Parameters.h
 */

// Serial port configuration for scientific equipment
SERIAL2_PROTOCOL = 5                // Serial protocol (5=GPS, can be repurposed)
SERIAL2_BAUD = 9600                 // Baud rate for scientific equipment
SERIAL3_PROTOCOL = -1               // Available for custom sensor integration
SERIAL3_BAUD = 115200               // High-speed data acquisition

// Analog sensor configuration for water quality monitoring  
RSSI_ANA_PIN = 103                  // Analog pin for custom sensor 1
BATT2_VOLT_PIN = 4                  // Repurpose battery pin for sensor input
BATT2_CURR_PIN = 5                  // Repurpose current pin for sensor input
BATT2_VOLT_MULT = 1.0              // Sensor calibration multiplier

// Relay configuration for equipment control
RELAY_PIN = 54                      // Relay 1 pin assignment
RELAY_PIN2 = 55                     // Relay 2 pin assignment  
RELAY_PIN3 = 56                     // Relay 3 pin assignment
RELAY_PIN4 = 57                     // Relay 4 pin assignment

// Camera and gimbal integration for scientific imaging
CAM_TRIGG_TYPE = 1                  // Camera trigger type (1=servo)
CAM_DURATION = 10                   // Camera trigger duration (deciseconds)
CAM_SERVO_ON = 1300                 // Camera trigger servo position (PWM)
CAM_SERVO_OFF = 1100                // Camera trigger off position (PWM)
```

## Troubleshooting and Diagnostics

### Common Configuration Issues

**Problem: Vehicle doesn't arm properly**

```cpp
/**
 * @brief Arming System Diagnostics
 * 
 * @details The ArduSub arming system performs comprehensive pre-flight checks
 *          before allowing motor arming. Common arming failures and their
 *          solutions are documented here for quick troubleshooting.
 * 
 * Common Arming Failures:
 * - Depth sensor not detected or unhealthy
 * - IMU calibration incomplete or invalid
 * - Compass calibration required
 * - GPS lock required but not available
 * - Safety switch not disengaged
 * - Parameter validation failures
 * 
 * Diagnostic Process:
 * 1. Check arming failure messages in ground control station
 * 2. Verify all required sensors are connected and healthy
 * 3. Complete calibration procedures for IMU and compass
 * 4. Validate parameter ranges and consistency
 * 5. Ensure safety switch (if equipped) is disengaged
 * 
 * Source: ArduSub/AP_Arming_Sub.cpp
 */

// Arming check configuration  
ARMING_CHECK = 1                    // Enable all arming checks (recommended)
ARMING_REQUIRE = 0                  // Required arming switch setting
ARMING_ACCTHRESH = 0.75             // Accelerometer consistency threshold (m/s²)
ARMING_VOLT_MIN = 12.0              // Minimum battery voltage for arming (V)
ARMING_VOLT2_MIN = 12.0             // Minimum battery 2 voltage for arming (V)

// Safety switch configuration (if equipped)
BRD_SAFETYENABLE = 0                // Safety switch enable (0=disabled for underwater use)
BRD_SAFETY_MASK = 0                 // Safety switch output mask
```

**Problem: Poor depth control or oscillation**

```cpp
/**
 * @brief Depth Control Tuning Guidelines
 * 
 * @details Depth control in ArduSub uses a cascaded PID controller system
 *          with position, velocity, and acceleration control loops. Poor depth
 *          control typically results from incorrect PID gains, sensor issues,
 *          or vehicle buoyancy problems.
 * 
 * Depth Control Troubleshooting:
 * - Verify pressure sensor calibration and health
 * - Check vehicle buoyancy (should be near-neutral)
 * - Validate thruster output and mixing
 * - Adjust PID gains progressively
 * - Monitor control loop performance via telemetry
 * 
 * Tuning Process:
 * 1. Start with conservative (low) gains
 * 2. Increase P gain until oscillation begins, then reduce by 50%
 * 3. Add I gain to eliminate steady-state errors
 * 4. Add D gain sparingly to reduce overshoot
 * 5. Test across full depth range and load conditions
 * 
 * Source: ArduSub/AC_AttitudeControl_Sub.cpp
 */

// Conservative starting values for depth control tuning
PSC_POSZ_P = 1.0                    // Vertical position controller P gain
PSC_VELZ_P = 5.0                    // Vertical velocity controller P gain  
PSC_VELZ_I = 0.02                   // Vertical velocity controller I gain
PSC_VELZ_D = 0.0                    // Vertical velocity controller D gain
PSC_ACCZ_P = 0.5                    // Vertical acceleration controller P gain
PSC_ACCZ_I = 1.0                    // Vertical acceleration controller I gain
PSC_ACCZ_D = 0.0                    // Vertical acceleration controller D gain

// Depth control limits and filters
PSC_VELZ_MAX = 150                  // Maximum vertical velocity (cm/s)
PSC_ACCZ_MAX = 250                  // Maximum vertical acceleration (cm/s²)
```

**Problem: Navigation drift or poor position hold**

```cpp
/**
 * @brief Navigation System Diagnostics
 * 
 * @details ArduSub navigation relies on GPS (surface) and dead reckoning (underwater)
 *          using IMU data. Navigation issues typically stem from poor sensor
 *          calibration, external disturbances, or incorrect filter parameters.
 * 
 * Navigation Troubleshooting:
 * - Verify GPS lock quality and satellite count (surface operations)
 * - Check IMU calibration quality (accelerometer and gyroscope)
 * - Validate compass calibration and interference levels
 * - Monitor EKF innovation and variance parameters
 * - Assess external disturbances (currents, tether drag)
 * 
 * Diagnostic Parameters:
 * - EKF innovation sequences indicate sensor health
 * - Position variance indicates navigation uncertainty
 * - Velocity consistency indicates IMU performance
 * - Compass variance indicates magnetic interference
 * 
 * Source: ArduSub/AP_NavEKF3.cpp
 */

// EKF navigation filter configuration
EK3_ENABLE = 1                      // Enable EKF3 navigation filter
EK3_IMU_MASK = 3                    // Use IMU 1 and 2 for navigation
EK3_GPS_TYPE = 0                    // GPS type (0=GPS, 3=no GPS)
EK3_VELNE_M_NSE = 0.5              // GPS horizontal velocity noise (m/s)
EK3_VELD_M_NSE = 0.7               // GPS vertical velocity noise (m/s)
EK3_POSNE_M_NSE = 0.5              // GPS horizontal position noise (m)
EK3_ALT_M_NSE = 3.0                // GPS altitude noise (m)

// Navigation control parameters
WPNAV_SPEED = 100                   // Horizontal navigation speed (cm/s)
WPNAV_ACCEL = 100                   // Navigation acceleration (cm/s²) 
WPNAV_JERK = 1000                   // Navigation jerk limit (cm/s³)
PSC_POSXY_P = 1.0                   // Horizontal position controller P gain
PSC_VELXY_P = 1.4                   // Horizontal velocity controller P gain
PSC_VELXY_I = 0.7                   // Horizontal velocity controller I gain
PSC_VELXY_D = 0.35                  // Horizontal velocity controller D gain
```

## Integration Examples

### ROS2 Integration

ArduSub provides native integration with ROS2 (Robot Operating System) through the DDS-XRCE protocol, enabling advanced autonomous behaviors and sensor integration.

```yaml
# ROS2 Launch Configuration Example
# File: ardusub_launch.yaml

launch:
  - group:
      - node:
          pkg: "micro_ros_agent" 
          exec: "micro_ros_agent"
          args: "serial --dev /dev/ttyACM0 -b 921600"
          name: "micro_ros_agent"
          
      - node:
          pkg: "ardupilot_sitl"
          exec: "ardupilot_sitl" 
          args: "sub --model JSON --speedup 1"
          name: "ardupilot_sitl"
          
      - node:
          pkg: "nav2_bt_navigator"
          exec: "bt_navigator"
          name: "bt_navigator"
          parameters:
            - "nav2_params.yaml"
```

### Computer Vision Integration

Example integration with OpenCV-based computer vision systems for autonomous underwater operations.

```python
#!/usr/bin/env python3
"""
ArduSub Computer Vision Integration Example

This script demonstrates integration between ArduSub and computer vision
systems for autonomous underwater navigation and object detection.

Features:
- Real-time video processing from underwater cameras
- Object detection and tracking
- Autonomous navigation commands via MAVLink
- Integration with ArduSub GUIDED mode

Requirements:
- OpenCV 4.0+
- pymavlink library
- ArduSub firmware with GUIDED mode support

Author: ArduPilot Development Team
Source: ArduSub/docs/examples/integration/vision_integration.py
"""

import cv2
import numpy as np
from pymavlink import mavutil
import time
import threading

class ArduSubVisionIntegration:
    """
    Computer vision integration class for ArduSub autonomous operations
    
    Provides real-time video processing and autonomous control integration
    for underwater vehicles using ArduSub firmware.
    """
    
    def __init__(self, connection_string='udp:127.0.0.1:14550'):
        """
        Initialize vision integration system
        
        Args:
            connection_string: MAVLink connection string for ArduSub
        """
        self.master = mavutil.mavlink_connection(connection_string)
        self.target_system = 1
        self.target_component = 1
        
        # Vision processing parameters
        self.detection_enabled = True
        self.last_detection_time = 0
        self.target_object = None
        
        # Control parameters
        self.guidance_active = False
        self.position_target = [0, 0, -5]  # NED coordinates (5m depth)
        
    def detect_objects(self, frame):
        """
        Object detection using computer vision
        
        Args:
            frame: OpenCV image frame from underwater camera
            
        Returns:
            list: Detected objects with bounding boxes and confidence scores
        """
        # Convert to HSV for underwater color filtering
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        
        # Define color range for target object (example: orange buoy)
        lower_orange = np.array([10, 100, 100])
        upper_orange = np.array([25, 255, 255])
        
        # Create mask and find contours
        mask = cv2.inRange(hsv, lower_orange, upper_orange)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        detections = []
        for contour in contours:
            if cv2.contourArea(contour) > 1000:  # Minimum area threshold
                x, y, w, h = cv2.boundingRect(contour)
                confidence = cv2.contourArea(contour) / (frame.shape[0] * frame.shape[1])
                detections.append({
                    'bbox': (x, y, w, h),
                    'confidence': confidence,
                    'center': (x + w//2, y + h//2)
                })
        
        return detections
    
    def send_position_target(self, x, y, z, vx=0, vy=0, vz=0):
        """
        Send position target to ArduSub via MAVLink
        
        Args:
            x, y, z: Position targets in NED coordinates (meters)
            vx, vy, vz: Velocity targets in NED coordinates (m/s)
        """
        self.master.mav.set_position_target_local_ned_send(
            0,  # time_boot_ms
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,  # Position and velocity targets
            x, y, z,  # Position
            vx, vy, vz,  # Velocity
            0, 0, 0,  # Acceleration (not used)
            0, 0  # Yaw, yaw_rate (not used)
        )
    
    def track_target(self, detection, frame_shape):
        """
        Track detected target and generate navigation commands
        
        Args:
            detection: Object detection with bounding box and center
            frame_shape: Camera frame dimensions (height, width)
        """
        if not detection:
            return
            
        # Calculate target offset from frame center
        frame_center_x = frame_shape[1] // 2
        frame_center_y = frame_shape[0] // 2
        
        target_x = detection['center'][0]
        target_y = detection['center'][1]
        
        # Calculate normalized error (-1 to 1)
        error_x = (target_x - frame_center_x) / frame_center_x
        error_y = (target_y - frame_center_y) / frame_center_y
        
        # Generate velocity commands (proportional control)
        velocity_gain = 0.5  # m/s per unit error
        vx = -error_y * velocity_gain  # Forward/backward (camera Y maps to vehicle X)
        vy = error_x * velocity_gain   # Left/right (camera X maps to vehicle Y)
        vz = 0  # Maintain current depth
        
        # Send velocity command to ArduSub
        current_pos = self.position_target
        self.send_position_target(
            current_pos[0], current_pos[1], current_pos[2],
            vx, vy, vz
        )
        
    def main_loop(self):
        """
        Main vision processing and control loop
        """
        # Initialize camera (adjust device index as needed)
        cap = cv2.VideoCapture(0)
        
        if not cap.isOpened():
            print("Error: Cannot open camera")
            return
            
        print("Starting ArduSub vision integration...")
        print("Press 'q' to quit, 'g' to toggle guidance")
        
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Error: Cannot read frame")
                break
                
            # Process frame for object detection
            if self.detection_enabled:
                detections = self.detect_objects(frame)
                
                # Draw detection results
                for detection in detections:
                    x, y, w, h = detection['bbox']
                    confidence = detection['confidence']
                    
                    # Draw bounding box
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.putText(frame, f'Conf: {confidence:.2f}', 
                              (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                
                # Track highest confidence detection
                if detections and self.guidance_active:
                    best_detection = max(detections, key=lambda d: d['confidence'])
                    self.track_target(best_detection, frame.shape)
                    
            # Display frame
            cv2.imshow('ArduSub Vision', frame)
            
            # Handle keyboard input
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('g'):
                self.guidance_active = not self.guidance_active
                print(f"Guidance {'enabled' if self.guidance_active else 'disabled'}")
                
        # Cleanup
        cap.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    # Create and run vision integration system
    vision_system = ArduSubVisionIntegration()
    vision_system.main_loop()
```

## Educational Resources and Tutorials

### Learning Path for ArduSub Development

**Beginner Level (0-3 months):**
1. **Hardware Fundamentals:** Understanding ROV/AUV hardware components, thruster configurations, and sensor systems
2. **ArduPilot Basics:** Installing firmware, using ground control stations, basic parameter configuration
3. **Pool Testing:** Safe testing procedures, basic flight modes, manual control proficiency
4. **Parameter Tuning:** Understanding PID control, basic tuning procedures, safety margins

**Intermediate Level (3-6 months):**
1. **Mission Planning:** Creating autonomous missions, waypoint navigation, survey patterns
2. **Advanced Modes:** AUTO, GUIDED, and specialized underwater modes
3. **Sensor Integration:** Adding scientific sensors, camera systems, advanced navigation sensors
4. **Custom Scripting:** Basic Lua scripting for custom behaviors, parameter automation

**Advanced Level (6+ months):**
1. **System Integration:** ROS2 integration, computer vision systems, multi-vehicle operations
2. **Custom Development:** C++ development within ArduPilot framework, custom flight modes
3. **Safety Systems:** Advanced failsafe design, risk assessment, operational procedures
4. **Scientific Applications:** Specialized sensor integration, data collection systems, research operations

### Recommended Testing Progression

```mermaid
graph TB
    A[Desktop Simulation] --> B[SITL Testing]
    B --> C[Bench Testing]
    C --> D[Pool Testing]
    D --> E[Shallow Water]
    E --> F[Open Water]
    
    subgraph "Safety Validation"
        D --> D1[Emergency Procedures]
        D --> D2[Failsafe Testing]
        D --> D3[Control Validation]
    end
    
    subgraph "Performance Validation"
        E --> E1[Navigation Accuracy]
        E --> E2[Mission Execution]
        E --> E3[Environmental Testing]
    end
    
    subgraph "Operational Deployment"
        F --> F1[Mission Operations]
        F --> F2[Data Collection]
        F --> F3[Maintenance Procedures]
    end
```

## Contributing to ArduSub Examples

### How to Contribute

We welcome contributions to the ArduSub examples collection! Whether you have:
- New parameter configurations for specific ROV types
- Mission planning templates for common operations
- Integration examples with scientific equipment
- Safety procedures and best practices
- Educational tutorials and documentation

### Contribution Guidelines

1. **Documentation Standards:** Follow the established Doxygen-style documentation format
2. **Safety First:** All examples must include appropriate safety warnings and procedures
3. **Testing Required:** Examples should be tested in controlled environments
4. **Parameter Validation:** Ensure all parameters are within safe operational ranges
5. **Cross-Platform Compatibility:** Examples should work across different hardware platforms

### Submission Process

1. Fork the ArduPilot repository
2. Create examples in the appropriate subdirectory
3. Include comprehensive documentation and safety warnings
4. Test examples in simulation and controlled environments
5. Submit pull request with detailed description

## Support and Community Resources

### Getting Help

- **ArduPilot Forum:** [discuss.ardupilot.org](https://discuss.ardupilot.org) - Primary community support
- **ArduSub Wiki:** [ardupilot.org/sub](https://ardupilot.org/sub) - Comprehensive documentation
- **GitHub Issues:** Report bugs and request features
- **Discord Community:** Real-time chat and support

### Professional Support

- **ArduPilot Partners:** Professional development and integration services
- **Training Courses:** Hands-on training for commercial operations
- **Consulting Services:** Custom development and system integration

---

**⚠️ IMPORTANT SAFETY NOTICE**

Underwater vehicle operations carry inherent risks including equipment loss, environmental damage, and potential safety hazards. Always:

- Test in controlled environments before open water deployment
- Maintain emergency recovery procedures and equipment
- Follow local regulations and safety requirements
- Never operate beyond your skill and experience level
- Ensure adequate backup communication and recovery methods
- Consider environmental impact and wildlife protection

**ArduSub is provided as open-source software without warranty. Users assume all responsibility for safe operation and compliance with applicable regulations.**

---

*This documentation is part of the ArduPilot open-source project. For the latest updates and additional resources, visit [ardupilot.org](https://ardupilot.org).*