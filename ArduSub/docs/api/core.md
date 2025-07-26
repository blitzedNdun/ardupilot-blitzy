# ArduSub Core API Documentation

## Overview

The ArduSub core API provides comprehensive control interfaces for autonomous underwater vehicles. This documentation covers the core `Sub` class and fundamental ArduSub interfaces, including vehicle lifecycle management, initialization sequences, main loop execution, and integration with the AP_Vehicle base class.

ArduSub represents a complete autonomous underwater vehicle control system, implementing advanced 6-DOF (six degrees of freedom) control algorithms optimized for underwater operations. The system provides stabilized flight modes, position control, and autonomous mission execution capabilities for ROV (Remotely Operated Vehicle) and AUV (Autonomous Underwater Vehicle) applications.

## Architecture Overview

```mermaid
graph TB
    subgraph "ArduSub Core Architecture"
        subgraph "Application Layer"
            A1[Sub Class]
            A2[Flight Modes]
            A3[Mission Planning]
        end
        
        subgraph "Control Layer"
            B1[AC_AttitudeControl_Sub]
            B2[AC_PosControl]
            B3[AP_Motors6DOF]
        end
        
        subgraph "Navigation Layer"
            C1[AP_InertialNav]
            C2[AP_AHRS]
            C3[AC_WPNav]
        end
        
        subgraph "Hardware Abstraction"
            D1[AP_HAL]
            D2[Sensor Drivers]
            D3[Motor Controllers]
        end
    end
    
    A1 --> B1
    A1 --> B2
    A1 --> B3
    B1 --> C1
    B2 --> C2
    B3 --> C3
    C1 --> D1
    C2 --> D2
    C3 --> D3
```

## Core Sub Class

### Class Declaration

**Source:** [ArduSub/Sub.h:103-662](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Main Sub vehicle class providing complete underwater vehicle control
 * 
 * @details The Sub class extends AP_Vehicle to provide specialized underwater vehicle
 *          control capabilities including 6-DOF attitude control, depth management,
 *          leak detection, and underwater-specific failsafe mechanisms. This class
 *          serves as the central orchestrator for all submarine operations.
 * 
 * Key Features:
 * - 6-DOF control (surge, sway, heave, roll, pitch, yaw)
 * - Depth sensor integration with water pressure measurement
 * - Leak detection and response systems
 * - Underwater-specific flight modes (Manual, Stabilize, AltHold, Poshold, Auto)
 * - Surface/bottom detection algorithms
 * - Thruster mixing and control for multi-rotor underwater configurations
 * 
 * @note This class implements the Singleton pattern - only one instance should exist
 * @warning Critical safety systems including leak detection and depth control require
 *          proper sensor calibration and failsafe configuration
 * 
 * Source: ArduSub/Sub.h:103-662
 */
class Sub : public AP_Vehicle
```

### Constructor

**Source:** [ArduSub/Sub.cpp:27-54](source_file:ArduSub/Sub.cpp)

```cpp
/**
 * @brief Sub class constructor initializing all vehicle subsystems
 * 
 * @details Constructs the Sub vehicle instance with proper initialization of all
 *          control algorithms, navigation systems, and hardware interfaces. The
 *          constructor establishes the complete control stack from low-level motor
 *          mixing through high-level navigation and mission planning.
 * 
 * Initialization Chain:
 * 1. Motor control system (AP_Motors6DOF) at main loop rate
 * 2. Attitude and position control systems
 * 3. Waypoint navigation and guidance
 * 4. Parameter management and storage
 * 5. Flight mode initialization
 * 
 * @note Sets failsafe.pilot_input = true for safety during initialization
 * @warning Enforces singleton pattern - panics if multiple instances created
 * 
 * Source: ArduSub/Sub.cpp:27-54
 */
Sub::Sub()
    :
#if AP_SUB_RC_ENABLED
      flight_modes(&g.flight_mode1),
#else
      control_mode(Mode::Number::MANUAL),
#endif
      motors(MAIN_LOOP_RATE),                    // Initialize 6DOF motor control
      auto_yaw_mode(AUTO_YAW_LOOK_AT_NEXT_WP),  // Default autonomous yaw behavior
      inertial_nav(ahrs),                       // Inertial navigation system
      ahrs_view(ahrs, ROTATION_NONE),           // AHRS interface
      attitude_control(ahrs_view, aparm, motors), // Attitude control system
      pos_control(ahrs_view, motors, attitude_control), // Position control
      wp_nav(ahrs_view, pos_control, attitude_control), // Waypoint navigation
      loiter_nav(ahrs_view, pos_control, attitude_control), // Loiter control
      circle_nav(ahrs_view, pos_control),       // Circle navigation
      param_loader(var_info),                   // Parameter system
      flightmode(&mode_manual),                 // Default flight mode
      auto_mode(Auto_WP),                       // Auto mode configuration
      guided_mode(Guided_WP)                    // Guided mode configuration
```

## Vehicle Lifecycle Management

### System Initialization

**Source:** [ArduSub/system.cpp:15-166](source_file:ArduSub/system.cpp)

```cpp
/**
 * @brief Complete ArduSub system initialization sequence
 * 
 * @details Performs comprehensive initialization of all vehicle subsystems including
 *          sensors, communication, navigation, and safety systems. This method is
 *          called during vehicle startup and establishes all required functionality
 *          for safe underwater operation.
 * 
 * Initialization Sequence:
 * 1. Notification and battery monitoring systems
 * 2. Barometer and pressure sensor configuration
 * 3. Communication system setup (GCS, telemetry)
 * 4. Radio control and joystick initialization
 * 5. Navigation sensors (GPS, compass, optical flow)
 * 6. Camera mount and payload systems
 * 7. Depth sensor detection and configuration
 * 8. Leak detection system initialization
 * 9. Mission planning and logging systems
 * 10. INS ground startup and calibration
 * 
 * @note Sets ap.initialised = true when complete
 * @warning Depth sensor detection is critical for underwater operations
 * 
 * Safety Features:
 * - Automatic depth sensor detection and configuration
 * - Leak detector initialization with failsafe integration
 * - Failsafe timer registration for main loop monitoring
 * - CPU failsafe enablement for system monitoring
 * 
 * Source: ArduSub/system.cpp:15-166
 */
void Sub::init_ardupilot() override
```

### INS Ground Startup

**Source:** [ArduSub/system.cpp:172-184](source_file:ArduSub/system.cpp)

```cpp
/**
 * @brief Initialize and calibrate Inertial Navigation System for underwater operation
 * 
 * @details Performs ground-based calibration and initialization of the inertial
 *          measurement system. Configures AHRS for submarine vehicle class with
 *          appropriate noise characteristics and flight parameters.
 * 
 * Calibration Process:
 * 1. AHRS initialization with submarine vehicle class
 * 2. Forward flight disabled for omnidirectional control
 * 3. Gyroscope warming and offset calibration
 * 4. AHRS reset with calibrated bias values
 * 
 * @note Vehicle class set to AP_AHRS::VehicleClass::SUBMARINE
 * @warning Gyro calibration requires vehicle to be stationary
 * 
 * Source: ArduSub/system.cpp:172-184
 */
void Sub::startup_INS_ground()
```

## Main Loop Execution

### Scheduler Task Configuration

**Source:** [ArduSub/Sub.cpp:84-150](source_file:ArduSub/Sub.cpp)

The ArduSub scheduler implements a priority-based task execution system optimized for real-time underwater vehicle control:

```cpp
/**
 * @brief Real-time scheduler task table for Sub vehicle operations
 * 
 * @details Defines the complete task scheduling configuration for ArduSub, implementing
 *          a multi-rate control system with priority-based execution. Tasks are ordered
 *          by priority with critical control functions receiving highest priority.
 * 
 * Task Priority Levels:
 * - FAST_TASK: Critical control loops (typically 400-800Hz)
 * - High Priority (3-15): Navigation and sensor processing
 * - Medium Priority (18-48): Communication and auxiliary systems
 * - Low Priority (51-76): Logging and diagnostics
 * 
 * Critical Fast Tasks:
 * - INS update: Inertial sensor data acquisition
 * - Rate controller: Low-level attitude stabilization
 * - Motor output: Thruster command generation
 * - AHRS update: Attitude and heading estimation
 * - Flight mode update: High-level control logic
 * 
 * @note All tasks ordered by priority for deterministic execution
 * @warning Modifying task priorities can affect vehicle stability
 * 
 * Source: ArduSub/Sub.cpp:84-150
 */
const AP_Scheduler::Task Sub::scheduler_tasks[]
```

### Key Control Loop Methods

```cpp
/**
 * @brief Execute high-frequency rate control algorithms
 * 
 * @details Runs the innermost control loop responsible for attitude stabilization
 *          and angular rate control. This function executes at the highest priority
 *          and frequency to ensure stable vehicle response to disturbances.
 * 
 * @note Executes as FAST_TASK at main loop rate (typically 400Hz)
 * @warning Critical for vehicle stability - must maintain consistent timing
 * 
 * Source: ArduSub/Sub.h:406
 */
void run_rate_controller();

/**
 * @brief Generate and output motor commands to thrusters
 * 
 * @details Converts control system outputs to individual thruster commands through
 *          the 6DOF motor mixing matrix. Handles thruster failure detection and
 *          compensation algorithms.
 * 
 * @note Executes as FAST_TASK immediately after rate controller
 * @warning Motor output timing is critical for control system stability
 * 
 * Source: ArduSub/Sub.h:492
 */
void motors_output();

/**
 * @brief Update current flight mode control algorithms
 * 
 * @details Executes the currently active flight mode's control logic, handling
 *          pilot inputs, autonomous navigation commands, and mode-specific
 *          control behaviors.
 * 
 * @note Executes as FAST_TASK for responsive mode switching
 * @warning Mode transitions must maintain vehicle stability
 * 
 * Source: ArduSub/Sub.h:485
 */
void update_flight_mode();
```

## Safety-Critical Systems

### Failsafe Architecture

**Source:** [ArduSub/Sub.h:226-264](source_file:ArduSub/Sub.h)

ArduSub implements a comprehensive multi-layer failsafe system designed specifically for underwater vehicle operations:

```cpp
/**
 * @brief Comprehensive failsafe state monitoring structure
 * 
 * @details Monitors all critical vehicle systems and tracks failsafe conditions
 *          that could compromise vehicle safety. Each failsafe condition triggers
 *          appropriate recovery actions based on the severity and operational context.
 * 
 * Critical Failsafe Conditions:
 * - pilot_input: Loss of manual control inputs (joystick/RC)
 * - gcs: Ground control station communication loss
 * - ekf: Extended Kalman Filter navigation failure
 * - terrain: Terrain database access failure
 * - leak: Water intrusion detection
 * - internal_pressure: Pressure hull breach indication
 * - internal_temperature: Thermal protection activation
 * - crash: Vehicle collision or impact detection
 * - sensor_health: Critical sensor failure (e.g., depth sensor)
 * 
 * @note Battery failsafe handled separately through AP_BattMonitor
 * @warning Any active failsafe condition affects vehicle operation
 * 
 * Source: ArduSub/Sub.h:226-264
 */
struct {
    uint32_t last_leak_warn_ms;           // Leak warning message timing
    uint32_t last_gcs_warn_ms;            // GCS communication warning timing
    uint32_t last_pilot_input_ms;         // Last manual control input timestamp
    uint32_t terrain_first_failure_ms;    // Terrain data failure start time
    uint32_t terrain_last_failure_ms;     // Most recent terrain failure
    uint32_t last_crash_warn_ms;          // Crash detection warning timing
    uint32_t last_ekf_warn_ms;            // EKF failure warning timing
    
    // Failsafe status flags
    uint8_t pilot_input          : 1;     // Manual control failsafe active
    uint8_t gcs                  : 1;     // Ground station failsafe active
    uint8_t ekf                  : 1;     // Navigation failsafe active
    uint8_t terrain              : 1;     // Terrain data failsafe active
    uint8_t leak                 : 1;     // Leak detection failsafe active
    uint8_t internal_pressure    : 1;     // Pressure failsafe active
    uint8_t internal_temperature : 1;     // Temperature failsafe active
    uint8_t crash                : 1;     // Crash detection failsafe active
    uint8_t sensor_health        : 1;     // Sensor health failsafe active
} failsafe;
```

### Failsafe Detection Methods

```cpp
/**
 * @brief Comprehensive failsafe condition detection
 * 
 * @details Evaluates all monitored failsafe conditions to determine if any
 *          safety-critical system requires immediate attention. Used by the
 *          main loop to trigger appropriate recovery actions.
 * 
 * @return true if any failsafe condition is active
 * 
 * Monitored Conditions:
 * - Manual control input loss
 * - Battery voltage/capacity critical levels
 * - Ground control station communication loss
 * - Navigation system failure (EKF)
 * - Terrain database access failure
 * - Water leak detection
 * - Internal pressure/temperature limits
 * - Vehicle crash detection
 * - Critical sensor health degradation
 * 
 * @note Battery failsafe checked through battery.has_failsafed()
 * @warning Return value of true indicates immediate safety concern
 * 
 * Source: ArduSub/Sub.h:251-264
 */
bool any_failsafe_triggered() const;

/**
 * @brief Main loop failsafe monitoring and response coordination
 * 
 * @details Central failsafe coordinator that evaluates all safety conditions
 *          and initiates appropriate recovery actions. Called from the main
 *          scheduler to ensure continuous safety monitoring.
 * 
 * @note Executes comprehensive safety system evaluation
 * @warning Critical for vehicle safety - must execute regularly
 * 
 * Source: ArduSub/Sub.h:641
 */
void mainloop_failsafe_check();
```

### Leak Detection System

**Source:** [ArduSub/Sub.h:154](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Water intrusion detection and response system
 * 
 * @details Provides continuous monitoring for water intrusion into the vehicle's
 *          pressure hull. Critical safety system for underwater operations that
 *          can trigger emergency surface procedures.
 * 
 * Detection Features:
 * - Multiple leak sensor support
 * - Configurable detection thresholds
 * - Integration with failsafe system
 * - Emergency surface response capability
 * 
 * @note Integrated with failsafe system for automatic response
 * @warning Leak detection failure can result in vehicle loss
 * 
 * Source: ArduSub/Sub.h:154
 */
AP_LeakDetector leak_detector;

/**
 * @brief Execute leak detection failsafe response
 * 
 * @details Monitors leak detector status and initiates appropriate emergency
 *          response when water intrusion is detected. Response actions are
 *          configurable based on operational requirements.
 * 
 * @note Typically triggers emergency surface procedure
 * @warning Critical safety function for underwater operations
 * 
 * Source: ArduSub/Sub.h:568
 */
void failsafe_leak_check();
```

## Underwater-Specific Features

### Depth Control System

**Source:** [ArduSub/Sub.h:156-166](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Rangefinder-based depth control state management
 * 
 * @details Manages rangefinder-based depth sensing for precise bottom-following
 *          and altitude control operations. Provides tilt-compensated altitude
 *          measurements and terrain-relative positioning capabilities.
 * 
 * State Information:
 * - enabled: System active and operational
 * - alt_healthy: Altitude data reliability flag
 * - alt: Tilt-compensated altitude measurement
 * - min/max: Operational range limits
 * - last_healthy_ms: Health status timestamp
 * - inertial_alt_cm: Reference altitude for terrain mapping
 * - rangefinder_terrain_offset_cm: Terrain height offset
 * - alt_filt: Low-pass filtered altitude data
 * 
 * @note Provides terrain-relative altitude control capability
 * @warning Requires rangefinder calibration for accurate operation
 * 
 * Source: ArduSub/Sub.h:156-166
 */
struct {
    bool enabled;                           // Depth control system enabled
    bool alt_healthy;                       // Altitude data health status
    float alt;                             // Tilt-compensated altitude (m)
    float min;                             // Minimum reliable range (m)
    float max;                             // Maximum reliable range (m)
    uint32_t last_healthy_ms;              // Last healthy measurement time
    float inertial_alt_cm;                 // Inertial altitude reference
    float rangefinder_terrain_offset_cm;    // Terrain height offset
    LowPassFilterFloat alt_filt;           // Altitude filtering
} rangefinder_state;
```

### Surface and Bottom Detection

**Source:** [ArduSub/Sub.h:489-491](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Surface and bottom contact detection algorithm
 * 
 * @details Monitors vehicle state to detect contact with water surface or
 *          seafloor. Used for automatic mode transitions and safety monitoring
 *          during autonomous operations.
 * 
 * Detection Methods:
 * - Pressure sensor analysis for surface detection
 * - Rangefinder integration for bottom proximity
 * - Motor current analysis for contact detection
 * - Vehicle dynamics monitoring for impact detection
 * 
 * @note Updates ap.at_surface and ap.at_bottom status flags
 * @warning Critical for automatic mission execution safety
 * 
 * Source: ArduSub/Sub.h:489
 */
void update_surface_and_bottom_detector();

/**
 * @brief Set vehicle surface contact state
 * 
 * @details Updates the vehicle's surface contact status and triggers appropriate
 *          system responses. Used by detection algorithms and manual overrides.
 * 
 * @param at_surface true if vehicle is at water surface
 * 
 * @note Affects flight mode behavior and failsafe responses
 * @warning Surface state affects thruster control and buoyancy management
 * 
 * Source: ArduSub/Sub.h:490
 */
void set_surfaced(bool at_surface);

/**
 * @brief Set vehicle seafloor contact state
 * 
 * @details Updates the vehicle's bottom contact status and triggers appropriate
 *          system responses. Used by detection algorithms and landing procedures.
 * 
 * @param at_bottom true if vehicle is in contact with seafloor
 * 
 * @note Affects navigation algorithms and safety systems
 * @warning Bottom contact state affects collision avoidance and landing procedures
 * 
 * Source: ArduSub/Sub.h:491
 */
void set_bottomed(bool at_bottom);
```

## Motor and Control Systems

### 6DOF Motor Control

**Source:** [ArduSub/Sub.h:275](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Six degrees of freedom motor control system
 * 
 * @details Provides complete 6DOF control capability for underwater vehicles with
 *          support for arbitrary thruster configurations. Handles motor mixing,
 *          failure detection, and thrust vectoring for complex vehicle geometries.
 * 
 * Capabilities:
 * - Surge, sway, heave, roll, pitch, yaw control
 * - Arbitrary thruster configuration support
 * - Individual motor failure detection and compensation
 * - Thrust limiting and deadband management
 * - Motor test and calibration procedures
 * 
 * @note Configured through MOT_* parameters
 * @warning Proper motor configuration critical for vehicle control
 * 
 * Source: ArduSub/Sub.h:275
 */
AP_Motors6DOF motors;
```

### Attitude and Position Control

**Source:** [ArduSub/Sub.h:354-360](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Specialized submarine attitude control system
 * 
 * @details Implements attitude control algorithms optimized for underwater vehicle
 *          dynamics. Provides stable attitude control in all orientations with
 *          specialized handling for underwater physics.
 * 
 * Features:
 * - Full 360-degree attitude control
 * - Underwater dynamics compensation
 * - Thruster mixing integration
 * - Angular rate limiting and smoothing
 * 
 * @note Derived from AC_AttitudeControl with submarine-specific modifications
 * @warning Attitude control parameters require careful tuning for stability
 * 
 * Source: ArduSub/Sub.h:354
 */
AC_AttitudeControl_Sub attitude_control;

/**
 * @brief Position control system for autonomous navigation
 * 
 * @details Provides high-level position control for autonomous navigation and
 *          station-keeping operations. Integrates with attitude control to
 *          provide smooth trajectory following and waypoint navigation.
 * 
 * Capabilities:
 * - 3D position hold and navigation
 * - Velocity control and limiting
 * - Acceleration feedforward compensation
 * - Jerk limiting for smooth motion
 * 
 * @note Requires position feedback from navigation system
 * @warning Position control accuracy depends on navigation sensor quality
 * 
 * Source: ArduSub/Sub.h:356
 */
AC_PosControl pos_control;
```

## Navigation Systems

### Waypoint Navigation

**Source:** [ArduSub/Sub.h:358-360](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Autonomous waypoint navigation system
 * 
 * @details Provides autonomous navigation capability for mission execution and
 *          guided flight operations. Handles 3D waypoint following with
 *          configurable arrival criteria and path planning.
 * 
 * Navigation Features:
 * - 3D waypoint navigation with altitude control
 * - Configurable waypoint radius and arrival criteria
 * - Speed control and trajectory optimization
 * - Integration with position control system
 * 
 * @note Used by Auto and Guided flight modes
 * @warning Requires accurate position estimation for safe operation
 * 
 * Source: ArduSub/Sub.h:358
 */
AC_WPNav wp_nav;

/**
 * @brief Loiter control for station-keeping operations
 * 
 * @details Implements station-keeping and position hold capabilities for
 *          underwater operations. Provides stable hovering with configurable
 *          position tolerance and drift compensation.
 * 
 * @note Essential for underwater inspection and intervention tasks
 * @warning Loiter performance depends on current conditions and thruster configuration
 * 
 * Source: ArduSub/Sub.h:359
 */
AC_Loiter loiter_nav;

/**
 * @brief Circle navigation for survey and patrol operations
 * 
 * @details Provides autonomous circular flight patterns for area surveillance,
 *          survey operations, and object inspection. Supports configurable
 *          radius and direction control.
 * 
 * @note Useful for underwater structure inspection and area mapping
 * @warning Circle navigation requires adequate clearance from obstacles
 * 
 * Source: ArduSub/Sub.h:360
 */
AC_Circle circle_nav;
```

## Vehicle State Information

### Status Flags

**Source:** [ArduSub/Sub.h:200-214](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Vehicle operational status flags
 * 
 * @details Comprehensive status flag structure tracking all critical vehicle
 *          states and operational conditions. Used throughout the system for
 *          decision making and safety monitoring.
 * 
 * Status Flags:
 * - pre_arm_check: All pre-flight safety checks completed
 * - logging_started: Data logging system active
 * - compass_mot: Compass motor calibration in progress
 * - motor_test: Motor test procedure active
 * - initialised: Vehicle initialization complete
 * - gps_base_pos_set: RTK GPS base position established
 * - at_bottom: Vehicle in contact with seafloor
 * - at_surface: Vehicle at water surface
 * - depth_sensor_present: Underwater depth sensor detected
 * 
 * @note Critical for system state awareness and safety monitoring
 * @warning Status flags affect vehicle behavior and safety systems
 * 
 * Source: ArduSub/Sub.h:200-214
 */
union {
    struct {
        uint8_t pre_arm_check       : 1;    // Pre-flight checks complete
        uint8_t logging_started     : 1;    // Logging system active
        uint8_t compass_mot         : 1;    // Compass calibration active
        uint8_t motor_test          : 1;    // Motor test in progress
        uint8_t initialised         : 1;    // System initialization complete
        uint8_t gps_base_pos_set    : 1;    // RTK base position set
        uint8_t at_bottom           : 1;    // Bottom contact detected
        uint8_t at_surface          : 1;    // Surface contact detected
        uint8_t depth_sensor_present: 1;    // Depth sensor available
        uint8_t unused1             : 1;    // Reserved for future use
    };
    uint32_t value;                         // Combined flag value
} ap;
```

## Parameter Documentation

### Core Vehicle Parameters

ArduSub utilizes the AP_Param system for persistent parameter storage and management. Key parameter groups include:

```cpp
/**
 * @brief Core vehicle parameter configuration
 * 
 * @details Primary parameter group containing essential vehicle configuration
 *          settings for ArduSub operation. Parameters persist across power cycles
 *          and are accessible through ground control stations.
 * 
 * Critical Parameters:
 * - Flight mode assignments (FLTMODE1-6)
 * - Throttle and control channel assignments
 * - Failsafe thresholds and responses
 * - Logging configuration (LOG_BITMASK)
 * - Vehicle-specific tuning parameters
 * 
 * @note Parameters validated on startup and during operation
 * @warning Invalid parameters can affect vehicle safety and performance
 * 
 * Source: ArduSub/Sub.h:137
 */
Parameters g;

/**
 * @brief Extended parameter group for advanced features
 * 
 * @details Secondary parameter group containing advanced configuration options
 *          and newer features. Provides extensibility for future parameter
 *          additions without breaking existing configurations.
 * 
 * @note Used for features added after initial parameter schema design
 * @warning Advanced parameters require careful configuration
 * 
 * Source: ArduSub/Sub.h:138
 */
ParametersG2 g2;
```

## Integration with AP_Vehicle Base Class

### Vehicle Class Integration

**Source:** [ArduSub/Sub.h:103](source_file:ArduSub/Sub.h)

The Sub class extends AP_Vehicle to provide submarine-specific functionality while maintaining compatibility with the common ArduPilot framework:

```cpp
/**
 * @brief AP_Vehicle base class integration
 * 
 * @details Sub class inherits from AP_Vehicle to leverage common ArduPilot
 *          infrastructure while providing submarine-specific implementations
 *          of virtual methods and specialized underwater vehicle capabilities.
 * 
 * Key Inherited Functionality:
 * - Common parameter system integration
 * - Scheduler task management framework  
 * - Logging system integration
 * - GCS communication protocols
 * - Failsafe coordination mechanisms
 * - Hardware abstraction layer access
 * 
 * Submarine-Specific Overrides:
 * - init_ardupilot(): Underwater-specific initialization
 * - should_zero_rc_outputs_on_reboot(): Safety output behavior
 * - get_mode(): Current flight mode reporting
 * - set_mode(): Mode change validation and execution
 * 
 * @note Maintains compatibility with common ArduPilot tools and interfaces
 * @warning Override implementations must maintain base class contracts
 * 
 * Source: ArduSub/Sub.h:103
 */
class Sub : public AP_Vehicle
```

### Virtual Method Implementations

```cpp
/**
 * @brief Zero RC outputs on system reboot for safety
 * 
 * @details Override of AP_Vehicle method specifying that radio control outputs
 *          should be zeroed when the system reboots. Critical safety feature
 *          for underwater vehicles to prevent uncontrolled thruster operation.
 * 
 * @return true indicating outputs should be zeroed on reboot
 * 
 * @note Prevents thruster activation during system restart
 * @warning Essential safety feature for underwater vehicle operations
 * 
 * Source: ArduSub/Sub.h:129
 */
bool should_zero_rc_outputs_on_reboot() const override { return true; }

/**
 * @brief Load vehicle-specific parameter defaults and configuration
 * 
 * @details Implements AP_Vehicle virtual method to load submarine-specific
 *          parameter defaults and perform vehicle-specific parameter validation
 *          and migration procedures.
 * 
 * @note Called during system initialization
 * @warning Parameter loading failure can affect vehicle operation
 * 
 * Source: ArduSub/Sub.h:444
 */
void load_parameters(void) override;

/**
 * @brief Set vehicle flight mode with validation
 * 
 * @details Implements AP_Vehicle virtual method for flight mode changes with
 *          submarine-specific validation and transition handling.
 * 
 * @param new_mode Requested flight mode number
 * @param reason Reason for mode change request
 * @return true if mode change successful
 * 
 * @note Provides standardized mode change interface for GCS integration
 * @warning Mode changes must pass safety validation checks
 * 
 * Source: ArduSub/Sub.h:483
 */
bool set_mode(const uint8_t new_mode, const ModeReason reason) override;

/**
 * @brief Get current vehicle flight mode
 * 
 * @details Returns the currently active flight mode number for status reporting
 *          and GCS integration. Implements AP_Vehicle virtual method.
 * 
 * @return Current flight mode number
 * 
 * @note Used by telemetry and logging systems
 * 
 * Source: ArduSub/Sub.h:484
 */
uint8_t get_mode() const override { return (uint8_t)control_mode; }
```

## Mission and Autonomous Operation

### Mission System Integration

**Source:** [ArduSub/Sub.h:172-176](source_file:ArduSub/Sub.h)

```cpp
/**
 * @brief Mission planning and execution system
 * 
 * @details Provides autonomous mission capability with support for complex
 *          underwater operations including waypoint navigation, timed operations,
 *          and conditional command execution.
 * 
 * Mission Capabilities:
 * - Waypoint navigation with depth control
 * - Timed loiter operations  
 * - Conditional command execution
 * - Return-to-launch functionality
 * - Surface and dive operations
 * 
 * Callback Integration:
 * - start_command: Mission command initiation
 * - verify_command_callback: Command completion verification
 * - exit_mission: Mission completion handling
 * 
 * @note Integrates with navigation and control systems for autonomous operation
 * @warning Mission execution requires position estimation and failsafe monitoring
 * 
 * Source: ArduSub/Sub.h:172-176
 */
AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&Sub::start_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&Sub::verify_command_callback, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&Sub::exit_mission, void)};
```

## Conclusion

The ArduSub Core API provides a comprehensive framework for autonomous underwater vehicle control, integrating advanced control algorithms, safety systems, and mission planning capabilities. The system's modular architecture enables flexible configuration for diverse underwater applications while maintaining robust safety and reliability standards.

Key features include:
- Complete 6DOF control authority for complex underwater maneuvers
- Comprehensive failsafe systems optimized for underwater operations
- Advanced sensor integration including leak detection and depth sensing
- Mission planning and autonomous operation capabilities
- Integration with the broader ArduPilot ecosystem for tools and ground station compatibility

The API is designed for both remotely operated vehicle (ROV) and autonomous underwater vehicle (AUV) applications, providing the flexibility and reliability required for professional underwater operations.

## Version Information

**ArduSub Version:** 4.7.0-dev  
**Source:** [ArduSub/version.h:9-17](source_file:ArduSub/version.h)

## References

- **Primary Implementation:** [ArduSub/Sub.h](source_file:ArduSub/Sub.h) - Main class definition and interface declarations
- **Constructor Implementation:** [ArduSub/Sub.cpp](source_file:ArduSub/Sub.cpp) - Vehicle initialization and task scheduling
- **System Initialization:** [ArduSub/system.cpp](source_file:ArduSub/system.cpp) - Startup procedures and sensor configuration
- **Version Information:** [ArduSub/version.h](source_file:ArduSub/version.h) - Firmware version definitions
- **ArduPilot Documentation:** https://ardupilot.org/sub/ - Complete ArduSub user documentation
- **Developer Documentation:** https://ardupilot.org/dev/ - ArduPilot development resources