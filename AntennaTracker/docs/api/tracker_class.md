# Tracker Class API Documentation

## Overview

The `Tracker` class serves as the main application controller for the AntennaTracker system, providing comprehensive antenna tracking capabilities for autonomous vehicles. This class inherits from `AP_Vehicle` and implements the core functionality for automatically pointing antennas at moving targets using various sensor inputs and control algorithms.

**Source: AntennaTracker/Tracker.h, AntennaTracker/Tracker.cpp**

The Tracker class coordinates between multiple subsystems including:
- Real-time servo control for pitch and yaw axes
- Multiple operational modes (Auto, Manual, Scan, Guided, etc.)
- Sensor fusion from GPS, compass, barometer, and IMU
- MAVLink communication for target tracking and telemetry
- Safety systems including arming/disarming and failsafe management
- Parameter system integration for configuration management

## Class Declaration

```cpp
class Tracker : public AP_Vehicle {
public:
    // Friend class declarations for controlled access
    friend class GCS_MAVLINK_Tracker;
    friend class GCS_Tracker;
    friend class Parameters;
    friend class ModeAuto;
    friend class ModeGuided;
    friend class Mode;

    // Public interface methods
    void arm_servos();
    void disarm_servos();

private:
    // Internal implementation details
    // (See individual method documentation below)
};
```

## Public Interface Methods

### Servo Control Interface

#### `arm_servos()` - Enable Servo Output Control

**Signature:** `void arm_servos()`

**Description:** 
Enables servo output control, allowing the tracker to move its pitch and yaw servos. This method performs safety checks and initializes servo control systems before enabling movement.

**Safety Requirements:**
- All pre-arm safety checks must pass
- Safety switch must be enabled (if configured)
- System must be in valid operational state

**Pre-conditions:**
- Tracker system must be fully initialized
- No critical system failures present
- All required sensors operational

**Post-conditions:**
- Servo outputs enabled and controllable
- Current mode's servo control becomes active
- Arming status updated in telemetry

**Side Effects:**
- Updates internal arming state variables
- Triggers servo initialization sequence
- Updates system status LEDs and indicators
- Sends arming confirmation via MAVLink

**⚠️ Safety Warning:** Once armed, servos will move according to the current flight mode. Ensure mechanical systems are clear of obstructions and servo limits are properly configured before arming.

**Usage Example:**
```cpp
// Check if safe to arm before enabling servos
if (arming.is_armed() || arming.arm(AP_Arming::Method::RUDDER)) {
    tracker.arm_servos();
    gcs().send_text(MAV_SEVERITY_INFO, "Servos armed - tracking enabled");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Pre-arm checks failed");
}
```

**Source Reference:** AntennaTracker/servos.cpp:arm_servos()

---

#### `disarm_servos()` - Disable Servo Output Control  

**Signature:** `void disarm_servos()`

**Description:**
Disables servo output control, stopping all servo movement and placing outputs in a safe state. This method immediately stops tracking operations and positions servos according to the configured disarm behavior.

**Immediate Effects:**
- All servo movement ceases immediately
- Outputs set to trim position or zero based on `SAFE_DISARM_PWM` parameter
- Tracking operations suspended
- Mode automatically transitions to safe state

**Safety Features:**
- Immediate response - no delay in disarming
- Servo positions held at safe values to prevent mechanical stress
- All tracking calculations continue but servo outputs disabled
- Can be called from any operational state

**Post-conditions:**  
- Servo outputs disabled or set to trim positions
- Arming status updated to disarmed state
- Status LEDs updated to reflect disarmed condition
- MAVLink status messages transmitted

**Configuration Impact:**
- `SAFE_DISARM_PWM = 0`: Outputs set to zero (no PWM signal)
- `SAFE_DISARM_PWM = 1`: Outputs set to trim/center positions

**⚠️ Safety Note:** Disarming is an immediate safety action. Servos will stop moving instantly regardless of current position or target tracking state.

**Usage Example:**
```cpp
// Emergency stop - immediately disable all servo movement
tracker.disarm_servos();
gcs().send_text(MAV_SEVERITY_CRITICAL, "Emergency stop - servos disarmed");

// Check disarm confirmation
if (!hal.util->get_soft_armed()) {
    gcs().send_text(MAV_SEVERITY_INFO, "Servos confirmed disarmed");
}
```

**Source Reference:** AntennaTracker/servos.cpp:disarm_servos()

## Scheduler Task Management

### `get_scheduler_tasks()` - Retrieve Task Configuration

**Signature:** `void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &task_count, uint32_t &log_bit) override`

**Description:**
Provides the main scheduler with the tracker-specific task configuration, defining the real-time execution priorities and timing requirements for all tracker subsystems.

**Parameters:**
- `tasks` (output): Reference to static task table containing scheduler configuration
- `task_count` (output): Number of tasks in the scheduler table  
- `log_bit` (output): Logging bitmask for task execution monitoring

**Task Configuration Table:**
The scheduler executes tasks at different priorities and frequencies optimized for tracking performance:

| Task Function | Rate (Hz) | Max Time (μs) | Priority | Purpose |
|---------------|-----------|---------------|----------|---------|
| `update_ahrs` | 50 | 1000 | 5 | Attitude and heading reference system updates |
| `read_radio` | 50 | 200 | 10 | RC input processing and failsafe monitoring |
| `update_tracking` | 50 | 1000 | 15 | **Core tracking calculations and servo control** |
| `update_GPS` | 10 | 4000 | 20 | GPS position updates and health monitoring |
| `update_compass` | 10 | 1500 | 25 | Compass calibration and heading updates |
| `battery.read` | 10 | 1500 | 35 | Battery monitoring and failsafe checks |
| `barometer.update` | 10 | 1500 | 40 | Barometric altitude and pressure updates |
| `gcs.update_receive` | 50 | 1700 | 45 | MAVLink message reception and processing |
| `gcs.update_send` | 50 | 3000 | 50 | MAVLink telemetry transmission |
| `ten_hz_logging_loop` | 10 | 300 | 60 | High-rate data logging to storage |
| `logger.periodic_tasks` | 50 | 300 | 65 | Log file management and maintenance |
| `ins.periodic` | 50 | 50 | 70 | Inertial sensor calibration and health |
| `one_second_loop` | 1 | 3900 | 80 | Slow periodic maintenance tasks |
| `stats_update` | 1 | 200 | 90 | Performance statistics collection |

**Task Priority Explanation:**
- **Priority 5-15**: Critical real-time tracking functions
- **Priority 20-40**: Essential sensor updates  
- **Priority 45-70**: Communication and logging
- **Priority 80-90**: Background maintenance

**Performance Requirements:**
- Total scheduler load must remain below 80% CPU utilization
- Critical tasks (priority ≤ 15) must complete within allocated time budgets
- Task jitter must remain below 1ms for smooth servo control

**⚠️ Performance Warning:** Modification of task priorities or timing may affect tracking precision and system stability. Changes should be thoroughly tested under all operational conditions.

**Source Reference:** AntennaTracker/Tracker.cpp:50-76

---

### `one_second_loop()` - Slow Periodic Maintenance

**Signature:** `void one_second_loop()`

**Description:**
Executes essential maintenance tasks at 1Hz rate, handling system initialization, health monitoring, and background operations that don't require high-frequency execution.

**Core Functions Performed:**
1. **Servo System Maintenance:**
   - Enables auxiliary servo outputs via `AP::srv().enable_aux_servos()`
   - Updates servo configuration and health status

2. **Visual Status Updates:**
   - Updates armed/disarmed status LEDs through `update_armed_disarmed()`
   - Provides visual feedback for system state

3. **Home Position Management:**
   - Automatically sets home position if not previously established
   - Uses current GPS location when valid position available
   - Critical for tracking distance and bearing calculations

4. **Flight Status Configuration:**
   - Sets "likely flying" status based on arming state for compass learning
   - Updates AP_Notify system with current flight status
   - Enables proper sensor calibration during operation

5. **PID Controller Maintenance:**
   - Updates yaw PID controller sample rate to match scheduler frequency
   - Ensures optimal control loop performance adaptation

**Error Handling:**
- Silently handles home position setting failures to prevent system disruption
- Continues operation even if auxiliary systems fail to initialize

**Performance Impact:**
- Designed for 1Hz execution with up to 3.9ms maximum execution time
- Non-critical path - failures don't affect core tracking functionality

**Source Reference:** AntennaTracker/Tracker.cpp:78-103

---

### `ten_hz_logging_loop()` - High-Rate Data Logging

**Signature:** `void ten_hz_logging_loop()`

**Description:**
Manages high-frequency data logging at 10Hz rate, recording essential system state information for post-flight analysis, performance tuning, and troubleshooting.

**Logged Data Categories:**

1. **Inertial Measurement Unit (IMU):**
   - Accelerometer and gyroscope data
   - Raw sensor readings and processed values
   - Logged when `MASK_LOG_IMU` bit set in `LOG_BITMASK` parameter

2. **Attitude Information:**
   - Roll, pitch, yaw angles and rates
   - Attitude estimation accuracy and health
   - Logged when `MASK_LOG_ATTITUDE` bit set

3. **RC Input Data:**
   - Raw PWM values from all RC channels
   - RC signal quality and failsafe status  
   - Logged when `MASK_LOG_RCIN` bit set

4. **Servo Output Data:**
   - PWM commands sent to all servo channels
   - Actual vs. commanded servo positions
   - Logged when `MASK_LOG_RCOUT` bit set

**Conditional Logging:**
Logging is controlled by the `should_log()` method which checks:
- Individual logging mask bits in `LOG_BITMASK` parameter
- Available storage space and write performance
- System performance impact considerations

**Storage Management:**
- Data written to multiple backends: SD card, DataFlash, MAVLink streaming
- Automatic file rotation and storage management
- Critical data prioritization during storage pressure

**Performance Considerations:**
- Maximum 300μs execution time budget per cycle
- Logging operations must not interfere with real-time tracking
- Adaptive logging rates based on system load

**⚠️ Storage Warning:** High-rate logging can consume significant storage space. Monitor available storage and configure logging masks appropriately for operational requirements.

**Source Reference:** AntennaTracker/Tracker.cpp:105-121

---

### `stats_update()` - Performance Statistics Collection

**Signature:** `void stats_update(void)`

**Description:**
Updates system performance statistics and operational metrics at 1Hz rate, providing data for performance monitoring and system health assessment.

**Statistics Collected:**
- **Flight Status:** Updates AP::stats() with current armed/disarmed state
- **System Performance:** CPU utilization and timing metrics
- **Operational Hours:** Total system operation time tracking
- **Error Rates:** Communication and sensor failure statistics

**Integration Points:**
- **AP::stats() System:** Global statistics collection framework
- **Performance Monitoring:** Feeds data to ground control station
- **Health Assessment:** Provides input for system health algorithms

**Data Usage:**
- Ground control station performance displays
- Preventive maintenance scheduling
- System health trend analysis
- Performance optimization guidance

**Execution Characteristics:**
- Very low computational overhead (200μs maximum)
- Non-critical functionality - failures don't affect tracking
- Designed for continuous long-term operation

**Source Reference:** AntennaTracker/Tracker.cpp:155-158

## Mode Management System

### `mode_from_mode_num()` - Mode Instance Resolution

**Signature:** `Mode *mode_from_mode_num(enum Mode::Number num)`

**Description:**
Converts numerical mode identifiers to corresponding mode object instances, providing the interface between mode selection commands and the actual mode implementation objects.

**Parameters:**
- `num`: Mode number from `Mode::Number` enumeration

**Returns:**
- Valid mode object pointer for recognized modes
- `nullptr` for invalid or unrecognized mode numbers

**Supported Mode Mapping:**

| Mode Number | Enum Value | Mode Object | Description |
|-------------|------------|-------------|-------------|
| 0 | `Mode::Number::MANUAL` | `mode_manual` | Direct RC control |
| 1 | `Mode::Number::STOP` | `mode_stop` | Stationary/stopped |
| 2 | `Mode::Number::SCAN` | `mode_scan` | Scanning pattern |
| 3 | `Mode::Number::SERVOTEST` | `mode_servotest` | Servo testing |
| 4 | `Mode::Number::GUIDED` | `mode_guided` | External guidance |
| 10 | `Mode::Number::AUTO` | `mode_auto` | Automatic tracking |
| 16 | `Mode::Number::INITIALISING` | `mode_initialising` | System startup |

**Usage Pattern:**
```cpp
// Convert MAVLink mode command to mode object
Mode *requested_mode = mode_from_mode_num(static_cast<Mode::Number>(mode_num));
if (requested_mode != nullptr) {
    set_mode(*requested_mode, ModeReason::GCS_COMMAND);
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "Invalid mode: %u", mode_num);
}
```

**Error Handling:**
- Returns `nullptr` for invalid mode numbers
- Calling code must validate return value before use
- Mode transition safety checks performed separately in `set_mode()`

**Source Reference:** AntennaTracker/Tracker.cpp:123-150

---

### `set_mode()` - Mode Transition Control

**Signature:** 
- `void set_mode(Mode &newmode, ModeReason reason)`
- `bool set_mode(uint8_t new_mode, ModeReason reason) override`

**Description:**
Manages safe transitions between operational modes, performing validation checks and coordinating the transition process to ensure system safety and operational continuity.

**Parameters:**
- `newmode`: Reference to target mode object
- `new_mode`: Numerical mode identifier (0-255)
- `reason`: Enumeration indicating reason for mode change (GCS command, failsafe, etc.)

**Returns:** (uint8_t variant)
- `true`: Mode transition successful
- `false`: Mode transition failed due to safety or validation checks

**Transition Process:**
1. **Current Mode Exit:** Calls current mode's exit procedures
2. **Safety Validation:** Verifies target mode requirements (servo arming, sensors, etc.)
3. **Mode Initialization:** Initializes target mode and establishes initial state
4. **System Updates:** Updates telemetry, logging, and status indicators

**Mode Transition Validation:**

| Validation Check | Purpose | Failure Action |
|-----------------|---------|----------------|
| **Servo Arming Status** | Modes requiring servo control must have armed servos | Reject transition |
| **Sensor Health** | Critical sensors must be operational for dependent modes | Allow with degraded capability |
| **System State** | Overall system health and readiness | Conditional transition |
| **Mode Compatibility** | Target mode supported by current configuration | Reject transition |

**Reason Code Tracking:**
Mode change reasons are logged for analysis and debugging:
- `ModeReason::GCS_COMMAND`: Ground control station request
- `ModeReason::RC_COMMAND`: RC transmitter mode switch
- `ModeReason::FAILSAFE`: Automatic failsafe activation
- `ModeReason::INITIALISED`: System initialization complete

**⚠️ Safety Warning:** Mode transitions bypass normal operational constraints. Ensure target mode is appropriate for current system state and environmental conditions.

**Usage Example:**
```cpp
// Safe mode transition with error handling
if (set_mode(Mode::Number::AUTO, ModeReason::GCS_COMMAND)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Switched to AUTO mode");
} else {
    gcs().send_text(MAV_SEVERITY_ERROR, "AUTO mode transition failed");
    // Fallback to safe mode
    set_mode(mode_stop, ModeReason::FAILSAFE);
}
```

**Cross-References:**
- [Mode System Documentation](mode_system.md) - Detailed mode behaviors and requirements
- [Arming System Documentation] - Servo arming requirements and procedures

**Source Reference:** AntennaTracker/system.cpp:set_mode() methods

---

### `get_mode()` - Current Mode Query

**Signature:** `uint8_t get_mode() const override`

**Description:**
Returns the numerical identifier of the currently active operational mode for telemetry reporting and external system integration.

**Returns:**
- Numerical mode identifier (0-255) corresponding to active mode
- Value matches `Mode::Number` enumeration values

**Usage Contexts:**
- MAVLink heartbeat message mode reporting
- Ground control station mode display
- External system integration and monitoring
- Logging and telemetry data recording

**Thread Safety:**
- Read-only operation safe for concurrent access
- No internal state modification
- Atomic operation with minimal execution time

**Source Reference:** AntennaTracker/Tracker.h:204

## Sensor Integration Interface

### `update_ahrs()` - Attitude and Heading Reference Updates

**Signature:** `void update_ahrs()`

**Description:**
Updates the Attitude and Heading Reference System (AHRS) with current sensor data, providing accurate attitude estimates essential for coordinate transformations and servo control calculations.

**Core Functions:**
1. **Sensor Data Fusion:** Combines IMU, compass, and GPS data into coherent attitude estimate
2. **Coordinate System Management:** Maintains earth-frame to body-frame transformation matrices
3. **Kalman Filter Updates:** Processes sensor inputs through Extended Kalman Filter algorithms
4. **Health Monitoring:** Tracks AHRS solution quality and sensor consistency

**AHRS Integration Components:**
- **IMU Processing:** 3-axis gyroscope and accelerometer data fusion
- **Compass Integration:** Magnetic heading correction and declination adjustment
- **GPS Velocity:** Ground track and speed over ground for dynamic updates
- **Barometric Altitude:** Vertical reference and climb rate estimation

**Performance Requirements:**
- **Update Rate:** 50Hz for smooth attitude tracking
- **Latency Budget:** <1ms processing time for real-time servo control
- **Accuracy Target:** ±2° attitude accuracy under normal conditions

**Coordinate Frame Outputs:**
- **Roll Angle:** Rotation about tracker forward axis (body-frame)
- **Pitch Angle:** Elevation angle relative to horizon
- **Yaw Angle:** Heading relative to magnetic north
- **Transformation Matrices:** Earth-frame ↔ body-frame conversions

**Health Status Monitoring:**
- **EKF Health:** Extended Kalman Filter solution quality
- **Sensor Consistency:** Cross-validation between sensor sources  
- **Alignment Status:** IMU to compass alignment verification
- **GPS/INS Integration:** Navigation solution accuracy assessment

**⚠️ Performance Critical:** AHRS updates directly affect servo control accuracy. Any delays or errors in attitude estimation will cause tracking errors and poor performance.

**Source Reference:** AntennaTracker/sensors.cpp:update_ahrs()

---

### `update_GPS()` - GPS Position and Navigation Updates

**Signature:** `void update_GPS(void)`

**Description:**
Processes GPS receiver data to maintain accurate position information for the tracker, enabling precise distance and bearing calculations to target vehicles.

**GPS Data Processing:**
1. **Position Updates:** Latitude, longitude, altitude from GPS receiver
2. **Velocity Calculation:** Ground speed and track for dynamic compensation
3. **Accuracy Assessment:** HDOP, VDOP, satellite count for solution quality
4. **Time Synchronization:** GPS time for system clock synchronization

**Multi-Constellation Support:**
- **GPS (NAVSTAR):** Primary constellation for global coverage
- **GLONASS:** Russian satellite system for improved availability
- **Galileo:** European system for enhanced accuracy
- **BeiDou:** Chinese constellation for Asia-Pacific coverage

**RTK Integration:**
- **Base Station Corrections:** RTCM3 data processing for centimeter accuracy
- **Float/Fixed Solutions:** Ambiguity resolution status monitoring
- **Baseline Validation:** RTK solution quality assessment
- **Correction Age:** Real-time correction data freshness tracking

**Position Quality Metrics:**

| Accuracy Level | HDOP Range | Satellite Count | Use Case |
|---------------|------------|----------------|----------|
| **Excellent** | <1.0 | 8+ | Precision tracking applications |
| **Good** | 1.0-2.0 | 6-8 | Normal tracking operations |
| **Acceptable** | 2.0-5.0 | 4-6 | Degraded mode operation |
| **Poor** | >5.0 | <4 | GPS failsafe conditions |

**Failsafe and Degraded Operation:**
- **GPS Loss Detection:** Automatic detection of signal loss or poor quality
- **Position Hold:** Last known position maintenance during brief outages
- **Dead Reckoning:** IMU-based position estimation for short-term operation
- **Alternative Sources:** Integration with external position sources

**Home Position Management:**
- **Automatic Home Setting:** Sets tracker home position from GPS when available
- **Manual Home Override:** Supports operator-specified home coordinates
- **Home Validation:** Ensures reasonable GPS position before home setting

**⚠️ Accuracy Warning:** GPS accuracy directly affects tracking precision. Poor GPS quality will result in inaccurate pointing and poor target following performance.

**Source Reference:** AntennaTracker/sensors.cpp:update_GPS()

---

### `update_compass()` - Compass and Magnetic Heading Updates

**Signature:** `void update_compass(void)`

**Description:**
Processes magnetometer data to provide accurate magnetic heading information essential for yaw axis control and coordinate frame transformations.

**Compass System Functions:**
1. **Raw Data Processing:** 3-axis magnetometer readings with temperature compensation
2. **Calibration Application:** Offset and scaling corrections for local magnetic distortion
3. **Declination Correction:** Conversion from magnetic to true north reference
4. **Health Monitoring:** Detection of magnetic interference and sensor faults

**Multi-Compass Support:**
- **Primary Compass:** Main magnetometer for heading reference
- **Secondary Compass:** Backup sensor for redundancy and validation
- **Compass Consistency:** Cross-validation between multiple sensors
- **Automatic Failover:** Switches to backup compass if primary fails

**Calibration Procedures:**
- **Offset Calibration:** Removes hard iron distortion from ferrous materials
- **Scale Calibration:** Corrects for soft iron effects and sensor scaling
- **Temperature Compensation:** Adjusts for sensor thermal drift
- **Motor Compensation:** Corrects for vehicle electrical interference

**Environmental Compensation:**

| Interference Source | Detection Method | Compensation Strategy |
|-------------------|------------------|----------------------|
| **Electrical Motors** | Current correlation analysis | Motor compensation tables |
| **Metal Structures** | Static field distortion | Calibration offsets |
| **Dynamic Changes** | Real-time variation monitoring | Adaptive filtering |
| **Temperature Effects** | Thermal drift tracking | Temperature coefficients |

**Compass Health Metrics:**
- **Consistency Check:** Agreement between multiple compass sensors
- **Innovation Variance:** Difference between predicted and measured values
- **Calibration Quality:** Goodness of fit for calibration parameters
- **Interference Detection:** Real-time monitoring for external magnetic fields

**Integration with AHRS:**
- **Heading Reference:** Primary yaw angle source for attitude estimation
- **EKF Integration:** Magnetometer measurements processed through Kalman filter
- **GPS Heading Backup:** Ground track heading used when compass unavailable
- **Tilt Compensation:** 3D magnetometer corrections for tracker roll/pitch

**⚠️ Calibration Critical:** Poor compass calibration will cause consistent yaw tracking errors. Perform calibration away from magnetic interference sources and verify accuracy before operational use.

**Source Reference:** AntennaTracker/sensors.cpp:update_compass()

---

### `handle_battery_failsafe()` - Battery Monitoring and Protection

**Signature:** `void handle_battery_failsafe(const char* type_str, const int8_t action)`

**Description:**
Responds to battery failsafe conditions to protect system components and ensure safe shutdown when power levels become critical.

**Parameters:**
- `type_str`: Human-readable description of failsafe condition ("Low Voltage", "Low Capacity", etc.)
- `action`: Numeric action code indicating severity and required response

**Failsafe Trigger Conditions:**

| Condition | Voltage Threshold | Capacity Threshold | Response Time |
|-----------|------------------|-------------------|---------------|
| **Low Battery Warning** | Configurable (default 10.5V) | 20% remaining | Immediate warning |
| **Critical Battery** | Configurable (default 10.0V) | 10% remaining | 30 second countdown |
| **Emergency Shutdown** | Configurable (default 9.5V) | 5% remaining | Immediate action |

**Graduated Response Actions:**
1. **Warning Level:** Visual and audible alerts, telemetry notifications
2. **Critical Level:** Reduce power consumption, disable non-essential systems
3. **Emergency Level:** Force system shutdown, servo disarm, data preservation

**Power Management Features:**
- **Load Shedding:** Automatic disabling of power-intensive subsystems
- **Servo Protection:** Reduce servo update rates to minimize current draw
- **Data Preservation:** Emergency log file closing and parameter backup
- **Status Reporting:** Continuous battery status via MAVLink telemetry

**Configuration Parameters:**
- **Battery Type:** LiPo, Li-ion, NiMH specific voltage curves
- **Cell Count:** Automatic detection or manual configuration
- **Warning Levels:** Customizable voltage and capacity thresholds
- **Failsafe Actions:** Configurable response behaviors

**Multi-Battery Support:**
- **Primary/Secondary:** Dual battery monitoring and switching
- **Total Capacity:** Combined capacity calculation and management
- **Individual Health:** Per-battery health monitoring and alerting
- **Balanced Discharge:** Even utilization across multiple batteries

**⚠️ Safety Critical:** Battery failsafe directly affects system safety. Ensure proper battery monitoring configuration and regular testing of failsafe responses to prevent unexpected shutdowns during operation.

**Source Reference:** AntennaTracker/sensors.cpp:handle_battery_failsafe()

## Vehicle State Management

### `update_tracking()` - Core Tracking Control Loop

**Signature:** `void update_tracking(void)`

**Description:**
**PERFORMANCE CRITICAL** - Main tracking control loop executed at 50Hz, responsible for calculating target bearing and elevation angles and commanding servo movements to maintain antenna pointing accuracy.

**Core Control Flow:**
1. **Target State Update:** Refreshes target vehicle position and velocity estimates
2. **Tracker Position Update:** Updates tracker's own position from GPS and barometer
3. **Geometry Calculation:** Computes bearing, distance, and elevation to target
4. **Mode Execution:** Calls current mode's update method for mode-specific behavior
5. **Servo Commands:** Generates and applies servo control outputs

**Coordinate System Management:**
- **Earth Frame:** Fixed coordinate system (North-East-Down)
- **Body Frame:** Tracker-relative coordinates accounting for roll angle
- **Servo Frame:** Direct PWM commands for mechanical actuators

**Key Subsystem Integration:**

| Subsystem | Data Flow | Update Rate | Critical Path |
|-----------|-----------|-------------|---------------|
| **Target Position** | MAVLink → GPS coordinates | Variable | Target acquisition |
| **Tracker Position** | GPS/Barometer → Local coordinates | 10Hz | Geometry calculation |
| **Attitude Reference** | AHRS → Orientation matrix | 50Hz | Coordinate transformation |
| **Mode Controller** | Target angles → Servo commands | 50Hz | **Servo control** |

**Performance Requirements:**
- **Execution Time:** Must complete within 1ms (50Hz rate)
- **Tracking Accuracy:** ±1° pointing accuracy under normal conditions
- **Response Time:** <100ms total system latency from target movement to servo response
- **Stability:** No oscillations or hunting behavior during steady tracking

**Error Handling and Degraded Operation:**
- **Target Loss:** Automatic fallback to scan mode when target invalid
- **Sensor Failure:** Graceful degradation with remaining sensors
- **Communication Loss:** Continue tracking with last known target state
- **Mechanical Limits:** Software protection against servo over-travel

**Diagnostic Outputs:**
- **Navigation Status:** Real-time bearing, distance, elevation data
- **Tracking Errors:** Angular errors for PID controller tuning
- **Performance Metrics:** Execution timing and system load monitoring
- **Debug Information:** Detailed state logging for troubleshooting

**⚠️ Performance Critical:** This method is the heart of the tracking system. Any modifications must be thoroughly tested to ensure real-time performance is maintained and tracking accuracy is not degraded.

**Source Reference:** AntennaTracker/tracking.cpp:update_tracking()

---

### Navigation State Structure

The tracker maintains detailed navigation state information in the `nav_status` structure for real-time tracking calculations and telemetry reporting.

#### Core Navigation Variables

**Target Geometry:**
```cpp
struct NavStatus {
    float bearing;                  // bearing to vehicle in centi-degrees
    float distance;                 // distance to vehicle in meters  
    float pitch;                    // pitch to vehicle in degrees
} nav_status;
```

- **bearing:** Horizontal angle from tracker to target (0° = North, 90° = East)
- **distance:** Direct line distance to target vehicle in meters
- **pitch:** Elevation angle to target (positive = above tracker, negative = below)

**Tracking Error Monitoring:**
```cpp
float angle_error_pitch;        // angle error between target and current pitch in centi-degrees
float angle_error_yaw;          // angle error between target and current yaw in centi-degrees
```

These error values drive the PID controllers for precise servo positioning and are essential for performance tuning and tracking accuracy assessment.

**Altitude Calculations:**
```cpp
float alt_difference_baro;      // altitude difference via barometer (meters)
float alt_difference_gps;       // altitude difference via GPS (meters)  
float altitude_offset;          // calibration offset (meters)
```

The system maintains multiple altitude references to handle different altitude sources and provides calibration offset for aligning tracker and vehicle altitude measurements.

**Control State Flags:**
```cpp
bool manual_control_yaw         : 1;    // true if tracker yaw under manual control
bool manual_control_pitch       : 1;    // true if tracker pitch manually controlled
bool need_altitude_calibration  : 1;    // true if altitude calibration required
bool scan_reverse_pitch         : 1;    // controls pitch scan direction
bool scan_reverse_yaw           : 1;    // controls yaw scan direction
```

These bit-packed flags provide efficient state tracking for control logic and mode management.

## Servo Control System

### Servo Control Architecture

The tracker implements a sophisticated servo control system supporting multiple servo types and control methods for maximum hardware compatibility.

#### `init_servos()` - Servo System Initialization

**Signature:** `void init_servos()`

**Description:**
Initializes servo output channels and configures servo control parameters based on system configuration and parameter settings.

**Initialization Sequence:**
1. **Channel Assignment:** Maps servo functions to output channels
   - Channel 1: Yaw axis control (SRV_Channel::k_tracker_yaw)
   - Channel 2: Pitch axis control (SRV_Channel::k_tracker_pitch)

2. **Servo Type Configuration:** Configures control method per `SERVO_*_TYPE` parameters
   - Position servos: Standard PWM position control (1000-2000μs)
   - On/Off servos: Digital switching for motor control
   - Continuous rotation: Modified servos for unlimited rotation

3. **Limit Configuration:** Establishes software and hardware limits
   - PWM range limits based on servo specifications
   - Mechanical angle limits from configuration parameters
   - Safety margins to prevent over-travel

4. **Filter Initialization:** Configures servo output filtering
   - Low-pass filters for smooth servo movement
   - Slew rate limiters for mechanical protection
   - Noise reduction for stable positioning

**Configuration Dependencies:**
- `SERVO_PITCH_TYPE` / `SERVO_YAW_TYPE`: Servo control method selection
- `*_SLEW_TIME` parameters: Maximum servo movement rates
- Mechanical limit parameters: `PITCH_MIN`, `PITCH_MAX`, `YAW_RANGE`

**⚠️ Hardware Warning:** Servo type configuration must exactly match physical hardware. Incorrect configuration can damage servos or cause erratic movement.

**Source Reference:** AntennaTracker/servos.cpp:init_servos()

---

#### Position Servo Control Methods

**`update_pitch_position_servo()` / `update_yaw_position_servo()`**

**Description:**
Standard PWM position servo control providing precise angular positioning with built-in slew rate limiting and mechanical protection.

**Control Algorithm:**
1. **Target Angle Input:** Desired servo position in degrees
2. **Rate Limiting:** Applied per `*_SLEW_TIME` parameter settings
3. **PWM Conversion:** Linear mapping from angle to PWM microseconds
4. **Output Filtering:** Low-pass filtering for smooth movement
5. **Limit Enforcement:** Hardware and software limit checking

**PWM Mapping:**
- **1500μs:** Center position (0° relative angle)
- **1000μs:** Minimum position (typically -90° or -45°)
- **2000μs:** Maximum position (typically +90° or +45°)

**Slew Rate Protection:**
Prevents sudden servo movements that could cause mechanical damage or tracking instability.

```
Maximum Rate = Full Range / Slew Time
Example: 180° / 2.0s = 90°/second maximum rate
```

**Source Reference:** AntennaTracker/servos.cpp:update_*_position_servo()

---

#### On/Off Servo Control Methods

**`update_pitch_onoff_servo()` / `update_yaw_onoff_servo()`**

**Description:**
Digital control for motor-driven systems using relay or contactor control for directional movement commands.

**Control Method:**
- **Positive Error:** Activate "increase" output for specified minimum time
- **Negative Error:** Activate "decrease" output for specified minimum time  
- **Dead Band:** No movement for errors below threshold

**Timing Parameters:**
- `ONOFF_*_RATE`: Movement rate in degrees per second
- `ONOFF_*_MINT`: Minimum activation time in seconds

**Control Logic:**
```cpp
if (angle_error > DEADBAND) {
    activate_increase_output();
    delay(ONOFF_MINT);
} else if (angle_error < -DEADBAND) {
    activate_decrease_output();
    delay(ONOFF_MINT);
}
```

**Use Cases:**
- Large antenna systems with motor drives
- High-torque applications requiring relay control
- Systems with significant mechanical backlash

**⚠️ Timing Critical:** Minimum activation times must be sufficient for reliable mechanical movement. Too short may cause incomplete movements; too long causes overshoot.

**Source Reference:** AntennaTracker/servos.cpp:update_*_onoff_servo()

---

#### Continuous Rotation Servo Control

**`update_pitch_cr_servo()` / `update_yaw_cr_servo()`**

**Description:**
Control for modified continuous rotation servos, providing unlimited angular movement capability.

**Control Method:**
- **1500μs:** Stop position (no rotation)
- **1000-1499μs:** Counter-clockwise rotation (speed varies with PWM)
- **1501-2000μs:** Clockwise rotation (speed varies with PWM)

**Speed Control:**
- Proportional control based on angular error magnitude
- Maximum speed limits prevent overshoot
- Dead band around stop position for stability

**Applications:**
- 360° yaw rotation systems
- Unlimited tracking without mechanical stops
- Applications requiring high rotation speeds

**Limitations:**
- No absolute position feedback
- Requires encoder or external position sensing for accuracy
- More complex control algorithms compared to position servos

**Source Reference:** AntennaTracker/servos.cpp:update_*_cr_servo()

## System State and Configuration

### Home Position Management

#### `set_home()` - Establish Tracker Home Position

**Signature:** `bool set_home(const Location &temp, bool lock) override WARN_IF_UNUSED`

**Description:**
Establishes the tracker's home position coordinates, which serve as the reference point for all distance and bearing calculations to target vehicles.

**Parameters:**
- `temp`: Location structure containing latitude, longitude, altitude
- `lock`: If true, prevents automatic home position updates

**Returns:**
- `true`: Home position successfully set and validated
- `false`: Invalid location data or system constraints prevent setting

**Home Position Validation:**
1. **Coordinate Range Check:** Ensures latitude/longitude within valid Earth bounds
2. **Altitude Validation:** Verifies reasonable altitude values (not obviously erroneous)
3. **GPS Quality Assessment:** Confirms position source meets accuracy requirements
4. **System State Check:** Ensures system is in appropriate state for home setting

**Impact on Operations:**
- **Distance Calculations:** All target distances computed relative to home position
- **Bearing References:** Target bearings calculated from home coordinates
- **Return-to-Home:** Defines location for RTH operations (if implemented)
- **Geofencing:** Establishes center point for radius-based boundaries

**Automatic vs. Manual Setting:**
- **Automatic:** System sets home from GPS when valid lock acquired
- **Manual:** Operator explicitly specifies coordinates via parameter or command
- **Lock Parameter:** Prevents overwriting manually set positions

**Persistence:** Home position is stored in EEPROM and survives power cycles

**⚠️ Accuracy Critical:** Incorrect home position will cause systematic errors in all tracking calculations. Verify GPS accuracy before allowing automatic home setting.

**Source Reference:** AntennaTracker/system.cpp:set_home()

---

#### `set_home_to_current_location()` - Automatic Home Position Setting

**Signature:** `bool set_home_to_current_location(bool lock) override WARN_IF_UNUSED`

**Description:**
Automatically sets the tracker's home position to the current GPS location, providing convenient initialization for field deployment.

**Pre-conditions:**
- Valid GPS lock with acceptable accuracy (HDOP < 2.0 recommended)
- GPS position stable for minimum time period
- System initialization complete

**Validation Process:**
1. **GPS Health Check:** Verifies GPS solution quality and satellite count
2. **Position Stability:** Ensures GPS position is stable (not jumping)
3. **Accuracy Assessment:** Confirms horizontal dilution of precision is acceptable
4. **Redundancy Check:** Validates position across multiple GPS readings

**Automatic Triggering:**
Called automatically during system initialization when:
- No previous home position stored in EEPROM
- GPS achieves good lock during startup sequence
- System determines automatic setting is appropriate

**Manual Override:**
Can be triggered manually via:
- MAVLink command from ground control station
- Parameter update or system reset
- Field initialization procedures

**Error Conditions:**
- GPS not locked or poor accuracy → returns false
- System in inappropriate state → returns false  
- Hardware or sensor failures → returns false

**⚠️ Field Deployment:** Always verify GPS accuracy before using automatic home setting in field operations. Poor GPS conditions can result in significant tracking errors.

**Source Reference:** AntennaTracker/system.cpp:set_home_to_current_location()

## Target Vehicle Integration

### `tracking_update_position()` - Target Position Updates

**Signature:** `void tracking_update_position(const mavlink_global_position_int_t &msg)`

**Description:**
Processes incoming MAVLink position updates from target vehicles, maintaining current target state for tracking calculations.

**MAVLink Message Processing:**
- **Position Data:** Latitude, longitude, altitude from `GLOBAL_POSITION_INT` message
- **Velocity Vector:** 3D velocity components for lead calculation
- **Timestamp:** Message timestamp for latency compensation
- **System ID Filtering:** Accepts messages only from configured target vehicle

**Target State Updates:**
1. **Position Validation:** Verifies reasonable coordinate values and timestamps
2. **Velocity Calculation:** Computes ground speed and track from velocity components
3. **Prediction Updates:** Updates position estimation for communication latency
4. **Health Assessment:** Monitors message frequency and quality

**Data Filtering and Validation:**

| Validation Check | Acceptance Criteria | Rejection Action |
|-----------------|-------------------|------------------|
| **System ID** | Matches `SYSID_TARGET` parameter | Ignore message |
| **Coordinate Range** | Valid lat/lon bounds | Log error, ignore |
| **Altitude Reasonable** | Within operational limits | Accept with warning |
| **Timestamp Fresh** | Message age < 5 seconds | Accept with degraded confidence |

**Position Estimation:**
- **Dead Reckoning:** Continues tracking during brief communication gaps
- **Velocity Integration:** Predicts position based on last known velocity
- **Kalman Filtering:** Smooths position estimates for stable tracking
- **Latency Compensation:** Corrects for communication and processing delays

**Target Loss Detection:**
- **Message Timeout:** Detects when position updates stop arriving
- **Quality Degradation:** Monitors GPS accuracy from target vehicle
- **Consistency Checking:** Validates position against previous estimates

**⚠️ Communication Critical:** Target position updates are essential for tracking accuracy. Monitor MAVLink communication quality and configure appropriate timeouts for operational environment.

**Source Reference:** AntennaTracker/tracking.cpp:tracking_update_position()

---

### `tracking_update_pressure()` - Target Altitude Refinement

**Signature:** `void tracking_update_pressure(const mavlink_scaled_pressure_t &msg)`

**Description:**  
Processes barometric pressure data from target vehicles to improve altitude difference calculations and elevation angle accuracy.

**Pressure Data Processing:**
- **Absolute Pressure:** Raw barometric pressure in hectopascals (hPa)
- **Temperature:** Air temperature for pressure altitude correction
- **Altitude Calculation:** Converts pressure to altitude using standard atmosphere model
- **Differential Altitude:** Computes altitude difference between tracker and target

**Altitude Sources Comparison:**

| Altitude Source | Accuracy | Update Rate | Use Case |
|----------------|----------|-------------|----------|
| **GPS Altitude** | ±5-10m | 1-10Hz | Absolute altitude reference |
| **Barometric** | ±1-2m relative | 10-50Hz | High-precision relative altitude |
| **Pressure Differential** | <1m relative | Variable | Most accurate elevation angles |

**Barometric Advantages:**
- **Higher Precision:** Better relative altitude accuracy than GPS
- **Faster Updates:** Higher update rates for smoother tracking
- **Weather Compensation:** Accounts for local pressure variations
- **Consistent Reference:** Not affected by GPS multipath or errors

**Calibration and Correction:**
- **Sea Level Pressure:** Corrects for current weather conditions
- **Temperature Effects:** Compensates for air density variations
- **Altitude Offset:** Maintains calibration between tracker and target barometers
- **Drift Correction:** Long-term calibration stability

**Integration with GPS:**
- **GPS Primary:** GPS altitude used for absolute reference
- **Barometric Secondary:** Pressure altitude for relative tracking
- **Cross-Validation:** Both sources monitored for consistency
- **Automatic Switching:** Fallback between sources based on quality

**⚠️ Pressure Sensitivity:** Barometric altitude is sensitive to weather changes. Monitor for pressure shifts and recalibrate altitude offset as needed for optimal tracking accuracy.

**Source Reference:** AntennaTracker/tracking.cpp:tracking_update_pressure()

---

### `tracking_manual_control()` - Manual Override Processing

**Signature:** `void tracking_manual_control(const mavlink_manual_control_t &msg)`

**Description:**
Processes manual control commands from external sources, allowing remote operation of tracker servo positions independent of automatic tracking.

**Manual Control Channels:**
- **X-axis (Roll):** Currently unused in tracking applications
- **Y-axis (Pitch):** Direct pitch servo control (-1000 to +1000)
- **Z-axis (Throttle):** Currently unused in tracking applications  
- **R-axis (Yaw):** Direct yaw servo control (-1000 to +1000)

**Control Authority:**
Manual control commands override automatic tracking calculations when:
- Values exceed dead band threshold (typically ±50)
- Commands received within timeout period (default 1 second)
- Manual control mode enabled or permitted

**Control Integration:**
1. **Dead Band Processing:** Ignores small control inputs to prevent drift
2. **Scaling Application:** Maps ±1000 input range to servo movement range
3. **Rate Limiting:** Applies slew rate limits for safe servo operation
4. **Authority Mixing:** Blends manual commands with automatic tracking

**Override Behavior:**

| Control State | Automatic Tracking | Manual Input | Result |
|--------------|-------------------|--------------|---------|
| **Pure Auto** | Active | None | Full automatic tracking |
| **Manual Override** | Suspended | Active | Direct manual control |
| **Mixed Control** | Active | Minimal | Automatic with manual bias |

**Safety Features:**
- **Timeout Protection:** Manual authority expires without regular updates
- **Limit Enforcement:** Manual commands respect software and hardware limits
- **Mode Integration:** Behavior varies by operational mode
- **Emergency Override:** Manual control can override dangerous automatic movements

**Use Cases:**
- **Remote Operation:** Direct tracker control from ground station
- **Manual Alignment:** Precise positioning for calibration or testing
- **Override Safety:** Manual intervention during automatic operation
- **Training Mode:** Operator learning and system familiarization

**⚠️ Control Authority:** Manual control can override safety systems. Ensure operators understand tracker limits and mechanical constraints before enabling manual control authority.

**Source Reference:** AntennaTracker/tracking.cpp:tracking_manual_control()

## System Health and Monitoring

### `should_log()` - Logging Control Decision

**Signature:** `bool should_log(uint32_t mask)`

**Description:**
Determines whether specific data types should be logged based on current system configuration, performance constraints, and storage availability.

**Parameters:**
- `mask`: Bitmask indicating specific logging category (e.g., `MASK_LOG_ATTITUDE`, `MASK_LOG_GPS`)

**Returns:**
- `true`: Logging enabled and recommended for specified data type
- `false`: Logging disabled or not recommended

**Decision Factors:**
1. **Parameter Configuration:** Checks `LOG_BITMASK` parameter for enabled categories
2. **Storage Availability:** Verifies sufficient storage space for continued logging
3. **System Performance:** Considers current CPU load and timing constraints
4. **Storage Health:** Monitors storage device health and write performance

**Common Logging Categories:**

| Mask Constant | Data Type | Typical Rate | Storage Impact |
|---------------|-----------|--------------|----------------|
| `MASK_LOG_ATTITUDE` | Roll, pitch, yaw | 10Hz | Low |
| `MASK_LOG_GPS` | Position, velocity | 5Hz | Low |
| `MASK_LOG_RCIN` | RC input channels | 50Hz | Medium |
| `MASK_LOG_RCOUT` | Servo outputs | 50Hz | Medium |
| `MASK_LOG_IMU` | Gyro, accelerometer | 400Hz | High |
| `MASK_LOG_COMPASS` | Magnetometer | 10Hz | Low |

**Performance Protection:**
- **CPU Load Monitoring:** Reduces logging when system load exceeds thresholds
- **Storage Rate Limiting:** Prevents storage system overload
- **Priority Management:** Critical data logged preferentially during constraints
- **Adaptive Rates:** Automatically adjusts logging rates based on system performance

**Storage Management:**
- **Free Space Checking:** Monitors available storage capacity
- **File Rotation:** Manages log file creation and rotation
- **Emergency Preservation:** Preserves critical data during storage pressure
- **Cleanup Operations:** Automatic cleanup of old log files when needed

**⚠️ Performance Impact:** High-rate logging can affect real-time tracking performance. Monitor system load and adjust logging configuration as needed for operational requirements.

**Source Reference:** AntennaTracker/system.cpp:should_log()

---

### LED and Status Indicators

#### `update_armed_disarmed()` - Visual Status Updates

**Signature:** `void update_armed_disarmed() const`

**Description:**
Updates visual indicators (LEDs, displays) to reflect current arming and operational status, providing immediate visual feedback to operators.

**Status Indicators Updated:**
- **Arming LEDs:** Red/green indicators showing servo arming state
- **Mode Indicators:** Visual indication of current operational mode
- **Health Status:** Overall system health and error conditions
- **Communication Status:** MAVLink connectivity and signal strength

**LED Pattern Meanings:**

| Pattern | Color | Meaning | Operational State |
|---------|-------|---------|------------------|
| **Solid Green** | Green | Armed and healthy | Normal operation |
| **Solid Red** | Red | Disarmed | Safe state |
| **Blinking Green** | Green | Armed with warnings | Degraded operation |
| **Blinking Red** | Red | Critical errors | Fault condition |
| **Alternating** | Red/Green | Initializing | Startup sequence |

**Integration Points:**
- **AP_Notify System:** Central notification and indicator management
- **Hardware Drivers:** LED driver integration for specific flight controllers
- **Buzzer Control:** Audible status indicators where available
- **External Displays:** Integration with LCD or OLED status displays

**Status Information Sources:**
- **Arming System:** Servo arming state and pre-arm check results
- **Mode Manager:** Current operational mode and mode-specific status
- **Sensor Health:** GPS, compass, IMU, and other sensor status
- **Communication:** MAVLink link quality and connectivity

**Power Efficiency:**
- **Adaptive Brightness:** Adjusts LED brightness based on ambient conditions
- **Power Management:** Reduces indicator activity to conserve battery
- **Sleep Modes:** Dims or disables indicators during low-power operation

**Source Reference:** AntennaTracker/tracking.cpp:update_armed_disarmed()

---

### `get_pan_tilt_norm()` - Normalized Position Query

**Signature:** `bool get_pan_tilt_norm(float &pan_norm, float &tilt_norm) const override`

**Description:**
Provides normalized pan (yaw) and tilt (pitch) positions for external system integration and telemetry reporting.

**Parameters:**
- `pan_norm` (output): Normalized pan position (-1.0 to +1.0)
- `tilt_norm` (output): Normalized tilt position (-1.0 to +1.0)

**Returns:**
- `true`: Valid normalized positions available
- `false`: System not ready or invalid position data

**Normalization Ranges:**
- **Pan (Yaw):** 
  - `-1.0`: Maximum counter-clockwise position
  - `0.0`: Center/neutral position
  - `+1.0`: Maximum clockwise position

- **Tilt (Pitch):**
  - `-1.0`: Maximum downward position
  - `0.0`: Horizontal/level position  
  - `+1.0`: Maximum upward position

**Calculation Method:**
```cpp
// Example normalization calculation
pan_norm = (current_yaw - yaw_center) / (yaw_range / 2.0);
tilt_norm = (current_pitch - pitch_center) / (pitch_range / 2.0);

// Clamp to valid range
pan_norm = constrain_float(pan_norm, -1.0, 1.0);
tilt_norm = constrain_float(tilt_norm, -1.0, 1.0);
```

**Use Cases:**
- **External System Integration:** Provides standardized position interface
- **Telemetry Reporting:** Ground station position displays
- **Data Logging:** Normalized position logging for analysis
- **API Integration:** Consistent interface for external applications

**Coordinate System Independence:**
- Abstract from specific mechanical configurations
- Independent of servo type (position, continuous, on/off)
- Consistent interface across different tracker designs
- Scalable to different mechanical range capabilities

**Source Reference:** AntennaTracker/tracking.cpp:get_pan_tilt_norm()

## Mission and Waypoint Integration

### Mission System Integration

The Tracker class integrates with the ArduPilot mission system through callback methods, though waypoint navigation is not typically used in tracking applications.

#### `start_command_callback()` - Mission Command Initiation

**Signature:** `bool start_command_callback(const AP_Mission::Mission_Command& cmd)`

**Description:**
Called when the mission system begins executing a new mission command. For tracking applications, this typically returns false as traditional waypoint navigation is not applicable.

**Returns:** `false` - Tracking systems do not execute traditional mission commands

#### `verify_command_callback()` - Mission Command Verification  

**Signature:** `bool verify_command_callback(const AP_Mission::Mission_Command& cmd)`

**Description:**  
Called to verify if a mission command has completed execution. Returns false for tracking applications.

**Returns:** `false` - No mission command verification needed

#### `exit_mission_callback()` - Mission Completion Handler

**Signature:** `void exit_mission_callback()`

**Description:**
Called when mission execution completes or is aborted. No action required for tracking applications.

**Mission System Notes:**
The mission system integration is maintained for consistency with the ArduPilot architecture, but tracking applications typically operate in continuous modes rather than discrete waypoint missions.

**Source Reference:** AntennaTracker/Tracker.h:206-208

## Parameter System Integration

### `load_parameters()` - Parameter Loading and Validation

**Signature:** `void load_parameters(void) override`

**Description:**
Loads all system parameters from EEPROM storage, performs validation, and initializes parameter-dependent subsystems during system startup.

**Parameter Loading Process:**
1. **EEPROM Reading:** Reads parameter data from non-volatile storage
2. **Schema Validation:** Verifies parameter format version compatibility  
3. **Range Checking:** Validates all parameters against acceptable ranges
4. **Default Assignment:** Sets defaults for missing or invalid parameters
5. **Subsystem Initialization:** Configures subsystems based on parameter values

**Critical Parameter Categories:**
- **Servo Configuration:** Servo types, limits, and calibration values
- **PID Controllers:** Gains, filters, and control parameters
- **Navigation Settings:** Home position, tracking limits, and behavior options
- **Communication Setup:** MAVLink configuration and target identification
- **Safety Parameters:** Failsafe thresholds and response behaviors

**Parameter Migration:**
- **Version Detection:** Automatically detects parameter format changes
- **Migration Procedures:** Converts old parameter formats to current schema
- **Validation Logging:** Records parameter loading issues for troubleshooting
- **Recovery Actions:** Handles corrupted or incompatible parameter data

**Error Handling:**
- **Corruption Detection:** CRC validation of parameter data
- **Factory Reset:** Automatic reset to defaults for corrupted data
- **Selective Recovery:** Attempts to preserve valid parameters during errors
- **Error Reporting:** Comprehensive logging of parameter loading issues

**⚠️ Configuration Critical:** Parameter loading directly affects system behavior and safety. Monitor parameter loading logs and verify configuration after firmware updates or EEPROM corruption.

**Cross-Reference:** [Parameter System Documentation](parameters.md) - Complete parameter reference

**Source Reference:** AntennaTracker/Parameters.cpp:load_parameters()

## Logging System Integration

### Advanced Logging Methods

#### `Log_Write_Attitude()` - Attitude Data Logging

**Signature:** `void Log_Write_Attitude()`

**Description:**
Records current attitude information (roll, pitch, yaw) and angular rates to the flight log for post-flight analysis and system tuning.

**Logged Data Fields:**
- **Roll Angle:** Current roll angle in degrees
- **Pitch Angle:** Current pitch angle in degrees  
- **Yaw Angle:** Current heading in degrees
- **Roll Rate:** Angular velocity about roll axis (deg/s)
- **Pitch Rate:** Angular velocity about pitch axis (deg/s)
- **Yaw Rate:** Angular velocity about yaw axis (deg/s)
- **Timestamp:** High-resolution timestamp for data correlation

**Logging Frequency:** 10Hz (called from `ten_hz_logging_loop()`)

**Data Analysis Applications:**
- **Servo Performance:** Analysis of tracking smoothness and response
- **Vibration Assessment:** Detection of mechanical vibrations or oscillations
- **Control Tuning:** PID controller performance evaluation
- **System Health:** Long-term stability and drift analysis

**Source Reference:** AntennaTracker/Log.cpp:Log_Write_Attitude()

---

#### `Log_Write_Vehicle_Pos()` - Target Vehicle Position Logging

**Signature:** `void Log_Write_Vehicle_Pos(int32_t lat, int32_t lng, int32_t alt, const Vector3f& vel)`

**Description:**
Records target vehicle position and velocity data for tracking analysis and performance evaluation.

**Parameters:**
- `lat`: Target latitude in degrees × 10^7 (int32_t format)
- `lng`: Target longitude in degrees × 10^7 (int32_t format)  
- `alt`: Target altitude in centimeters
- `vel`: 3D velocity vector in m/s (North, East, Down)

**Logged Information:**
- **Target Position:** Precise lat/lon/alt coordinates
- **Target Velocity:** 3D velocity components for motion analysis
- **Data Quality:** Position accuracy and source information
- **Timestamp:** Synchronized timing for correlation with tracker data

**Analysis Capabilities:**
- **Tracking Accuracy:** Compare actual vs. predicted target positions
- **Target Behavior:** Analyze target vehicle flight patterns
- **Performance Metrics:** Calculate tracking errors and response times
- **Communication Quality:** Assess position update frequency and latency

**Source Reference:** AntennaTracker/Log.cpp:Log_Write_Vehicle_Pos()

---

#### `Log_Write_Vehicle_Baro()` - Target Barometric Data Logging

**Signature:** `void Log_Write_Vehicle_Baro(float pressure, float altitude)`

**Description:**
Records barometric pressure and derived altitude information from target vehicle for altitude tracking analysis.

**Parameters:**
- `pressure`: Absolute pressure in hectopascals (hPa)
- `altitude`: Barometric altitude in meters

**Applications:**
- **Altitude Accuracy:** Compare GPS vs. barometric altitude sources
- **Elevation Tracking:** Analyze pitch angle accuracy for altitude changes
- **Weather Effects:** Monitor pressure variations affecting altitude calculations
- **Calibration Validation:** Verify altitude offset calibration accuracy

**Source Reference:** AntennaTracker/Log.cpp:Log_Write_Vehicle_Baro()

## System Integration Points

### Vehicle Framework Integration

The Tracker class inherits from `AP_Vehicle` and integrates with the broader ArduPilot framework through several key interfaces:

#### Core Vehicle Services
- **Scheduler Integration:** Real-time task scheduling and execution
- **Parameter System:** Unified parameter management and storage
- **Logging Framework:** Structured data logging and analysis
- **MAVLink Protocol:** Standardized communication with ground stations
- **Sensor Framework:** Unified sensor access and health monitoring

#### Hardware Abstraction
- **AP_HAL Integration:** Cross-platform hardware abstraction
- **Servo Control:** SRV_Channel framework for output management  
- **Sensor Access:** Standardized interfaces for GPS, compass, IMU, barometer
- **Communication Ports:** UART, USB, and network interface management

#### Safety Systems
- **Arming Framework:** Pre-flight safety checks and servo enable/disable
- **Failsafe Management:** Automatic response to system failures
- **Health Monitoring:** Continuous system health assessment
- **Emergency Procedures:** Safe shutdown and recovery mechanisms

### External System Interfaces

#### Ground Control Station Integration
- **MAVLink Telemetry:** Real-time status and tracking data
- **Parameter Management:** Remote configuration and tuning
- **Mission Planning:** Integration with GCS mission planning tools
- **Log Analysis:** Post-flight data analysis and visualization

#### Companion Computer Integration  
- **MAVLink Interface:** High-level command and control
- **Position Updates:** External target position sources
- **Custom Behaviors:** Integration with custom tracking algorithms
- **Data Fusion:** Enhanced sensor fusion with external sensors

#### Hardware Ecosystem
- **Flight Controllers:** Compatible with Pixhawk, CubeOrange, and other platforms
- **Servo Systems:** Support for standard, continuous, and on/off servo types
- **Sensor Integration:** GPS, compass, IMU, barometer, and rangefinder support
- **Communication Hardware:** Radio modems, WiFi, and cellular connectivity

## Safety Considerations and Warnings

### Critical Safety Requirements

**⚠️ SERVO ARMING:** Most operational modes require properly armed servos. Ensure:
- Safety switch enabled (if equipped)
- Pre-arm checks passing
- Servo limits properly configured
- Clear mechanical workspace

**⚠️ MECHANICAL LIMITS:** Software limits must match physical constraints:
- `PITCH_MIN`/`PITCH_MAX` within servo mechanical range
- `YAW_RANGE` not exceeding rotation capability
- Servo endpoints properly calibrated
- No mechanical obstructions in movement path

**⚠️ POWER REQUIREMENTS:** Ensure adequate power supply:
- Battery capacity sufficient for operational duration
- Servo current draw within power system limits
- Battery failsafe thresholds properly configured
- Backup power systems where required

**⚠️ COMMUNICATION RELIABILITY:** Target tracking requires reliable communication:
- MAVLink link quality monitoring enabled
- Appropriate failsafe actions configured
- Communication timeouts set for operational environment
- Backup tracking modes available

### Operational Safety Practices

1. **Pre-Flight Checks:**
   - Verify all servo movements within safe ranges
   - Test manual control override functionality
   - Confirm target vehicle communication
   - Validate GPS accuracy and home position

2. **Operation Monitoring:**
   - Monitor servo current draw and temperatures
   - Observe tracking accuracy and response
   - Check for mechanical vibrations or oscillations
   - Verify communication link stability

3. **Emergency Procedures:**
   - Immediate access to servo disarm capability
   - Manual control override procedures
   - Communication loss response protocols
   - Mechanical failure response procedures

4. **Maintenance Requirements:**
   - Regular servo inspection and lubrication
   - Periodic calibration verification
   - Communication system testing
   - Parameter backup and configuration management

## Performance Characteristics

### Real-Time Performance

The Tracker class is designed for deterministic real-time operation with the following performance targets:

**Timing Requirements:**
- **Main Loop Rate:** 50Hz (20ms period)
- **Servo Update Rate:** 50-400Hz depending on configuration
- **Sensor Update Rates:** 10-50Hz per sensor type
- **Communication Processing:** 50Hz MAVLink handling

**Latency Budgets:**
- **Sensor to Servo:** <20ms total system latency
- **Target Update to Servo:** <100ms including communication
- **Manual Override:** <50ms response time
- **Failsafe Response:** <200ms detection and activation

**Resource Utilization:**
- **CPU Load:** <80% average, <95% peak
- **Memory Usage:** Static allocation within platform constraints
- **Storage I/O:** Optimized for continuous logging without blocking
- **Communication Bandwidth:** Adaptive based on link capacity

### Tracking Performance

**Accuracy Specifications:**
- **Static Pointing:** ±1° accuracy under ideal conditions
- **Dynamic Tracking:** ±2° accuracy for moving targets
- **Servo Resolution:** Limited by servo feedback resolution
- **Environmental Impact:** Performance degraded by vibration, temperature

**Response Characteristics:**
- **Step Response:** <2 seconds to 90% of target position
- **Tracking Bandwidth:** Effective tracking up to 0.1 Hz target movement
- **Overshoot:** <10% maximum overshoot with proper tuning
- **Settling Time:** <5 seconds for large angle changes

## Troubleshooting Guide

### Common Issues and Solutions

**Tracking Accuracy Problems:**
- Verify GPS accuracy and home position setting
- Check compass calibration and magnetic interference
- Validate PID controller tuning parameters
- Inspect mechanical backlash and servo health

**Servo Movement Issues:**
- Confirm servo arming status and safety checks
- Verify servo type configuration matches hardware
- Check power supply voltage and current capacity
- Validate servo limit parameters and calibration

**Communication Problems:**  
- Monitor MAVLink message rates and quality
- Verify target vehicle system ID configuration
- Check radio link quality and interference
- Validate baud rates and protocol settings

**System Performance Issues:**
- Monitor CPU load and scheduler timing
- Reduce logging rates if performance degraded
- Check sensor update rates and health
- Verify adequate power supply regulation

## Related Documentation

- **[Mode System API](mode_system.md)** - Detailed mode behaviors and programming interface
- **[Parameter System API](parameters.md)** - Complete parameter reference and tuning guide
- **ArduPilot Developer Documentation** - System architecture and integration guides
- **Hardware Integration Guides** - Platform-specific setup and configuration

## Source Code References

**Primary Implementation Files:**
- `AntennaTracker/Tracker.h` - Class definition and interface declarations
- `AntennaTracker/Tracker.cpp` - Core scheduler and mode management implementation  
- `AntennaTracker/servos.cpp` - Servo control system implementation
- `AntennaTracker/sensors.cpp` - Sensor integration and health monitoring
- `AntennaTracker/tracking.cpp` - Target tracking calculations and control loops
- `AntennaTracker/system.cpp` - System initialization and configuration management
- `AntennaTracker/Log.cpp` - Data logging implementation and format definitions

**Related Framework Files:**
- `libraries/AP_Vehicle/AP_Vehicle.h` - Base vehicle class definition
- `libraries/AP_Scheduler/AP_Scheduler.h` - Real-time task scheduling framework
- `libraries/GCS_MAVLink/` - MAVLink communication protocol implementation
- `libraries/SRV_Channel/` - Servo output management framework

This comprehensive API documentation provides complete coverage of the Tracker class public interface, internal architecture, and integration points. The documentation includes safety warnings, performance specifications, and detailed examples to support both new development and system maintenance activities.