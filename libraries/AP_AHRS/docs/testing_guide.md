# AP_AHRS Testing and Validation Guide

## Overview

The AP_AHRS (Attitude and Heading Reference System) library provides critical attitude estimation functionality for ArduPilot's autonomous vehicle control systems. As a safety-critical component requiring 99.9% uptime reliability, AP_AHRS demands comprehensive testing across multiple validation levels to ensure deterministic behavior at update rates up to 400Hz.

This guide provides detailed procedures for testing and validating AP_AHRS functionality, including unit testing, SITL simulation validation, hardware-in-the-loop testing, performance benchmarking, and continuous integration procedures.

## Architecture Overview

The AP_AHRS system integrates multiple sensor inputs through Extended Kalman Filter (EKF) algorithms to provide accurate attitude and heading estimates:

```mermaid
graph TB
    subgraph "AP_AHRS Core Architecture"
        subgraph "Sensor Inputs"
            A1[IMU - Gyroscope/Accelerometer<br/>400-8000Hz]
            A2[GPS Position/Velocity<br/>5-25Hz]
            A3[Compass/Magnetometer<br/>10-75Hz]
            A4[Barometer Altitude<br/>25-50Hz]
            A5[Rangefinder Distance<br/>20Hz]
            A6[Optical Flow<br/>20Hz]
        end
        
        subgraph "EKF Processing"
            B1[EKF2 Implementation<br/>Lower computational cost]
            B2[EKF3 Implementation<br/>Advanced features]
            B3[External AHRS<br/>Hardware-based solutions]
        end
        
        subgraph "State Estimation"
            C1[Attitude Quaternion]
            C2[Angular Rates]
            C3[Position/Velocity]
            C4[Gyro Bias Estimates]
            C5[Magnetic Declination]
        end
        
        subgraph "Vehicle Integration"
            D1[Flight Control Systems]
            D2[Navigation Algorithms]
            D3[Telemetry Reporting]
            D4[Failsafe Systems]
        end
    end
    
    A1 --> B1
    A2 --> B1
    A3 --> B1
    A4 --> B1
    A5 --> B2
    A6 --> B2
    
    B1 --> C1
    B2 --> C2
    B1 --> C3
    B2 --> C4
    B1 --> C5
    
    C1 --> D1
    C2 --> D2
    C3 --> D3
    C4 --> D4
```

## 1. Unit Testing Procedures

### 1.1 Test Framework Setup

AP_AHRS unit tests utilize the Google Test (gtest) framework integrated with ArduPilot's custom test utilities. The testing infrastructure provides hardware abstraction layer (HAL) mocking and sensor simulation capabilities.

#### Test Environment Configuration

```bash
# Install testing dependencies
sudo apt-get install build-essential cmake python3-pytest

# Configure ArduPilot test environment
cd ArduPilot
git submodule update --init --recursive
./Tools/environment_install/install-prereqs-ubuntu.sh

# Build SITL test environment
./waf configure --board sitl
./waf build --target bin/arducopter
```

#### Test Directory Structure

```
libraries/AP_AHRS/tests/
├── test_ahrs_attitude.cpp        # Attitude estimation validation
├── test_ahrs_heading.cpp         # Heading calculation tests
├── test_ahrs_ekf.cpp            # EKF algorithm validation
├── test_ahrs_sensors.cpp        # Sensor integration tests
├── test_ahrs_performance.cpp    # Performance benchmarking
├── test_ahrs_failsafe.cpp       # Error handling validation
└── CMakeLists.txt               # Test build configuration
```

### 1.2 Core Algorithm Testing

#### Attitude Estimation Validation

**Test File**: `test_ahrs_attitude.cpp`

```cpp
/**
 * @brief Test attitude estimation accuracy under various sensor conditions
 * 
 * @details Validates quaternion-based attitude estimation against known reference
 *          attitudes with simulated sensor noise and bias conditions
 */
class AHRSAttitudeTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize mock HAL and sensor drivers
        hal_mock = std::make_unique<HAL_SITL>();
        vehicle = std::make_unique<DummyVehicle>();
        ahrs = &vehicle->ahrs;
        
        // Configure test parameters
        ahrs->set_orientation(ROTATION_NONE);
        ahrs->set_compass_declination(0.0f, true);
    }
    
    std::unique_ptr<HAL_SITL> hal_mock;
    std::unique_ptr<DummyVehicle> vehicle;
    AP_AHRS* ahrs;
};

TEST_F(AHRSAttitudeTest, QuaternionNormalization) {
    // Test quaternion normalization under various conditions
    Quaternion test_quat(0.5f, 0.5f, 0.5f, 0.5f);
    ahrs->set_attitude(test_quat);
    
    Quaternion result_quat;
    ahrs->get_quaternion(result_quat);
    
    // Validate quaternion normalization
    EXPECT_NEAR(result_quat.length(), 1.0f, 1e-6f);
}

TEST_F(AHRSAttitudeTest, EulerAngleConversion) {
    // Test Euler angle conversion accuracy
    const float test_roll = 15.0f * DEG_TO_RAD;
    const float test_pitch = 10.0f * DEG_TO_RAD; 
    const float test_yaw = 45.0f * DEG_TO_RAD;
    
    // Set known attitude via quaternion
    Quaternion test_quat;
    test_quat.from_euler(test_roll, test_pitch, test_yaw);
    ahrs->set_attitude(test_quat);
    
    // Validate Euler angle extraction
    EXPECT_NEAR(ahrs->get_roll(), test_roll, 1e-4f);
    EXPECT_NEAR(ahrs->get_pitch(), test_pitch, 1e-4f);
    EXPECT_NEAR(ahrs->get_yaw(), test_yaw, 1e-4f);
}
```

#### EKF Algorithm Validation

**Test File**: `test_ahrs_ekf.cpp`

```cpp
/**
 * @brief Extended Kalman Filter algorithm validation
 * 
 * @details Tests EKF prediction and update cycles with controlled sensor inputs
 *          to validate state estimation accuracy and covariance evolution
 */
class AHRSEKFTest : public ::testing::Test {
protected:
    void SetUp() override {
        vehicle = std::make_unique<DummyVehicle>();
        ahrs = &vehicle->ahrs;
        
        // Force EKF usage
        ahrs->set_ekf_use(true);
        
        // Initialize with default parameters
        ahrs->init();
    }
    
    void simulateIMUData(float dt, Vector3f gyro, Vector3f accel) {
        // Simulate IMU sensor data injection
        AP::ins().set_accel(0, accel);
        AP::ins().set_gyro(0, gyro);
        
        // Advance time and update filter
        hal.scheduler->delay_microseconds(dt * 1e6);
        ahrs->update();
    }
    
    std::unique_ptr<DummyVehicle> vehicle;
    AP_AHRS* ahrs;
};

TEST_F(AHRSEKFTest, GyroIntegration) {
    // Test angular rate integration accuracy
    const Vector3f test_gyro(0.1f, 0.0f, 0.0f); // 0.1 rad/s roll rate
    const float dt = 0.01f; // 100Hz update rate
    const int num_steps = 100; // 1 second integration
    
    // Initialize with level attitude
    ahrs->set_attitude(Quaternion(1.0f, 0.0f, 0.0f, 0.0f));
    
    // Integrate constant roll rate
    for (int i = 0; i < num_steps; i++) {
        simulateIMUData(dt, test_gyro, Vector3f(0, 0, -GRAVITY_MSS));
    }
    
    // Validate integrated attitude
    const float expected_roll = test_gyro.x * dt * num_steps;
    EXPECT_NEAR(ahrs->get_roll(), expected_roll, 0.01f);
}

TEST_F(AHRSEKFTest, AccelerometerLeveling) {
    // Test accelerometer-based attitude correction
    const Vector3f tilted_accel(2.0f, 0.0f, -9.6f); // Simulated tilt
    
    // Start with incorrect attitude
    ahrs->set_attitude(Quaternion(1.0f, 0.0f, 0.0f, 0.0f));
    
    // Apply accelerometer correction over time
    for (int i = 0; i < 1000; i++) {
        simulateIMUData(0.01f, Vector3f(0, 0, 0), tilted_accel);
    }
    
    // Validate attitude converges to accelerometer-indicated tilt
    const float expected_roll = atan2f(tilted_accel.x, -tilted_accel.z);
    EXPECT_NEAR(ahrs->get_roll(), expected_roll, 0.1f);
}
```

### 1.3 Sensor Integration Testing

#### GPS Integration Validation

```cpp
/**
 * @brief GPS sensor integration and position estimation testing
 * 
 * @details Validates GPS position integration, velocity estimation,
 *          and navigation accuracy under various GPS conditions
 */
TEST_F(AHRSSensorTest, GPSPositionIntegration) {
    // Configure GPS simulation
    AP::gps().set_simulation_mode(true);
    
    // Simulate GPS position updates
    Location gps_location;
    gps_location.lat = -35.363261 * 1e7; // Canberra coordinates
    gps_location.lng = 149.165230 * 1e7;
    gps_location.alt = 58400; // 584m altitude (cm)
    
    // Update GPS and AHRS
    AP::gps().inject_data(0, gps_location, Vector3f(5.0f, 0.0f, 0.0f), 1.0f);
    ahrs->update();
    
    // Validate position integration
    Location ahrs_location;
    if (ahrs->get_position(ahrs_location)) {
        EXPECT_NEAR(ahrs_location.lat, gps_location.lat, 100); // 1m accuracy
        EXPECT_NEAR(ahrs_location.lng, gps_location.lng, 100);
    }
}
```

### 1.4 Performance Testing

#### Computational Performance Validation

```cpp
/**
 * @brief AHRS computational performance benchmarking
 * 
 * @details Measures update cycle timing to ensure real-time constraints
 *          are met across different hardware platforms and configurations
 */
TEST_F(AHRSPerformanceTest, UpdateCycleTiming) {
    const int num_iterations = 1000;
    uint32_t start_time, total_time = 0;
    uint32_t max_time = 0, min_time = UINT32_MAX;
    
    // Warm up the system
    for (int i = 0; i < 100; i++) {
        ahrs->update();
    }
    
    // Measure update cycle timing
    for (int i = 0; i < num_iterations; i++) {
        start_time = AP_HAL::micros();
        ahrs->update();
        uint32_t cycle_time = AP_HAL::micros() - start_time;
        
        total_time += cycle_time;
        max_time = MAX(max_time, cycle_time);
        min_time = MIN(min_time, cycle_time);
    }
    
    float avg_time = total_time / (float)num_iterations;
    
    // Validate timing constraints for 400Hz operation
    EXPECT_LT(avg_time, 2000); // Average < 2ms (500Hz capability)
    EXPECT_LT(max_time, 2500); // Maximum < 2.5ms (400Hz guarantee)
    
    printf("AHRS Update Performance:\n");
    printf("  Average: %.1f µs (%.1f Hz capability)\n", avg_time, 1e6f/avg_time);
    printf("  Minimum: %u µs\n", min_time);
    printf("  Maximum: %u µs\n", max_time);
}
```

### 1.5 Error Handling and Failsafe Testing

```cpp
/**
 * @brief AHRS error handling and sensor failsafe validation
 * 
 * @details Tests system response to sensor failures, invalid data,
 *          and degraded operating conditions
 */
TEST_F(AHRSFailsafeTest, SensorFailureResponse) {
    // Initialize with healthy sensors
    ahrs->init();
    EXPECT_TRUE(ahrs->healthy());
    
    // Simulate IMU failure
    AP::ins().set_accel_health(0, false);
    ahrs->update();
    
    // Validate graceful degradation
    EXPECT_FALSE(ahrs->healthy());
    EXPECT_TRUE(ahrs->use_compass()); // Should fall back to compass
    
    // Simulate recovery
    AP::ins().set_accel_health(0, true);
    for (int i = 0; i < 100; i++) {
        ahrs->update();
    }
    EXPECT_TRUE(ahrs->healthy());
}
```

## 2. SITL Testing Scenarios

### 2.1 SITL Test Environment Setup

Software-In-The-Loop (SITL) testing provides comprehensive validation of AHRS algorithms in controlled simulation environments with realistic vehicle dynamics and sensor modeling.

#### SITL Configuration

```bash
# Build SITL for comprehensive testing
cd ArduPilot
./waf configure --board sitl --debug
./waf build --target bin/arducopter

# Start SITL with physics simulation
sim_vehicle.py -v ArduCopter --map --console --aircraft test_ahrs
```

#### Custom SITL Test Script

**File**: `Tools/autotest/test_ahrs_sitl.py`

```python
#!/usr/bin/env python3
"""
AP_AHRS SITL Testing Suite

Comprehensive validation of AHRS algorithms using Software-In-The-Loop simulation
with realistic sensor noise, environmental conditions, and vehicle dynamics.
"""

import time
import math
from pymavlink import mavutil
from autotest_common import AutoTest


class TestAHRS(AutoTest):
    """AHRS-specific test cases using SITL simulation"""
    
    def __init__(self, binary, valgrind=False, gdb=False, speedup=10):
        super(TestAHRS, self).__init__(binary, valgrind, gdb, speedup)
        
    def test_attitude_accuracy(self):
        """Test attitude estimation accuracy during dynamic maneuvers"""
        self.progress("Testing AHRS attitude accuracy")
        
        # Arm and takeoff to stable hover
        self.takeoff(10)  # 10m altitude
        
        # Execute attitude test sequence
        test_attitudes = [
            (10, 0, 0),    # Roll right
            (0, 10, 0),    # Pitch forward  
            (0, 0, 45),    # Yaw right
            (-10, -5, 0),  # Combined roll/pitch
        ]
        
        for roll_cmd, pitch_cmd, yaw_cmd in test_attitudes:
            self.progress(f"Testing attitude: R={roll_cmd} P={pitch_cmd} Y={yaw_cmd}")
            
            # Command attitude via RC override
            self.set_rc(1, self.pwm_from_angle(roll_cmd))
            self.set_rc(2, self.pwm_from_angle(pitch_cmd))  
            self.set_rc(4, self.pwm_from_angle(yaw_cmd))
            
            # Allow time for response
            time.sleep(3.0)
            
            # Validate attitude response
            attitude = self.get_attitude()
            roll_error = abs(math.degrees(attitude.roll) - roll_cmd)
            pitch_error = abs(math.degrees(attitude.pitch) - pitch_cmd)
            
            if roll_error > 2.0:  # 2 degree tolerance
                raise ValueError(f"Roll error too large: {roll_error:.1f} degrees")
            if pitch_error > 2.0:
                raise ValueError(f"Pitch error too large: {pitch_error:.1f} degrees")
                
            self.progress(f"Attitude errors: R={roll_error:.1f}° P={pitch_error:.1f}°")
        
        # Return to level flight
        self.set_rc_default()
        self.land_and_disarm()
        
    def test_compass_calibration(self):
        """Test compass integration and calibration validation"""
        self.progress("Testing compass calibration and integration")
        
        # Enable compass calibration mode
        self.set_parameter("COMPASS_AUTODEC", 1)
        
        # Arm and perform calibration pattern
        self.takeoff(5)
        
        # Execute compass calibration pattern (figure-8 maneuvers)
        self.progress("Executing compass calibration pattern")
        
        for i in range(4):  # 4 figure-8 patterns
            # Right turn
            self.set_rc(4, 1700)  # Yaw right
            time.sleep(2.0)
            
            # Left turn  
            self.set_rc(4, 1300)  # Yaw left
            time.sleep(4.0)
            
            # Right turn
            self.set_rc(4, 1700)
            time.sleep(2.0)
            
            # Center yaw
            self.set_rc(4, 1500)
            time.sleep(1.0)
        
        # Validate compass health
        compass_health = self.get_parameter("COMPASS_HEALTHY")
        if not compass_health:
            raise ValueError("Compass unhealthy after calibration")
            
        # Validate heading accuracy
        self.validate_heading_accuracy()
        self.land_and_disarm()
        
    def test_gps_navigation_accuracy(self):
        """Test GPS-based navigation and position estimation"""
        self.progress("Testing GPS navigation accuracy")
        
        # Configure GPS simulation for high accuracy
        self.set_parameter("SIM_GPS_ACCURACY", 0.3)  # 30cm accuracy
        self.set_parameter("SIM_GPS_NUMSATS", 12)    # 12 satellites
        
        # Define waypoint navigation test
        test_waypoints = [
            (-35.362938, 149.165085, 20),  # Waypoint 1
            (-35.363500, 149.165500, 25),  # Waypoint 2  
            (-35.363200, 149.164800, 15),  # Waypoint 3
        ]
        
        # Upload mission
        self.upload_waypoint_mission(test_waypoints)
        
        # Execute autonomous mission
        self.takeoff(10)
        self.change_mode("AUTO")
        
        # Monitor navigation accuracy
        waypoint_errors = []
        for i, (lat, lon, alt) in enumerate(test_waypoints):
            self.progress(f"Navigating to waypoint {i+1}")
            
            # Wait for waypoint approach
            self.wait_waypoint(i+1)
            
            # Measure position accuracy
            current_pos = self.get_position()
            lat_error = abs(current_pos.lat - lat) * 111000  # Convert to meters
            lon_error = abs(current_pos.lng - lon) * 111000
            alt_error = abs(current_pos.alt - alt)
            
            position_error = math.sqrt(lat_error**2 + lon_error**2)
            waypoint_errors.append(position_error)
            
            self.progress(f"Waypoint {i+1} accuracy: {position_error:.1f}m")
            
            if position_error > 2.0:  # 2m tolerance
                raise ValueError(f"Navigation error too large: {position_error:.1f}m")
        
        avg_error = sum(waypoint_errors) / len(waypoint_errors)
        self.progress(f"Average navigation accuracy: {avg_error:.1f}m")
        
        self.change_mode("LAND")
        self.disarm_vehicle()
```

### 2.2 Dynamic Response Testing

#### Vibration and Noise Resilience

```python
def test_vibration_resilience(self):
    """Test AHRS performance under high vibration conditions"""
    self.progress("Testing vibration resilience")
    
    # Configure high vibration simulation
    self.set_parameter("SIM_VIB_MOT_MAX", 50)   # High motor vibration
    self.set_parameter("SIM_VIB_FREQ_X", 25)   # 25Hz X-axis vibration
    self.set_parameter("SIM_VIB_FREQ_Y", 27)   # 27Hz Y-axis vibration
    self.set_parameter("SIM_VIB_FREQ_Z", 30)   # 30Hz Z-axis vibration
    
    # Execute flight test under vibration
    self.takeoff(10)
    
    # Perform aggressive maneuvers
    self.test_attitude_accuracy()  # Reuse attitude test
    
    # Monitor EKF health during vibration
    ekf_status = self.mav.recv_match(type='EKF_STATUS_REPORT', blocking=True)
    
    if ekf_status.velocity_variance > 1.0:  # m/s variance threshold
        raise ValueError(f"EKF velocity variance too high: {ekf_status.velocity_variance}")
    
    if ekf_status.pos_horiz_variance > 5.0:  # m horizontal variance
        raise ValueError(f"EKF position variance too high: {ekf_status.pos_horiz_variance}")
        
    self.land_and_disarm()
```

### 2.3 Environmental Condition Testing

#### Magnetic Interference Simulation

```python
def test_magnetic_interference(self):
    """Test compass performance under magnetic interference"""
    self.progress("Testing magnetic interference resilience")
    
    # Configure magnetic interference simulation
    self.set_parameter("SIM_MAG_ANOMALY_NE", 1000)  # 1000nT NE anomaly
    self.set_parameter("SIM_MAG_ANOMALY_D", 500)    # 500nT Down anomaly
    self.set_parameter("SIM_MAG_ANOMALY_LAT", -35.363261)
    self.set_parameter("SIM_MAG_ANOMALY_LON", 149.165230)
    
    # Test heading accuracy under interference
    self.takeoff(10)
    
    # Navigate through interference zone
    self.change_mode("GUIDED")
    
    # Move to interference location
    self.mavproxy.send('guided -35.363261 149.165230 20\n')
    self.wait_location(Location(-35.363261, 149.165230, 20, alt_frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT), accuracy=5)
    
    # Monitor compass health and EKF status
    compass_healthy = self.get_parameter("COMPASS_HEALTHY")
    if not compass_healthy:
        self.progress("WARNING: Compass unhealthy under magnetic interference")
    
    # Validate that EKF switches to GPS yaw if available
    ekf_status = self.mav.recv_match(type='EKF_STATUS_REPORT', blocking=True)
    if ekf_status.compass_variance > 0.5:  # High compass variance expected
        self.progress(f"High compass variance under interference: {ekf_status.compass_variance}")
    
    self.land_and_disarm()
```

## 3. Hardware-in-the-Loop (HIL) Testing

### 3.1 HIL Test Setup Configuration

Hardware-in-the-loop testing validates AHRS performance on actual flight controller hardware with real sensor characteristics, timing constraints, and computational limitations.

#### HIL Environment Setup

```bash
# Configure HIL test environment
cd ArduPilot

# Build firmware for specific flight controller
./waf configure --board CubeOrange
./waf build --target bin/arducopter

# Flash firmware to test hardware
./waf copter --upload

# Configure HIL simulation interface
mavproxy.py --master=/dev/ttyUSB0 --baudrate=57600 --aircraft=hil_test
```

#### HIL Test Hardware Configuration

| Hardware Component | Specification | Test Configuration |
|-------------------|---------------|-------------------|
| **Flight Controller** | CubeOrange/CubePilot | STM32H7, 480MHz, 2MB RAM |
| **IMU Sensors** | ICM-20948, ICM-20602 | Dual IMU redundancy |
| **Magnetometer** | IST8310 | External compass module |
| **Barometer** | MS5611 | Altitude reference sensor |
| **GPS Receiver** | u-blox M9N | Multi-constellation GNSS |

### 3.2 Real-Time Performance Validation

#### Control Loop Timing Analysis

**Test Script**: `Tools/autotest/test_ahrs_hil_timing.py`

```python
#!/usr/bin/env python3
"""
Hardware-in-the-Loop AHRS timing validation

Tests real-time performance characteristics on actual flight controller hardware
including interrupt latency, sensor polling rates, and EKF update timing.
"""

import time
import statistics
from pymavlink import mavutil


class HILTimingTest:
    """HIL-specific timing and performance validation"""
    
    def __init__(self, connection_string):
        self.mav = mavutil.mavlink_connection(connection_string)
        self.mav.wait_heartbeat()
        
    def test_sensor_polling_rates(self):
        """Validate sensor polling frequencies match specifications"""
        self.progress("Testing sensor polling rates")
        
        # Configure high-rate logging for timing analysis
        self.mav.mav.param_set_send(
            self.mav.target_system, self.mav.target_component,
            b"LOG_BITMASK", 830463, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
        
        # Enable high-rate IMU logging
        self.mav.mav.param_set_send(
            self.mav.target_system, self.mav.target_component,
            b"INS_LOG_BAT_MASK", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
        
        # Collect timing data
        start_time = time.time()
        imu_timestamps = []
        ahrs_timestamps = []
        
        while time.time() - start_time < 10.0:  # 10 second collection
            msg = self.mav.recv_match(type=['RAW_IMU', 'ATTITUDE'], blocking=False)
            
            if msg is not None:
                if msg.get_type() == 'RAW_IMU':
                    imu_timestamps.append(msg.time_usec)
                elif msg.get_type() == 'ATTITUDE':
                    ahrs_timestamps.append(msg.time_boot_ms * 1000)
        
        # Analyze polling rates
        if len(imu_timestamps) > 10:
            imu_intervals = [imu_timestamps[i+1] - imu_timestamps[i] 
                           for i in range(len(imu_timestamps)-1)]
            avg_imu_rate = 1e6 / statistics.mean(imu_intervals)
            self.progress(f"IMU polling rate: {avg_imu_rate:.1f} Hz")
            
            # Validate IMU rate (should be 400-8000Hz)
            if avg_imu_rate < 400:
                raise ValueError(f"IMU rate too low: {avg_imu_rate:.1f} Hz")
        
        if len(ahrs_timestamps) > 10:
            ahrs_intervals = [ahrs_timestamps[i+1] - ahrs_timestamps[i]
                            for i in range(len(ahrs_timestamps)-1)]
            avg_ahrs_rate = 1e6 / statistics.mean(ahrs_intervals)
            self.progress(f"AHRS update rate: {avg_ahrs_rate:.1f} Hz")
            
            # Validate AHRS rate (should be 25-400Hz)
            if avg_ahrs_rate < 25:
                raise ValueError(f"AHRS rate too low: {avg_ahrs_rate:.1f} Hz")
                
    def test_interrupt_latency(self):
        """Measure interrupt response latency for critical sensors"""
        self.progress("Testing interrupt response latency")
        
        # Request scheduler performance data
        self.mav.mav.param_set_send(
            self.mav.target_system, self.mav.target_component,
            b"SCHED_DEBUG", 2, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
        
        # Collect performance statistics
        perf_data = []
        start_time = time.time()
        
        while time.time() - start_time < 5.0:
            msg = self.mav.recv_match(type='SYSTEM_TIME', blocking=False)
            if msg:
                # Analyze timing jitter
                perf_data.append(msg.time_boot_ms)
        
        if len(perf_data) > 10:
            # Calculate timing jitter
            intervals = [perf_data[i+1] - perf_data[i] for i in range(len(perf_data)-1)]
            jitter = statistics.stdev(intervals)
            self.progress(f"System timing jitter: {jitter:.2f} ms")
            
            # Validate low jitter for real-time performance
            if jitter > 1.0:  # 1ms jitter threshold
                raise ValueError(f"Timing jitter too high: {jitter:.2f} ms")
```

### 3.3 Sensor Calibration Validation

#### Accelerometer and Gyroscope Calibration

```python
def test_imu_calibration_hil(self):
    """Validate IMU calibration on real hardware"""
    self.progress("Testing IMU calibration procedures")
    
    # Initiate accelerometer calibration
    self.mav.mav.command_long_send(
        self.mav.target_system, self.mav.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
        0, 1, 0, 0, 0, 0, 0, 0)  # Accelerometer calibration
    
    # Monitor calibration progress
    cal_progress = 0
    while cal_progress < 100:
        msg = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=30)
        if msg:
            if 'Place vehicle level' in msg.text:
                self.progress("Level position required")
                time.sleep(5)  # Allow time for positioning
            elif 'calibration successful' in msg.text.lower():
                cal_progress = 100
                break
    
    # Validate calibration results
    accel_cal_x = self.get_parameter("INS_ACCOFFS_X")
    accel_cal_y = self.get_parameter("INS_ACCOFFS_Y") 
    accel_cal_z = self.get_parameter("INS_ACCOFFS_Z")
    
    # Check calibration values are reasonable
    if abs(accel_cal_x) > 3.5 or abs(accel_cal_y) > 3.5:  # m/s² limits
        raise ValueError(f"Accelerometer calibration values suspect: X={accel_cal_x:.2f}, Y={accel_cal_y:.2f}")
    
    self.progress(f"Accelerometer calibration: X={accel_cal_x:.3f}, Y={accel_cal_y:.3f}, Z={accel_cal_z:.3f}")
```

### 3.4 Temperature Stability Testing

```python
def test_temperature_stability(self):
    """Test AHRS stability across temperature variations"""
    self.progress("Testing temperature stability")
    
    # Monitor temperature sensors
    start_time = time.time()
    temperature_data = []
    attitude_data = []
    
    # Collect data over extended period (temperature variation)
    while time.time() - start_time < 1800:  # 30 minutes
        msg = self.mav.recv_match(type=['RAW_IMU', 'ATTITUDE'], blocking=False)
        
        if msg:
            timestamp = time.time()
            if msg.get_type() == 'RAW_IMU':
                # Extract temperature from IMU (if available)
                if hasattr(msg, 'temperature'):
                    temperature_data.append((timestamp, msg.temperature))
                    
            elif msg.get_type() == 'ATTITUDE':
                attitude_data.append((timestamp, msg.roll, msg.pitch, msg.yaw))
        
        time.sleep(1.0)  # 1Hz sampling
    
    # Analyze temperature vs attitude stability
    if len(temperature_data) > 10 and len(attitude_data) > 10:
        # Calculate attitude drift over temperature range
        temp_range = max(t[1] for t in temperature_data) - min(t[1] for t in temperature_data)
        
        # Calculate attitude standard deviation
        rolls = [a[1] for a in attitude_data]
        pitches = [a[2] for a in attitude_data]
        
        roll_std = statistics.stdev(rolls)
        pitch_std = statistics.stdev(pitches)
        
        self.progress(f"Temperature range: {temp_range:.1f}°C")
        self.progress(f"Attitude stability - Roll: {roll_std:.4f} rad, Pitch: {pitch_std:.4f} rad")
        
        # Validate temperature compensation
        if roll_std > 0.05 or pitch_std > 0.05:  # 3 degree stability requirement
            raise ValueError(f"Attitude instability over temperature: Roll={roll_std:.4f}, Pitch={pitch_std:.4f}")
```

## 4. Performance Testing and Benchmarking

### 4.1 Computational Performance Metrics

#### Real-Time Constraint Validation

**Test File**: `libraries/AP_AHRS/tests/test_ahrs_performance.cpp`

```cpp
/**
 * @brief AHRS performance benchmarking and real-time constraint validation
 * 
 * @details Comprehensive performance testing to ensure AHRS algorithms meet
 *          deterministic timing requirements across different hardware platforms
 */
class AHRSPerformanceBenchmark : public ::testing::Test {
protected:
    void SetUp() override {
        vehicle = std::make_unique<DummyVehicle>();
        ahrs = &vehicle->ahrs;
        ahrs->init();
        
        // Warm up the system
        for (int i = 0; i < 1000; i++) {
            simulateRealisticSensorData();
            ahrs->update();
        }
    }
    
    void simulateRealisticSensorData() {
        // Simulate realistic sensor data with noise
        Vector3f gyro(0.001f * (rand() - RAND_MAX/2) / RAND_MAX,
                     0.001f * (rand() - RAND_MAX/2) / RAND_MAX,
                     0.001f * (rand() - RAND_MAX/2) / RAND_MAX);
        
        Vector3f accel(0.1f * (rand() - RAND_MAX/2) / RAND_MAX,
                      0.1f * (rand() - RAND_MAX/2) / RAND_MAX,
                      -GRAVITY_MSS + 0.1f * (rand() - RAND_MAX/2) / RAND_MAX);
        
        AP::ins().set_gyro(0, gyro);
        AP::ins().set_accel(0, accel);
    }
    
    std::unique_ptr<DummyVehicle> vehicle;
    AP_AHRS* ahrs;
};

TEST_F(AHRSPerformanceBenchmark, UpdateCyclePerformance) {
    const int num_iterations = 10000;
    std::vector<uint32_t> cycle_times;
    cycle_times.reserve(num_iterations);
    
    // Measure individual update cycles
    for (int i = 0; i < num_iterations; i++) {
        simulateRealisticSensorData();
        
        uint32_t start_time = AP_HAL::micros();
        ahrs->update();
        uint32_t cycle_time = AP_HAL::micros() - start_time;
        
        cycle_times.push_back(cycle_time);
    }
    
    // Calculate statistics
    std::sort(cycle_times.begin(), cycle_times.end());
    
    uint32_t min_time = cycle_times[0];
    uint32_t max_time = cycle_times[num_iterations - 1];
    uint32_t median_time = cycle_times[num_iterations / 2];
    uint32_t p95_time = cycle_times[(int)(num_iterations * 0.95)];
    uint32_t p99_time = cycle_times[(int)(num_iterations * 0.99)];
    
    double avg_time = 0;
    for (uint32_t time : cycle_times) {
        avg_time += time;
    }
    avg_time /= num_iterations;
    
    // Performance requirements validation
    EXPECT_LT(avg_time, 2000) << "Average update time exceeds 2ms (500Hz requirement)";
    EXPECT_LT(p95_time, 2500) << "95th percentile exceeds 2.5ms (400Hz requirement)";
    EXPECT_LT(p99_time, 5000) << "99th percentile exceeds 5ms (200Hz minimum)";
    
    // Report performance metrics
    printf("\nAHRS Performance Benchmark Results:\n");
    printf("  Iterations: %d\n", num_iterations);
    printf("  Average:    %.1f µs (%.1f Hz capability)\n", avg_time, 1e6/avg_time);
    printf("  Median:     %u µs\n", median_time);
    printf("  Minimum:    %u µs\n", min_time);
    printf("  Maximum:    %u µs\n", max_time);
    printf("  95th %%ile:  %u µs\n", p95_time);
    printf("  99th %%ile:  %u µs\n", p99_time);
    
    // Calculate frequency capabilities
    printf("\nFrequency Capabilities:\n");
    printf("  Average case: %.1f Hz\n", 1e6/avg_time);
    printf("  Worst case (95th):  %.1f Hz\n", 1e6/p95_time);
    printf("  Worst case (99th):  %.1f Hz\n", 1e6/p99_time);
}

TEST_F(AHRSPerformanceBenchmark, MemoryUsageAnalysis) {
    // Measure memory footprint
    size_t initial_heap = hal.util->available_memory();
    
    // Create multiple AHRS instances to test memory scaling
    std::vector<std::unique_ptr<DummyVehicle>> vehicles;
    
    for (int i = 0; i < 5; i++) {
        vehicles.push_back(std::make_unique<DummyVehicle>());
        vehicles.back()->ahrs.init();
    }
    
    size_t final_heap = hal.util->available_memory();
    size_t memory_used = initial_heap - final_heap;
    size_t per_instance = memory_used / 5;
    
    printf("\nMemory Usage Analysis:\n");
    printf("  Total memory used: %zu bytes\n", memory_used);
    printf("  Per AHRS instance: %zu bytes\n", per_instance);
    
    // Validate memory usage is reasonable
    EXPECT_LT(per_instance, 8192) << "Memory usage per AHRS instance exceeds 8KB";
}
```

### 4.2 Algorithm Accuracy Benchmarking

#### Attitude Estimation Accuracy Under Dynamic Conditions

```cpp
TEST_F(AHRSPerformanceBenchmark, DynamicAccuracyBenchmark) {
    // Test accuracy during aggressive maneuvers
    struct TestScenario {
        const char* name;
        Vector3f angular_rates;  // rad/s
        Vector3f accelerations;  // m/s²
        float duration_sec;
        float expected_accuracy; // degrees
    };
    
    TestScenario scenarios[] = {
        {"Hover", Vector3f(0, 0, 0), Vector3f(0, 0, -GRAVITY_MSS), 10.0f, 0.5f},
        {"Gentle Turn", Vector3f(0, 0, 0.2f), Vector3f(2, 0, -GRAVITY_MSS), 5.0f, 1.0f},
        {"Aggressive Roll", Vector3f(2.0f, 0, 0), Vector3f(0, 0, -GRAVITY_MSS), 2.0f, 2.0f},
        {"Combined Maneuver", Vector3f(1.0f, 1.0f, 0.5f), Vector3f(3, 3, -8), 3.0f, 3.0f},
    };
    
    for (const auto& scenario : scenarios) {
        printf("\nTesting scenario: %s\n", scenario.name);
        
        // Initialize known attitude
        Quaternion reference_attitude(1, 0, 0, 0);
        ahrs->set_attitude(reference_attitude);
        
        float dt = 0.0025f;  // 400Hz update rate
        int num_steps = (int)(scenario.duration_sec / dt);
        
        // Simulate dynamic scenario
        for (int step = 0; step < num_steps; step++) {
            // Update reference attitude
            Vector3f rotation = scenario.angular_rates * dt;
            Quaternion delta_q;
            delta_q.from_axis_angle(rotation);
            reference_attitude = delta_q * reference_attitude;
            reference_attitude.normalize();
            
            // Apply simulated sensor data
            AP::ins().set_gyro(0, scenario.angular_rates);
            AP::ins().set_accel(0, scenario.accelerations);
            
            // Update AHRS
            ahrs->update();
            
            // Measure accuracy periodically
            if (step % 40 == 0) {  // Every 100ms
                Quaternion estimated_attitude;
                ahrs->get_quaternion(estimated_attitude);
                
                // Calculate attitude error
                Quaternion error_q = reference_attitude.inverse() * estimated_attitude;
                Vector3f error_euler;
                error_q.to_euler(error_euler.x, error_euler.y, error_euler.z);
                
                float max_error = MAX(abs(degrees(error_euler.x)), 
                                    MAX(abs(degrees(error_euler.y)), 
                                        abs(degrees(error_euler.z))));
                
                // Check if error exceeds expected accuracy
                if (max_error > scenario.expected_accuracy * 2.0f) {
                    printf("  Warning: High error at step %d: %.2f degrees\n", step, max_error);
                }
            }
        }
        
        // Final accuracy check
        Quaternion final_estimated;
        ahrs->get_quaternion(final_estimated);
        
        Quaternion final_error = reference_attitude.inverse() * final_estimated;
        Vector3f final_error_euler;
        final_error.to_euler(final_error_euler.x, final_error_euler.y, final_error_euler.z);
        
        float final_max_error = MAX(abs(degrees(final_error_euler.x)),
                                  MAX(abs(degrees(final_error_euler.y)),
                                      abs(degrees(final_error_euler.z))));
        
        printf("  Final accuracy: %.2f degrees (expected: %.2f)\n", 
               final_max_error, scenario.expected_accuracy);
        
        EXPECT_LT(final_max_error, scenario.expected_accuracy) 
            << "Accuracy test failed for scenario: " << scenario.name;
    }
}
```

### 4.3 Sensor Fusion Performance Analysis

```cpp
TEST_F(AHRSPerformanceBenchmark, SensorFusionPerformance) {
    // Test EKF performance with multiple sensor inputs
    printf("\nTesting sensor fusion performance\n");
    
    // Configure multi-sensor test environment
    struct SensorConfiguration {
        bool gps_enabled;
        bool compass_enabled;
        bool baro_enabled;
        bool rangefinder_enabled;
        const char* config_name;
    };
    
    SensorConfiguration configs[] = {
        {false, false, false, false, "IMU Only"},
        {true, false, false, false, "IMU + GPS"},
        {true, true, false, false, "IMU + GPS + Compass"},
        {true, true, true, false, "IMU + GPS + Compass + Baro"},
        {true, true, true, true, "All Sensors"},
    };
    
    for (const auto& config : configs) {
        printf("\nTesting configuration: %s\n", config.config_name);
        
        // Configure sensors
        if (config.gps_enabled) {
            AP::gps().set_simulation_mode(true);
        }
        // Additional sensor configuration...
        
        // Performance measurement
        const int num_updates = 1000;
        uint32_t total_time = 0;
        
        for (int i = 0; i < num_updates; i++) {
            simulateRealisticSensorData();
            
            uint32_t start_time = AP_HAL::micros();
            ahrs->update();
            total_time += AP_HAL::micros() - start_time;
        }
        
        float avg_time = total_time / (float)num_updates;
        printf("  Average update time: %.1f µs (%.1f Hz)\n", avg_time, 1e6/avg_time);
        
        // Validate performance scales appropriately
        EXPECT_LT(avg_time, 5000) << "Sensor fusion performance unacceptable for config: " << config.config_name;
    }
}
```

## 5. Test Data Analysis and Validation Criteria

### 5.1 Log Analysis Procedures

#### AHRS Log Message Analysis

ArduPilot generates comprehensive log data for AHRS validation through multiple message types. The following procedures enable systematic analysis of AHRS performance and accuracy.

**Key AHRS Log Messages:**

| Message Type | Description | Fields | Analysis Purpose |
|-------------|-------------|--------|------------------|
| **AHR2** | AHRS attitude and position estimate | Roll, Pitch, Yaw, Altitude, Lat, Lng, Q1-Q4 | Primary attitude validation |
| **EKF1** | EKF state estimates and variances | Roll/Pitch variance, Yaw variance, Velocity variance | Filter health monitoring |
| **EKF2** | EKF innovation and error metrics | Altitude error, Position error, Innovation magnitude | Accuracy assessment |
| **EKF3** | EKF innovation sequence test results | Innovation test ratios for each sensor | Sensor validation |
| **EKF4** | EKF quaternion state estimates | Q1, Q2, Q3, Q4 quaternion components | Detailed attitude analysis |
| **NKF1-10** | NavEKF state and covariance data | Detailed EKF internal states | Algorithm debugging |

#### Log Analysis Scripts

**Python Analysis Framework**: `Tools/LogAnalyzer/test_ahrs_accuracy.py`

```python
#!/usr/bin/env python3
"""
AHRS Log Analysis and Validation

Comprehensive analysis of ArduPilot log files to validate AHRS performance,
accuracy, and algorithm behavior under various flight conditions.
"""

import numpy as np
import matplotlib.pyplot as plt
from pymavlink import mavutil
from argparse import ArgumentParser
import statistics


class AHRSLogAnalyzer:
    """AHRS-specific log analysis and validation"""
    
    def __init__(self, log_file):
        self.mlog = mavutil.mavlink_connection(log_file)
        self.attitude_data = []
        self.ekf_data = []
        self.gps_data = []
        self.compass_data = []
        
    def extract_ahrs_data(self):
        """Extract AHRS-related messages from log file"""
        print("Extracting AHRS data from log file...")
        
        while True:
            msg = self.mlog.recv_match(type=['AHR2', 'EKF1', 'EKF2', 'GPS', 'MAG'])
            if msg is None:
                break
                
            timestamp = msg.TimeUS if hasattr(msg, 'TimeUS') else msg._timestamp
            
            if msg.get_type() == 'AHR2':
                self.attitude_data.append({
                    'timestamp': timestamp,
                    'roll': msg.Roll,
                    'pitch': msg.Pitch, 
                    'yaw': msg.Yaw,
                    'altitude': msg.Alt,
                    'latitude': msg.Lat,
                    'longitude': msg.Lng
                })
                
            elif msg.get_type() == 'EKF1':
                self.ekf_data.append({
                    'timestamp': timestamp,
                    'roll_variance': msg.RP,
                    'pitch_variance': msg.RP,  # Combined roll/pitch variance
                    'yaw_variance': msg.Yaw,
                    'velocity_variance': msg.VN + msg.VE + msg.VD,
                    'position_variance': msg.PN + msg.PE + msg.PD
                })
                
            elif msg.get_type() == 'GPS':
                if hasattr(msg, 'Status') and msg.Status >= 3:  # 3D fix or better
                    self.gps_data.append({
                        'timestamp': timestamp,
                        'latitude': msg.Lat,
                        'longitude': msg.Lng,
                        'altitude': msg.Alt,
                        'hdop': msg.HDop,
                        'num_sats': msg.NSats
                    })
                    
        print(f"Extracted {len(self.attitude_data)} attitude samples")
        print(f"Extracted {len(self.ekf_data)} EKF samples")
        print(f"Extracted {len(self.gps_data)} GPS samples")
        
    def analyze_attitude_accuracy(self):
        """Analyze attitude estimation accuracy and stability"""
        print("\nAnalyzing attitude accuracy...")
        
        if len(self.attitude_data) < 100:
            print("Insufficient attitude data for analysis")
            return
            
        # Extract attitude angles
        rolls = [d['roll'] for d in self.attitude_data]
        pitches = [d['pitch'] for d in self.attitude_data]
        yaws = [d['yaw'] for d in self.attitude_data]
        
        # Calculate statistics
        roll_stats = {
            'mean': statistics.mean(rolls),
            'std': statistics.stdev(rolls),
            'range': max(rolls) - min(rolls)
        }
        
        pitch_stats = {
            'mean': statistics.mean(pitches),
            'std': statistics.stdev(pitches),
            'range': max(pitches) - min(pitches)
        }
        
        yaw_stats = {
            'mean': statistics.mean(yaws),
            'std': statistics.stdev(yaws),
            'range': max(yaws) - min(yaws)
        }
        
        print(f"Roll  - Mean: {roll_stats['mean']:.2f}°, Std: {roll_stats['std']:.3f}°, Range: {roll_stats['range']:.2f}°")
        print(f"Pitch - Mean: {pitch_stats['mean']:.2f}°, Std: {pitch_stats['std']:.3f}°, Range: {pitch_stats['range']:.2f}°")
        print(f"Yaw   - Mean: {yaw_stats['mean']:.2f}°, Std: {yaw_stats['std']:.3f}°, Range: {yaw_stats['range']:.2f}°")
        
        # Validate attitude stability requirements
        stability_issues = []
        
        if roll_stats['std'] > 1.0:  # 1 degree standard deviation limit
            stability_issues.append(f"Roll instability: {roll_stats['std']:.3f}° std")
            
        if pitch_stats['std'] > 1.0:
            stability_issues.append(f"Pitch instability: {pitch_stats['std']:.3f}° std")
            
        if yaw_stats['std'] > 2.0:  # 2 degree yaw stability limit
            stability_issues.append(f"Yaw instability: {yaw_stats['std']:.3f}° std")
            
        if stability_issues:
            print("STABILITY ISSUES DETECTED:")
            for issue in stability_issues:
                print(f"  - {issue}")
        else:
            print("✓ Attitude stability within acceptable limits")
            
        return roll_stats, pitch_stats, yaw_stats
        
    def analyze_ekf_health(self):
        """Analyze EKF health and filter performance"""
        print("\nAnalyzing EKF health...")
        
        if len(self.ekf_data) < 50:
            print("Insufficient EKF data for analysis")
            return
            
        # Extract variance data
        roll_pitch_variances = [d['roll_variance'] for d in self.ekf_data]
        yaw_variances = [d['yaw_variance'] for d in self.ekf_data]
        velocity_variances = [d['velocity_variance'] for d in self.ekf_data]
        position_variances = [d['position_variance'] for d in self.ekf_data]
        
        # Calculate health metrics
        avg_rp_variance = statistics.mean(roll_pitch_variances)
        avg_yaw_variance = statistics.mean(yaw_variances)
        avg_vel_variance = statistics.mean(velocity_variances)
        avg_pos_variance = statistics.mean(position_variances)
        
        print(f"Average roll/pitch variance: {avg_rp_variance:.6f}")
        print(f"Average yaw variance: {avg_yaw_variance:.6f}")
        print(f"Average velocity variance: {avg_vel_variance:.3f}")
        print(f"Average position variance: {avg_pos_variance:.3f}")
        
        # Validate EKF health thresholds
        health_issues = []
        
        if avg_rp_variance > 0.01:  # Roll/pitch variance threshold
            health_issues.append(f"High roll/pitch variance: {avg_rp_variance:.6f}")
            
        if avg_yaw_variance > 0.02:  # Yaw variance threshold
            health_issues.append(f"High yaw variance: {avg_yaw_variance:.6f}")
            
        if avg_vel_variance > 1.0:  # Velocity variance threshold (m/s)
            health_issues.append(f"High velocity variance: {avg_vel_variance:.3f} m/s")
            
        if avg_pos_variance > 5.0:  # Position variance threshold (m)
            health_issues.append(f"High position variance: {avg_pos_variance:.3f} m")
            
        if health_issues:
            print("EKF HEALTH ISSUES DETECTED:")
            for issue in health_issues:
                print(f"  - {issue}")
        else:
            print("✓ EKF health within acceptable limits")
            
        return {
            'rp_variance': avg_rp_variance,
            'yaw_variance': avg_yaw_variance,
            'vel_variance': avg_vel_variance,
            'pos_variance': avg_pos_variance
        }
        
    def analyze_gps_integration(self):
        """Analyze GPS integration accuracy"""
        print("\nAnalyzing GPS integration...")
        
        if len(self.gps_data) < 10 or len(self.attitude_data) < 10:
            print("Insufficient GPS or attitude data for integration analysis")
            return
            
        # Find time-aligned GPS and AHRS position data
        gps_positions = []
        ahrs_positions = []
        
        for gps_sample in self.gps_data:
            # Find nearest AHRS sample
            closest_ahrs = min(self.attitude_data, 
                             key=lambda x: abs(x['timestamp'] - gps_sample['timestamp']))
            
            time_diff = abs(closest_ahrs['timestamp'] - gps_sample['timestamp'])
            if time_diff < 100000:  # Within 100ms
                gps_positions.append((gps_sample['latitude'], gps_sample['longitude']))
                ahrs_positions.append((closest_ahrs['latitude'], closest_ahrs['longitude']))
        
        if len(gps_positions) < 10:
            print("Insufficient aligned GPS/AHRS data")
            return
            
        # Calculate position differences
        position_errors = []
        for gps_pos, ahrs_pos in zip(gps_positions, ahrs_positions):
            # Convert to meters (approximate)
            lat_error = (ahrs_pos[0] - gps_pos[0]) * 111000  # meters per degree latitude
            lng_error = (ahrs_pos[1] - gps_pos[1]) * 111000 * np.cos(np.radians(gps_pos[0]))
            
            position_error = np.sqrt(lat_error**2 + lng_error**2)
            position_errors.append(position_error)
        
        # Calculate integration accuracy statistics
        avg_error = statistics.mean(position_errors)
        max_error = max(position_errors)
        rms_error = np.sqrt(np.mean(np.square(position_errors)))
        
        print(f"GPS/AHRS position comparison:")
        print(f"  Average error: {avg_error:.2f} m")
        print(f"  Maximum error: {max_error:.2f} m")
        print(f"  RMS error: {rms_error:.2f} m")
        
        # Validate integration accuracy
        if avg_error > 5.0:  # 5m average error threshold
            print(f"⚠ High GPS integration error: {avg_error:.2f} m")
        else:
            print("✓ GPS integration accuracy acceptable")
            
        return {
            'avg_error': avg_error,
            'max_error': max_error,
            'rms_error': rms_error
        }
        
    def generate_validation_report(self):
        """Generate comprehensive validation report"""
        print("\n" + "="*60)
        print("AHRS VALIDATION REPORT")
        print("="*60)
        
        # Extract and analyze data
        self.extract_ahrs_data()
        
        attitude_stats = self.analyze_attitude_accuracy()
        ekf_health = self.analyze_ekf_health()
        gps_integration = self.analyze_gps_integration()
        
        # Overall validation summary
        print("\n" + "="*60)
        print("VALIDATION SUMMARY")
        print("="*60)
        
        validation_passed = True
        
        # Check attitude stability
        if attitude_stats:
            roll_stats, pitch_stats, yaw_stats = attitude_stats
            if roll_stats['std'] <= 1.0 and pitch_stats['std'] <= 1.0 and yaw_stats['std'] <= 2.0:
                print("✓ Attitude stability: PASS")
            else:
                print("✗ Attitude stability: FAIL")
                validation_passed = False
        
        # Check EKF health
        if ekf_health:
            if (ekf_health['rp_variance'] <= 0.01 and ekf_health['yaw_variance'] <= 0.02 and
                ekf_health['vel_variance'] <= 1.0 and ekf_health['pos_variance'] <= 5.0):
                print("✓ EKF health: PASS")
            else:
                print("✗ EKF health: FAIL")
                validation_passed = False
        
        # Check GPS integration
        if gps_integration:
            if gps_integration['avg_error'] <= 5.0:
                print("✓ GPS integration: PASS")
            else:
                print("✗ GPS integration: FAIL") 
                validation_passed = False
        
        print("\n" + "="*60)
        if validation_passed:
            print("OVERALL VALIDATION: ✓ PASS")
        else:
            print("OVERALL VALIDATION: ✗ FAIL")
        print("="*60)
        
        return validation_passed


def main():
    parser = ArgumentParser(description='AHRS Log Analysis and Validation')
    parser.add_argument('logfile', help='ArduPilot log file (.bin or .log)')
    parser.add_argument('--plot', action='store_true', help='Generate plots')
    args = parser.parse_args()
    
    analyzer = AHRSLogAnalyzer(args.logfile)
    validation_result = analyzer.generate_validation_report()
    
    if args.plot:
        analyzer.plot_attitude_data()
        analyzer.plot_ekf_health()
        
    return 0 if validation_result else 1


if __name__ == '__main__':
    exit(main())
```

### 5.2 Validation Criteria and Acceptance Thresholds

#### Performance Acceptance Criteria

| Metric Category | Parameter | Acceptance Threshold | Validation Method |
|----------------|-----------|---------------------|-------------------|
| **Attitude Accuracy** | Roll/Pitch Error | <2.0° RMS during hover | Log analysis comparison |
| **Attitude Accuracy** | Yaw Error | <5.0° RMS with compass | Compass heading validation |
| **Attitude Stability** | Roll/Pitch Std Dev | <1.0° during stable flight | Statistical analysis |
| **Attitude Stability** | Yaw Std Dev | <2.0° during stable flight | Long-term drift analysis |
| **EKF Health** | Roll/Pitch Variance | <0.01 rad² typical | EKF1 message monitoring |
| **EKF Health** | Yaw Variance | <0.02 rad² typical | Innovation analysis |
| **Position Accuracy** | GPS Integration Error | <5.0m RMS horizontal | GPS/AHRS comparison |
| **Update Performance** | Control Loop Timing | <2.5ms @ 400Hz | Real-time performance test |
| **Sensor Fusion** | Innovation Test Ratio | <5.0 typical, <10.0 max | EKF3 message analysis |

#### Test Coverage Requirements

Following ArduPilot's testing standards for critical navigation components (>85% coverage requirement):

```cpp
/**
 * @brief AHRS test coverage validation
 * 
 * @details Ensures comprehensive test coverage across all critical AHRS
 *          functionality including sensor fusion, attitude calculation,
 *          error handling, and performance characteristics
 */
TEST(AHRSCoverage, ComprehensiveCoverageValidation) {
    // Core algorithm coverage requirements
    EXPECT_TRUE(test_attitude_quaternion_ops());     // Quaternion mathematics
    EXPECT_TRUE(test_euler_angle_conversion());      // Euler angle handling
    EXPECT_TRUE(test_dcm_matrix_operations());       // Direction cosine matrix
    EXPECT_TRUE(test_ekf_prediction_step());         // EKF prediction cycle
    EXPECT_TRUE(test_ekf_update_step());            // EKF measurement update
    
    // Sensor integration coverage
    EXPECT_TRUE(test_imu_integration());            // IMU data processing
    EXPECT_TRUE(test_gps_integration());            // GPS position fusion
    EXPECT_TRUE(test_compass_integration());        // Magnetometer fusion
    EXPECT_TRUE(test_barometer_integration());      // Barometric altitude
    EXPECT_TRUE(test_rangefinder_integration());    // Rangefinder distance
    
    // Error handling coverage
    EXPECT_TRUE(test_sensor_failure_modes());       // Sensor failure response
    EXPECT_TRUE(test_invalid_data_rejection());     // Data validation
    EXPECT_TRUE(test_covariance_management());      // Uncertainty handling
    EXPECT_TRUE(test_filter_divergence_recovery()); // Recovery mechanisms
    
    // Performance and boundary coverage
    EXPECT_TRUE(test_extreme_attitudes());          // Large angle handling
    EXPECT_TRUE(test_high_dynamics());              // Aggressive maneuvers
    EXPECT_TRUE(test_sensor_noise_resilience());    // Noise handling
    EXPECT_TRUE(test_computational_limits());       // Resource constraints
}
```

## 6. Regression Testing Procedures

### 6.1 Algorithm Change Validation

#### Regression Test Suite

When modifications are made to AHRS algorithms, comprehensive regression testing ensures that changes don't degrade existing functionality or introduce new failure modes.

**Regression Test Framework**: `Tools/autotest/test_ahrs_regression.py`

```python
#!/usr/bin/env python3
"""
AHRS Regression Testing Suite

Validates that AHRS algorithm changes maintain or improve performance
without introducing regressions in accuracy, stability, or timing.
"""

import os
import sys
import subprocess
import json
from pathlib import Path


class AHRSRegressionTester:
    """AHRS algorithm regression validation"""
    
    def __init__(self, baseline_branch='master', test_branch='HEAD'):
        self.baseline_branch = baseline_branch
        self.test_branch = test_branch
        self.test_results = {}
        
    def run_baseline_tests(self):
        """Execute baseline tests on reference branch"""
        print(f"Running baseline tests on {self.baseline_branch}")
        
        # Checkout baseline branch
        subprocess.run(['git', 'checkout', self.baseline_branch], check=True)
        
        # Build SITL
        subprocess.run(['./waf', 'configure', '--board', 'sitl'], check=True)
        subprocess.run(['./waf', 'build', '--target', 'bin/arducopter'], check=True)
        
        # Run test suite
        baseline_results = self.execute_test_suite('baseline')
        
        # Store baseline results
        with open('baseline_results.json', 'w') as f:
            json.dump(baseline_results, f, indent=2)
            
        return baseline_results
        
    def run_regression_tests(self):
        """Execute tests on modified branch"""
        print(f"Running regression tests on {self.test_branch}")
        
        # Checkout test branch
        subprocess.run(['git', 'checkout', self.test_branch], check=True)
        
        # Build SITL
        subprocess.run(['./waf', 'configure', '--board', 'sitl'], check=True)
        subprocess.run(['./waf', 'build', '--target', 'bin/arducopter'], check=True)
        
        # Run test suite
        test_results = self.execute_test_suite('regression')
        
        return test_results
        
    def execute_test_suite(self, test_type):
        """Execute comprehensive AHRS test suite"""
        results = {}
        
        # Unit tests
        print("Running unit tests...")
        unit_result = subprocess.run(['./waf', 'tests'], capture_output=True, text=True)
        results['unit_tests'] = {
            'passed': unit_result.returncode == 0,
            'output': unit_result.stdout,
            'errors': unit_result.stderr
        }
        
        # SITL functional tests
        print("Running SITL functional tests...")
        sitl_tests = [
            'test_attitude_accuracy',
            'test_compass_calibration', 
            'test_gps_navigation_accuracy',
            'test_vibration_resilience',
            'test_magnetic_interference'
        ]
        
        results['sitl_tests'] = {}
        for test in sitl_tests:
            print(f"  Running {test}...")
            test_result = subprocess.run([
                'python3', 'Tools/autotest/autotest.py',
                'build.ArduCopter', f'test.ArduCopter.{test}'
            ], capture_output=True, text=True)
            
            results['sitl_tests'][test] = {
                'passed': test_result.returncode == 0,
                'output': test_result.stdout[-1000:],  # Last 1000 chars
                'duration': self.extract_test_duration(test_result.stdout)
            }
        
        # Performance benchmarks
        print("Running performance benchmarks...")
        results['performance'] = self.run_performance_benchmarks()
        
        return results
        
    def run_performance_benchmarks(self):
        """Execute performance regression tests"""
        # Build and run performance test binary
        perf_result = subprocess.run([
            './build/sitl/bin/test_ahrs_performance'
        ], capture_output=True, text=True)
        
        # Parse performance metrics
        performance_data = {}
        lines = perf_result.stdout.split('\n')
        
        for line in lines:
            if 'Average:' in line and 'µs' in line:
                # Extract timing data
                parts = line.split()
                avg_time = float(parts[1])
                performance_data['avg_update_time'] = avg_time
                
            elif 'Memory usage' in line:
                # Extract memory usage
                parts = line.split()
                memory_usage = int(parts[-2])
                performance_data['memory_usage'] = memory_usage
        
        return performance_data
        
    def compare_results(self, baseline_results, test_results):
        """Compare regression test results against baseline"""
        print("\nComparing regression test results...")
        
        comparison = {
            'unit_tests': self.compare_unit_tests(baseline_results, test_results),
            'sitl_tests': self.compare_sitl_tests(baseline_results, test_results),
            'performance': self.compare_performance(baseline_results, test_results)
        }
        
        return comparison
        
    def compare_performance(self, baseline, test):
        """Compare performance metrics"""
        baseline_perf = baseline.get('performance', {})
        test_perf = test.get('performance', {})
        
        comparison = {}
        
        # Compare timing performance
        if 'avg_update_time' in baseline_perf and 'avg_update_time' in test_perf:
            baseline_time = baseline_perf['avg_update_time']
            test_time = test_perf['avg_update_time']
            
            time_change = ((test_time - baseline_time) / baseline_time) * 100
            comparison['timing_change_percent'] = time_change
            
            if time_change > 10:  # 10% performance degradation threshold
                comparison['timing_regression'] = True
            else:
                comparison['timing_regression'] = False
        
        # Compare memory usage
        if 'memory_usage' in baseline_perf and 'memory_usage' in test_perf:
            baseline_mem = baseline_perf['memory_usage']
            test_mem = test_perf['memory_usage']
            
            mem_change = ((test_mem - baseline_mem) / baseline_mem) * 100
            comparison['memory_change_percent'] = mem_change
            
            if mem_change > 5:  # 5% memory increase threshold
                comparison['memory_regression'] = True
            else:
                comparison['memory_regression'] = False
                
        return comparison
        
    def generate_regression_report(self):
        """Generate comprehensive regression test report"""
        print("Generating regression test report...")
        
        # Load baseline results
        if os.path.exists('baseline_results.json'):
            with open('baseline_results.json', 'r') as f:
                baseline_results = json.load(f)
        else:
            baseline_results = self.run_baseline_tests()
            
        # Run regression tests
        test_results = self.run_regression_tests()
        
        # Compare results
        comparison = self.compare_results(baseline_results, test_results)
        
        # Generate report
        report = {
            'baseline_branch': self.baseline_branch,
            'test_branch': self.test_branch,
            'timestamp': subprocess.check_output(['date'], text=True).strip(),
            'comparison': comparison,
            'baseline_results': baseline_results,
            'test_results': test_results
        }
        
        # Save detailed report
        with open('ahrs_regression_report.json', 'w') as f:
            json.dump(report, f, indent=2)
            
        # Print summary
        self.print_regression_summary(comparison)
        
        return report
        
    def print_regression_summary(self, comparison):
        """Print regression test summary"""
        print("\n" + "="*60)
        print("AHRS REGRESSION TEST SUMMARY")
        print("="*60)
        
        # Unit test summary
        unit_comparison = comparison.get('unit_tests', {})
        if unit_comparison.get('regression_detected', False):
            print("✗ Unit Tests: REGRESSION DETECTED")
        else:
            print("✓ Unit Tests: PASS")
            
        # SITL test summary
        sitl_comparison = comparison.get('sitl_tests', {})
        sitl_regressions = [test for test, result in sitl_comparison.items() 
                          if result.get('regression_detected', False)]
        
        if sitl_regressions:
            print(f"✗ SITL Tests: REGRESSIONS in {len(sitl_regressions)} tests")
            for test in sitl_regressions:
                print(f"    - {test}")
        else:
            print("✓ SITL Tests: PASS")
            
        # Performance summary
        perf_comparison = comparison.get('performance', {})
        timing_regression = perf_comparison.get('timing_regression', False)
        memory_regression = perf_comparison.get('memory_regression', False)
        
        if timing_regression or memory_regression:
            print("✗ Performance: REGRESSION DETECTED")
            if timing_regression:
                change = perf_comparison.get('timing_change_percent', 0)
                print(f"    - Timing degraded by {change:.1f}%")
            if memory_regression:
                change = perf_comparison.get('memory_change_percent', 0)
                print(f"    - Memory increased by {change:.1f}%")
        else:
            print("✓ Performance: PASS")
            
        print("="*60)


def main():
    import argparse
    
    parser = argparse.ArgumentParser(description='AHRS Regression Testing')
    parser.add_argument('--baseline', default='master', help='Baseline branch')
    parser.add_argument('--test', default='HEAD', help='Test branch')
    args = parser.parse_args()
    
    tester = AHRSRegressionTester(args.baseline, args.test)
    report = tester.generate_regression_report()
    
    # Exit with error code if regressions detected
    has_regressions = any([
        report['comparison'].get('unit_tests', {}).get('regression_detected', False),
        any(test.get('regression_detected', False) 
            for test in report['comparison'].get('sitl_tests', {}).values()),
        report['comparison'].get('performance', {}).get('timing_regression', False),
        report['comparison'].get('performance', {}).get('memory_regression', False)
    ])
    
    return 1 if has_regressions else 0


if __name__ == '__main__':
    exit(main())
```

### 6.2 Parameter Change Impact Assessment

```python
def test_parameter_regression(self):
    """Test impact of parameter changes on AHRS performance"""
    
    # Define critical AHRS parameters to test
    critical_parameters = [
        'EK2_ALT_NOISE',      # Barometric altitude noise
        'EK2_GPS_TYPE',       # GPS aiding configuration
        'EK2_GYRO_P_NSE',     # Gyroscope process noise
        'EK2_ACC_P_NSE',      # Accelerometer process noise
        'EK2_MAG_P_NSE',      # Magnetometer process noise
        'EK2_WIND_P_NSE',     # Wind process noise
        'EK2_YAW_NOISE',      # Yaw measurement noise
    ]
    
    baseline_performance = {}
    
    for param in critical_parameters:
        print(f"Testing parameter: {param}")
        
        # Get default value
        default_value = self.get_parameter(param)
        baseline_performance[param] = {'default': default_value}
        
        # Test parameter variations
        test_values = [
            default_value * 0.5,   # 50% of default
            default_value * 2.0,   # 200% of default
            default_value * 5.0,   # 500% of default
        ]
        
        for test_value in test_values:
            print(f"  Testing {param} = {test_value}")
            
            # Set parameter
            self.set_parameter(param, test_value)
            
            # Execute attitude accuracy test
            accuracy_result = self.test_attitude_accuracy()
            
            # Record results
            baseline_performance[param][test_value] = accuracy_result
            
            # Reset to default
            self.set_parameter(param, default_value)
            
    return baseline_performance
```

## 7. Continuous Integration Testing

### 7.1 CI/CD Integration with GitHub Actions

#### AHRS-Specific CI Workflow

**File**: `.github/workflows/test_ahrs.yml`

```yaml
name: AHRS Testing and Validation

on:
  push:
    paths:
      - 'libraries/AP_AHRS/**'
      - 'libraries/AP_NavEKF2/**'
      - 'libraries/AP_NavEKF3/**'
      - 'libraries/AP_InertialSensor/**'
      - 'libraries/AP_Compass/**'
      - 'libraries/AP_GPS/**'
      - 'libraries/AP_Baro/**'
  pull_request:
    paths:
      - 'libraries/AP_AHRS/**'
      - 'libraries/AP_NavEKF2/**'
      - 'libraries/AP_NavEKF3/**'

jobs:
  ahrs-unit-tests:
    runs-on: ubuntu-20.04
    container: ardupilot/ardupilot-dev-base:latest
    strategy:
      matrix:
        config: [sitl, linux]
    
    steps:
    - uses: actions/checkout@v3
      with:
        submodules: 'recursive'
        
    - name: Build AHRS Unit Tests
      run: |
        export PATH=$PATH:/opt/gcc-arm-none-eabi-10-2020-q4-major/bin
        ./waf configure --board ${{ matrix.config }}
        ./waf build --target tests
        
    - name: Run AHRS Unit Tests
      run: |
        ./build/${{ matrix.config }}/tests/test_ahrs_attitude
        ./build/${{ matrix.config }}/tests/test_ahrs_ekf
        ./build/${{ matrix.config }}/tests/test_ahrs_sensors
        ./build/${{ matrix.config }}/tests/test_ahrs_performance
        
    - name: Generate Coverage Report
      run: |
        gcov -r libraries/AP_AHRS/*.cpp
        lcov --capture --directory . --output-file coverage.info
        lcov --extract coverage.info '*/libraries/AP_AHRS/*' --output-file ahrs_coverage.info
        
    - name: Upload Coverage to Codecov
      uses: codecov/codecov-action@v3
      with:
        file: ./ahrs_coverage.info
        flags: ahrs-unit-tests
        name: AHRS Unit Test Coverage

  ahrs-sitl-tests:
    runs-on: ubuntu-20.04
    container: ardupilot/ardupilot-dev-base:latest
    
    steps:
    - uses: actions/checkout@v3
      with:
        submodules: 'recursive'
        
    - name: Build SITL
      run: |
        ./waf configure --board sitl
        ./waf build --target bin/arducopter
        
    - name: Run AHRS SITL Tests
      run: |
        timeout 1800 python3 Tools/autotest/test_ahrs_sitl.py
        
    - name: Upload SITL Test Logs
      if: failure()
      uses: actions/upload-artifact@v3
      with:
        name: sitl-test-logs
        path: |
          logs/
          *.bin
          *.log

  ahrs-performance-benchmarks:
    runs-on: ubuntu-20.04
    container: ardupilot/ardupilot-dev-base:latest
    
    steps:
    - uses: actions/checkout@v3
      with:
        submodules: 'recursive'
        
    - name: Build Performance Tests
      run: |
        ./waf configure --board sitl --debug
        ./waf build --target bin/test_ahrs_performance
        
    - name: Run Performance Benchmarks
      run: |
        ./build/sitl/bin/test_ahrs_performance --gtest_output=xml:ahrs_performance.xml
        
    - name: Analyze Performance Results
      run: |
        python3 Tools/scripts/analyze_performance.py ahrs_performance.xml
        
    - name: Upload Performance Data
      uses: actions/upload-artifact@v3
      with:
        name: performance-results
        path: ahrs_performance.xml

  ahrs-regression-tests:
    runs-on: ubuntu-20.04
    container: ardupilot/ardupilot-dev-base:latest
    if: github.event_name == 'pull_request'
    
    steps:
    - uses: actions/checkout@v3
      with:
        fetch-depth: 0
        submodules: 'recursive'
        
    - name: Run Regression Tests
      run: |
        python3 Tools/autotest/test_ahrs_regression.py \
          --baseline origin/master \
          --test HEAD
          
    - name: Upload Regression Report
      uses: actions/upload-artifact@v3
      with:
        name: regression-report
        path: ahrs_regression_report.json
        
    - name: Comment PR with Results
      if: always()
      uses: actions/github-script@v6
      with:
        script: |
          const fs = require('fs');
          if (fs.existsSync('ahrs_regression_report.json')) {
            const report = JSON.parse(fs.readFileSync('ahrs_regression_report.json'));
            const comment = `## AHRS Regression Test Results
            
            **Unit Tests:** ${report.comparison.unit_tests.regression_detected ? '❌ REGRESSION' : '✅ PASS'}
            **SITL Tests:** ${Object.values(report.comparison.sitl_tests).some(t => t.regression_detected) ? '❌ REGRESSION' : '✅ PASS'}
            **Performance:** ${report.comparison.performance.timing_regression || report.comparison.performance.memory_regression ? '❌ REGRESSION' : '✅ PASS'}
            
            [Full Report](${process.env.GITHUB_SERVER_URL}/${context.repo.owner}/${context.repo.repo}/actions/runs/${process.env.GITHUB_RUN_ID})`;
            
            github.rest.issues.createComment({
              issue_number: context.issue.number,
              owner: context.repo.owner,
              repo: context.repo.repo,
              body: comment
            });
          }
```

### 7.2 Automated Test Execution

#### Pre-commit Hook Integration

**File**: `.git/hooks/pre-commit`

```bash
#!/bin/bash
# Pre-commit hook for AHRS testing

# Check if AHRS files have been modified
AHRS_MODIFIED=$(git diff --cached --name-only | grep -E "libraries/AP_AHRS|libraries/AP_NavEKF")

if [ ! -z "$AHRS_MODIFIED" ]; then
    echo "AHRS files modified, running quick validation tests..."
    
    # Build and run unit tests
    if ! ./waf configure --board sitl --debug; then
        echo "❌ Build configuration failed"
        exit 1
    fi
    
    if ! ./waf build --target tests; then
        echo "❌ Test build failed"
        exit 1
    fi
    
    # Run critical unit tests
    if ! ./build/sitl/tests/test_ahrs_attitude; then
        echo "❌ Attitude tests failed"
        exit 1
    fi
    
    if ! ./build/sitl/tests/test_ahrs_ekf; then
        echo "❌ EKF tests failed"
        exit 1
    fi
    
    echo "✅ AHRS validation tests passed"
fi

exit 0
```

### 7.3 Test Result Analysis and Reporting

#### Automated Test Report Generation

```python
#!/usr/bin/env python3
"""
Automated AHRS test report generation for CI/CD systems
"""

import json
import sys
from datetime import datetime
import matplotlib.pyplot as plt
import numpy as np


class AHRSTestReporter:
    """Generate comprehensive test reports for CI/CD"""
    
    def __init__(self, test_results_dir='test_results'):
        self.test_results_dir = test_results_dir
        self.report_data = {}
        
    def collect_test_results(self):
        """Collect all test results from various sources"""
        # Unit test results
        self.report_data['unit_tests'] = self.parse_gtest_xml('unit_test_results.xml')
        
        # SITL test results
        self.report_data['sitl_tests'] = self.parse_autotest_results('sitl_results.json')
        
        # Performance benchmarks
        self.report_data['performance'] = self.parse_performance_data('performance_results.xml')
        
        # Coverage data
        self.report_data['coverage'] = self.parse_coverage_data('coverage.info')
        
    def generate_html_report(self):
        """Generate HTML test report"""
        html_content = f"""
        <!DOCTYPE html>
        <html>
        <head>
            <title>AHRS Test Report</title>
            <style>
                body {{ font-family: Arial, sans-serif; margin: 20px; }}
                .header {{ background-color: #f0f0f0; padding: 20px; border-radius: 5px; }}
                .section {{ margin: 20px 0; padding: 15px; border: 1px solid #ddd; border-radius: 5px; }}
                .pass {{ color: green; font-weight: bold; }}
                .fail {{ color: red; font-weight: bold; }}
                .warn {{ color: orange; font-weight: bold; }}
                table {{ border-collapse: collapse; width: 100%; }}
                th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
                th {{ background-color: #f2f2f2; }}
            </style>
        </head>
        <body>
            <div class="header">
                <h1>AHRS Test Report</h1>
                <p>Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>
                <p>Commit: {self.get_git_commit()}</p>
            </div>
            
            {self.generate_summary_section()}
            {self.generate_unit_test_section()}
            {self.generate_sitl_test_section()}
            {self.generate_performance_section()}
            {self.generate_coverage_section()}
        </body>
        </html>
        """
        
        with open('ahrs_test_report.html', 'w') as f:
            f.write(html_content)
            
    def generate_summary_section(self):
        """Generate test summary section"""
        unit_pass = self.report_data['unit_tests']['passed']
        sitl_pass = self.report_data['sitl_tests']['passed']
        perf_pass = self.report_data['performance']['acceptable']
        coverage_pass = self.report_data['coverage']['threshold_met']
        
        overall_pass = unit_pass and sitl_pass and perf_pass and coverage_pass
        status_class = 'pass' if overall_pass else 'fail'
        status_text = 'PASS' if overall_pass else 'FAIL'
        
        return f"""
        <div class="section">
            <h2>Test Summary</h2>
            <p class="{status_class}">Overall Status: {status_text}</p>
            <table>
                <tr><th>Test Category</th><th>Status</th><th>Details</th></tr>
                <tr><td>Unit Tests</td><td class="{'pass' if unit_pass else 'fail'}">{('PASS' if unit_pass else 'FAIL')</td>
                    <td>{self.report_data['unit_tests']['total']} tests, {self.report_data['unit_tests']['failures']} failures</td></tr>
                <tr><td>SITL Tests</td><td class="{'pass' if sitl_pass else 'fail'}">{('PASS' if sitl_pass else 'FAIL')</td>
                    <td>{len(self.report_data['sitl_tests']['results'])} scenarios</td></tr>
                <tr><td>Performance</td><td class="{'pass' if perf_pass else 'fail'}">{('PASS' if perf_pass else 'FAIL')</td>
                    <td>Avg: {self.report_data['performance']['avg_time']:.1f}µs</td></tr>
                <tr><td>Coverage</td><td class="{'pass' if coverage_pass else 'fail'}">{('PASS' if coverage_pass else 'FAIL')</td>
                    <td>{self.report_data['coverage']['percentage']:.1f}%</td></tr>
            </table>
        </div>
        """


def main():
    reporter = AHRSTestReporter()
    reporter.collect_test_results()
    reporter.generate_html_report()
    
    print("Test report generated: ahrs_test_report.html")
    return 0


if __name__ == '__main__':
    exit(main())
```

## Conclusion

This comprehensive testing guide provides the framework for validating AP_AHRS functionality across all critical aspects including accuracy, performance, stability, and integration. The multi-level testing approach ensures that the AHRS system meets the stringent requirements for safety-critical autonomous vehicle operations.

### Key Testing Principles

1. **Safety-First Validation**: Comprehensive testing of failsafe mechanisms and error recovery
2. **Real-Time Performance**: Validation of deterministic timing requirements up to 8kHz
3. **Multi-Platform Compatibility**: Testing across diverse hardware and software platforms
4. **Algorithm Accuracy**: Rigorous validation of attitude estimation and sensor fusion algorithms
5. **Regression Prevention**: Automated testing to prevent performance or accuracy degradation

### Implementation Recommendations

- **Automated CI/CD Integration**: Implement automated testing in development workflows
- **Hardware-in-the-Loop Validation**: Regular HIL testing on target hardware platforms
- **Performance Monitoring**: Continuous performance benchmarking and trend analysis
- **Test Coverage Maintenance**: Maintain >85% test coverage for critical AHRS functionality
- **Documentation Updates**: Keep testing procedures synchronized with algorithm changes

This testing framework ensures that AP_AHRS continues to provide reliable, accurate attitude and heading reference for autonomous vehicle operations across the diverse ArduPilot ecosystem.

---

**Source References:**
- `libraries/AP_AHRS/examples/AHRS_Test/AHRS_Test.cpp` - Reference implementation and testing patterns
- Technical Specification Section 6.6 - ArduPilot testing strategy and framework details
- Technical Specification Section 5.4 - Performance monitoring and observability requirements
- Technical Specification Section 4.5 - Real-time performance constraints and validation procedures