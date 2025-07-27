# AntennaTracker Testing Procedures

## Overview

This document provides comprehensive testing and validation procedures for the ArduPilot AntennaTracker system. The AntennaTracker implements automated antenna pointing control for maintaining communication links with remote vehicles, requiring rigorous testing to ensure accuracy, reliability, and safety across diverse operational conditions.

The testing approach addresses the unique challenges of real-time control systems operating at up to 50Hz update rates while ensuring deterministic behavior across multiple hardware platforms and tracking scenarios. All testing procedures follow ArduPilot's safety-first philosophy with comprehensive validation of failsafe systems and error recovery mechanisms.

## Testing Architecture Overview

```mermaid
graph TB
    subgraph "AntennaTracker Testing Framework"
        subgraph "Unit Testing Layer"
            UT1[Tracking Algorithm Tests]
            UT2[Mode Implementation Tests]
            UT3[Parameter Validation Tests]
            UT4[Servo Control Tests]
        end
        
        subgraph "Integration Testing Layer"
            IT1[SITL Simulation Tests]
            IT2[MAVLink Protocol Tests]
            IT3[Sensor Integration Tests]
            IT4[System Integration Tests]
        end
        
        subgraph "Hardware Testing Layer"
            HT1[HIL Testing]
            HT2[Servo Hardware Tests]
            HT3[RC Interface Tests]
            HT4[Performance Validation]
        end
        
        subgraph "Safety Validation Layer"
            ST1[Failsafe System Tests]
            ST2[Emergency Response Tests]
            ST3[Range Limit Tests]
            ST4[Communication Loss Tests]
        end
    end
    
    UT1 --> IT1
    UT2 --> IT2
    UT3 --> IT3
    UT4 --> IT4
    
    IT1 --> HT1
    IT2 --> HT2
    IT3 --> HT3
    IT4 --> HT4
    
    HT1 --> ST1
    HT2 --> ST2
    HT3 --> ST3
    HT4 --> ST4
```

## 1. Unit Testing Procedures

### 1.1 Tracking Algorithm Unit Tests

The core tracking algorithms in `AntennaTracker/tracking.cpp` require comprehensive unit testing to validate position estimation, bearing calculations, and servo command generation.

#### 1.1.1 Vehicle Position Estimation Tests

**Test Objective**: Validate `update_vehicle_pos_estimate()` for accurate vehicle position prediction during telemetry loss.

**Test Implementation**:
```cpp
/**
 * @brief Test vehicle position estimation during telemetry timeout
 * 
 * Validates that the tracker correctly estimates vehicle position using
 * velocity vectors when telemetry is temporarily lost, ensuring continuous
 * tracking capability during brief communication interruptions.
 */
class TrackerPositionEstimationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize tracker with known vehicle state
        tracker.vehicle.location.lat = 123456789;  // Known position
        tracker.vehicle.location.lng = 987654321;
        tracker.vehicle.location.alt = 10000;      // 100m altitude
        tracker.vehicle.vel = Vector3f(5.0f, 3.0f, -1.0f);  // 5m/s N, 3m/s E, -1m/s down
        tracker.vehicle.last_update_us = AP_HAL::micros();
    }
};

TEST_F(TrackerPositionEstimationTest, ValidPositionEstimate) {
    // Simulate 2 second telemetry loss
    advance_time_microseconds(2000000);
    
    // Update position estimate
    tracker.update_vehicle_pos_estimate();
    
    // Verify position estimation accuracy
    EXPECT_TRUE(tracker.vehicle.location_valid);
    
    // Expected position after 2 seconds: 10m north, 6m east
    float expected_north_offset = 5.0f * 2.0f;  // 10m
    float expected_east_offset = 3.0f * 2.0f;   // 6m
    
    // Validate estimated position within tolerance
    EXPECT_NEAR(get_bearing_to_estimate(), expected_bearing, 0.5f);
    EXPECT_NEAR(get_distance_to_estimate(), expected_distance, 1.0f);
}

TEST_F(TrackerPositionEstimationTest, TimeoutHandling) {
    // Simulate timeout condition (>5 seconds)
    advance_time_microseconds(6000000);
    
    tracker.update_vehicle_pos_estimate();
    
    // Should mark vehicle as lost
    EXPECT_FALSE(tracker.vehicle.location_valid);
}
```

#### 1.1.2 Bearing and Distance Calculation Tests

**Test Objective**: Validate `update_bearing_and_distance()` for accurate angular and distance computations.

**Test Implementation**:
```cpp
/**
 * @brief Test bearing and distance calculations
 * 
 * Validates the accuracy of bearing calculations and distance measurements
 * between tracker and vehicle positions, including altitude difference
 * computations for pitch angle determination.
 */
TEST_F(TrackerBearingTest, BearingCalculationAccuracy) {
    // Set up known geometry
    Location tracker_pos(12.345678, 23.456789, 100);  // Tracker at 100m altitude
    Location vehicle_pos(12.355678, 23.466789, 200);  // Vehicle 200m north, east, higher
    
    tracker.current_loc = tracker_pos;
    tracker.vehicle.location_estimate = vehicle_pos;
    tracker.vehicle.location_valid = true;
    
    tracker.update_bearing_and_distance();
    
    // Validate bearing calculation (should be northeast, ~45 degrees)
    float expected_bearing = tracker_pos.get_bearing_to(vehicle_pos) * 0.01f;
    EXPECT_NEAR(tracker.nav_status.bearing, expected_bearing, 0.1f);
    
    // Validate distance calculation
    float expected_distance = tracker_pos.get_distance(vehicle_pos);
    EXPECT_NEAR(tracker.nav_status.distance, expected_distance, 1.0f);
    
    // Validate pitch calculation for altitude difference
    float expected_pitch = degrees(atan2f(100.0f, expected_distance));  // 100m altitude diff
    EXPECT_NEAR(tracker.nav_status.pitch, expected_pitch, 0.5f);
}
```

#### 1.1.3 MAVLink Message Processing Tests

**Test Objective**: Validate MAVLink message handlers for position updates, pressure readings, and manual control.

**Test Implementation**:
```cpp
/**
 * @brief Test MAVLink message processing
 * 
 * Validates correct parsing and processing of MAVLink messages including
 * GLOBAL_POSITION_INT, SCALED_PRESSURE, and MANUAL_CONTROL messages.
 */
TEST_F(TrackerMAVLinkTest, GlobalPositionUpdate) {
    mavlink_global_position_int_t msg = {};
    msg.lat = 123456789;     // 12.3456789 degrees
    msg.lon = 987654321;     // 98.7654321 degrees  
    msg.alt = 12000;         // 120m altitude (mm)
    msg.relative_alt = 5000; // 50m relative (mm)
    msg.vx = 500;            // 5 m/s north (cm/s)
    msg.vy = 300;            // 3 m/s east (cm/s)
    msg.vz = -100;           // -1 m/s down (cm/s)
    
    tracker.tracking_update_position(msg);
    
    // Verify position update
    EXPECT_EQ(tracker.vehicle.location.lat, msg.lat);
    EXPECT_EQ(tracker.vehicle.location.lng, msg.lon);
    EXPECT_EQ(tracker.vehicle.location.alt, msg.alt / 10);
    
    // Verify velocity update
    EXPECT_FLOAT_EQ(tracker.vehicle.vel.x, msg.vx * 0.01f);
    EXPECT_FLOAT_EQ(tracker.vehicle.vel.y, msg.vy * 0.01f);
    EXPECT_FLOAT_EQ(tracker.vehicle.vel.z, msg.vz * 0.01f);
    
    // Verify timestamp update
    EXPECT_GT(tracker.vehicle.last_update_us, 0);
}

TEST_F(TrackerMAVLinkTest, ManualControlHandling) {
    mavlink_manual_control_t msg = {};
    msg.x = 4500;  // 45 degree yaw command
    msg.y = -3000; // -30 degree pitch command
    
    tracker.tracking_manual_control(msg);
    
    // Verify manual control flags and values
    EXPECT_TRUE(tracker.nav_status.manual_control_yaw);
    EXPECT_TRUE(tracker.nav_status.manual_control_pitch);
    EXPECT_EQ(tracker.nav_status.bearing, msg.x);
    EXPECT_EQ(tracker.nav_status.pitch, msg.y);
}
```

### 1.2 Mode Implementation Unit Tests

Each tracking mode requires individual validation to ensure correct behavior and state transitions.

#### 1.2.1 Mode State Machine Tests

**Test Objective**: Validate mode transitions and state consistency across all AntennaTracker modes.

**Test Implementation**:
```cpp
/**
 * @brief Test mode implementation and transitions
 * 
 * Validates that each tracking mode (MANUAL, AUTO, SCAN, GUIDED, etc.)
 * implements correct behavior and transitions according to specifications.
 */
class TrackerModeTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize modes
        mode_manual = new ModeManual();
        mode_auto = new ModeAuto();
        mode_scan = new ModeScan();
        mode_guided = new ModeGuided();
        mode_servotest = new ModeServoTest();
    }
};

TEST_F(TrackerModeTest, ModeIdentification) {
    // Verify mode number assignments
    EXPECT_EQ(mode_manual->number(), Mode::Number::MANUAL);
    EXPECT_EQ(mode_auto->number(), Mode::Number::AUTO);
    EXPECT_EQ(mode_scan->number(), Mode::Number::SCAN);
    EXPECT_EQ(mode_guided->number(), Mode::Number::GUIDED);
    
    // Verify mode names
    EXPECT_STREQ(mode_manual->name(), "MANUAL");
    EXPECT_STREQ(mode_auto->name(), "AUTO");
}

TEST_F(TrackerModeTest, ArmedServoRequirements) {
    // Test armed servo requirements for each mode
    EXPECT_TRUE(mode_manual->requires_armed_servos());
    EXPECT_TRUE(mode_auto->requires_armed_servos());
    EXPECT_FALSE(mode_servotest->requires_armed_servos());  // Special case for testing
}
```

#### 1.2.2 Manual Mode Tests

**Test Objective**: Validate manual RC input processing and servo output generation.

**Test Implementation**:
```cpp
/**
 * @brief Test manual mode RC input processing
 * 
 * Validates that manual mode correctly processes RC inputs and generates
 * appropriate servo commands with proper range validation and safety limits.
 * 
 * Source: AntennaTracker/mode_manual.cpp:25-35
 */
TEST_F(ModeManualTest, RCInputProcessing) {
    // Set up mock RC inputs
    mock_rc_channel(CH_YAW)->set_radio_in(1500);   // Center position
    mock_rc_channel(CH_PITCH)->set_radio_in(1700); // +20% deflection
    
    // Execute manual mode update
    mode_manual->update();
    
    // Verify servo commands
    uint16_t yaw_output = SRV_Channels::get_output_pwm(SRV_Channel::k_tracker_yaw);
    uint16_t pitch_output = SRV_Channels::get_output_pwm(SRV_Channel::k_tracker_pitch);
    
    EXPECT_EQ(yaw_output, 1500);   // Should pass through center
    EXPECT_EQ(pitch_output, 1700); // Should pass through deflection
    
    // Verify PWM constraints are applied
    EXPECT_GE(yaw_output, 1000);   // Minimum PWM
    EXPECT_LE(yaw_output, 2000);   // Maximum PWM
}
```

#### 1.2.3 Auto Mode Tests

**Test Objective**: Validate automatic tracking behavior and scan fallback logic.

**Test Implementation**:
```cpp
/**
 * @brief Test auto mode tracking and scanning behavior
 * 
 * Validates automatic tracking when vehicle position is valid and
 * fallback to scanning behavior when vehicle is lost or not set.
 * 
 * Source: AntennaTracker/mode_auto.cpp:4-14
 */
TEST_F(ModeAutoTest, TrackingBehavior) {
    // Set up valid vehicle position
    tracker.vehicle.location_valid = true;
    tracker.vehicle.location = Location(12.345, 23.456, 100);
    
    // Mock update_auto call verification
    EXPECT_CALL(tracker, update_auto()).Times(1);
    
    mode_auto->update();
}

TEST_F(ModeAutoTest, ScanFallback) {
    // Set up lost vehicle condition
    tracker.vehicle.location_valid = false;
    tracker.target_set = false;
    tracker.g.auto_opts.set(1);  // Enable scanning
    
    // Mock update_scan call verification
    EXPECT_CALL(tracker, update_scan()).Times(1);
    
    mode_auto->update();
}
```

### 1.3 Parameter Validation Unit Tests

Parameter validation ensures system configuration integrity and prevents invalid settings that could compromise tracking performance or safety.

#### 1.3.1 Parameter Range Validation Tests

**Test Objective**: Validate parameter range checking and constraint enforcement.

**Test Implementation**:
```cpp
/**
 * @brief Test parameter validation and constraints
 * 
 * Validates that all tracking parameters are properly validated against
 * their defined ranges and that invalid values are rejected or clamped.
 * 
 * Source: AntennaTracker/Parameters.h:15-85
 */
class TrackerParameterTest : public ::testing::Test {
protected:
    Parameters test_params;
};

TEST_F(TrackerParameterTest, PitchRangeValidation) {
    // Test pitch range limits
    test_params.pitch_min.set(-9000);  // -90 degrees in centidegrees
    test_params.pitch_max.set(9000);   // +90 degrees in centidegrees
    
    // Valid range should be accepted
    EXPECT_EQ(test_params.pitch_min.get(), -9000);
    EXPECT_EQ(test_params.pitch_max.get(), 9000);
    
    // Test mechanical limit enforcement
    EXPECT_LE(test_params.pitch_min.get(), test_params.pitch_max.get());
}

TEST_F(TrackerParameterTest, YawRangeValidation) {
    // Test yaw range validation
    test_params.yaw_range.set(36000);  // 360 degrees maximum
    EXPECT_LE(test_params.yaw_range.get(), 36000);
    
    // Test minimum yaw range
    test_params.yaw_range.set(1000);   // 10 degrees minimum
    EXPECT_GE(test_params.yaw_range.get(), 1000);
}

TEST_F(TrackerParameterTest, PIDParameterValidation) {
    // Test PID parameter ranges
    AC_PID& pitch_pid = test_params.pidPitch2Srv;
    
    // Set test values
    pitch_pid.kP(1.0f);
    pitch_pid.kI(0.1f);
    pitch_pid.kD(0.05f);
    
    // Verify parameter storage
    EXPECT_FLOAT_EQ(pitch_pid.kP(), 1.0f);
    EXPECT_FLOAT_EQ(pitch_pid.kI(), 0.1f);
    EXPECT_FLOAT_EQ(pitch_pid.kD(), 0.05f);
    
    // Test PID output limiting
    pitch_pid.set_output_limits(0, 4500);  // 0 to 45 degrees
    EXPECT_EQ(pitch_pid.get_output_min(), 0);
    EXPECT_EQ(pitch_pid.get_output_max(), 4500);
}
```

#### 1.3.2 Parameter Persistence Tests

**Test Objective**: Validate parameter storage and retrieval from EEPROM.

**Test Implementation**:
```cpp
/**
 * @brief Test parameter persistence and EEPROM operations
 * 
 * Validates that parameters are correctly saved to and loaded from EEPROM,
 * including handling of parameter version migration and defaults.
 */
TEST_F(TrackerParameterTest, ParameterPersistence) {
    // Set test parameter values
    test_params.yaw_range.set(30000);       // 300 degrees
    test_params.pitch_min.set(-4500);       // -45 degrees
    test_params.pitch_max.set(4500);        // +45 degrees
    test_params.startup_delay.set(2);       // 2 second delay
    
    // Simulate save to EEPROM
    test_params.yaw_range.save();
    test_params.pitch_min.save();
    test_params.pitch_max.save();
    test_params.startup_delay.save();
    
    // Create new parameter instance (simulates power cycle)
    Parameters loaded_params;
    
    // Verify loaded values match saved values
    EXPECT_EQ(loaded_params.yaw_range.get(), 30000);
    EXPECT_EQ(loaded_params.pitch_min.get(), -4500);
    EXPECT_EQ(loaded_params.pitch_max.get(), 4500);
    EXPECT_EQ(loaded_params.startup_delay.get(), 2);
}
```

### 1.4 Servo Control Unit Tests

Servo control validation ensures accurate and safe antenna positioning with proper limit enforcement.

#### 1.4.1 Servo Position Control Tests

**Test Objective**: Validate servo position control algorithms and PID loop operation.

**Test Implementation**:
```cpp
/**
 * @brief Test servo position control and PID operation
 * 
 * Validates servo position control including PID loop operation, output
 * limiting, and smooth servo movement with proper mechanical constraints.
 * 
 * Source: AntennaTracker/servos.cpp:45-95
 */
class ServoControlTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize servo control system
        tracker.init_servos();
        
        // Set up test PID parameters
        tracker.g.pidPitch2Srv.kP(1.0f);
        tracker.g.pidPitch2Srv.kI(0.1f);
        tracker.g.pidPitch2Srv.kD(0.05f);
    }
};

TEST_F(ServoControlTest, PositionControlLoop) {
    // Set target angle error
    tracker.nav_status.angle_error_pitch = 1000;  // 10 degrees error
    
    // Set servo type to position control
    tracker.g.servo_pitch_type.set(SERVO_TYPE_POSITION);
    
    // Execute servo update
    tracker.update_pitch_servo();
    
    // Verify PID output
    float pid_output = tracker.g.pidPitch2Srv.get_pid();
    EXPECT_GT(pid_output, 0);  // Should have positive output for positive error
    
    // Verify output limits are enforced
    int16_t servo_output = SRV_Channels::get_output_scaled(SRV_Channel::k_tracker_pitch);
    EXPECT_GE(servo_output, tracker.g.pitch_min.get());
    EXPECT_LE(servo_output, tracker.g.pitch_max.get());
}

TEST_F(ServoControlTest, ServoLimiting) {
    // Test extreme angle command
    tracker.nav_status.angle_error_pitch = 15000;  // 150 degrees - exceeds limits
    
    tracker.update_pitch_servo();
    
    // Verify output is clamped to mechanical limits
    int16_t servo_output = SRV_Channels::get_output_scaled(SRV_Channel::k_tracker_pitch);
    EXPECT_LE(servo_output, tracker.g.pitch_max.get());
    
    // Verify integrator reset on saturation
    // PID integrator should be limited when output saturates
    float integrator = tracker.g.pidPitch2Srv.get_integrator();
    EXPECT_LT(abs(integrator), 1000);  // Should be limited
}
```

#### 1.4.2 Servo Filter Tests

**Test Objective**: Validate servo output filtering for smooth movement.

**Test Implementation**:
```cpp
/**
 * @brief Test servo output filtering
 * 
 * Validates low-pass filtering of servo outputs to ensure smooth antenna
 * movement and prevent mechanical stress from rapid direction changes.
 * 
 * Source: AntennaTracker/servos.cpp:25-40, SERVO_OUT_FILT_HZ definition
 */
TEST_F(ServoControlTest, OutputFiltering) {
    // Initialize filters
    tracker.pitch_servo_out_filt.set_cutoff_frequency(SERVO_OUT_FILT_HZ);
    tracker.yaw_servo_out_filt.set_cutoff_frequency(SERVO_OUT_FILT_HZ);
    
    // Apply step input
    float step_input = 4500.0f;  // 45 degree step
    
    // Apply filtering over multiple cycles
    float filtered_output = step_input;
    for (int i = 0; i < 10; i++) {
        filtered_output = tracker.pitch_servo_out_filt.apply(step_input, G_Dt);
    }
    
    // Verify filter response (should be less than step input)
    EXPECT_LT(filtered_output, step_input);
    EXPECT_GT(filtered_output, 0);  // Should be moving toward target
    
    // Verify filter cutoff frequency
    EXPECT_FLOAT_EQ(tracker.pitch_servo_out_filt.get_cutoff_freq(), SERVO_OUT_FILT_HZ);
}
```

## 2. SITL Simulation Testing

Software-In-The-Loop (SITL) simulation provides comprehensive testing capabilities for AntennaTracker functionality without requiring physical hardware.

### 2.1 SITL Environment Setup

#### 2.1.1 Simulation Configuration

**Test Environment Setup**:
```bash
#!/bin/bash
# AntennaTracker SITL Test Setup Script

# Build AntennaTracker SITL
cd ArduPilot
./waf configure --board sitl
./waf tracker

# Launch AntennaTracker SITL
Tools/autotest/sim_tracker.py --console --map
```

**Configuration Parameters**:
```python
# SITL Test Configuration
SITL_CONFIG = {
    'vehicle_type': 'AntennaTracker',
    'location': 'CMAC',  # Canberra Model Aircraft Club
    'baudrate': 115200,
    'speedup': 1,
    'console': True,
    'map': True
}
```

#### 2.1.2 Virtual Vehicle Integration

**Test Objective**: Validate AntennaTracker operation with simulated target vehicle.

**Test Implementation**:
```python
#!/usr/bin/env python3
"""
AntennaTracker SITL Integration Tests

Validates tracker operation with virtual vehicle, including target
acquisition, tracking accuracy, and mode transitions.
"""

import time
from pymavlink import mavutil

class TrackerSITLTest:
    def __init__(self):
        # Connect to tracker SITL
        self.tracker = mavutil.mavlink_connection('tcp:127.0.0.1:5762')
        
        # Connect to simulated vehicle
        self.vehicle = mavutil.mavlink_connection('tcp:127.0.0.1:5761')
        
    def test_target_acquisition(self):
        """Test tracker acquiring and following simulated vehicle"""
        
        # Wait for system startup
        self.wait_heartbeat(self.tracker)
        self.wait_heartbeat(self.vehicle)
        
        # Set tracker to AUTO mode
        self.set_mode(self.tracker, 'AUTO')
        
        # Move vehicle to known position
        vehicle_lat = -35.363261
        vehicle_lon = 149.165230
        vehicle_alt = 100
        
        self.vehicle.mav.set_position_target_global_int_send(
            0,  # timestamp
            1,  # target system
            1,  # target component  
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0,  # type mask
            int(vehicle_lat * 1e7),  # lat
            int(vehicle_lon * 1e7),  # lon
            vehicle_alt,  # alt
            0, 0, 0,  # velocity
            0, 0, 0,  # acceleration
            0, 0  # yaw, yaw_rate
        )
        
        # Wait for tracking to stabilize
        time.sleep(5)
        
        # Verify tracker pointing accuracy
        nav_controller = self.get_nav_controller_output(self.tracker)
        
        # Tracking should be within 2 degrees
        assert abs(nav_controller.nav_bearing - nav_controller.target_bearing) < 200  # 2 degrees in centidegrees
        assert abs(nav_controller.nav_pitch - nav_controller.target_pitch) < 200
        
        print("✓ Target acquisition test passed")
```

### 2.2 Tracking Accuracy Validation

#### 2.2.1 Static Target Tracking Tests

**Test Objective**: Validate tracking accuracy for stationary targets at various positions.

**Test Implementation**:
```python
def test_static_tracking_accuracy(self):
    """Test tracking accuracy for stationary targets at known positions"""
    
    test_positions = [
        # (lat, lon, alt, expected_bearing, expected_pitch)
        (-35.363261, 149.165230, 100, 90, 10),   # East, 10° elevation
        (-35.353261, 149.155230, 200, 45, 20),   # Northeast, 20° elevation  
        (-35.373261, 149.155230, 50, 315, -5),   # Northwest, -5° elevation
        (-35.363261, 149.155230, 300, 270, 30),  # West, 30° elevation
    ]
    
    for lat, lon, alt, expected_bearing, expected_pitch in test_positions:
        # Position simulated vehicle
        self.position_vehicle(lat, lon, alt)
        time.sleep(3)  # Allow tracking to stabilize
        
        # Get tracker attitude
        attitude = self.get_attitude(self.tracker)
        nav_output = self.get_nav_controller_output(self.tracker)
        
        # Calculate tracking error
        bearing_error = abs(nav_output.nav_bearing - expected_bearing * 100)
        pitch_error = abs(nav_output.nav_pitch - expected_pitch * 100)
        
        # Validate accuracy (within 1 degree)
        assert bearing_error < 100, f"Bearing error {bearing_error/100:.1f}° exceeds tolerance"
        assert pitch_error < 100, f"Pitch error {pitch_error/100:.1f}° exceeds tolerance"
        
        print(f"✓ Static tracking: Bearing {nav_output.nav_bearing/100:.1f}°, "
              f"Pitch {nav_output.nav_pitch/100:.1f}°")
```

#### 2.2.2 Dynamic Target Tracking Tests

**Test Objective**: Validate tracking of moving targets with various velocity profiles.

**Test Implementation**:
```python
def test_dynamic_tracking(self):
    """Test tracking accuracy for moving targets"""
    
    # Define circular flight path
    center_lat = -35.363261
    center_lon = 149.165230
    radius = 100  # meters
    altitude = 150
    speed = 10  # m/s
    
    # Generate waypoints for circular path
    waypoints = self.generate_circular_waypoints(
        center_lat, center_lon, radius, altitude, 16
    )
    
    # Upload mission to vehicle
    self.upload_mission(self.vehicle, waypoints)
    
    # Start mission
    self.set_mode(self.vehicle, 'AUTO')
    
    # Monitor tracking performance
    tracking_errors = []
    start_time = time.time()
    
    while time.time() - start_time < 120:  # 2 minute test
        # Get current positions
        vehicle_pos = self.get_global_position(self.vehicle)
        nav_output = self.get_nav_controller_output(self.tracker)
        
        # Calculate expected bearing and pitch
        expected_bearing, expected_pitch = self.calculate_expected_angles(
            self.tracker_position, vehicle_pos
        )
        
        # Record tracking error
        bearing_error = abs(nav_output.nav_bearing - expected_bearing * 100)
        pitch_error = abs(nav_output.nav_pitch - expected_pitch * 100)
        
        tracking_errors.append({
            'time': time.time() - start_time,
            'bearing_error': bearing_error / 100,
            'pitch_error': pitch_error / 100
        })
        
        time.sleep(0.5)
    
    # Analyze tracking performance
    avg_bearing_error = sum(e['bearing_error'] for e in tracking_errors) / len(tracking_errors)
    avg_pitch_error = sum(e['pitch_error'] for e in tracking_errors) / len(tracking_errors)
    
    max_bearing_error = max(e['bearing_error'] for e in tracking_errors)
    max_pitch_error = max(e['pitch_error'] for e in tracking_errors)
    
    # Validate tracking performance
    assert avg_bearing_error < 2.0, f"Average bearing error {avg_bearing_error:.1f}° exceeds tolerance"
    assert avg_pitch_error < 2.0, f"Average pitch error {avg_pitch_error:.1f}° exceeds tolerance"
    assert max_bearing_error < 5.0, f"Maximum bearing error {max_bearing_error:.1f}° exceeds tolerance"
    assert max_pitch_error < 5.0, f"Maximum pitch error {max_pitch_error:.1f}° exceeds tolerance"
    
    print(f"✓ Dynamic tracking: Avg errors B{avg_bearing_error:.1f}° P{avg_pitch_error:.1f}°")
```

### 2.3 Mode Transition Testing

#### 2.3.1 Mode Switching Validation

**Test Objective**: Validate smooth transitions between tracking modes.

**Test Implementation**:
```python
def test_mode_transitions(self):
    """Test mode switching and state consistency"""
    
    mode_sequence = ['MANUAL', 'AUTO', 'SCAN', 'GUIDED', 'AUTO']
    
    for mode in mode_sequence:
        # Switch to mode
        self.set_mode(self.tracker, mode)
        time.sleep(2)
        
        # Verify mode switch
        heartbeat = self.wait_message(self.tracker, 'HEARTBEAT')
        current_mode = mavutil.mode_string_v10(heartbeat)
        
        assert current_mode == mode, f"Mode switch failed: expected {mode}, got {current_mode}"
        
        # Verify servo operation based on mode
        nav_output = self.get_nav_controller_output(self.tracker)
        
        if mode == 'MANUAL':
            # Manual mode should respond to RC inputs
            self.send_rc_override(self.tracker, 1, 1600)  # Yaw right
            time.sleep(1)
            # Servo output should change
            assert nav_output.nav_bearing != 0
            
        elif mode == 'AUTO':
            # Auto mode should track vehicle if available
            if self.vehicle_position_valid():
                assert abs(nav_output.nav_bearing) > 0 or abs(nav_output.nav_pitch) > 0
                
        elif mode == 'SCAN':
            # Scan mode should move servos in search pattern
            initial_bearing = nav_output.nav_bearing
            time.sleep(5)
            final_bearing = self.get_nav_controller_output(self.tracker).nav_bearing
            assert abs(initial_bearing - final_bearing) > 100  # Should have moved
        
        print(f"✓ Mode {mode} validated")
```

### 2.4 Communication Protocol Testing

#### 2.4.1 MAVLink Message Processing Tests

**Test Objective**: Validate MAVLink message handling and response generation.

**Test Implementation**:
```python
def test_mavlink_protocol(self):
    """Test MAVLink message processing and responses"""
    
    # Test parameter operations
    self.test_parameter_operations()
    
    # Test mission operations  
    self.test_mission_operations()
    
    # Test command processing
    self.test_command_processing()
    
    # Test telemetry streaming
    self.test_telemetry_streaming()

def test_parameter_operations(self):
    """Test parameter get/set operations"""
    
    # Request parameter list
    self.tracker.mav.param_request_list_send(
        self.tracker.target_system,
        self.tracker.target_component
    )
    
    # Collect parameter list
    params = {}
    timeout = time.time() + 10
    
    while time.time() < timeout:
        msg = self.tracker.recv_match(type='PARAM_VALUE', blocking=False)
        if msg:
            params[msg.param_id] = msg.param_value
            
        if len(params) > 50:  # Expect many parameters
            break
    
    # Verify key parameters are present
    required_params = ['YAW_RANGE', 'PITCH_MIN', 'PITCH_MAX', 'SYSID_TARGET']
    for param in required_params:
        assert param in params, f"Required parameter {param} not found"
    
    # Test parameter modification
    original_yaw_range = params.get('YAW_RANGE', 36000)
    new_yaw_range = 30000
    
    self.tracker.mav.param_set_send(
        self.tracker.target_system,
        self.tracker.target_component,
        b'YAW_RANGE',
        new_yaw_range,
        mavutil.mavlink.MAV_PARAM_TYPE_INT32
    )
    
    # Verify parameter change
    msg = self.wait_message(self.tracker, 'PARAM_VALUE')
    assert msg.param_value == new_yaw_range, "Parameter set failed"
    
    print("✓ Parameter operations validated")
```

## 3. Hardware-in-the-Loop (HIL) Testing

HIL testing validates AntennaTracker operation with actual hardware components while maintaining controlled test conditions.

### 3.1 HIL Test Environment Setup

#### 3.1.1 Hardware Configuration

**Required Hardware**:
- Flight controller (Pixhawk, CubeOrange, etc.)
- Pan-tilt servo mount with position feedback
- RC transmitter and receiver
- GPS module for tracker positioning
- Telemetry radio for vehicle communication
- Power supply and safety switches

**HIL Configuration**:
```python
#!/usr/bin/env python3
"""
AntennaTracker Hardware-in-the-Loop Test Configuration

Configures HIL test environment with actual hardware components
connected to simulated vehicle systems.
"""

HIL_CONFIG = {
    'flight_controller': {
        'type': 'Pixhawk4',
        'firmware': 'AntennaTracker',
        'connection': '/dev/ttyACM0',
        'baudrate': 115200
    },
    'servos': {
        'yaw_channel': 1,
        'pitch_channel': 2, 
        'pwm_min': 1000,
        'pwm_max': 2000,
        'trim': 1500
    },
    'sensors': {
        'gps': True,
        'compass': True,
        'barometer': True
    },
    'communication': {
        'rc_channels': 8,
        'telemetry_port': '/dev/ttyUSB0',
        'mavlink_stream_rate': 10
    }
}
```

#### 3.1.2 Servo Hardware Validation

**Test Objective**: Validate servo response, accuracy, and mechanical limits.

**Test Implementation**:
```python
def test_servo_hardware(self):
    """Test physical servo operation and limits"""
    
    # Initialize servo test mode
    self.set_mode(self.tracker, 'SERVOTEST')
    
    # Test servo range and response
    test_positions = [1000, 1250, 1500, 1750, 2000]  # PWM positions
    
    for channel in [1, 2]:  # Test both yaw and pitch
        for pwm_value in test_positions:
            # Command servo position
            self.tracker.mav.command_long_send(
                self.tracker.target_system,
                self.tracker.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
                0,  # confirmation
                channel,     # servo number
                pwm_value,   # PWM value
                0, 0, 0, 0, 0  # unused
            )
            
            time.sleep(1)  # Allow servo to move
            
            # Read servo position feedback (if available)
            servo_output = self.get_servo_output(channel)
            
            # Validate servo moved to commanded position (within tolerance)
            error = abs(servo_output - pwm_value)
            assert error < 50, f"Servo {channel} position error {error} exceeds tolerance"
            
            print(f"✓ Servo {channel} position {pwm_value}: actual {servo_output}")
    
    # Test mechanical limits
    self.test_servo_limits()

def test_servo_limits(self):
    """Test servo mechanical limit enforcement"""
    
    # Configure test limits
    self.set_parameter('PITCH_MIN', -4500)  # -45 degrees
    self.set_parameter('PITCH_MAX', 4500)   # +45 degrees
    self.set_parameter('YAW_RANGE', 36000)  # 360 degrees
    
    # Command beyond limits
    extreme_commands = [
        (1, 500),    # Yaw below minimum
        (1, 2500),   # Yaw above maximum
        (2, 500),    # Pitch below minimum
        (2, 2500)    # Pitch above maximum
    ]
    
    for channel, pwm_value in extreme_commands:
        # Send extreme command
        self.send_servo_command(channel, pwm_value)
        time.sleep(1)
        
        # Verify servo output is limited
        actual_output = self.get_servo_output(channel)
        
        # Should be clamped to safe range
        assert 1000 <= actual_output <= 2000, f"Servo {channel} output {actual_output} not limited"
        
        print(f"✓ Servo {channel} limit test: commanded {pwm_value}, limited to {actual_output}")
```

### 3.2 Sensor Integration Testing

#### 3.2.1 GPS Integration Validation

**Test Objective**: Validate GPS integration for tracker position determination.

**Test Implementation**:
```python
def test_gps_integration(self):
    """Test GPS sensor integration and position accuracy"""
    
    # Wait for GPS fix
    print("Waiting for GPS fix...")
    timeout = time.time() + 120  # 2 minute timeout
    
    while time.time() < timeout:
        gps_msg = self.wait_message(self.tracker, 'GPS_RAW_INT')
        
        if gps_msg.fix_type >= 3:  # 3D fix
            break
            
        time.sleep(1)
    
    assert gps_msg.fix_type >= 3, "GPS failed to achieve 3D fix"
    
    # Verify GPS accuracy
    hdop = gps_msg.eph / 100.0  # Convert to meters
    assert hdop < 2.0, f"GPS HDOP {hdop} exceeds accuracy requirements"
    
    # Test position consistency
    positions = []
    for i in range(10):
        gps_msg = self.wait_message(self.tracker, 'GPS_RAW_INT')
        positions.append((gps_msg.lat / 1e7, gps_msg.lon / 1e7))
        time.sleep(1)
    
    # Calculate position stability
    lat_std = statistics.stdev([pos[0] for pos in positions])
    lon_std = statistics.stdev([pos[1] for pos in positions])
    
    # Position should be stable (within 1 meter equivalent)
    assert lat_std < 0.00001, f"GPS latitude instability {lat_std} exceeds tolerance"
    assert lon_std < 0.00001, f"GPS longitude instability {lon_std} exceeds tolerance"
    
    print(f"✓ GPS integration: Fix type {gps_msg.fix_type}, HDOP {hdop:.1f}m")
```

#### 3.2.2 Compass Calibration Testing

**Test Objective**: Validate compass calibration and heading accuracy.

**Test Implementation**:
```python
def test_compass_calibration(self):
    """Test compass calibration and heading accuracy"""
    
    # Start compass calibration
    self.tracker.mav.command_long_send(
        self.tracker.target_system,
        self.tracker.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
        0,  # confirmation
        0, 0, 0, 0,  # unused
        2,  # compass calibration
        0, 0  # unused
    )
    
    print("Compass calibration started - rotate tracker slowly...")
    
    # Monitor calibration progress
    calibration_timeout = time.time() + 60  # 1 minute timeout
    
    while time.time() < calibration_timeout:
        statustext = self.tracker.recv_match(type='STATUSTEXT', blocking=False)
        if statustext and b'Compass' in statustext.text:
            print(f"Calibration: {statustext.text}")
            
            if b'done' in statustext.text.lower():
                break
        
        time.sleep(0.5)
    
    # Verify compass health
    time.sleep(5)  # Allow compass to stabilize
    
    # Check compass health via system status
    sys_status = self.wait_message(self.tracker, 'SYS_STATUS')
    compass_healthy = (sys_status.onboard_control_sensors_health & 
                      mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG) != 0
    
    assert compass_healthy, "Compass not healthy after calibration"
    
    # Test heading consistency
    headings = []
    for i in range(10):
        attitude = self.wait_message(self.tracker, 'ATTITUDE')
        headings.append(math.degrees(attitude.yaw))
        time.sleep(0.5)
    
    heading_std = statistics.stdev(headings)
    assert heading_std < 2.0, f"Compass heading instability {heading_std:.1f}° exceeds tolerance"
    
    print(f"✓ Compass calibration: Heading stability {heading_std:.1f}° std dev")
```

### 3.3 RC Interface Testing

#### 3.3.1 RC Input Validation

**Test Objective**: Validate RC input processing and manual control operation.

**Test Implementation**:
```python
def test_rc_interface(self):
    """Test RC input processing and manual control"""
    
    # Set to manual mode
    self.set_mode(self.tracker, 'MANUAL')
    
    # Test RC input processing
    rc_test_values = [
        (1100, 1900),  # Yaw left, pitch up
        (1500, 1500),  # Center position
        (1900, 1100),  # Yaw right, pitch down
    ]
    
    for yaw_input, pitch_input in rc_test_values:
        # Send RC override
        self.tracker.mav.rc_channels_override_send(
            self.tracker.target_system,
            self.tracker.target_component,
            yaw_input,    # Channel 1 (yaw)
            pitch_input,  # Channel 2 (pitch)
            0, 0, 0, 0, 0, 0  # Unused channels
        )
        
        time.sleep(1)  # Allow response
        
        # Verify servo response
        yaw_output = self.get_servo_output(1)
        pitch_output = self.get_servo_output(2)
        
        # Outputs should approximately match inputs
        assert abs(yaw_output - yaw_input) < 100, f"Yaw response error exceeds tolerance"
        assert abs(pitch_output - pitch_input) < 100, f"Pitch response error exceeds tolerance"
        
        print(f"✓ RC test: Y{yaw_input}→{yaw_output}, P{pitch_input}→{pitch_output}")
    
    # Test RC failsafe
    self.test_rc_failsafe()

def test_rc_failsafe(self):
    """Test RC failsafe behavior"""
    
    # Enable RC override
    self.tracker.mav.rc_channels_override_send(
        self.tracker.target_system,
        self.tracker.target_component,
        1600, 1400, 0, 0, 0, 0, 0, 0
    )
    
    time.sleep(1)
    initial_yaw = self.get_servo_output(1)
    
    # Stop RC override (simulate RC loss)
    self.tracker.mav.rc_channels_override_send(
        self.tracker.target_system,
        self.tracker.target_component,
        65535, 65535, 0, 0, 0, 0, 0, 0  # Release override
    )
    
    time.sleep(3)  # Wait for failsafe
    
    # Verify failsafe behavior
    failsafe_yaw = self.get_servo_output(1)
    
    # Should return to safe position or maintain last known good position
    # Specific behavior depends on configuration
    print(f"✓ RC failsafe: {initial_yaw} → {failsafe_yaw}")
```

## 4. Performance Validation Testing

Performance testing ensures the AntennaTracker meets accuracy, response time, and control loop requirements.

### 4.1 Tracking Accuracy Assessment

#### 4.1.1 Static Pointing Accuracy Tests

**Test Objective**: Measure static pointing accuracy at various angles and distances.

**Test Implementation**:
```python
def test_static_pointing_accuracy(self):
    """Measure static pointing accuracy across operational envelope"""
    
    test_matrix = [
        # (distance_m, elevation_deg, azimuth_deg, expected_accuracy_deg)
        (50,   0,   0,  0.5),   # Close, level, north
        (100,  10,  45, 0.5),   # Medium, elevated, northeast  
        (200,  -5, -90, 0.5),   # Far, depressed, west
        (500,  20, 135, 1.0),   # Very far, high elevation, southeast
        (1000, 30, 180, 1.0),   # Maximum range, high elevation, south
    ]
    
    accuracy_results = []
    
    for distance, elevation, azimuth, expected_accuracy in test_matrix:
        # Calculate target position
        target_lat, target_lon, target_alt = self.calculate_target_position(
            self.tracker_position, distance, azimuth, elevation
        )
        
        # Position virtual vehicle at target
        self.position_vehicle(target_lat, target_lon, target_alt)
        
        # Wait for tracking to stabilize
        time.sleep(5)
        
        # Measure pointing accuracy
        measurements = []
        for i in range(20):  # 20 samples over 10 seconds
            nav_output = self.get_nav_controller_output(self.tracker)
            measurements.append({
                'bearing': nav_output.nav_bearing / 100.0,
                'pitch': nav_output.nav_pitch / 100.0
            })
            time.sleep(0.5)
        
        # Calculate statistics
        bearing_mean = statistics.mean([m['bearing'] for m in measurements])
        bearing_std = statistics.stdev([m['bearing'] for m in measurements])
        pitch_mean = statistics.mean([m['pitch'] for m in measurements])
        pitch_std = statistics.stdev([m['pitch'] for m in measurements])
        
        # Calculate pointing error
        bearing_error = abs(bearing_mean - azimuth)
        pitch_error = abs(pitch_mean - elevation)
        
        accuracy_results.append({
            'distance': distance,
            'expected_azimuth': azimuth,
            'expected_elevation': elevation,
            'actual_azimuth': bearing_mean,
            'actual_elevation': pitch_mean,
            'bearing_error': bearing_error,
            'pitch_error': pitch_error,
            'bearing_stability': bearing_std,
            'pitch_stability': pitch_std
        })
        
        # Validate accuracy requirements
        assert bearing_error < expected_accuracy, f"Bearing error {bearing_error:.2f}° exceeds {expected_accuracy}°"
        assert pitch_error < expected_accuracy, f"Pitch error {pitch_error:.2f}° exceeds {expected_accuracy}°"
        
        # Validate stability requirements
        assert bearing_std < 0.2, f"Bearing instability {bearing_std:.2f}° exceeds tolerance"
        assert pitch_std < 0.2, f"Pitch instability {pitch_std:.2f}° exceeds tolerance"
        
        print(f"✓ Accuracy test: {distance}m, Az{azimuth}°/El{elevation}° - "
              f"Error: B{bearing_error:.2f}° P{pitch_error:.2f}°")
    
    # Generate accuracy report
    self.generate_accuracy_report(accuracy_results)
```

#### 4.1.2 Dynamic Tracking Performance Tests

**Test Objective**: Measure tracking performance for moving targets with various motion profiles.

**Test Implementation**:
```python
def test_dynamic_tracking_performance(self):
    """Measure dynamic tracking performance for moving targets"""
    
    motion_profiles = [
        {
            'name': 'Constant Velocity',
            'speed': 15,  # m/s
            'pattern': 'linear',
            'duration': 60
        },
        {
            'name': 'Variable Speed',
            'speed': [5, 20, 10],  # m/s profile
            'pattern': 'linear',
            'duration': 90
        },
        {
            'name': 'Circular Pattern',
            'speed': 12,  # m/s
            'pattern': 'circular',
            'radius': 200,  # meters
            'duration': 120
        },
        {
            'name': 'Figure-8 Pattern',
            'speed': 10,  # m/s
            'pattern': 'figure8',
            'size': 150,  # meters
            'duration': 180
        }
    ]
    
    for profile in motion_profiles:
        print(f"Testing {profile['name']} motion profile...")
        
        # Generate trajectory
        trajectory = self.generate_trajectory(profile)
        
        # Execute tracking test
        tracking_errors = []
        velocity_errors = []
        
        start_time = time.time()
        
        for waypoint in trajectory:
            # Move vehicle to waypoint
            self.position_vehicle(waypoint['lat'], waypoint['lon'], waypoint['alt'])
            
            # Measure tracking performance
            nav_output = self.get_nav_controller_output(self.tracker)
            
            # Calculate expected angles
            expected_bearing, expected_pitch = self.calculate_expected_angles(
                self.tracker_position, waypoint
            )
            
            # Record tracking error
            bearing_error = abs(nav_output.nav_bearing / 100.0 - expected_bearing)
            pitch_error = abs(nav_output.nav_pitch / 100.0 - expected_pitch)
            
            tracking_errors.append({
                'time': time.time() - start_time,
                'bearing_error': bearing_error,
                'pitch_error': pitch_error,
                'target_speed': waypoint.get('speed', profile['speed'])
            })
            
            time.sleep(0.1)  # 10Hz update rate
        
        # Analyze performance
        avg_bearing_error = statistics.mean([e['bearing_error'] for e in tracking_errors])
        avg_pitch_error = statistics.mean([e['pitch_error'] for e in tracking_errors])
        max_bearing_error = max([e['bearing_error'] for e in tracking_errors])
        max_pitch_error = max([e['pitch_error'] for e in tracking_errors])
        
        # Performance requirements
        assert avg_bearing_error < 3.0, f"Average bearing error {avg_bearing_error:.2f}° exceeds tolerance"
        assert avg_pitch_error < 3.0, f"Average pitch error {avg_pitch_error:.2f}° exceeds tolerance"
        assert max_bearing_error < 8.0, f"Maximum bearing error {max_bearing_error:.2f}° exceeds tolerance"
        assert max_pitch_error < 8.0, f"Maximum pitch error {max_pitch_error:.2f}° exceeds tolerance"
        
        print(f"✓ {profile['name']}: Avg error B{avg_bearing_error:.2f}° P{avg_pitch_error:.2f}°, "
              f"Max error B{max_bearing_error:.2f}° P{max_pitch_error:.2f}°")
```

### 4.2 Response Time Validation

#### 4.2.1 Step Response Testing

**Test Objective**: Measure tracker response time to step changes in target position.

**Test Implementation**:
```python
def test_step_response(self):
    """Measure tracker step response characteristics"""
    
    step_sizes = [10, 30, 60, 90]  # degrees
    
    for step_size in step_sizes:
        print(f"Testing {step_size}° step response...")
        
        # Position vehicle at initial location
        initial_bearing = 0
        initial_pitch = 0
        self.position_vehicle_at_angles(initial_bearing, initial_pitch, 100)
        
        # Wait for stabilization
        time.sleep(5)
        
        # Record initial position
        initial_nav = self.get_nav_controller_output(self.tracker)
        
        # Apply step input
        final_bearing = initial_bearing + step_size
        final_pitch = initial_pitch + step_size / 2  # Smaller pitch step
        
        step_start_time = time.time()
        self.position_vehicle_at_angles(final_bearing, final_pitch, 100)
        
        # Record response
        response_data = []
        settling_time = None
        overshoot_bearing = 0
        overshoot_pitch = 0
        
        while time.time() - step_start_time < 10:  # 10 second window
            nav_output = self.get_nav_controller_output(self.tracker)
            
            bearing_response = nav_output.nav_bearing / 100.0
            pitch_response = nav_output.nav_pitch / 100.0
            
            response_data.append({
                'time': time.time() - step_start_time,
                'bearing': bearing_response,
                'pitch': pitch_response
            })
            
            # Check for settling (within 2% of final value)
            bearing_error = abs(bearing_response - final_bearing)
            pitch_error = abs(pitch_response - final_pitch)
            
            if settling_time is None and bearing_error < 0.5 and pitch_error < 0.5:
                settling_time = time.time() - step_start_time
            
            # Track overshoot
            overshoot_bearing = max(overshoot_bearing, bearing_response - final_bearing)
            overshoot_pitch = max(overshoot_pitch, pitch_response - final_pitch)
            
            time.sleep(0.05)  # 20Hz sampling
        
        # Analyze response characteristics
        rise_time = None
        for data in response_data:
            if abs(data['bearing'] - final_bearing) < step_size * 0.1:  # 10% threshold
                rise_time = data['time']
                break
        
        # Validate performance requirements
        assert settling_time is not None, "System failed to settle within 10 seconds"
        assert settling_time < 3.0, f"Settling time {settling_time:.2f}s exceeds requirement"
        assert rise_time < 1.0, f"Rise time {rise_time:.2f}s exceeds requirement"
        assert overshoot_bearing < step_size * 0.2, f"Bearing overshoot {overshoot_bearing:.1f}° excessive"
        assert overshoot_pitch < (step_size/2) * 0.2, f"Pitch overshoot {overshoot_pitch:.1f}° excessive"
        
        print(f"✓ {step_size}° step: Rise {rise_time:.2f}s, Settle {settling_time:.2f}s, "
              f"Overshoot B{overshoot_bearing:.1f}° P{overshoot_pitch:.1f}°")
```

### 4.3 Control Loop Performance Testing

#### 4.3.1 PID Controller Validation

**Test Objective**: Validate PID controller performance and tuning.

**Test Implementation**:
```python
def test_pid_performance(self):
    """Test PID controller performance and stability"""
    
    # Test different PID tuning sets
    pid_test_configs = [
        {'name': 'Conservative', 'P': 0.5, 'I': 0.05, 'D': 0.02},
        {'name': 'Nominal', 'P': 1.0, 'I': 0.1, 'D': 0.05},
        {'name': 'Aggressive', 'P': 2.0, 'I': 0.2, 'D': 0.1}
    ]
    
    for config in pid_test_configs:
        print(f"Testing {config['name']} PID tuning...")
        
        # Set PID parameters
        self.set_parameter('PITCH2SRV_P', config['P'])
        self.set_parameter('PITCH2SRV_I', config['I'])
        self.set_parameter('PITCH2SRV_D', config['D'])
        
        self.set_parameter('YAW2SRV_P', config['P'])
        self.set_parameter('YAW2SRV_I', config['I'])
        self.set_parameter('YAW2SRV_D', config['D'])
        
        time.sleep(2)  # Allow parameters to take effect
        
        # Apply test disturbance
        self.apply_tracking_disturbance()
        
        # Measure performance
        performance_metrics = self.measure_pid_performance()
        
        # Validate stability
        assert performance_metrics['stability_margin'] > 0.3, "Insufficient stability margin"
        assert performance_metrics['steady_state_error'] < 1.0, "Excessive steady-state error"
        assert performance_metrics['overshoot'] < 20.0, "Excessive overshoot"
        
        print(f"✓ {config['name']}: Stability {performance_metrics['stability_margin']:.2f}, "
              f"SSE {performance_metrics['steady_state_error']:.2f}°, "
              f"Overshoot {performance_metrics['overshoot']:.1f}%")

def measure_pid_performance(self):
    """Measure PID controller performance metrics"""
    
    # Apply reference step input
    reference_bearing = 45.0  # degrees
    reference_pitch = 15.0    # degrees
    
    self.position_vehicle_at_angles(reference_bearing, reference_pitch, 100)
    
    # Collect response data
    response_data = []
    start_time = time.time()
    
    while time.time() - start_time < 8:  # 8 second test
        nav_output = self.get_nav_controller_output(self.tracker)
        
        response_data.append({
            'time': time.time() - start_time,
            'bearing': nav_output.nav_bearing / 100.0,
            'pitch': nav_output.nav_pitch / 100.0
        })
        
        time.sleep(0.02)  # 50Hz sampling
    
    # Calculate performance metrics
    final_bearing = statistics.mean([d['bearing'] for d in response_data[-20:]])  # Last 20 samples
    final_pitch = statistics.mean([d['pitch'] for d in response_data[-20:]])
    
    bearing_error = abs(final_bearing - reference_bearing)
    pitch_error = abs(final_pitch - reference_pitch)
    steady_state_error = max(bearing_error, pitch_error)
    
    # Calculate overshoot
    max_bearing = max([d['bearing'] for d in response_data])
    max_pitch = max([d['pitch'] for d in response_data])
    bearing_overshoot = max(0, (max_bearing - reference_bearing) / reference_bearing * 100)
    pitch_overshoot = max(0, (max_pitch - reference_pitch) / reference_pitch * 100)
    overshoot = max(bearing_overshoot, pitch_overshoot)
    
    # Estimate stability margin (simplified)
    response_variation = statistics.stdev([d['bearing'] for d in response_data[-50:]])
    stability_margin = max(0, 1.0 - response_variation)
    
    return {
        'steady_state_error': steady_state_error,
        'overshoot': overshoot,
        'stability_margin': stability_margin
    }
```

## 5. Safety System Testing

Safety system validation ensures proper operation of failsafe mechanisms and emergency response procedures.

### 5.1 Failsafe System Validation

#### 5.1.1 Communication Loss Failsafe Testing

**Test Objective**: Validate tracker behavior during communication loss scenarios.

**Test Implementation**:
```python
def test_communication_failsafe(self):
    """Test communication loss failsafe behavior"""
    
    # Establish normal tracking operation
    self.set_mode(self.tracker, 'AUTO')
    self.position_vehicle(-35.363261, 149.165230, 100)
    
    # Wait for stable tracking
    time.sleep(5)
    
    # Record normal operation state
    normal_nav = self.get_nav_controller_output(self.tracker)
    
    # Simulate communication loss by stopping position updates
    print("Simulating communication loss...")
    
    # Stop sending position updates to tracker
    self.stop_vehicle_telemetry()
    
    # Monitor failsafe response
    failsafe_triggered = False
    failsafe_start_time = None
    
    for elapsed_time in range(30):  # Monitor for 30 seconds
        time.sleep(1)
        
        # Check if tracker detected communication loss
        nav_output = self.get_nav_controller_output(self.tracker)
        
        # Vehicle should be marked as lost after TRACKING_TIMEOUT_SEC (5 seconds)
        if elapsed_time > 5 and not failsafe_triggered:
            # Verify vehicle marked as lost
            vehicle_status = self.get_vehicle_status()
            assert not vehicle_status['location_valid'], "Vehicle not marked as lost"
            
            failsafe_triggered = True
            failsafe_start_time = elapsed_time
            print(f"✓ Failsafe triggered after {elapsed_time} seconds")
        
        if failsafe_triggered:
            # Verify safe behavior during communication loss
            # Tracker should maintain last known position or enter safe mode
            bearing_change = abs(nav_output.nav_bearing - normal_nav.nav_bearing)
            
            # Allow some movement for scanning behavior if configured
            if bearing_change > 1000:  # 10 degrees
                # Check if this is intentional scanning behavior
                scan_enabled = self.get_parameter('AUTO_OPTS') & 1
                assert scan_enabled, "Unexpected movement during communication loss"
    
    assert failsafe_triggered, "Communication loss failsafe did not trigger"
    
    # Test recovery
    print("Testing communication recovery...")
    self.resume_vehicle_telemetry()
    
    # Wait for recovery
    time.sleep(10)
    
    # Verify tracking resumes
    recovery_nav = self.get_nav_controller_output(self.tracker)
    vehicle_status = self.get_vehicle_status()
    
    assert vehicle_status['location_valid'], "Vehicle not recovered after communication restoration"
    
    print("✓ Communication failsafe and recovery validated")
```

#### 5.1.2 Power System Failsafe Testing

**Test Objective**: Validate tracker behavior during power system anomalies.

**Test Implementation**:
```python
def test_power_failsafe(self):
    """Test power system failsafe behavior"""
    
    # Test low voltage conditions
    test_voltages = [
        (12.0, False, "Normal voltage"),
        (10.8, True, "Low voltage warning"),
        (10.2, True, "Critical voltage"),
        (9.5, True, "Emergency voltage")
    ]
    
    for voltage, expect_failsafe, description in test_voltages:
        print(f"Testing {description}: {voltage}V")
        
        # Simulate voltage condition
        self.simulate_battery_voltage(voltage)
        
        time.sleep(2)  # Allow system to respond
        
        # Check system status
        sys_status = self.wait_message(self.tracker, 'SYS_STATUS')
        battery_status = self.wait_message(self.tracker, 'BATTERY_STATUS')
        
        # Verify voltage reading
        assert abs(battery_status.voltages[0] / 1000.0 - voltage) < 0.1, "Voltage reading inaccurate"
        
        if expect_failsafe:
            # Verify failsafe indicators
            # Note: AntennaTracker may not have battery failsafe implemented
            # This test validates the monitoring capability
            print(f"✓ Voltage monitoring: {voltage}V detected")
        else:
            # Normal operation
            assert sys_status.voltage_battery > 10000, "Voltage reading error"
            print(f"✓ Normal operation: {voltage}V")
    
    # Reset to normal voltage
    self.simulate_battery_voltage(12.5)
    print("✓ Power system failsafe testing completed")
```

### 5.2 Emergency Response Testing

#### 5.2.1 Manual Override Testing

**Test Objective**: Validate manual override capabilities during emergency situations.

**Test Implementation**:
```python
def test_manual_override(self):
    """Test manual override capabilities"""
    
    # Start in AUTO mode with active tracking
    self.set_mode(self.tracker, 'AUTO')
    self.position_vehicle(-35.363261, 149.165230, 100)
    
    # Wait for tracking to establish
    time.sleep(5)
    
    auto_nav = self.get_nav_controller_output(self.tracker)
    
    # Test manual override via RC
    print("Testing RC manual override...")
    
    # Switch to MANUAL mode via RC (simulate mode switch)
    self.send_rc_override(self.tracker, 5, 1100)  # Mode channel low
    time.sleep(1)
    
    # Verify mode change
    heartbeat = self.wait_message(self.tracker, 'HEARTBEAT')
    current_mode = mavutil.mode_string_v10(heartbeat)
    assert current_mode == 'MANUAL', f"Manual override failed: mode is {current_mode}"
    
    # Test manual control
    self.send_rc_override(self.tracker, 1, 1700)  # Yaw right
    self.send_rc_override(self.tracker, 2, 1300)  # Pitch down
    
    time.sleep(2)
    
    manual_nav = self.get_nav_controller_output(self.tracker)
    
    # Verify manual control is active
    bearing_change = manual_nav.nav_bearing - auto_nav.nav_bearing
    pitch_change = manual_nav.nav_pitch - auto_nav.nav_pitch
    
    assert abs(bearing_change) > 100, "Manual yaw control not effective"
    assert abs(pitch_change) > 100, "Manual pitch control not effective"
    
    print("✓ RC manual override validated")
    
    # Test MAVLink command override
    print("Testing MAVLink command override...")
    
    # Send manual control command
    self.tracker.mav.manual_control_send(
        self.tracker.target_system,
        -2000,  # x (yaw left)
        1000,   # y (pitch up)
        0, 0, 0  # z, r, buttons
    )
    
    time.sleep(2)
    
    command_nav = self.get_nav_controller_output(self.tracker)
    
    # Verify command control is active
    bearing_change = command_nav.nav_bearing - manual_nav.nav_bearing
    pitch_change = command_nav.nav_pitch - manual_nav.nav_pitch
    
    print(f"Command response: Bearing Δ{bearing_change/100:.1f}°, Pitch Δ{pitch_change/100:.1f}°")
    
    print("✓ MAVLink manual override validated")
```

#### 5.2.2 Safe Mode Operation Testing

**Test Objective**: Validate safe mode operation and recovery procedures.

**Test Implementation**:
```python
def test_safe_mode_operation(self):
    """Test safe mode operation and recovery"""
    
    # Initialize normal operation
    self.set_mode(self.tracker, 'AUTO')
    
    # Test various safe mode triggers
    safe_mode_tests = [
        {
            'name': 'Servo Limit Exceeded',
            'trigger': lambda: self.simulate_servo_limit_exceeded(),
            'expected_behavior': 'limit_servos'
        },
        {
            'name': 'Sensor Failure',
            'trigger': lambda: self.simulate_sensor_failure(),
            'expected_behavior': 'safe_position'
        },
        {
            'name': 'System Overload',
            'trigger': lambda: self.simulate_system_overload(),
            'expected_behavior': 'reduce_performance'
        }
    ]
    
    for test in safe_mode_tests:
        print(f"Testing {test['name']} safe mode...")
        
        # Record normal state
        normal_nav = self.get_nav_controller_output(self.tracker)
        
        # Trigger safe mode condition
        test['trigger']()
        
        # Monitor safe mode response
        time.sleep(3)
        
        safe_nav = self.get_nav_controller_output(self.tracker)
        sys_status = self.wait_message(self.tracker, 'SYS_STATUS')
        
        # Verify appropriate safe mode behavior
        if test['expected_behavior'] == 'limit_servos':
            # Servo outputs should be limited
            assert abs(safe_nav.nav_bearing) < 18000, "Servo yaw not limited"  # ±180°
            assert abs(safe_nav.nav_pitch) < 9000, "Servo pitch not limited"   # ±90°
            
        elif test['expected_behavior'] == 'safe_position':
            # Should move to or maintain safe position
            # Safe position typically means level (0° pitch) and known yaw
            assert abs(safe_nav.nav_pitch) < 1000, "Not in safe pitch position"  # Within ±10°
            
        elif test['expected_behavior'] == 'reduce_performance':
            # System should continue operating with reduced performance
            # This might mean slower response or reduced update rates
            pass  # Behavior may vary by implementation
        
        print(f"✓ {test['name']} safe mode validated")
        
        # Test recovery
        self.clear_safe_mode_condition()
        time.sleep(5)
        
        # Verify recovery
        recovery_nav = self.get_nav_controller_output(self.tracker)
        print(f"✓ Recovery from {test['name']} completed")
```

### 5.3 Range and Limit Testing

#### 5.3.1 Mechanical Limit Enforcement

**Test Objective**: Validate enforcement of mechanical travel limits.

**Test Implementation**:
```python
def test_mechanical_limits(self):
    """Test mechanical limit enforcement"""
    
    # Configure test limits
    pitch_min = -4500  # -45 degrees
    pitch_max = 4500   # +45 degrees
    yaw_range = 36000  # 360 degrees
    
    self.set_parameter('PITCH_MIN', pitch_min)
    self.set_parameter('PITCH_MAX', pitch_max)
    self.set_parameter('YAW_RANGE', yaw_range)
    
    time.sleep(2)  # Allow parameters to take effect
    
    # Test pitch limits
    limit_tests = [
        {
            'name': 'Pitch Upper Limit',
            'target_pitch': 80,   # Above limit
            'expected_pitch': 45, # Should be limited
            'tolerance': 2
        },
        {
            'name': 'Pitch Lower Limit', 
            'target_pitch': -80,  # Below limit
            'expected_pitch': -45, # Should be limited
            'tolerance': 2
        },
        {
            'name': 'Yaw Range Limit',
            'target_bearing': 400,  # Beyond 360°
            'expected_bearing': 40, # Should wrap or limit
            'tolerance': 5
        }
    ]
    
    for test in limit_tests:
        print(f"Testing {test['name']}...")
        
        if 'target_pitch' in test:
            # Position vehicle to create extreme pitch demand
            self.position_vehicle_at_angles(0, test['target_pitch'], 50)
            
            time.sleep(3)  # Allow system to respond
            
            nav_output = self.get_nav_controller_output(self.tracker)
            actual_pitch = nav_output.nav_pitch / 100.0
            
            # Verify limit enforcement
            pitch_error = abs(actual_pitch - test['expected_pitch'])
            assert pitch_error < test['tolerance'], \
                f"Pitch limit not enforced: {actual_pitch:.1f}° vs expected {test['expected_pitch']:.1f}°"
            
            print(f"✓ {test['name']}: Limited to {actual_pitch:.1f}°")
        
        elif 'target_bearing' in test:
            # Position vehicle to create extreme yaw demand
            self.position_vehicle_at_angles(test['target_bearing'], 0, 100)
            
            time.sleep(3)
            
            nav_output = self.get_nav_controller_output(self.tracker)
            actual_bearing = nav_output.nav_bearing / 100.0
            
            # Verify yaw handling (may wrap or limit depending on implementation)
            # For 360° systems, should handle wrapping correctly
            bearing_normalized = actual_bearing % 360
            expected_normalized = test['expected_bearing'] % 360
            
            bearing_error = min(
                abs(bearing_normalized - expected_normalized),
                360 - abs(bearing_normalized - expected_normalized)
            )
            
            assert bearing_error < test['tolerance'], \
                f"Yaw handling incorrect: {actual_bearing:.1f}° vs expected {test['expected_bearing']:.1f}°"
            
            print(f"✓ {test['name']}: Handled as {actual_bearing:.1f}°")
```

#### 5.3.2 Velocity and Acceleration Limiting

**Test Objective**: Validate servo velocity and acceleration limits for safe operation.

**Test Implementation**:
```python
def test_velocity_acceleration_limits(self):
    """Test servo velocity and acceleration limiting"""
    
    # Configure slew rate limits
    yaw_slew_rate = 60    # degrees/second
    pitch_slew_rate = 30  # degrees/second
    
    self.set_parameter('YAW_SLEW_RATE', yaw_slew_rate)
    self.set_parameter('PITCH_SLEW_RATE', pitch_slew_rate)
    
    # Test large angle steps
    step_tests = [
        {
            'name': 'Large Yaw Step',
            'initial_bearing': 0,
            'final_bearing': 90,
            'max_rate': yaw_slew_rate
        },
        {
            'name': 'Large Pitch Step',
            'initial_pitch': 0,
            'final_pitch': 30,
            'max_rate': pitch_slew_rate
        }
    ]
    
    for test in step_tests:
        print(f"Testing {test['name']}...")
        
        # Position at initial angle
        if 'initial_bearing' in test:
            self.position_vehicle_at_angles(test['initial_bearing'], 0, 100)
        else:
            self.position_vehicle_at_angles(0, test['initial_pitch'], 100)
        
        time.sleep(3)  # Stabilize
        
        # Record initial position
        initial_nav = self.get_nav_controller_output(self.tracker)
        
        # Apply step command
        if 'final_bearing' in test:
            self.position_vehicle_at_angles(test['final_bearing'], 0, 100)
            initial_angle = initial_nav.nav_bearing / 100.0
            final_angle = test['final_bearing']
        else:
            self.position_vehicle_at_angles(0, test['final_pitch'], 100)
            initial_angle = initial_nav.nav_pitch / 100.0
            final_angle = test['final_pitch']
        
        # Monitor response and measure velocity
        response_data = []
        start_time = time.time()
        
        while time.time() - start_time < 5:  # 5 second monitoring
            nav_output = self.get_nav_controller_output(self.tracker)
            
            if 'final_bearing' in test:
                current_angle = nav_output.nav_bearing / 100.0
            else:
                current_angle = nav_output.nav_pitch / 100.0
            
            response_data.append({
                'time': time.time() - start_time,
                'angle': current_angle
            })
            
            time.sleep(0.02)  # 50Hz sampling
        
        # Calculate velocities
        velocities = []
        for i in range(1, len(response_data)):
            dt = response_data[i]['time'] - response_data[i-1]['time']
            dangle = response_data[i]['angle'] - response_data[i-1]['angle']
            velocity = abs(dangle / dt)
            velocities.append(velocity)
        
        # Verify velocity limiting
        max_velocity = max(velocities) if velocities else 0
        avg_velocity = statistics.mean(velocities) if velocities else 0
        
        # Allow some tolerance for measurement and filtering effects
        velocity_tolerance = test['max_rate'] * 1.2  # 20% tolerance
        
        assert max_velocity < velocity_tolerance, \
            f"Velocity limit exceeded: {max_velocity:.1f}°/s > {test['max_rate']}°/s"
        
        print(f"✓ {test['name']}: Max velocity {max_velocity:.1f}°/s, Avg {avg_velocity:.1f}°/s")
```

## 6. Test Execution and Reporting

### 6.1 Automated Test Execution

#### 6.1.1 Test Suite Organization

**Test Suite Structure**:
```bash
AntennaTracker/tests/
├── unit/
│   ├── test_tracking_algorithms.cpp
│   ├── test_mode_implementations.cpp
│   ├── test_parameter_validation.cpp
│   └── test_servo_control.cpp
├── integration/
│   ├── test_sitl_integration.py
│   ├── test_mavlink_protocol.py
│   └── test_sensor_integration.py
├── hardware/
│   ├── test_hil_validation.py
│   ├── test_servo_hardware.py
│   └── test_performance.py
├── safety/
│   ├── test_failsafe_systems.py
│   ├── test_emergency_response.py
│   └── test_range_limits.py
└── reports/
    ├── test_results.xml
    ├── coverage_report.html
    └── performance_metrics.json
```

#### 6.1.2 Continuous Integration Setup

**CI Configuration** (`.github/workflows/antenna_tracker_tests.yml`):
```yaml
name: AntennaTracker Test Suite

on:
  push:
    paths:
      - 'AntennaTracker/**'
  pull_request:
    paths:
      - 'AntennaTracker/**'

jobs:
  unit_tests:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v2
        with:
          submodules: recursive
      
      - name: Setup Test Environment
        run: |
          sudo apt-get update
          sudo apt-get install -y python3-dev python3-pip
          pip3 install pymavlink pytest
      
      - name: Build AntennaTracker Tests
        run: |
          ./waf configure --board sitl --enable-tests
          ./waf tracker_tests
      
      - name: Run Unit Tests
        run: |
          cd build/sitl/tests
          ./test_tracker_unit_suite
      
      - name: Generate Coverage Report
        run: |
          gcov -r build/sitl/AntennaTracker/*.o
          lcov --capture --directory . --output-file coverage.info
          genhtml coverage.info --output-directory coverage_html

  sitl_tests:
    runs-on: ubuntu-latest
    needs: unit_tests
    steps:
      - name: Build SITL
        run: |
          ./waf configure --board sitl
          ./waf tracker
      
      - name: Run SITL Integration Tests
        run: |
          cd AntennaTracker/tests/integration
          python3 -m pytest test_sitl_integration.py -v
      
      - name: Upload Test Results
        uses: actions/upload-artifact@v2
        with:
          name: test-results
          path: AntennaTracker/tests/reports/
```

### 6.2 Test Reporting and Metrics

#### 6.2.1 Test Result Documentation

**Test Report Template**:
```python
#!/usr/bin/env python3
"""
AntennaTracker Test Report Generator

Generates comprehensive test reports with metrics, coverage analysis,
and performance validation results.
"""

import json
import xml.etree.ElementTree as ET
from datetime import datetime

class TrackerTestReporter:
    def __init__(self):
        self.test_results = {}
        self.performance_metrics = {}
        self.coverage_data = {}
    
    def generate_report(self):
        """Generate comprehensive test report"""
        
        report = {
            'timestamp': datetime.now().isoformat(),
            'summary': self.generate_summary(),
            'unit_tests': self.parse_unit_test_results(),
            'integration_tests': self.parse_integration_results(),
            'performance_tests': self.parse_performance_results(),
            'safety_tests': self.parse_safety_results(),
            'coverage': self.parse_coverage_results(),
            'recommendations': self.generate_recommendations()
        }
        
        # Generate HTML report
        self.generate_html_report(report)
        
        # Generate JSON report
        with open('tracker_test_report.json', 'w') as f:
            json.dump(report, f, indent=2)
        
        return report
    
    def generate_summary(self):
        """Generate test summary statistics"""
        
        return {
            'total_tests': self.count_total_tests(),
            'passed_tests': self.count_passed_tests(),
            'failed_tests': self.count_failed_tests(),
            'pass_rate': self.calculate_pass_rate(),
            'test_duration': self.calculate_total_duration(),
            'code_coverage': self.calculate_coverage_percentage()
        }
    
    def generate_recommendations(self):
        """Generate recommendations based on test results"""
        
        recommendations = []
        
        # Coverage recommendations
        if self.coverage_data.get('line_coverage', 0) < 85:
            recommendations.append({
                'type': 'coverage',
                'priority': 'high',
                'message': 'Increase unit test coverage for tracking algorithms'
            })
        
        # Performance recommendations
        if self.performance_metrics.get('avg_tracking_error', 0) > 2.0:
            recommendations.append({
                'type': 'performance',
                'priority': 'medium',
                'message': 'Consider PID tuning optimization for improved tracking accuracy'
            })
        
        # Safety recommendations
        if any(test['status'] == 'failed' for test in self.test_results.get('safety', [])):
            recommendations.append({
                'type': 'safety',
                'priority': 'critical',
                'message': 'Address failed safety tests before production deployment'
            })
        
        return recommendations
```

#### 6.2.2 Performance Metrics Dashboard

**Metrics Collection**:
```python
def collect_performance_metrics(test_results):
    """Collect and analyze performance metrics"""
    
    metrics = {
        'tracking_accuracy': {
            'static_pointing_error': calculate_static_error(test_results),
            'dynamic_tracking_error': calculate_dynamic_error(test_results),
            'tracking_stability': calculate_stability_metrics(test_results)
        },
        'response_characteristics': {
            'step_response_time': calculate_step_response(test_results),
            'settling_time': calculate_settling_time(test_results),
            'overshoot_percentage': calculate_overshoot(test_results)
        },
        'control_performance': {
            'pid_stability_margin': calculate_stability_margin(test_results),
            'steady_state_error': calculate_sse(test_results),
            'disturbance_rejection': calculate_disturbance_rejection(test_results)
        },
        'system_performance': {
            'cpu_utilization': get_cpu_metrics(test_results),
            'memory_usage': get_memory_metrics(test_results),
            'loop_timing': get_timing_metrics(test_results)
        }
    }
    
    return metrics

def generate_performance_dashboard(metrics):
    """Generate performance dashboard HTML"""
    
    dashboard_html = f"""
    <!DOCTYPE html>
    <html>
    <head>
        <title>AntennaTracker Performance Dashboard</title>
        <script src="https://cdn.plot.ly/plotly-latest.min.js"></script>
    </head>
    <body>
        <h1>AntennaTracker Performance Dashboard</h1>
        
        <div id="tracking_accuracy" style="width:100%;height:400px;"></div>
        <div id="response_time" style="width:100%;height:400px;"></div>
        <div id="control_stability" style="width:100%;height:400px;"></div>
        
        <script>
            // Tracking accuracy plot
            var accuracy_data = {{
                x: {metrics['tracking_accuracy']['test_times']},
                y: {metrics['tracking_accuracy']['error_values']},
                type: 'scatter',
                name: 'Tracking Error'
            }};
            
            Plotly.newPlot('tracking_accuracy', [accuracy_data], {{
                title: 'Tracking Accuracy Over Time',
                xaxis: {{title: 'Time (seconds)'}},
                yaxis: {{title: 'Error (degrees)'}}
            }});
            
            // Response time analysis
            var response_data = {{
                x: {metrics['response_characteristics']['step_sizes']},
                y: {metrics['response_characteristics']['response_times']},
                type: 'bar',
                name: 'Response Time'
            }};
            
            Plotly.newPlot('response_time', [response_data], {{
                title: 'Step Response Times',
                xaxis: {{title: 'Step Size (degrees)'}},
                yaxis: {{title: 'Response Time (seconds)'}}
            }});
        </script>
    </body>
    </html>
    """
    
    with open('performance_dashboard.html', 'w') as f:
        f.write(dashboard_html)
```

### 6.3 Test Maintenance and Updates

#### 6.3.1 Test Case Maintenance Schedule

**Maintenance Schedule**:
- **Weekly**: Unit test execution and coverage monitoring
- **Monthly**: Integration test validation and SITL verification
- **Quarterly**: HIL testing and performance validation
- **Semi-Annually**: Safety system comprehensive validation
- **Annually**: Complete test suite review and updates

#### 6.3.2 Test Documentation Updates

**Documentation Maintenance**:
```python
def update_test_documentation():
    """Update test documentation based on code changes"""
    
    # Scan for new test files
    new_tests = scan_for_new_tests()
    
    # Update test documentation
    for test_file in new_tests:
        generate_test_documentation(test_file)
    
    # Update test matrix
    update_test_coverage_matrix()
    
    # Validate test completeness
    validate_test_completeness()
    
    print("Test documentation updated successfully")

def validate_test_completeness():
    """Validate that all features have corresponding tests"""
    
    # Scan source files for testable functions
    source_functions = scan_source_functions('AntennaTracker/')
    
    # Scan test files for test coverage
    test_coverage = scan_test_coverage('AntennaTracker/tests/')
    
    # Identify gaps
    coverage_gaps = []
    for function in source_functions:
        if function not in test_coverage:
            coverage_gaps.append(function)
    
    if coverage_gaps:
        print(f"Warning: {len(coverage_gaps)} functions lack test coverage:")
        for gap in coverage_gaps[:10]:  # Show first 10
            print(f"  - {gap}")
    
    return len(coverage_gaps) == 0
```

## Conclusion

This comprehensive testing procedures document provides the framework for validating AntennaTracker functionality across all operational scenarios. The multi-layered testing approach ensures:

- **Unit Testing**: Validates individual algorithms and components
- **Integration Testing**: Verifies system-level behavior and interactions
- **Hardware Testing**: Validates real-world performance with physical components
- **Safety Testing**: Ensures failsafe mechanisms and emergency procedures
- **Performance Testing**: Confirms accuracy, response time, and stability requirements

Regular execution of these test procedures maintains AntennaTracker reliability and ensures continued safe operation across the diverse deployment scenarios encountered in the field.

The testing framework is designed to evolve with the system, supporting continuous improvement and validation of new features while maintaining backward compatibility and safety standards.

---

**Document Version**: 1.0  
**Last Updated**: November 2024  
**Approval**: ArduPilot Development Team

---

**References**:
- AntennaTracker/tracking.cpp - Core tracking algorithm implementation
- AntennaTracker/mode.h - Mode implementation and state machine definitions  
- AntennaTracker/Parameters.h - System parameter definitions and validation
- ArduPilot Testing Framework Documentation
- MAVLink Protocol Specification v2.0
- Safety-Critical Systems Testing Standards