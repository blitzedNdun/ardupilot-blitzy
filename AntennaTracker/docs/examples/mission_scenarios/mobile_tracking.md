# Mobile AntennaTracker Deployment Guide

## Overview

This document provides comprehensive guidance for deploying ArduPilot AntennaTracker systems in mobile configurations, including vehicle-mounted installations, pursuit vehicle setups, and dynamic tracking scenarios with GPS integration. Mobile tracking extends the traditional stationary antenna tracker to support real-time tracking from moving platforms, enabling applications such as chase vehicles, mobile command centers, and vehicle-mounted communication systems.

**Source References:**
- Implementation: `AntennaTracker/tracking.cpp` - Core mobile tracking algorithms
- System Integration: `AntennaTracker/system.cpp` - Mobile platform initialization
- Sensor Processing: `AntennaTracker/sensors.cpp` - GPS and navigation integration

## Mobile Tracking Architecture

### Dynamic Position Estimation System

The mobile tracking system implements a sophisticated position estimation algorithm that compensates for both tracker and target vehicle movement. The core algorithm is implemented in `update_vehicle_pos_estimate()` and `update_tracker_position()` methods.

**Key Technical Features:**
- **Real-time Position Updates**: 50Hz update rate for smooth tracking during vehicle movement
- **Velocity Compensation**: Automatic compensation for lost telemetry packets using vehicle velocity vectors
- **GPS-based Tracker Positioning**: Continuous tracker position updates from onboard GPS
- **Dynamic Bearing Calculation**: Real-time bearing and distance computation accounting for both platform movement

```cpp
/**
 * @brief Dynamic vehicle position estimation for mobile tracking
 * 
 * @details Implements predictive position estimation accounting for both
 *          tracker and target vehicle movement. Compensates for telemetry
 *          packet loss through velocity vector extrapolation.
 * 
 * Source: AntennaTracker/tracking.cpp:7-26
 */
void Tracker::update_vehicle_pos_estimate()
{
    // Calculate time since last actual position update
    float dt = (AP_HAL::micros() - vehicle.last_update_us) * 1.0e-6f;
    
    // Project vehicle position accounting for movement
    if (dt < TRACKING_TIMEOUT_SEC) {
        vehicle.location_estimate = vehicle.location;
        float north_offset = vehicle.vel.x * dt;
        float east_offset = vehicle.vel.y * dt;
        vehicle.location_estimate.offset(north_offset, east_offset);
        vehicle.location_estimate.alt += vehicle.vel.z * 100.0f * dt;
        vehicle.location_valid = true;
    }
}
```

### Mobile Platform GPS Integration

The tracker continuously updates its own position using GPS data to maintain accurate pointing geometry during vehicle movement.

```cpp
/**
 * @brief Mobile tracker position updates from GPS
 * 
 * @details Updates antenna tracker position from GPS location for mobile
 *          platforms. Critical for maintaining accurate tracking geometry
 *          when the tracker platform is in motion.
 * 
 * @note Called at 50Hz for smooth tracking during vehicle movement
 * @warning GPS lock required for accurate mobile tracking
 * 
 * Source: AntennaTracker/tracking.cpp:32-41
 */
void Tracker::update_tracker_position()
{
    Location temp_loc;
    
    // Update tracker position from GPS - essential for mobile platforms
    if (ahrs.get_location(temp_loc)) {
        stationary = false;  // Flag indicates mobile operation
        current_loc = temp_loc;
    }
}
```

## Vehicle-Mounted Installation Configurations

### Pursuit Vehicle Setup

Pursuit vehicles require specialized mounting and configuration to maintain stable tracking while following target aircraft. The system must account for vehicle dynamics, mounting vibration, and GPS accuracy.

**Hardware Requirements:**
- **GPS Receiver**: RTK-capable GPS for centimeter-level accuracy
- **IMU Integration**: High-rate inertial sensor for vehicle motion compensation  
- **Vibration Isolation**: Mechanical isolation for servo stability
- **Power Management**: Vehicle electrical system integration with backup power

**Configuration Parameters:**

```cpp
// Mobile tracking specific parameters
// Source: AntennaTracker/Parameters.h

/**
 * @brief Startup delay for mobile platform initialization
 * @details Allows GPS and IMU stabilization before servo activation
 * @range 0-30 seconds
 * @user Advanced
 */
AP_GROUPINFO("STARTUP_DELAY", 8, Parameters, startup_delay, 5),

/**
 * @brief Distance minimum threshold for mobile tracking
 * @details Prevents erratic servo movement during close proximity operations  
 * @range 1-100 meters
 * @units m
 * @user Standard
 */
AP_GROUPINFO("DISTANCE_MIN", 12, Parameters, distance_min, DISTANCE_MIN_DEFAULT),
```

**Mounting Specifications:**
- **Antenna Platform**: Minimum 0.5m x 0.5m stable mounting surface
- **Vibration Damping**: Isolate tracker from vehicle chassis vibration
- **GPS Antenna Placement**: Clear sky view, minimum 1m from radio transmitters
- **Servo Protection**: Weather-resistant enclosure with thermal management

### Mobile Command Center Configuration

Mobile command centers require enhanced tracking capability for extended operations with multiple target vehicles and communication links.

**System Architecture:**
```mermaid
graph TB
    subgraph "Mobile Command Center"
        A[Primary AntennaTracker<br/>Target Tracking]
        B[Secondary Tracker<br/>Backup/Diversity]
        C[GPS Reference<br/>RTK Base Station]
        D[Communication Hub<br/>MAVLink Router]
    end
    
    subgraph "Target Vehicles"
        E[Primary Aircraft<br/>Mission Asset]
        F[Secondary Aircraft<br/>Support Asset]
    end
    
    subgraph "Ground Infrastructure"
        G[RTK Correction Service<br/>NTRIP/Radio]
        H[Mission Control<br/>GCS Integration]
    end
    
    A <-->|MAVLink Telemetry| E
    B <-->|Backup Link| F
    C -->|RTK Corrections| A
    C -->|RTK Corrections| B
    D --> A
    D --> B
    G --> C
    H --> D
```

**Configuration Example:**
```python
# Mobile command center parameter set
# Optimized for multi-vehicle tracking operations

# Enhanced GPS configuration for mobile operations
GPS_TYPE = 1                    # Auto-detect GPS type
GPS_TYPE2 = 1                   # Redundant GPS system
GPS_AUTO_SWITCH = 1             # Automatic GPS failover

# Mobile platform specific settings
START_LATITUDE = 0.0            # Will be set from GPS on first fix
START_LONGITUDE = 0.0           # Will be set from GPS on first fix
SYSID_TARGET = 0                # Auto-acquire first valid vehicle

# Tracking performance optimization
YAW_RANGE = 36000              # Full 360-degree rotation capability
PITCH_MIN = -9000              # 90-degree downward tilt
PITCH_MAX = 9000               # 90-degree upward tilt
TRACKING_TIMEOUT = 5.0         # 5-second telemetry timeout

# Servo configuration for mobile environment
SERVO_PITCH_TYPE = 0           # Position control servo
SERVO_YAW_TYPE = 0             # Position control servo
YAW_SLEW_TIME = 1.0           # 1-second full rotation time
PITCH_SLEW_TIME = 1.0         # 1-second full pitch travel time
```

### Vehicle Integration Requirements

#### Electrical Integration

**Power Requirements:**
- **Primary Power**: 12-24V DC vehicle electrical system
- **Power Consumption**: 2-5A typical, 10A peak during slew operations
- **Backup Power**: Uninterruptible power supply for GPS continuity
- **Voltage Regulation**: Isolated power supply to prevent electrical noise

**Electrical Schematic:**
```
Vehicle 12V/24V ----[Fuse 15A]----[Voltage Regulator]----[AntennaTracker]
                           |                    |
                    [Backup Battery]      [Noise Filter]
                           |                    |
                    [Charge Controller]    [Ground Isolation]
```

#### Mechanical Integration

**Mounting System Design:**
- **Base Platform**: Rigid mounting to vehicle chassis or roof rack
- **Stabilization**: Gyroscopic or active stabilization for rough terrain
- **Azimuth Range**: Mechanical stops to prevent cable wrap
- **Elevation Range**: Sufficient clearance for full pitch travel

**Safety Considerations:**
- **Emergency Stop**: Manual override for immediate servo shutdown
- **Collision Avoidance**: Mechanical limits preventing antenna damage
- **Weather Protection**: IP65 rated enclosure for outdoor operations
- **RF Safety**: Proper grounding and radiation pattern consideration

## GPS and Navigation Considerations

### GPS Receiver Selection and Configuration

Mobile tracking demands high-accuracy GPS systems with rapid acquisition and robust signal tracking. The system initialization process includes GPS-based home position establishment.

```cpp
/**
 * @brief GPS initialization for mobile platforms
 * 
 * @details Handles GPS startup and establishes initial home position
 *          for mobile tracking operations. Implements multi-fix validation
 *          for improved altitude accuracy.
 * 
 * Source: AntennaTracker/sensors.cpp:22-50
 */
void Tracker::update_GPS(void)
{
    gps.update();
    
    static uint32_t last_gps_msg_ms;
    static uint8_t ground_start_count = 5;
    
    if (gps.last_message_time_ms() != last_gps_msg_ms && 
        gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        last_gps_msg_ms = gps.last_message_time_ms();
        
        // Validate GPS fixes for mobile platform accuracy
        if (ground_start_count > 1) {
            ground_start_count--;
        } else if (ground_start_count == 1) {
            // Establish home position after multiple valid fixes
            if (current_loc.lat == 0 && current_loc.lng == 0) {
                ground_start_count = 5;  // Reset for better accuracy
            } else {
                current_loc = gps.location();
                IGNORE_RETURN(set_home(current_loc, false));
                ground_start_count = 0;
            }
        }
    }
}
```

**GPS Performance Requirements:**
- **Fix Type**: 3D GPS fix minimum, RTK preferred for precision applications
- **Update Rate**: 10Hz minimum for smooth mobile tracking
- **Accuracy**: <3m CEP standard GPS, <10cm RTK GPS
- **Cold Start Time**: <30 seconds for operational readiness
- **Signal Strength**: -130dBm sensitivity for urban/forest operations

### RTK GPS Integration

For high-precision mobile tracking applications, RTK GPS provides centimeter-level accuracy essential for maintaining precise antenna pointing during vehicle movement.

**RTK Configuration Steps:**

1. **Base Station Setup:**
   ```bash
   # Configure RTK base station coordinates
   GPS_TYPE = 17           # RTK Base Station mode
   GPS_POS1_TYPE = 1      # Single point positioning
   GPS_POS2_TYPE = 4      # Fix and hold mode
   ```

2. **Mobile Unit Configuration:**
   ```bash
   # Mobile RTK rover configuration
   GPS_TYPE = 16          # RTK Rover mode
   GPS_RTK_USE_BASE = 1   # Use base station corrections
   GPS_AUTO_SWITCH = 1    # Auto-switch between GPS types
   ```

3. **Correction Data Sources:**
   - **Radio Link**: Direct base station radio corrections
   - **NTRIP Client**: Internet-based correction services
   - **Satellite-based**: WAAS/EGNOS augmentation systems

### Navigation Coordinate Systems

The mobile tracking system handles multiple coordinate reference frames to maintain accurate pointing geometry during platform movement.

**Coordinate Frame Transformations:**

```cpp
/**
 * @brief Dynamic bearing and distance calculation for mobile platforms
 * 
 * @details Computes real-time bearing and distance between mobile tracker
 *          and target vehicle, accounting for both platform positions.
 * 
 * @note Updates at 50Hz for smooth tracking performance
 * @warning Requires valid GPS data from both tracker and target
 * 
 * Source: AntennaTracker/tracking.cpp:47-80
 */
void Tracker::update_bearing_and_distance()
{
    // Exit if no valid vehicle position
    if (!vehicle.location_valid) {
        return;
    }
    
    // Calculate bearing to vehicle from mobile tracker position
    if (mode != &mode_scan && !nav_status.manual_control_yaw) {
        nav_status.bearing = current_loc.get_bearing_to(vehicle.location_estimate) * 0.01f;
    }
    
    // Calculate ground distance between platforms
    nav_status.distance = current_loc.get_distance(vehicle.location_estimate);
    
    // Compute altitude difference for pitch calculation
    if (g.alt_source == ALT_SOURCE_GPS) {
        nav_status.alt_difference_gps = (vehicle.location_estimate.alt - current_loc.alt) * 0.01f;
    } else {
        nav_status.alt_difference_gps = vehicle.relative_alt * 0.01f;
    }
    
    // Calculate pitch angle to vehicle
    if (mode->number() != Mode::Number::SCAN && !nav_status.manual_control_pitch) {
        if (g.alt_source == ALT_SOURCE_BARO) {
            nav_status.pitch = degrees(atan2f(nav_status.alt_difference_baro, nav_status.distance));
        } else {
            nav_status.pitch = degrees(atan2f(nav_status.alt_difference_gps, nav_status.distance));
        }
    }
}
```

## Dynamic Positioning Algorithms

### Real-Time Tracking Adjustments

The mobile tracking system implements sophisticated algorithms to maintain accurate antenna pointing during dynamic operations with both tracker and target in motion.

**Predictive Position Estimation:**

The system uses velocity vectors to predict target position during telemetry dropouts, essential for maintaining tracking accuracy during radio link interruptions common in mobile operations.

**Algorithm Implementation:**
```cpp
/**
 * @brief Predictive tracking algorithm for mobile platforms
 * 
 * @details Implements advanced position prediction using velocity vectors
 *          to maintain tracking accuracy during telemetry interruptions.
 *          Critical for mobile-to-mobile tracking scenarios.
 * 
 * @param dt Time delta since last position update (seconds)
 * @return true if position estimate is valid, false if timeout exceeded
 * 
 * @note Maximum extrapolation time limited to TRACKING_TIMEOUT_SEC (5.0s)
 * @warning Accuracy degrades with time - implement telemetry link redundancy
 */
bool estimate_mobile_vehicle_position(float dt)
{
    if (dt < TRACKING_TIMEOUT_SEC) {
        // Project vehicle position using velocity vectors
        vehicle.location_estimate = vehicle.location;
        
        // Apply velocity compensation in North-East-Down frame
        float north_offset = vehicle.vel.x * dt;  // North velocity component
        float east_offset = vehicle.vel.y * dt;   // East velocity component
        float down_offset = -vehicle.vel.z * dt; // Down velocity (NED frame)
        
        // Update estimated position with velocity correction
        vehicle.location_estimate.offset(north_offset, east_offset);
        vehicle.location_estimate.alt += down_offset * 100.0f; // Convert to cm
        
        // Mark position as valid
        vehicle.location_valid = true;
        return true;
    } else {
        // Timeout exceeded - mark position as invalid
        vehicle.location_valid = false;
        return false;
    }
}
```

### Servo Control Optimization for Mobile Platforms

Mobile platforms introduce unique challenges including vibration, acceleration forces, and dynamic loading that require specialized servo control algorithms.

**Enhanced Servo Control:**

```cpp
/**
 * @brief Mobile-optimized servo control with vibration compensation
 * 
 * @details Implements enhanced servo control algorithms optimized for
 *          mobile platform operation including vibration filtering and
 *          acceleration compensation.
 * 
 * Source: AntennaTracker/servos.cpp (enhanced for mobile operation)
 */
void update_mobile_servo_control()
{
    // Apply low-pass filtering for vibration rejection
    float pitch_command_filtered = pitch_servo_out_filt.apply(pitch_command_raw);
    float yaw_command_filtered = yaw_servo_out_filt.apply(yaw_command_raw);
    
    // Compensation for vehicle acceleration effects
    Vector3f vehicle_accel = ahrs.get_accel_ef();
    float accel_compensation_pitch = calculate_accel_compensation(vehicle_accel);
    
    // Apply compensated servo commands
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 
                                   pitch_command_filtered + accel_compensation_pitch);
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 
                                   yaw_command_filtered);
}
```

**Key Performance Parameters:**
- **Control Loop Rate**: 50Hz minimum for stable mobile tracking
- **Servo Update Rate**: 400Hz for smooth motion during vehicle dynamics
- **Vibration Filter**: 2Hz low-pass filter for mechanical vibration rejection
- **Acceleration Compensation**: IMU-based compensation for vehicle acceleration effects

## Mission Scenarios and Use Cases

### Search and Rescue Operations

Mobile antenna trackers enable continuous communication with search aircraft during rescue operations where ground-based infrastructure is unavailable.

**Operational Profile:**
- **Platform**: All-terrain vehicle or aircraft
- **Range**: 50km radio horizon
- **Accuracy**: ±2 degree pointing accuracy during movement
- **Environment**: Remote terrain, adverse weather conditions

**Configuration Optimizations:**
```python
# Search and rescue configuration profile
SYSID_TARGET = 0              # Auto-acquire any vehicle
DISTANCE_MIN = 5.0            # 5m minimum tracking distance
YAW_SLEW_TIME = 0.5          # Fast slewing for rapid reacquisition
PITCH_SLEW_TIME = 0.5        # Fast elevation changes
AUTO_OPTIONS = 1              # Enable scan mode if target lost
```

### Military/Defense Applications

Mobile tracking systems provide critical communication links for tactical operations requiring secure, reliable communication with aerial assets.

**Security Considerations:**
- **RF Signature**: Minimize electromagnetic signature
- **Jamming Resistance**: Frequency-agile communication systems
- **Encryption**: End-to-end encrypted telemetry links
- **Stealth Operation**: Silent operation modes for covert applications

### Commercial UAV Operations

Commercial operations benefit from mobile tracking for agricultural monitoring, pipeline inspection, and aerial surveying where ground crews must follow aircraft operations.

**Operational Benefits:**
- **Extended Range**: Maintain BVLOS communication links
- **Real-time Control**: Continuous command and control capability
- **Data Throughput**: High-bandwidth data links for HD video and sensor data
- **Regulatory Compliance**: Maintain required communication links per regulations

## Troubleshooting and Diagnostics

### Common Mobile Tracking Issues

**GPS Position Accuracy:**
```cpp
/**
 * @brief GPS diagnostic functions for mobile tracking
 * 
 * @details Provides diagnostic information for GPS performance
 *          assessment in mobile tracking applications
 */
void diagnose_gps_performance()
{
    // Check GPS fix quality
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS: No 3D fix - mobile tracking degraded");
        return;
    }
    
    // Verify GPS accuracy metrics
    float hdop = gps.get_hdop() * 0.01f;
    if (hdop > 2.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS: Poor HDOP %0.1f - position accuracy degraded", hdop);
    }
    
    // Check satellite count
    uint8_t num_sats = gps.num_sats();
    if (num_sats < 6) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GPS: Low satellite count %d", num_sats);
    }
}
```

**Servo Performance Monitoring:**
- **Position Feedback**: Monitor servo position accuracy during movement
- **Power Consumption**: Verify adequate power supply during slewing operations  
- **Temperature Monitoring**: Prevent servo overheating during extended operations
- **Mechanical Wear**: Inspect for backlash and mechanical degradation

### Performance Optimization Guidelines

**Telemetry Link Optimization:**
1. **Radio Configuration**: Optimize radio parameters for mobile environment
2. **Antenna Diversity**: Implement diversity reception for link reliability
3. **Adaptive Data Rates**: Adjust telemetry rates based on link quality
4. **Redundant Links**: Configure backup communication paths

**System Health Monitoring:**
```cpp
/**
 * @brief Mobile platform health monitoring
 * 
 * @details Monitors critical system parameters for mobile tracking operations
 */
void monitor_mobile_system_health()
{
    // Monitor GPS health
    if (gps.last_message_time_ms() - AP_HAL::millis() > 1000) {
        AP_Notify::flags.gps_status = false;
    }
    
    // Monitor servo power consumption
    float servo_current = battery.current_amps();
    if (servo_current > 8.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "High servo current: %0.1fA", servo_current);
    }
    
    // Monitor tracking accuracy
    if (nav_status.distance > 0 && nav_status.distance < 1000.0f) {
        float pointing_error = calculate_pointing_error();
        if (pointing_error > 5.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Pointing error: %0.1f degrees", pointing_error);
        }
    }
}
```

## Safety and Regulatory Considerations

### Operational Safety

**Risk Assessment:**
- **Mechanical Hazards**: Rotating antenna systems pose collision risks
- **RF Exposure**: High-power transmitters require safety zones
- **Vehicle Integration**: Proper mounting to prevent system detachment
- **Emergency Procedures**: Manual override and emergency stop procedures

**Safety Implementation:**
```cpp
/**
 * @brief Safety interlock system for mobile operations
 * 
 * @details Implements comprehensive safety checks for mobile antenna
 *          tracker operations including emergency stop functionality
 */
void enforce_mobile_safety_interlocks()
{
    // Check safety switch state
    if (hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        // Disable servo outputs when safety switch disarmed
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 0);
        SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 0);
        return;
    }
    
    // Verify soft-arm state
    if (!hal.util->get_soft_armed()) {
        // Apply safe servo positions when disarmed
        switch ((PWMDisarmed)g.disarm_pwm.get()) {
        case PWMDisarmed::TRIM:
            SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 0);
            break;
        default:
        case PWMDisarmed::ZERO:
            SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_yaw, 0);
            SRV_Channels::set_output_pwm(SRV_Channel::k_tracker_pitch, 0);
            break;
        }
    }
}
```

### Regulatory Compliance

**Communication Regulations:**
- **Frequency Coordination**: Ensure proper frequency allocation and coordination
- **Power Limits**: Comply with regional RF power limitations
- **Spurious Emissions**: Meet regulatory requirements for clean RF output
- **Operator Licensing**: Verify proper operator certification requirements

**Aviation Integration:**
- **Airspace Coordination**: Coordinate with aviation authorities for BVLOS operations
- **Communication Requirements**: Maintain required communication links per regulations
- **Emergency Procedures**: Implement lost-link and emergency communication procedures
- **Documentation**: Maintain operational logs and system documentation

## Conclusion

Mobile AntennaTracker deployments represent a significant advancement in autonomous vehicle communication systems, enabling continuous high-bandwidth links with aerial assets across diverse operational scenarios. The system's sophisticated GPS-based positioning, predictive tracking algorithms, and robust servo control provide the foundation for reliable mobile tracking operations.

**Key Implementation Success Factors:**
- **GPS Accuracy**: High-quality GPS systems with RTK capability for precision applications
- **Mechanical Design**: Robust mounting and vibration isolation for vehicle integration
- **Power Management**: Adequate power supply and backup systems for continuous operation
- **Safety Systems**: Comprehensive safety interlocks and emergency procedures
- **Performance Monitoring**: Real-time system health monitoring and diagnostics

**Future Enhancement Opportunities:**
- **AI-based Prediction**: Machine learning algorithms for improved target position prediction
- **Multi-target Tracking**: Simultaneous tracking of multiple aircraft with antenna arrays
- **Autonomous Navigation**: Integration with vehicle autopilot systems for coordinated movement
- **5G Integration**: Next-generation cellular communication for backup telemetry links

This documentation serves as the definitive guide for implementing mobile AntennaTracker systems in challenging operational environments where traditional stationary trackers cannot provide the required coverage and flexibility.

---

**Cross-References:**
- [AntellaTracker System Overview](../README.md)
- [GPS Configuration Guide](../../configuration/gps_setup.md)
- [Servo Calibration Procedures](../../configuration/servo_calibration.md)
- [MAVLink Protocol Documentation](../../communication/mavlink_protocol.md)
- [Safety Systems Documentation](../../safety/safety_systems.md)

**Technical Support:**
For technical support and advanced configuration assistance, refer to the ArduPilot community forums and documentation wiki at ardupilot.org.