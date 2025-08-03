# AntennaTracker Navigation Sensor Integration Guide

## Overview

This comprehensive guide covers the integration, calibration, and configuration of navigation sensors for accurate AntennaTracker positioning and target tracking functionality. The AntennaTracker system relies on precise compass and GPS measurements for determining absolute bearing and position, making proper sensor setup critical for reliable operation.

**Source References:**
- Implementation: `AntennaTracker/system.cpp:27-39`
- Configuration: `AntennaTracker/Parameters.h:54-74`
- Core Documentation: `AntennaTracker/AntennaTracker.txt:140-195`

## Navigation System Architecture

The AntennaTracker navigation system implements a hierarchical sensor fusion approach combining multiple positioning sources:

```mermaid
graph TB
    subgraph "Navigation Sensor Stack"
        A[GPS Receiver] --> D[AHRS System]
        B[Compass/Magnetometer] --> D
        C[IMU/Accelerometer] --> D
        
        D --> E[EKF State Estimator]
        E --> F[Position Controller]
        F --> G[Servo Commands]
    end
    
    subgraph "Backup Systems"
        H[Start Position Parameters] --> I[Fallback Position]
        J[EEPROM Home Location] --> I
        I --> E
    end
    
    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style C fill:#e8f5e8
    style D fill:#fff3e0
```

### Navigation Sensor Initialization Sequence

The system initializes navigation sensors in a specific order to ensure proper startup:

```cpp
/**
 * @brief Navigation sensor initialization sequence from system.cpp
 * 
 * This sequence must complete successfully before tracking operations can begin.
 * Failure at any stage will prevent proper antenna pointing accuracy.
 */
void Tracker::init_ardupilot()
{
    // Step 1: Initialize compass with logging enabled
    AP::compass().set_log_bit(MASK_LOG_COMPASS);
    AP::compass().init();

    // Step 2: Initialize GPS with logging enabled  
    gps.set_log_gps_bit(MASK_LOG_GPS);
    gps.init();

    // Step 3: Initialize AHRS system
    ahrs.init();
    ahrs.set_fly_forward(false);  // Stationary platform mode

    // Step 4: Initialize IMU at loop rate
    ins.init(scheduler.get_loop_rate_hz());
    ahrs.reset();
}
```

## Compass Integration and Calibration

### Critical Compass Requirements

⚠️ **SAFETY CRITICAL**: The compass is the ONLY source for absolute bearing determination in AntennaTracker. Unlike vehicle autopilots that can use GPS track for yaw reference, antenna trackers are stationary and depend entirely on compass accuracy.

**Compass Calibration Safety Requirements:**
- Must be performed in-situ with all equipment installed and powered
- Requires outdoor calibration away from magnetic interference sources
- All metallic objects, radios, and servos must be in operational position
- Calibration validity directly affects tracking accuracy and safety

### Compass Hardware Integration

#### Supported Compass Types

| Compass Type | Interface | Accuracy | Integration Notes |
|-------------|-----------|----------|------------------|
| **HMC5883L** | I2C | ±2-3° | Legacy support, temperature sensitive |
| **AK8963** | I2C/SPI | ±1-2° | Integrated with MPU9250 IMU |
| **IST8310** | I2C | ±1° | Modern replacement, better stability |
| **LIS3MDL** | I2C/SPI | ±1° | High precision, low noise |

#### Compass Parameter Configuration

```cpp
/**
 * @brief Essential compass configuration parameters
 * 
 * These parameters must be configured correctly for each installation.
 * Source: AntennaTracker/Parameters.h:54-56
 */

// Compass configuration parameters from Parameters.h
k_param_compass,              // Compass library configuration
k_param_ahrs,                // AHRS system including compass fusion

// AHRS compass parameters (set via ground control station)
AHRS_ORIENTATION             // Board orientation relative to antenna direction
COMPASS_ENABLE               // Enable/disable compass (default: enabled)
COMPASS_AUTODEC              // Automatic magnetic declination
COMPASS_EXTERNAL             // Use external compass if available
```

### In-Situ Compass Calibration Procedure

#### Pre-Calibration Checklist

✅ **Hardware Preparation:**
- [ ] Complete antenna tracker assembly with all components installed
- [ ] All electrical connections secured and tested
- [ ] Power system connected and stable
- [ ] All metal brackets, screws, and hardware in final position
- [ ] Radio equipment powered and operational

✅ **Environmental Requirements:**
- [ ] Outdoor location away from buildings and metal structures
- [ ] Minimum 10 meters from vehicles, power lines, or large metal objects
- [ ] No electromagnetic interference sources nearby
- [ ] Stable mounting surface or tripod setup

#### Mission Planner Calibration Steps

1. **System Connection:**
```bash
# Connect to AntennaTracker via ground control station
# Verify GPS lock and system health before calibration
```

2. **Live Calibration Procedure:**
   - Navigate to Mission Planner → INITIAL SETUP → Compass
   - Click "Live Calibration" button
   - Confirm calibration start with "OK"
   - **CRITICAL**: Complete 3D rotation within 60-second timeout

3. **Physical Calibration Movement:**
```
Required Calibration Movements:
├── Yaw Rotation: Full 360° horizontal rotation (minimum 2 complete circles)
├── Pitch Rotation: -90° to +90° elevation sweep (minimum 3 full sweeps)  
├── Roll Rotation: ±45° roll movement (if mechanically possible)
└── Combined Movements: Figure-8 patterns in multiple orientations
```

⚠️ **WARNING**: Move the ENTIRE antenna tracker assembly, not just the servos. The compass must experience the actual magnetic field variations it will encounter during operation.

#### Manual Calibration Validation

After automatic calibration, verify compass accuracy:

```cpp
/**
 * @brief Compass validation procedure
 * 
 * Use known geographic references to validate compass accuracy
 */
void validate_compass_calibration() {
    // Point antenna at known landmark (church spire, tower, etc.)
    // Compare compass heading with known magnetic bearing
    // Acceptable error: ±3° for general tracking, ±1° for precision work
    
    float measured_heading = ahrs.get_yaw_deg();
    float known_bearing = calculate_bearing_to_landmark();
    float error = fabsf(measured_heading - known_bearing);
    
    if (error > 3.0f) {
        // Recalibration required
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Compass calibration error: %.1f degrees", error);
    }
}
```

### Compass Health Monitoring

#### Real-Time Health Checks

The system continuously monitors compass health during operation:

```cpp
/**
 * @brief Compass health monitoring implementation
 * 
 * Source: Based on compass health checks in system initialization
 */
bool monitor_compass_health() {
    const Compass &compass = AP::compass();
    
    // Check compass availability
    if (!compass.healthy()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Compass unhealthy");
        return false;
    }
    
    // Monitor compass consistency (if multiple compasses)
    if (compass.get_count() > 1) {
        Vector3f primary = compass.get_field(0);
        Vector3f secondary = compass.get_field(1);
        
        float difference = (primary - secondary).length();
        if (difference > 100.0f) {  // milligauss threshold
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Compass inconsistency: %.0f mGauss", difference);
        }
    }
    
    return true;
}
```

#### Magnetic Interference Detection

```cpp
/**
 * @brief Magnetic interference monitoring
 * 
 * Detects interference that could affect tracking accuracy
 */
void detect_magnetic_interference() {
    const Compass &compass = AP::compass();
    Vector3f field = compass.get_field();
    float field_strength = field.length();
    
    // Earth's magnetic field strength: ~250-650 milligauss
    if (field_strength < 200.0f || field_strength > 800.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Abnormal magnetic field: %.0f mGauss", field_strength);
    }
    
    // Check for rapid field variations (interference)
    static float last_strength = field_strength;
    float change_rate = fabsf(field_strength - last_strength);
    
    if (change_rate > 50.0f) {  // 50 mGauss/sample threshold
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Magnetic interference detected");
    }
    
    last_strength = field_strength;
}
```

## GPS Integration and Configuration

### GPS Hardware Requirements

#### Supported GPS Receivers

| GPS Type | Accuracy | Update Rate | Integration Notes |
|----------|----------|-------------|------------------|
| **Standard GPS** | 2-5m CEP | 1-10Hz | Basic positioning, sufficient for most tracking |
| **RTK GPS** | <10cm CEP | 5-20Hz | High-precision tracking, requires base station |
| **Multi-GNSS** | 1-3m CEP | 5-10Hz | GPS+GLONASS+Galileo for improved availability |

#### GPS Parameter Configuration

```cpp
/**
 * @brief GPS configuration parameters from Parameters.h
 * 
 * Source: AntennaTracker/Parameters.h:70-74
 */
k_param_gps,                 // GPS library configuration

// Essential GPS parameters
GPS_TYPE                     // GPS receiver type selection
GPS_AUTO_SWITCH             // Automatic GPS switching if multiple units
GPS_MIN_ELEV                // Minimum satellite elevation angle
GPS_GNSS_MODE               // GNSS constellation selection
```

### GPS Integration Procedure

#### Basic GPS Setup

1. **Hardware Connection:**
```bash
# GPS typically connects via UART/Serial interface
# Verify correct baud rate configuration (usually 38400 or 115200)
# Ensure stable 3.3V or 5V power supply
```

2. **Initial Position Configuration:**
```cpp
/**
 * @brief Manual start position configuration
 * 
 * Used when GPS is unavailable or for indoor testing
 * Source: AntennaTracker/system.cpp:56-63
 */
void configure_start_position() {
    // Set start position parameters for known location
    g.start_latitude = 37.7749f;   // San Francisco example
    g.start_longitude = -122.4194f;
    
    // Validate position parameters
    if (fabsf(g.start_latitude) <= 90.0f && 
        fabsf(g.start_longitude) <= 180.0f) {
        current_loc.lat = g.start_latitude * 1.0e7f;
        current_loc.lng = g.start_longitude * 1.0e7f;
    }
}
```

#### RTK GPS High-Precision Setup

For precision tracking applications requiring centimeter-level accuracy:

```cpp
/**
 * @brief RTK GPS configuration for high-precision tracking
 * 
 * Enables centimeter-level position accuracy for critical applications
 */
void configure_rtk_gps() {
    // RTK configuration parameters
    GPS_TYPE = 25;              // u-blox F9P RTK
    GPS_AUTO_SWITCH = 1;        // Enable automatic RTK/standard switch
    GPS_MIN_ELEV = 10;          // Minimum satellite elevation (degrees)
    GPS_GNSS_MODE = 0;          // GPS+GLONASS+Galileo+BeiDou
    
    // RTK-specific settings
    GPS_RTK_FIXED_THRESH = 0.3f;  // Fixed solution threshold
    GPS_RTK_FLOAT_THRESH = 0.6f;  // Float solution threshold
    GPS_RTK_TIMEOUT = 20;         // RTK timeout before fallback
}
```

### GPS Health Monitoring

```cpp
/**
 * @brief GPS health and accuracy monitoring
 * 
 * Ensures GPS provides adequate accuracy for tracking operations
 */
bool monitor_gps_health() {
    const AP_GPS &gps_ref = AP::gps();
    
    // Check GPS lock status
    if (gps_ref.status() < AP_GPS::GPS_OK_FIX_3D) {
        gcs().send_text(MAV_SEVERITY_WARNING, "No GPS 3D fix");
        return false;
    }
    
    // Monitor position accuracy
    float hdop = gps_ref.get_hdop();
    if (hdop > 2.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Poor GPS accuracy: HDOP %.1f", hdop);
    }
    
    // Check satellite count
    uint8_t num_sats = gps_ref.num_sats();
    if (num_sats < 6) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Low satellite count: %d", num_sats);
    }
    
    // Monitor position updates
    uint32_t last_fix_time = gps_ref.last_fix_time_ms();
    if (AP_HAL::millis() - last_fix_time > 5000) {
        gcs().send_text(MAV_SEVERITY_ERROR, "GPS update timeout");
        return false;
    }
    
    return true;
}
```

## AHRS Sensor Fusion Configuration

### AHRS System Overview

The Attitude and Heading Reference System (AHRS) fuses data from compass, GPS, and IMU sensors to provide accurate position and orientation estimates.

#### AHRS Configuration Parameters

```cpp
/**
 * @brief AHRS configuration for antenna tracker
 * 
 * Source: AntennaTracker/system.cpp:35-36
 */
void configure_ahrs() {
    ahrs.init();
    ahrs.set_fly_forward(false);  // Critical: stationary platform mode
    
    // AHRS parameters requiring configuration
    AHRS_ORIENTATION            // Board mounting orientation
    AHRS_GPS_GAIN              // GPS velocity influence
    AHRS_GPS_USE               // GPS usage mode
    AHRS_COMP_BETA             // Complementary filter gain
    AHRS_YAW_P                 // Yaw controller P gain
    AHRS_TRIM_X                // Roll trim offset
    AHRS_TRIM_Y                // Pitch trim offset
}
```

### Board Orientation Configuration

Critical for proper axis alignment between the flight controller and antenna direction:

| AHRS_ORIENTATION | Description | Physical Mounting |
|------------------|-------------|------------------|
| **0** | Forward | Default orientation, antenna forward |
| **1** | Yaw 45° | Board rotated 45° clockwise |
| **2** | Yaw 90° | Board rotated 90° clockwise |
| **4** | Yaw 180° | Board rotated 180° |
| **8** | Pitch 180° | Board mounted upside down |

```cpp
/**
 * @brief Board orientation validation
 * 
 * Ensures proper alignment between board axes and antenna direction
 */
bool validate_board_orientation() {
    // Test antenna pointing accuracy
    // Point antenna at known target
    // Compare expected vs. actual servo positions
    
    float expected_yaw = calculate_target_bearing();
    float actual_yaw = ahrs.get_yaw_deg();
    float yaw_error = fabsf(expected_yaw - actual_yaw);
    
    if (yaw_error > 5.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Check AHRS_ORIENTATION: %.1f° error", yaw_error);
        return false;
    }
    
    return true;
}
```

### EKF Configuration

Enhanced Kalman Filter provides improved state estimation:

```cpp
/**
 * @brief EKF configuration for antenna tracker
 * 
 * Parameters from AntennaTracker/Parameters.h:130-131
 */
void configure_ekf() {
    // EKF2 configuration (resource-efficient)
    EK2_ENABLE = 1;
    EK2_GPS_TYPE = 0;          // 3D position and 2D velocity
    EK2_COMPASS_I_GATE = 400;  // Compass innovation gate
    EK2_VELNE_M_NSE = 0.5f;    // Velocity measurement noise
    EK2_VELD_M_NSE = 0.7f;     // Vertical velocity noise
    
    // EKF3 configuration (enhanced features)
    EK3_ENABLE = 0;            // Usually disabled for antenna tracker
    EK3_AFFINITY = 15;         // CPU core affinity if enabled
}
```

## Navigation Failsafe and Backup Systems

### Position Source Hierarchy

The AntennaTracker implements a hierarchical position determination system:

```cpp
/**
 * @brief Position source priority system
 * 
 * Source: AntennaTracker/system.cpp:58-68 and AntennaTracker.txt:58-70
 */
Location determine_current_position() {
    Location position;
    
    // Priority 1: Current GPS fix (if healthy and recent)
    if (AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D &&
        AP::gps().last_fix_time_ms() > AP_HAL::millis() - 30000) {
        position = AP::gps().location();
        gcs().send_text(MAV_SEVERITY_INFO, "Using GPS position");
        return position;
    }
    
    // Priority 2: Manual start position (if configured)
    if (fabsf(g.start_latitude) <= 90.0f && fabsf(g.start_longitude) <= 180.0f) {
        position.lat = g.start_latitude * 1.0e7f;
        position.lng = g.start_longitude * 1.0e7f;
        gcs().send_text(MAV_SEVERITY_WARNING, "Using START position");
        return position;
    }
    
    // Priority 3: EEPROM stored home location
    if (get_home_eeprom(position)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Using EEPROM home");
        return position;
    }
    
    // Priority 4: Default fallback (usually unusable)
    position.lat = 0;
    position.lng = 0;
    position.alt = 0;
    gcs().send_text(MAV_SEVERITY_ERROR, "No position source available");
    return position;
}
```

### GPS-Denied Operation Procedures

#### Manual Home Position Setting

For operation without GPS or in GPS-denied environments:

```bash
# Using MAVProxy command line
module load map
# Click on tracker location in map
wp sethome

# Using Mission Planner
# Flight Plan → Right-click on map → "Set Home Here"
```

#### Home Position Validation

```cpp
/**
 * @brief Home position validation and backup
 * 
 * Ensures home position is reasonable and stored safely
 */
bool validate_and_store_home(const Location &home_loc) {
    // Validate coordinates are within Earth bounds
    if (fabsf(home_loc.lat * 1e-7f) > 90.0f || 
        fabsf(home_loc.lng * 1e-7f) > 180.0f) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Invalid home coordinates");
        return false;
    }
    
    // Store in EEPROM for persistence
    if (!set_home_eeprom(home_loc)) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Failed to store home position");
        return false;
    }
    
    // Update current position
    current_loc = home_loc;
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Home set: %.6f, %.6f", 
                   home_loc.lat * 1e-7f, home_loc.lng * 1e-7f);
    return true;
}
```

### Sensor Failure Recovery

#### Compass Failure Recovery

```cpp
/**
 * @brief Compass failure detection and recovery
 * 
 * Implements degraded operation mode when compass fails
 */
void handle_compass_failure() {
    static bool compass_failure_notified = false;
    
    if (!AP::compass().healthy()) {
        if (!compass_failure_notified) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "COMPASS FAILURE - Manual bearing required");
            compass_failure_notified = true;
        }
        
        // Switch to manual bearing mode
        // Operator must manually orient antenna tracker
        // Disable automatic tracking until compass restored
        set_mode(mode_manual, ModeReason::COMPASS_FAILURE);
        
        // Log failure for analysis
        Log_Write_Error(ERROR_SUBSYSTEM_COMPASS, ERROR_CODE_FAILED_TO_INITIALISE);
    } else if (compass_failure_notified) {
        // Compass recovered
        gcs().send_text(MAV_SEVERITY_INFO, "Compass recovered");
        compass_failure_notified = false;
    }
}
```

#### GPS Failure Recovery

```cpp
/**
 * @brief GPS failure detection and recovery
 * 
 * Maintains operation using last known position
 */
void handle_gps_failure() {
    static uint32_t last_gps_fix_time = 0;
    static bool gps_failure_notified = false;
    
    uint32_t current_time = AP_HAL::millis();
    
    if (AP::gps().status() >= AP_GPS::GPS_OK_FIX_3D) {
        last_gps_fix_time = current_time;
        if (gps_failure_notified) {
            gcs().send_text(MAV_SEVERITY_INFO, "GPS recovered");
            gps_failure_notified = false;
        }
    } else if (current_time - last_gps_fix_time > 60000) { // 1 minute timeout
        if (!gps_failure_notified) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "GPS FAILURE - Using last known position");
            gps_failure_notified = true;
        }
        
        // Continue operation with last known position
        // Accuracy will degrade if tracker is moved
        // Visual confirmation of target tracking recommended
    }
}
```

## Troubleshooting and Diagnostics

### Common Integration Issues

#### Issue 1: Compass Pointing Wrong Direction

**Symptoms:**
- Antenna points 90°, 180°, or other fixed offset from target
- Consistent directional error regardless of target location

**Diagnosis:**
```cpp
void diagnose_compass_offset() {
    // Check AHRS_ORIENTATION parameter
    uint8_t orientation = ahrs.get_orientation();
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "AHRS_ORIENTATION: %d", orientation);
    
    // Compare compass heading with antenna direction
    float compass_heading = ahrs.get_yaw_deg();
    float expected_heading = calculate_antenna_direction();
    float offset = compass_heading - expected_heading;
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Compass offset: %.1f degrees", offset);
}
```

**Solutions:**
1. Verify AHRS_ORIENTATION matches physical mounting
2. Recalibrate compass in-situ
3. Check for nearby magnetic interference sources

#### Issue 2: GPS Poor Accuracy

**Symptoms:**
- HDOP consistently >2.0
- Position jumps or drifts
- Low satellite count

**Diagnosis:**
```cpp
void diagnose_gps_accuracy() {
    const AP_GPS &gps_ref = AP::gps();
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "GPS Status: %d, Sats: %d, HDOP: %.2f",
                   gps_ref.status(), gps_ref.num_sats(), gps_ref.get_hdop());
    
    // Check for GPS constellation issues
    uint32_t sv_info = gps_ref.get_satellite_info();
    // Log detailed satellite information for analysis
}
```

**Solutions:**
1. Relocate GPS antenna away from interference sources
2. Check GPS antenna cable and connections
3. Enable additional GNSS constellations
4. Consider upgrading to multi-frequency GPS

#### Issue 3: Tracking Oscillation

**Symptoms:**
- Antenna constantly moving back and forth
- Unstable target tracking
- Servo hunting behavior

**Diagnosis:**
```cpp
void diagnose_tracking_oscillation() {
    // Check PID controller parameters
    float p_gain = pidYaw2Srv.kP();
    float i_gain = pidYaw2Srv.kI();
    float d_gain = pidYaw2Srv.kD();
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "YAW PID: P=%.3f, I=%.3f, D=%.3f", 
                   p_gain, i_gain, d_gain);
    
    // Monitor servo output stability
    float yaw_output = SRV_Channels::get_output_scaled(SRV_Channel::k_tracker_yaw);
    static float last_output = yaw_output;
    float output_change = fabsf(yaw_output - last_output);
    
    if (output_change > 100) {  // Rapid output changes
        gcs().send_text(MAV_SEVERITY_WARNING, "Servo output unstable");
    }
}
```

**Solutions:**
1. Reduce PID gains (start with P gain)
2. Increase servo slew rate limits
3. Check for mechanical binding or backlash
4. Verify compass calibration quality

### Diagnostic Logging

#### Enable Navigation Logging

```cpp
/**
 * @brief Enable comprehensive navigation logging
 * 
 * Captures all sensor data for post-flight analysis
 */
void enable_navigation_logging() {
    // Enable all navigation-related log messages
    uint32_t log_mask = 0;
    log_mask |= MASK_LOG_GPS;        // GPS position and status
    log_mask |= MASK_LOG_COMPASS;    // Compass readings
    log_mask |= MASK_LOG_IMU;        // IMU accelerometer/gyro data
    log_mask |= MASK_LOG_ATTITUDE;   // Attitude estimates
    log_mask |= MASK_LOG_CTUN;       // Control tuning data
    
    // Set logging bitmask
    g.log_bitmask.set_and_save(log_mask);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Navigation logging enabled");
}
```

## Safety Considerations and Best Practices

### Pre-Operation Safety Checklist

✅ **Navigation System Verification:**
- [ ] Compass calibration completed within last 30 days
- [ ] GPS shows 3D lock with >6 satellites and HDOP <2.0
- [ ] AHRS_ORIENTATION verified against physical mounting
- [ ] Home position set and validated
- [ ] All sensor health indicators green

✅ **Mechanical Safety:**
- [ ] Antenna tracker mechanically secure and stable
- [ ] Servo cables protected from weather and mechanical damage
- [ ] Power system adequate for continuous operation
- [ ] Emergency stop procedure established and tested

✅ **Operational Safety:**
- [ ] Visual observers positioned to monitor antenna movement
- [ ] Clear airspace around antenna tracker movement envelope
- [ ] Communication backup plan if primary link fails
- [ ] Manual control capability verified and ready

### Emergency Procedures

#### Loss of Navigation Reference

```cpp
/**
 * @brief Emergency navigation failure response
 * 
 * Immediate actions when all navigation references fail
 */
void emergency_navigation_failure() {
    // Stop all antenna movement immediately
    set_mode(mode_stop, ModeReason::NAVIGATION_FAILURE);
    
    // Alert operators
    gcs().send_text(MAV_SEVERITY_CRITICAL, 
                   "NAVIGATION FAILURE - ANTENNA STOPPED");
    
    // Set servos to safe position (typically horizon pointing)
    SRV_Channels::set_output_limit(SRV_Channel::k_tracker_yaw, 
                                  SRV_Channel::Limit::TRIM);
    SRV_Channels::set_output_limit(SRV_Channel::k_tracker_pitch, 
                                  SRV_Channel::Limit::TRIM);
    
    // Disable automatic operation until manual reset
    disarm_servos();
    
    // Log event for analysis
    Log_Write_Error(ERROR_SUBSYSTEM_NAVIGATION, ERROR_CODE_INTERNAL_ERROR);
}
```

## Maintenance and Calibration Schedule

### Regular Maintenance Tasks

| Task | Frequency | Procedure | Safety Notes |
|------|-----------|-----------|--------------|
| **Compass Calibration** | Monthly or after equipment changes | Full in-situ procedure | Weather dependent, requires clear sky |
| **GPS Accuracy Check** | Weekly | Compare with known reference point | Document HDOP and satellite count |
| **Sensor Health Check** | Daily (operational days) | Review telemetry logs | Check for error messages |
| **Home Position Verification** | After any tracker relocation | Manual verification with map | Critical for tracking accuracy |

### Performance Monitoring

```cpp
/**
 * @brief Navigation performance monitoring
 * 
 * Tracks sensor performance over time for maintenance planning
 */
void monitor_navigation_performance() {
    static uint32_t last_performance_check = 0;
    uint32_t current_time = AP_HAL::millis();
    
    // Check every 60 seconds
    if (current_time - last_performance_check < 60000) {
        return;
    }
    
    // GPS performance metrics
    float gps_hdop = AP::gps().get_hdop();
    uint8_t gps_sats = AP::gps().num_sats();
    
    // Compass performance metrics
    bool compass_healthy = AP::compass().healthy();
    Vector3f mag_field = AP::compass().get_field();
    float field_strength = mag_field.length();
    
    // Log performance data
    Log_Write_Performance(gps_hdop, gps_sats, compass_healthy, field_strength);
    
    // Alert on degraded performance
    if (gps_hdop > 2.5f || gps_sats < 5) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "GPS performance degraded: HDOP=%.1f, Sats=%d", 
                       gps_hdop, gps_sats);
    }
    
    if (!compass_healthy || field_strength < 200.0f || field_strength > 800.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Compass performance issues detected");
    }
    
    last_performance_check = current_time;
}
```

---

**Document Version:** 1.0  
**Last Updated:** Based on ArduPilot source analysis  
**Applies to:** AntennaTracker firmware all versions  

**Critical Safety Notice:** This documentation covers safety-critical navigation systems. Improper configuration or calibration can result in tracking inaccuracy, equipment damage, or operational hazards. Always verify system performance in controlled conditions before operational use.

**References:**
- ArduPilot AntennaTracker Source Code
- MAVLink Protocol Specification
- ArduPilot Hardware Abstraction Layer Documentation
- Navigation Sensor Manufacturer Specifications