# AP_AHRS Integration Examples and Best Practices

## Overview

This document provides comprehensive integration examples for the AP_AHRS (Attitude Heading Reference System) library, demonstrating practical usage patterns for vehicle applications. AP_AHRS serves as the primary interface for attitude estimation, sensor fusion, and navigation state management in ArduPilot, providing critical data for flight control systems.

The AP_AHRS system integrates multiple sensors (IMU, GPS, compass, barometer) through Extended Kalman Filter algorithms to provide accurate vehicle state estimation essential for autonomous operation.

## Table of Contents

1. [Basic Integration Patterns](#basic-integration-patterns)
2. [Initialization Sequences](#initialization-sequences)
3. [Data Access Methods](#data-access-methods)
4. [Coordinate Frame Transformations](#coordinate-frame-transformations)
5. [Vehicle-Specific Integration](#vehicle-specific-integration)
6. [Error Handling and Robustness](#error-handling-and-robustness)
7. [Multi-Threading and Synchronization](#multi-threading-and-synchronization)
8. [Advanced Usage Patterns](#advanced-usage-patterns)
9. [Performance Considerations](#performance-considerations)
10. [Integration with Control Systems](#integration-with-control-systems)

## Basic Integration Patterns

### Simple AHRS Integration

The most basic AP_AHRS integration follows this pattern, as demonstrated in the test example:

```cpp
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Vehicle/AP_Vehicle.h>

class VehicleExample : public AP_Vehicle {
public:
    // Initialize AHRS with appropriate flags
    AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
    
    void init() {
        // Initialize board configuration first
        BoardConfig.init();
        
        // Initialize inertial sensors at 100Hz
        ins.init(100);
        
        // Initialize AHRS system
        ahrs.init();
        
        // Initialize other sensors
        serial_manager.init();
        AP::compass().init();
        AP::gps().init();
    }
    
    void main_loop() {
        // Update AHRS state - call this every loop
        ahrs.update();
        
        // Access attitude data
        float roll_deg = ahrs.get_roll_deg();
        float pitch_deg = ahrs.get_pitch_deg();  
        float yaw_deg = ahrs.get_yaw_deg();
        
        // Access attitude as rotation matrix
        const Matrix3f &rot_matrix = ahrs.get_rotation_body_to_ned();
        
        // Access gyro data with drift correction
        const Vector3f &gyro = ahrs.get_gyro();
    }
};
```

### Production Vehicle Integration

Real vehicle implementations extend AP_Vehicle and integrate AHRS as a core component:

```cpp
// From ArduCopter implementation pattern
class Copter : public AP_Vehicle {
public:
    // AHRS instance with vehicle-specific configuration
    AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
    
    // Initialize in vehicle setup
    void init_ardupilot() override {
        // Standard initialization sequence
        ahrs.init();
        
        // Set vehicle-specific parameters
        ahrs.set_vehicle_class(AP_AHRS::VehicleClass::COPTER);
        ahrs.set_fly_forward(false);  // Copters don't fly forward by default
        
        // Initialize companion systems that depend on AHRS
        attitude_control = new AC_AttitudeControl_Multi(ahrs);
        pos_control = new AC_PosControl(ahrs);
    }
    
    void fast_loop() {
        // Update AHRS at highest rate (typically 400Hz)
        ahrs.update();
        
        // Update control systems that depend on AHRS
        attitude_control->update_ahrs_view();
        
        // Run attitude controller
        attitude_control->rate_controller_run();
    }
};
```

## Initialization Sequences

### Standard Initialization Order

Proper AHRS initialization requires careful ordering of dependent systems:

```cpp
void init_ahrs_system() {
    // 1. Board and hardware initialization
    BoardConfig.init();
    
    // 2. Initialize inertial sensors first
    ins.init(100);  // 100Hz sample rate
    
    // 3. Initialize AHRS core
    ahrs.init();
    
    // 4. Initialize dependent sensor systems
    serial_manager.init();
    
    // 5. Initialize compass
    AP::compass().init();
    if (!AP::compass().read()) {
        // Handle compass initialization failure
        hal.console->printf("Warning: No compass detected\n");
    }
    
    // 6. Initialize GPS
    AP::gps().init();
    
    // 7. Set vehicle-specific configuration
    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::COPTER);
    ahrs.set_fly_forward(false);
    ahrs.set_wind_estimation_enabled(true);
    
    // 8. Initialize EKF-specific settings
    if (ahrs.get_ekf_type() == AP_AHRS::EKFType::THREE) {
        // EKF3-specific initialization
        ahrs.set_terrain_hgt_stable(true);
    }
}
```

### Error Handling During Initialization

```cpp
bool init_ahrs_with_validation() {
    // Initialize core systems
    BoardConfig.init();
    ins.init(100);
    ahrs.init();
    
    // Validate AHRS initialization
    if (!ahrs.initialised()) {
        AP_HAL::panic("AHRS failed to initialize");
        return false;
    }
    
    // Check sensor availability
    uint32_t start_time = AP_HAL::millis();
    while (!ahrs.healthy() && (AP_HAL::millis() - start_time) < 10000) {
        ahrs.update();
        hal.scheduler->delay(10);
    }
    
    if (!ahrs.healthy()) {
        hal.console->printf("ERROR: AHRS not healthy after 10 seconds\n");
        return false;
    }
    
    // Validate EKF convergence
    nav_filter_status status;
    if (ahrs.get_filter_status(status)) {
        if (!status.flags.attitude) {
            hal.console->printf("WARNING: Attitude estimation not converged\n");
        }
        if (!status.flags.vert_pos) {
            hal.console->printf("WARNING: Vertical position estimation not converged\n");
        }
    }
    
    return true;
}
```

## Data Access Methods

### Attitude Data Access

```cpp
void read_attitude_data() {
    // Euler angles in radians
    float roll_rad = ahrs.get_roll_rad();
    float pitch_rad = ahrs.get_pitch_rad();
    float yaw_rad = ahrs.get_yaw_rad();
    
    // Euler angles in degrees
    float roll_deg = ahrs.get_roll_deg();
    float pitch_deg = ahrs.get_pitch_deg();
    float yaw_deg = ahrs.get_yaw_deg();
    
    // Trigonometric values (cached for efficiency)
    float cos_roll = ahrs.cos_roll();
    float sin_roll = ahrs.sin_roll();
    float cos_pitch = ahrs.cos_pitch();
    float sin_pitch = ahrs.sin_pitch();
    float cos_yaw = ahrs.cos_yaw();
    float sin_yaw = ahrs.sin_yaw();
    
    // Rotation matrix (body to NED frame)
    const Matrix3f &rotation_matrix = ahrs.get_rotation_body_to_ned();
    
    // Quaternion representation
    Quaternion attitude_quat;
    if (ahrs.get_quaternion(attitude_quat)) {
        // Use quaternion for control algorithms
        Vector3f angular_error = attitude_quat.angular_difference(target_quat);
    }
    
    // Angular rates (gyro with drift correction)
    const Vector3f &gyro_rates = ahrs.get_gyro();
    
    // Latest gyro data (may not be consumed by EKF yet)
    Vector3f latest_gyro = ahrs.get_gyro_latest();
}
```

### Position and Navigation Data

```cpp
void read_navigation_data() {
    // Current location
    Location current_location;
    if (ahrs.get_location(current_location)) {
        // Location is valid
        int32_t lat = current_location.lat;
        int32_t lng = current_location.lng;
        int32_t alt = current_location.alt;
    }
    
    // Velocity in NED frame
    Vector3f velocity_ned;
    if (ahrs.get_velocity_NED(velocity_ned)) {
        float north_velocity = velocity_ned.x;
        float east_velocity = velocity_ned.y;
        float down_velocity = velocity_ned.z;
    }
    
    // Ground speed (2D)
    float ground_speed = ahrs.groundspeed();
    const Vector2f &ground_speed_vector = ahrs.groundspeed_vector();
    
    // Relative position from home
    Vector3f pos_ned_home;
    if (ahrs.get_relative_position_NED_home(pos_ned_home)) {
        float distance_north = pos_ned_home.x;
        float distance_east = pos_ned_home.y;
        float altitude_above_home = -pos_ned_home.z;
    }
    
    // Relative position from EKF origin
    Vector3f pos_ned_origin;
    if (ahrs.get_relative_position_NED_origin_float(pos_ned_origin)) {
        // Use for navigation calculations
    }
    
    // Height above ground level
    float height_agl;
    if (ahrs.get_hagl(height_agl)) {
        // Use for terrain following
    }
}
```

### Sensor Status and Health Monitoring

```cpp
void monitor_ahrs_health() {
    // Overall health check
    bool is_healthy = ahrs.healthy();
    
    // Initialization status
    bool is_initialized = ahrs.initialised();
    
    // Get detailed filter status
    nav_filter_status filter_status;
    if (ahrs.get_filter_status(filter_status)) {
        bool attitude_ok = filter_status.flags.attitude;
        bool horiz_vel_ok = filter_status.flags.horiz_vel;
        bool vert_vel_ok = filter_status.flags.vert_vel;
        bool horiz_pos_rel_ok = filter_status.flags.horiz_pos_rel;
        bool horiz_pos_abs_ok = filter_status.flags.horiz_pos_abs;
        bool vert_pos_ok = filter_status.flags.vert_pos;
        bool terrain_alt_ok = filter_status.flags.terrain_alt;
        bool using_gps = filter_status.flags.using_gps;
    }
    
    // Check specific capabilities
    bool has_absolute_position = ahrs.has_status(AP_AHRS::Status::ATTITUDE);
    bool has_relative_position = ahrs.has_status(AP_AHRS::Status::HORIZ_POS_REL);
    
    // Get error estimates
    float roll_pitch_error = ahrs.get_error_rp();
    float yaw_error = ahrs.get_error_yaw();
    
    // Check vibration levels
    bool high_vibration = ahrs.is_vibration_affected();
    
    // Get innovations for debugging
    Vector3f vel_innov, pos_innov, mag_innov;
    float tas_innov, yaw_innov;
    if (ahrs.get_innovations(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov)) {
        // Log innovations for analysis
    }
}
```

## Coordinate Frame Transformations

### Body-Earth Frame Conversions

```cpp
void coordinate_transformations() {
    // Transform vector from body frame to earth frame (NED)
    Vector3f body_vector(1, 0, 0);  // Forward in body frame
    Vector3f earth_vector = ahrs.body_to_earth(body_vector);
    
    // Transform vector from earth frame to body frame
    Vector3f ned_vector(1, 0, 0);   // North in earth frame
    Vector3f body_result = ahrs.earth_to_body(ned_vector);
    
    // 2D transformations (more efficient for ground plane)
    Vector2f body_2d(1, 0);         // Forward in body frame
    Vector2f earth_2d = ahrs.body_to_earth2D(body_2d);
    
    Vector2f ned_2d(1, 0);          // North in earth frame  
    Vector2f body_2d_result = ahrs.earth_to_body2D(ned_2d);
    
    // Direct rotation matrix access for custom transformations
    const Matrix3f &R_body_to_ned = ahrs.get_rotation_body_to_ned();
    
    // Transform multiple vectors efficiently
    Vector3f accelerometer_reading(0, 0, -9.81f);  // In body frame
    Vector3f accel_earth = R_body_to_ned * accelerometer_reading;
}
```

### Working with Different Reference Frames

```cpp
void reference_frame_examples() {
    // Home position reference frame
    Vector3f pos_home;
    if (ahrs.get_relative_position_NED_home(pos_home)) {
        // Position relative to takeoff/home location
        float distance_from_home = pos_home.length();
        float bearing_from_home = atan2f(pos_home.y, pos_home.x);
    }
    
    // EKF origin reference frame
    Vector3f pos_origin;
    if (ahrs.get_relative_position_NED_origin_float(pos_origin)) {
        // Position relative to EKF initialization point
        // More stable for long flights
    }
    
    // Convert between coordinate frames
    Location home_location = ahrs.get_home();
    Location ekf_origin;
    if (ahrs.get_origin(ekf_origin)) {
        // Calculate offset between frames
        Vector2f home_to_origin_offset = home_location.get_distance_NE(ekf_origin);
    }
    
    // Convert relative position to absolute location
    Vector3f relative_pos(100, 200, -50);  // 100m North, 200m East, 50m up
    Location target_location;
    if (ahrs.get_location_from_home_offset_NED(target_location, relative_pos)) {
        // target_location now contains absolute GPS coordinates
    }
}
```

## Vehicle-Specific Integration

### Multirotor Integration

```cpp
class CopterAHRSIntegration {
private:
    AP_AHRS &ahrs;
    AC_AttitudeControl_Multi *attitude_control;
    AC_PosControl *pos_control;
    
public:
    CopterAHRSIntegration(AP_AHRS &_ahrs) : ahrs(_ahrs) {
        // Configure for multirotor operations
        ahrs.set_vehicle_class(AP_AHRS::VehicleClass::COPTER);
        ahrs.set_fly_forward(false);
        ahrs.set_wind_estimation_enabled(true);
        
        // Create control objects that depend on AHRS
        attitude_control = new AC_AttitudeControl_Multi(ahrs);
        pos_control = new AC_PosControl(ahrs);
    }
    
    void fast_loop() {
        // Update AHRS first (400Hz)
        ahrs.update();
        
        // Update attitude control view
        attitude_control->update_ahrs_view();
        
        // Run attitude control
        attitude_control->rate_controller_run();
        
        // Position control uses AHRS data internally
        pos_control->update_z_controller();
    }
    
    void medium_loop() {
        // Position controller updates (50Hz)
        pos_control->update_xy_controller();
        
        // Check for position resets
        Vector2f pos_reset;
        uint32_t reset_time = ahrs.getLastPosNorthEastReset(pos_reset);
        if (reset_time > last_pos_reset_time) {
            // Handle position reset
            pos_control->shift_pos_xy_target(pos_reset.x, pos_reset.y);
            last_pos_reset_time = reset_time;
        }
    }
    
private:
    uint32_t last_pos_reset_time = 0;
};
```

### Fixed-Wing Integration

```cpp
class PlaneAHRSIntegration {
private:
    AP_AHRS &ahrs;
    
public:
    PlaneAHRSIntegration(AP_AHRS &_ahrs) : ahrs(_ahrs) {
        // Configure for fixed-wing operations
        ahrs.set_vehicle_class(AP_AHRS::VehicleClass::FIXED_WING);
        ahrs.set_fly_forward(true);
        ahrs.set_wind_estimation_enabled(true);
        
        // Enable airspeed estimation
        // Fixed-wing relies heavily on airspeed
    }
    
    void navigation_loop() {
        ahrs.update();
        
        // Get airspeed estimate
        float airspeed;
        AP_AHRS::AirspeedEstimateType airspeed_type;
        if (ahrs.airspeed_estimate(airspeed, airspeed_type)) {
            // Use airspeed for control calculations
            float dynamic_pressure = 0.5f * 1.225f * airspeed * airspeed;
        }
        
        // Get wind estimate for navigation
        Vector3f wind_estimate;
        if (ahrs.wind_estimate(wind_estimate)) {
            float headwind = ahrs.head_wind();
            float wind_alignment = ahrs.wind_alignment(ahrs.get_yaw_deg());
        }
        
        // Ground speed for navigation
        float ground_speed = ahrs.groundspeed();
        Vector2f ground_track = ahrs.groundspeed_vector();
    }
    
    void handle_dcm_fallback() {
        // Fixed-wing can fall back to DCM when EKF fails
        if (ahrs.get_ekf_type() == AP_AHRS::EKFType::DCM) {
            // Simplified navigation mode
            // Use basic attitude and heading
            ahrs.estimate_wind();  // Update wind estimate for DCM
        }
    }
};
```

### Ground Vehicle Integration

```cpp
class RoverAHRSIntegration {
private:
    AP_AHRS &ahrs;
    
public:
    RoverAHRSIntegration(AP_AHRS &_ahrs) : ahrs(_ahrs) {
        // Configure for ground vehicle operations
        ahrs.set_vehicle_class(AP_AHRS::VehicleClass::GROUND);
        ahrs.set_fly_forward(true);  // Rovers typically move forward
        ahrs.set_wind_estimation_enabled(false);  // No wind for ground vehicles
    }
    
    void navigation_update() {
        ahrs.update();
        
        // Ground vehicles primarily use 2D navigation
        Vector2f ground_velocity = ahrs.groundspeed_vector();
        float vehicle_speed = ahrs.groundspeed();
        
        // Heading for steering control
        float heading_deg = ahrs.get_yaw_deg();
        
        // Position for waypoint navigation
        Vector2f pos_ne;
        if (ahrs.get_relative_position_NE_home(pos_ne)) {
            // Use for path following
        }
        
        // Simple attitude for stability (rovers don't need full 3D attitude)
        float roll_deg = ahrs.get_roll_deg();  // For rollover detection
        float pitch_deg = ahrs.get_pitch_deg(); // For slope monitoring
    }
};
```

## Error Handling and Robustness

### Comprehensive Error Handling Patterns

```cpp
class RobustAHRSIntegration {
private:
    AP_AHRS &ahrs;
    uint32_t last_healthy_time;
    uint32_t error_count;
    bool fallback_mode;
    
public:
    void update_with_error_handling() {
        // Update AHRS
        ahrs.update();
        
        // Check system health
        if (!check_ahrs_health()) {
            handle_ahrs_degradation();
            return;
        }
        
        // Reset error tracking on successful update
        last_healthy_time = AP_HAL::millis();
        error_count = 0;
        fallback_mode = false;
        
        // Normal operation
        process_normal_flight();
    }
    
private:
    bool check_ahrs_health() {
        // Multi-level health checking
        if (!ahrs.healthy()) {
            error_count++;
            return false;
        }
        
        if (!ahrs.initialised()) {
            return false;
        }
        
        // Check specific subsystem health
        nav_filter_status status;
        if (ahrs.get_filter_status(status)) {
            // Critical: attitude must be available
            if (!status.flags.attitude) {
                return false;
            }
            
            // Warning: position may be degraded but not critical
            if (!status.flags.horiz_pos_rel) {
                hal.console->printf("WARNING: Horizontal position degraded\n");
            }
        }
        
        // Check error magnitude
        float rp_error = ahrs.get_error_rp();
        float yaw_error = ahrs.get_error_yaw();
        
        if (rp_error > radians(30) || yaw_error > radians(45)) {
            hal.console->printf("WARNING: Large attitude errors\n");
            return false;
        }
        
        // Check for excessive vibration
        if (ahrs.is_vibration_affected()) {
            hal.console->printf("WARNING: High vibration affecting estimates\n");
            // Continue but with reduced confidence
        }
        
        return true;
    }
    
    void handle_ahrs_degradation() {
        uint32_t time_since_healthy = AP_HAL::millis() - last_healthy_time;
        
        if (time_since_healthy > 5000) {  // 5 seconds
            // Enter emergency mode
            enter_emergency_mode();
        } else if (time_since_healthy > 1000) {  // 1 second
            // Enter fallback mode
            enter_fallback_mode();
        }
        
        // Attempt recovery actions
        attempt_ahrs_recovery();
    }
    
    void enter_fallback_mode() {
        if (fallback_mode) return;
        
        fallback_mode = true;
        hal.console->printf("AHRS: Entering fallback mode\n");
        
        // Use last known good attitude with reduced confidence
        // Limit vehicle operations
        // Increase logging for debugging
    }
    
    void enter_emergency_mode() {
        hal.console->printf("AHRS: EMERGENCY - Critical failure\n");
        
        // Trigger failsafe actions
        // Force vehicle to safe mode
        // Log critical data for analysis
    }
    
    void attempt_ahrs_recovery() {
        // Try EKF reset if available
        if (error_count > 10) {
            ahrs.request_yaw_reset();
            error_count = 0;
        }
        
        // Check for lane switching capability
        ahrs.check_lane_switch();
        
        // Force sensor re-initialization if needed
        if (AP_HAL::millis() - last_healthy_time > 10000) {
            // Last resort: request system restart
        }
    }
};
```

### Sensor Failure Recovery

```cpp
void handle_sensor_failures() {
    // Monitor primary sensor indices
    uint8_t primary_accel = ahrs.get_primary_accel_index();
    uint8_t primary_gyro = ahrs.get_primary_gyro_index();
    
    static uint8_t last_primary_accel = primary_accel;
    static uint8_t last_primary_gyro = primary_gyro;
    
    // Detect sensor switching
    if (primary_accel != last_primary_accel) {
        hal.console->printf("Accelerometer switched: %u -> %u\n", 
                          last_primary_accel, primary_accel);
        last_primary_accel = primary_accel;
        
        // Handle accelerometer switch
        // May need to recalibrate or adjust control gains
    }
    
    if (primary_gyro != last_primary_gyro) {
        hal.console->printf("Gyroscope switched: %u -> %u\n",
                          last_primary_gyro, primary_gyro);
        last_primary_gyro = primary_gyro;
        
        // Handle gyroscope switch
        // Reset gyro drift estimates
        ahrs.reset_gyro_drift();
    }
    
    // Check for GPS degradation
    if (!ahrs.have_inertial_nav()) {
        // GPS lost - switch to dead reckoning
        handle_gps_loss();
    }
    
    // Monitor compass health
    if (!ahrs.use_compass()) {
        // Compass failed - rely on GPS heading or other yaw sources
        handle_compass_failure();
    }
}

void handle_gps_loss() {
    // Switch to attitude-only mode
    // Use barometer for altitude
    // Dead reckon position from last known location
    hal.console->printf("GPS lost - switching to dead reckoning\n");
}

void handle_compass_failure() {
    // Check if GPS can provide heading
    // Switch to non-compass yaw source if available
    hal.console->printf("Compass failed - using alternate yaw source\n");
}
```

## Multi-Threading and Synchronization

### Thread-Safe AHRS Access

```cpp
class ThreadSafeAHRSAccess {
private:
    AP_AHRS &ahrs;
    
public:
    ThreadSafeAHRSAccess(AP_AHRS &_ahrs) : ahrs(_ahrs) {}
    
    // Thread-safe attitude reading
    bool get_attitude_safe(float &roll, float &pitch, float &yaw) {
        // Get AHRS semaphore to ensure atomic access
        if (!ahrs.get_semaphore().take_nonblocking()) {
            return false;  // AHRS busy, try again later
        }
        
        // Read attitude atomically
        roll = ahrs.get_roll_rad();
        pitch = ahrs.get_pitch_rad();
        yaw = ahrs.get_yaw_rad();
        
        // Release semaphore
        ahrs.get_semaphore().give();
        return true;
    }
    
    // Thread-safe position reading
    bool get_position_safe(Location &location) {
        // Use blocking semaphore for critical operations
        ahrs.get_semaphore().take_blocking();
        
        bool success = ahrs.get_location(location);
        
        ahrs.get_semaphore().give();
        return success;
    }
    
    // Safe velocity access from background thread
    void background_navigation_task() {
        while (true) {
            Vector3f velocity_ned;
            
            // Try to get velocity with timeout
            if (ahrs.get_semaphore().take(100)) {  // 100ms timeout
                if (ahrs.get_velocity_NED(velocity_ned)) {
                    // Process velocity data
                    process_velocity_data(velocity_ned);
                }
                ahrs.get_semaphore().give();
            } else {
                // Timeout - AHRS might be stuck
                hal.console->printf("WARNING: AHRS semaphore timeout\n");
            }
            
            // Background task delay
            hal.scheduler->delay(50);  // 20Hz update rate
        }
    }
    
private:
    void process_velocity_data(const Vector3f &velocity) {
        // Process velocity in background thread
        // e.g., update navigation filters, log data, etc.
    }
};
```

### Main Loop Integration Pattern

```cpp
class MainLoopAHRSIntegration {
private:
    AP_AHRS &ahrs;
    uint32_t last_ahrs_update;
    
public:
    void fast_loop_400hz() {
        // AHRS update is highest priority in fast loop
        uint32_t start_time = AP_HAL::micros();
        
        ahrs.update();
        
        uint32_t ahrs_update_time = AP_HAL::micros() - start_time;
        if (ahrs_update_time > 2500) {  // 2.5ms limit for 400Hz
            hal.console->printf("WARNING: AHRS update took %luus\n", 
                              (unsigned long)ahrs_update_time);
        }
        
        last_ahrs_update = AP_HAL::millis();
        
        // Update systems that need fresh AHRS data
        update_attitude_control();
        update_motor_outputs();
    }
    
    void medium_loop_50hz() {
        // Ensure AHRS is being updated
        if (AP_HAL::millis() - last_ahrs_update > 100) {
            hal.console->printf("ERROR: AHRS not updated in 100ms\n");
        }
        
        // Update systems that use AHRS at medium rate
        update_position_control();
        update_navigation();
    }
    
    void slow_loop_10hz() {
        // Health monitoring and diagnostics
        monitor_ahrs_performance();
        log_ahrs_data();
    }
    
private:
    void update_attitude_control() {
        // Attitude control needs fresh AHRS data every loop
        // This runs immediately after AHRS update
    }
    
    void update_position_control() {
        // Position control can run at lower rate
        // but still needs consistent AHRS data
    }
    
    void monitor_ahrs_performance() {
        // Check for performance issues
        // Monitor innovations, health flags, etc.
    }
};
```

## Advanced Usage Patterns

### AHRS View System

The AP_AHRS_View class provides transformed attitude data for different reference frames:

```cpp
void use_ahrs_view_system() {
    // Create a view with 90-degree pitch offset (e.g., for downward camera)
    AP_AHRS_View *camera_view = ahrs.create_view(ROTATION_PITCH_90, 0);
    
    if (camera_view != nullptr) {
        // Update view (typically done in main loop)
        camera_view->update();
        
        // Get attitude in camera reference frame
        float camera_roll = camera_view->get_roll_rad();
        float camera_pitch = camera_view->get_pitch_rad();
        float camera_yaw = camera_view->get_yaw_rad();
        
        // Get rotation matrix for camera frame
        const Matrix3f &camera_rotation = camera_view->get_rotation_body_to_ned();
        
        // Transform vectors to camera frame
        Vector3f body_vector(1, 0, 0);
        Vector3f camera_vector = body_vector;
        camera_view->rotate(camera_vector);
        
        // Use view for gimbal control, camera stabilization, etc.
        
        // Clean up when done
        delete camera_view;
    }
}
```

### Secondary Attitude Solutions

```cpp
void use_secondary_solutions() {
    // Get secondary attitude estimate (if available)
    Vector3f secondary_attitude;
    if (ahrs.get_secondary_attitude(secondary_attitude)) {
        float secondary_roll = secondary_attitude.x;
        float secondary_pitch = secondary_attitude.y;
        float secondary_yaw = secondary_attitude.z;
        
        // Compare with primary attitude for consistency checking
        float roll_diff = ahrs.get_roll_rad() - secondary_roll;
        if (fabsf(roll_diff) > radians(10)) {
            hal.console->printf("WARNING: Large attitude difference between estimators\n");
        }
    }
    
    // Get secondary quaternion
    Quaternion secondary_quat;
    if (ahrs.get_secondary_quaternion(secondary_quat)) {
        // Use for advanced control algorithms
    }
    
    // Get secondary position
    Location secondary_pos;
    if (ahrs.get_secondary_position(secondary_pos)) {
        // Compare positions for integrity monitoring
        Location primary_pos;
        if (ahrs.get_location(primary_pos)) {
            float position_diff = primary_pos.get_distance(secondary_pos);
            if (position_diff > 10.0f) {  // 10 meter threshold
                hal.console->printf("WARNING: Large position difference: %.1fm\n", 
                                  position_diff);
            }
        }
    }
}
```

### External Navigation Integration

```cpp
void integrate_external_navigation() {
    // Example: Motion capture system integration
    Vector3f mocap_position(10.5f, 5.2f, -2.1f);  // NED frame
    Quaternion mocap_attitude;
    mocap_attitude.from_euler(0.1f, -0.05f, 1.57f);  // Roll, pitch, yaw
    
    float position_error = 0.05f;  // 5cm accuracy
    float attitude_error = radians(2.0f);  // 2 degree accuracy
    uint32_t timestamp = AP_HAL::millis();
    uint16_t delay_ms = 20;  // 20ms processing delay
    uint32_t reset_time = 0;  // No reset
    
    // Write external navigation data to AHRS
    ahrs.writeExtNavData(mocap_position, mocap_attitude, 
                        position_error, attitude_error,
                        timestamp, delay_ms, reset_time);
    
    // Example: Visual odometry integration
    Vector3f vo_velocity(2.1f, -0.5f, 0.1f);  // m/s in NED
    float velocity_error = 0.1f;  // 10cm/s accuracy
    
    ahrs.writeExtNavVelData(vo_velocity, velocity_error, timestamp, delay_ms);
    
    // Check if external navigation is being used
    if (ahrs.using_extnav_for_yaw()) {
        hal.console->printf("Using external navigation for yaw\n");
    }
}
```

## Performance Considerations

### Optimized Data Access Patterns

```cpp
class OptimizedAHRSAccess {
private:
    AP_AHRS &ahrs;
    
    // Cache frequently accessed data
    struct CachedData {
        Matrix3f rotation_matrix;
        Vector3f gyro_rates;
        float roll, pitch, yaw;
        uint32_t last_update_time;
    } cache;
    
public:
    void efficient_data_access() {
        // Update cache if AHRS data is fresh
        uint32_t current_time = AP_HAL::millis();
        if (current_time != cache.last_update_time) {
            // Cache most commonly used data in one access
            cache.rotation_matrix = ahrs.get_rotation_body_to_ned();
            cache.gyro_rates = ahrs.get_gyro();
            cache.roll = ahrs.get_roll_rad();
            cache.pitch = ahrs.get_pitch_rad();
            cache.yaw = ahrs.get_yaw_rad();
            cache.last_update_time = current_time;
        }
        
        // Use cached data for multiple calculations
        Vector3f forward_vector = cache.rotation_matrix.colx();
        Vector3f right_vector = cache.rotation_matrix.coly();
        Vector3f down_vector = cache.rotation_matrix.colz();
        
        // Efficient trigonometric access (pre-calculated)
        float cos_roll = ahrs.cos_roll();
        float sin_roll = ahrs.sin_roll();
        float cos_pitch = ahrs.cos_pitch();
        float sin_pitch = ahrs.sin_pitch();
    }
    
    void batch_data_access() {
        // When multiple systems need AHRS data, batch the access
        struct AHRSSnapshot {
            Matrix3f rotation;
            Vector3f gyro;
            Vector3f velocity;
            Location position;
            bool velocity_valid;
            bool position_valid;
        } snapshot;
        
        // Take semaphore once for batch access
        ahrs.get_semaphore().take_blocking();
        
        snapshot.rotation = ahrs.get_rotation_body_to_ned();
        snapshot.gyro = ahrs.get_gyro();
        snapshot.velocity_valid = ahrs.get_velocity_NED(snapshot.velocity);
        snapshot.position_valid = ahrs.get_location(snapshot.position);
        
        ahrs.get_semaphore().give();
        
        // Distribute data to multiple systems
        attitude_control.update_ahrs_data(snapshot.rotation, snapshot.gyro);
        if (snapshot.velocity_valid) {
            position_control.update_velocity_data(snapshot.velocity);
        }
        if (snapshot.position_valid) {
            navigation_system.update_position_data(snapshot.position);
        }
    }
};
```

### Memory and CPU Optimization

```cpp
void optimize_ahrs_performance() {
    // Configure EKF for performance vs accuracy tradeoff
    if (ahrs.get_ekf_type() == AP_AHRS::EKFType::THREE) {
        // EKF3 performance tuning
        // Reduce prediction rate for less CPU usage
        // Adjust innovation gate sizes for faster convergence
    }
    
    // Monitor CPU usage
    uint32_t start_time = AP_HAL::micros();
    ahrs.update();
    uint32_t update_time = AP_HAL::micros() - start_time;
    
    // Log performance metrics
    static uint32_t max_update_time = 0;
    if (update_time > max_update_time) {
        max_update_time = update_time;
        hal.console->printf("AHRS max update time: %luus\n", 
                          (unsigned long)max_update_time);
    }
    
    // Adaptive performance management
    if (update_time > 5000) {  // 5ms is too long for 400Hz
        // Reduce AHRS update rate or disable non-critical features
        hal.console->printf("WARNING: AHRS performance degraded\n");
    }
}
```

## Integration with Control Systems

### Attitude Control Integration

```cpp
class AttitudeControlIntegration {
private:
    AP_AHRS &ahrs;
    AC_AttitudeControl_Multi *attitude_control;
    
public:
    AttitudeControlIntegration(AP_AHRS &_ahrs) : ahrs(_ahrs) {
        // Create attitude control with AHRS reference
        attitude_control = new AC_AttitudeControl_Multi(ahrs);
        
        // Configure attitude control parameters
        attitude_control->parameter_sanity_check();
    }
    
    void run_attitude_control() {
        // Update AHRS first
        ahrs.update();
        
        // Update attitude control's AHRS view
        attitude_control->update_ahrs_view();
        
        // Set attitude targets (example: level flight)
        attitude_control->input_euler_angle_roll_pitch_yaw(0, 0, ahrs.get_yaw_rad(), true);
        
        // Run attitude controller
        attitude_control->rate_controller_run();
        
        // Handle AHRS resets that affect attitude control
        handle_attitude_resets();
    }
    
private:
    void handle_attitude_resets() {
        // Check for yaw resets
        float yaw_reset_angle;
        uint32_t yaw_reset_time = ahrs.getLastYawResetAngle(yaw_reset_angle);
        
        static uint32_t last_yaw_reset_time = 0;
        if (yaw_reset_time != last_yaw_reset_time) {
            // Yaw was reset - update attitude control
            attitude_control->shift_ef_yaw_target(yaw_reset_angle);
            last_yaw_reset_time = yaw_reset_time;
            
            hal.console->printf("Yaw reset: %.1f degrees\n", degrees(yaw_reset_angle));
        }
    }
};
```

### Position Control Integration

```cpp
class PositionControlIntegration {
private:
    AP_AHRS &ahrs;
    AC_PosControl *pos_control;
    uint32_t last_pos_reset_time = 0;
    uint32_t last_vel_reset_time = 0;
    
public:
    PositionControlIntegration(AP_AHRS &_ahrs) : ahrs(_ahrs) {
        pos_control = new AC_PosControl(ahrs);
    }
    
    void run_position_control() {
        // Update AHRS
        ahrs.update();
        
        // Handle position resets before control updates
        handle_position_resets();
        
        // Update position controller
        pos_control->update_z_controller();
        pos_control->update_xy_controller();
        
        // Example: hold current position
        Vector3f curr_pos;
        if (ahrs.get_relative_position_NED_origin_float(curr_pos)) {
            pos_control->input_pos_xyz(curr_pos, 0, 0);
        }
    }
    
private:
    void handle_position_resets() {
        // Handle horizontal position resets
        Vector2f pos_reset;
        uint32_t pos_reset_time = ahrs.getLastPosNorthEastReset(pos_reset);
        
        if (pos_reset_time != last_pos_reset_time) {
            pos_control->shift_pos_xy_target(pos_reset.x, pos_reset.y);
            last_pos_reset_time = pos_reset_time;
            
            hal.console->printf("Position reset: N=%.2f E=%.2f\n", 
                              pos_reset.x, pos_reset.y);
        }
        
        // Handle velocity resets
        Vector2f vel_reset;
        uint32_t vel_reset_time = ahrs.getLastVelNorthEastReset(vel_reset);
        
        if (vel_reset_time != last_vel_reset_time) {
            pos_control->shift_vel_xy_target(vel_reset.x, vel_reset.y);
            last_vel_reset_time = vel_reset_time;
            
            hal.console->printf("Velocity reset: N=%.2f E=%.2f\n",
                              vel_reset.x, vel_reset.y);
        }
        
        // Handle altitude resets
        float alt_reset;
        uint32_t alt_reset_time = ahrs.getLastPosDownReset(alt_reset);
        
        static uint32_t last_alt_reset_time = 0;
        if (alt_reset_time != last_alt_reset_time) {
            pos_control->shift_pos_z_target(-alt_reset);
            last_alt_reset_time = alt_reset_time;
            
            hal.console->printf("Altitude reset: %.2f\n", alt_reset);
        }
    }
};
```

### Navigation System Integration

```cpp
class NavigationIntegration {
private:
    AP_AHRS &ahrs;
    AC_WPNav *wp_nav;
    
public:
    NavigationIntegration(AP_AHRS &_ahrs) : ahrs(_ahrs) {
        wp_nav = new AC_WPNav(ahrs);
    }
    
    void run_waypoint_navigation() {
        // Update AHRS and waypoint navigation
        ahrs.update();
        wp_nav->update_wpnav();
        
        // Example: navigate to waypoint
        Location target_waypoint;
        target_waypoint.lat = -35123456;  // Latitude in 1e7 degrees
        target_waypoint.lng = 149123456;  // Longitude in 1e7 degrees  
        target_waypoint.alt = 10000;      // 100m altitude in cm
        
        // Set waypoint destination
        if (!wp_nav->set_wp_destination(target_waypoint)) {
            hal.console->printf("Failed to set waypoint destination\n");
            return;
        }
        
        // Check navigation status
        if (wp_nav->reached_wp_destination()) {
            hal.console->printf("Waypoint reached\n");
            // Set next waypoint or complete mission
        }
        
        // Get navigation commands
        Vector3f nav_vel = wp_nav->get_vel_target();
        Vector3f nav_accel = wp_nav->get_accel_target();
        
        // Use navigation commands for position control
        pos_control->input_vel_accel_xy(nav_vel.xy(), nav_accel.xy());
    }
    
    void monitor_navigation_performance() {
        // Get cross-track error
        float cross_track_error = wp_nav->crosstrack_error();
        
        // Get bearing to target
        float bearing = wp_nav->get_wp_bearing();
        
        // Get distance to target
        float distance = wp_nav->get_wp_distance();
        
        // Monitor navigation health
        if (cross_track_error > 5.0f) {  // 5 meter threshold
            hal.console->printf("WARNING: Large cross-track error: %.1fm\n", 
                              cross_track_error);
        }
    }
};
```

## Best Practices Summary

### Initialization Best Practices

1. **Initialize in correct order**: BoardConfig → INS → AHRS → dependent sensors
2. **Validate initialization**: Check `ahrs.initialised()` and `ahrs.healthy()`
3. **Set vehicle-specific parameters**: Vehicle class, flight characteristics, sensor usage
4. **Handle initialization failures**: Implement retry logic and fallback modes

### Update Loop Best Practices

1. **Call `ahrs.update()` at highest priority**: Typically in fast loop (400Hz)
2. **Monitor update timing**: Keep AHRS update under timing budgets
3. **Handle resets immediately**: Process position/attitude resets before control updates
4. **Use semaphores for thread safety**: Protect multi-threaded access

### Data Access Best Practices

1. **Cache frequently used data**: Avoid repeated calculations of trigonometric values
2. **Batch data access**: Take semaphore once for multiple related reads
3. **Validate data before use**: Check return values and health flags
4. **Use appropriate coordinate frames**: Understand NED, body, and vehicle frames

### Error Handling Best Practices

1. **Implement multi-level monitoring**: Health checks, error estimates, innovation monitoring
2. **Provide graceful degradation**: Fallback modes when sensors fail
3. **Log diagnostic information**: Capture data for post-flight analysis
4. **Test failure scenarios**: Validate behavior under sensor failures

### Performance Best Practices

1. **Optimize data access patterns**: Minimize semaphore acquisition overhead
2. **Monitor CPU usage**: Track AHRS update timing and performance
3. **Configure appropriately**: Balance accuracy vs performance based on application
4. **Use views efficiently**: Create views only when needed, manage lifecycle properly

This comprehensive guide provides the foundation for successful AP_AHRS integration across diverse vehicle applications. The examples demonstrate real-world usage patterns while emphasizing safety, robustness, and performance optimization essential for autonomous vehicle operations.

---

**References:**
- Source: `libraries/AP_AHRS/AP_AHRS.h` - Core AHRS interface definitions
- Source: `libraries/AP_AHRS/AP_AHRS.cpp` - Main AHRS implementation
- Source: `libraries/AP_AHRS/AP_AHRS_View.h` - AHRS view system interface
- Source: `libraries/AP_AHRS/AP_AHRS_View.cpp` - AHRS view implementation
- Source: `libraries/AP_AHRS/examples/AHRS_Test/AHRS_Test.cpp` - Reference integration example
- Source: `ArduCopter/Copter.h` - Production vehicle integration patterns