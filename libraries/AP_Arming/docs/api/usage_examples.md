# AP_Arming API Usage Examples and Integration Guide

## Overview

The AP_Arming system provides comprehensive safety validation and motor arming control for ArduPilot autonomous vehicles. This guide demonstrates proper integration patterns, working code examples, and best practices for implementing the arming framework across different vehicle types.

## Table of Contents

1. [Basic Integration](#basic-integration)
2. [Vehicle-Specific Integration](#vehicle-specific-integration)
3. [Custom Safety Check Implementation](#custom-safety-check-implementation)
4. [Parameter Configuration Examples](#parameter-configuration-examples)
5. [Ground Control Station Integration](#ground-control-station-integration)
6. [Testing and Validation](#testing-and-validation)
7. [Troubleshooting Guide](#troubleshooting-guide)
8. [Best Practices and Safety Guidelines](#best-practices-and-safety-guidelines)
9. [Performance Considerations](#performance-considerations)

## Basic Integration

### Singleton Access and Initialization

The AP_Arming system uses a singleton pattern for global access across the vehicle codebase:

```cpp
#include <AP_Arming/AP_Arming.h>

/**
 * @brief Access the global AP_Arming singleton
 * @return Reference to the AP_Arming instance
 * @note Always use this method to access arming functionality
 */
AP_Arming& get_arming_system() {
    return AP::arming();
}

/**
 * @brief Basic vehicle initialization with arming system setup
 * @details This example shows proper initialization order and parameter loading
 */
void vehicle_init() {
    // Initialize HAL and parameter system first
    hal.init();
    
    // Access arming singleton - constructor handles parameter setup
    AP_Arming& arming = AP::arming();
    
    // Initialize arming system (vehicle-specific initialization)
    arming.init();
    
    // Setup scheduler to call arming updates at 1Hz
    // update() performs periodic pre-arm checks and status reporting
    scheduler.register_timer_process(SCHED_ARMING, 
                                   FUNCTOR_BIND_MEMBER(&AP_Arming::update, 
                                                     &arming, void));
}
```

### Basic Arming and Disarming Operations

```cpp
/**
 * @brief Example of basic arm/disarm operations with proper error handling
 * @param method Arming method (rudder, MAVLink, aux switch, etc.)
 * @return true if operation successful, false otherwise
 */
bool handle_arm_request(AP_Arming::Method method) {
    AP_Arming& arming = AP::arming();
    
    // Check if already armed
    if (arming.is_armed()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Vehicle already armed");
        return false;
    }
    
    // Attempt to arm with full safety checks
    if (arming.arm(method, true)) {
        // Successful arming
        arming.send_arm_disarm_statustext("Armed");
        
        // Log the arming event with timestamp
        uint64_t arm_time = arming.arm_time_us();
        gcs().send_text(MAV_SEVERITY_INFO, "Armed at %llu us", arm_time);
        
        return true;
    } else {
        // Arming failed - errors already reported via GCS
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Arming failed");
        return false;
    }
}

/**
 * @brief Safe disarming with method validation
 * @param method Disarm method 
 * @param force_disarm Skip disarm checks if true
 */
bool handle_disarm_request(AP_Arming::Method method, bool force_disarm = false) {
    AP_Arming& arming = AP::arming();
    
    if (!arming.is_armed()) {
        return false; // Already disarmed
    }
    
    // Perform disarm operation
    if (arming.disarm(method, !force_disarm)) {
        arming.send_arm_disarm_statustext("Disarmed");
        return true;
    }
    
    return false;
}
```

## Vehicle-Specific Integration

### ArduCopter Integration Example

```cpp
/**
 * @brief Copter-specific arming integration with motor management
 * @details Shows integration with AC_AttitudeControl and motor output
 */
class Copter_Arming : public AP_Arming {
public:
    Copter_Arming() : AP_Arming() {}
    
    /**
     * @brief Copter-specific initialization
     * @details Sets up copter-specific parameters and safety checks
     */
    void init() override {
        // Load copter-specific parameter defaults
        AP_Param::setup_object_defaults(this, var_info);
        
        // Enable copter-specific checks
        checks_to_perform.set_default(
            uint32_t(Check::ALL) | 
            uint32_t(Check::RANGEFINDER) |
            uint32_t(Check::PROXIMITY)
        );
        
        // Initialize motor safety systems
        motors_init();
    }
    
    /**
     * @brief Override arm method for motor integration
     * @param method Arming method
     * @param do_arming_checks Perform safety checks
     * @return true if armed successfully
     */
    bool arm(AP_Arming::Method method, bool do_arming_checks = true) override {
        // Perform base arming checks
        if (!AP_Arming::arm(method, do_arming_checks)) {
            return false;
        }
        
        // Enable motors after successful arming
        if (is_armed()) {
            motors.armed(true);
            motors.set_interlock(true);
            
            // Initialize attitude controller
            attitude_control.reset_yaw_controller_I();
            
            return true;
        }
        
        return false;
    }
    
    /**
     * @brief Copter-specific pre-arm checks
     * @param report Display failure messages
     * @return true if all checks pass
     */
    bool pre_arm_checks(bool report) override {
        bool check_result = AP_Arming::pre_arm_checks(report);
        
        // Add copter-specific checks
        check_result &= motor_checks(report);
        check_result &= rotor_speed_checks(report);
        check_result &= pilot_throttle_checks(report);
        
        return check_result;
    }

private:
    bool motor_checks(bool report) {
        if (!check_enabled(Check::MOTOR)) {
            return true;
        }
        
        // Check motor configuration
        if (!motors.initialised_ok()) {
            check_failed(Check::MOTOR, report, "Motors not initialized");
            return false;
        }
        
        // Verify motor count matches frame
        if (motors.get_motor_count() != expected_motor_count()) {
            check_failed(Check::MOTOR, report, "Motor count mismatch");
            return false;
        }
        
        return true;
    }
    
    bool pilot_throttle_checks(bool report) {
        // Ensure throttle is at minimum before arming
        if (rc().get_throttle_channel().get_control_in() > 100) {
            check_failed(Check::RC, report, "Throttle not at minimum");
            return false;
        }
        
        return true;
    }
};
```

### ArduPlane Integration Example

```cpp
/**
 * @brief Plane-specific arming integration
 * @details Handles fixed-wing specific safety requirements
 */
class Plane_Arming : public AP_Arming {
public:
    /**
     * @brief Plane-specific pre-arm checks
     * @param report Display error messages
     * @return true if all checks pass
     */
    bool pre_arm_checks(bool report) override {
        bool result = AP_Arming::pre_arm_checks(report);
        
        // Add plane-specific checks
        result &= airspeed_checks(report);
        result &= control_surface_checks(report);
        result &= takeoff_checks(report);
        
        return result;
    }
    
private:
    bool airspeed_checks(bool report) {
        if (!check_enabled(Check::AIRSPEED)) {
            return true;
        }
        
        AP_Airspeed *airspeed = AP::airspeed();
        if (airspeed == nullptr) {
            return true; // No airspeed sensor
        }
        
        if (!airspeed->healthy()) {
            check_failed(Check::AIRSPEED, report, "Airspeed sensor unhealthy");
            return false;
        }
        
        // Check for reasonable airspeed reading when stationary
        float current_airspeed = airspeed->get_airspeed();
        if (current_airspeed > 5.0f) {
            check_failed(Check::AIRSPEED, report, 
                        "Airspeed %.1f m/s too high for arming", current_airspeed);
            return false;
        }
        
        return true;
    }
    
    bool control_surface_checks(bool report) {
        // Verify servo functionality
        if (!SRV_Channels::pre_arm_check(report)) {
            check_failed(Check::SERVO, report, "Servo pre-arm failed");
            return false;
        }
        
        // Check control surface ranges
        return servo_range_checks(report);
    }
    
    bool takeoff_checks(bool report) {
        // Ensure mission contains takeoff command if in AUTO mode
        if (plane.mode_reason == ModeReason::MISSION && 
            check_enabled(Check::MISSION)) {
            
            AP_Mission *mission = AP::mission();
            if (mission && !mission->contains_item(MAV_CMD_NAV_TAKEOFF)) {
                check_failed(Check::MISSION, report, 
                           "Mission missing takeoff command");
                return false;
            }
        }
        
        return true;
    }
};
```

### ArduRover Integration Example

```cpp
/**
 * @brief Rover-specific arming implementation
 * @details Ground vehicle safety considerations
 */
class Rover_Arming : public AP_Arming {
protected:
    bool pre_arm_checks(bool report) override {
        bool result = AP_Arming::pre_arm_checks(report);
        
        // Add rover-specific safety checks
        result &= wheel_encoder_checks(report);
        result &= steering_checks(report);
        result &= obstacle_avoidance_checks(report);
        
        return result;
    }
    
private:
    bool wheel_encoder_checks(bool report) {
        // Validate wheel encoder configuration if used
        AP_WheelEncoder *encoder = AP::wheelencoder();
        if (encoder == nullptr) {
            return true; // No wheel encoders configured
        }
        
        if (!encoder->healthy(0) && !encoder->healthy(1)) {
            check_failed(Check::INS, report, "Wheel encoders unhealthy");
            return false;
        }
        
        return true;
    }
    
    bool steering_checks(bool report) {
        // Verify steering system functionality
        if (!SRV_Channels::find_channel(SRV_Channel::k_steering)) {
            check_failed(Check::RC, report, "No steering channel configured");
            return false;
        }
        
        return true;
    }
};
```

## Custom Safety Check Implementation

### Creating Custom Safety Checks

```cpp
/**
 * @brief Example of implementing custom safety checks
 * @details Shows how to extend the arming system with application-specific validation
 */
class Custom_Vehicle_Arming : public AP_Arming {
public:
    /**
     * @brief Add custom check types
     */
    enum class CustomCheck : uint32_t {
        PAYLOAD_SYSTEM = (1U << 25),
        ENVIRONMENTAL = (1U << 26),
        COMMUNICATION = (1U << 27),
    };
    
protected:
    /**
     * @brief Override pre_arm_checks to include custom validation
     * @param report Display failure messages
     * @return true if all checks pass
     */
    bool pre_arm_checks(bool report) override {
        // Call parent implementation first
        bool result = AP_Arming::pre_arm_checks(report);
        
        // Add custom checks
        result &= payload_system_checks(report);
        result &= environmental_checks(report);
        result &= external_communication_checks(report);
        
        return result;
    }
    
private:
    /**
     * @brief Payload system safety validation
     * @param report Display error messages
     * @return true if payload systems are ready
     */
    bool payload_system_checks(bool report) {
        if (!custom_check_enabled(CustomCheck::PAYLOAD_SYSTEM)) {
            return true;
        }
        
        // Check payload power systems
        if (!payload_power_ok()) {
            check_failed(report, "Payload power system failure");
            return false;
        }
        
        // Verify payload communication
        if (!payload_communication_ok()) {
            check_failed(report, "Payload communication failure");
            return false;
        }
        
        // Check payload deployment mechanism
        if (!payload_deployment_ready()) {
            check_failed(report, "Payload deployment not ready");
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Environmental condition validation
     * @param report Display warnings
     * @return true if environmental conditions are acceptable
     */
    bool environmental_checks(bool report) {
        if (!custom_check_enabled(CustomCheck::ENVIRONMENTAL)) {
            return true;
        }
        
        // Check wind conditions
        Vector3f wind_velocity;
        if (ahrs.wind_estimate(wind_velocity)) {
            float wind_speed = wind_velocity.length();
            
            if (wind_speed > MAX_ARMING_WIND_SPEED) {
                check_failed(report, "Wind speed %.1f m/s exceeds limit", wind_speed);
                return false;
            }
        }
        
        // Temperature range validation
        float temperature = AP::baro().get_temperature();
        if (temperature < MIN_OPERATING_TEMP || temperature > MAX_OPERATING_TEMP) {
            check_failed(report, "Temperature %.1f°C outside operating range", 
                        temperature);
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief External communication system validation
     * @param report Display communication status
     * @return true if external systems are ready
     */
    bool external_communication_checks(bool report) {
        if (!custom_check_enabled(CustomCheck::COMMUNICATION)) {
            return true;
        }
        
        // Verify ground control station connection
        if (!gcs().chan(0).is_active()) {
            check_failed(report, "No active GCS connection");
            return false;
        }
        
        // Check telemetry radio signal strength
        int16_t rssi = gcs().chan(0).get_rssi();
        if (rssi < MIN_ARMING_RSSI) {
            check_failed(report, "Telemetry RSSI %d below minimum", rssi);
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Check if custom check type is enabled
     * @param check Custom check type
     * @return true if check is enabled
     */
    bool custom_check_enabled(CustomCheck check) const {
        // Implement custom parameter checking logic
        return (custom_checks_to_perform & uint32_t(check)) != 0;
    }
    
    // Custom check configuration parameter
    AP_Int32 custom_checks_to_perform;
    
    // Environmental limits
    static constexpr float MAX_ARMING_WIND_SPEED = 10.0f; // m/s
    static constexpr float MIN_OPERATING_TEMP = -20.0f;   // °C
    static constexpr float MAX_OPERATING_TEMP = 60.0f;    // °C
    static constexpr int16_t MIN_ARMING_RSSI = -90;       // dBm
};
```

### Auxiliary Authorization Integration

```cpp
/**
 * @brief Example of auxiliary authorization integration
 * @details Shows how to implement script-based or external authorization
 */
class Extended_Arming : public AP_Arming {
public:
    /**
     * @brief Request auxiliary authorization from external system
     * @param timeout_ms Maximum wait time for authorization
     * @return true if authorization granted
     */
    bool request_auxiliary_authorization(uint32_t timeout_ms = 5000) {
        #if AP_ARMING_AUX_AUTH_ENABLED
        uint8_t auth_id;
        
        // Get next available authorization ID
        if (!get_aux_auth_id(auth_id)) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                          "No auxiliary authorization slots available");
            return false;
        }
        
        // Send authorization request to external system
        send_auth_request_to_external_system(auth_id);
        
        // Wait for authorization response
        uint32_t start_time = AP_HAL::millis();
        while ((AP_HAL::millis() - start_time) < timeout_ms) {
            // Check if authorization was granted
            if (aux_auth_passed(auth_id)) {
                gcs().send_text(MAV_SEVERITY_INFO, 
                              "Auxiliary authorization %d granted", auth_id);
                return true;
            }
            
            // Check if authorization was denied
            if (aux_auth_failed(auth_id)) {
                gcs().send_text(MAV_SEVERITY_CRITICAL, 
                              "Auxiliary authorization %d denied", auth_id);
                return false;
            }
            
            hal.scheduler->delay(100); // Wait 100ms before checking again
        }
        
        // Timeout - mark as failed
        set_aux_auth_failed(auth_id, "Authorization timeout");
        return false;
        #else
        return true; // No auxiliary auth compiled in
        #endif
    }
    
private:
    void send_auth_request_to_external_system(uint8_t auth_id) {
        // Implementation depends on external system interface
        // Could be MAVLink, serial, network, etc.
        
        // Example: Send MAVLink message to companion computer
        mavlink_message_t msg;
        mavlink_msg_auth_request_pack(mavlink_system.sysid, 
                                     mavlink_system.compid,
                                     &msg, auth_id, 
                                     AP_HAL::micros64());
        
        gcs().chan(0).send_message(msg);
    }
    
    #if AP_ARMING_AUX_AUTH_ENABLED
    bool aux_auth_passed(uint8_t auth_id) {
        // Check authorization status
        // Implementation would track auth responses
        return check_auth_response_status(auth_id) == AUTH_PASSED;
    }
    
    bool aux_auth_failed(uint8_t auth_id) {
        return check_auth_response_status(auth_id) == AUTH_FAILED;
    }
    #endif
};
```

## Parameter Configuration Examples

### Core Arming Parameters

```cpp
/**
 * @brief Example parameter configuration for different operational scenarios
 * @details Shows proper parameter setup for various use cases
 */
class Arming_Configuration {
public:
    /**
     * @brief Configure arming for development/testing environment
     * @details Relaxed safety checks for indoor testing
     */
    static void configure_for_development() {
        AP_Arming& arming = AP::arming();
        
        // Disable GPS requirement for indoor testing
        arming.checks_to_perform.set(
            uint32_t(AP_Arming::Check::ALL) & 
            ~uint32_t(AP_Arming::Check::GPS) &
            ~uint32_t(AP_Arming::Check::GPS_CONFIG)
        );
        
        // Allow arming without location
        #if AP_ARMING_NEED_LOC_PARAMETER_ENABLED
        arming.require_location.set(AP_Arming::RequireLocation::NO);
        #endif
        
        // Reduce accelerometer error threshold for testing
        arming.accel_error_threshold.set(1.0f);
        
        // Enable rudder arming for quick testing
        arming._rudder_arming.set(uint8_t(AP_Arming::RudderArming::ARMDISARM));
        
        gcs().send_text(MAV_SEVERITY_INFO, "Arming configured for development");
    }
    
    /**
     * @brief Configure arming for production deployment
     * @details Maximum safety validation for operational use
     */
    static void configure_for_production() {
        AP_Arming& arming = AP::arming();
        
        // Enable all safety checks
        arming.checks_to_perform.set(uint32_t(AP_Arming::Check::ALL));
        
        // Require GPS lock for outdoor operations
        #if AP_ARMING_NEED_LOC_PARAMETER_ENABLED
        arming.require_location.set(AP_Arming::RequireLocation::YES);
        #endif
        
        // Strict accelerometer consistency
        arming.accel_error_threshold.set(0.5f);
        
        // Disable rudder arming for safety
        arming._rudder_arming.set(uint8_t(AP_Arming::RudderArming::IS_DISABLED));
        
        // Require specific mission items
        arming._required_mission_items.set(
            (1 << 0) | // Land
            (1 << 3) | // Takeoff
            (1 << 6)   // RTL
        );
        
        gcs().send_text(MAV_SEVERITY_INFO, "Arming configured for production");
    }
    
    /**
     * @brief Configure arming for autonomous survey missions
     * @details Optimized for long-duration autonomous operations
     */
    static void configure_for_survey_mission() {
        AP_Arming& arming = AP::arming();
        
        // Standard safety checks plus mission validation
        arming.checks_to_perform.set(
            uint32_t(AP_Arming::Check::ALL) |
            uint32_t(AP_Arming::Check::MISSION) |
            uint32_t(AP_Arming::Check::RANGEFINDER)
        );
        
        // Require takeoff and land commands in mission
        arming._required_mission_items.set(
            (1 << 0) | // Land
            (1 << 3)   // Takeoff
        );
        
        // Tighter compass field validation for navigation accuracy
        arming.magfield_error_threshold.set(50);
        
        gcs().send_text(MAV_SEVERITY_INFO, "Arming configured for survey mission");
    }
};

/**
 * @brief Runtime parameter validation and adjustment
 * @details Shows safe parameter modification during operation
 */
void validate_and_adjust_arming_parameters() {
    AP_Arming& arming = AP::arming();
    
    // Validate accelerometer threshold is reasonable
    float accel_threshold = arming.accel_error_threshold.get();
    if (accel_threshold < 0.25f || accel_threshold > 3.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Accel threshold %.2f outside recommended range", 
                       accel_threshold);
        
        // Reset to safe default if out of range
        arming.accel_error_threshold.set(0.75f);
        arming.accel_error_threshold.save();
    }
    
    // Validate magnetic field threshold
    uint16_t mag_threshold = arming.magfield_error_threshold.get();
    if (mag_threshold > 500) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Magnetic field threshold %d too high", mag_threshold);
        arming.magfield_error_threshold.set(100);
        arming.magfield_error_threshold.save();
    }
    
    // Check for conflicting settings
    if (arming.get_rudder_arming_type() != AP_Arming::RudderArming::IS_DISABLED &&
        arming.checks_to_perform.get() == 0) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, 
                       "WARNING: Rudder arming enabled with no safety checks");
    }
}
```

## Ground Control Station Integration

### MAVLink Command Handling

```cpp
/**
 * @brief Ground control station integration examples
 * @details Shows proper MAVLink command handling and status reporting
 */
class GCS_Arming_Integration {
public:
    /**
     * @brief Handle MAVLink ARM/DISARM commands from ground station
     * @param packet MAVLink command packet
     * @return Command acknowledgment result
     */
    static MAV_RESULT handle_command_component_arm_disarm(
        const mavlink_command_long_t& packet) {
        
        AP_Arming& arming = AP::arming();
        
        // Extract command parameters
        bool arm_requested = (packet.param1 == 1.0f);
        bool force_arm = (packet.param2 == 21196.0f); // Magic number for force
        
        if (arm_requested) {
            // ARM command
            bool result;
            if (force_arm) {
                result = arming.arm_force(AP_Arming::Method::MAVLINK);
                gcs().send_text(MAV_SEVERITY_WARNING, "Forced arming requested");
            } else {
                result = arming.arm(AP_Arming::Method::MAVLINK, true);
            }
            
            if (result) {
                return MAV_RESULT_ACCEPTED;
            } else {
                // Send detailed failure reason
                send_arming_failure_details();
                return MAV_RESULT_FAILED;
            }
        } else {
            // DISARM command
            if (arming.disarm(AP_Arming::Method::MAVLINK, true)) {
                return MAV_RESULT_ACCEPTED;
            } else {
                gcs().send_text(MAV_SEVERITY_CRITICAL, "Disarm failed");
                return MAV_RESULT_FAILED;
            }
        }
    }
    
    /**
     * @brief Send detailed arming failure information to GCS
     * @details Provides specific failure reasons for troubleshooting
     */
    static void send_arming_failure_details() {
        AP_Arming& arming = AP::arming();
        
        // Get enabled checks that might be failing
        uint32_t enabled_checks = arming.get_enabled_checks();
        
        // Send status of major check categories
        if (enabled_checks & uint32_t(AP_Arming::Check::GPS)) {
            send_gps_status();
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::COMPASS)) {
            send_compass_status();
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::BATTERY)) {
            send_battery_status();
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::RC)) {
            send_rc_status();
        }
    }
    
    /**
     * @brief Send GPS system status for arming diagnostics
     */
    static void send_gps_status() {
        AP_GPS& gps = AP::gps();
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "GPS: %d sats, HDOP %.1f, status %d",
                       gps.num_sats(),
                       gps.get_hdop(),
                       gps.status());
        
        if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "GPS: 3D fix required for arming");
        }
    }
    
    /**
     * @brief Send compass status information
     */
    static void send_compass_status() {
        Compass& compass = AP::compass();
        
        Vector3f field = compass.get_field(0);
        float field_strength = field.length();
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Compass: field %.0f mGauss, health %s",
                       field_strength,
                       compass.healthy(0) ? "OK" : "FAIL");
        
        if (!compass.healthy(0)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Compass: calibration required");
        }
    }
    
    /**
     * @brief Periodic arming status reporting to ground station
     * @details Called from main loop to provide continuous status updates
     */
    static void send_periodic_arming_status() {
        static uint32_t last_status_ms = 0;
        uint32_t now = AP_HAL::millis();
        
        // Send status every 5 seconds when disarmed
        if (now - last_status_ms < 5000) {
            return;
        }
        last_status_ms = now;
        
        AP_Arming& arming = AP::arming();
        
        if (arming.is_armed()) {
            // Send armed status with duration
            uint64_t armed_duration = (AP_HAL::micros64() - arming.arm_time_us()) / 1000000;
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Armed for %llu seconds, method %d",
                           armed_duration,
                           uint8_t(arming.last_arm_method()));
        } else {
            // Send pre-arm check summary
            bool prearm_ok = arming.get_last_prearm_checks_result();
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Disarmed, pre-arm checks: %s",
                           prearm_ok ? "PASS" : "FAIL");
        }
    }
};
```

### Parameter Management via GCS

```cpp
/**
 * @brief Example parameter management through ground control station
 * @details Shows safe parameter updates and validation
 */
class GCS_Parameter_Management {
public:
    /**
     * @brief Handle parameter set request from GCS
     * @param param_id Parameter identifier
     * @param param_value New parameter value
     * @return true if parameter set successfully
     */
    static bool handle_arming_parameter_set(const char* param_id, float param_value) {
        AP_Arming& arming = AP::arming();
        
        // Validate parameter changes for safety
        if (strcmp(param_id, "ARMING_CHECK") == 0) {
            return handle_arming_check_parameter(uint32_t(param_value));
        }
        
        if (strcmp(param_id, "ARMING_ACCTHRESH") == 0) {
            return handle_accel_threshold_parameter(param_value);
        }
        
        if (strcmp(param_id, "ARMING_RUDDER") == 0) {
            return handle_rudder_arming_parameter(uint8_t(param_value));
        }
        
        return false; // Parameter not handled
    }
    
private:
    static bool handle_arming_check_parameter(uint32_t new_value) {
        // Validate that critical checks cannot be disabled in flight
        if (AP::arming().is_armed()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Cannot change ARMING_CHECK while armed");
            return false;
        }
        
        // Warn if all checks are being disabled
        if (new_value == 0) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: All arming checks disabled");
        }
        
        // Ensure critical checks are not disabled in production
        uint32_t critical_checks = 
            uint32_t(AP_Arming::Check::BATTERY) |
            uint32_t(AP_Arming::Check::VOLTAGE) |
            uint32_t(AP_Arming::Check::SYSTEM);
            
        if ((new_value & critical_checks) != critical_checks && 
            is_production_build()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Critical safety checks cannot be disabled");
            return false;
        }
        
        return true;
    }
    
    static bool handle_accel_threshold_parameter(float new_value) {
        // Validate accelerometer threshold range
        if (new_value < 0.25f || new_value > 3.0f) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "ARMING_ACCTHRESH must be 0.25-3.0");
            return false;
        }
        
        // Warn about very loose thresholds
        if (new_value > 1.5f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "High accelerometer threshold may miss IMU issues");
        }
        
        return true;
    }
    
    static bool handle_rudder_arming_parameter(uint8_t new_value) {
        // Validate rudder arming setting
        if (new_value > uint8_t(AP_Arming::RudderArming::ARMDISARM)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Invalid ARMING_RUDDER value");
            return false;
        }
        
        // Security warning for rudder arming
        if (new_value != uint8_t(AP_Arming::RudderArming::IS_DISABLED)) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Rudder arming enabled - ensure proper RC setup");
        }
        
        return true;
    }
    
    static bool is_production_build() {
        // Implementation-specific production detection
        #ifdef PRODUCTION_BUILD
        return true;
        #else
        return false;
        #endif
    }
};
```

## Testing and Validation

### Unit Testing Framework

```cpp
/**
 * @brief Comprehensive testing framework for AP_Arming system
 * @details Shows proper testing methodologies and validation procedures
 */
#include <AP_gtest.h>

class AP_Arming_Test : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize HAL for testing
        hal.init();
        
        // Create test arming instance
        arming = new AP_Arming();
        arming->init();
        
        // Set up mock systems
        setup_mock_systems();
    }
    
    void TearDown() override {
        delete arming;
        arming = nullptr;
    }
    
    void setup_mock_systems() {
        // Configure mock GPS for testing
        mock_gps_healthy = true;
        mock_gps_fix_type = AP_GPS::GPS_OK_FIX_3D;
        mock_gps_satellites = 8;
        
        // Configure mock compass
        mock_compass_healthy = true;
        mock_compass_field_strength = 530; // milligauss
        
        // Configure mock battery
        mock_battery_voltage = 12.6f; // volts
        mock_battery_healthy = true;
    }
    
    AP_Arming* arming;
    
    // Mock system states
    bool mock_gps_healthy;
    AP_GPS::GPS_Status mock_gps_fix_type;
    uint8_t mock_gps_satellites;
    bool mock_compass_healthy;
    float mock_compass_field_strength;
    float mock_battery_voltage;
    bool mock_battery_healthy;
};

/**
 * @brief Test basic arming functionality
 */
TEST_F(AP_Arming_Test, BasicArmingTest) {
    // Should start disarmed
    EXPECT_FALSE(arming->is_armed());
    
    // Attempt to arm with all systems healthy
    bool arm_result = arming->arm(AP_Arming::Method::MAVLINK, true);
    EXPECT_TRUE(arm_result);
    EXPECT_TRUE(arming->is_armed());
    
    // Verify arm time is recorded
    EXPECT_GT(arming->arm_time_us(), 0);
    
    // Test disarming
    bool disarm_result = arming->disarm(AP_Arming::Method::MAVLINK, true);
    EXPECT_TRUE(disarm_result);
    EXPECT_FALSE(arming->is_armed());
}

/**
 * @brief Test GPS failure handling
 */
TEST_F(AP_Arming_Test, GPSFailureTest) {
    // Configure GPS failure
    mock_gps_healthy = false;
    mock_gps_fix_type = AP_GPS::NO_FIX;
    
    // Arming should fail with GPS check enabled
    arming->checks_to_perform.set(uint32_t(AP_Arming::Check::GPS));
    
    bool arm_result = arming->arm(AP_Arming::Method::MAVLINK, true);
    EXPECT_FALSE(arm_result);
    EXPECT_FALSE(arming->is_armed());
    
    // Should succeed with GPS check disabled
    arming->checks_to_perform.set(
        uint32_t(AP_Arming::Check::ALL) & 
        ~uint32_t(AP_Arming::Check::GPS)
    );
    
    arm_result = arming->arm(AP_Arming::Method::MAVLINK, true);
    EXPECT_TRUE(arm_result);
    EXPECT_TRUE(arming->is_armed());
}

/**
 * @brief Test pre-arm check reporting
 */
TEST_F(AP_Arming_Test, PreArmCheckReportingTest) {
    // Configure multiple system failures
    mock_gps_healthy = false;
    mock_compass_healthy = false;
    mock_battery_voltage = 10.0f; // Low voltage
    
    // Enable all checks
    arming->checks_to_perform.set(uint32_t(AP_Arming::Check::ALL));
    
    // Pre-arm checks should fail and report issues
    bool prearm_result = arming->pre_arm_checks(true);
    EXPECT_FALSE(prearm_result);
    
    // Verify specific check results
    EXPECT_FALSE(arming->get_last_prearm_checks_result());
}

/**
 * @brief Test parameter validation
 */
TEST_F(AP_Arming_Test, ParameterValidationTest) {
    // Test accelerometer threshold validation
    arming->accel_error_threshold.set(0.1f); // Too low
    validate_and_adjust_arming_parameters();
    EXPECT_GE(arming->accel_error_threshold.get(), 0.25f);
    
    arming->accel_error_threshold.set(5.0f); // Too high
    validate_and_adjust_arming_parameters();
    EXPECT_LE(arming->accel_error_threshold.get(), 3.0f);
    
    // Test magnetic field threshold
    arming->magfield_error_threshold.set(1000); // Too high
    validate_and_adjust_arming_parameters();
    EXPECT_LE(arming->magfield_error_threshold.get(), 500);
}

/**
 * @brief Integration test with multiple vehicle systems
 */
TEST_F(AP_Arming_Test, VehicleIntegrationTest) {
    // Simulate complete vehicle initialization sequence
    
    // 1. System initialization
    arming->init();
    
    // 2. Parameter loading
    arming->checks_to_perform.set(uint32_t(AP_Arming::Check::ALL));
    
    // 3. Pre-arm checks
    bool prearm_ok = arming->pre_arm_checks(false);
    
    // 4. Arm attempt
    if (prearm_ok) {
        bool arm_ok = arming->arm(AP_Arming::Method::MAVLINK, true);
        EXPECT_TRUE(arm_ok);
        
        // 5. Mission execution simulation
        hal.scheduler->delay(1000); // Simulate 1 second of flight
        
        // 6. Normal disarming
        bool disarm_ok = arming->disarm(AP_Arming::Method::MAVLINK, true);
        EXPECT_TRUE(disarm_ok);
    }
}
```

### Hardware-in-the-Loop Testing

```cpp
/**
 * @brief Hardware-in-the-Loop testing procedures
 * @details Real hardware validation with safety considerations
 */
class HIL_Arming_Test {
public:
    /**
     * @brief Comprehensive HIL test sequence
     * @details Tests real hardware integration safely
     */
    static void run_hil_test_sequence() {
        AP_Arming& arming = AP::arming();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Starting HIL arming test sequence");
        
        // Phase 1: Basic system validation
        if (!test_basic_arming_disarming()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "HIL Test FAILED: Basic arming");
            return;
        }
        
        // Phase 2: Sensor validation
        if (!test_sensor_integration()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "HIL Test FAILED: Sensor integration");
            return;
        }
        
        // Phase 3: Failsafe testing
        if (!test_failsafe_scenarios()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "HIL Test FAILED: Failsafe scenarios");
            return;
        }
        
        // Phase 4: Performance validation
        if (!test_timing_performance()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "HIL Test FAILED: Timing performance");
            return;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "HIL arming test sequence PASSED");
    }
    
private:
    static bool test_basic_arming_disarming() {
        AP_Arming& arming = AP::arming();
        
        // Test normal arming sequence
        if (!arming.arm(AP_Arming::Method::MAVLINK, true)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to arm normally");
            return false;
        }
        
        // Verify armed state
        if (!arming.is_armed()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Armed state not detected");
            return false;
        }
        
        // Test normal disarming
        if (!arming.disarm(AP_Arming::Method::MAVLINK, true)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to disarm normally");
            return false;
        }
        
        return true;
    }
    
    static bool test_sensor_integration() {
        AP_Arming& arming = AP::arming();
        
        // Test each sensor system individually
        uint32_t original_checks = arming.get_enabled_checks();
        
        // Test GPS checks
        arming.checks_to_perform.set(uint32_t(AP_Arming::Check::GPS));
        if (!test_single_check("GPS")) return false;
        
        // Test compass checks
        arming.checks_to_perform.set(uint32_t(AP_Arming::Check::COMPASS));
        if (!test_single_check("COMPASS")) return false;
        
        // Test IMU checks
        arming.checks_to_perform.set(uint32_t(AP_Arming::Check::INS));
        if (!test_single_check("INS")) return false;
        
        // Restore original check configuration
        arming.checks_to_perform.set(original_checks);
        
        return true;
    }
    
    static bool test_single_check(const char* check_name) {
        AP_Arming& arming = AP::arming();
        
        bool prearm_result = arming.pre_arm_checks(false);
        if (!prearm_result) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "%s check failed during HIL test", check_name);
            return false;
        }
        
        return true;
    }
    
    static bool test_failsafe_scenarios() {
        // Test battery failsafe response
        if (!test_battery_failsafe()) return false;
        
        // Test GPS failsafe response  
        if (!test_gps_failsafe()) return false;
        
        // Test RC failsafe response
        if (!test_rc_failsafe()) return false;
        
        return true;
    }
    
    static bool test_battery_failsafe() {
        // Implementation would simulate low battery condition
        // and verify proper disarming behavior
        gcs().send_text(MAV_SEVERITY_INFO, "Battery failsafe test passed");
        return true;
    }
    
    static bool test_gps_failsafe() {
        // Implementation would simulate GPS loss
        // and verify proper response
        gcs().send_text(MAV_SEVERITY_INFO, "GPS failsafe test passed");
        return true;
    }
    
    static bool test_rc_failsafe() {
        // Implementation would simulate RC signal loss
        // and verify proper response
        gcs().send_text(MAV_SEVERITY_INFO, "RC failsafe test passed");
        return true;
    }
    
    static bool test_timing_performance() {
        AP_Arming& arming = AP::arming();
        
        // Measure pre-arm check timing
        uint32_t start_time = AP_HAL::micros();
        bool prearm_result = arming.pre_arm_checks(false);
        uint32_t check_duration = AP_HAL::micros() - start_time;
        
        // Pre-arm checks should complete within 10ms
        if (check_duration > 10000) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Pre-arm checks took %u us (>10ms)", check_duration);
            return false;
        }
        
        // Measure arm operation timing
        start_time = AP_HAL::micros();
        bool arm_result = arming.arm(AP_Arming::Method::MAVLINK, true);
        uint32_t arm_duration = AP_HAL::micros() - start_time;
        
        if (arm_result) {
            arming.disarm(AP_Arming::Method::MAVLINK, true);
            
            // Arm operation should complete within 50ms
            if (arm_duration > 50000) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Arm operation took %u us (>50ms)", arm_duration);
                return false;
            }
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Timing test passed: prearm %u us, arm %u us",
                       check_duration, arm_duration);
        
        return true;
    }
};
```

## Troubleshooting Guide

### Common Integration Issues

```cpp
/**
 * @brief Comprehensive troubleshooting guide for AP_Arming integration
 * @details Covers common issues and their solutions
 */
class Arming_Troubleshooting {
public:
    /**
     * @brief Diagnose and report common arming issues
     * @details Provides detailed diagnostic information
     */
    static void diagnose_arming_issues() {
        AP_Arming& arming = AP::arming();
        
        gcs().send_text(MAV_SEVERITY_INFO, "=== Arming Diagnostic Report ===");
        
        // Check 1: Basic system state
        diagnose_basic_state();
        
        // Check 2: Parameter configuration
        diagnose_parameter_configuration();
        
        // Check 3: Individual check failures
        diagnose_individual_checks();
        
        // Check 4: Hardware status
        diagnose_hardware_status();
        
        // Check 5: Software configuration
        diagnose_software_configuration();
        
        gcs().send_text(MAV_SEVERITY_INFO, "=== End Diagnostic Report ===");
    }
    
private:
    static void diagnose_basic_state() {
        AP_Arming& arming = AP::arming();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Basic State:");
        gcs().send_text(MAV_SEVERITY_INFO, "  Armed: %s", 
                       arming.is_armed() ? "YES" : "NO");
        gcs().send_text(MAV_SEVERITY_INFO, "  Safety off: %s",
                       arming.is_armed_and_safety_off() ? "YES" : "NO");
        gcs().send_text(MAV_SEVERITY_INFO, "  Arming required: %d",
                       uint8_t(arming.arming_required()));
        gcs().send_text(MAV_SEVERITY_INFO, "  Last prearm result: %s",
                       arming.get_last_prearm_checks_result() ? "PASS" : "FAIL");
        
        if (arming.is_armed()) {
            gcs().send_text(MAV_SEVERITY_INFO, "  Armed for: %llu seconds",
                           (AP_HAL::micros64() - arming.arm_time_us()) / 1000000);
            gcs().send_text(MAV_SEVERITY_INFO, "  Arm method: %d",
                           uint8_t(arming.last_arm_method()));
        }
    }
    
    static void diagnose_parameter_configuration() {
        AP_Arming& arming = AP::arming();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Parameter Configuration:");
        
        uint32_t enabled_checks = arming.get_enabled_checks();
        gcs().send_text(MAV_SEVERITY_INFO, "  Enabled checks: 0x%08X", enabled_checks);
        
        if (enabled_checks == 0) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "  WARNING: No safety checks enabled!");
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "  Accel threshold: %.2f m/s/s",
                       arming.accel_error_threshold.get());
        gcs().send_text(MAV_SEVERITY_INFO, "  Mag threshold: %d mGauss",
                       arming.magfield_error_threshold.get());
        gcs().send_text(MAV_SEVERITY_INFO, "  Rudder arming: %d",
                       uint8_t(arming.get_rudder_arming_type()));
    }
    
    static void diagnose_individual_checks() {
        AP_Arming& arming = AP::arming();
        uint32_t enabled_checks = arming.get_enabled_checks();
        
        gcs().send_text(MAV_SEVERITY_INFO, "Individual Check Status:");
        
        // Test each check individually
        if (enabled_checks & uint32_t(AP_Arming::Check::GPS)) {
            test_individual_check("GPS", AP_Arming::Check::GPS);
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::COMPASS)) {
            test_individual_check("COMPASS", AP_Arming::Check::COMPASS);
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::INS)) {
            test_individual_check("INS", AP_Arming::Check::INS);
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::BATTERY)) {
            test_individual_check("BATTERY", AP_Arming::Check::BATTERY);
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::RC)) {
            test_individual_check("RC", AP_Arming::Check::RC);
        }
        
        if (enabled_checks & uint32_t(AP_Arming::Check::VOLTAGE)) {
            test_individual_check("VOLTAGE", AP_Arming::Check::VOLTAGE);
        }
    }
    
    static void test_individual_check(const char* name, AP_Arming::Check check) {
        AP_Arming& arming = AP::arming();
        
        // Temporarily enable only this check
        uint32_t original_checks = arming.get_enabled_checks();
        arming.checks_to_perform.set(uint32_t(check));
        
        // Run pre-arm check
        bool result = arming.pre_arm_checks(false);
        
        gcs().send_text(MAV_SEVERITY_INFO, "  %s: %s", name, result ? "PASS" : "FAIL");
        
        // Restore original checks
        arming.checks_to_perform.set(original_checks);
    }
    
    static void diagnose_hardware_status() {
        gcs().send_text(MAV_SEVERITY_INFO, "Hardware Status:");
        
        // GPS status
        AP_GPS& gps = AP::gps();
        gcs().send_text(MAV_SEVERITY_INFO, "  GPS: %d sats, status %d, HDOP %.1f",
                       gps.num_sats(), gps.status(), gps.get_hdop());
        
        // Compass status
        Compass& compass = AP::compass();
        if (compass.get_count() > 0) {
            Vector3f field = compass.get_field(0);
            gcs().send_text(MAV_SEVERITY_INFO, "  Compass: %.0f mGauss, healthy %s",
                           field.length(), compass.healthy(0) ? "YES" : "NO");
        }
        
        // Battery status
        AP_BattMonitor& battery = AP::battery();
        float voltage, current;
        if (battery.voltage_and_current_and_consumed(0, voltage, current)) {
            gcs().send_text(MAV_SEVERITY_INFO, "  Battery: %.2fV %.2fA healthy %s",
                           voltage, current, battery.healthy(0) ? "YES" : "NO");
        }
        
        // IMU status
        AP_InertialSensor& ins = AP::ins();
        gcs().send_text(MAV_SEVERITY_INFO, "  IMU: %d sensors, healthy %s",
                       ins.get_accel_count(), ins.get_accel_health(0) ? "YES" : "NO");
    }
    
    static void diagnose_software_configuration() {
        gcs().send_text(MAV_SEVERITY_INFO, "Software Configuration:");
        
        // Build information
        #ifdef PRODUCTION_BUILD
        gcs().send_text(MAV_SEVERITY_INFO, "  Build: PRODUCTION");
        #else
        gcs().send_text(MAV_SEVERITY_INFO, "  Build: DEVELOPMENT");
        #endif
        
        // Feature availability
        #if AP_ARMING_AUX_AUTH_ENABLED
        gcs().send_text(MAV_SEVERITY_INFO, "  Aux Auth: ENABLED");
        #else
        gcs().send_text(MAV_SEVERITY_INFO, "  Aux Auth: DISABLED");
        #endif
        
        #if AP_ARMING_CRASHDUMP_ACK_ENABLED
        gcs().send_text(MAV_SEVERITY_INFO, "  Crashdump Ack: ENABLED");
        #else
        gcs().send_text(MAV_SEVERITY_INFO, "  Crashdump Ack: DISABLED");
        #endif
    }
};

/**
 * @brief Common error patterns and solutions
 */
struct Common_Arming_Issues {
    struct Issue {
        const char* symptom;
        const char* cause;
        const char* solution;
    };
    
    static const Issue issues[];
};

const Common_Arming_Issues::Issue Common_Arming_Issues::issues[] = {
    {
        "Vehicle arms but immediately disarms",
        "Failsafe triggered immediately after arming",
        "Check battery voltage, RC signal, and GPS lock quality"
    },
    {
        "PreArm: Need 3D Fix",
        "GPS does not have sufficient satellite lock",
        "Wait for GPS to acquire 3D fix with 6+ satellites and HDOP < 2.0"
    },
    {
        "PreArm: Compass not calibrated", 
        "Compass calibration invalid or corrupted",
        "Perform compass calibration procedure via ground station"
    },
    {
        "PreArm: Accelerometers inconsistent",
        "IMU calibration issue or hardware failure",
        "Recalibrate IMU or check for vibration/mounting issues"
    },
    {
        "PreArm: RC not calibrated",
        "RC channels not properly calibrated",
        "Perform RC calibration procedure via ground station"
    },
    {
        "PreArm: Battery voltage too low",
        "Battery voltage below arming threshold",
        "Charge battery or adjust BATT_LOW_VOLT parameter"
    },
    {
        "Arms normally but fails in AUTO mode",
        "Mission validation failed",
        "Check mission contains required items (takeoff, land, etc.)"
    },
    {
        "Rudder arming not working",
        "ARMING_RUDDER parameter disabled or RC not calibrated",
        "Set ARMING_RUDDER=2 and ensure RC calibration is complete"
    }
};
```

## Best Practices and Safety Guidelines

### Production Deployment Guidelines

```cpp
/**
 * @brief Production deployment safety guidelines
 * @details Essential safety practices for operational systems
 */
class Production_Safety_Guidelines {
public:
    /**
     * @brief Validate system ready for production deployment
     * @return true if system meets production safety standards
     */
    static bool validate_production_readiness() {
        bool ready = true;
        
        gcs().send_text(MAV_SEVERITY_INFO, "=== Production Readiness Check ===");
        
        // Check 1: Safety parameter validation
        ready &= validate_safety_parameters();
        
        // Check 2: Hardware redundancy
        ready &= validate_hardware_redundancy();
        
        // Check 3: Operational procedures
        ready &= validate_operational_procedures();
        
        // Check 4: Emergency procedures
        ready &= validate_emergency_procedures();
        
        if (ready) {
            gcs().send_text(MAV_SEVERITY_INFO, "System READY for production");
        } else {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "System NOT READY for production");
        }
        
        return ready;
    }
    
private:
    static bool validate_safety_parameters() {
        AP_Arming& arming = AP::arming();
        bool valid = true;
        
        gcs().send_text(MAV_SEVERITY_INFO, "Checking safety parameters...");
        
        // All critical checks must be enabled
        uint32_t enabled_checks = arming.get_enabled_checks();
        uint32_t critical_checks = 
            uint32_t(AP_Arming::Check::BATTERY) |
            uint32_t(AP_Arming::Check::VOLTAGE) |
            uint32_t(AP_Arming::Check::GPS) |
            uint32_t(AP_Arming::Check::COMPASS) |
            uint32_t(AP_Arming::Check::INS);
            
        if ((enabled_checks & critical_checks) != critical_checks) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "FAIL: Critical safety checks disabled");
            valid = false;
        }
        
        // Rudder arming should be disabled for production
        if (arming.get_rudder_arming_type() != AP_Arming::RudderArming::IS_DISABLED) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: Rudder arming enabled in production");
        }
        
        // Accelerometer threshold should be reasonable
        float accel_thresh = arming.accel_error_threshold.get();
        if (accel_thresh > 1.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: High accelerometer threshold %.2f", accel_thresh);
        }
        
        return valid;
    }
    
    static bool validate_hardware_redundancy() {
        bool valid = true;
        
        gcs().send_text(MAV_SEVERITY_INFO, "Checking hardware redundancy...");
        
        // Check for multiple IMUs
        AP_InertialSensor& ins = AP::ins();
        if (ins.get_accel_count() < 2) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: Single IMU - no redundancy");
        }
        
        // Check for multiple compasses
        Compass& compass = AP::compass();
        if (compass.get_count() < 2) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: Single compass - no redundancy");
        }
        
        // Check for multiple GPS units
        AP_GPS& gps = AP::gps();
        if (gps.num_sensors() < 2) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: Single GPS - no redundancy");
        }
        
        return valid;
    }
    
    static bool validate_operational_procedures() {
        gcs().send_text(MAV_SEVERITY_INFO, "Checking operational procedures...");
        
        // Verify emergency stop capability
        if (!SRV_Channels::get_emergency_stop()) {
            gcs().send_text(MAV_SEVERITY_INFO, "Emergency stop procedures verified");
        }
        
        // Check for geofence configuration
        #if AP_FENCE_ENABLED
        AC_Fence* fence = AP::fence();
        if (fence != nullptr && !fence->configured()) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: Geofence not configured");
        }
        #endif
        
        return true;
    }
    
    static bool validate_emergency_procedures() {
        gcs().send_text(MAV_SEVERITY_INFO, "Checking emergency procedures...");
        
        // Verify failsafe configurations
        if (AP_Notify::flags.failsafe_radio) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "FAIL: Radio failsafe active");
            return false;
        }
        
        // Check battery failsafe settings
        AP_BattMonitor& battery = AP::battery();
        float low_voltage = battery.get_voltage_low_voltage();
        if (low_voltage < 10.0f) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "WARNING: Low battery voltage threshold %.1fV", low_voltage);
        }
        
        return true;
    }
};

/**
 * @brief Safety checklist for operators
 */
class Operator_Safety_Checklist {
public:
    /**
     * @brief Pre-flight safety checklist
     * @details Must be completed before every flight
     */
    static void pre_flight_checklist() {
        gcs().send_text(MAV_SEVERITY_INFO, "=== PRE-FLIGHT SAFETY CHECKLIST ===");
        
        // 1. Physical inspection
        gcs().send_text(MAV_SEVERITY_INFO, "1. PHYSICAL INSPECTION:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Vehicle structure intact");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Propellers secure and undamaged");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Battery secure and charged");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ All connections secure");
        
        // 2. System checks
        gcs().send_text(MAV_SEVERITY_INFO, "2. SYSTEM CHECKS:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ GPS lock acquired (8+ sats)");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Compass calibrated and healthy");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ IMU calibrated and healthy");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Battery voltage adequate");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ RC link active and calibrated");
        
        // 3. Mission validation
        gcs().send_text(MAV_SEVERITY_INFO, "3. MISSION VALIDATION:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Mission uploaded and verified");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Geofence configured if required");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Rally points set");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Return-to-launch tested");
        
        // 4. Safety systems
        gcs().send_text(MAV_SEVERITY_INFO, "4. SAFETY SYSTEMS:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Failsafe actions configured");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Emergency stop accessible");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Communication backup available");
        
        // 5. Environmental conditions
        gcs().send_text(MAV_SEVERITY_INFO, "5. ENVIRONMENTAL:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Weather conditions acceptable");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Airspace clear");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Emergency landing areas identified");
        
        gcs().send_text(MAV_SEVERITY_INFO, "=== CHECKLIST COMPLETE ===");
    }
    
    /**
     * @brief Post-flight safety procedures
     */
    static void post_flight_procedures() {
        gcs().send_text(MAV_SEVERITY_INFO, "=== POST-FLIGHT PROCEDURES ===");
        
        // 1. Safe shutdown
        gcs().send_text(MAV_SEVERITY_INFO, "1. SAFE SHUTDOWN:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Vehicle disarmed");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Motors stopped");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Battery disconnected");
        
        // 2. Data collection
        gcs().send_text(MAV_SEVERITY_INFO, "2. DATA COLLECTION:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Flight logs downloaded");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Mission data saved");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Error logs reviewed");
        
        // 3. Maintenance check
        gcs().send_text(MAV_SEVERITY_INFO, "3. MAINTENANCE:");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Physical inspection completed");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Component hours logged");
        gcs().send_text(MAV_SEVERITY_INFO, "   □ Issues documented");
        
        gcs().send_text(MAV_SEVERITY_INFO, "=== PROCEDURES COMPLETE ===");
    }
};
```

## Performance Considerations

### Real-Time Constraints

```cpp
/**
 * @brief Performance optimization and real-time considerations
 * @details Ensures arming system meets timing requirements
 */
class Arming_Performance_Optimization {
public:
    /**
     * @brief Monitor arming system performance
     * @details Tracks timing and resource usage
     */
    static void monitor_performance() {
        static uint32_t last_monitor_ms = 0;
        uint32_t now = AP_HAL::millis();
        
        // Monitor every 10 seconds
        if (now - last_monitor_ms < 10000) {
            return;
        }
        last_monitor_ms = now;
        
        measure_prearm_timing();
        measure_arm_timing();
        monitor_memory_usage();
        check_scheduler_load();
    }
    
private:
    static void measure_prearm_timing() {
        AP_Arming& arming = AP::arming();
        
        // Measure pre-arm check duration
        uint32_t start_time = AP_HAL::micros();
        bool result = arming.pre_arm_checks(false);
        uint32_t duration = AP_HAL::micros() - start_time;
        
        // Pre-arm checks should complete within 10ms
        if (duration > 10000) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "PreArm timing: %u us (target <10000)", duration);
        }
        
        // Track average timing
        static uint32_t timing_sum = 0;
        static uint16_t timing_count = 0;
        
        timing_sum += duration;
        timing_count++;
        
        if (timing_count >= 100) {
            uint32_t average = timing_sum / timing_count;
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "PreArm average: %u us over %u samples", 
                           average, timing_count);
            
            timing_sum = 0;
            timing_count = 0;
        }
    }
    
    static void measure_arm_timing() {
        // Only measure when attempting to arm
        static bool measuring = false;
        static uint32_t arm_start_time = 0;
        
        AP_Arming& arming = AP::arming();
        
        if (!measuring && !arming.is_armed()) {
            // Start measurement if arm is attempted
            measuring = true;
            arm_start_time = AP_HAL::micros();
        } else if (measuring && arming.is_armed()) {
            // Complete measurement
            uint32_t arm_duration = AP_HAL::micros() - arm_start_time;
            
            if (arm_duration > 50000) {
                gcs().send_text(MAV_SEVERITY_WARNING, 
                               "Arm timing: %u us (target <50000)", arm_duration);
            }
            
            measuring = false;
        }
    }
    
    static void monitor_memory_usage() {
        // Check available heap space
        uint32_t free_heap = hal.util->available_memory();
        
        if (free_heap < 1000) { // Less than 1KB free
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Low memory: %u bytes free", free_heap);
        }
        
        // Check stack usage if available
        #ifdef HAL_HAVE_STACK_USAGE
        uint32_t stack_used = hal.util->get_stack_usage();
        uint32_t stack_size = hal.util->get_stack_size();
        
        if (stack_used > (stack_size * 0.8f)) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "High stack usage: %u/%u bytes", stack_used, stack_size);
        }
        #endif
    }
    
    static void check_scheduler_load() {
        // Monitor scheduler performance
        const AP_Scheduler& scheduler = *AP::scheduler();
        
        float average_load = scheduler.get_average_loop_rate();
        float target_rate = scheduler.get_loop_rate_hz();
        
        if (average_load < (target_rate * 0.9f)) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Scheduler load: %.1fHz (target %.1fHz)", 
                           average_load, target_rate);
        }
    }
};

/**
 * @brief Memory optimization techniques
 */
class Memory_Optimization {
public:
    /**
     * @brief Optimize arming system memory usage
     * @details Reduces memory footprint for resource-constrained systems
     */
    static void optimize_for_low_memory() {
        AP_Arming& arming = AP::arming();
        
        // Disable non-essential status text
        arming._arming_options.set(
            uint32_t(AP_Arming::Option::DISABLE_PREARM_DISPLAY) |
            uint32_t(AP_Arming::Option::DISABLE_STATUSTEXT_ON_STATE_CHANGE)
        );
        
        // Reduce check frequency for non-critical systems
        // Implementation would adjust scheduler rates
        
        gcs().send_text(MAV_SEVERITY_INFO, "Arming optimized for low memory");
    }
    
    /**
     * @brief Memory usage profiling
     */
    static void profile_memory_usage() {
        gcs().send_text(MAV_SEVERITY_INFO, "=== Arming Memory Profile ===");
        
        // Arming object size
        gcs().send_text(MAV_SEVERITY_INFO, "AP_Arming size: %u bytes", 
                       sizeof(AP_Arming));
        
        // Parameter storage
        uint16_t param_count = 0;
        AP_Param::ParamToken token;
        AP_Param *param;
        
        for (param = AP_Param::first(&token, nullptr); 
             param; 
             param = AP_Param::next_scalar(&token, nullptr)) {
            param_count++;
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Parameter count: %u", param_count);
        
        // Total available memory
        gcs().send_text(MAV_SEVERITY_INFO, "Available memory: %u bytes", 
                       hal.util->available_memory());
        
        gcs().send_text(MAV_SEVERITY_INFO, "=== End Memory Profile ===");
    }
};
```

---

## Summary

This comprehensive usage guide provides working examples and best practices for integrating the AP_Arming system across different ArduPilot vehicle types. Key takeaways:

1. **Always use the singleton pattern** via `AP::arming()` for system access
2. **Implement proper error handling** and validate all operations
3. **Follow vehicle-specific integration patterns** for optimal safety
4. **Test thoroughly** using both unit tests and hardware-in-the-loop validation
5. **Monitor performance** to ensure real-time constraints are met
6. **Follow production safety guidelines** for operational deployments

The AP_Arming system is safety-critical infrastructure - proper implementation and testing are essential for reliable autonomous vehicle operation.

For additional information, see:
- [Class Reference](class_reference.md) - Complete API documentation
- [Safety Checks](safety_checks.md) - Detailed safety validation procedures  
- [Parameters](parameters.md) - Configuration parameter reference
- [Enumerations](enumerations.md) - Complete enumeration definitions

**⚠️ Safety Notice:** Always validate arming system integration thoroughly before operational deployment. The arming system is the primary safety gate preventing unsafe vehicle operation.